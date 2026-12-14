use crate::camera::{OrbitCamera, StandardView};
use crate::picking::pick_mesh;
use crate::renderer::{CadGpuResources, CadViewportCallback, DisplayMode};
use egui::{Color32, FontId, RichText, Sense, Vec2};
use glam::Vec3;
use hainbuch_core::{
    BasePlane, FeatureDiagnostic, FeatureId, FeatureKind, MaterialKind, PartDocument, PlaneRef,
    RebuildCache, UndoHistory,
};
use hainbuch_kernel::{BrepSolid, MassProperties, RenderMesh};
use hainbuch_sketch::{Sketch2D, SketchEntity};
use std::path::PathBuf;
use std::sync::Arc;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum RibbonTab {
    Features,
    Sketch,
    Evaluate,
    File,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum ViewportTool {
    Select,
    Measure,
}

#[derive(Debug, Clone)]
struct MeasurePick {
    label: String,
    point: Vec3,
    extra: String,
}

pub struct HainbuchCadApp {
    doc: PartDocument,
    undo: UndoHistory,
    rebuild_cache: RebuildCache,
    current_file: Option<PathBuf>,

    solid: Option<BrepSolid>,
    mesh: Arc<RenderMesh>,
    mesh_revision: u64,
    mass_props: MassProperties,
    mass_grams: f64,
    diagnostics: Vec<FeatureDiagnostic>,
    rebuild_ms: f64,

    camera: OrbitCamera,
    display_mode: DisplayMode,
    show_grid: bool,
    show_planes: bool,
    section_enabled: bool,
    section_offset: f32,

    ribbon_tab: RibbonTab,
    tool: ViewportTool,
    selected_feature: Option<FeatureId>,
    hover_face: u32,
    selected_face: u32,
    hover_edge: u32,
    selected_edge: u32,

    measure_picks: Vec<MeasurePick>,
    show_mass_modal: bool,
    show_view_popup: bool,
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

        // Clean White & Hainbuch Red theme
        let mut visuals = egui::Visuals::light();
        visuals.panel_fill = Color32::from_rgb(255, 255, 255);
        visuals.window_fill = Color32::from_rgb(252, 252, 253);
        visuals.selection.bg_fill = Color32::from_rgb(209, 18, 26);
        cc.egui_ctx.set_visuals(visuals);

        let doc = PartDocument::sample_hainbuch_flange();
        let mut app = Self {
            doc,
            undo: UndoHistory::default(),
            rebuild_cache: RebuildCache::default(),
            current_file: None,
            solid: None,
            mesh: Arc::new(RenderMesh::default()),
            mesh_revision: 0,
            mass_props: MassProperties::default(),
            mass_grams: 0.0,
            diagnostics: Vec::new(),
            rebuild_ms: 0.0,
            camera: OrbitCamera::default(),
            display_mode: DisplayMode::ShadedWithEdges,
            show_grid: true,
            show_planes: true,
            section_enabled: false,
            section_offset: 0.0,
            ribbon_tab: RibbonTab::Features,
            tool: ViewportTool::Select,
            selected_feature: None,
            hover_face: 0,
            selected_face: 0,
            hover_edge: 0,
            selected_edge: 0,
            measure_picks: Vec::new(),
            show_mass_modal: false,
            show_view_popup: false,
            status_toast: "Hainbuch Spannflansch DN110 geladen".into(),
            gpu_backend_name,
        };
        app.rebuild();
        app.camera
            .fit_bbox(app.mass_props.bbox_min, app.mass_props.bbox_max);
        app
    }

    fn push_undo(&mut self) {
        self.undo.push(self.doc.clone());
    }

    fn rebuild(&mut self) {
        let out = self.doc.rebuild_incremental(&mut self.rebuild_cache, 0.15);
        self.solid = out.solid;
        self.mesh = Arc::new(out.mesh);
        self.mesh_revision = self.mesh_revision.wrapping_add(1);
        self.mass_props = out.mass_props;
        self.mass_grams = out.mass_grams;
        self.diagnostics = out.diagnostics;
        self.rebuild_ms = out.elapsed_ms;
    }

    fn is_editing_edge_feature(&self) -> bool {
        self.selected_feature
            .and_then(|id| self.doc.feature(id))
            .map(|f| {
                matches!(
                    f.kind,
                    FeatureKind::Fillet { .. } | FeatureKind::Chamfer { .. }
                )
            })
            .unwrap_or(false)
    }

    fn last_sketch_id(&self) -> Option<FeatureId> {
        self.doc
            .features
            .iter()
            .rev()
            .find(|f| matches!(f.kind, FeatureKind::Sketch { .. }))
            .map(|f| f.id)
    }

    fn add_new_sketch(&mut self, plane: BasePlane) {
        self.push_undo();
        let mut sk = Sketch2D::new();
        sk.add_circle(0.0, 0.0, 25.0, false);
        let n = self
            .doc
            .features
            .iter()
            .filter(|f| matches!(f.kind, FeatureKind::Sketch { .. }))
            .count()
            + 1;
        let id = self.doc.push_feature(
            format!("Sketch{n} ({})", plane.label()),
            FeatureKind::Sketch {
                plane: PlaneRef::new(plane, 0.0),
                sketch: sk,
            },
        );
        self.selected_feature = Some(id);
        self.status_toast = format!("Created Sketch{n} on {}", plane.label());
        self.rebuild();
    }

    fn draw_command_ribbon(&mut self, ctx: &egui::Context) {
        egui::TopBottomPanel::top("command_manager")
            .exact_height(84.0)
            .show(ctx, |ui| {
                // Row 1: App title + Ribbon Tabs + Quick Undo/Redo/Rebuild
                ui.horizontal(|ui| {
                    ui.label(
                        RichText::new("HAINBUCH CAD")
                            .strong()
                            .size(14.0)
                            .color(Color32::from_rgb(209, 18, 26)),
                    );
                    ui.separator();

                    for (tab, label) in [
                        (RibbonTab::Features, "Features"),
                        (RibbonTab::Sketch, "Sketch"),
                        (RibbonTab::Evaluate, "Evaluate"),
                        (RibbonTab::File, "File / Export"),
                    ] {
                        if ui.selectable_label(self.ribbon_tab == tab, label).clicked() {
                            self.ribbon_tab = tab;
                        }
                    }

                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if ui.button("Rebuild (Ctrl+B)").clicked() {
                            self.rebuild();
                            self.status_toast = format!("Rebuilt in {:.1} ms", self.rebuild_ms);
                        }
                        if ui
                            .add_enabled(self.undo.can_redo(), egui::Button::new("Redo"))
                            .clicked()
                        {
                            if let Some(next) = self.undo.redo(self.doc.clone()) {
                                self.doc = next;
                                self.rebuild();
                            }
                        }
                        if ui
                            .add_enabled(self.undo.can_undo(), egui::Button::new("Undo"))
                            .clicked()
                        {
                            if let Some(prev) = self.undo.undo(self.doc.clone()) {
                                self.doc = prev;
                                self.rebuild();
                            }
                        }
                    });
                });

                ui.separator();

                // Row 2: Active Tab Commands
                ui.horizontal_wrapped(|ui| match self.ribbon_tab {
                    RibbonTab::Features => {
                        if ui.button("Extruded Boss").clicked() {
                            let sk_id = self.last_sketch_id().unwrap_or_else(|| {
                                self.add_new_sketch(BasePlane::Top);
                                self.last_sketch_id().unwrap()
                            });
                            self.push_undo();
                            let id = self.doc.push_feature(
                                "Boss-Extrude",
                                FeatureKind::ExtrudeBoss {
                                    sketch_id: sk_id,
                                    depth_mm: 20.0,
                                    symmetric: false,
                                    reverse: false,
                                },
                            );
                            self.selected_feature = Some(id);
                            self.rebuild();
                        }
                        if ui.button("Extruded Cut").clicked() {
                            let sk_id = self.last_sketch_id().unwrap_or_else(|| {
                                self.add_new_sketch(BasePlane::Top);
                                self.last_sketch_id().unwrap()
                            });
                            self.push_undo();
                            let id = self.doc.push_feature(
                                "Cut-Extrude",
                                FeatureKind::ExtrudeCut {
                                    sketch_id: sk_id,
                                    depth_mm: 20.0,
                                    through_all: true,
                                    symmetric: false,
                                    reverse: false,
                                },
                            );
                            self.selected_feature = Some(id);
                            self.rebuild();
                        }
                        if ui.button("Hole Wizard (ISO)").clicked() {
                            self.push_undo();
                            let id = self.doc.push_feature(
                                "M10 Counterbore Hole",
                                FeatureKind::HoleWizard {
                                    plane: PlaneRef::new(BasePlane::Top, 0.0),
                                    x_mm: 0.0,
                                    y_mm: 0.0,
                                    diameter_mm: 10.5,
                                    depth_mm: 30.0,
                                    through_all: true,
                                    counterbore_dia_mm: 18.0,
                                    counterbore_depth_mm: 10.0,
                                },
                            );
                            self.selected_feature = Some(id);
                            self.rebuild();
                        }
                        if ui.button("Bolt Circle").clicked() {
                            self.push_undo();
                            let id = self.doc.push_feature(
                                "Bolt-Circle Pattern",
                                FeatureKind::CircularHolePattern {
                                    plane: PlaneRef::new(BasePlane::Top, 0.0),
                                    bolt_circle_dia_mm: 80.0,
                                    hole_dia_mm: 8.5,
                                    count: 6,
                                    start_angle_deg: 0.0,
                                    depth_mm: 25.0,
                                    through_all: true,
                                },
                            );
                            self.selected_feature = Some(id);
                            self.rebuild();
                        }
                        ui.separator();
                        if ui.button("Fillet").clicked() {
                            self.push_undo();
                            let edge_ids = if self.selected_edge != 0 {
                                vec![self.selected_edge]
                            } else {
                                Vec::new()
                            };
                            let id = self.doc.push_feature(
                                "Fillet",
                                FeatureKind::Fillet {
                                    edge_ids,
                                    edge_signatures: Vec::new(),
                                    radius_mm: 1.5,
                                },
                            );
                            self.selected_feature = Some(id);
                            self.rebuild();
                        }
                        if ui.button("Chamfer").clicked() {
                            self.push_undo();
                            let edge_ids = if self.selected_edge != 0 {
                                vec![self.selected_edge]
                            } else {
                                Vec::new()
                            };
                            let id = self.doc.push_feature(
                                "Chamfer",
                                FeatureKind::Chamfer {
                                    edge_ids,
                                    edge_signatures: Vec::new(),
                                    distance_mm: 1.5,
                                },
                            );
                            self.selected_feature = Some(id);
                            self.rebuild();
                        }
                    }
                    RibbonTab::Sketch => {
                        if ui.button("Sketch on Front (XY)").clicked() {
                            self.add_new_sketch(BasePlane::Front);
                        }
                        if ui.button("Sketch on Top (XZ)").clicked() {
                            self.add_new_sketch(BasePlane::Top);
                        }
                        if ui.button("Sketch on Right (YZ)").clicked() {
                            self.add_new_sketch(BasePlane::Right);
                        }
                        ui.separator();
                        let active_sketch_id = self.selected_feature.filter(|id| {
                            self.doc
                                .feature(*id)
                                .map(|f| matches!(f.kind, FeatureKind::Sketch { .. }))
                                .unwrap_or(false)
                        });
                        if ui
                            .add_enabled(active_sketch_id.is_some(), egui::Button::new("+ Circle"))
                            .clicked()
                        {
                            if let Some(id) = active_sketch_id {
                                self.push_undo();
                                if let Some(node) = self.doc.feature_mut(id) {
                                    if let FeatureKind::Sketch { sketch, .. } = &mut node.kind {
                                        sketch.add_circle(0.0, 0.0, 20.0, false);
                                    }
                                }
                                self.rebuild();
                            }
                        }
                        if ui
                            .add_enabled(
                                active_sketch_id.is_some(),
                                egui::Button::new("+ Center Rectangle"),
                            )
                            .clicked()
                        {
                            if let Some(id) = active_sketch_id {
                                self.push_undo();
                                if let Some(node) = self.doc.feature_mut(id) {
                                    if let FeatureKind::Sketch { sketch, .. } = &mut node.kind {
                                        sketch.add_rectangle(0.0, 0.0, 50.0, 30.0, false);
                                    }
                                }
                                self.rebuild();
                            }
                        }
                    }
                    RibbonTab::Evaluate => {
                        let measuring = self.tool == ViewportTool::Measure;
                        if ui.selectable_label(measuring, "Measure Tool").clicked() {
                            self.tool = if measuring {
                                ViewportTool::Select
                            } else {
                                self.measure_picks.clear();
                                ViewportTool::Measure
                            };
                        }
                        if ui.button("Mass Properties").clicked() {
                            self.show_mass_modal = !self.show_mass_modal;
                        }
                        if ui
                            .selectable_label(self.section_enabled, "Section View")
                            .clicked()
                        {
                            self.section_enabled = !self.section_enabled;
                        }
                        if self.section_enabled {
                            ui.add(
                                egui::Slider::new(&mut self.section_offset, -120.0..=120.0)
                                    .text("Z cut (mm)"),
                            );
                        }
                        ui.separator();
                        ui.label("Material:");
                        egui::ComboBox::from_id_salt("material_combo")
                            .selected_text(self.doc.material.name())
                            .show_ui(ui, |ui| {
                                for mat in MaterialKind::ALL {
                                    if ui
                                        .selectable_value(&mut self.doc.material, mat, mat.name())
                                        .clicked()
                                    {
                                        self.mass_grams = (self.mass_props.volume_mm3 / 1000.0)
                                            * self.doc.material.density_g_cm3();
                                    }
                                }
                            });
                    }
                    RibbonTab::File => {
                        if ui.button("New Empty Part").clicked() {
                            self.push_undo();
                            self.doc = PartDocument::empty("Part1");
                            self.selected_feature = None;
                            self.current_file = None;
                            self.rebuild();
                            self.status_toast = "Created new empty part".into();
                        }
                        if ui.button("Hainbuch Flange Sample").clicked() {
                            self.push_undo();
                            self.doc = PartDocument::sample_hainbuch_flange();
                            self.selected_feature = None;
                            self.rebuild();
                            self.camera
                                .fit_bbox(self.mass_props.bbox_min, self.mass_props.bbox_max);
                            self.status_toast = "Loaded Hainbuch Spannflansch sample".into();
                        }
                        ui.separator();
                        if ui.button("Open .hcad").clicked() {
                            if let Some(p) = rfd::FileDialog::new()
                                .add_filter("Hainbuch CAD", &["hcad", "json"])
                                .pick_file()
                            {
                                match PartDocument::load_from_file(&p) {
                                    Ok(loaded) => {
                                        self.push_undo();
                                        self.doc = loaded;
                                        self.current_file = Some(p.clone());
                                        self.selected_feature = None;
                                        self.rebuild();
                                        self.camera.fit_bbox(
                                            self.mass_props.bbox_min,
                                            self.mass_props.bbox_max,
                                        );
                                        self.status_toast = format!("Opened {}", p.display());
                                    }
                                    Err(e) => self.status_toast = format!("Open error: {e}"),
                                }
                            }
                        }
                        if ui.button("Save .hcad").clicked() {
                            let target = self.current_file.clone().or_else(|| {
                                rfd::FileDialog::new()
                                    .set_file_name(format!("{}.hcad", self.doc.name))
                                    .add_filter("Hainbuch CAD", &["hcad"])
                                    .save_file()
                            });
                            if let Some(p) = target {
                                match self.doc.save_to_file(&p) {
                                    Ok(()) => {
                                        self.current_file = Some(p.clone());
                                        self.status_toast = format!("Saved {}", p.display());
                                    }
                                    Err(e) => self.status_toast = format!("Save error: {e}"),
                                }
                            }
                        }
                        ui.separator();
                        if ui.button("Import .STEP").clicked() {
                            if let Some(p) = rfd::FileDialog::new()
                                .add_filter("STEP CAD", &["step", "stp", "STEP", "STP"])
                                .pick_file()
                            {
                                self.push_undo();
                                let fname = p
                                    .file_name()
                                    .map(|s| s.to_string_lossy().to_string())
                                    .unwrap_or_else(|| "Imported.step".into());
                                let id = self
                                    .doc
                                    .push_feature(fname, FeatureKind::ImportedStep { path: p });
                                self.selected_feature = Some(id);
                                self.rebuild();
                                self.camera
                                    .fit_bbox(self.mass_props.bbox_min, self.mass_props.bbox_max);
                            }
                        }
                        if ui
                            .add_enabled(self.solid.is_some(), egui::Button::new("Export .STEP"))
                            .clicked()
                        {
                            if let (Some(solid), Some(p)) = (
                                &self.solid,
                                rfd::FileDialog::new()
                                    .set_file_name(format!("{}.step", self.doc.name))
                                    .add_filter("STEP AP214", &["step", "stp"])
                                    .save_file(),
                            ) {
                                match solid.export_step(&p) {
                                    Ok(()) => {
                                        self.status_toast = format!("Exported STEP: {}", p.display())
                                    }
                                    Err(e) => {
                                        self.status_toast = format!("STEP export failed: {e}")
                                    }
                                }
                            }
                        }
                        if ui
                            .add_enabled(self.solid.is_some(), egui::Button::new("Export .STL"))
                            .clicked()
                        {
                            if let (Some(solid), Some(p)) = (
                                &self.solid,
                                rfd::FileDialog::new()
                                    .set_file_name(format!("{}.stl", self.doc.name))
                                    .add_filter("STL Mesh", &["stl"])
                                    .save_file(),
                            ) {
                                match solid.export_stl(&p, 0.08) {
                                    Ok(()) => {
                                        self.status_toast = format!("Exported STL: {}", p.display())
                                    }
                                    Err(e) => {
                                        self.status_toast = format!("STL export failed: {e}")
                                    }
                                }
                            }
                        }
                    }
                });
            });
    }

    fn draw_feature_manager(&mut self, ctx: &egui::Context) {
        egui::SidePanel::left("feature_manager")
            .resizable(true)
            .default_width(295.0)
            .min_width(240.0)
            .show(ctx, |ui| {
                ui.heading(RichText::new("FeatureManager").size(15.0));
                ui.horizontal(|ui| {
                    ui.label("Part:");
                    ui.text_edit_singleline(&mut self.doc.name);
                });
                ui.label(
                    RichText::new(format!("Material: {}", self.doc.material.name()))
                        .small()
                        .color(Color32::from_gray(90)),
                );
                ui.separator();

                // Reference Geometry
                egui::CollapsingHeader::new("Reference Geometry")
                    .default_open(false)
                    .show(ui, |ui| {
                        for plane in [BasePlane::Front, BasePlane::Top, BasePlane::Right] {
                            ui.horizontal(|ui| {
                                ui.label(plane.label());
                                if ui.small_button("Sketch").clicked() {
                                    self.add_new_sketch(plane);
                                }
                            });
                        }
                    });

                ui.separator();

                // Rollback Bar Controls
                let total = self.doc.features.len();
                let current_limit = self.doc.rollback_count.unwrap_or(total).min(total);
                ui.horizontal(|ui| {
                    ui.label(RichText::new("Rollback:").strong().small());
                    if ui
                        .add_enabled(current_limit > 0, egui::Button::new("Up").small())
                        .clicked()
                    {
                        self.doc.rollback_count = Some(current_limit - 1);
                        self.rebuild();
                    }
                    if ui
                        .add_enabled(current_limit < total, egui::Button::new("Down").small())
                        .clicked()
                    {
                        let next = current_limit + 1;
                        self.doc.rollback_count = if next >= total { None } else { Some(next) };
                        self.rebuild();
                    }
                    if ui
                        .add_enabled(current_limit < total, egui::Button::new("End").small())
                        .clicked()
                    {
                        self.doc.rollback_count = None;
                        self.rebuild();
                    }
                    ui.label(RichText::new(format!("{current_limit}/{total}")).small());
                });

                ui.separator();

                // Feature Tree List
                let mut need_rebuild = false;
                let mut delete_id: Option<FeatureId> = None;
                let mut move_op: Option<(FeatureId, usize)> = None;

                // Configurations bar
                ui.horizontal(|ui| {
                    ui.label(RichText::new("Konfig:").small());
                    let active_label = self
                        .doc
                        .active_configuration
                        .clone()
                        .unwrap_or_else(|| "Standard".to_string());
                    let cfg_names: Vec<String> = self
                        .doc
                        .configurations
                        .iter()
                        .map(|c| c.name.clone())
                        .collect();
                    let mut chosen: Option<String> = None;
                    egui::ComboBox::from_id_salt("cfg_combo")
                        .selected_text(&active_label)
                        .width(120.0)
                        .show_ui(ui, |ui| {
                            for name in &cfg_names {
                                let sel = self.doc.active_configuration.as_deref() == Some(name);
                                if ui.selectable_label(sel, name).clicked() {
                                    chosen = Some(name.clone());
                                }
                            }
                        });
                    if let Some(cname) = chosen {
                        self.push_undo();
                        if self.doc.activate_configuration(&cname) {
                            need_rebuild = true;
                        }
                    }
                    if ui.small_button("+ Konfig").clicked() {
                        self.push_undo();
                        let next_n = self.doc.configurations.len() + 1;
                        self.doc.save_configuration(format!("Konfig {next_n}"));
                    }
                });

                ui.separator();

                let feat_count = self.doc.features.len();
                egui::ScrollArea::vertical()
                    .id_salt("feature_tree_scroll")
                    .max_height(260.0)
                    .show(ui, |ui| {
                        for idx in 0..self.doc.features.len() {
                            if idx == current_limit {
                                ui.colored_label(
                                    Color32::from_rgb(200, 140, 10),
                                    "────────── Rollback Bar ──────────",
                                );
                            }
                            let rolled_back = idx >= current_limit;
                            let feat_id = self.doc.features[idx].id;
                            let icon = self.doc.features[idx].icon();
                            let name = self.doc.features[idx].name.clone();
                            let folder = self.doc.features[idx].folder.clone();
                            let mut suppressed = self.doc.features[idx].suppressed;
                            let has_err =
                                self.diagnostics.iter().any(|d| d.feature_id == feat_id);
                            let selected = self.selected_feature == Some(feat_id);

                            ui.horizontal(|ui| {
                                if ui.checkbox(&mut suppressed, "").changed() {
                                    self.push_undo();
                                    self.doc.features[idx].suppressed = suppressed;
                                    need_rebuild = true;
                                }
                                if let Some(fld) = &folder {
                                    ui.label(
                                        RichText::new(format!("[{fld}]"))
                                            .small()
                                            .color(Color32::from_gray(120)),
                                    );
                                }
                                let mut text = RichText::new(format!("{icon} {name}"));
                                if suppressed || rolled_back {
                                    text = text.strikethrough().color(Color32::from_gray(140));
                                } else if has_err {
                                    text = text.color(Color32::from_rgb(200, 40, 40));
                                }
                                if ui.selectable_label(selected, text).clicked() {
                                    self.selected_feature = Some(feat_id);
                                }
                                ui.with_layout(
                                    egui::Layout::right_to_left(egui::Align::Center),
                                    |ui| {
                                        if ui.small_button("x").clicked() {
                                            delete_id = Some(feat_id);
                                        }
                                        if ui
                                            .add_enabled(idx + 1 < feat_count, egui::Button::new("↓").small())
                                            .clicked()
                                        {
                                            move_op = Some((feat_id, idx + 1));
                                        }
                                        if ui
                                            .add_enabled(idx > 0, egui::Button::new("↑").small())
                                            .clicked()
                                        {
                                            move_op = Some((feat_id, idx - 1));
                                        }
                                    },
                                );
                            });
                        }
                        if current_limit == total {
                            ui.colored_label(
                                Color32::from_rgb(200, 140, 10),
                                "────────── Rollback Bar ──────────",
                            );
                        }
                    });

                if let Some((mid, target)) = move_op {
                    self.push_undo();
                    if self.doc.move_feature(mid, target) {
                        need_rebuild = true;
                    }
                }

                if let Some(did) = delete_id {
                    self.push_undo();
                    self.doc.features.retain(|f| f.id != did);
                    if self.selected_feature == Some(did) {
                        self.selected_feature = None;
                    }
                    need_rebuild = true;
                }

                ui.separator();

                // PropertyManager for selected feature
                ui.heading(RichText::new("PropertyManager").size(14.0));
                if let Some(fid) = self.selected_feature {
                    if self.draw_property_manager(ui, fid) {
                        need_rebuild = true;
                    }
                } else {
                    ui.label(
                        RichText::new("Click any feature in the tree to edit its parameters live.")
                            .small()
                            .color(Color32::from_gray(100)),
                    );
                }

                // Diagnostics banner
                if !self.diagnostics.is_empty() {
                    ui.separator();
                    for diag in &self.diagnostics {
                        ui.colored_label(
                            Color32::from_rgb(195, 35, 35),
                            format!("Feature #{}: {}", diag.feature_id, diag.message),
                        );
                    }
                }

                if need_rebuild {
                    self.rebuild();
                }
            });
    }

    fn draw_property_manager(&mut self, ui: &mut egui::Ui, feat_id: FeatureId) -> bool {
        let mut changed = false;
        let selected_edge_now = self.selected_edge;
        let Some(node) = self.doc.feature_mut(feat_id) else {
            return false;
        };

        egui::ScrollArea::vertical()
            .id_salt("prop_mgr_scroll")
            .show(ui, |ui| {
                ui.horizontal(|ui| {
                    ui.label("Name:");
                    ui.text_edit_singleline(&mut node.name);
                });
                ui.add_space(4.0);

                match &mut node.kind {
                    FeatureKind::Sketch { plane, sketch } => {
                        changed |= draw_plane_editor(ui, plane);
                        ui.separator();
                        ui.label(RichText::new("Sketch Entities (mm):").strong());
                        for ent in &mut sketch.entities {
                            match ent {
                                SketchEntity::Circle { id, radius, .. } => {
                                    ui.horizontal(|ui| {
                                        ui.label(format!("Circle #{id} R:"));
                                        let mut dia = *radius * 2.0;
                                        if ui
                                            .add(
                                                egui::DragValue::new(&mut dia)
                                                    .speed(0.5)
                                                    .range(0.5..=1000.0)
                                                    .prefix("Ø ")
                                                    .suffix(" mm"),
                                            )
                                            .changed()
                                        {
                                            *radius = (dia * 0.5).max(0.25);
                                            changed = true;
                                        }
                                    });
                                }
                                SketchEntity::Rectangle {
                                    id,
                                    cx,
                                    cy,
                                    width,
                                    height,
                                    ..
                                } => {
                                    ui.label(RichText::new(format!("Rect #{id}")).strong());
                                    ui.horizontal(|ui| {
                                        ui.label("W:");
                                        changed |= ui
                                            .add(
                                                egui::DragValue::new(width)
                                                    .speed(0.5)
                                                    .range(0.5..=1000.0),
                                            )
                                            .changed();
                                        ui.label("H:");
                                        changed |= ui
                                            .add(
                                                egui::DragValue::new(height)
                                                    .speed(0.5)
                                                    .range(0.5..=1000.0),
                                            )
                                            .changed();
                                    });
                                    ui.horizontal(|ui| {
                                        ui.label("X:");
                                        changed |=
                                            ui.add(egui::DragValue::new(cx).speed(0.5)).changed();
                                        ui.label("Y:");
                                        changed |=
                                            ui.add(egui::DragValue::new(cy).speed(0.5)).changed();
                                    });
                                }
                                _ => {}
                            }
                        }
                    }
                    FeatureKind::ExtrudeBoss {
                        depth_mm,
                        symmetric,
                        reverse,
                        ..
                    } => {
                        ui.horizontal(|ui| {
                            ui.label("Depth:");
                            changed |= ui
                                .add(
                                    egui::DragValue::new(depth_mm)
                                        .speed(0.5)
                                        .range(0.5..=1000.0)
                                        .suffix(" mm"),
                                )
                                .changed();
                        });
                        changed |= ui.checkbox(symmetric, "Mid Plane (Symmetric)").changed();
                        changed |= ui.checkbox(reverse, "Reverse Direction").changed();
                    }
                    FeatureKind::ExtrudeCut {
                        depth_mm,
                        through_all,
                        symmetric,
                        reverse,
                        ..
                    } => {
                        changed |= ui.checkbox(through_all, "Through All").changed();
                        if !*through_all {
                            ui.horizontal(|ui| {
                                ui.label("Depth:");
                                changed |= ui
                                    .add(
                                        egui::DragValue::new(depth_mm)
                                            .speed(0.5)
                                            .range(0.5..=1000.0)
                                            .suffix(" mm"),
                                    )
                                    .changed();
                            });
                            changed |= ui.checkbox(symmetric, "Mid Plane").changed();
                        }
                        changed |= ui.checkbox(reverse, "Reverse Direction").changed();
                    }
                    FeatureKind::HoleWizard {
                        plane,
                        x_mm,
                        y_mm,
                        diameter_mm,
                        depth_mm,
                        through_all,
                        counterbore_dia_mm,
                        counterbore_depth_mm,
                    } => {
                        changed |= draw_plane_editor(ui, plane);
                        ui.horizontal(|ui| {
                            ui.label("ISO Preset:");
                            for (lbl, d, cb_d, cb_h) in [
                                ("M6", 6.6, 11.0, 6.4),
                                ("M8", 9.0, 15.0, 8.6),
                                ("M10", 11.0, 18.0, 10.6),
                                ("M12", 13.5, 20.0, 12.6),
                            ] {
                                if ui.small_button(lbl).clicked() {
                                    *diameter_mm = d;
                                    *counterbore_dia_mm = cb_d;
                                    *counterbore_depth_mm = cb_h;
                                    changed = true;
                                }
                            }
                        });
                        ui.horizontal(|ui| {
                            ui.label("Pos X/Y:");
                            changed |= ui.add(egui::DragValue::new(x_mm).speed(0.5)).changed();
                            changed |= ui.add(egui::DragValue::new(y_mm).speed(0.5)).changed();
                        });
                        ui.horizontal(|ui| {
                            ui.label("Diameter:");
                            changed |= ui
                                .add(
                                    egui::DragValue::new(diameter_mm)
                                        .speed(0.2)
                                        .range(1.0..=200.0)
                                        .suffix(" mm"),
                                )
                                .changed();
                        });
                        changed |= ui.checkbox(through_all, "Through All").changed();
                        if !*through_all {
                            ui.horizontal(|ui| {
                                ui.label("Depth:");
                                changed |= ui
                                    .add(
                                        egui::DragValue::new(depth_mm)
                                            .speed(0.5)
                                            .range(1.0..=500.0)
                                            .suffix(" mm"),
                                    )
                                    .changed();
                            });
                        }
                        ui.horizontal(|ui| {
                            ui.label("C'bore Ø/H:");
                            changed |= ui
                                .add(
                                    egui::DragValue::new(counterbore_dia_mm)
                                        .speed(0.2)
                                        .range(0.0..=250.0),
                                )
                                .changed();
                            changed |= ui
                                .add(
                                    egui::DragValue::new(counterbore_depth_mm)
                                        .speed(0.2)
                                        .range(0.0..=100.0),
                                )
                                .changed();
                        });
                    }
                    FeatureKind::CircularHolePattern {
                        plane,
                        bolt_circle_dia_mm,
                        hole_dia_mm,
                        count,
                        start_angle_deg,
                        depth_mm,
                        through_all,
                    } => {
                        changed |= draw_plane_editor(ui, plane);
                        ui.horizontal(|ui| {
                            ui.label("Bolt Circle Ø:");
                            changed |= ui
                                .add(
                                    egui::DragValue::new(bolt_circle_dia_mm)
                                        .speed(0.5)
                                        .range(5.0..=1000.0)
                                        .suffix(" mm"),
                                )
                                .changed();
                        });
                        ui.horizontal(|ui| {
                            ui.label("Hole Ø:");
                            changed |= ui
                                .add(
                                    egui::DragValue::new(hole_dia_mm)
                                        .speed(0.2)
                                        .range(1.0..=100.0)
                                        .suffix(" mm"),
                                )
                                .changed();
                        });
                        ui.horizontal(|ui| {
                            ui.label("Count:");
                            changed |= ui
                                .add(egui::DragValue::new(count).range(1..=48))
                                .changed();
                            ui.label("Angle:");
                            changed |= ui
                                .add(
                                    egui::DragValue::new(start_angle_deg)
                                        .speed(1.0)
                                        .suffix("°"),
                                )
                                .changed();
                        });
                        changed |= ui.checkbox(through_all, "Through All").changed();
                        if !*through_all {
                            ui.horizontal(|ui| {
                                ui.label("Depth:");
                                changed |= ui
                                    .add(
                                        egui::DragValue::new(depth_mm)
                                            .speed(0.5)
                                            .range(1.0..=500.0)
                                            .suffix(" mm"),
                                    )
                                    .changed();
                            });
                        }
                    }
                    FeatureKind::Fillet {
                        edge_ids,
                        radius_mm,
                        ..
                    } => {
                        ui.horizontal(|ui| {
                            ui.label("Radius:");
                            changed |= ui
                                .add(
                                    egui::DragValue::new(radius_mm)
                                        .speed(0.1)
                                        .range(0.1..=25.0)
                                        .suffix(" mm"),
                                )
                                .changed();
                        });
                        ui.label(
                            RichText::new(if edge_ids.is_empty() {
                                "Edges: ALL valid edges (click an edge in 3D to target specific edges)".into()
                            } else {
                                format!("Selected edges ({}): {:?}", edge_ids.len(), edge_ids)
                            })
                            .small(),
                        );
                        ui.horizontal(|ui| {
                            if selected_edge_now != 0
                                && ui
                                    .small_button(format!("+ Add Edge #{selected_edge_now}"))
                                    .clicked()
                                && !edge_ids.contains(&selected_edge_now)
                            {
                                edge_ids.push(selected_edge_now);
                                changed = true;
                            }
                            if !edge_ids.is_empty() && ui.small_button("Use All Edges").clicked() {
                                edge_ids.clear();
                                changed = true;
                            }
                        });
                    }
                    FeatureKind::Chamfer {
                        edge_ids,
                        distance_mm,
                        ..
                    } => {
                        ui.horizontal(|ui| {
                            ui.label("Distance (45°):");
                            changed |= ui
                                .add(
                                    egui::DragValue::new(distance_mm)
                                        .speed(0.1)
                                        .range(0.1..=25.0)
                                        .suffix(" mm"),
                                )
                                .changed();
                        });
                        ui.label(
                            RichText::new(if edge_ids.is_empty() {
                                "Edges: ALL valid edges".into()
                            } else {
                                format!("Selected edges ({}): {:?}", edge_ids.len(), edge_ids)
                            })
                            .small(),
                        );
                        ui.horizontal(|ui| {
                            if selected_edge_now != 0
                                && ui
                                    .small_button(format!("+ Add Edge #{selected_edge_now}"))
                                    .clicked()
                                && !edge_ids.contains(&selected_edge_now)
                            {
                                edge_ids.push(selected_edge_now);
                                changed = true;
                            }
                            if !edge_ids.is_empty() && ui.small_button("Use All Edges").clicked() {
                                edge_ids.clear();
                                changed = true;
                            }
                        });
                    }
                    FeatureKind::Shell { thickness_mm, .. } => {
                        ui.horizontal(|ui| {
                            ui.label("Wandstärke:");
                            changed |= ui
                                .add(
                                    egui::DragValue::new(thickness_mm)
                                        .speed(0.2)
                                        .range(0.5..=25.0)
                                        .suffix(" mm"),
                                )
                                .changed();
                        });
                    }
                    FeatureKind::LoftConic {
                        bottom_dia_mm,
                        mid_dia_mm,
                        top_dia_mm,
                        height_mm,
                        ruled,
                        ..
                    } => {
                        changed |= ui
                            .add(egui::DragValue::new(bottom_dia_mm).prefix("Unten Ø ").suffix(" mm"))
                            .changed();
                        changed |= ui
                            .add(egui::DragValue::new(mid_dia_mm).prefix("Mitte Ø ").suffix(" mm"))
                            .changed();
                        changed |= ui
                            .add(egui::DragValue::new(top_dia_mm).prefix("Oben Ø ").suffix(" mm"))
                            .changed();
                        changed |= ui
                            .add(egui::DragValue::new(height_mm).prefix("Höhe ").suffix(" mm"))
                            .changed();
                        changed |= ui.checkbox(ruled, "Regelfläche (gerade)").changed();
                    }
                    FeatureKind::RevolveBoss { angle_deg, .. } => {
                        changed |= ui
                            .add(
                                egui::DragValue::new(angle_deg)
                                    .speed(5.0)
                                    .range(10.0..=360.0)
                                    .suffix("°"),
                            )
                            .changed();
                    }
                    FeatureKind::MirrorBody { plane, fuse } => {
                        changed |= draw_plane_editor(ui, plane);
                        changed |= ui.checkbox(fuse, "Mit Original verschmelzen").changed();
                    }
                    FeatureKind::SweepPipe {
                        outer_dia_mm,
                        wall_mm,
                        cut,
                        ..
                    } => {
                        changed |= ui
                            .add(egui::DragValue::new(outer_dia_mm).prefix("Außen-Ø ").suffix(" mm"))
                            .changed();
                        changed |= ui
                            .add(egui::DragValue::new(wall_mm).prefix("Wand ").suffix(" mm"))
                            .changed();
                        changed |= ui.checkbox(cut, "Als Kanal ausschneiden").changed();
                    }
                    FeatureKind::Draft {
                        neutral_plane,
                        angle_deg,
                    } => {
                        changed |= draw_plane_editor(ui, neutral_plane);
                        changed |= ui
                            .add(
                                egui::DragValue::new(angle_deg)
                                    .speed(0.5)
                                    .range(-25.0..=25.0)
                                    .suffix("°"),
                            )
                            .changed();
                    }
                    FeatureKind::LinearPattern {
                        count_x,
                        spacing_x_mm,
                        count_z,
                        spacing_z_mm,
                    } => {
                        changed |= ui.add(egui::DragValue::new(count_x).prefix("X Anz. ").range(1..=10)).changed();
                        changed |= ui.add(egui::DragValue::new(spacing_x_mm).prefix("ΔX ").suffix(" mm")).changed();
                        changed |= ui.add(egui::DragValue::new(count_z).prefix("Z Anz. ").range(1..=10)).changed();
                        changed |= ui.add(egui::DragValue::new(spacing_z_mm).prefix("ΔZ ").suffix(" mm")).changed();
                    }
                    FeatureKind::CircularBodyPattern {
                        count,
                        total_angle_deg,
                        ..
                    } => {
                        changed |= ui.add(egui::DragValue::new(count).prefix("Anz. ").range(1..=24)).changed();
                        changed |= ui.add(egui::DragValue::new(total_angle_deg).prefix("Winkel ").suffix("°")).changed();
                    }
                    FeatureKind::Rib {
                        thickness_mm,
                        height_mm,
                        ..
                    } => {
                        changed |= ui.add(egui::DragValue::new(thickness_mm).prefix("Dicke ").suffix(" mm")).changed();
                        changed |= ui.add(egui::DragValue::new(height_mm).prefix("Höhe ").suffix(" mm")).changed();
                    }
                    FeatureKind::MultiSketchLoft { ruled, .. } => {
                        changed |= ui.checkbox(ruled, "Regelfläche (gerade)").changed();
                    }
                    FeatureKind::ImportedStep { path } => {
                        ui.label(format!("Source: {}", path.display()));
                    }
                    FeatureKind::RefPlane { plane } => {
                        changed |= draw_plane_editor(ui, plane);
                    }
                    FeatureKind::RefAxis { origin, direction } => {
                        ui.label("Ursprung (mm):");
                        ui.horizontal(|ui| {
                            changed |= ui.add(egui::DragValue::new(&mut origin[0]).prefix("X ").speed(0.5)).changed();
                            changed |= ui.add(egui::DragValue::new(&mut origin[1]).prefix("Y ").speed(0.5)).changed();
                            changed |= ui.add(egui::DragValue::new(&mut origin[2]).prefix("Z ").speed(0.5)).changed();
                        });
                        ui.label("Richtung:");
                        ui.horizontal(|ui| {
                            changed |= ui.add(egui::DragValue::new(&mut direction[0]).prefix("X ").speed(0.05)).changed();
                            changed |= ui.add(egui::DragValue::new(&mut direction[1]).prefix("Y ").speed(0.05)).changed();
                            changed |= ui.add(egui::DragValue::new(&mut direction[2]).prefix("Z ").speed(0.05)).changed();
                        });
                    }
                    FeatureKind::RefPoint { position } => {
                        ui.label("Position (mm):");
                        ui.horizontal(|ui| {
                            changed |= ui.add(egui::DragValue::new(&mut position[0]).prefix("X ").speed(0.5)).changed();
                            changed |= ui.add(egui::DragValue::new(&mut position[1]).prefix("Y ").speed(0.5)).changed();
                            changed |= ui.add(egui::DragValue::new(&mut position[2]).prefix("Z ").speed(0.5)).changed();
                        });
                    }
                }
            });

        changed
    }

    fn draw_status_bar(&mut self, ctx: &egui::Context) {
        egui::TopBottomPanel::bottom("status_bar")
            .exact_height(26.0)
            .show(ctx, |ui| {
                ui.horizontal(|ui| {
                    let mode = match self.tool {
                        ViewportTool::Select => "Part Mode",
                        ViewportTool::Measure => "MEASURE MODE (click 2 entities)",
                    };
                    ui.label(RichText::new(mode).strong().small());
                    ui.separator();
                    ui.label(RichText::new(&self.status_toast).small());
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        ui.label(
                            RichText::new(format!("GPU: {}", self.gpu_backend_name))
                                .small()
                                .color(Color32::from_rgb(20, 95, 175)),
                        );
                        ui.separator();
                        ui.label(RichText::new("MMGS").strong().small());
                        ui.separator();
                        ui.label(
                            RichText::new(format!(
                                "Mass: {:.3} kg | Vol: {:.1} cm³ | {}F / {}E | {:.1} ms",
                                self.mass_grams / 1000.0,
                                self.mass_props.volume_mm3 / 1000.0,
                                self.mass_props.num_faces,
                                self.mass_props.num_edges,
                                self.rebuild_ms,
                            ))
                            .small(),
                        );
                    });
                });
            });
    }

    fn draw_viewport(&mut self, ctx: &egui::Context) {
        egui::CentralPanel::default()
            .frame(egui::Frame::NONE)
            .show(ctx, |ui| {
                let rect = ui.max_rect();

                // SolidWorks-inspired light studio vertical gradient backdrop
                let mut mesh = egui::Mesh::default();
                let top_col = Color32::from_rgb(236, 239, 243);
                let bot_col = Color32::from_rgb(255, 255, 255);
                mesh.colored_vertex(rect.left_top(), top_col);
                mesh.colored_vertex(rect.right_top(), top_col);
                mesh.colored_vertex(rect.right_bottom(), bot_col);
                mesh.colored_vertex(rect.left_bottom(), bot_col);
                mesh.add_triangle(0, 1, 2);
                mesh.add_triangle(0, 2, 3);
                ui.painter().add(egui::Shape::mesh(mesh));

                let response = ui.allocate_rect(rect, Sense::click_and_drag());

                // Camera navigation: Middle or Right drag = Orbit, Shift+drag = Pan, Scroll = Zoom
                let shift = ui.input(|i| i.modifiers.shift);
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

                // Live hover & click picking against exact B-Rep faces and edges
                if let Some(pos) = response.hover_pos() {
                    if rect.contains(pos) {
                        let u = (pos.x - rect.left()) / rect.width().max(1.0);
                        let v = (pos.y - rect.top()) / rect.height().max(1.0);
                        let prefer_edges =
                            self.is_editing_edge_feature() || self.tool == ViewportTool::Measure;
                        if let Some(hit) = pick_mesh(
                            &self.mesh,
                            &self.camera,
                            u,
                            v,
                            rect.width(),
                            rect.height(),
                            prefer_edges,
                        ) {
                            self.hover_face = hit.face_id.unwrap_or(0);
                            self.hover_edge = hit.edge_id.unwrap_or(0);

                            if response.clicked_by(egui::PointerButton::Primary) {
                                self.selected_face = self.hover_face;
                                self.selected_edge = self.hover_edge;

                                if self.tool == ViewportTool::Measure {
                                    self.record_measure_pick(hit.face_id, hit.edge_id, hit.hit_point);
                                }
                            }
                        } else {
                            self.hover_face = 0;
                            self.hover_edge = 0;
                            if response.clicked_by(egui::PointerButton::Primary) {
                                self.selected_face = 0;
                                self.selected_edge = 0;
                            }
                        }
                    }
                }

                // Render 3D B-Rep scene via native wgpu callback
                let aspect = rect.width() / rect.height().max(1.0);
                let cb = CadViewportCallback {
                    mesh: self.mesh.clone(),
                    revision: self.mesh_revision,
                    view_proj: self.camera.view_proj(aspect),
                    eye_pos: self.camera.eye().to_array(),
                    base_color: self.doc.material.base_color(),
                    display_mode: self.display_mode,
                    show_grid: self.show_grid,
                    show_planes: self.show_planes,
                    section_enabled: self.section_enabled,
                    section_offset: self.section_offset,
                    hover_face: self.hover_face,
                    selected_face: self.selected_face,
                    hover_edge: self.hover_edge,
                    selected_edge: self.selected_edge,
                };
                ui.painter()
                    .add(egui_wgpu::Callback::new_paint_callback(rect, cb));

                // Floating SolidWorks Heads-Up View Toolbar
                egui::Area::new(egui::Id::new("heads_up_toolbar"))
                    .fixed_pos(rect.center_top() + Vec2::new(-235.0, 10.0))
                    .show(ctx, |ui| {
                        egui::Frame::popup(ui.style())
                            .fill(Color32::from_rgba_unmultiplied(248, 250, 253, 232))
                            .show(ui, |ui| {
                                ui.horizontal(|ui| {
                                    if ui.small_button("Fit (F)").clicked() {
                                        self.camera.fit_bbox(
                                            self.mass_props.bbox_min,
                                            self.mass_props.bbox_max,
                                        );
                                    }
                                    if ui.small_button("Iso").clicked() {
                                        self.camera.set_standard_view(StandardView::Isometric);
                                    }
                                    if ui.small_button("Front").clicked() {
                                        self.camera.set_standard_view(StandardView::Front);
                                    }
                                    if ui.small_button("Top").clicked() {
                                        self.camera.set_standard_view(StandardView::Top);
                                    }
                                    if ui.small_button("Right").clicked() {
                                        self.camera.set_standard_view(StandardView::Right);
                                    }
                                    ui.separator();
                                    let mode_lbl = match self.display_mode {
                                        DisplayMode::ShadedWithEdges => "Shaded+Edges",
                                        DisplayMode::Shaded => "Shaded",
                                        DisplayMode::Wireframe => "Wireframe",
                                    };
                                    if ui.small_button(mode_lbl).clicked() {
                                        self.display_mode = match self.display_mode {
                                            DisplayMode::ShadedWithEdges => DisplayMode::Shaded,
                                            DisplayMode::Shaded => DisplayMode::Wireframe,
                                            DisplayMode::Wireframe => DisplayMode::ShadedWithEdges,
                                        };
                                    }
                                    ui.toggle_value(&mut self.section_enabled, "Section");
                                    ui.toggle_value(&mut self.show_planes, "Planes");
                                    ui.toggle_value(&mut self.show_grid, "Grid");
                                });
                            });
                    });

                // Hover/selection inspector chip (bottom-left of viewport)
                if let Some(info) = self.selection_summary() {
                    ui.painter().text(
                        rect.left_bottom() + Vec2::new(12.0, -14.0),
                        egui::Align2::LEFT_BOTTOM,
                        info,
                        FontId::proportional(12.5),
                        Color32::from_rgb(24, 38, 58),
                    );
                }
            });
    }

    fn record_measure_pick(&mut self, face_id: Option<u32>, edge_id: Option<u32>, pt: Vec3) {
        if self.measure_picks.len() >= 2 {
            self.measure_picks.clear();
        }
        if let Some(eid) = edge_id {
            if let Some(e) = self.mesh.edges.iter().find(|e| e.id == eid) {
                let extra = if e.is_circular {
                    format!(
                        "Circle Ø{:.2} mm (R{:.2} mm) · L={:.2} mm",
                        e.radius_mm * 2.0,
                        e.radius_mm,
                        e.length_mm
                    )
                } else {
                    format!("Length {:.2} mm", e.length_mm)
                };
                self.measure_picks.push(MeasurePick {
                    label: format!("Edge #{eid}"),
                    point: Vec3::from_array(e.midpoint),
                    extra,
                });
                return;
            }
        }
        if let Some(fid) = face_id {
            if let Some(f) = self.mesh.faces.iter().find(|f| f.id == fid) {
                let extra = if f.is_cylindrical {
                    format!("Cylinder Ø{:.2} mm · Area {:.1} mm²", f.radius_mm * 2.0, f.area_mm2)
                } else if f.is_planar {
                    format!("Planar Face · Area {:.1} mm²", f.area_mm2)
                } else {
                    format!("Curved Face · Area {:.1} mm²", f.area_mm2)
                };
                self.measure_picks.push(MeasurePick {
                    label: format!("Face #{fid}"),
                    point: pt,
                    extra,
                });
            }
        }
    }

    fn selection_summary(&self) -> Option<String> {
        let eid = if self.hover_edge != 0 {
            self.hover_edge
        } else {
            self.selected_edge
        };
        if eid != 0 {
            if let Some(e) = self.mesh.edges.iter().find(|e| e.id == eid) {
                return Some(if e.is_circular {
                    format!(
                        "Edge #{} · Circle Ø{:.2} mm (R{:.2} mm) · Length {:.2} mm",
                        e.id,
                        e.radius_mm * 2.0,
                        e.radius_mm,
                        e.length_mm
                    )
                } else {
                    format!("Edge #{} · Length {:.2} mm", e.id, e.length_mm)
                });
            }
        }
        let fid = if self.hover_face != 0 {
            self.hover_face
        } else {
            self.selected_face
        };
        if fid != 0 {
            if let Some(f) = self.mesh.faces.iter().find(|f| f.id == fid) {
                return Some(if f.is_cylindrical {
                    format!(
                        "Face #{} · Cylindrical Ø{:.2} mm · Area {:.1} mm²",
                        f.id,
                        f.radius_mm * 2.0,
                        f.area_mm2
                    )
                } else if f.is_planar {
                    format!("Face #{} · Planar · Area {:.1} mm²", f.id, f.area_mm2)
                } else {
                    format!("Face #{} · B-Rep Surface · Area {:.1} mm²", f.id, f.area_mm2)
                });
            }
        }
        None
    }

    fn draw_modals(&mut self, ctx: &egui::Context) {
        if self.tool == ViewportTool::Measure {
            egui::Window::new("Measure (MMGS)")
                .collapsible(false)
                .resizable(false)
                .anchor(egui::Align2::RIGHT_TOP, Vec2::new(-14.0, 96.0))
                .show(ctx, |ui| {
                    if self.measure_picks.is_empty() {
                        ui.label("Click 1 or 2 faces/edges in the 3D viewport.");
                    } else {
                        for (i, pick) in self.measure_picks.iter().enumerate() {
                            ui.label(
                                RichText::new(format!("{}. {} — {}", i + 1, pick.label, pick.extra))
                                    .strong(),
                            );
                        }
                        if self.measure_picks.len() == 2 {
                            let a = self.measure_picks[0].point;
                            let b = self.measure_picks[1].point;
                            let delta = b - a;
                            ui.separator();
                            ui.label(
                                RichText::new(format!("Distance: {:.3} mm", delta.length()))
                                    .size(15.0)
                                    .strong()
                                    .color(Color32::from_rgb(18, 95, 185)),
                            );
                            ui.label(format!(
                                "ΔX: {:.2} mm   ΔY: {:.2} mm   ΔZ: {:.2} mm",
                                delta.x.abs(),
                                delta.y.abs(),
                                delta.z.abs()
                            ));
                        }
                        if ui.small_button("Clear").clicked() {
                            self.measure_picks.clear();
                        }
                    }
                });
        }

        if self.show_mass_modal {
            let mut open = self.show_mass_modal;
            egui::Window::new("Mass Properties")
                .open(&mut open)
                .resizable(false)
                .show(ctx, |ui| {
                    let mp = self.mass_props;
                    ui.label(RichText::new(self.doc.material.name()).strong());
                    ui.separator();
                    ui.label(format!(
                        "Mass: {:.2} g ({:.4} kg)",
                        self.mass_grams,
                        self.mass_grams / 1000.0
                    ));
                    ui.label(format!(
                        "Volume: {:.2} mm³ ({:.2} cm³)",
                        mp.volume_mm3,
                        mp.volume_mm3 / 1000.0
                    ));
                    ui.label(format!("Surface Area: {:.2} mm²", mp.surface_area_mm2));
                    ui.label(format!(
                        "Center of Mass: ({:.2}, {:.2}, {:.2}) mm",
                        mp.center_of_mass[0], mp.center_of_mass[1], mp.center_of_mass[2]
                    ));
                    ui.label(format!(
                        "Bounding Box: {:.1} × {:.1} × {:.1} mm",
                        mp.bbox_max[0] - mp.bbox_min[0],
                        mp.bbox_max[1] - mp.bbox_min[1],
                        mp.bbox_max[2] - mp.bbox_min[2],
                    ));
                    ui.label(format!(
                        "Topology: {} solids, {} faces, {} edges",
                        mp.num_solids, mp.num_faces, mp.num_edges
                    ));
                });
            self.show_mass_modal = open;
        }

        if self.show_view_popup {
            let mut open = self.show_view_popup;
            egui::Window::new("Orientation (Space)")
                .open(&mut open)
                .collapsible(false)
                .resizable(false)
                .anchor(egui::Align2::CENTER_CENTER, Vec2::ZERO)
                .show(ctx, |ui| {
                    ui.horizontal(|ui| {
                        for (lbl, v) in [
                            ("Front", StandardView::Front),
                            ("Back", StandardView::Back),
                            ("Top", StandardView::Top),
                            ("Bottom", StandardView::Bottom),
                            ("Left", StandardView::Left),
                            ("Right", StandardView::Right),
                            ("Isometric", StandardView::Isometric),
                        ] {
                            if ui.button(lbl).clicked() {
                                self.camera.set_standard_view(v);
                                self.show_view_popup = false;
                            }
                        }
                    });
                });
            self.show_view_popup &= open;
        }
    }
}

fn draw_plane_editor(ui: &mut egui::Ui, plane: &mut PlaneRef) -> bool {
    let mut changed = false;
    ui.horizontal(|ui| {
        ui.label("Plane:");
        for b in [BasePlane::Front, BasePlane::Top, BasePlane::Right] {
            if ui
                .selectable_label(plane.base == b, b.label().trim_end_matches(" Plane"))
                .clicked()
            {
                plane.base = b;
                changed = true;
            }
        }
    });
    ui.horizontal(|ui| {
        ui.label("Offset:");
        changed |= ui
            .add(
                egui::DragValue::new(&mut plane.offset_mm)
                    .speed(0.5)
                    .suffix(" mm"),
            )
            .changed();
        ui.label("Winkel:");
        changed |= ui
            .add(
                egui::DragValue::new(&mut plane.angle_deg)
                    .speed(0.5)
                    .range(-89.0..=89.0)
                    .suffix("°"),
            )
            .changed();
    });
    changed
}

impl eframe::App for HainbuchCadApp {
    fn update(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        // Keyboard shortcuts (SolidWorks muscle memory)
        if !ctx.wants_keyboard_input() {
            ctx.input(|i| {
                if i.key_pressed(egui::Key::Space) {
                    self.show_view_popup = !self.show_view_popup;
                }
                if i.key_pressed(egui::Key::F) {
                    self.camera
                        .fit_bbox(self.mass_props.bbox_min, self.mass_props.bbox_max);
                }
                if i.key_pressed(egui::Key::Escape) {
                    self.tool = ViewportTool::Select;
                    self.show_view_popup = false;
                }
                if i.modifiers.command && i.key_pressed(egui::Key::B) {
                    self.rebuild();
                }
            });
        }

        self.draw_command_ribbon(ctx);
        self.draw_status_bar(ctx);
        self.draw_feature_manager(ctx);
        self.draw_viewport(ctx);
        self.draw_modals(ctx);
    }
}
