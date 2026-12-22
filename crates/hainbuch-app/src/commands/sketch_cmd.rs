//! Interactive Mouse-Driven 2D Sketch Tool State Machine & Intelligent Snap Engine.
//! Supports Line (chain), Centerline (Hilfslinie), 2-Click Rectangle, Center+Radius Circle,
//! 3-Point Arc, 3-Click Ellipse, Multi-Click B-Spline, Slot, Regular Polygon, Point,
//! Smart Dimension, Power Trim, Extend, Split, Drag-Solve, and automatic H/V inference.

use hainbuch_sketch::{
    evaluate_spline_2d, sample_ellipse_points, EntityId, Sketch2D, SketchConstraint, SketchEntity,
};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SketchTool {
    SelectDrag,
    Line,
    Centerline,
    Rectangle2Pt,
    CircleCenterRadius,
    Arc3Pt,
    Ellipse,
    Spline,
    Slot,
    Polygon,
    Point,
    SmartDimension,
    PowerTrim,
    Extend,
    Split,
}

impl SketchTool {
    pub fn label_de(self) -> &'static str {
        match self {
            SketchTool::SelectDrag => "Auswahl",
            SketchTool::Line => "Linie",
            SketchTool::Centerline => "Hilfslinie",
            SketchTool::Rectangle2Pt => "Rechteck",
            SketchTool::CircleCenterRadius => "Kreis",
            SketchTool::Arc3Pt => "Bogen",
            SketchTool::Ellipse => "Ellipse",
            SketchTool::Spline => "B-Spline",
            SketchTool::Slot => "Langloch",
            SketchTool::Polygon => "Polygon",
            SketchTool::Point => "Punkt",
            SketchTool::SmartDimension => "Bemassung",
            SketchTool::PowerTrim => "Trimmen",
            SketchTool::Extend => "Verlaengern",
            SketchTool::Split => "Teilen",
        }
    }

    pub fn tooltip_de(self) -> &'static str {
        match self {
            SketchTool::SelectDrag => "Auswahl & Ziehen (Elemente markieren oder verschieben)",
            SketchTool::Line => "Linienzug zeichnen (2 Klicks pro Segment, Esc beendet Kette)",
            SketchTool::Centerline => "Hilfslinie / Mittellinie (Konstruktionsgeometrie)",
            SketchTool::Rectangle2Pt => "Rechteck ueber 2 Eckpunkte mit H/V-Relationen",
            SketchTool::CircleCenterRadius => "Kreis ueber Mittelpunkt und Radius",
            SketchTool::Arc3Pt => "Kreisbogen ueber Start-, End- und Bogenpunkt (3 Klicks)",
            SketchTool::Ellipse => {
                "Ellipse (1. Klick Zentrum, 2. Klick Hauptachse, 3. Klick Nebenachse)"
            }
            SketchTool::Spline => {
                "B-Spline ueber Kontrollpunkte (Startpunkt schliesst, Rechtsklick/Enter beendet)"
            }
            SketchTool::Slot => "Langloch ueber 2 Mittelpunkte",
            SketchTool::Polygon => {
                "Regelmaessiges Polygon (1. Klick Zentrum, 2. Klick Radius & Winkel)"
            }
            SketchTool::Point => "Einzelnen Skizzenpunkt setzen (1 Klick)",
            SketchTool::SmartDimension => {
                "Intelligente Bemassung (Linienlaenge, Kreisdurchmesser, Punktabstand)"
            }
            SketchTool::PowerTrim => "Segment am naechsten Schnittpunkt trimmen",
            SketchTool::Extend => "Linie bis zur naechsten Begrenzung verlaengern",
            SketchTool::Split => "Linie an Klickposition in zwei Segmente teilen",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SnapKind {
    None,
    Origin,
    Point,
    Midpoint,
    Grid,
    HorizontalInfer,
    VerticalInfer,
}

#[derive(Debug, Clone, Copy)]
pub struct SnapResult {
    pub x: f64,
    pub y: f64,
    pub kind: SnapKind,
    pub point_id: Option<EntityId>,
}

#[derive(Debug, Clone)]
pub struct SmartDimPrompt {
    pub title: String,
    pub entity_a: EntityId,
    pub entity_b: Option<EntityId>,
    pub is_radius: bool,
    pub value_mm: f64,
}

pub struct SketchEditorState {
    pub tool: SketchTool,
    pub grid_snap_enabled: bool,
    pub grid_step_mm: f64,
    pub auto_relations: bool,

    pub zoom: f32,
    pub pan: egui::Vec2,

    /// Pending click points `[x, y]` and optional snapped `EntityId` for multi-click creation tools.
    pub draft_pts: Vec<([f64; 2], Option<EntityId>)>,

    /// Selected entity IDs (single or Shift/Ctrl multi-select for applying constraints).
    pub selected_entities: Vec<EntityId>,
    pub hover_entity: Option<EntityId>,

    /// Active drag target in `SelectDrag` mode.
    pub dragging_entity: Option<EntityId>,
    pub drag_last_mm: Option<[f64; 2]>,

    /// Optional inline numeric popup for Smart Dimension entry.
    pub dim_prompt: Option<SmartDimPrompt>,

    /// Parameters for quick polygon/offset/fillet/chamfer ops.
    pub poly_sides: usize,
    pub poly_radius_mm: f64,
    pub fillet_r_mm: f64,
    pub chamfer_d_mm: f64,
    pub offset_mm: f64,

    /// Local per-action Undo/Redo stacks while `CenterMode::Sketch2D` is active.
    pub sketch_undo_stack: Vec<Sketch2D>,
    pub sketch_redo_stack: Vec<Sketch2D>,
    /// Pre-drag snapshot captured at drag start and pushed to `sketch_undo_stack` on first actual drag motion.
    pub drag_pre_snapshot: Option<Sketch2D>,
    pub drag_undo_committed: bool,
    /// Active solution-branch preservation policy for interactive parametric dimension edits.
    pub branch_policy: hainbuch_sketch::BranchPolicy,
    /// Last user-visible warning when `BranchPolicy::Preserve` rejected an unintended mirror flip.
    pub last_branch_flip_warning: Option<String>,
}

impl Default for SketchEditorState {
    fn default() -> Self {
        Self {
            tool: SketchTool::SelectDrag,
            grid_snap_enabled: true,
            grid_step_mm: 2.0,
            auto_relations: true,
            zoom: 3.4,
            pan: egui::Vec2::ZERO,
            draft_pts: Vec::new(),
            selected_entities: Vec::new(),
            hover_entity: None,
            dragging_entity: None,
            drag_last_mm: None,
            dim_prompt: None,
            poly_sides: 6,
            poly_radius_mm: 25.0,
            fillet_r_mm: 4.0,
            chamfer_d_mm: 3.0,
            offset_mm: 2.0,
            sketch_undo_stack: Vec::new(),
            sketch_redo_stack: Vec::new(),
            drag_pre_snapshot: None,
            drag_undo_committed: false,
            branch_policy: hainbuch_sketch::BranchPolicy::Preserve,
            last_branch_flip_warning: None,
        }
    }
}

impl SketchEditorState {
    /// Resets transient draft state and clears the local per-action Undo/Redo stacks when entering a sketch.
    pub fn reset_for_sketch(&mut self, tool: SketchTool) {
        self.tool = tool;
        self.draft_pts.clear();
        self.selected_entities.clear();
        self.hover_entity = None;
        self.dragging_entity = None;
        self.drag_last_mm = None;
        self.dim_prompt = None;
        self.last_branch_flip_warning = None;
        self.clear_history();
    }

    pub fn clear_history(&mut self) {
        self.sketch_undo_stack.clear();
        self.sketch_redo_stack.clear();
        self.drag_pre_snapshot = None;
        self.drag_undo_committed = false;
    }

    pub fn push_undo_snapshot(&mut self, before: Sketch2D) {
        const MAX_SKETCH_UNDO: usize = 200;
        if self.sketch_undo_stack.len() >= MAX_SKETCH_UNDO {
            self.sketch_undo_stack.remove(0);
        }
        self.sketch_undo_stack.push(before);
        self.sketch_redo_stack.clear();
    }

    pub fn can_undo(&self) -> bool {
        !self.sketch_undo_stack.is_empty()
    }

    pub fn can_redo(&self) -> bool {
        !self.sketch_redo_stack.is_empty()
    }

    /// Pops the most recent `Sketch2D` snapshot inside an open 2D sketch (clean no-op if stack is empty).
    pub fn undo(&mut self, sk: &mut Sketch2D) -> bool {
        let Some(prev) = self.sketch_undo_stack.pop() else {
            return false;
        };
        self.sketch_redo_stack.push(sk.clone());
        *sk = prev;
        self.cancel_draft();
        self.selected_entities
            .retain(|id| sk.entities.iter().any(|e| e.id() == *id));
        sk.solve();
        true
    }

    /// Re-applies the most recently undone `Sketch2D` state inside an open 2D sketch.
    pub fn redo(&mut self, sk: &mut Sketch2D) -> bool {
        let Some(next) = self.sketch_redo_stack.pop() else {
            return false;
        };
        self.sketch_undo_stack.push(sk.clone());
        *sk = next;
        self.cancel_draft();
        self.selected_entities
            .retain(|id| sk.entities.iter().any(|e| e.id() == *id));
        sk.solve();
        true
    }

    pub fn set_tool(&mut self, tool: SketchTool) {
        self.tool = tool;
        self.draft_pts.clear();
        self.dragging_entity = None;
        self.drag_last_mm = None;
        self.drag_pre_snapshot = None;
        self.drag_undo_committed = false;
    }

    pub fn cancel_draft(&mut self) {
        self.draft_pts.clear();
        self.dragging_entity = None;
        self.drag_last_mm = None;
        self.dim_prompt = None;
        self.drag_pre_snapshot = None;
        self.drag_undo_committed = false;
    }

    /// Intelligent CAD Snap Engine: Origin > Existing Point/Center > Line Midpoint > H/V Inference > Grid.
    pub fn find_snap(
        &self,
        sk: &Sketch2D,
        raw_x: f64,
        raw_y: f64,
        snap_radius_mm: f64,
    ) -> SnapResult {
        // 1. Origin snap (0, 0)
        if raw_x.hypot(raw_y) <= snap_radius_mm {
            // Reuse an existing point at (0,0) if present
            let origin_pt = sk.entities.iter().find_map(|e| match *e {
                SketchEntity::Point { id, x, y, .. } if x.hypot(y) < 1e-4 => Some(id),
                _ => None,
            });
            return SnapResult {
                x: 0.0,
                y: 0.0,
                kind: SnapKind::Origin,
                point_id: origin_pt,
            };
        }

        // 2. Existing points (endpoints & circle/arc centers)
        let mut best_pt: Option<(f64, EntityId, [f64; 2])> = None;
        for e in &sk.entities {
            if let SketchEntity::Point { id, x, y, .. } = *e {
                let d = (x - raw_x).hypot(y - raw_y);
                if d <= snap_radius_mm && best_pt.map(|b| d < b.0).unwrap_or(true) {
                    best_pt = Some((d, id, [x, y]));
                }
            }
        }
        if let Some((_, pid, [x, y])) = best_pt {
            return SnapResult {
                x,
                y,
                kind: SnapKind::Point,
                point_id: Some(pid),
            };
        }

        // 3. Line midpoints
        for e in &sk.entities {
            if let SketchEntity::Line { start, end, .. } = *e {
                if let (Some(a), Some(b)) = (sk.point_coords(start), sk.point_coords(end)) {
                    let mx = 0.5 * (a[0] + b[0]);
                    let my = 0.5 * (a[1] + b[1]);
                    if (mx - raw_x).hypot(my - raw_y) <= snap_radius_mm * 0.9 {
                        return SnapResult {
                            x: mx,
                            y: my,
                            kind: SnapKind::Midpoint,
                            point_id: None,
                        };
                    }
                }
            }
        }

        // 4. Horizontal / Vertical inference from previous draft click point
        if let Some(&(prev_xy, _)) = self.draft_pts.last() {
            let dx = (raw_x - prev_xy[0]).abs();
            let dy = (raw_y - prev_xy[1]).abs();
            let tol = snap_radius_mm * 0.85;
            if dy < tol && dx > tol {
                let sx = self.apply_grid(raw_x);
                return SnapResult {
                    x: sx,
                    y: prev_xy[1],
                    kind: SnapKind::HorizontalInfer,
                    point_id: None,
                };
            }
            if dx < tol && dy > tol {
                let sy = self.apply_grid(raw_y);
                return SnapResult {
                    x: prev_xy[0],
                    y: sy,
                    kind: SnapKind::VerticalInfer,
                    point_id: None,
                };
            }
        }

        // 5. Optional Grid snap
        if self.grid_snap_enabled && self.grid_step_mm > 1e-4 {
            let gx = self.apply_grid(raw_x);
            let gy = self.apply_grid(raw_y);
            return SnapResult {
                x: gx,
                y: gy,
                kind: SnapKind::Grid,
                point_id: None,
            };
        }

        SnapResult {
            x: raw_x,
            y: raw_y,
            kind: SnapKind::None,
            point_id: None,
        }
    }

    fn apply_grid(&self, v: f64) -> f64 {
        if self.grid_snap_enabled && self.grid_step_mm > 1e-4 {
            (v / self.grid_step_mm).round() * self.grid_step_mm
        } else {
            v
        }
    }

    /// Hit-tests sketch entities near `(x, y)` in mm (Points have highest priority so endpoints are easy to drag).
    pub fn hit_test_entity(&self, sk: &Sketch2D, x: f64, y: f64, tol_mm: f64) -> Option<EntityId> {
        // Points first
        let mut best_pt: Option<(f64, EntityId)> = None;
        for e in &sk.entities {
            if let SketchEntity::Point {
                id, x: px, y: py, ..
            } = *e
            {
                let d = (px - x).hypot(py - y);
                if d <= tol_mm * 1.15 && best_pt.map(|b| d < b.0).unwrap_or(true) {
                    best_pt = Some((d, id));
                }
            }
        }
        if let Some((_, pid)) = best_pt {
            return Some(pid);
        }

        // Curves / shapes next
        let mut best: Option<(f64, EntityId)> = None;
        for e in &sk.entities {
            let d = match e {
                SketchEntity::Line { start, end, .. } => {
                    match (sk.point_coords(*start), sk.point_coords(*end)) {
                        (Some(a), Some(b)) => dist_pt_seg([x, y], a, b),
                        _ => f64::INFINITY,
                    }
                }
                SketchEntity::Circle { center, radius, .. } => match sk.point_coords(*center) {
                    Some(c) => ((x - c[0]).hypot(y - c[1]) - *radius).abs(),
                    None => f64::INFINITY,
                },
                SketchEntity::Arc {
                    center,
                    start,
                    end,
                    ccw,
                    ..
                } => match (
                    sk.point_coords(*center),
                    sk.point_coords(*start),
                    sk.point_coords(*end),
                ) {
                    (Some(c), Some(a), Some(b)) => {
                        let r = (a[0] - c[0]).hypot(a[1] - c[1]);
                        if r < 1e-9 {
                            f64::INFINITY
                        } else {
                            let start_ang = (a[1] - c[1]).atan2(a[0] - c[0]);
                            let end_ang = (b[1] - c[1]).atan2(b[0] - c[0]);
                            let click_ang = (y - c[1]).atan2(x - c[0]);
                            if point_angle_in_arc_span(click_ang, start_ang, end_ang, *ccw) {
                                ((x - c[0]).hypot(y - c[1]) - r).abs()
                            } else {
                                ((x - a[0]).hypot(y - a[1])).min((x - b[0]).hypot(y - b[1]))
                            }
                        }
                    }
                    _ => f64::INFINITY,
                },
                SketchEntity::Rectangle {
                    cx,
                    cy,
                    width,
                    height,
                    ..
                } => {
                    let hw = *width * 0.5;
                    let hh = *height * 0.5;
                    let corners = [
                        [*cx - hw, *cy - hh],
                        [*cx + hw, *cy - hh],
                        [*cx + hw, *cy + hh],
                        [*cx - hw, *cy + hh],
                    ];
                    (0..4)
                        .map(|k| dist_pt_seg([x, y], corners[k], corners[(k + 1) % 4]))
                        .fold(f64::INFINITY, f64::min)
                }
                SketchEntity::Slot {
                    x1,
                    y1,
                    x2,
                    y2,
                    width,
                    ..
                } => {
                    let d_axis = dist_pt_seg([x, y], [*x1, *y1], [*x2, *y2]);
                    (d_axis - *width * 0.5).abs()
                }
                SketchEntity::Ellipse {
                    center,
                    rx,
                    ry,
                    rotation_rad,
                    ..
                } => match sk.point_coords(*center) {
                    Some(c) => {
                        let pts = sample_ellipse_points(c[0], c[1], *rx, *ry, *rotation_rad, 48);
                        if pts.len() < 2 {
                            f64::INFINITY
                        } else {
                            (0..pts.len())
                                .map(|k| dist_pt_seg([x, y], pts[k], pts[(k + 1) % pts.len()]))
                                .fold(f64::INFINITY, f64::min)
                        }
                    }
                    None => f64::INFINITY,
                },
                SketchEntity::Spline {
                    control_points,
                    closed,
                    ..
                } => {
                    let ctrl: Vec<[f64; 2]> = control_points
                        .iter()
                        .filter_map(|&pid| sk.point_coords(pid))
                        .collect();
                    let sampled = evaluate_spline_2d(&ctrl, *closed, 10);
                    if sampled.len() < 2 {
                        f64::INFINITY
                    } else {
                        let mut min_d = sampled
                            .windows(2)
                            .map(|w| dist_pt_seg([x, y], w[0], w[1]))
                            .fold(f64::INFINITY, f64::min);
                        if *closed && sampled.len() >= 3 {
                            min_d = min_d.min(dist_pt_seg(
                                [x, y],
                                *sampled.last().unwrap(),
                                sampled[0],
                            ));
                        }
                        min_d
                    }
                }
                SketchEntity::Point { .. } => f64::INFINITY,
            };
            if d <= tol_mm && best.map(|b| d < b.0).unwrap_or(true) {
                best = Some((d, e.id()));
            }
        }
        best.map(|(_, id)| id)
    }

    /// Processes a primary click at `(raw_x, raw_y)` in sketch mm coordinates.
    /// Returns `true` if `sk` was modified.
    pub fn handle_click(
        &mut self,
        sk: &mut Sketch2D,
        raw_x: f64,
        raw_y: f64,
        hit_tol_mm: f64,
        additive: bool,
    ) -> bool {
        let before = (!matches!(
            self.tool,
            SketchTool::SelectDrag | SketchTool::SmartDimension
        ))
        .then(|| sk.clone());
        let modified = self.handle_click_inner(sk, raw_x, raw_y, hit_tol_mm, additive);
        if modified {
            if let Some(snap) = before {
                self.push_undo_snapshot(snap);
            }
        }
        modified
    }

    fn handle_click_inner(
        &mut self,
        sk: &mut Sketch2D,
        raw_x: f64,
        raw_y: f64,
        hit_tol_mm: f64,
        additive: bool,
    ) -> bool {
        let snap = self.find_snap(sk, raw_x, raw_y, hit_tol_mm);

        match self.tool {
            SketchTool::SelectDrag => {
                if let Some(eid) = self.hit_test_entity(sk, raw_x, raw_y, hit_tol_mm) {
                    if additive {
                        if let Some(pos) = self.selected_entities.iter().position(|&id| id == eid) {
                            self.selected_entities.remove(pos);
                        } else {
                            self.selected_entities.push(eid);
                        }
                    } else {
                        self.selected_entities = vec![eid];
                    }
                } else if !additive {
                    self.selected_entities.clear();
                }
                false
            }
            SketchTool::Line | SketchTool::Centerline => {
                let is_const = self.tool == SketchTool::Centerline;
                if let Some(&(p0_xy, p0_id)) = self.draft_pts.last() {
                    if (snap.x - p0_xy[0]).hypot(snap.y - p0_xy[1]) < 0.2 {
                        return false;
                    }
                    let start_id = p0_id.unwrap_or_else(|| {
                        let on_origin = p0_xy[0].hypot(p0_xy[1]) < 1e-4;
                        if on_origin {
                            sk.entities
                                .iter()
                                .find_map(|e| match *e {
                                    SketchEntity::Point { id, x, y, .. } if x.hypot(y) < 1e-4 => {
                                        Some(id)
                                    }
                                    _ => None,
                                })
                                .unwrap_or_else(|| sk.add_point(0.0, 0.0, true))
                        } else {
                            sk.add_point(p0_xy[0], p0_xy[1], false)
                        }
                    });
                    let end_id = snap.point_id.unwrap_or_else(|| {
                        sk.add_point(snap.x, snap.y, snap.kind == SnapKind::Origin)
                    });
                    let lid = sk.add_line(start_id, end_id, is_const);
                    if self.auto_relations {
                        if snap.kind == SnapKind::HorizontalInfer {
                            sk.add_constraint(SketchConstraint::Horizontal {
                                id: 0,
                                a: start_id,
                                b: end_id,
                            });
                        } else if snap.kind == SnapKind::VerticalInfer {
                            sk.add_constraint(SketchConstraint::Vertical {
                                id: 0,
                                a: start_id,
                                b: end_id,
                            });
                        }
                    }
                    self.selected_entities = vec![lid];
                    // If user closed loop back onto an existing vertex, end the chain cleanly
                    if snap.point_id.is_some() {
                        self.draft_pts.clear();
                    } else {
                        self.draft_pts = vec![([snap.x, snap.y], Some(end_id))];
                    }
                    true
                } else {
                    // Store 1st-click coordinate/snap in draft state ONLY; allocate endpoints on 2nd click
                    // so Esc, right-click, or tool switch never leaks an orphan Point (+2 DOFs)!
                    self.draft_pts = vec![([snap.x, snap.y], snap.point_id)];
                    false
                }
            }
            SketchTool::Rectangle2Pt => {
                if let Some(&(p0_xy, _)) = self.draft_pts.first() {
                    let w = (snap.x - p0_xy[0]).abs();
                    let h = (snap.y - p0_xy[1]).abs();
                    if w > 0.3 && h > 0.3 {
                        let x0 = p0_xy[0].min(snap.x);
                        let y0 = p0_xy[1].min(snap.y);
                        // Build 4 connected points + 4 lines + H/V relations so Smart Dimensions & Trim work seamlessly!
                        let pa = sk.add_point(x0, y0, x0.hypot(y0) < 1e-4);
                        let pb = sk.add_point(x0 + w, y0, false);
                        let pc = sk.add_point(x0 + w, y0 + h, false);
                        let pd = sk.add_point(x0, y0 + h, false);
                        let l0 = sk.add_line(pa, pb, false);
                        sk.add_line(pb, pc, false);
                        sk.add_line(pc, pd, false);
                        sk.add_line(pd, pa, false);
                        if self.auto_relations {
                            sk.add_constraint(SketchConstraint::Horizontal {
                                id: 0,
                                a: pa,
                                b: pb,
                            });
                            sk.add_constraint(SketchConstraint::Vertical {
                                id: 0,
                                a: pb,
                                b: pc,
                            });
                            sk.add_constraint(SketchConstraint::Horizontal {
                                id: 0,
                                a: pc,
                                b: pd,
                            });
                            sk.add_constraint(SketchConstraint::Vertical {
                                id: 0,
                                a: pd,
                                b: pa,
                            });
                        }
                        self.selected_entities = vec![l0];
                        self.draft_pts.clear();
                        return true;
                    }
                    self.draft_pts.clear();
                    false
                } else {
                    self.draft_pts = vec![([snap.x, snap.y], snap.point_id)];
                    false
                }
            }
            SketchTool::CircleCenterRadius => {
                if let Some(&(c_xy, _)) = self.draft_pts.first() {
                    let r = (snap.x - c_xy[0]).hypot(snap.y - c_xy[1]);
                    if r > 0.25 {
                        let cid = sk.add_circle(c_xy[0], c_xy[1], r, false);
                        if c_xy[0].hypot(c_xy[1]) < 1e-4 {
                            if let Some(SketchEntity::Circle { center, .. }) =
                                sk.entities.iter().find(|e| e.id() == cid)
                            {
                                let center_id = *center;
                                sk.set_point_fixed(center_id, true);
                            }
                        }
                        self.selected_entities = vec![cid];
                        self.draft_pts.clear();
                        return true;
                    }
                    self.draft_pts.clear();
                    false
                } else {
                    self.draft_pts = vec![([snap.x, snap.y], snap.point_id)];
                    false
                }
            }
            SketchTool::Arc3Pt => {
                if self.draft_pts.len() < 2 {
                    self.draft_pts.push(([snap.x, snap.y], snap.point_id));
                    false
                } else {
                    let p1 = self.draft_pts[0].0;
                    let p2 = self.draft_pts[1].0;
                    let pm = [snap.x, snap.y];
                    self.draft_pts.clear();
                    if let Some(aid) =
                        sk.add_arc_3pt(p1[0], p1[1], pm[0], pm[1], p2[0], p2[1], false)
                    {
                        self.selected_entities = vec![aid];
                        true
                    } else {
                        false
                    }
                }
            }
            SketchTool::Ellipse => {
                if self.draft_pts.is_empty() {
                    // 1st click: ellipse center
                    self.draft_pts.push(([snap.x, snap.y], snap.point_id));
                    false
                } else if self.draft_pts.len() == 1 {
                    // 2nd click: major axis endpoint (defines rx & rotation_rad)
                    let c = self.draft_pts[0].0;
                    if (snap.x - c[0]).hypot(snap.y - c[1]) > 0.25 {
                        self.draft_pts.push(([snap.x, snap.y], snap.point_id));
                    }
                    false
                } else {
                    // 3rd click: minor semi-axis radius ry
                    let c = self.draft_pts[0].0;
                    let maj = self.draft_pts[1].0;
                    let dx = maj[0] - c[0];
                    let dy = maj[1] - c[1];
                    let rx = dx.hypot(dy);
                    let rot = dy.atan2(dx);
                    let perp = ((snap.x - c[0]) * (-rot.sin()) + (snap.y - c[1]) * rot.cos()).abs();
                    let ry = if perp > 0.25 {
                        perp
                    } else {
                        (snap.x - c[0]).hypot(snap.y - c[1])
                    };
                    self.draft_pts.clear();
                    if rx > 0.25 && ry > 0.25 {
                        if let Ok(eid) = sk.add_ellipse(c[0], c[1], rx, ry, rot, false) {
                            if c[0].hypot(c[1]) < 1e-4 {
                                if let Some(SketchEntity::Ellipse { center, .. }) =
                                    sk.entities.iter().find(|e| e.id() == eid)
                                {
                                    let center_id = *center;
                                    sk.set_point_fixed(center_id, true);
                                }
                            }
                            self.selected_entities = vec![eid];
                            sk.solve();
                            return true;
                        }
                    }
                    false
                }
            }
            SketchTool::Spline => {
                // Close & commit when clicking back onto the 1st control point with >= 3 points
                if self.draft_pts.len() >= 3 {
                    let first = self.draft_pts[0].0;
                    let d_snap = (snap.x - first[0]).hypot(snap.y - first[1]);
                    let d_raw = (raw_x - first[0]).hypot(raw_y - first[1]);
                    if d_snap <= hit_tol_mm || d_raw <= hit_tol_mm {
                        return self.commit_spline_inner(sk, true);
                    }
                }
                if let Some(&(prev, _)) = self.draft_pts.last() {
                    if (snap.x - prev[0]).hypot(snap.y - prev[1]) < 0.2 {
                        return false;
                    }
                }
                self.draft_pts.push(([snap.x, snap.y], snap.point_id));
                false
            }
            SketchTool::Slot => {
                if let Some(&(p0_xy, _)) = self.draft_pts.first() {
                    if (snap.x - p0_xy[0]).hypot(snap.y - p0_xy[1]) > 0.5 {
                        let sid = sk.add_slot(p0_xy[0], p0_xy[1], snap.x, snap.y, 10.0, false);
                        self.selected_entities = vec![sid];
                        self.draft_pts.clear();
                        return true;
                    }
                    self.draft_pts.clear();
                    false
                } else {
                    self.draft_pts = vec![([snap.x, snap.y], snap.point_id)];
                    false
                }
            }
            SketchTool::Polygon => {
                if let Some(&(c_xy, _)) = self.draft_pts.first() {
                    let dx = snap.x - c_xy[0];
                    let dy = snap.y - c_xy[1];
                    let r = dx.hypot(dy);
                    if r > 0.25 {
                        let sides = self.poly_sides.clamp(3, 24);
                        let base_angle = dy.atan2(dx);
                        let mut pts = Vec::with_capacity(sides);
                        for i in 0..sides {
                            let a =
                                base_angle + (i as f64) * std::f64::consts::TAU / (sides as f64);
                            pts.push(sk.add_point(
                                c_xy[0] + r * a.cos(),
                                c_xy[1] + r * a.sin(),
                                false,
                            ));
                        }
                        let mut lines = Vec::with_capacity(sides);
                        for i in 0..sides {
                            lines.push(sk.add_line(pts[i], pts[(i + 1) % sides], false));
                        }
                        self.selected_entities = lines;
                        self.draft_pts.clear();
                        sk.solve();
                        return true;
                    }
                    self.draft_pts.clear();
                    false
                } else {
                    self.draft_pts = vec![([snap.x, snap.y], snap.point_id)];
                    false
                }
            }
            SketchTool::Point => {
                let pid = sk.add_point(snap.x, snap.y, snap.kind == SnapKind::Origin);
                self.selected_entities = vec![pid];
                self.draft_pts.clear();
                sk.solve();
                true
            }
            SketchTool::SmartDimension => {
                if let Some(eid) = self.hit_test_entity(sk, raw_x, raw_y, hit_tol_mm * 1.25) {
                    if let Some(ent) = sk.entities.iter().find(|e| e.id() == eid).cloned() {
                        let sfx = crate::ui::i18n::active_unit_system().length_suffix();
                        match ent {
                            SketchEntity::Line { start, end, .. } => {
                                if let (Some(a), Some(b)) =
                                    (sk.point_coords(start), sk.point_coords(end))
                                {
                                    let len = (b[0] - a[0]).hypot(b[1] - a[1]);
                                    self.dim_prompt = Some(SmartDimPrompt {
                                        title: format!("Laenge Linie #{eid} ({sfx})"),
                                        entity_a: start,
                                        entity_b: Some(end),
                                        is_radius: false,
                                        value_mm: (len * 100.0).round() / 100.0,
                                    });
                                }
                            }
                            SketchEntity::Circle { radius, .. } => {
                                self.dim_prompt = Some(SmartDimPrompt {
                                    title: format!("Durchmesser Kreis #{eid} ({sfx})"),
                                    entity_a: eid,
                                    entity_b: None,
                                    is_radius: true,
                                    value_mm: (radius * 2.0 * 100.0).round() / 100.0,
                                });
                            }
                            SketchEntity::Point { id, .. } => {
                                if let Some(&prev_pt) = self.selected_entities.first() {
                                    if prev_pt != id {
                                        if let (Some(a), Some(b)) =
                                            (sk.point_coords(prev_pt), sk.point_coords(id))
                                        {
                                            let dist = (b[0] - a[0]).hypot(b[1] - a[1]);
                                            self.dim_prompt = Some(SmartDimPrompt {
                                                title: format!(
                                                    "Abstand P#{prev_pt} - P#{id} ({sfx})"
                                                ),
                                                entity_a: prev_pt,
                                                entity_b: Some(id),
                                                is_radius: false,
                                                value_mm: (dist * 100.0).round() / 100.0,
                                            });
                                            self.selected_entities.clear();
                                        }
                                    }
                                } else {
                                    self.selected_entities = vec![id];
                                }
                            }
                            _ => {}
                        }
                    }
                }
                false
            }
            SketchTool::PowerTrim => {
                if let Some(eid) = self.hit_test_entity(sk, raw_x, raw_y, hit_tol_mm * 1.2) {
                    return sk.trim_segment_at(eid, raw_x, raw_y);
                }
                false
            }
            SketchTool::Extend => {
                if let Some(eid) = self.hit_test_entity(sk, raw_x, raw_y, hit_tol_mm * 1.2) {
                    return sk.extend_line_to_nearest(eid, raw_x, raw_y);
                }
                false
            }
            SketchTool::Split => {
                if let Some(eid) = self.hit_test_entity(sk, raw_x, raw_y, hit_tol_mm * 1.2) {
                    return sk.split_line_at(eid, raw_x, raw_y).is_some();
                }
                false
            }
        }
    }

    /// Commits pending `SketchTool::Spline` control points as either a closed (`>= 3` pts)
    /// or open (`>= 2` pts) interpolating B-Spline entity.
    pub fn commit_spline(&mut self, sk: &mut Sketch2D, closed: bool) -> bool {
        let before = sk.clone();
        if self.commit_spline_inner(sk, closed) {
            self.push_undo_snapshot(before);
            true
        } else {
            false
        }
    }

    fn commit_spline_inner(&mut self, sk: &mut Sketch2D, closed: bool) -> bool {
        let min_pts = if closed { 3 } else { 2 };
        if self.draft_pts.len() < min_pts {
            self.draft_pts.clear();
            return false;
        }
        let pts: Vec<[f64; 2]> = self.draft_pts.iter().map(|(xy, _)| *xy).collect();
        self.draft_pts.clear();
        match sk.add_spline(&pts, closed, false) {
            Ok(sid) => {
                self.selected_entities = vec![sid];
                sk.solve();
                true
            }
            Err(_) => false,
        }
    }

    /// Commits the open Smart Dimension prompt into a real `SketchConstraint` and solves.
    pub fn apply_dim_prompt(&mut self, sk: &mut Sketch2D) -> bool {
        let Some(p) = self.dim_prompt.take() else {
            return false;
        };
        if p.value_mm <= 0.05 {
            return false;
        }
        let before = sk.clone();
        if p.is_radius {
            sk.add_constraint(SketchConstraint::Radius {
                id: 0,
                circle: p.entity_a,
                value: p.value_mm * 0.5,
            });
        } else if let Some(eb) = p.entity_b {
            sk.add_constraint(SketchConstraint::Distance {
                id: 0,
                a: p.entity_a,
                b: eb,
                value: p.value_mm,
            });
        }
        self.push_undo_snapshot(before);
        sk.solve();
        true
    }
}

/// Checks whether angle `ang` (in radians) lies inside the directed arc angular sweep from
/// `start_ang` to `end_ang` (`ccw = true` for counter-clockwise, `ccw = false` for clockwise).
pub fn point_angle_in_arc_span(ang: f64, start_ang: f64, end_ang: f64, ccw: bool) -> bool {
    let tau = std::f64::consts::TAU;
    if ccw {
        let mut span = (end_ang - start_ang).rem_euclid(tau);
        if span < 1e-9 {
            span = tau;
        }
        let rel = (ang - start_ang).rem_euclid(tau);
        rel <= span + 1e-6 || (tau - rel) <= 1e-6
    } else {
        let mut span = (start_ang - end_ang).rem_euclid(tau);
        if span < 1e-9 {
            span = tau;
        }
        let rel = (start_ang - ang).rem_euclid(tau);
        rel <= span + 1e-6 || (tau - rel) <= 1e-6
    }
}

/// Flips `construction: bool` on any selected Line/Circle/Arc/Rectangle/Slot/Ellipse/Spline/Point
/// in `sk` so users can convert any sketch geometry to or from a Hilfslinie with 1 click.
/// Returns the number of entities whose construction flag was toggled.
pub fn toggle_construction_for_entities(sk: &mut Sketch2D, ids: &[EntityId]) -> usize {
    let mut toggled = 0usize;
    let mut seen = Vec::with_capacity(ids.len());
    for &eid in ids {
        if seen.contains(&eid) {
            continue;
        }
        seen.push(eid);
        if sk.toggle_construction(eid).is_some() {
            toggled += 1;
        }
    }
    if toggled > 0 {
        sk.solve();
    }
    toggled
}

fn dist_pt_seg(p: [f64; 2], a: [f64; 2], b: [f64; 2]) -> f64 {
    let ab = [b[0] - a[0], b[1] - a[1]];
    let len2 = ab[0] * ab[0] + ab[1] * ab[1];
    if len2 < 1e-10 {
        return (p[0] - a[0]).hypot(p[1] - a[1]);
    }
    let t = (((p[0] - a[0]) * ab[0] + (p[1] - a[1]) * ab[1]) / len2).clamp(0.0, 1.0);
    let proj = [a[0] + t * ab[0], a[1] + t * ab[1]];
    (p[0] - proj[0]).hypot(p[1] - proj[1])
}

#[cfg(test)]
mod tests {
    use super::*;
    use hainbuch_sketch::SolveStatus;

    #[test]
    fn interactive_2click_rect_smart_dim_achieves_fully_defined_sketch() {
        let mut sk = Sketch2D::new();
        let mut ed = SketchEditorState::default();
        ed.set_tool(SketchTool::Rectangle2Pt);

        // Click 1 at origin (0,0) -> snaps to Origin & fixes corner!
        assert!(!ed.handle_click(&mut sk, 0.2, -0.1, 2.0, false));
        // Click 2 at (60, 40) -> creates 4 lines + H/V relations
        assert!(ed.handle_click(&mut sk, 60.0, 40.0, 2.0, false));
        assert_eq!(sk.extract_profiles().len(), 1);

        // Apply Smart Dimension on bottom line (60 mm) and right line (40 mm)
        ed.set_tool(SketchTool::SmartDimension);
        ed.handle_click(&mut sk, 30.0, 0.0, 2.5, false);
        assert!(ed.dim_prompt.is_some());
        ed.dim_prompt.as_mut().unwrap().value_mm = 75.0;
        assert!(ed.apply_dim_prompt(&mut sk));

        ed.handle_click(&mut sk, 75.0, 20.0, 2.5, false);
        assert!(ed.dim_prompt.is_some());
        ed.dim_prompt.as_mut().unwrap().value_mm = 45.0;
        assert!(ed.apply_dim_prompt(&mut sk));

        let rep = sk.solve();
        assert_eq!(rep.status, SolveStatus::FullyDefined);
        assert_eq!(rep.degrees_of_freedom, 0);
    }

    #[test]
    fn sketch_tool_point_adds_point_on_single_click() {
        let mut sk = Sketch2D::new();
        let mut ed = SketchEditorState::default();
        ed.set_tool(SketchTool::Point);
        assert_eq!(SketchTool::Point.label_de(), "Punkt");

        assert!(ed.handle_click(&mut sk, 12.0, -8.0, 1.5, false));
        assert_eq!(ed.selected_entities.len(), 1);
        let pid = ed.selected_entities[0];
        let coords = sk.point_coords(pid).expect("point created");
        assert!((coords[0] - 12.0).abs() < 1e-6);
        assert!((coords[1] + 8.0).abs() < 1e-6);
    }

    #[test]
    fn sketch_tool_polygon_creates_oriented_closed_ngon() {
        let mut sk = Sketch2D::new();
        let mut ed = SketchEditorState {
            poly_sides: 6,
            ..Default::default()
        };
        ed.set_tool(SketchTool::Polygon);
        assert_eq!(SketchTool::Polygon.label_de(), "Polygon");

        // 1st click sets center
        assert!(!ed.handle_click(&mut sk, 10.0, 20.0, 1.5, false));
        // 2nd click sets radius=20mm and angle=90 deg
        assert!(ed.handle_click(&mut sk, 10.0, 40.0, 1.5, false));

        assert_eq!(ed.selected_entities.len(), 6);
        assert_eq!(
            sk.extract_profiles().len(),
            1,
            "regular hexagon must form 1 closed loop"
        );
        // Verify first vertex lies at (10, 40) matching the 2nd click orientation
        let has_top_vertex = sk.entities.iter().any(|e| match *e {
            SketchEntity::Point { x, y, .. } => (x - 10.0).abs() < 1e-4 && (y - 40.0).abs() < 1e-4,
            _ => false,
        });
        assert!(
            has_top_vertex,
            "polygon should respect 2nd click orientation"
        );
    }

    #[test]
    fn sketch_tool_centerline_creates_construction_hilfslinie() {
        let mut sk = Sketch2D::new();
        let mut ed = SketchEditorState::default();
        ed.set_tool(SketchTool::Centerline);
        assert_eq!(SketchTool::Centerline.label_de(), "Hilfslinie");
        assert!(SketchTool::Centerline
            .tooltip_de()
            .contains("Hilfslinie / Mittellinie"));

        assert!(!ed.handle_click(&mut sk, 0.0, 0.0, 1.5, false));
        assert!(ed.handle_click(&mut sk, 50.0, 0.0, 1.5, false));
        let line_id = ed.selected_entities[0];
        let ent = sk
            .entities
            .iter()
            .find(|e| e.id() == line_id)
            .expect("centerline entity");
        assert!(
            matches!(
                ent,
                SketchEntity::Line {
                    construction: true,
                    ..
                }
            ),
            "Centerline must create a construction line"
        );
        assert!(ent.is_construction());
    }

    #[test]
    fn toggle_construction_for_entities_flips_all_supported_kinds() {
        let mut sk = Sketch2D::new();
        let p0 = sk.add_point(0.0, 0.0, true);
        let p1 = sk.add_point(30.0, 0.0, false);
        let line = sk.add_line(p0, p1, false);
        let circle = sk.add_circle(10.0, 10.0, 8.0, false);
        let rect = sk.add_rectangle(20.0, 20.0, 12.0, 8.0, false);
        let slot = sk.add_slot(0.0, 15.0, 20.0, 15.0, 6.0, false);
        let arc = sk
            .add_arc_3pt(0.0, 0.0, 5.0, 5.0, 10.0, 0.0, false)
            .expect("arc");

        let ids = [p0, line, circle, rect, slot, arc, line, 999_999];
        let count = toggle_construction_for_entities(&mut sk, &ids);
        assert_eq!(
            count, 6,
            "should toggle 6 distinct valid entities once each"
        );

        for &eid in &[p0, line, circle, rect, slot, arc] {
            let ent = sk.entities.iter().find(|e| e.id() == eid).unwrap();
            assert!(
                ent.is_construction(),
                "entity {eid} should now be construction"
            );
        }

        // Toggle back to solid profile geometry
        let back = toggle_construction_for_entities(&mut sk, &[line, circle]);
        assert_eq!(back, 2);
        assert!(!sk
            .entities
            .iter()
            .find(|e| e.id() == line)
            .unwrap()
            .is_construction());
        assert!(!sk
            .entities
            .iter()
            .find(|e| e.id() == circle)
            .unwrap()
            .is_construction());
    }

    #[test]
    fn sketch_tool_ellipse_3click_and_toggle_construction() {
        let mut sk = Sketch2D::new();
        let mut ed = SketchEditorState {
            grid_snap_enabled: false,
            ..Default::default()
        };
        ed.set_tool(SketchTool::Ellipse);
        assert_eq!(SketchTool::Ellipse.label_de(), "Ellipse");

        // 1st click: center (10, 5)
        assert!(!ed.handle_click(&mut sk, 10.0, 5.0, 1.5, false));
        // 2nd click: major axis point (30, 5) -> rx = 20, rot = 0
        assert!(!ed.handle_click(&mut sk, 30.0, 5.0, 1.5, false));
        // 3rd click: minor radius point (10, 17) -> ry = 12
        assert!(ed.handle_click(&mut sk, 10.0, 17.0, 1.5, false));

        assert_eq!(ed.selected_entities.len(), 1);
        let eid = ed.selected_entities[0];
        let ent = sk.entities.iter().find(|e| e.id() == eid).expect("ellipse");
        match ent {
            SketchEntity::Ellipse {
                rx,
                ry,
                rotation_rad,
                construction,
                ..
            } => {
                assert!((*rx - 20.0).abs() < 1e-6);
                assert!((*ry - 12.0).abs() < 1e-6);
                assert!(rotation_rad.abs() < 1e-6);
                assert!(!*construction);
            }
            other => panic!("expected Ellipse, got {other:?}"),
        }
        assert_eq!(
            sk.extract_profiles().len(),
            1,
            "non-construction ellipse must extract as 1 closed profile"
        );
        // Hit-test along ellipse boundary at (30, 5)
        assert_eq!(ed.hit_test_entity(&sk, 30.0, 5.0, 1.5), Some(eid));

        // Toggle construction flag cleanly on Ellipse
        assert_eq!(toggle_construction_for_entities(&mut sk, &[eid]), 1);
        assert!(sk
            .entities
            .iter()
            .find(|e| e.id() == eid)
            .unwrap()
            .is_construction());
        assert_eq!(toggle_construction_for_entities(&mut sk, &[eid]), 1);
        assert!(!sk
            .entities
            .iter()
            .find(|e| e.id() == eid)
            .unwrap()
            .is_construction());
    }

    #[test]
    fn sketch_tool_spline_closed_creation_open_commit_and_toggle_construction() {
        let mut sk = Sketch2D::new();
        let mut ed = SketchEditorState {
            grid_snap_enabled: false,
            ..Default::default()
        };
        ed.set_tool(SketchTool::Spline);
        assert_eq!(SketchTool::Spline.label_de(), "B-Spline");

        // Place 4 control points, then click near 1st point to close & commit
        assert!(!ed.handle_click(&mut sk, 0.0, 0.0, 2.0, false));
        assert!(!ed.handle_click(&mut sk, 30.0, 5.0, 2.0, false));
        assert!(!ed.handle_click(&mut sk, 25.0, 35.0, 2.0, false));
        assert!(!ed.handle_click(&mut sk, -5.0, 25.0, 2.0, false));
        assert!(ed.handle_click(&mut sk, 0.4, -0.3, 2.0, false));

        assert_eq!(ed.selected_entities.len(), 1);
        let sid = ed.selected_entities[0];
        let ent = sk.entities.iter().find(|e| e.id() == sid).expect("spline");
        assert!(matches!(
            ent,
            SketchEntity::Spline {
                closed: true,
                construction: false,
                ..
            }
        ));
        assert_eq!(
            sk.extract_profiles().len(),
            1,
            "closed non-construction spline must extract as 1 closed profile"
        );

        // Toggle construction flag cleanly on Spline
        assert_eq!(toggle_construction_for_entities(&mut sk, &[sid]), 1);
        assert!(sk
            .entities
            .iter()
            .find(|e| e.id() == sid)
            .unwrap()
            .is_construction());

        // Open spline via commit_spline(&mut sk, false)
        assert!(!ed.handle_click(&mut sk, 40.0, 0.0, 2.0, false));
        assert!(!ed.handle_click(&mut sk, 55.0, 15.0, 2.0, false));
        assert!(!ed.handle_click(&mut sk, 70.0, 5.0, 2.0, false));
        assert!(ed.commit_spline(&mut sk, false));
        let open_id = ed.selected_entities[0];
        assert!(matches!(
            sk.entities.iter().find(|e| e.id() == open_id).unwrap(),
            SketchEntity::Spline { closed: false, .. }
        ));
    }

    #[test]
    fn line_and_centerline_first_click_cancel_never_leaks_orphan_point_or_dofs() {
        let mut sk = Sketch2D::new();
        let mut ed = SketchEditorState {
            grid_snap_enabled: false,
            ..Default::default()
        };

        // 1st click of Line -> draft_pts holds coordinate without mutating Sketch2D
        ed.set_tool(SketchTool::Line);
        assert!(!ed.handle_click(&mut sk, 15.0, 25.0, 1.5, false));
        assert!(
            sk.entities.is_empty(),
            "1st click must NOT allocate an uncommitted SketchEntity::Point"
        );
        assert_eq!(sk.solve().degrees_of_freedom, 0);

        // Esc / cancel_draft leaves 0 entities and 0 DOFs
        ed.cancel_draft();
        assert!(sk.entities.is_empty());
        assert!(!ed.can_undo());

        // Same for Centerline followed by tool switch
        ed.set_tool(SketchTool::Centerline);
        assert!(!ed.handle_click(&mut sk, -10.0, 5.0, 1.5, false));
        assert!(sk.entities.is_empty());
        ed.set_tool(SketchTool::Line);
        assert!(sk.entities.is_empty());

        // Completing a 2-click line allocates both points + line atomically and pushes 1 undo step
        assert!(!ed.handle_click(&mut sk, 0.0, 0.0, 1.5, false));
        assert!(sk.entities.is_empty());
        assert!(ed.handle_click(&mut sk, 40.0, 0.0, 1.5, false));
        assert_eq!(sk.entities.len(), 3);
        assert!(ed.can_undo());
    }

    #[test]
    fn arc_hit_testing_checks_ccw_angular_span_and_rejects_opposite_side_of_circle() {
        let mut sk = Sketch2D::new();
        // Upper 180-deg semicircle centered at (0,0) with R=20 from (20,0) through (0,20) to (-20,0)
        let arc_id = sk
            .add_arc_3pt(20.0, 0.0, 0.0, 20.0, -20.0, 0.0, false)
            .expect("upper semicircle");
        let ed = SketchEditorState::default();

        // Point on upper arc at 90 deg -> hits arc!
        assert_eq!(ed.hit_test_entity(&sk, 0.0, 20.2, 1.5), Some(arc_id));
        // Point on upper-right arc at 45 deg -> hits arc!
        let r45 = 20.0 * std::f64::consts::FRAC_1_SQRT_2;
        assert_eq!(ed.hit_test_entity(&sk, r45, r45, 1.5), Some(arc_id));
        // Point on opposite bottom side of the 360-deg circle (0, -20) -> MUST NOT hit upper arc!
        assert_eq!(
            ed.hit_test_entity(&sk, 0.0, -20.0, 1.5),
            None,
            "click outside arc angular span [0, pi] must NOT hit the arc"
        );
    }

    #[test]
    fn sketch_editor_local_undo_redo_stack_restores_per_action_states() {
        let mut sk = Sketch2D::new();
        let mut ed = SketchEditorState::default();
        ed.reset_for_sketch(SketchTool::CircleCenterRadius);

        assert!(!ed.handle_click(&mut sk, 0.0, 0.0, 1.5, false)); // center draft
        assert!(ed.handle_click(&mut sk, 15.0, 0.0, 1.5, false));
        let after_circle = sk.entities.len();
        assert!(after_circle >= 1);

        ed.set_tool(SketchTool::Point);
        assert!(ed.handle_click(&mut sk, 30.0, 10.0, 1.5, false));
        let after_pt = sk.entities.len();
        assert_eq!(after_pt, after_circle + 1);

        // Undo Point -> back to Circle only
        assert!(ed.undo(&mut sk));
        assert_eq!(sk.entities.len(), after_circle);
        assert!(ed.can_redo());

        // Undo Circle -> back to empty sketch
        assert!(ed.undo(&mut sk));
        assert!(sk.entities.is_empty());

        // Extra Undo on empty stack -> clean no-op (returns false)
        assert!(!ed.undo(&mut sk));
        assert!(sk.entities.is_empty());

        // Redo Circle + Redo Point
        assert!(ed.redo(&mut sk));
        assert_eq!(sk.entities.len(), after_circle);
        assert!(ed.redo(&mut sk));
        assert_eq!(sk.entities.len(), after_pt);
    }
}
