//! Pure-Rust industrial 2D parametric sketch model, iterative Gauss-Newton/LM constraint solver,
//! sketch editing ops (Offset, Mirror, Trim), and exact closed-profile extraction (including
//! analytical circles, arcs, slots, and polygons) for OpenCASCADE B-Rep modeling.

mod ad;

use ad::{Dual, Real, NV};
use serde::{Deserialize, Serialize};
use std::collections::{HashMap, HashSet};
use thiserror::Error;

pub type EntityId = u32;
pub type ConstraintId = u32;

/// Maximum valid coordinate/dimension magnitude in mm (1 km). Prevents floating-point blowups.
pub const MAX_SKETCH_DIM_MM: f64 = 1_000_000.0;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum SolveStatus {
    /// Sketch has remaining degrees of freedom (SolidWorks blue).
    UnderDefined,
    /// Sketch is fully constrained (SolidWorks black).
    FullyDefined,
    /// Sketch is consistent (max residual <= tol), but has redundant constraints (rank < m).
    OverDefined,
    /// Constraints contradict each other (residual > tol with redundant equations).
    Inconsistent,
    /// Numerical solver did not converge despite non-redundant constraints.
    NotConverged,
}

#[derive(Debug, Error)]
pub enum SketchError {
    #[error("Referenced entity {0} not found")]
    MissingEntity(EntityId),
    #[error("No closed 2D profiles found in sketch")]
    NoClosedProfiles,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub enum SketchEntity {
    Point {
        id: EntityId,
        x: f64,
        y: f64,
        fixed: bool,
        construction: bool,
    },
    Line {
        id: EntityId,
        start: EntityId,
        end: EntityId,
        construction: bool,
    },
    Circle {
        id: EntityId,
        center: EntityId,
        radius: f64,
        construction: bool,
    },
    /// Circular arc defined by center point, start point, end point, and winding (`ccw`).
    Arc {
        id: EntityId,
        center: EntityId,
        start: EntityId,
        end: EntityId,
        ccw: bool,
        construction: bool,
    },
    Rectangle {
        id: EntityId,
        cx: f64,
        cy: f64,
        width: f64,
        height: f64,
        construction: bool,
    },
    /// Stadium / obround slot (Langloch) between two center points `(x1,y1)-(x2,y2)` with `width` (diameter).
    Slot {
        id: EntityId,
        x1: f64,
        y1: f64,
        x2: f64,
        y2: f64,
        width: f64,
        construction: bool,
    },
}

impl SketchEntity {
    pub fn id(&self) -> EntityId {
        match self {
            SketchEntity::Point { id, .. }
            | SketchEntity::Line { id, .. }
            | SketchEntity::Circle { id, .. }
            | SketchEntity::Arc { id, .. }
            | SketchEntity::Rectangle { id, .. }
            | SketchEntity::Slot { id, .. } => *id,
        }
    }

    pub fn is_construction(&self) -> bool {
        match self {
            SketchEntity::Point { construction, .. }
            | SketchEntity::Line { construction, .. }
            | SketchEntity::Circle { construction, .. }
            | SketchEntity::Arc { construction, .. }
            | SketchEntity::Rectangle { construction, .. }
            | SketchEntity::Slot { construction, .. } => *construction,
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub enum SketchConstraint {
    Fixed {
        id: ConstraintId,
        point: EntityId,
        x: f64,
        y: f64,
    },
    Coincident {
        id: ConstraintId,
        a: EntityId,
        b: EntityId,
    },
    Horizontal {
        id: ConstraintId,
        a: EntityId,
        b: EntityId,
    },
    Vertical {
        id: ConstraintId,
        a: EntityId,
        b: EntityId,
    },
    Distance {
        id: ConstraintId,
        a: EntityId,
        b: EntityId,
        value: f64,
    },
    HorizontalDistance {
        id: ConstraintId,
        a: EntityId,
        b: EntityId,
        value: f64,
    },
    VerticalDistance {
        id: ConstraintId,
        a: EntityId,
        b: EntityId,
        value: f64,
    },
    Radius {
        id: ConstraintId,
        circle: EntityId,
        value: f64,
    },
    Parallel {
        id: ConstraintId,
        line_a: EntityId,
        line_b: EntityId,
    },
    Perpendicular {
        id: ConstraintId,
        line_a: EntityId,
        line_b: EntityId,
    },
    EqualLength {
        id: ConstraintId,
        line_a: EntityId,
        line_b: EntityId,
    },
    EqualRadius {
        id: ConstraintId,
        circle_a: EntityId,
        circle_b: EntityId,
    },
    Concentric {
        id: ConstraintId,
        circle_a: EntityId,
        circle_b: EntityId,
    },
    TangentLineCircle {
        id: ConstraintId,
        line: EntityId,
        circle: EntityId,
    },
    /// Point `a` and point `b` symmetric across the line `axis_line` (e.g. a construction centerline).
    Symmetric {
        id: ConstraintId,
        a: EntityId,
        b: EntityId,
        axis_line: EntityId,
    },
    /// Angle between two lines in degrees.
    Angle {
        id: ConstraintId,
        line_a: EntityId,
        line_b: EntityId,
        angle_deg: f64,
    },
}

impl SketchConstraint {
    pub fn id(&self) -> ConstraintId {
        match self {
            SketchConstraint::Fixed { id, .. }
            | SketchConstraint::Coincident { id, .. }
            | SketchConstraint::Horizontal { id, .. }
            | SketchConstraint::Vertical { id, .. }
            | SketchConstraint::Distance { id, .. }
            | SketchConstraint::HorizontalDistance { id, .. }
            | SketchConstraint::VerticalDistance { id, .. }
            | SketchConstraint::Radius { id, .. }
            | SketchConstraint::Parallel { id, .. }
            | SketchConstraint::Perpendicular { id, .. }
            | SketchConstraint::EqualLength { id, .. }
            | SketchConstraint::EqualRadius { id, .. }
            | SketchConstraint::Concentric { id, .. }
            | SketchConstraint::TangentLineCircle { id, .. }
            | SketchConstraint::Symmetric { id, .. }
            | SketchConstraint::Angle { id, .. } => *id,
        }
    }
}

/// Segment inside a mixed analytical wire (exact line or exact 3-point circular arc).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub enum WireSegment2D {
    Line {
        start: [f64; 2],
        end: [f64; 2],
    },
    /// Exact circular arc defined by start, interior point on arc (`mid`), and end.
    Arc3Pt {
        start: [f64; 2],
        mid: [f64; 2],
        end: [f64; 2],
    },
}

/// Extracted 2D closed profile ready for B-Rep wire construction in OpenCASCADE.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub enum ClosedProfile2D {
    Circle {
        entity_id: EntityId,
        cx: f64,
        cy: f64,
        radius: f64,
    },
    Polygon {
        entity_ids: Vec<EntityId>,
        points: Vec<[f64; 2]>,
    },
    /// Analytical mixed line + circular arc loop (e.g. Slots / Langlöcher & Arc-bounded sketches).
    WireLoop {
        entity_ids: Vec<EntityId>,
        segments: Vec<WireSegment2D>,
    },
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SolveReport {
    pub status: SolveStatus,
    pub degrees_of_freedom: i32,
    pub max_residual: f64,
    pub iterations: usize,
    pub entity_status: HashMap<EntityId, SolveStatus>,
    #[serde(default)]
    pub rank: usize,
    #[serde(default)]
    pub num_variables: usize,
    #[serde(default)]
    pub num_equations: usize,
    #[serde(default)]
    pub redundant_equations: usize,
    #[serde(default)]
    pub conflicting_constraints: Vec<ConstraintId>,
    #[serde(default)]
    pub redundant_constraints: Vec<ConstraintId>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Sketch2D {
    pub entities: Vec<SketchEntity>,
    pub constraints: Vec<SketchConstraint>,
    next_entity_id: EntityId,
    next_constraint_id: ConstraintId,
}

impl Default for Sketch2D {
    fn default() -> Self {
        Self::new()
    }
}

impl Sketch2D {
    pub fn new() -> Self {
        Self {
            entities: Vec::new(),
            constraints: Vec::new(),
            next_entity_id: 1,
            next_constraint_id: 1,
        }
    }

    pub fn add_point(&mut self, x: f64, y: f64, fixed: bool) -> EntityId {
        let id = self.next_entity_id;
        self.next_entity_id += 1;
        self.entities.push(SketchEntity::Point {
            id,
            x,
            y,
            fixed,
            construction: false,
        });
        id
    }

    pub fn add_line(&mut self, start: EntityId, end: EntityId, construction: bool) -> EntityId {
        let id = self.next_entity_id;
        self.next_entity_id += 1;
        self.entities.push(SketchEntity::Line {
            id,
            start,
            end,
            construction,
        });
        id
    }

    pub fn add_circle(&mut self, cx: f64, cy: f64, radius: f64, construction: bool) -> EntityId {
        let center = self.add_point(cx, cy, false);
        let id = self.next_entity_id;
        self.next_entity_id += 1;
        let r = if radius.is_finite() { radius.max(0.05) } else { radius };
        self.entities.push(SketchEntity::Circle {
            id,
            center,
            radius: r,
            construction,
        });
        id
    }

    pub fn add_arc(
        &mut self,
        center: EntityId,
        start: EntityId,
        end: EntityId,
        ccw: bool,
        construction: bool,
    ) -> EntityId {
        let id = self.next_entity_id;
        self.next_entity_id += 1;
        self.entities.push(SketchEntity::Arc {
            id,
            center,
            start,
            end,
            ccw,
            construction,
        });
        id
    }

    pub fn add_rectangle(
        &mut self,
        cx: f64,
        cy: f64,
        width: f64,
        height: f64,
        construction: bool,
    ) -> EntityId {
        let id = self.next_entity_id;
        self.next_entity_id += 1;
        let w = if width.is_finite() { width.max(0.1) } else { width };
        let h = if height.is_finite() { height.max(0.1) } else { height };
        self.entities.push(SketchEntity::Rectangle {
            id,
            cx,
            cy,
            width: w,
            height: h,
            construction,
        });
        id
    }

    pub fn add_slot(
        &mut self,
        x1: f64,
        y1: f64,
        x2: f64,
        y2: f64,
        width: f64,
        construction: bool,
    ) -> EntityId {
        let id = self.next_entity_id;
        self.next_entity_id += 1;
        let w = if width.is_finite() { width.max(0.2) } else { width };
        self.entities.push(SketchEntity::Slot {
            id,
            x1,
            y1,
            x2,
            y2,
            width: w,
            construction,
        });
        id
    }

    /// Strict geometric & numerical input validation before solving or extruding.
    /// Catches NaN/Infinity, zero/negative dimensions, excessive coordinates, and stale entity IDs.
    pub fn validate_inputs(&self) -> Vec<String> {
        let mut errs = Vec::new();
        let ok_coord = |v: f64| v.is_finite() && v.abs() <= MAX_SKETCH_DIM_MM;
        let ok_pos = |v: f64| v.is_finite() && v > 1e-4 && v <= MAX_SKETCH_DIM_MM;

        let mut points: HashSet<EntityId> = HashSet::new();
        let mut lines: HashSet<EntityId> = HashSet::new();
        let mut circles: HashSet<EntityId> = HashSet::new();

        for ent in &self.entities {
            match *ent {
                SketchEntity::Point { id, .. } => {
                    points.insert(id);
                }
                SketchEntity::Line { id, .. } => {
                    lines.insert(id);
                }
                SketchEntity::Circle { id, .. } => {
                    circles.insert(id);
                }
                _ => {}
            }
        }

        for ent in &self.entities {
            match *ent {
                SketchEntity::Point { id, x, y, .. } => {
                    if !ok_coord(x) || !ok_coord(y) {
                        errs.push(format!("Punkt #{id} hat ungültige Koordinaten ({x}, {y})"));
                    }
                }
                SketchEntity::Line { id, start, end, .. } => {
                    if start == end {
                        errs.push(format!("Linie #{id} hat identische Start- und Endpunkte (#{start})"));
                    }
                    if !points.contains(&start) || !points.contains(&end) {
                        errs.push(format!("Linie #{id} verweist auf fehlenden Punkt (#{start} -> #{end})"));
                    }
                }
                SketchEntity::Circle { id, center, radius, .. } => {
                    if !points.contains(&center) {
                        errs.push(format!("Kreis #{id} verweist auf fehlenden Mittelpunkt #{center}"));
                    }
                    if !ok_pos(radius) {
                        errs.push(format!("Kreis #{id} hat ungültigen Radius ({radius})"));
                    }
                }
                SketchEntity::Arc { id, center, start, end, .. } => {
                    if !points.contains(&center) || !points.contains(&start) || !points.contains(&end) {
                        errs.push(format!("Bogen #{id} verweist auf fehlende Punkte (#{center}, #{start}, #{end})"));
                    }
                    if start == center || end == center {
                        errs.push(format!("Bogen #{id} hat entarteten Start- oder Endpunkt"));
                    }
                }
                SketchEntity::Rectangle { id, cx, cy, width, height, .. } => {
                    if !ok_coord(cx) || !ok_coord(cy) {
                        errs.push(format!("Rechteck #{id} hat ungültigen Mittelpunkt ({cx}, {cy})"));
                    }
                    if !ok_pos(width) || !ok_pos(height) {
                        errs.push(format!("Rechteck #{id} hat ungültige Abmessungen ({width} x {height})"));
                    }
                }
                SketchEntity::Slot { id, x1, y1, x2, y2, width, .. } => {
                    if !ok_coord(x1) || !ok_coord(y1) || !ok_coord(x2) || !ok_coord(y2) {
                        errs.push(format!("Langloch #{id} hat ungültige Endpunkte"));
                    }
                    if !ok_pos(width) {
                        errs.push(format!("Langloch #{id} hat ungültige Breite ({width})"));
                    }
                }
            }
        }

        for c in &self.constraints {
            match *c {
                SketchConstraint::Fixed { id, point, x, y } => {
                    if !points.contains(&point) {
                        errs.push(format!("Bedingung #{id} (Fixed): Punkt #{point} fehlt"));
                    }
                    if !ok_coord(x) || !ok_coord(y) {
                        errs.push(format!("Bedingung #{id} (Fixed): ungültige Zielkoordinaten"));
                    }
                }
                SketchConstraint::Coincident { id, a, b }
                | SketchConstraint::Horizontal { id, a, b }
                | SketchConstraint::Vertical { id, a, b } => {
                    if !points.contains(&a) || !points.contains(&b) {
                        errs.push(format!("Bedingung #{id}: Punkt #{a} oder #{b} fehlt"));
                    }
                }
                SketchConstraint::Distance { id, a, b, value } => {
                    if !points.contains(&a) || !points.contains(&b) {
                        errs.push(format!("Bedingung #{id} (Distance): Punkt #{a} oder #{b} fehlt"));
                    }
                    if !value.is_finite() || value < 0.0 || value > MAX_SKETCH_DIM_MM {
                        errs.push(format!("Bedingung #{id} (Distance): ungültiger Wert {value}"));
                    }
                }
                SketchConstraint::HorizontalDistance { id, a, b, value }
                | SketchConstraint::VerticalDistance { id, a, b, value } => {
                    if !points.contains(&a) || !points.contains(&b) {
                        errs.push(format!("Bedingung #{id}: Punkt #{a} oder #{b} fehlt"));
                    }
                    if !ok_coord(value) {
                        errs.push(format!("Bedingung #{id}: ungültiger Abstandswert {value}"));
                    }
                }
                SketchConstraint::Radius { id, circle, value } => {
                    if !circles.contains(&circle) {
                        errs.push(format!("Bedingung #{id} (Radius): Kreis #{circle} fehlt"));
                    }
                    if !ok_pos(value) {
                        errs.push(format!("Bedingung #{id} (Radius): ungültiger Radius {value}"));
                    }
                }
                SketchConstraint::Parallel { id, line_a, line_b }
                | SketchConstraint::Perpendicular { id, line_a, line_b }
                | SketchConstraint::EqualLength { id, line_a, line_b } => {
                    if !lines.contains(&line_a) || !lines.contains(&line_b) {
                        errs.push(format!("Bedingung #{id}: Linie #{line_a} oder #{line_b} fehlt"));
                    }
                }
                SketchConstraint::EqualRadius { id, circle_a, circle_b }
                | SketchConstraint::Concentric { id, circle_a, circle_b } => {
                    if !circles.contains(&circle_a) || !circles.contains(&circle_b) {
                        errs.push(format!("Bedingung #{id}: Kreis #{circle_a} oder #{circle_b} fehlt"));
                    }
                }
                SketchConstraint::TangentLineCircle { id, line, circle } => {
                    if !lines.contains(&line) || !circles.contains(&circle) {
                        errs.push(format!("Bedingung #{id} (Tangent): Linie #{line} oder Kreis #{circle} fehlt"));
                    }
                }
                SketchConstraint::Symmetric { id, a, b, axis_line } => {
                    if !points.contains(&a) || !points.contains(&b) || !lines.contains(&axis_line) {
                        errs.push(format!("Bedingung #{id} (Symmetric): Referenz fehlt"));
                    }
                }
                SketchConstraint::Angle { id, line_a, line_b, angle_deg } => {
                    if !lines.contains(&line_a) || !lines.contains(&line_b) {
                        errs.push(format!("Bedingung #{id} (Angle): Linie #{line_a} oder #{line_b} fehlt"));
                    }
                    if !angle_deg.is_finite() || angle_deg.abs() > 360.0 {
                        errs.push(format!("Bedingung #{id} (Angle): ungültiger Winkel {angle_deg}"));
                    }
                }
            }
        }
        errs
    }

    /// Adds a fully constrained rectangular loop using 4 points + 4 lines + constraints.
    pub fn add_constrained_rect(&mut self, x0: f64, y0: f64, w: f64, h: f64) -> [EntityId; 4] {
        let p0 = self.add_point(x0, y0, true);
        let p1 = self.add_point(x0 + w, y0, false);
        let p2 = self.add_point(x0 + w, y0 + h, false);
        let p3 = self.add_point(x0, y0 + h, false);

        let l0 = self.add_line(p0, p1, false);
        let l1 = self.add_line(p1, p2, false);
        let l2 = self.add_line(p2, p3, false);
        let l3 = self.add_line(p3, p0, false);

        self.add_constraint(SketchConstraint::Horizontal {
            id: 0,
            a: p0,
            b: p1,
        });
        self.add_constraint(SketchConstraint::Vertical {
            id: 0,
            a: p1,
            b: p2,
        });
        self.add_constraint(SketchConstraint::Horizontal {
            id: 0,
            a: p2,
            b: p3,
        });
        self.add_constraint(SketchConstraint::Vertical {
            id: 0,
            a: p3,
            b: p0,
        });
        self.add_constraint(SketchConstraint::HorizontalDistance {
            id: 0,
            a: p0,
            b: p1,
            value: w,
        });
        self.add_constraint(SketchConstraint::VerticalDistance {
            id: 0,
            a: p0,
            b: p3,
            value: h,
        });

        [l0, l1, l2, l3]
    }

    pub fn add_constraint(&mut self, mut c: SketchConstraint) -> ConstraintId {
        let id = self.next_constraint_id;
        self.next_constraint_id += 1;
        match &mut c {
            SketchConstraint::Fixed { id: cid, .. }
            | SketchConstraint::Coincident { id: cid, .. }
            | SketchConstraint::Horizontal { id: cid, .. }
            | SketchConstraint::Vertical { id: cid, .. }
            | SketchConstraint::Distance { id: cid, .. }
            | SketchConstraint::HorizontalDistance { id: cid, .. }
            | SketchConstraint::VerticalDistance { id: cid, .. }
            | SketchConstraint::Radius { id: cid, .. }
            | SketchConstraint::Parallel { id: cid, .. }
            | SketchConstraint::Perpendicular { id: cid, .. }
            | SketchConstraint::EqualLength { id: cid, .. }
            | SketchConstraint::EqualRadius { id: cid, .. }
            | SketchConstraint::Concentric { id: cid, .. }
            | SketchConstraint::TangentLineCircle { id: cid, .. }
            | SketchConstraint::Symmetric { id: cid, .. }
            | SketchConstraint::Angle { id: cid, .. } => *cid = id,
        }
        self.constraints.push(c);
        id
    }

    pub fn point_coords(&self, id: EntityId) -> Option<[f64; 2]> {
        self.entities.iter().find_map(|e| match e {
            SketchEntity::Point { id: pid, x, y, .. } if *pid == id => Some([*x, *y]),
            _ => None,
        })
    }

    pub fn line_endpoints(&self, id: EntityId) -> Option<(EntityId, EntityId)> {
        self.entities.iter().find_map(|e| match e {
            SketchEntity::Line {
                id: lid,
                start,
                end,
                ..
            } if *lid == id => Some((*start, *end)),
            _ => None,
        })
    }

    /// Creates an offset copy of all non-construction primitive entities (Circle, Rectangle, Slot)
    /// by `delta_mm` (positive = outward, negative = inward).
    pub fn offset_all(&mut self, delta_mm: f64) -> usize {
        let snapshot = self.entities.clone();
        let mut added = 0;
        for ent in snapshot {
            if ent.is_construction() {
                continue;
            }
            match ent {
                SketchEntity::Circle { center, radius, .. } => {
                    if let Some([cx, cy]) = self.point_coords(center) {
                        let new_r = radius + delta_mm;
                        if new_r > 0.2 {
                            self.add_circle(cx, cy, new_r, false);
                            added += 1;
                        }
                    }
                }
                SketchEntity::Rectangle {
                    cx,
                    cy,
                    width,
                    height,
                    ..
                } => {
                    let nw = width + 2.0 * delta_mm;
                    let nh = height + 2.0 * delta_mm;
                    if nw > 0.4 && nh > 0.4 {
                        self.add_rectangle(cx, cy, nw, nh, false);
                        added += 1;
                    }
                }
                SketchEntity::Slot {
                    x1,
                    y1,
                    x2,
                    y2,
                    width,
                    ..
                } => {
                    let nw = width + 2.0 * delta_mm;
                    if nw > 0.4 {
                        self.add_slot(x1, y1, x2, y2, nw, false);
                        added += 1;
                    }
                }
                _ => {}
            }
        }
        added
    }

    /// Mirrors all non-construction entities across the Y-axis (`mirror_x = true`: `x -> -x`)
    /// or across the X-axis (`mirror_x = false`: `y -> -y`).
    pub fn mirror_all(&mut self, mirror_across_y_axis: bool) -> usize {
        let snapshot = self.entities.clone();
        let mut pt_map: HashMap<EntityId, EntityId> = HashMap::new();
        let mut added = 0;

        let map_xy = |x: f64, y: f64| -> (f64, f64) {
            if mirror_across_y_axis {
                (-x, y)
            } else {
                (x, -y)
            }
        };

        // Mirror points referenced by lines/arcs first
        let mut line_arc_pts: HashSet<EntityId> = HashSet::new();
        for ent in &snapshot {
            if ent.is_construction() {
                continue;
            }
            match *ent {
                SketchEntity::Line { start, end, .. } => {
                    line_arc_pts.insert(start);
                    line_arc_pts.insert(end);
                }
                SketchEntity::Arc {
                    center, start, end, ..
                } => {
                    line_arc_pts.insert(center);
                    line_arc_pts.insert(start);
                    line_arc_pts.insert(end);
                }
                _ => {}
            }
        }

        for pid in line_arc_pts {
            if let Some([x, y]) = self.point_coords(pid) {
                let (mx, my) = map_xy(x, y);
                let new_pid = self.add_point(mx, my, false);
                pt_map.insert(pid, new_pid);
            }
        }

        for ent in snapshot {
            if ent.is_construction() {
                continue;
            }
            match ent {
                SketchEntity::Circle { center, radius, .. } => {
                    if let Some([cx, cy]) = self.point_coords(center) {
                        let (mx, my) = map_xy(cx, cy);
                        if (mx - cx).abs() > 1e-4 || (my - cy).abs() > 1e-4 {
                            self.add_circle(mx, my, radius, false);
                            added += 1;
                        }
                    }
                }
                SketchEntity::Rectangle {
                    cx,
                    cy,
                    width,
                    height,
                    ..
                } => {
                    let (mx, my) = map_xy(cx, cy);
                    if (mx - cx).abs() > 1e-4 || (my - cy).abs() > 1e-4 {
                        self.add_rectangle(mx, my, width, height, false);
                        added += 1;
                    }
                }
                SketchEntity::Slot {
                    x1,
                    y1,
                    x2,
                    y2,
                    width,
                    ..
                } => {
                    let (mx1, my1) = map_xy(x1, y1);
                    let (mx2, my2) = map_xy(x2, y2);
                    self.add_slot(mx1, my1, mx2, my2, width, false);
                    added += 1;
                }
                SketchEntity::Line { start, end, .. } => {
                    if let (Some(&ns), Some(&ne)) = (pt_map.get(&start), pt_map.get(&end)) {
                        self.add_line(ns, ne, false);
                        added += 1;
                    }
                }
                SketchEntity::Arc {
                    center,
                    start,
                    end,
                    ccw,
                    ..
                } => {
                    if let (Some(&nc), Some(&ns), Some(&ne)) =
                        (pt_map.get(&center), pt_map.get(&start), pt_map.get(&end))
                    {
                        self.add_arc(nc, ns, ne, !ccw, false);
                        added += 1;
                    }
                }
                _ => {}
            }
        }
        added
    }

    /// Trims (removes) an entity and cleans up any constraints referencing it.
    pub fn trim_entity(&mut self, entity_id: EntityId) -> bool {
        let before = self.entities.len();
        self.entities.retain(|e| e.id() != entity_id);
        let removed = self.entities.len() < before;
        if removed {
            self.constraints.retain(|c| !constraint_refs(c, entity_id));
        }
        removed
    }

    /// Updates a non-fixed point's coordinates directly (used for interactive mouse dragging).
    pub fn set_point_coords(&mut self, point_id: EntityId, nx: f64, ny: f64) -> bool {
        for e in &mut self.entities {
            if let SketchEntity::Point { id, x, y, fixed, .. } = e {
                if *id == point_id {
                    if *fixed {
                        return false;
                    }
                    *x = nx;
                    *y = ny;
                    return true;
                }
            }
        }
        false
    }

    /// Toggles or sets whether a point is fixed.
    pub fn set_point_fixed(&mut self, point_id: EntityId, is_fixed: bool) -> bool {
        for e in &mut self.entities {
            if let SketchEntity::Point { id, fixed, .. } = e {
                if *id == point_id {
                    *fixed = is_fixed;
                    return true;
                }
            }
        }
        false
    }

    /// Translates an entity (and its underlying non-fixed points) by `(dx, dy)` for live mouse dragging.
    pub fn move_entity_delta(&mut self, entity_id: EntityId, dx: f64, dy: f64) -> bool {
        let mut pts_to_move: Vec<EntityId> = Vec::new();
        for e in &mut self.entities {
            if e.id() != entity_id {
                continue;
            }
            match e {
                SketchEntity::Point { x, y, fixed, .. } => {
                    if *fixed {
                        return false;
                    }
                    *x += dx;
                    *y += dy;
                    return true;
                }
                SketchEntity::Line { start, end, .. } => {
                    pts_to_move.push(*start);
                    pts_to_move.push(*end);
                }
                SketchEntity::Circle { center, .. } => {
                    pts_to_move.push(*center);
                }
                SketchEntity::Arc { center, start, end, .. } => {
                    pts_to_move.push(*center);
                    pts_to_move.push(*start);
                    pts_to_move.push(*end);
                }
                SketchEntity::Rectangle { cx, cy, .. } => {
                    *cx += dx;
                    *cy += dy;
                    return true;
                }
                SketchEntity::Slot { x1, y1, x2, y2, .. } => {
                    *x1 += dx;
                    *y1 += dy;
                    *x2 += dx;
                    *y2 += dy;
                    return true;
                }
            }
        }
        if pts_to_move.is_empty() {
            return false;
        }
        let mut moved = false;
        for pid in pts_to_move {
            if let Some([px, py]) = self.point_coords(pid) {
                if self.set_point_coords(pid, px + dx, py + dy) {
                    moved = true;
                }
            }
        }
        moved
    }

    /// Adds a construction centerline between `(x1, y1)` and `(x2, y2)`.
    pub fn add_centerline(&mut self, x1: f64, y1: f64, x2: f64, y2: f64) -> EntityId {
        let p0 = self.add_point(x1, y1, false);
        let p1 = self.add_point(x2, y2, false);
        self.add_line(p0, p1, true)
    }

    /// Adds an exact analytical 3-point circular arc through `(x1, y1) -> (xm, ym) -> (x2, y2)`.
    pub fn add_arc_3pt(
        &mut self,
        x1: f64,
        y1: f64,
        xm: f64,
        ym: f64,
        x2: f64,
        y2: f64,
        construction: bool,
    ) -> Option<EntityId> {
        let d = 2.0 * (x1 * (ym - y2) + xm * (y2 - y1) + x2 * (y1 - ym));
        if d.abs() < 1e-6 {
            return None;
        }
        let s1 = x1 * x1 + y1 * y1;
        let sm = xm * xm + ym * ym;
        let s2 = x2 * x2 + y2 * y2;
        let cx = (s1 * (ym - y2) + sm * (y2 - y1) + s2 * (y1 - ym)) / d;
        let cy = (s1 * (x2 - xm) + sm * (x1 - x2) + s2 * (xm - x1)) / d;
        let r = ((x1 - cx).powi(2) + (y1 - cy).powi(2)).sqrt();
        if !r.is_finite() || r < 0.05 || r > 50_000.0 {
            return None;
        }
        let cross = (xm - x1) * (y2 - y1) - (ym - y1) * (x2 - x1);
        let ccw = cross > 0.0;
        let pc = self.add_point(cx, cy, false);
        let ps = self.add_point(x1, y1, false);
        let pe = self.add_point(x2, y2, false);
        Some(self.add_arc(pc, ps, pe, ccw, construction))
    }

    /// Removes a constraint by its ID.
    pub fn remove_constraint(&mut self, cid: ConstraintId) -> bool {
        let before = self.constraints.len();
        self.constraints.retain(|c| c.id() != cid);
        self.constraints.len() < before
    }

    /// Updates a dimensional constraint's target value (Distance, HorizontalDistance, VerticalDistance, Radius, Angle).
    pub fn update_dimension_value(&mut self, cid: ConstraintId, new_value: f64) -> bool {
        for c in &mut self.constraints {
            if c.id() != cid {
                continue;
            }
            match c {
                SketchConstraint::Distance { value, .. }
                | SketchConstraint::HorizontalDistance { value, .. }
                | SketchConstraint::VerticalDistance { value, .. }
                | SketchConstraint::Radius { value, .. } => {
                    *value = new_value;
                    return true;
                }
                SketchConstraint::Angle { angle_deg, .. } => {
                    *angle_deg = new_value;
                    return true;
                }
                _ => return false,
            }
        }
        false
    }

    /// Splits a line entity into two connected lines at the projection of `(px, py)` onto the segment.
    /// Returns `(split_point_id, first_line_id, second_line_id)`.
    pub fn split_line_at(
        &mut self,
        line_id: EntityId,
        px: f64,
        py: f64,
    ) -> Option<(EntityId, EntityId, EntityId)> {
        let (start, end, construction) = self.entities.iter().find_map(|e| match *e {
            SketchEntity::Line { id, start, end, construction } if id == line_id => {
                Some((start, end, construction))
            }
            _ => None,
        })?;
        let a = self.point_coords(start)?;
        let b = self.point_coords(end)?;
        let dx = b[0] - a[0];
        let dy = b[1] - a[1];
        let len2 = dx * dx + dy * dy;
        if len2 < 1e-6 {
            return None;
        }
        let t = ((px - a[0]) * dx + (py - a[1]) * dy) / len2;
        if !(0.05..=0.95).contains(&t) {
            return None;
        }
        let mx = a[0] + t * dx;
        let my = a[1] + t * dy;
        let mid_pt = self.add_point(mx, my, false);
        self.trim_entity(line_id);
        let l1 = self.add_line(start, mid_pt, construction);
        let l2 = self.add_line(mid_pt, end, construction);
        Some((mid_pt, l1, l2))
    }

    /// Power-trims a line at `(click_x, click_y)`: trims ONLY the sub-segment between the two
    /// nearest intersections with other sketch entities, or removes the whole line if unobstructed.
    pub fn trim_segment_at(&mut self, line_id: EntityId, click_x: f64, click_y: f64) -> bool {
        let Some((start, end, construction)) = self.entities.iter().find_map(|e| match *e {
            SketchEntity::Line { id, start, end, construction } if id == line_id => {
                Some((start, end, construction))
            }
            _ => None,
        }) else {
            return self.trim_entity(line_id);
        };
        let (Some(a), Some(b)) = (self.point_coords(start), self.point_coords(end)) else {
            return false;
        };
        let dx = b[0] - a[0];
        let dy = b[1] - a[1];
        let len2 = dx * dx + dy * dy;
        if len2 < 1e-8 {
            return self.trim_entity(line_id);
        }
        let t_click = (((click_x - a[0]) * dx + (click_y - a[1]) * dy) / len2).clamp(0.0, 1.0);
        let mut ts: Vec<f64> = vec![0.0, 1.0];
        for ent in &self.entities {
            if ent.id() == line_id {
                continue;
            }
            match *ent {
                SketchEntity::Line { start: s2, end: e2, .. } => {
                    if let (Some(c), Some(d)) = (self.point_coords(s2), self.point_coords(e2)) {
                        if let Some((t, u)) = seg_seg_intersection(a, b, c, d) {
                            if t > 0.005 && t < 0.995 && (-0.005..=1.005).contains(&u) {
                                ts.push(t);
                            }
                        }
                    }
                }
                SketchEntity::Circle { center, radius, .. } => {
                    if let Some(c) = self.point_coords(center) {
                        for t in seg_circle_intersections(a, b, c, radius) {
                            if t > 0.005 && t < 0.995 {
                                ts.push(t);
                            }
                        }
                    }
                }
                SketchEntity::Rectangle { cx, cy, width, height, .. } => {
                    let hw = width * 0.5;
                    let hh = height * 0.5;
                    let corners = [
                        [cx - hw, cy - hh],
                        [cx + hw, cy - hh],
                        [cx + hw, cy + hh],
                        [cx - hw, cy + hh],
                    ];
                    for k in 0..4 {
                        if let Some((t, u)) = seg_seg_intersection(a, b, corners[k], corners[(k + 1) % 4]) {
                            if t > 0.005 && t < 0.995 && (-0.005..=1.005).contains(&u) {
                                ts.push(t);
                            }
                        }
                    }
                }
                _ => {}
            }
        }
        ts.sort_by(|x, y| x.partial_cmp(y).unwrap_or(std::cmp::Ordering::Equal));
        ts.dedup_by(|x, y| (*x - *y).abs() < 1e-4);

        if ts.len() <= 2 {
            return self.trim_entity(line_id);
        }

        // Find sub-interval [ts[k], ts[k+1]] containing t_click
        let mut cut_idx = 0usize;
        for k in 0..ts.len() - 1 {
            if t_click >= ts[k] - 1e-6 && t_click <= ts[k + 1] + 1e-6 {
                cut_idx = k;
                break;
            }
        }
        let t_lo = ts[cut_idx];
        let t_hi = ts[cut_idx + 1];

        self.trim_entity(line_id);
        if t_lo > 0.005 {
            let p_lo = self.add_point(a[0] + t_lo * dx, a[1] + t_lo * dy, false);
            self.add_line(start, p_lo, construction);
        }
        if t_hi < 0.995 {
            let p_hi = self.add_point(a[0] + t_hi * dx, a[1] + t_hi * dy, false);
            self.add_line(p_hi, end, construction);
        }
        true
    }

    /// Extends the endpoint of `line_id` nearest to `(near_x, near_y)` until it meets the closest
    /// intersecting line, circle, or rectangle edge in the sketch.
    pub fn extend_line_to_nearest(&mut self, line_id: EntityId, near_x: f64, near_y: f64) -> bool {
        let Some((start, end)) = self.line_endpoints(line_id) else {
            return false;
        };
        let (Some(a), Some(b)) = (self.point_coords(start), self.point_coords(end)) else {
            return false;
        };
        let da = (a[0] - near_x).hypot(a[1] - near_y);
        let db = (b[0] - near_x).hypot(b[1] - near_y);
        let (extend_pt_id, origin, dir) = if db <= da {
            let v = [b[0] - a[0], b[1] - a[1]];
            let l = v[0].hypot(v[1]);
            if l < 1e-8 {
                return false;
            }
            (end, b, [v[0] / l, v[1] / l])
        } else {
            let v = [a[0] - b[0], a[1] - b[1]];
            let l = v[0].hypot(v[1]);
            if l < 1e-8 {
                return false;
            }
            (start, a, [v[0] / l, v[1] / l])
        };

        let far = [origin[0] + dir[0] * 10_000.0, origin[1] + dir[1] * 10_000.0];
        let mut best_dist = f64::INFINITY;
        let mut best_xy: Option<[f64; 2]> = None;

        for ent in &self.entities {
            if ent.id() == line_id {
                continue;
            }
            match *ent {
                SketchEntity::Line { start: s2, end: e2, .. } => {
                    if let (Some(c), Some(d)) = (self.point_coords(s2), self.point_coords(e2)) {
                        if let Some((t, u)) = seg_seg_intersection(origin, far, c, d) {
                            let dist = t * 10_000.0;
                            if dist > 1e-3 && (-1e-4..=1.0 + 1e-4).contains(&u) && dist < best_dist {
                                best_dist = dist;
                                best_xy = Some([origin[0] + dir[0] * dist, origin[1] + dir[1] * dist]);
                            }
                        }
                    }
                }
                SketchEntity::Circle { center, radius, .. } => {
                    if let Some(c) = self.point_coords(center) {
                        for t in seg_circle_intersections(origin, far, c, radius) {
                            let dist = t * 10_000.0;
                            if dist > 1e-3 && dist < best_dist {
                                best_dist = dist;
                                best_xy = Some([origin[0] + dir[0] * dist, origin[1] + dir[1] * dist]);
                            }
                        }
                    }
                }
                SketchEntity::Rectangle { cx, cy, width, height, .. } => {
                    let hw = width * 0.5;
                    let hh = height * 0.5;
                    let corners = [
                        [cx - hw, cy - hh],
                        [cx + hw, cy - hh],
                        [cx + hw, cy + hh],
                        [cx - hw, cy + hh],
                    ];
                    for k in 0..4 {
                        if let Some((t, u)) = seg_seg_intersection(origin, far, corners[k], corners[(k + 1) % 4]) {
                            let dist = t * 10_000.0;
                            if dist > 1e-3 && (-1e-4..=1.0 + 1e-4).contains(&u) && dist < best_dist {
                                best_dist = dist;
                                best_xy = Some([origin[0] + dir[0] * dist, origin[1] + dir[1] * dist]);
                            }
                        }
                    }
                }
                _ => {}
            }
        }

        if let Some([nx, ny]) = best_xy {
            self.set_point_coords(extend_pt_id, nx, ny)
        } else {
            false
        }
    }

    /// Toggles construction/centerline flag on an entity (construction geometry is excluded from solid profiles).
    pub fn toggle_construction(&mut self, entity_id: EntityId) -> Option<bool> {
        for e in &mut self.entities {
            if e.id() == entity_id {
                let flag = match e {
                    SketchEntity::Point { construction, .. }
                    | SketchEntity::Line { construction, .. }
                    | SketchEntity::Circle { construction, .. }
                    | SketchEntity::Arc { construction, .. }
                    | SketchEntity::Rectangle { construction, .. }
                    | SketchEntity::Slot { construction, .. } => {
                        *construction = !*construction;
                        *construction
                    }
                };
                return Some(flag);
            }
        }
        None
    }

    /// Adds a regular N-sided polygon (e.g. hexagon for clamping collets) centered at `(cx, cy)`.
    pub fn add_polygon(
        &mut self,
        cx: f64,
        cy: f64,
        circumradius: f64,
        sides: usize,
        construction: bool,
    ) -> Vec<EntityId> {
        let n = sides.max(3).min(256);
        let r = if circumradius.is_finite() { circumradius.max(0.5) } else { circumradius };
        let mut pts = Vec::with_capacity(n);
        for i in 0..n {
            let a = (i as f64) * std::f64::consts::TAU / (n as f64);
            pts.push(self.add_point(cx + r * a.cos(), cy + r * a.sin(), false));
        }
        let mut lines = Vec::with_capacity(n);
        for i in 0..n {
            lines.push(self.add_line(pts[i], pts[(i + 1) % n], construction));
        }
        lines
    }

    /// Creates a tangent 2D sketch fillet arc between two lines sharing a corner vertex.
    pub fn fillet_corner(
        &mut self,
        line_a: EntityId,
        line_b: EntityId,
        radius: f64,
    ) -> Option<EntityId> {
        if radius <= 1e-4 {
            return None;
        }
        let (a_s, a_e) = self.entities.iter().find_map(|e| match *e {
            SketchEntity::Line { id, start, end, .. } if id == line_a => Some((start, end)),
            _ => None,
        })?;
        let (b_s, b_e) = self.entities.iter().find_map(|e| match *e {
            SketchEntity::Line { id, start, end, .. } if id == line_b => Some((start, end)),
            _ => None,
        })?;

        let (shared, other_a, other_b) = if a_s == b_s {
            (a_s, a_e, b_e)
        } else if a_s == b_e {
            (a_s, a_e, b_s)
        } else if a_e == b_s {
            (a_e, a_s, b_e)
        } else if a_e == b_e {
            (a_e, a_s, b_s)
        } else {
            return None;
        };

        let v = self.point_coords(shared)?;
        let pa = self.point_coords(other_a)?;
        let pb = self.point_coords(other_b)?;

        let da = [pa[0] - v[0], pa[1] - v[1]];
        let db = [pb[0] - v[0], pb[1] - v[1]];
        let la = (da[0] * da[0] + da[1] * da[1]).sqrt();
        let lb = (db[0] * db[0] + db[1] * db[1]).sqrt();
        if la < 1e-6 || lb < 1e-6 {
            return None;
        }
        let ua = [da[0] / la, da[1] / la];
        let ub = [db[0] / lb, db[1] / lb];
        let dot = (ua[0] * ub[0] + ua[1] * ub[1]).clamp(-0.9999, 0.9999);
        let half_angle = dot.acos() * 0.5;
        let trim_dist = radius / half_angle.tan();
        if trim_dist >= la * 0.95 || trim_dist >= lb * 0.95 {
            return None;
        }

        let ta = [v[0] + ua[0] * trim_dist, v[1] + ua[1] * trim_dist];
        let tb = [v[0] + ub[0] * trim_dist, v[1] + ub[1] * trim_dist];

        // Bisector direction toward arc center
        let bis = [ua[0] + ub[0], ua[1] + ub[1]];
        let blen = (bis[0] * bis[0] + bis[1] * bis[1]).sqrt();
        if blen < 1e-9 {
            return None;
        }
        let center_dist = radius / half_angle.sin();
        let center_xy = [
            v[0] + (bis[0] / blen) * center_dist,
            v[1] + (bis[1] / blen) * center_dist,
        ];

        let p_ta = self.add_point(ta[0], ta[1], false);
        let p_tb = self.add_point(tb[0], tb[1], false);
        let p_c = self.add_point(center_xy[0], center_xy[1], false);

        for e in &mut self.entities {
            if let SketchEntity::Line { id, start, end, .. } = e {
                if *id == line_a {
                    if *start == shared {
                        *start = p_ta;
                    } else if *end == shared {
                        *end = p_ta;
                    }
                } else if *id == line_b {
                    if *start == shared {
                        *start = p_tb;
                    } else if *end == shared {
                        *end = p_tb;
                    }
                }
            }
        }

        // Cross product determines CCW sweep from ta to tb around center
        let v1 = [ta[0] - center_xy[0], ta[1] - center_xy[1]];
        let v2 = [tb[0] - center_xy[0], tb[1] - center_xy[1]];
        let ccw = (v1[0] * v2[1] - v1[1] * v2[0]) > 0.0;
        Some(self.add_arc(p_c, p_ta, p_tb, ccw, false))
    }

    /// Creates a 2D sketch chamfer between two lines sharing a corner vertex.
    pub fn chamfer_corner(
        &mut self,
        line_a: EntityId,
        line_b: EntityId,
        dist: f64,
    ) -> Option<EntityId> {
        if dist <= 1e-4 {
            return None;
        }
        let (a_s, a_e) = self.entities.iter().find_map(|e| match *e {
            SketchEntity::Line { id, start, end, .. } if id == line_a => Some((start, end)),
            _ => None,
        })?;
        let (b_s, b_e) = self.entities.iter().find_map(|e| match *e {
            SketchEntity::Line { id, start, end, .. } if id == line_b => Some((start, end)),
            _ => None,
        })?;

        let (shared, other_a, other_b) = if a_s == b_s {
            (a_s, a_e, b_e)
        } else if a_s == b_e {
            (a_s, a_e, b_s)
        } else if a_e == b_s {
            (a_e, a_s, b_e)
        } else if a_e == b_e {
            (a_e, a_s, b_s)
        } else {
            return None;
        };

        let v = self.point_coords(shared)?;
        let pa = self.point_coords(other_a)?;
        let pb = self.point_coords(other_b)?;
        let da = [pa[0] - v[0], pa[1] - v[1]];
        let db = [pb[0] - v[0], pb[1] - v[1]];
        let la = (da[0] * da[0] + da[1] * da[1]).sqrt();
        let lb = (db[0] * db[0] + db[1] * db[1]).sqrt();
        if dist >= la * 0.95 || dist >= lb * 0.95 {
            return None;
        }

        let p_ta = self.add_point(v[0] + da[0] / la * dist, v[1] + da[1] / la * dist, false);
        let p_tb = self.add_point(v[0] + db[0] / lb * dist, v[1] + db[1] / lb * dist, false);
        for e in &mut self.entities {
            if let SketchEntity::Line { id, start, end, .. } = e {
                if *id == line_a {
                    if *start == shared {
                        *start = p_ta;
                    } else if *end == shared {
                        *end = p_ta;
                    }
                } else if *id == line_b {
                    if *start == shared {
                        *start = p_tb;
                    } else if *end == shared {
                        *end = p_tb;
                    }
                }
            }
        }
        Some(self.add_line(p_ta, p_tb, false))
    }

    /// Duplicates all non-construction sketch entities in a 2D linear pattern.
    pub fn linear_pattern_all(
        &mut self,
        count_x: usize,
        spacing_x: f64,
        count_y: usize,
        spacing_y: f64,
    ) -> usize {
        let snapshot = self.entities.clone();
        let nx = count_x.max(1);
        let ny = count_y.max(1);
        let mut added = 0;

        for ix in 0..nx {
            for iy in 0..ny {
                if ix == 0 && iy == 0 {
                    continue;
                }
                let dx = ix as f64 * spacing_x;
                let dy = iy as f64 * spacing_y;
                let mut pt_map: HashMap<EntityId, EntityId> = HashMap::new();
                for ent in &snapshot {
                    if let SketchEntity::Point { id, x, y, .. } = *ent {
                        pt_map.insert(id, self.add_point(x + dx, y + dy, false));
                    }
                }
                for ent in &snapshot {
                    if ent.is_construction() {
                        continue;
                    }
                    match *ent {
                        SketchEntity::Circle { center, radius, .. } => {
                            if let Some([cx, cy]) = self.point_coords(center) {
                                self.add_circle(cx + dx, cy + dy, radius, false);
                                added += 1;
                            }
                        }
                        SketchEntity::Rectangle {
                            cx,
                            cy,
                            width,
                            height,
                            ..
                        } => {
                            self.add_rectangle(cx + dx, cy + dy, width, height, false);
                            added += 1;
                        }
                        SketchEntity::Line { start, end, .. } => {
                            if let (Some(&ns), Some(&ne)) = (pt_map.get(&start), pt_map.get(&end)) {
                                self.add_line(ns, ne, false);
                                added += 1;
                            }
                        }
                        _ => {}
                    }
                }
            }
        }
        added
    }

    /// Duplicates all non-construction sketch entities around `(cx, cy)` in a circular pattern.
    pub fn circular_pattern_all(
        &mut self,
        cx: f64,
        cy: f64,
        count: usize,
        total_angle_deg: f64,
    ) -> usize {
        if count <= 1 {
            return 0;
        }
        let snapshot = self.entities.clone();
        let mut added = 0;
        let step_deg = if (total_angle_deg - 360.0).abs() < 1e-3 {
            360.0 / count as f64
        } else {
            total_angle_deg / (count - 1) as f64
        };
        for k in 1..count {
            let rad = (k as f64 * step_deg).to_radians();
            let (s, c) = rad.sin_cos();
            let rot = |x: f64, y: f64| -> (f64, f64) {
                let rx = x - cx;
                let ry = y - cy;
                (cx + rx * c - ry * s, cy + rx * s + ry * c)
            };
            let mut pt_map: HashMap<EntityId, EntityId> = HashMap::new();
            for ent in &snapshot {
                if let SketchEntity::Point { id, x, y, .. } = *ent {
                    let (nx, ny) = rot(x, y);
                    pt_map.insert(id, self.add_point(nx, ny, false));
                }
            }
            for ent in &snapshot {
                if ent.is_construction() {
                    continue;
                }
                match *ent {
                    SketchEntity::Circle { center, radius, .. } => {
                        if let Some([px, py]) = self.point_coords(center) {
                            let (nx, ny) = rot(px, py);
                            self.add_circle(nx, ny, radius, false);
                            added += 1;
                        }
                    }
                    SketchEntity::Line { start, end, .. } => {
                        if let (Some(&ns), Some(&ne)) = (pt_map.get(&start), pt_map.get(&end)) {
                            self.add_line(ns, ne, false);
                            added += 1;
                        }
                    }
                    _ => {}
                }
            }
        }
        added
    }

    /// Infers geometric relations (Horizontal, Vertical, Coincident, Concentric) within
    /// tolerances and accepts only non-conflicting, non-redundant relations.
    pub fn infer_relations(&mut self, tol_mm: f64, tol_deg: f64) -> usize {
        struct PtSnap {
            id: EntityId,
            x: f64,
            y: f64,
            fixed: bool,
        }
        let points: Vec<PtSnap> = self
            .entities
            .iter()
            .filter_map(|e| match *e {
                SketchEntity::Point {
                    id, x, y, fixed, ..
                } => Some(PtSnap { id, x, y, fixed }),
                _ => None,
            })
            .collect();
        let pt_map: HashMap<EntityId, [f64; 2]> =
            points.iter().map(|p| (p.id, [p.x, p.y])).collect();

        let mut candidates: Vec<SketchConstraint> = Vec::new();

        for ent in &self.entities {
            if let SketchEntity::Line {
                start,
                end,
                construction: false,
                ..
            } = *ent
            {
                if let (Some(&pa), Some(&pb)) = (pt_map.get(&start), pt_map.get(&end)) {
                    let dx = pb[0] - pa[0];
                    let dy = pb[1] - pa[1];
                    let len = (dx * dx + dy * dy).sqrt();
                    if len >= 1e-6 {
                        let ang_deg = dy.abs().atan2(dx.abs()).to_degrees();
                        if ang_deg <= tol_deg {
                            if !has_hv_constraint(&self.constraints, true, start, end) {
                                candidates.push(SketchConstraint::Horizontal {
                                    id: 0,
                                    a: start,
                                    b: end,
                                });
                            }
                        } else if ang_deg >= 90.0 - tol_deg
                            && !has_hv_constraint(&self.constraints, false, start, end)
                        {
                            candidates.push(SketchConstraint::Vertical {
                                id: 0,
                                a: start,
                                b: end,
                            });
                        }
                    }
                }
            }
        }

        for i in 0..points.len() {
            for j in (i + 1)..points.len() {
                let pa = &points[i];
                let pb = &points[j];
                if pa.fixed && pb.fixed {
                    continue;
                }
                let d = ((pb.x - pa.x).powi(2) + (pb.y - pa.y).powi(2)).sqrt();
                if d <= tol_mm && !has_coincident_constraint(&self.constraints, pa.id, pb.id) {
                    candidates.push(SketchConstraint::Coincident {
                        id: 0,
                        a: pa.id,
                        b: pb.id,
                    });
                }
            }
        }

        let circles: Vec<(EntityId, EntityId)> = self
            .entities
            .iter()
            .filter_map(|e| match *e {
                SketchEntity::Circle {
                    id,
                    center,
                    construction: false,
                    ..
                } => Some((id, center)),
                _ => None,
            })
            .collect();
        for i in 0..circles.len() {
            for j in (i + 1)..circles.len() {
                let (c1, p1) = circles[i];
                let (c2, p2) = circles[j];
                if let (Some(&a), Some(&b)) = (pt_map.get(&p1), pt_map.get(&p2)) {
                    let d = ((b[0] - a[0]).powi(2) + (b[1] - a[1]).powi(2)).sqrt();
                    if d <= tol_mm && !has_concentric_constraint(&self.constraints, c1, c2) {
                        candidates.push(SketchConstraint::Concentric {
                            id: 0,
                            circle_a: c1,
                            circle_b: c2,
                        });
                    }
                }
            }
        }

        let mut accepted = 0usize;
        for cand in candidates {
            let duplicate = match cand {
                SketchConstraint::Horizontal { a, b, .. } => {
                    has_hv_constraint(&self.constraints, true, a, b)
                }
                SketchConstraint::Vertical { a, b, .. } => {
                    has_hv_constraint(&self.constraints, false, a, b)
                }
                SketchConstraint::Coincident { a, b, .. } => {
                    has_coincident_constraint(&self.constraints, a, b)
                }
                SketchConstraint::Concentric {
                    circle_a, circle_b, ..
                } => has_concentric_constraint(&self.constraints, circle_a, circle_b),
                _ => false,
            };
            if duplicate {
                continue;
            }
            let mut trial = self.clone();
            trial.add_constraint(cand.clone());
            let rep = trial.solve();
            if !matches!(
                rep.status,
                SolveStatus::Inconsistent | SolveStatus::NotConverged | SolveStatus::OverDefined
            ) {
                self.add_constraint(cand);
                accepted += 1;
            }
        }

        let _ = self.solve();
        accepted
    }

    pub(crate) fn build_system(&self) -> System {
        let mut var_map_pt: HashMap<EntityId, usize> = HashMap::new();
        let mut var_map_rad: HashMap<EntityId, usize> = HashMap::new();
        let mut fixed_pts: HashMap<EntityId, [f64; 2]> = HashMap::new();
        let mut x0: Vec<f64> = Vec::new();

        for ent in &self.entities {
            match ent {
                SketchEntity::Point {
                    id, x, y, fixed, ..
                } => {
                    if *fixed {
                        fixed_pts.insert(*id, [*x, *y]);
                    } else {
                        let idx = x0.len();
                        var_map_pt.insert(*id, idx);
                        x0.push(*x);
                        x0.push(*y);
                    }
                }
                SketchEntity::Circle { id, radius, .. } => {
                    let idx = x0.len();
                    var_map_rad.insert(*id, idx);
                    x0.push(*radius);
                }
                _ => {}
            }
        }

        let line_map: HashMap<EntityId, (EntityId, EntityId)> = self
            .entities
            .iter()
            .filter_map(|e| match *e {
                SketchEntity::Line { id, start, end, .. } => Some((id, (start, end))),
                _ => None,
            })
            .collect();

        let circle_center_map: HashMap<EntityId, EntityId> = self
            .entities
            .iter()
            .filter_map(|e| match *e {
                SketchEntity::Circle { id, center, .. } => Some((id, center)),
                SketchEntity::Arc { id, center, .. } => Some((id, center)),
                _ => None,
            })
            .collect();

        let resolve_pt = |pid: EntityId| -> Option<PSlot> {
            if let Some(&p) = fixed_pts.get(&pid) {
                Some(PSlot::Fixed(p))
            } else {
                var_map_pt.get(&pid).map(|&i| PSlot::Var(i))
            }
        };

        let mut compiled = Vec::with_capacity(self.constraints.len());
        for c in &self.constraints {
            let cid = c.id();
            let kind_opt = match *c {
                SketchConstraint::Fixed { point, x, y, .. } => {
                    resolve_pt(point).map(|p| CC::Fixed { point: p, x, y })
                }
                SketchConstraint::Coincident { a, b, .. } => {
                    match (resolve_pt(a), resolve_pt(b)) {
                        (Some(pa), Some(pb)) => Some(CC::Coincident { a: pa, b: pb }),
                        _ => None,
                    }
                }
                SketchConstraint::Horizontal { a, b, .. } => {
                    match (resolve_pt(a), resolve_pt(b)) {
                        (Some(pa), Some(pb)) => Some(CC::Horizontal { a: pa, b: pb }),
                        _ => None,
                    }
                }
                SketchConstraint::Vertical { a, b, .. } => {
                    match (resolve_pt(a), resolve_pt(b)) {
                        (Some(pa), Some(pb)) => Some(CC::Vertical { a: pa, b: pb }),
                        _ => None,
                    }
                }
                SketchConstraint::Distance { a, b, value, .. } => {
                    match (resolve_pt(a), resolve_pt(b)) {
                        (Some(pa), Some(pb)) => Some(CC::Distance {
                            a: pa,
                            b: pb,
                            value,
                        }),
                        _ => None,
                    }
                }
                SketchConstraint::HorizontalDistance { a, b, value, .. } => {
                    match (resolve_pt(a), resolve_pt(b)) {
                        (Some(pa), Some(pb)) => Some(CC::HorizontalDistance {
                            a: pa,
                            b: pb,
                            value,
                        }),
                        _ => None,
                    }
                }
                SketchConstraint::VerticalDistance { a, b, value, .. } => {
                    match (resolve_pt(a), resolve_pt(b)) {
                        (Some(pa), Some(pb)) => Some(CC::VerticalDistance {
                            a: pa,
                            b: pb,
                            value,
                        }),
                        _ => None,
                    }
                }
                SketchConstraint::Radius { circle, value, .. } => var_map_rad
                    .get(&circle)
                    .map(|&r| CC::Radius { rad: r, value }),
                SketchConstraint::Parallel { line_a, line_b, .. } => {
                    match (line_map.get(&line_a), line_map.get(&line_b)) {
                        (Some(&(a0, a1)), Some(&(b0, b1))) => match (
                            resolve_pt(a0),
                            resolve_pt(a1),
                            resolve_pt(b0),
                            resolve_pt(b1),
                        ) {
                            (Some(p0), Some(p1), Some(q0), Some(q1)) => {
                                Some(CC::Parallel { p0, p1, q0, q1 })
                            }
                            _ => None,
                        },
                        _ => None,
                    }
                }
                SketchConstraint::Perpendicular { line_a, line_b, .. } => {
                    match (line_map.get(&line_a), line_map.get(&line_b)) {
                        (Some(&(a0, a1)), Some(&(b0, b1))) => match (
                            resolve_pt(a0),
                            resolve_pt(a1),
                            resolve_pt(b0),
                            resolve_pt(b1),
                        ) {
                            (Some(p0), Some(p1), Some(q0), Some(q1)) => {
                                Some(CC::Perpendicular { p0, p1, q0, q1 })
                            }
                            _ => None,
                        },
                        _ => None,
                    }
                }
                SketchConstraint::EqualLength { line_a, line_b, .. } => {
                    match (line_map.get(&line_a), line_map.get(&line_b)) {
                        (Some(&(a0, a1)), Some(&(b0, b1))) => match (
                            resolve_pt(a0),
                            resolve_pt(a1),
                            resolve_pt(b0),
                            resolve_pt(b1),
                        ) {
                            (Some(p0), Some(p1), Some(q0), Some(q1)) => {
                                Some(CC::EqualLength { p0, p1, q0, q1 })
                            }
                            _ => None,
                        },
                        _ => None,
                    }
                }
                SketchConstraint::EqualRadius {
                    circle_a, circle_b, ..
                } => match (var_map_rad.get(&circle_a), var_map_rad.get(&circle_b)) {
                    (Some(&ra), Some(&rb)) => Some(CC::EqualRadius { ra, rb }),
                    _ => None,
                },
                SketchConstraint::Concentric {
                    circle_a, circle_b, ..
                } => match (
                    circle_center_map.get(&circle_a),
                    circle_center_map.get(&circle_b),
                ) {
                    (Some(&ca), Some(&cb)) => match (resolve_pt(ca), resolve_pt(cb)) {
                        (Some(pa), Some(pb)) => Some(CC::Concentric { ca: pa, cb: pb }),
                        _ => None,
                    },
                    _ => None,
                },
                SketchConstraint::TangentLineCircle { line, circle, .. } => match (
                    line_map.get(&line),
                    circle_center_map.get(&circle),
                    var_map_rad.get(&circle),
                ) {
                    (Some(&(a0, a1)), Some(&cp), Some(&r)) => {
                        match (resolve_pt(a0), resolve_pt(a1), resolve_pt(cp)) {
                            (Some(p0), Some(p1), Some(c_pt)) => Some(CC::TangentLineCircle {
                                p0,
                                p1,
                                c: c_pt,
                                rad: r,
                            }),
                            _ => None,
                        }
                    }
                    _ => None,
                },
                SketchConstraint::Symmetric {
                    a, b, axis_line, ..
                } => match line_map.get(&axis_line) {
                    Some(&(l0, l1)) => match (
                        resolve_pt(a),
                        resolve_pt(b),
                        resolve_pt(l0),
                        resolve_pt(l1),
                    ) {
                        (Some(pa), Some(pb), Some(q0), Some(q1)) => {
                            Some(CC::Symmetric { a: pa, b: pb, q0, q1 })
                        }
                        _ => None,
                    },
                    None => None,
                },
                SketchConstraint::Angle {
                    line_a,
                    line_b,
                    angle_deg,
                    ..
                } => match (line_map.get(&line_a), line_map.get(&line_b)) {
                    (Some(&(a0, a1)), Some(&(b0, b1))) => match (
                        resolve_pt(a0),
                        resolve_pt(a1),
                        resolve_pt(b0),
                        resolve_pt(b1),
                    ) {
                        (Some(p0), Some(p1), Some(q0), Some(q1)) => Some(CC::Angle {
                            p0,
                            p1,
                            q0,
                            q1,
                            cos_target: angle_deg.to_radians().cos(),
                        }),
                        _ => None,
                    },
                    _ => None,
                },
            };

            if let Some(kind) = kind_opt {
                let locals = collect_cc_locals(&kind);
                if locals.len() > NV {
                    debug_assert!(
                        locals.len() <= NV,
                        "constraint #{cid} exceeded NV={NV} locals"
                    );
                    continue;
                }
                compiled.push(Compiled {
                    id: cid,
                    kind,
                    locals,
                });
            }
        }

        System {
            x0,
            compiled,
            var_map_pt,
            var_map_rad,
        }
    }

    /// Runs a damped Gauss-Newton (Levenberg-Marquardt) constraint solver using exact
    /// forward-mode AD sparse Jacobians and rank-based DOF classification.
    pub fn solve(&mut self) -> SolveReport {
        let sys = self.build_system();
        let mut x_vec = sys.x0.clone();
        let n = x_vec.len();

        let x_initial = x_vec.clone();
        let (r0, _) = sys.residuals(&x_vec);
        let m = r0.len();
        let mut iterations = 0usize;

        if n > 0 && m > 0 {
            let initial_cost: f64 = r0.iter().map(|v| v * v).sum();
            let mut lambda = 1e-4_f64;

            for iter in 0..100 {
                iterations = iter + 1;
                let (r, _) = sys.residuals(&x_vec);
                let max_res = r.iter().map(|v| v.abs()).fold(0.0, f64::max);
                if max_res < 1e-9 {
                    break;
                }

                let jac_rows = sys.jacobian_sparse(&x_vec);

                let mut a = vec![0.0_f64; n * n];
                let mut b = vec![0.0_f64; n];
                for (i, row) in jac_rows.iter().enumerate() {
                    let ri = r[i];
                    for &(col_j, val_j) in row {
                        b[col_j] -= val_j * ri;
                        for &(col_k, val_k) in row {
                            if col_k >= col_j {
                                a[col_j * n + col_k] += val_j * val_k;
                            }
                        }
                    }
                }
                for j in 0..n {
                    a[j * n + j] += lambda;
                    for k in 0..j {
                        a[j * n + k] = a[k * n + j];
                    }
                }

                if let Some(dx) = solve_linear_system(n, &mut a, &mut b) {
                    let mut x_try = x_vec.clone();
                    for j in 0..n {
                        x_try[j] += dx[j];
                    }
                    let (r_try, _) = sys.residuals(&x_try);
                    let cost_old: f64 = r.iter().map(|v| v * v).sum();
                    let cost_new: f64 = r_try.iter().map(|v| v * v).sum();
                    if cost_new.is_finite() && cost_new < cost_old {
                        x_vec = x_try;
                        lambda = (lambda * 0.3).max(1e-9);
                    } else {
                        lambda = (lambda * 5.0).min(1e6);
                    }
                } else {
                    lambda = (lambda * 10.0).min(1e6);
                }
            }

            let (r_post, _) = sys.residuals(&x_vec);
            let final_cost: f64 = r_post.iter().map(|v| v * v).sum();
            if !final_cost.is_finite() || final_cost > initial_cost {
                x_vec = x_initial;
            }

            for ent in &mut self.entities {
                match ent {
                    SketchEntity::Point { id, x, y, .. } => {
                        if let Some(&idx) = sys.var_map_pt.get(id) {
                            *x = x_vec[idx];
                            *y = x_vec[idx + 1];
                        }
                    }
                    SketchEntity::Circle { id, radius, .. } => {
                        if let Some(&idx) = sys.var_map_rad.get(id) {
                            *radius = x_vec[idx].max(0.05);
                        }
                    }
                    _ => {}
                }
            }
        }

        let (r_final, owners) = sys.residuals(&x_vec);
        let max_res = r_final.iter().map(|v| v.abs()).fold(0.0, f64::max);
        let tol = 1e-6;

        let (rank, jac_rows_final) = if n > 0 && m > 0 {
            let rows = sys.jacobian_sparse(&x_vec);
            let mut dense = vec![0.0_f64; m * n];
            for (i, row) in rows.iter().enumerate() {
                for &(c, v) in row {
                    dense[i * n + c] = v;
                }
            }
            (matrix_rank(m, n, &dense), rows)
        } else {
            (0, Vec::new())
        };
        let dof = (n as i32) - (rank as i32);
        let redundant_equations = m.saturating_sub(rank);

        let redundant_constraints = if redundant_equations > 0 && !jac_rows_final.is_empty() {
            redundant_constraint_ids(&jac_rows_final, &owners, n)
        } else if redundant_equations > 0 {
            // Case n == 0 && m > 0: all remaining equations are redundant
            let mut ids = Vec::new();
            for &cid in &owners {
                if !ids.contains(&cid) {
                    ids.push(cid);
                }
            }
            ids
        } else {
            Vec::new()
        };

        let mut conflicting_constraints = Vec::new();
        let status = if max_res > tol {
            for (val, cid) in r_final.iter().zip(owners.iter()) {
                if val.abs() > tol && !conflicting_constraints.contains(cid) {
                    conflicting_constraints.push(*cid);
                }
            }
            if redundant_equations > 0 {
                SolveStatus::Inconsistent
            } else {
                SolveStatus::NotConverged
            }
        } else if redundant_equations > 0 {
            SolveStatus::OverDefined
        } else if dof == 0 {
            SolveStatus::FullyDefined
        } else {
            SolveStatus::UnderDefined
        };

        // Per-entity SolidWorks Blue/Black/Amber/Red status
        let mut constrained_entities: HashSet<EntityId> = HashSet::new();
        for c in &self.constraints {
            collect_constraint_entities(c, &mut constrained_entities);
        }
        let mut conflicting_entities: HashSet<EntityId> = HashSet::new();
        if !conflicting_constraints.is_empty() {
            for c in &self.constraints {
                if conflicting_constraints.contains(&c.id()) {
                    collect_constraint_entities(c, &mut conflicting_entities);
                }
            }
        }

        let mut entity_status = HashMap::new();
        for ent in &self.entities {
            let eid = ent.id();
            let st = match status {
                SolveStatus::NotConverged => SolveStatus::NotConverged,
                SolveStatus::Inconsistent => {
                    if conflicting_entities.contains(&eid) {
                        SolveStatus::Inconsistent
                    } else if matches!(
                        ent,
                        SketchEntity::Point { fixed: true, .. }
                            | SketchEntity::Rectangle { .. }
                            | SketchEntity::Slot { .. }
                    ) {
                        SolveStatus::FullyDefined
                    } else {
                        SolveStatus::UnderDefined
                    }
                }
                SolveStatus::OverDefined => {
                    if constrained_entities.contains(&eid) {
                        SolveStatus::OverDefined
                    } else if matches!(
                        ent,
                        SketchEntity::Point { fixed: true, .. }
                            | SketchEntity::Rectangle { .. }
                            | SketchEntity::Slot { .. }
                    ) {
                        SolveStatus::FullyDefined
                    } else {
                        SolveStatus::UnderDefined
                    }
                }
                SolveStatus::FullyDefined => SolveStatus::FullyDefined,
                SolveStatus::UnderDefined => match ent {
                    SketchEntity::Point { fixed: true, .. }
                    | SketchEntity::Rectangle { .. }
                    | SketchEntity::Slot { .. } => SolveStatus::FullyDefined,
                    _ => SolveStatus::UnderDefined,
                },
            };
            entity_status.insert(eid, st);
        }

        SolveReport {
            status,
            degrees_of_freedom: dof,
            max_residual: max_res,
            iterations,
            entity_status,
            rank,
            num_variables: n,
            num_equations: m,
            redundant_equations,
            conflicting_constraints,
            redundant_constraints,
        }
    }

    /// Extracts all closed 2D non-construction profiles:
    /// - Analytical Circles
    /// - Analytical Slots (exact 2 lines + 2 semicircles via `WireLoop`)
    /// - Rectangles & Closed Line/Arc Loops (preserving exact analytical circular arcs!)
    pub fn extract_profiles(&self) -> Vec<ClosedProfile2D> {
        let mut profiles = Vec::new();

        for ent in &self.entities {
            if ent.is_construction() {
                continue;
            }
            match *ent {
                SketchEntity::Circle {
                    id, center, radius, ..
                } => {
                    if let Some([cx, cy]) = self.point_coords(center) {
                        profiles.push(ClosedProfile2D::Circle {
                            entity_id: id,
                            cx,
                            cy,
                            radius,
                        });
                    }
                }
                SketchEntity::Rectangle {
                    id,
                    cx,
                    cy,
                    width,
                    height,
                    ..
                } => {
                    let hw = width * 0.5;
                    let hh = height * 0.5;
                    profiles.push(ClosedProfile2D::Polygon {
                        entity_ids: vec![id],
                        points: vec![
                            [cx - hw, cy - hh],
                            [cx + hw, cy - hh],
                            [cx + hw, cy + hh],
                            [cx - hw, cy + hh],
                        ],
                    });
                }
                SketchEntity::Slot {
                    id,
                    x1,
                    y1,
                    x2,
                    y2,
                    width,
                    ..
                } => {
                    let dx = x2 - x1;
                    let dy = y2 - y1;
                    let len = (dx * dx + dy * dy).sqrt();
                    let r = (width * 0.5).max(0.2);
                    if len < 1e-4 {
                        profiles.push(ClosedProfile2D::Circle {
                            entity_id: id,
                            cx: x1,
                            cy: y1,
                            radius: r,
                        });
                    } else {
                        let ux = dx / len;
                        let uy = dy / len;
                        let nx = -uy;
                        let ny = ux;
                        let a1 = [x1 + nx * r, y1 + ny * r];
                        let a2 = [x2 + nx * r, y2 + ny * r];
                        let m2 = [x2 + ux * r, y2 + uy * r];
                        let b2 = [x2 - nx * r, y2 - ny * r];
                        let b1 = [x1 - nx * r, y1 - ny * r];
                        let m1 = [x1 - ux * r, y1 - uy * r];
                        profiles.push(ClosedProfile2D::WireLoop {
                            entity_ids: vec![id],
                            segments: vec![
                                WireSegment2D::Line { start: a1, end: a2 },
                                WireSegment2D::Arc3Pt {
                                    start: a2,
                                    mid: m2,
                                    end: b2,
                                },
                                WireSegment2D::Line { start: b2, end: b1 },
                                WireSegment2D::Arc3Pt {
                                    start: b1,
                                    mid: m1,
                                    end: a1,
                                },
                            ],
                        });
                    }
                }
                _ => {}
            }
        }

        // Trace closed loops made of non-construction Lines AND Arcs
        #[derive(Clone)]
        enum EdgePiece {
            Line {
                id: EntityId,
                start: EntityId,
                end: EntityId,
            },
            Arc {
                id: EntityId,
                center: EntityId,
                start: EntityId,
                end: EntityId,
                ccw: bool,
            },
        }
        impl EdgePiece {
            fn endpoints(&self) -> (EntityId, EntityId) {
                match *self {
                    EdgePiece::Line { start, end, .. } | EdgePiece::Arc { start, end, .. } => {
                        (start, end)
                    }
                }
            }
            fn id(&self) -> EntityId {
                match *self {
                    EdgePiece::Line { id, .. } | EdgePiece::Arc { id, .. } => id,
                }
            }
        }

        let pieces: Vec<EdgePiece> = self
            .entities
            .iter()
            .filter_map(|e| match *e {
                SketchEntity::Line {
                    id,
                    start,
                    end,
                    construction: false,
                } => Some(EdgePiece::Line { id, start, end }),
                SketchEntity::Arc {
                    id,
                    center,
                    start,
                    end,
                    ccw,
                    construction: false,
                } => Some(EdgePiece::Arc {
                    id,
                    center,
                    start,
                    end,
                    ccw,
                }),
                _ => None,
            })
            .collect();

        if !pieces.is_empty() {
            let mut used = vec![false; pieces.len()];
            for i in 0..pieces.len() {
                if used[i] {
                    continue;
                }
                let (s0, mut cur) = pieces[i].endpoints();
                used[i] = true;
                let mut chain: Vec<(EdgePiece, bool)> = vec![(pieces[i].clone(), false)];
                let mut closed = cur == s0;

                while !closed {
                    let mut found = None;
                    for (j, p) in pieces.iter().enumerate() {
                        if used[j] {
                            continue;
                        }
                        let (sj, ej) = p.endpoints();
                        if sj == cur {
                            found = Some((j, ej, false));
                            break;
                        } else if ej == cur {
                            found = Some((j, sj, true));
                            break;
                        }
                    }
                    if let Some((j, next_pt, reversed)) = found {
                        used[j] = true;
                        chain.push((pieces[j].clone(), reversed));
                        cur = next_pt;
                        if cur == s0 {
                            closed = true;
                        }
                    } else {
                        break;
                    }
                }

                if closed && !chain.is_empty() {
                    let has_arc = chain.iter().any(|(p, _)| matches!(p, EdgePiece::Arc { .. }));
                    let eids: Vec<EntityId> = chain.iter().map(|(p, _)| p.id()).collect();
                    if !has_arc && chain.len() >= 3 {
                        let mut pts = Vec::with_capacity(chain.len());
                        for (p, rev) in &chain {
                            let (s, e) = p.endpoints();
                            let pid = if *rev { e } else { s };
                            if let Some(xy) = self.point_coords(pid) {
                                pts.push(xy);
                            }
                        }
                        if pts.len() >= 3 {
                            profiles.push(ClosedProfile2D::Polygon {
                                entity_ids: eids,
                                points: pts,
                            });
                        }
                    } else {
                        let mut segs = Vec::with_capacity(chain.len());
                        let mut valid = true;
                        for (p, rev) in &chain {
                            match *p {
                                EdgePiece::Line { start, end, .. } => {
                                    let (p0, p1) = if *rev { (end, start) } else { (start, end) };
                                    if let (Some(a), Some(b)) =
                                        (self.point_coords(p0), self.point_coords(p1))
                                    {
                                        segs.push(WireSegment2D::Line { start: a, end: b });
                                    } else {
                                        valid = false;
                                    }
                                }
                                EdgePiece::Arc {
                                    center,
                                    start,
                                    end,
                                    ccw,
                                    ..
                                } => {
                                    if let (Some(c), Some(a0), Some(b0)) = (
                                        self.point_coords(center),
                                        self.point_coords(start),
                                        self.point_coords(end),
                                    ) {
                                        let (a, b, dir_ccw) =
                                            if *rev { (b0, a0, !ccw) } else { (a0, b0, ccw) };
                                        let mid = arc_midpoint(c, a, b, dir_ccw);
                                        segs.push(WireSegment2D::Arc3Pt {
                                            start: a,
                                            mid,
                                            end: b,
                                        });
                                    } else {
                                        valid = false;
                                    }
                                }
                            }
                        }
                        if valid && !segs.is_empty() {
                            profiles.push(ClosedProfile2D::WireLoop {
                                entity_ids: eids,
                                segments: segs,
                            });
                        }
                    }
                }
            }
        }

        profiles
    }
}

fn arc_midpoint(center: [f64; 2], start: [f64; 2], end: [f64; 2], ccw: bool) -> [f64; 2] {
    let r = ((start[0] - center[0]).powi(2) + (start[1] - center[1]).powi(2)).sqrt();
    let a0 = (start[1] - center[1]).atan2(start[0] - center[0]);
    let a1 = (end[1] - center[1]).atan2(end[0] - center[0]);
    let mut sweep = a1 - a0;
    if ccw {
        if sweep <= 0.0 {
            sweep += std::f64::consts::TAU;
        }
    } else if sweep >= 0.0 {
        sweep -= std::f64::consts::TAU;
    }
    let am = a0 + 0.5 * sweep;
    [center[0] + r * am.cos(), center[1] + r * am.sin()]
}

fn constraint_refs(c: &SketchConstraint, eid: EntityId) -> bool {
    match *c {
        SketchConstraint::Fixed { point, .. } => point == eid,
        SketchConstraint::Coincident { a, b, .. }
        | SketchConstraint::Horizontal { a, b, .. }
        | SketchConstraint::Vertical { a, b, .. }
        | SketchConstraint::Distance { a, b, .. }
        | SketchConstraint::HorizontalDistance { a, b, .. }
        | SketchConstraint::VerticalDistance { a, b, .. } => a == eid || b == eid,
        SketchConstraint::Radius { circle, .. } => circle == eid,
        SketchConstraint::Parallel { line_a, line_b, .. }
        | SketchConstraint::Perpendicular { line_a, line_b, .. }
        | SketchConstraint::EqualLength { line_a, line_b, .. }
        | SketchConstraint::Angle { line_a, line_b, .. } => line_a == eid || line_b == eid,
        SketchConstraint::EqualRadius {
            circle_a, circle_b, ..
        }
        | SketchConstraint::Concentric {
            circle_a, circle_b, ..
        } => circle_a == eid || circle_b == eid,
        SketchConstraint::TangentLineCircle { line, circle, .. } => line == eid || circle == eid,
        SketchConstraint::Symmetric {
            a, b, axis_line, ..
        } => a == eid || b == eid || axis_line == eid,
    }
}

fn collect_constraint_entities(c: &SketchConstraint, out: &mut HashSet<EntityId>) {
    match *c {
        SketchConstraint::Fixed { point, .. } => {
            out.insert(point);
        }
        SketchConstraint::Coincident { a, b, .. }
        | SketchConstraint::Horizontal { a, b, .. }
        | SketchConstraint::Vertical { a, b, .. }
        | SketchConstraint::Distance { a, b, .. }
        | SketchConstraint::HorizontalDistance { a, b, .. }
        | SketchConstraint::VerticalDistance { a, b, .. } => {
            out.insert(a);
            out.insert(b);
        }
        SketchConstraint::Radius { circle, .. } => {
            out.insert(circle);
        }
        SketchConstraint::Parallel { line_a, line_b, .. }
        | SketchConstraint::Perpendicular { line_a, line_b, .. }
        | SketchConstraint::EqualLength { line_a, line_b, .. }
        | SketchConstraint::Angle { line_a, line_b, .. } => {
            out.insert(line_a);
            out.insert(line_b);
        }
        SketchConstraint::EqualRadius {
            circle_a, circle_b, ..
        }
        | SketchConstraint::Concentric {
            circle_a, circle_b, ..
        } => {
            out.insert(circle_a);
            out.insert(circle_b);
        }
        SketchConstraint::TangentLineCircle { line, circle, .. } => {
            out.insert(line);
            out.insert(circle);
        }
        SketchConstraint::Symmetric {
            a, b, axis_line, ..
        } => {
            out.insert(a);
            out.insert(b);
            out.insert(axis_line);
        }
    }
}

fn solve_linear_system(n: usize, a: &mut [f64], b: &mut [f64]) -> Option<Vec<f64>> {
    for i in 0..n {
        let mut pivot = i;
        let mut max_val = a[i * n + i].abs();
        for r in (i + 1)..n {
            let v = a[r * n + i].abs();
            if v > max_val {
                max_val = v;
                pivot = r;
            }
        }
        if max_val < 1e-12 {
            return None;
        }
        if pivot != i {
            for c in i..n {
                a.swap(i * n + c, pivot * n + c);
            }
            b.swap(i, pivot);
        }
        let diag = a[i * n + i];
        for r in (i + 1)..n {
            let factor = a[r * n + i] / diag;
            if factor.abs() < 1e-15 {
                continue;
            }
            for c in i..n {
                a[r * n + c] -= factor * a[i * n + c];
            }
            b[r] -= factor * b[i];
        }
    }
    let mut x = vec![0.0_f64; n];
    for i in (0..n).rev() {
        let mut sum = b[i];
        for c in (i + 1)..n {
            sum -= a[i * n + c] * x[c];
        }
        x[i] = sum / a[i * n + i];
    }
    Some(x)
}

#[derive(Clone, Copy)]
enum PSlot {
    Fixed([f64; 2]),
    Var(usize),
}

enum CC {
    Fixed {
        point: PSlot,
        x: f64,
        y: f64,
    },
    Coincident {
        a: PSlot,
        b: PSlot,
    },
    Horizontal {
        a: PSlot,
        b: PSlot,
    },
    Vertical {
        a: PSlot,
        b: PSlot,
    },
    Distance {
        a: PSlot,
        b: PSlot,
        value: f64,
    },
    HorizontalDistance {
        a: PSlot,
        b: PSlot,
        value: f64,
    },
    VerticalDistance {
        a: PSlot,
        b: PSlot,
        value: f64,
    },
    Radius {
        rad: usize,
        value: f64,
    },
    Parallel {
        p0: PSlot,
        p1: PSlot,
        q0: PSlot,
        q1: PSlot,
    },
    Perpendicular {
        p0: PSlot,
        p1: PSlot,
        q0: PSlot,
        q1: PSlot,
    },
    EqualLength {
        p0: PSlot,
        p1: PSlot,
        q0: PSlot,
        q1: PSlot,
    },
    EqualRadius {
        ra: usize,
        rb: usize,
    },
    Concentric {
        ca: PSlot,
        cb: PSlot,
    },
    TangentLineCircle {
        p0: PSlot,
        p1: PSlot,
        c: PSlot,
        rad: usize,
    },
    Symmetric {
        a: PSlot,
        b: PSlot,
        q0: PSlot,
        q1: PSlot,
    },
    Angle {
        p0: PSlot,
        p1: PSlot,
        q0: PSlot,
        q1: PSlot,
        cos_target: f64,
    },
}

struct Compiled {
    id: ConstraintId,
    kind: CC,
    locals: Vec<usize>,
}

pub(crate) struct System {
    pub(crate) x0: Vec<f64>,
    compiled: Vec<Compiled>,
    var_map_pt: HashMap<EntityId, usize>,
    var_map_rad: HashMap<EntityId, usize>,
}

fn push_var_idx(locals: &mut Vec<usize>, g: usize) {
    if !locals.contains(&g) {
        locals.push(g);
    }
}

fn push_pt_slot(locals: &mut Vec<usize>, slot: &PSlot) {
    if let PSlot::Var(i) = *slot {
        push_var_idx(locals, i);
        push_var_idx(locals, i + 1);
    }
}

fn collect_cc_locals(kind: &CC) -> Vec<usize> {
    let mut locals = Vec::new();
    match kind {
        CC::Fixed { point, .. } => push_pt_slot(&mut locals, point),
        CC::Coincident { a, b }
        | CC::Horizontal { a, b }
        | CC::Vertical { a, b }
        | CC::Distance { a, b, .. }
        | CC::HorizontalDistance { a, b, .. }
        | CC::VerticalDistance { a, b, .. } => {
            push_pt_slot(&mut locals, a);
            push_pt_slot(&mut locals, b);
        }
        CC::Radius { rad, .. } => push_var_idx(&mut locals, *rad),
        CC::Parallel { p0, p1, q0, q1 }
        | CC::Perpendicular { p0, p1, q0, q1 }
        | CC::EqualLength { p0, p1, q0, q1 }
        | CC::Angle { p0, p1, q0, q1, .. } => {
            push_pt_slot(&mut locals, p0);
            push_pt_slot(&mut locals, p1);
            push_pt_slot(&mut locals, q0);
            push_pt_slot(&mut locals, q1);
        }
        CC::EqualRadius { ra, rb } => {
            push_var_idx(&mut locals, *ra);
            push_var_idx(&mut locals, *rb);
        }
        CC::Concentric { ca, cb } => {
            push_pt_slot(&mut locals, ca);
            push_pt_slot(&mut locals, cb);
        }
        CC::TangentLineCircle { p0, p1, c, rad } => {
            push_pt_slot(&mut locals, p0);
            push_pt_slot(&mut locals, p1);
            push_pt_slot(&mut locals, c);
            push_var_idx(&mut locals, *rad);
        }
        CC::Symmetric { a, b, q0, q1 } => {
            push_pt_slot(&mut locals, a);
            push_pt_slot(&mut locals, b);
            push_pt_slot(&mut locals, q0);
            push_pt_slot(&mut locals, q1);
        }
    }
    locals
}

fn eval_cc<T: Real>(
    kind: &CC,
    pt: &dyn Fn(&PSlot) -> [T; 2],
    rad: &dyn Fn(usize) -> T,
    out: &mut Vec<T>,
) {
    match *kind {
        CC::Fixed { ref point, x, y } => {
            let p = pt(point);
            out.push(p[0] - T::cst(x));
            out.push(p[1] - T::cst(y));
        }
        CC::Coincident { ref a, ref b } => {
            let pa = pt(a);
            let pb = pt(b);
            out.push(pa[0] - pb[0]);
            out.push(pa[1] - pb[1]);
        }
        CC::Horizontal { ref a, ref b } => {
            let pa = pt(a);
            let pb = pt(b);
            out.push(pa[1] - pb[1]);
        }
        CC::Vertical { ref a, ref b } => {
            let pa = pt(a);
            let pb = pt(b);
            out.push(pa[0] - pb[0]);
        }
        CC::Distance {
            ref a,
            ref b,
            value,
        } => {
            let pa = pt(a);
            let pb = pt(b);
            let dx = pb[0] - pa[0];
            let dy = pb[1] - pa[1];
            let d = (dx * dx + dy * dy).sqrt().max_c(1e-9);
            out.push(d - T::cst(value));
        }
        CC::HorizontalDistance {
            ref a,
            ref b,
            value,
        } => {
            let pa = pt(a);
            let pb = pt(b);
            out.push((pb[0] - pa[0]) - T::cst(value));
        }
        CC::VerticalDistance {
            ref a,
            ref b,
            value,
        } => {
            let pa = pt(a);
            let pb = pt(b);
            out.push((pb[1] - pa[1]) - T::cst(value));
        }
        CC::Radius {
            rad: r_idx,
            value,
        } => {
            out.push(rad(r_idx) - T::cst(value));
        }
        CC::Parallel {
            ref p0,
            ref p1,
            ref q0,
            ref q1,
        } => {
            let p0 = pt(p0);
            let p1 = pt(p1);
            let q0 = pt(q0);
            let q1 = pt(q1);
            let ux = p1[0] - p0[0];
            let uy = p1[1] - p0[1];
            let vx = q1[0] - q0[0];
            let vy = q1[1] - q0[1];
            let scale = ((ux * ux + uy * uy).sqrt() * (vx * vx + vy * vy).sqrt()).max_c(1e-6);
            out.push((ux * vy - uy * vx) / scale);
        }
        CC::Perpendicular {
            ref p0,
            ref p1,
            ref q0,
            ref q1,
        } => {
            let p0 = pt(p0);
            let p1 = pt(p1);
            let q0 = pt(q0);
            let q1 = pt(q1);
            let ux = p1[0] - p0[0];
            let uy = p1[1] - p0[1];
            let vx = q1[0] - q0[0];
            let vy = q1[1] - q0[1];
            let scale = ((ux * ux + uy * uy).sqrt() * (vx * vx + vy * vy).sqrt()).max_c(1e-6);
            out.push((ux * vx + uy * vy) / scale);
        }
        CC::EqualLength {
            ref p0,
            ref p1,
            ref q0,
            ref q1,
        } => {
            let p0 = pt(p0);
            let p1 = pt(p1);
            let q0 = pt(q0);
            let q1 = pt(q1);
            let dx1 = p1[0] - p0[0];
            let dy1 = p1[1] - p0[1];
            let dx2 = q1[0] - q0[0];
            let dy2 = q1[1] - q0[1];
            let la = (dx1 * dx1 + dy1 * dy1).sqrt();
            let lb = (dx2 * dx2 + dy2 * dy2).sqrt();
            out.push(la - lb);
        }
        CC::EqualRadius { ra, rb } => {
            out.push(rad(ra) - rad(rb));
        }
        CC::Concentric { ref ca, ref cb } => {
            let pa = pt(ca);
            let pb = pt(cb);
            out.push(pa[0] - pb[0]);
            out.push(pa[1] - pb[1]);
        }
        CC::TangentLineCircle {
            ref p0,
            ref p1,
            ref c,
            rad: r_idx,
        } => {
            let p0 = pt(p0);
            let p1 = pt(p1);
            let c_pt = pt(c);
            let dx = p1[0] - p0[0];
            let dy = p1[1] - p0[1];
            let len = (dx * dx + dy * dy).sqrt().max_c(1e-6);
            let dist = ((c_pt[0] - p0[0]) * dy - (c_pt[1] - p0[1]) * dx).abs() / len;
            out.push(dist - rad(r_idx));
        }
        CC::Symmetric {
            ref a,
            ref b,
            ref q0,
            ref q1,
        } => {
            let pa = pt(a);
            let pb = pt(b);
            let q0 = pt(q0);
            let q1 = pt(q1);
            let ax = q1[0] - q0[0];
            let ay = q1[1] - q0[1];
            let alen = (ax * ax + ay * ay).sqrt().max_c(1e-6);
            let ux = ax / alen;
            let uy = ay / alen;
            let half = T::cst(0.5);
            let mx = half * (pa[0] + pb[0]) - q0[0];
            let my = half * (pa[1] + pb[1]) - q0[1];
            out.push(mx * uy - my * ux);
            let sx = pb[0] - pa[0];
            let sy = pb[1] - pa[1];
            out.push(sx * ux + sy * uy);
        }
        CC::Angle {
            ref p0,
            ref p1,
            ref q0,
            ref q1,
            cos_target,
        } => {
            let p0 = pt(p0);
            let p1 = pt(p1);
            let q0 = pt(q0);
            let q1 = pt(q1);
            let ux = p1[0] - p0[0];
            let uy = p1[1] - p0[1];
            let vx = q1[0] - q0[0];
            let vy = q1[1] - q0[1];
            let lu = (ux * ux + uy * uy).sqrt().max_c(1e-6);
            let lv = (vx * vx + vy * vy).sqrt().max_c(1e-6);
            let cos_actual = (ux * vx + uy * vy) / (lu * lv);
            out.push(cos_actual - T::cst(cos_target));
        }
    }
}

impl System {
    pub(crate) fn residuals(&self, vars: &[f64]) -> (Vec<f64>, Vec<ConstraintId>) {
        let pt = |slot: &PSlot| -> [f64; 2] {
            match *slot {
                PSlot::Fixed(p) => p,
                PSlot::Var(i) => [vars[i], vars[i + 1]],
            }
        };
        let rad = |r: usize| -> f64 { vars[r] };
        let mut res = Vec::with_capacity(self.compiled.len() * 2);
        let mut owners = Vec::with_capacity(self.compiled.len() * 2);
        let mut tmp = Vec::with_capacity(2);
        for c in &self.compiled {
            tmp.clear();
            eval_cc(&c.kind, &pt, &rad, &mut tmp);
            for v in &tmp {
                res.push(*v);
                owners.push(c.id);
            }
        }
        (res, owners)
    }

    pub(crate) fn jacobian_sparse(&self, vars: &[f64]) -> Vec<Vec<(usize, f64)>> {
        let mut rows = Vec::with_capacity(self.compiled.len() * 2);
        let mut tmp = Vec::with_capacity(2);
        for c in &self.compiled {
            let locals = &c.locals;
            let pt = |slot: &PSlot| -> [Dual; 2] {
                match *slot {
                    PSlot::Fixed([x, y]) => [Dual::cst(x), Dual::cst(y)],
                    PSlot::Var(gx) => {
                        let kx = locals.iter().position(|&g| g == gx).unwrap();
                        let ky = locals.iter().position(|&g| g == gx + 1).unwrap();
                        [Dual::var(vars[gx], kx), Dual::var(vars[gx + 1], ky)]
                    }
                }
            };
            let rad = |gr: usize| -> Dual {
                let kr = locals.iter().position(|&g| g == gr).unwrap();
                Dual::var(vars[gr], kr)
            };
            tmp.clear();
            eval_cc(&c.kind, &pt, &rad, &mut tmp);
            for dval in &tmp {
                let mut row = Vec::with_capacity(locals.len());
                for (k, &g) in locals.iter().enumerate() {
                    let dv = dval.d[k];
                    if dv != 0.0 {
                        row.push((g, dv));
                    }
                }
                row.sort_unstable_by_key(|&(col, _)| col);
                rows.push(row);
            }
        }
        rows
    }
}

fn has_hv_constraint(
    constraints: &[SketchConstraint],
    horizontal: bool,
    a: EntityId,
    b: EntityId,
) -> bool {
    constraints.iter().any(|c| match *c {
        SketchConstraint::Horizontal {
            a: ca, b: cb, ..
        } if horizontal => (ca == a && cb == b) || (ca == b && cb == a),
        SketchConstraint::Vertical {
            a: ca, b: cb, ..
        } if !horizontal => (ca == a && cb == b) || (ca == b && cb == a),
        _ => false,
    })
}

fn has_coincident_constraint(
    constraints: &[SketchConstraint],
    a: EntityId,
    b: EntityId,
) -> bool {
    constraints.iter().any(|c| match *c {
        SketchConstraint::Coincident { a: ca, b: cb, .. } => {
            (ca == a && cb == b) || (ca == b && cb == a)
        }
        _ => false,
    })
}

fn has_concentric_constraint(
    constraints: &[SketchConstraint],
    ca: EntityId,
    cb: EntityId,
) -> bool {
    constraints.iter().any(|c| match *c {
        SketchConstraint::Concentric {
            circle_a, circle_b, ..
        } => (circle_a == ca && circle_b == cb) || (circle_a == cb && circle_b == ca),
        _ => false,
    })
}

fn sparse_dot(a: &[(usize, f64)], b: &[(usize, f64)]) -> f64 {
    let (mut i, mut j) = (0, 0);
    let mut sum = 0.0;
    while i < a.len() && j < b.len() {
        match a[i].0.cmp(&b[j].0) {
            std::cmp::Ordering::Less => i += 1,
            std::cmp::Ordering::Greater => j += 1,
            std::cmp::Ordering::Equal => {
                sum += a[i].1 * b[j].1;
                i += 1;
                j += 1;
            }
        }
    }
    sum
}

fn sparse_sub_scaled(a: &[(usize, f64)], b: &[(usize, f64)], scale: f64) -> Vec<(usize, f64)> {
    let mut out = Vec::with_capacity(a.len() + b.len());
    let (mut i, mut j) = (0, 0);
    while i < a.len() && j < b.len() {
        match a[i].0.cmp(&b[j].0) {
            std::cmp::Ordering::Less => {
                out.push(a[i]);
                i += 1;
            }
            std::cmp::Ordering::Greater => {
                let v = -scale * b[j].1;
                if v != 0.0 {
                    out.push((b[j].0, v));
                }
                j += 1;
            }
            std::cmp::Ordering::Equal => {
                let v = a[i].1 - scale * b[j].1;
                if v.abs() > 1e-16 {
                    out.push((a[i].0, v));
                }
                i += 1;
                j += 1;
            }
        }
    }
    while i < a.len() {
        out.push(a[i]);
        i += 1;
    }
    while j < b.len() {
        let v = -scale * b[j].1;
        if v != 0.0 {
            out.push((b[j].0, v));
        }
        j += 1;
    }
    out
}

fn redundant_constraint_ids(
    rows: &[Vec<(usize, f64)>],
    owners: &[ConstraintId],
    _n: usize,
) -> Vec<ConstraintId> {
    let mut basis: Vec<Vec<(usize, f64)>> = Vec::new();
    let mut out = Vec::new();
    for (row, &cid) in rows.iter().zip(owners.iter()) {
        let orig_norm = sparse_dot(row, row).sqrt();
        let mut rem = row.clone();
        for q in &basis {
            let proj = sparse_dot(&rem, q);
            if proj != 0.0 {
                rem = sparse_sub_scaled(&rem, q, proj);
            }
        }
        let rem_norm = sparse_dot(&rem, &rem).sqrt();
        if rem_norm < 1e-8 * orig_norm.max(1.0) {
            if !out.contains(&cid) {
                out.push(cid);
            }
        } else if rem_norm > 0.0 {
            let inv = 1.0 / rem_norm;
            for (_, v) in &mut rem {
                *v *= inv;
            }
            rem.retain(|(_, v)| v.abs() > 1e-15);
            basis.push(rem);
        }
    }
    out
}

#[cfg(test)]
fn compute_jacobian(
    x: &[f64],
    m: usize,
    eval: &dyn Fn(&[f64]) -> (Vec<f64>, Vec<ConstraintId>),
) -> Vec<f64> {
    let n = x.len();
    let mut jac = vec![0.0_f64; m * n];
    let mut x_pert = x.to_vec();
    let eps = 1e-6;
    for j in 0..n {
        let h = eps * x[j].abs().max(1.0);
        x_pert[j] = x[j] + h;
        let (rp, _) = eval(&x_pert);
        x_pert[j] = x[j] - h;
        let (rm, _) = eval(&x_pert);
        x_pert[j] = x[j];
        let denom = 2.0 * h;
        for i in 0..m {
            jac[i * n + j] = (rp[i] - rm[i]) / denom;
        }
    }
    jac
}

fn matrix_rank(m: usize, n: usize, mat: &[f64]) -> usize {
    if m == 0 || n == 0 {
        return 0;
    }
    let mut work = mat.to_vec();
    let max_entry = work.iter().map(|v| v.abs()).fold(0.0_f64, f64::max);
    let tol = 1e-9 * max_entry.max(1.0);
    let mut rank = 0usize;
    for col in 0..n {
        if rank >= m {
            break;
        }
        let mut pivot = rank;
        let mut max_val = work[rank * n + col].abs();
        for r in (rank + 1)..m {
            let v = work[r * n + col].abs();
            if v > max_val {
                max_val = v;
                pivot = r;
            }
        }
        if max_val <= tol {
            continue;
        }
        if pivot != rank {
            for c in col..n {
                work.swap(rank * n + c, pivot * n + c);
            }
        }
        let diag = work[rank * n + col];
        for r in (rank + 1)..m {
            let factor = work[r * n + col] / diag;
            if factor.abs() < 1e-15 {
                continue;
            }
            for c in col..n {
                work[r * n + c] -= factor * work[rank * n + c];
            }
        }
        rank += 1;
    }
    rank
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn constrained_rectangle_solves_and_extracts_loop() {
        let mut sk = Sketch2D::new();
        sk.add_constrained_rect(0.0, 0.0, 80.0, 50.0);
        if let SketchEntity::Point { x, y, .. } = &mut sk.entities[2] {
            *x = 92.0;
            *y = 41.0;
        }
        let report = sk.solve();
        assert_eq!(report.status, SolveStatus::FullyDefined);
        assert!(report.max_residual < 1e-5, "res={}", report.max_residual);

        let profiles = sk.extract_profiles();
        assert_eq!(profiles.len(), 1);
        match &profiles[0] {
            ClosedProfile2D::Polygon { points, .. } => {
                assert_eq!(points.len(), 4);
                assert!((points[2][0] - 80.0).abs() < 1e-4);
                assert!((points[2][1] - 50.0).abs() < 1e-4);
            }
            _ => panic!("expected polygon"),
        }
    }

    #[test]
    fn concentric_equal_radius_and_slot_extraction() {
        let mut sk = Sketch2D::new();
        let c1 = sk.add_circle(10.0, 15.0, 20.0, false);
        let c2 = sk.add_circle(45.0, -8.0, 12.0, false);
        // Fix c1 center and radius, make c2 concentric and equal radius
        if let SketchEntity::Point { fixed, .. } = &mut sk.entities[0] {
            *fixed = true;
        }
        sk.add_constraint(SketchConstraint::Radius {
            id: 0,
            circle: c1,
            value: 25.0,
        });
        sk.add_constraint(SketchConstraint::Concentric {
            id: 0,
            circle_a: c1,
            circle_b: c2,
        });
        sk.add_constraint(SketchConstraint::EqualRadius {
            id: 0,
            circle_a: c1,
            circle_b: c2,
        });
        let rep = sk.solve();
        assert_eq!(rep.status, SolveStatus::FullyDefined);
        assert!(rep.max_residual < 1e-5);

        sk.add_slot(-20.0, 0.0, 20.0, 0.0, 12.0, false);
        let profs = sk.extract_profiles();
        assert_eq!(profs.len(), 3);
        assert!(matches!(profs[2], ClosedProfile2D::WireLoop { .. }));
    }

    #[test]
    fn offset_mirror_and_trim_ops() {
        let mut sk = Sketch2D::new();
        let c = sk.add_circle(30.0, 0.0, 10.0, false);
        assert_eq!(sk.offset_all(5.0), 1);
        assert_eq!(sk.mirror_all(true), 2);
        assert!(sk.trim_entity(c));
        assert_eq!(sk.extract_profiles().len(), 3);
    }

    #[test]
    fn rank_based_dof_counts_correctly() {
        let mut sk = Sketch2D::new();
        let p1 = sk.add_point(0.0, 0.0, false);
        let p2 = sk.add_point(30.0, 12.0, false);
        sk.add_constraint(SketchConstraint::Horizontal {
            id: 0,
            a: p1,
            b: p2,
        });
        let rep = sk.solve();
        assert_eq!(rep.num_variables, 4);
        assert_eq!(rep.rank, 1);
        assert_eq!(rep.degrees_of_freedom, 3);
        assert_eq!(rep.status, SolveStatus::UnderDefined);
    }

    #[test]
    fn redundant_but_consistent_is_overdefined() {
        let mut sk = Sketch2D::new();
        let p1 = sk.add_point(0.0, 0.0, true);
        let p2 = sk.add_point(10.0, 5.0, false);
        sk.add_constraint(SketchConstraint::HorizontalDistance {
            id: 0,
            a: p1,
            b: p2,
            value: 50.0,
        });
        sk.add_constraint(SketchConstraint::Horizontal {
            id: 0,
            a: p1,
            b: p2,
        });
        sk.add_constraint(SketchConstraint::VerticalDistance {
            id: 0,
            a: p1,
            b: p2,
            value: 0.0,
        });
        let rep = sk.solve();
        assert_eq!(rep.status, SolveStatus::OverDefined);
        assert!(rep.max_residual < 1e-6, "res={}", rep.max_residual);
        assert!(rep.redundant_equations >= 1);
        assert_eq!(rep.degrees_of_freedom, 0);
    }

    #[test]
    fn conflicting_dimensions_are_inconsistent() {
        let mut sk = Sketch2D::new();
        let p1 = sk.add_point(0.0, 0.0, true);
        let p2 = sk.add_point(20.0, 5.0, false);
        sk.add_constraint(SketchConstraint::Distance {
            id: 0,
            a: p1,
            b: p2,
            value: 50.0,
        });
        sk.add_constraint(SketchConstraint::HorizontalDistance {
            id: 0,
            a: p1,
            b: p2,
            value: 80.0,
        });
        sk.add_constraint(SketchConstraint::VerticalDistance {
            id: 0,
            a: p1,
            b: p2,
            value: 0.0,
        });
        let rep = sk.solve();
        assert_eq!(rep.status, SolveStatus::Inconsistent);
        assert!(!rep.conflicting_constraints.is_empty());
        let coords = sk.point_coords(p2).unwrap();
        assert!(coords[0].is_finite() && coords[1].is_finite());
    }

    #[test]
    fn ad_jacobian_matches_central_differences() {
        let mut sk = Sketch2D::new();
        let p0 = sk.add_point(0.0, 0.0, true);
        let p1 = sk.add_point(23.5, 4.2, false);
        let p2 = sk.add_point(41.0, 29.0, false);
        let p3 = sk.add_point(12.3, 33.7, false);
        let p4 = sk.add_point(-18.0, 14.5, false);
        let p5 = sk.add_point(-5.0, -21.0, false);

        let l1 = sk.add_line(p0, p1, false);
        let l2 = sk.add_line(p2, p3, false);
        let l3 = sk.add_line(p4, p5, false);
        let c1 = sk.add_circle(9.5, -6.5, 11.2, false);
        let c2 = sk.add_circle(12.1, -8.3, 7.4, false);

        sk.add_constraint(SketchConstraint::Fixed {
            id: 0,
            point: p1,
            x: 20.0,
            y: 0.0,
        });
        sk.add_constraint(SketchConstraint::Coincident {
            id: 0,
            a: p1,
            b: p2,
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
        sk.add_constraint(SketchConstraint::Distance {
            id: 0,
            a: p1,
            b: p3,
            value: 35.0,
        });
        sk.add_constraint(SketchConstraint::HorizontalDistance {
            id: 0,
            a: p1,
            b: p4,
            value: -40.0,
        });
        sk.add_constraint(SketchConstraint::VerticalDistance {
            id: 0,
            a: p2,
            b: p5,
            value: -45.0,
        });
        sk.add_constraint(SketchConstraint::Radius {
            id: 0,
            circle: c1,
            value: 15.0,
        });
        sk.add_constraint(SketchConstraint::Parallel {
            id: 0,
            line_a: l1,
            line_b: l2,
        });
        sk.add_constraint(SketchConstraint::Perpendicular {
            id: 0,
            line_a: l1,
            line_b: l3,
        });
        sk.add_constraint(SketchConstraint::EqualLength {
            id: 0,
            line_a: l1,
            line_b: l2,
        });
        sk.add_constraint(SketchConstraint::EqualRadius {
            id: 0,
            circle_a: c1,
            circle_b: c2,
        });
        sk.add_constraint(SketchConstraint::Concentric {
            id: 0,
            circle_a: c1,
            circle_b: c2,
        });
        sk.add_constraint(SketchConstraint::TangentLineCircle {
            id: 0,
            line: l2,
            circle: c1,
        });
        sk.add_constraint(SketchConstraint::Symmetric {
            id: 0,
            a: p2,
            b: p4,
            axis_line: l3,
        });
        sk.add_constraint(SketchConstraint::Angle {
            id: 0,
            line_a: l1,
            line_b: l3,
            angle_deg: 37.0,
        });

        let sys = sk.build_system();
        let x = &sys.x0;
        let (r0, _) = sys.residuals(x);
        let m = r0.len();
        let n = x.len();
        let rows = sys.jacobian_sparse(x);
        assert_eq!(rows.len(), m);

        let mut ad_dense = vec![0.0_f64; m * n];
        for (i, row) in rows.iter().enumerate() {
            for &(c, v) in row {
                ad_dense[i * n + c] = v;
            }
        }
        let num_dense = compute_jacobian(x, m, &|v| sys.residuals(v));
        for i in 0..m {
            for j in 0..n {
                let diff = (ad_dense[i * n + j] - num_dense[i * n + j]).abs();
                let tol = 1e-4 * x[j].abs().max(1.0);
                assert!(
                    diff < tol,
                    "J[{i},{j}] mismatch: ad={} num={} diff={diff} tol={tol}",
                    ad_dense[i * n + j],
                    num_dense[i * n + j]
                );
            }
        }
    }

    #[test]
    fn large_sketch_solves_fast() {
        let mut sk = Sketch2D::new();
        for k in 0..40 {
            let ox = (k as f64) * 100.0;
            sk.add_constrained_rect(ox, 0.0, 50.0, 30.0);
        }
        let mut free_idx = 0usize;
        for ent in &mut sk.entities {
            if let SketchEntity::Point {
                x, y, fixed: false, ..
            } = ent
            {
                if free_idx % 3 == 0 {
                    *x += 3.0;
                    *y += 3.0;
                }
                free_idx += 1;
            }
        }
        let t0 = std::time::Instant::now();
        let rep = sk.solve();
        let elapsed = t0.elapsed();
        eprintln!(
            "large_sketch_solves_fast (40 rects, n={}, m={}): {:?} ({} iters)",
            rep.num_variables, rep.num_equations, elapsed, rep.iterations
        );
        assert!(elapsed.as_secs_f64() < 2.0, "took {:?}", elapsed);
        assert_eq!(rep.status, SolveStatus::FullyDefined);
        assert!(rep.max_residual < 1e-6, "res={}", rep.max_residual);
    }

    #[test]
    fn redundant_constraints_are_localized() {
        let mut sk = Sketch2D::new();
        let p1 = sk.add_point(0.0, 0.0, true);
        let p2 = sk.add_point(10.0, 5.0, false);
        sk.add_constraint(SketchConstraint::HorizontalDistance {
            id: 0,
            a: p1,
            b: p2,
            value: 50.0,
        });
        sk.add_constraint(SketchConstraint::Horizontal {
            id: 0,
            a: p1,
            b: p2,
        });
        let red_id = sk.add_constraint(SketchConstraint::VerticalDistance {
            id: 0,
            a: p1,
            b: p2,
            value: 0.0,
        });
        let rep = sk.solve();
        assert_eq!(rep.status, SolveStatus::OverDefined);
        assert!(
            rep.redundant_constraints.contains(&red_id),
            "expected #{red_id} in {:?}",
            rep.redundant_constraints
        );
    }

    #[test]
    fn infer_relations_adds_hv_and_coincident() {
        let mut sk = Sketch2D::new();
        // Near-rectangle with 0.5 deg tilt on top edge + two close points (0.3 mm)
        let p0 = sk.add_point(0.0, 0.0, true);
        let p1 = sk.add_point(40.0, 0.35, false); // ~0.5 deg from horizontal
        let p2 = sk.add_point(40.1, 25.0, false);
        let p3 = sk.add_point(0.0, 25.0, false);
        sk.add_line(p0, p1, false);
        sk.add_line(p1, p2, false);
        sk.add_line(p2, p3, false);
        sk.add_line(p3, p0, false);

        let pa = sk.add_point(80.0, 10.0, false);
        let pb = sk.add_point(80.3, 10.0, false);

        let added = sk.infer_relations(1.0, 3.0);
        assert!(added >= 5, "expected >=5 inferred relations, got {added}");
        let ca = sk.point_coords(pa).unwrap();
        let cb = sk.point_coords(pb).unwrap();
        let dist = ((cb[0] - ca[0]).powi(2) + (cb[1] - ca[1]).powi(2)).sqrt();
        assert!(dist < 1e-6, "coincident points did not merge: dist={dist}");
    }

    #[test]
    fn infer_relations_skips_existing() {
        let mut sk = Sketch2D::new();
        sk.add_constrained_rect(0.0, 0.0, 80.0, 50.0);
        assert_eq!(sk.infer_relations(1.0, 3.0), 0);
    }

    #[test]
    fn sketch_fillet_chamfer_polygon_and_patterns_work() {
        let mut sk = Sketch2D::new();
        let p0 = sk.add_point(0.0, 0.0, true);
        let p1 = sk.add_point(40.0, 0.0, false);
        let p2 = sk.add_point(40.0, 30.0, false);
        let p3 = sk.add_point(0.0, 30.0, false);
        let l0 = sk.add_line(p0, p1, false);
        let l1 = sk.add_line(p1, p2, false);
        let l2 = sk.add_line(p2, p3, false);
        let l3 = sk.add_line(p3, p0, false);

        // Fillet corner at (40,0) with R=5
        let arc_id = sk.fillet_corner(l0, l1, 5.0).expect("fillet arc");
        assert!(sk.entities.iter().any(|e| e.id() == arc_id));

        // Chamfer corner at (0,30) with d=4
        let ch_id = sk.chamfer_corner(l2, l3, 4.0).expect("chamfer line");
        assert!(sk.entities.iter().any(|e| e.id() == ch_id));

        // Toggle construction excludes entity from solid profile
        let mut sk_c = Sketch2D::new();
        let c1 = sk_c.add_circle(0.0, 0.0, 20.0, false);
        assert_eq!(sk_c.extract_profiles().len(), 1);
        assert_eq!(sk_c.toggle_construction(c1), Some(true));
        assert_eq!(sk_c.extract_profiles().len(), 0);

        // Regular hexagon + circular pattern of circles
        let mut sk_p = Sketch2D::new();
        let hex = sk_p.add_polygon(0.0, 0.0, 25.0, 6, false);
        assert_eq!(hex.len(), 6);
        assert_eq!(sk_p.extract_profiles().len(), 1);

        let mut sk_pat = Sketch2D::new();
        sk_pat.add_circle(30.0, 0.0, 4.0, false);
        assert_eq!(sk_pat.circular_pattern_all(0.0, 0.0, 6, 360.0), 5);
        assert_eq!(sk_pat.extract_profiles().len(), 6);

        let mut sk_lin = Sketch2D::new();
        sk_lin.add_circle(0.0, 0.0, 3.0, false);
        assert_eq!(sk_lin.linear_pattern_all(3, 15.0, 2, 15.0), 5);
        assert_eq!(sk_lin.extract_profiles().len(), 6);
    }

    #[test]
    fn interactive_trim_split_extend_arc3pt_and_drag_work() {
        let mut sk = Sketch2D::new();
        let p0 = sk.add_point(0.0, 0.0, false);
        let p1 = sk.add_point(40.0, 0.0, false);
        let l_horiz = sk.add_line(p0, p1, false);
        let p2 = sk.add_point(20.0, -10.0, false);
        let p3 = sk.add_point(20.0, 10.0, false);
        let _l_cut = sk.add_line(p2, p3, false);

        // Trim right half of l_horiz at (30, 0): leaves [0..20] intact
        assert!(sk.trim_segment_at(l_horiz, 30.0, 0.0));
        let remaining_horiz: Vec<_> = sk
            .entities
            .iter()
            .filter_map(|e| match *e {
                SketchEntity::Line { id, start, end, .. } => {
                    let a = sk.point_coords(start)?;
                    let b = sk.point_coords(end)?;
                    if (a[1]).abs() < 1e-4 && (b[1]).abs() < 1e-4 {
                        Some((id, a, b))
                    } else {
                        None
                    }
                }
                _ => None,
            })
            .collect();
        assert_eq!(remaining_horiz.len(), 1);
        assert!((remaining_horiz[0].2[0] - 20.0).abs() < 1e-3);

        // Split remaining line at midpoint (10, 0)
        let (mid_pt, _l1, l2) = sk.split_line_at(remaining_horiz[0].0, 10.0, 0.0).expect("split");
        assert!((sk.point_coords(mid_pt).unwrap()[0] - 10.0).abs() < 1e-3);

        // Add vertical boundary at x=50 and extend l2 toward it
        let pb0 = sk.add_point(50.0, -20.0, true);
        let pb1 = sk.add_point(50.0, 20.0, true);
        sk.add_line(pb0, pb1, false);
        // Move l2's right endpoint back to x=15 so extending past x=20 hits x=20 first
        assert!(sk.extend_line_to_nearest(l2, 20.0, 0.0));
        let (_, end2) = sk.line_endpoints(l2).unwrap();
        assert!((sk.point_coords(end2).unwrap()[0] - 50.0).abs() < 1e-3);

        // 3-point arc through (0,10) -> (10,20) -> (20,10) has center (10,10), R=10
        let arc_id = sk.add_arc_3pt(0.0, 10.0, 10.0, 20.0, 20.0, 10.0, false).expect("arc3pt");
        let arc_center = sk.entities.iter().find_map(|e| match *e {
            SketchEntity::Arc { id, center, .. } if id == arc_id => sk.point_coords(center),
            _ => None,
        }).unwrap();
        assert!((arc_center[0] - 10.0).abs() < 1e-6 && (arc_center[1] - 10.0).abs() < 1e-6);

        // Centerline is construction geometry
        let cl = sk.add_centerline(0.0, 0.0, 0.0, 50.0);
        assert!(sk.entities.iter().find(|e| e.id() == cl).unwrap().is_construction());
    }

    #[test]
    fn sketch_validate_inputs_rejects_nan_inf_negative_and_stale_ids() {
        let mut sk = Sketch2D::new();
        sk.add_circle(0.0, 0.0, f64::NAN, false);
        assert!(!sk.validate_inputs().is_empty(), "NaN circle radius must fail validation");

        let mut sk2 = Sketch2D::new();
        sk2.add_rectangle(f64::INFINITY, 0.0, 10.0, 10.0, false);
        assert!(!sk2.validate_inputs().is_empty(), "Inf rectangle center must fail validation");

        let mut sk3 = Sketch2D::new();
        sk3.add_line(99, 100, false);
        assert!(!sk3.validate_inputs().is_empty(), "Stale point IDs in line must fail validation");

        let mut sk4 = Sketch2D::new();
        sk4.add_circle(0.0, 0.0, 20.0, false);
        assert!(sk4.validate_inputs().is_empty(), "Valid sketch must pass validation");
    }
}

fn seg_seg_intersection(a: [f64; 2], b: [f64; 2], c: [f64; 2], d: [f64; 2]) -> Option<(f64, f64)> {
    let r = [b[0] - a[0], b[1] - a[1]];
    let s = [d[0] - c[0], d[1] - c[1]];
    let denom = r[0] * s[1] - r[1] * s[0];
    if denom.abs() < 1e-10 {
        return None;
    }
    let qmp = [c[0] - a[0], c[1] - a[1]];
    let t = (qmp[0] * s[1] - qmp[1] * s[0]) / denom;
    let u = (qmp[0] * r[1] - qmp[1] * r[0]) / denom;
    Some((t, u))
}

fn seg_circle_intersections(a: [f64; 2], b: [f64; 2], c: [f64; 2], r: f64) -> Vec<f64> {
    let d = [b[0] - a[0], b[1] - a[1]];
    let f = [a[0] - c[0], a[1] - c[1]];
    let qa = d[0] * d[0] + d[1] * d[1];
    if qa < 1e-12 {
        return Vec::new();
    }
    let qb = 2.0 * (f[0] * d[0] + f[1] * d[1]);
    let qc = f[0] * f[0] + f[1] * f[1] - r * r;
    let disc = qb * qb - 4.0 * qa * qc;
    if disc < 0.0 {
        return Vec::new();
    }
    let s = disc.sqrt();
    let mut out = Vec::new();
    for t in [(-qb - s) / (2.0 * qa), (-qb + s) / (2.0 * qa)] {
        if (0.0..=1.0).contains(&t) {
            out.push(t);
        }
    }
    out
}
