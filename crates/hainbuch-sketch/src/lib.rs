//! Pure-Rust industrial 2D/3D parametric sketch model, iterative Gauss-Newton/LM constraint solver,
//! sketch editing ops (Offset, Mirror, Trim), and exact closed-profile extraction (including
//! analytical circles, arcs, ellipses, B-splines, slots, and polygons) for OpenCASCADE B-Rep modeling.

mod ad;
pub mod sketch3d;

pub use sketch3d::{evaluate_spline_3d, Sketch3D, Sketch3DEntity};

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
    /// Analytical 2D ellipse defined by center point, semi-axes `rx`, `ry`, and rotation `rotation_rad`.
    Ellipse {
        id: EntityId,
        center: EntityId,
        rx: f64,
        ry: f64,
        #[serde(default)]
        rotation_rad: f64,
        #[serde(default)]
        construction: bool,
    },
    /// Interpolating 2D B-Spline / Catmull-Rom curve through ordered control points.
    Spline {
        id: EntityId,
        control_points: Vec<EntityId>,
        #[serde(default)]
        closed: bool,
        #[serde(default)]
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
            | SketchEntity::Slot { id, .. }
            | SketchEntity::Ellipse { id, .. }
            | SketchEntity::Spline { id, .. } => *id,
        }
    }

    pub fn entity_id(&self) -> EntityId {
        self.id()
    }

    pub fn is_construction(&self) -> bool {
        match self {
            SketchEntity::Point { construction, .. }
            | SketchEntity::Line { construction, .. }
            | SketchEntity::Circle { construction, .. }
            | SketchEntity::Arc { construction, .. }
            | SketchEntity::Rectangle { construction, .. }
            | SketchEntity::Slot { construction, .. }
            | SketchEntity::Ellipse { construction, .. }
            | SketchEntity::Spline { construction, .. } => *construction,
        }
    }

    pub fn set_construction(&mut self, value: bool) {
        match self {
            SketchEntity::Point { construction, .. }
            | SketchEntity::Line { construction, .. }
            | SketchEntity::Circle { construction, .. }
            | SketchEntity::Arc { construction, .. }
            | SketchEntity::Rectangle { construction, .. }
            | SketchEntity::Slot { construction, .. }
            | SketchEntity::Ellipse { construction, .. }
            | SketchEntity::Spline { construction, .. } => {
                *construction = value;
            }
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
    /// Fixes both semi-axes (`rx`, `ry`) of an `Ellipse` entity so it can reach `FullyDefined`.
    EllipseRadii {
        id: ConstraintId,
        ellipse: EntityId,
        rx: f64,
        ry: f64,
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
            | SketchConstraint::Angle { id, .. }
            | SketchConstraint::EllipseRadii { id, .. } => *id,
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
    /// Analytical 2D ellipse loop.
    Ellipse {
        entity_id: EntityId,
        cx: f64,
        cy: f64,
        rx: f64,
        ry: f64,
        rotation_rad: f64,
    },
    /// Smooth closed 2D B-Spline loop through control points.
    BSplineLoop {
        entity_id: EntityId,
        control_points: Vec<[f64; 2]>,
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

/// Candidate conflict/redundancy resolution generated by the SketchXpert auto-repair engine.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SketchRepairSuggestion {
    pub remove_constraint_ids: Vec<ConstraintId>,
    pub resulting_status: SolveStatus,
    pub resulting_dof: i32,
    pub resulting_max_residual: f64,
    pub reason_de: String,
}

/// Pure-Rust 2D curve representation produced by 3D-to-2D edge/face projection ("Convert Entities").
#[derive(Debug, Clone, Serialize, Deserialize)]
pub enum ProjectedInput2D {
    Line {
        start: [f64; 2],
        end: [f64; 2],
    },
    Circle {
        cx: f64,
        cy: f64,
        radius: f64,
    },
    Arc3Pt {
        start: [f64; 2],
        mid: [f64; 2],
        end: [f64; 2],
    },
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
        let r = if radius.is_finite() {
            radius.max(0.05)
        } else {
            radius
        };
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
        let w = if width.is_finite() {
            width.max(0.1)
        } else {
            width
        };
        let h = if height.is_finite() {
            height.max(0.1)
        } else {
            height
        };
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
        let w = if width.is_finite() {
            width.max(0.2)
        } else {
            width
        };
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

    /// Adds a validated analytical 2D ellipse centered at `(cx, cy)` with semi-axes `rx`, `ry`
    /// and counter-clockwise rotation `rotation_rad` (creating a center `Point` entity).
    pub fn add_ellipse(
        &mut self,
        cx: f64,
        cy: f64,
        rx: f64,
        ry: f64,
        rotation_rad: f64,
        construction: bool,
    ) -> Result<EntityId, String> {
        if !is_valid_coord(cx) || !is_valid_coord(cy) {
            return Err(format!(
                "Ellipse center ({cx}, {cy}) must be finite and within ±{MAX_SKETCH_DIM_MM} mm"
            ));
        }
        if !is_valid_ellipse_radius(rx) || !is_valid_ellipse_radius(ry) {
            return Err(format!(
                "Ellipse radii ({rx}, {ry}) must be finite, > 1e-3 mm, and <= {MAX_SKETCH_DIM_MM} mm"
            ));
        }
        if !rotation_rad.is_finite() {
            return Err(format!("Ellipse rotation ({rotation_rad}) must be finite"));
        }
        let center = self.add_point(cx, cy, false);
        let id = self.next_entity_id;
        self.next_entity_id += 1;
        self.entities.push(SketchEntity::Ellipse {
            id,
            center,
            rx,
            ry,
            rotation_rad,
            construction,
        });
        Ok(id)
    }

    /// Adds a validated 2D B-Spline / Catmull-Rom curve through `pts` (creating control `Point` entities).
    /// Requires `>= 3` finite points when `closed == true`, or `>= 2` finite points when open.
    pub fn add_spline(
        &mut self,
        pts: &[[f64; 2]],
        closed: bool,
        construction: bool,
    ) -> Result<EntityId, String> {
        let min_pts = if closed { 3 } else { 2 };
        const MAX_SPLINE_CONTROL_POINTS: usize = 512;
        if pts.len() < min_pts {
            return Err(format!(
                "{} spline requires at least {min_pts} control points (got {})",
                if closed { "Closed" } else { "Open" },
                pts.len()
            ));
        }
        if pts.len() > MAX_SPLINE_CONTROL_POINTS {
            return Err(format!(
                "Spline control point count ({}) exceeds safety limit ({MAX_SPLINE_CONTROL_POINTS})",
                pts.len()
            ));
        }
        for (idx, &p) in pts.iter().enumerate() {
            if !is_valid_xy(p) {
                return Err(format!(
                    "Spline control point #{idx} ({}, {}) must be finite and within ±{MAX_SKETCH_DIM_MM} mm",
                    p[0], p[1]
                ));
            }
        }
        let mut control_points = Vec::with_capacity(pts.len());
        for &[x, y] in pts {
            control_points.push(self.add_point(x, y, false));
        }
        let id = self.next_entity_id;
        self.next_entity_id += 1;
        self.entities.push(SketchEntity::Spline {
            id,
            control_points,
            closed,
            construction,
        });
        Ok(id)
    }

    /// Strict geometric & numerical input validation before solving or extruding.
    /// Catches NaN/Infinity, zero/negative dimensions, excessive coordinates, and stale entity IDs.
    pub fn validate_inputs(&self) -> Vec<String> {
        let mut errs = Vec::new();
        let ok_coord = is_valid_coord;
        let ok_pos = is_valid_pos_dim;

        let mut points: HashSet<EntityId> = HashSet::new();
        let mut lines: HashSet<EntityId> = HashSet::new();
        let mut circles: HashSet<EntityId> = HashSet::new();
        let mut arcs: HashSet<EntityId> = HashSet::new();
        let mut ellipses: HashSet<EntityId> = HashSet::new();

        for ent in &self.entities {
            match ent {
                SketchEntity::Point { id, .. } => {
                    points.insert(*id);
                }
                SketchEntity::Line { id, .. } => {
                    lines.insert(*id);
                }
                SketchEntity::Circle { id, .. } => {
                    circles.insert(*id);
                }
                SketchEntity::Arc { id, .. } => {
                    arcs.insert(*id);
                }
                SketchEntity::Ellipse { id, .. } => {
                    ellipses.insert(*id);
                }
                _ => {}
            }
        }

        for ent in &self.entities {
            match ent {
                SketchEntity::Point { id, x, y, .. } => {
                    if !ok_coord(*x) || !ok_coord(*y) {
                        errs.push(format!("Punkt #{id} hat ungültige Koordinaten ({x}, {y})"));
                    }
                }
                SketchEntity::Line { id, start, end, .. } => {
                    if start == end {
                        errs.push(format!(
                            "Linie #{id} hat identische Start- und Endpunkte (#{start})"
                        ));
                    }
                    if !points.contains(start) || !points.contains(end) {
                        errs.push(format!(
                            "Linie #{id} verweist auf fehlenden Punkt (#{start} -> #{end})"
                        ));
                    }
                }
                SketchEntity::Circle {
                    id, center, radius, ..
                } => {
                    if !points.contains(center) {
                        errs.push(format!(
                            "Kreis #{id} verweist auf fehlenden Mittelpunkt #{center}"
                        ));
                    }
                    if !ok_pos(*radius) {
                        errs.push(format!("Kreis #{id} hat ungültigen Radius ({radius})"));
                    }
                }
                SketchEntity::Arc {
                    id,
                    center,
                    start,
                    end,
                    ..
                } => {
                    if !points.contains(center) || !points.contains(start) || !points.contains(end)
                    {
                        errs.push(format!("Bogen #{id} verweist auf fehlende Punkte (#{center}, #{start}, #{end})"));
                    }
                    if start == center || end == center {
                        errs.push(format!("Bogen #{id} hat entarteten Start- oder Endpunkt"));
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
                    if !ok_coord(*cx) || !ok_coord(*cy) {
                        errs.push(format!(
                            "Rechteck #{id} hat ungültigen Mittelpunkt ({cx}, {cy})"
                        ));
                    }
                    if !ok_pos(*width) || !ok_pos(*height) {
                        errs.push(format!(
                            "Rechteck #{id} hat ungültige Abmessungen ({width} x {height})"
                        ));
                    }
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
                    if !ok_coord(*x1) || !ok_coord(*y1) || !ok_coord(*x2) || !ok_coord(*y2) {
                        errs.push(format!("Langloch #{id} hat ungültige Endpunkte"));
                    }
                    if !ok_pos(*width) {
                        errs.push(format!("Langloch #{id} hat ungültige Breite ({width})"));
                    }
                }
                SketchEntity::Ellipse {
                    id,
                    center,
                    rx,
                    ry,
                    rotation_rad,
                    ..
                } => {
                    if !points.contains(center) {
                        errs.push(format!(
                            "Ellipse #{id} verweist auf fehlenden Mittelpunkt #{center}"
                        ));
                    }
                    if !is_valid_ellipse_radius(*rx) || !is_valid_ellipse_radius(*ry) {
                        errs.push(format!(
                            "Ellipse #{id} hat ungültige Halbachsen ({rx}, {ry})"
                        ));
                    }
                    if !rotation_rad.is_finite() {
                        errs.push(format!(
                            "Ellipse #{id} hat ungültige Rotation ({rotation_rad})"
                        ));
                    }
                }
                SketchEntity::Spline {
                    id,
                    control_points,
                    closed,
                    ..
                } => {
                    let min_pts = if *closed { 3 } else { 2 };
                    if control_points.len() < min_pts {
                        errs.push(format!(
                            "Spline #{id} benötigt mindestens {min_pts} Kontrollpunkte"
                        ));
                    }
                    if control_points.iter().any(|pid| !points.contains(pid)) {
                        errs.push(format!("Spline #{id} verweist auf fehlende Kontrollpunkte"));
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
                        errs.push(format!(
                            "Bedingung #{id} (Fixed): ungültige Zielkoordinaten"
                        ));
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
                        errs.push(format!(
                            "Bedingung #{id} (Distance): Punkt #{a} oder #{b} fehlt"
                        ));
                    }
                    if !value.is_finite() || value < 0.0 || value > MAX_SKETCH_DIM_MM {
                        errs.push(format!(
                            "Bedingung #{id} (Distance): ungültiger Wert {value}"
                        ));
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
                        errs.push(format!(
                            "Bedingung #{id} (Radius): ungültiger Radius {value}"
                        ));
                    }
                }
                SketchConstraint::Parallel { id, line_a, line_b }
                | SketchConstraint::Perpendicular { id, line_a, line_b }
                | SketchConstraint::EqualLength { id, line_a, line_b } => {
                    if !lines.contains(&line_a) || !lines.contains(&line_b) {
                        errs.push(format!(
                            "Bedingung #{id}: Linie #{line_a} oder #{line_b} fehlt"
                        ));
                    }
                }
                SketchConstraint::EqualRadius {
                    id,
                    circle_a,
                    circle_b,
                } => {
                    if !circles.contains(&circle_a) || !circles.contains(&circle_b) {
                        errs.push(format!(
                            "Bedingung #{id}: Kreis #{circle_a} oder #{circle_b} fehlt"
                        ));
                    }
                }
                SketchConstraint::Concentric {
                    id,
                    circle_a,
                    circle_b,
                } => {
                    let has_a = circles.contains(&circle_a)
                        || arcs.contains(&circle_a)
                        || ellipses.contains(&circle_a);
                    let has_b = circles.contains(&circle_b)
                        || arcs.contains(&circle_b)
                        || ellipses.contains(&circle_b);
                    if !has_a || !has_b {
                        errs.push(format!(
                            "Bedingung #{id}: Kreis/Bogen/Ellipse #{circle_a} oder #{circle_b} fehlt"
                        ));
                    }
                }
                SketchConstraint::TangentLineCircle { id, line, circle } => {
                    if !lines.contains(&line) || !circles.contains(&circle) {
                        errs.push(format!(
                            "Bedingung #{id} (Tangent): Linie #{line} oder Kreis #{circle} fehlt"
                        ));
                    }
                }
                SketchConstraint::Symmetric {
                    id,
                    a,
                    b,
                    axis_line,
                } => {
                    if !points.contains(&a) || !points.contains(&b) || !lines.contains(&axis_line) {
                        errs.push(format!("Bedingung #{id} (Symmetric): Referenz fehlt"));
                    }
                }
                SketchConstraint::Angle {
                    id,
                    line_a,
                    line_b,
                    angle_deg,
                } => {
                    if !lines.contains(&line_a) || !lines.contains(&line_b) {
                        errs.push(format!(
                            "Bedingung #{id} (Angle): Linie #{line_a} oder #{line_b} fehlt"
                        ));
                    }
                    if !angle_deg.is_finite() || angle_deg.abs() > 360.0 {
                        errs.push(format!(
                            "Bedingung #{id} (Angle): ungültiger Winkel {angle_deg}"
                        ));
                    }
                }
                SketchConstraint::EllipseRadii {
                    id,
                    ellipse,
                    rx,
                    ry,
                } => {
                    if !ellipses.contains(&ellipse) {
                        errs.push(format!(
                            "Bedingung #{id} (EllipseRadii): Ellipse #{ellipse} fehlt"
                        ));
                    }
                    if !is_valid_ellipse_radius(rx) || !is_valid_ellipse_radius(ry) {
                        errs.push(format!(
                            "Bedingung #{id} (EllipseRadii): ungültige Halbachsen ({rx}, {ry})"
                        ));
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
            | SketchConstraint::Angle { id: cid, .. }
            | SketchConstraint::EllipseRadii { id: cid, .. } => *cid = id,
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
        if !delta_mm.is_finite() || delta_mm.abs() > MAX_SKETCH_DIM_MM {
            return 0;
        }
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
                        if is_valid_coord(cx)
                            && is_valid_coord(cy)
                            && new_r.is_finite()
                            && new_r > 0.2
                            && new_r <= MAX_SKETCH_DIM_MM
                        {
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
                    if nw > 0.4 && nh > 0.4 && is_valid_rectangle(cx, cy, nw, nh) {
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
                    if nw > 0.4 && is_valid_slot(x1, y1, x2, y2, nw) {
                        self.add_slot(x1, y1, x2, y2, nw, false);
                        added += 1;
                    }
                }
                SketchEntity::Ellipse {
                    center,
                    rx,
                    ry,
                    rotation_rad,
                    ..
                } => {
                    if let Some([cx, cy]) = self.point_coords(center) {
                        let new_rx = rx + delta_mm;
                        let new_ry = ry + delta_mm;
                        if is_valid_coord(cx)
                            && is_valid_coord(cy)
                            && is_valid_ellipse_radius(new_rx)
                            && is_valid_ellipse_radius(new_ry)
                            && rotation_rad.is_finite()
                            && self
                                .add_ellipse(cx, cy, new_rx, new_ry, rotation_rad, false)
                                .is_ok()
                        {
                            added += 1;
                        }
                    }
                }
                _ => {}
            }
        }
        added
    }

    /// Mirrors all non-construction entities across the Y-axis (`mirror_across_y_axis = true`: `x -> -x`)
    /// or across the X-axis (`mirror_across_y_axis = false`: `y -> -y`).
    /// Preserves axisymmetric entities without creating overlapping duplicates, and correctly reflects
    /// half-circle / off-axis arcs by reflecting endpoints and swapping sweep orientation.
    pub fn mirror_all(&mut self, mirror_across_y_axis: bool) -> usize {
        const AXIS_TOL: f64 = 1e-4;
        let snapshot = self.entities.clone();
        let pt_snapshot: HashMap<EntityId, [f64; 2]> = snapshot
            .iter()
            .filter_map(|e| match e {
                SketchEntity::Point { id, x, y, .. } => Some((*id, [*x, *y])),
                _ => None,
            })
            .collect();
        let mut pt_map: HashMap<EntityId, EntityId> = HashMap::new();
        let mut added = 0;

        let map_xy = |x: f64, y: f64| -> (f64, f64) {
            let (mx, my) = if mirror_across_y_axis {
                (-x, y)
            } else {
                (x, -y)
            };
            (
                if mx == 0.0 { 0.0 } else { mx },
                if my == 0.0 { 0.0 } else { my },
            )
        };
        let pt_dist = |a: [f64; 2], b: [f64; 2]| -> f64 { (a[0] - b[0]).hypot(a[1] - b[1]) };

        let get_or_mirror_pt = |sk: &mut Sketch2D,
                                pt_map: &mut HashMap<EntityId, EntityId>,
                                pid: EntityId|
         -> Option<EntityId> {
            if let Some(&mapped) = pt_map.get(&pid) {
                return Some(mapped);
            }
            let [x, y] = *pt_snapshot.get(&pid)?;
            if !is_valid_coord(x) || !is_valid_coord(y) {
                return None;
            }
            let (mx, my) = map_xy(x, y);
            let mapped = if (mx - x).abs() <= AXIS_TOL && (my - y).abs() <= AXIS_TOL {
                pid
            } else {
                sk.add_point(mx, my, false)
            };
            pt_map.insert(pid, mapped);
            Some(mapped)
        };

        for ent in snapshot {
            if ent.is_construction() {
                continue;
            }
            match ent {
                SketchEntity::Circle { center, radius, .. } => {
                    if let Some(&[cx, cy]) = pt_snapshot.get(&center) {
                        if !is_valid_coord(cx) || !is_valid_coord(cy) || !is_valid_pos_dim(radius) {
                            continue;
                        }
                        let (mx, my) = map_xy(cx, cy);
                        if (mx - cx).abs() > AXIS_TOL || (my - cy).abs() > AXIS_TOL {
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
                    if !is_valid_rectangle(cx, cy, width, height) {
                        continue;
                    }
                    let (mx, my) = map_xy(cx, cy);
                    if (mx - cx).abs() > AXIS_TOL || (my - cy).abs() > AXIS_TOL {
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
                    if !is_valid_slot(x1, y1, x2, y2, width) {
                        continue;
                    }
                    let (mx1, my1) = map_xy(x1, y1);
                    let (mx2, my2) = map_xy(x2, y2);
                    let same_dir = pt_dist([mx1, my1], [x1, y1]) <= AXIS_TOL
                        && pt_dist([mx2, my2], [x2, y2]) <= AXIS_TOL;
                    let swap_dir = pt_dist([mx1, my1], [x2, y2]) <= AXIS_TOL
                        && pt_dist([mx2, my2], [x1, y1]) <= AXIS_TOL;
                    if !same_dir && !swap_dir {
                        self.add_slot(mx1, my1, mx2, my2, width, false);
                        added += 1;
                    }
                }
                SketchEntity::Line { start, end, .. } => {
                    if let (Some(&s), Some(&e)) = (pt_snapshot.get(&start), pt_snapshot.get(&end)) {
                        if !is_valid_xy(s) || !is_valid_xy(e) {
                            continue;
                        }
                        let (msx, msy) = map_xy(s[0], s[1]);
                        let (mex, mey) = map_xy(e[0], e[1]);
                        let ms = [msx, msy];
                        let me = [mex, mey];
                        let same_seg = (pt_dist(ms, s) <= AXIS_TOL && pt_dist(me, e) <= AXIS_TOL)
                            || (pt_dist(ms, e) <= AXIS_TOL && pt_dist(me, s) <= AXIS_TOL);
                        if same_seg {
                            continue;
                        }
                        if let (Some(ns), Some(ne)) = (
                            get_or_mirror_pt(self, &mut pt_map, start),
                            get_or_mirror_pt(self, &mut pt_map, end),
                        ) {
                            if ns != ne {
                                self.add_line(ns, ne, false);
                                added += 1;
                            }
                        }
                    }
                }
                SketchEntity::Arc {
                    center,
                    start,
                    end,
                    ccw,
                    ..
                } => {
                    if let (Some(&c), Some(&s), Some(&e)) = (
                        pt_snapshot.get(&center),
                        pt_snapshot.get(&start),
                        pt_snapshot.get(&end),
                    ) {
                        if !is_valid_xy(c) || !is_valid_xy(s) || !is_valid_xy(e) {
                            continue;
                        }
                        let mid = arc_midpoint(c, s, e, ccw);
                        if !is_valid_xy(mid) {
                            continue;
                        }
                        let (mcx, mcy) = map_xy(c[0], c[1]);
                        let (msx, msy) = map_xy(s[0], s[1]);
                        let (mex, mey) = map_xy(e[0], e[1]);
                        let (mmx, mmy) = map_xy(mid[0], mid[1]);
                        let mc = [mcx, mcy];
                        let ms = [msx, msy];
                        let me = [mex, mey];
                        let mmid = [mmx, mmy];

                        // Preserve axisymmetric arcs that map onto themselves without duplicating.
                        // Half-circles whose endpoints lie on the mirror axis have mmid != mid,
                        // so they are NOT skipped and mirror cleanly into the opposite semicircle.
                        let endpoints_invariant = (pt_dist(ms, s) <= AXIS_TOL
                            && pt_dist(me, e) <= AXIS_TOL)
                            || (pt_dist(ms, e) <= AXIS_TOL && pt_dist(me, s) <= AXIS_TOL);
                        if pt_dist(mc, c) <= AXIS_TOL
                            && pt_dist(mmid, mid) <= AXIS_TOL
                            && endpoints_invariant
                        {
                            continue;
                        }

                        if let (Some(nc), Some(ns), Some(ne)) = (
                            get_or_mirror_pt(self, &mut pt_map, center),
                            get_or_mirror_pt(self, &mut pt_map, start),
                            get_or_mirror_pt(self, &mut pt_map, end),
                        ) {
                            if ns == ne {
                                continue;
                            }
                            // Reflection reverses orientation: choose sweep whose midpoint matches
                            // the exact reflected midpoint (swapping !ccw for reflections).
                            let swapped_mid = arc_midpoint(mc, ms, me, !ccw);
                            let kept_mid = arc_midpoint(mc, ms, me, ccw);
                            let mirrored_ccw =
                                if pt_dist(swapped_mid, mmid) <= pt_dist(kept_mid, mmid) {
                                    !ccw
                                } else {
                                    ccw
                                };
                            self.add_arc(nc, ns, ne, mirrored_ccw, false);
                            added += 1;
                        }
                    }
                }
                SketchEntity::Ellipse {
                    center,
                    rx,
                    ry,
                    rotation_rad,
                    ..
                } => {
                    if let Some(&[cx, cy]) = pt_snapshot.get(&center) {
                        if !is_valid_coord(cx)
                            || !is_valid_coord(cy)
                            || !is_valid_ellipse_radius(rx)
                            || !is_valid_ellipse_radius(ry)
                            || !rotation_rad.is_finite()
                        {
                            continue;
                        }
                        let (mx, my) = map_xy(cx, cy);
                        let mrot = if -rotation_rad == 0.0 {
                            0.0
                        } else {
                            -rotation_rad
                        };
                        let center_on_axis =
                            (mx - cx).abs() <= AXIS_TOL && (my - cy).abs() <= AXIS_TOL;
                        let axis_aligned =
                            (rx - ry).abs() <= AXIS_TOL || (2.0 * rotation_rad).sin().abs() <= 1e-6;
                        if !(center_on_axis && axis_aligned)
                            && self.add_ellipse(mx, my, rx, ry, mrot, false).is_ok()
                        {
                            added += 1;
                        }
                    }
                }
                SketchEntity::Spline {
                    control_points,
                    closed,
                    ..
                } => {
                    let min_pts = if closed { 3 } else { 2 };
                    if control_points.len() < min_pts {
                        continue;
                    }
                    let mut orig_pts = Vec::with_capacity(control_points.len());
                    let mut mirrored_pts = Vec::with_capacity(control_points.len());
                    let mut all_valid = true;
                    for &pid in &control_points {
                        if let Some(&p) = pt_snapshot.get(&pid) {
                            if !is_valid_xy(p) {
                                all_valid = false;
                                break;
                            }
                            let (mx, my) = map_xy(p[0], p[1]);
                            orig_pts.push(p);
                            mirrored_pts.push([mx, my]);
                        } else {
                            all_valid = false;
                            break;
                        }
                    }
                    if !all_valid {
                        continue;
                    }
                    let is_same_spline = if closed {
                        let k = orig_pts.len();
                        (0..k).any(|shift| {
                            (0..k).all(|i| {
                                pt_dist(mirrored_pts[i], orig_pts[(i + shift) % k]) <= AXIS_TOL
                            }) || (0..k).all(|i| {
                                pt_dist(mirrored_pts[i], orig_pts[(k + shift - i) % k]) <= AXIS_TOL
                            })
                        })
                    } else {
                        orig_pts
                            .iter()
                            .zip(mirrored_pts.iter())
                            .all(|(&a, &b)| pt_dist(a, b) <= AXIS_TOL)
                            || orig_pts
                                .iter()
                                .rev()
                                .zip(mirrored_pts.iter())
                                .all(|(&a, &b)| pt_dist(a, b) <= AXIS_TOL)
                    };
                    if is_same_spline {
                        continue;
                    }
                    let mut new_pids = Vec::with_capacity(control_points.len());
                    let mut mapped_ok = true;
                    for &pid in &control_points {
                        if let Some(np) = get_or_mirror_pt(self, &mut pt_map, pid) {
                            new_pids.push(np);
                        } else {
                            mapped_ok = false;
                            break;
                        }
                    }
                    if mapped_ok {
                        let id = self.next_entity_id;
                        self.next_entity_id += 1;
                        self.entities.push(SketchEntity::Spline {
                            id,
                            control_points: new_pids,
                            closed,
                            construction: false,
                        });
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
        if !nx.is_finite() || !ny.is_finite() {
            return false;
        }
        for e in &mut self.entities {
            if let SketchEntity::Point {
                id, x, y, fixed, ..
            } = e
            {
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
        if !dx.is_finite() || !dy.is_finite() {
            return false;
        }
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
                    let nx = *x + dx;
                    let ny = *y + dy;
                    if !nx.is_finite() || !ny.is_finite() {
                        return false;
                    }
                    *x = nx;
                    *y = ny;
                    return true;
                }
                SketchEntity::Line { start, end, .. } => {
                    pts_to_move.push(*start);
                    pts_to_move.push(*end);
                }
                SketchEntity::Circle { center, .. } => {
                    pts_to_move.push(*center);
                }
                SketchEntity::Arc {
                    center, start, end, ..
                } => {
                    pts_to_move.push(*center);
                    pts_to_move.push(*start);
                    pts_to_move.push(*end);
                }
                SketchEntity::Rectangle { cx, cy, .. } => {
                    let ncx = *cx + dx;
                    let ncy = *cy + dy;
                    if !ncx.is_finite() || !ncy.is_finite() {
                        return false;
                    }
                    *cx = ncx;
                    *cy = ncy;
                    return true;
                }
                SketchEntity::Slot { x1, y1, x2, y2, .. } => {
                    let nx1 = *x1 + dx;
                    let ny1 = *y1 + dy;
                    let nx2 = *x2 + dx;
                    let ny2 = *y2 + dy;
                    if !nx1.is_finite() || !ny1.is_finite() || !nx2.is_finite() || !ny2.is_finite()
                    {
                        return false;
                    }
                    *x1 = nx1;
                    *y1 = ny1;
                    *x2 = nx2;
                    *y2 = ny2;
                    return true;
                }
                SketchEntity::Ellipse { center, .. } => {
                    pts_to_move.push(*center);
                }
                SketchEntity::Spline { control_points, .. } => {
                    pts_to_move.extend(control_points.iter().copied());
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
    /// Translates coordinates relative to `(x1, y1)` before solving the 2x2 circumcenter system
    /// to avoid catastrophic floating-point cancellation at large coordinates.
    #[allow(clippy::too_many_arguments)]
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
        let ([cx, cy], r, ccw) = circumcircle_3pt([x1, y1], [xm, ym], [x2, y2])?;
        if !r.is_finite() || !(0.05..=50_000.0).contains(&r) {
            return None;
        }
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
    /// Rejects non-finite values (`NaN`, `±Inf`), non-positive values for `Distance` / `Radius`,
    /// and out-of-range coordinates or angles.
    pub fn update_dimension_value(&mut self, cid: ConstraintId, new_value: f64) -> bool {
        if !new_value.is_finite() {
            return false;
        }
        for c in &mut self.constraints {
            if c.id() != cid {
                continue;
            }
            match c {
                SketchConstraint::Distance { value, .. }
                | SketchConstraint::Radius { value, .. } => {
                    if !is_valid_pos_dim(new_value) {
                        return false;
                    }
                    *value = new_value;
                    return true;
                }
                SketchConstraint::HorizontalDistance { value, .. }
                | SketchConstraint::VerticalDistance { value, .. } => {
                    if !is_valid_coord(new_value) {
                        return false;
                    }
                    *value = new_value;
                    return true;
                }
                SketchConstraint::Angle { angle_deg, .. } => {
                    if new_value.abs() > 360.0 {
                        return false;
                    }
                    *angle_deg = new_value;
                    return true;
                }
                _ => return false,
            }
        }
        false
    }

    /// Validated dimensional constraint update for parametric global-parameter bindings.
    /// Rejects non-finite, negative (for Distance/Radius), or out-of-range values.
    pub fn set_constraint_value(&mut self, cid: ConstraintId, value: f64) -> bool {
        for c in &mut self.constraints {
            if c.id() != cid {
                continue;
            }
            match c {
                SketchConstraint::Distance { value: v, .. } => {
                    if !value.is_finite() || value < 0.0 || value > MAX_SKETCH_DIM_MM {
                        return false;
                    }
                    *v = value;
                    return true;
                }
                SketchConstraint::HorizontalDistance { value: v, .. }
                | SketchConstraint::VerticalDistance { value: v, .. } => {
                    if !is_valid_coord(value) {
                        return false;
                    }
                    *v = value;
                    return true;
                }
                SketchConstraint::Radius { value: v, .. } => {
                    if !is_valid_pos_dim(value) {
                        return false;
                    }
                    *v = value;
                    return true;
                }
                SketchConstraint::Angle { angle_deg, .. } => {
                    if !value.is_finite() || value.abs() > 360.0 {
                        return false;
                    }
                    *angle_deg = value;
                    return true;
                }
                _ => return false,
            }
        }
        false
    }

    /// Validated radius update on a `SketchEntity::Circle` for parametric bindings.
    pub fn set_circle_radius(&mut self, eid: EntityId, radius: f64) -> bool {
        if !is_valid_pos_dim(radius) {
            return false;
        }
        for e in &mut self.entities {
            if let SketchEntity::Circle { id, radius: r, .. } = e {
                if *id == eid {
                    *r = radius;
                    return true;
                }
            }
        }
        false
    }

    /// Validated width/height update on a `SketchEntity::Rectangle` for parametric bindings.
    pub fn set_rectangle_dims(&mut self, eid: EntityId, width: f64, height: f64) -> bool {
        if !is_valid_pos_dim(width) || !is_valid_pos_dim(height) {
            return false;
        }
        for e in &mut self.entities {
            if let SketchEntity::Rectangle {
                id,
                width: w,
                height: h,
                ..
            } = e
            {
                if *id == eid {
                    *w = width;
                    *h = height;
                    return true;
                }
            }
        }
        false
    }

    /// Validated geometry update on a `SketchEntity::Slot` for parametric bindings.
    pub fn set_slot_dims(
        &mut self,
        eid: EntityId,
        x1: f64,
        y1: f64,
        x2: f64,
        y2: f64,
        width: f64,
    ) -> bool {
        if !is_valid_slot(x1, y1, x2, y2, width) {
            return false;
        }
        for e in &mut self.entities {
            if let SketchEntity::Slot {
                id,
                x1: sx1,
                y1: sy1,
                x2: sx2,
                y2: sy2,
                width: sw,
                ..
            } = e
            {
                if *id == eid {
                    *sx1 = x1;
                    *sy1 = y1;
                    *sx2 = x2;
                    *sy2 = y2;
                    *sw = width;
                    return true;
                }
            }
        }
        false
    }

    /// Validated geometry update on a `SketchEntity::Ellipse` for parametric bindings.
    pub fn set_ellipse_dims(&mut self, eid: EntityId, rx: f64, ry: f64, rotation_rad: f64) -> bool {
        if !is_valid_ellipse_radius(rx) || !is_valid_ellipse_radius(ry) || !rotation_rad.is_finite()
        {
            return false;
        }
        for e in &mut self.entities {
            if let SketchEntity::Ellipse {
                id,
                rx: erx,
                ry: ery,
                rotation_rad: erot,
                ..
            } = e
            {
                if *id == eid {
                    *erx = rx;
                    *ery = ry;
                    *erot = rotation_rad;
                    return true;
                }
            }
        }
        false
    }

    /// Applies named dimensional overrides from a parameter map.
    ///
    /// Supported key formats:
    /// - `"c:<cid>"` or `"constraint:<cid>"` -> [`Self::set_constraint_value`]
    /// - `"circle:<eid>.radius"` or `"e:<eid>.radius"` -> [`Self::set_circle_radius`]
    /// - `"rect:<eid>.width"` / `"rect:<eid>.height"` / `"e:<eid>.width"` / `"e:<eid>.height"`
    /// - `"slot:<eid>.width"`
    ///
    /// Returns the number of dimensions successfully updated.
    pub fn apply_named_dimensions(&mut self, map: &HashMap<String, f64>) -> usize {
        let mut applied = 0usize;
        for (key, &val) in map {
            if let Some(rest) = key
                .strip_prefix("c:")
                .or_else(|| key.strip_prefix("constraint:"))
            {
                if let Ok(cid) = rest.parse::<ConstraintId>() {
                    if self.set_constraint_value(cid, val) {
                        applied += 1;
                    }
                }
                continue;
            }
            if let Some((prefix_id, field)) = key.split_once('.') {
                if let Some(rest) = prefix_id
                    .strip_prefix("circle:")
                    .or_else(|| prefix_id.strip_prefix("e:"))
                {
                    if field == "radius" {
                        if let Ok(eid) = rest.parse::<EntityId>() {
                            if self.set_circle_radius(eid, val) {
                                applied += 1;
                            }
                        }
                        continue;
                    }
                }
                if let Some(rest) = prefix_id
                    .strip_prefix("rect:")
                    .or_else(|| prefix_id.strip_prefix("e:"))
                {
                    if (field == "width" || field == "height") && is_valid_pos_dim(val) {
                        if let Ok(eid) = rest.parse::<EntityId>() {
                            let mut matched = false;
                            for e in &mut self.entities {
                                if let SketchEntity::Rectangle {
                                    id, width, height, ..
                                } = e
                                {
                                    if *id == eid {
                                        if field == "width" {
                                            *width = val;
                                        } else {
                                            *height = val;
                                        }
                                        matched = true;
                                        break;
                                    }
                                }
                            }
                            if matched {
                                applied += 1;
                                continue;
                            }
                        }
                    }
                }
                if let Some(rest) = prefix_id
                    .strip_prefix("slot:")
                    .or_else(|| prefix_id.strip_prefix("e:"))
                {
                    if field == "width" && is_valid_pos_dim(val) {
                        if let Ok(eid) = rest.parse::<EntityId>() {
                            for e in &mut self.entities {
                                if let SketchEntity::Slot { id, width, .. } = e {
                                    if *id == eid {
                                        *width = val;
                                        applied += 1;
                                        break;
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }
        applied
    }

    /// Splits a line entity into two connected lines at the projection of `(px, py)` onto the segment.
    /// Returns `(split_point_id, first_line_id, second_line_id)`.
    pub fn split_line_at(
        &mut self,
        line_id: EntityId,
        px: f64,
        py: f64,
    ) -> Option<(EntityId, EntityId, EntityId)> {
        let (start, end, construction) = self.entities.iter().find_map(|e| match e {
            SketchEntity::Line {
                id,
                start,
                end,
                construction,
            } if *id == line_id => Some((*start, *end, *construction)),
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
        if !click_x.is_finite() || !click_y.is_finite() {
            return false;
        }
        let Some((start, end, construction)) = self.entities.iter().find_map(|e| match e {
            SketchEntity::Line {
                id,
                start,
                end,
                construction,
            } if *id == line_id => Some((*start, *end, *construction)),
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
            match ent {
                SketchEntity::Line {
                    start: s2, end: e2, ..
                } => {
                    if let (Some(c), Some(d)) = (self.point_coords(*s2), self.point_coords(*e2)) {
                        if let Some((t, u)) = seg_seg_intersection(a, b, c, d) {
                            if t > 0.005 && t < 0.995 && (-0.005..=1.005).contains(&u) {
                                ts.push(t);
                            }
                        }
                    }
                }
                SketchEntity::Circle { center, radius, .. } => {
                    if let Some(c) = self.point_coords(*center) {
                        for t in seg_circle_intersections(a, b, c, *radius) {
                            if t > 0.005 && t < 0.995 {
                                ts.push(t);
                            }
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
                    let hw = width * 0.5;
                    let hh = height * 0.5;
                    let corners = [
                        [cx - hw, cy - hh],
                        [cx + hw, cy - hh],
                        [cx + hw, cy + hh],
                        [cx - hw, cy + hh],
                    ];
                    for k in 0..4 {
                        if let Some((t, u)) =
                            seg_seg_intersection(a, b, corners[k], corners[(k + 1) % 4])
                        {
                            if t > 0.005 && t < 0.995 && (-0.005..=1.005).contains(&u) {
                                ts.push(t);
                            }
                        }
                    }
                }
                _ => {}
            }
        }
        ts.sort_by(|x, y| x.total_cmp(y));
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
            match ent {
                SketchEntity::Line {
                    start: s2, end: e2, ..
                } => {
                    if let (Some(c), Some(d)) = (self.point_coords(*s2), self.point_coords(*e2)) {
                        if let Some((t, u)) = seg_seg_intersection(origin, far, c, d) {
                            let dist = t * 10_000.0;
                            if dist > 1e-3 && (-1e-4..=1.0 + 1e-4).contains(&u) && dist < best_dist
                            {
                                best_dist = dist;
                                best_xy =
                                    Some([origin[0] + dir[0] * dist, origin[1] + dir[1] * dist]);
                            }
                        }
                    }
                }
                SketchEntity::Circle { center, radius, .. } => {
                    if let Some(c) = self.point_coords(*center) {
                        for t in seg_circle_intersections(origin, far, c, *radius) {
                            let dist = t * 10_000.0;
                            if dist > 1e-3 && dist < best_dist {
                                best_dist = dist;
                                best_xy =
                                    Some([origin[0] + dir[0] * dist, origin[1] + dir[1] * dist]);
                            }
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
                    let hw = width * 0.5;
                    let hh = height * 0.5;
                    let corners = [
                        [cx - hw, cy - hh],
                        [cx + hw, cy - hh],
                        [cx + hw, cy + hh],
                        [cx - hw, cy + hh],
                    ];
                    for k in 0..4 {
                        if let Some((t, u)) =
                            seg_seg_intersection(origin, far, corners[k], corners[(k + 1) % 4])
                        {
                            let dist = t * 10_000.0;
                            if dist > 1e-3 && (-1e-4..=1.0 + 1e-4).contains(&u) && dist < best_dist
                            {
                                best_dist = dist;
                                best_xy =
                                    Some([origin[0] + dir[0] * dist, origin[1] + dir[1] * dist]);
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

    /// Sets construction/centerline flag on an entity (construction geometry is excluded from solid profiles).
    pub fn set_construction(&mut self, entity_id: EntityId, value: bool) -> bool {
        for e in &mut self.entities {
            if e.id() == entity_id {
                e.set_construction(value);
                return true;
            }
        }
        false
    }

    /// Toggles construction/centerline flag on an entity (construction geometry is excluded from solid profiles).
    pub fn toggle_construction(&mut self, entity_id: EntityId) -> Option<bool> {
        for e in &mut self.entities {
            if e.id() == entity_id {
                let next = !e.is_construction();
                e.set_construction(next);
                return Some(next);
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
        let n = sides.clamp(3, 256);
        let r = if circumradius.is_finite() {
            circumradius.max(0.5)
        } else {
            circumradius
        };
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

    /// Creates a tangent 2D sketch fillet arc between two lines sharing a corner vertex,
    /// returning a descriptive error when the lines are parallel, collinear, 0°, or degenerate.
    pub fn try_fillet_corner(
        &mut self,
        line_a: EntityId,
        line_b: EntityId,
        radius: f64,
    ) -> Result<EntityId, String> {
        if line_a == line_b {
            return Err("Fillet requires two distinct lines".to_string());
        }
        if !is_valid_pos_dim(radius) {
            return Err(
                "Fillet radius must be finite, > 1e-4 mm, and <= MAX_SKETCH_DIM_MM".to_string(),
            );
        }
        let (a_s, a_e) = self
            .entities
            .iter()
            .find_map(|e| match e {
                SketchEntity::Line { id, start, end, .. } if *id == line_a => Some((*start, *end)),
                _ => None,
            })
            .ok_or_else(|| "First line entity not found".to_string())?;
        let (b_s, b_e) = self
            .entities
            .iter()
            .find_map(|e| match e {
                SketchEntity::Line { id, start, end, .. } if *id == line_b => Some((*start, *end)),
                _ => None,
            })
            .ok_or_else(|| "Second line entity not found".to_string())?;

        let (shared, other_a, other_b) = if a_s == b_s {
            (a_s, a_e, b_e)
        } else if a_s == b_e {
            (a_s, a_e, b_s)
        } else if a_e == b_s {
            (a_e, a_s, b_e)
        } else if a_e == b_e {
            (a_e, a_s, b_s)
        } else {
            return Err("Lines do not share a corner vertex".to_string());
        };

        let v = self
            .point_coords(shared)
            .ok_or_else(|| "Shared corner point not found".to_string())?;
        let pa = self
            .point_coords(other_a)
            .ok_or_else(|| "Line A endpoint not found".to_string())?;
        let pb = self
            .point_coords(other_b)
            .ok_or_else(|| "Line B endpoint not found".to_string())?;
        if !is_valid_xy(v) || !is_valid_xy(pa) || !is_valid_xy(pb) {
            return Err("Corner coordinates must be finite and within sketch bounds".to_string());
        }

        let da = [pa[0] - v[0], pa[1] - v[1]];
        let db = [pb[0] - v[0], pb[1] - v[1]];
        let la = da[0].hypot(da[1]);
        let lb = db[0].hypot(db[1]);
        if !la.is_finite() || !lb.is_finite() || la < 1e-6 || lb < 1e-6 {
            return Err("Cannot fillet degenerate zero-length line segment".to_string());
        }
        let ua = [da[0] / la, da[1] / la];
        let ub = [db[0] / lb, db[1] / lb];
        let cross = ua[0] * ub[1] - ua[1] * ub[0];
        if !cross.is_finite() || cross.abs() < 1e-9 {
            return Err(
                "Cannot fillet parallel, collinear, or 0° overlapping segments (|cross| < 1e-9)"
                    .to_string(),
            );
        }
        let dot = (ua[0] * ub[0] + ua[1] * ub[1]).clamp(-1.0, 1.0);
        let half_angle = dot.acos() * 0.5;
        let tan_half = half_angle.tan();
        let sin_half = half_angle.sin();
        if !tan_half.is_finite()
            || !sin_half.is_finite()
            || tan_half.abs() < 1e-9
            || sin_half.abs() < 1e-9
        {
            return Err("Corner angle is degenerate for fillet".to_string());
        }
        let trim_dist = radius / tan_half;
        if !trim_dist.is_finite() || trim_dist >= la * 0.95 || trim_dist >= lb * 0.95 {
            return Err("Fillet radius exceeds available segment length".to_string());
        }

        let ta = [v[0] + ua[0] * trim_dist, v[1] + ua[1] * trim_dist];
        let tb = [v[0] + ub[0] * trim_dist, v[1] + ub[1] * trim_dist];

        // Bisector direction toward arc center
        let bis = [ua[0] + ub[0], ua[1] + ub[1]];
        let blen = bis[0].hypot(bis[1]);
        if !blen.is_finite() || blen < 1e-9 {
            return Err("Degenerate corner bisector".to_string());
        }
        let center_dist = radius / sin_half;
        let center_xy = [
            v[0] + (bis[0] / blen) * center_dist,
            v[1] + (bis[1] / blen) * center_dist,
        ];
        if !is_valid_xy(ta) || !is_valid_xy(tb) || !is_valid_xy(center_xy) {
            return Err("Computed fillet geometry exceeds sketch bounds".to_string());
        }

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
        Ok(self.add_arc(p_c, p_ta, p_tb, ccw, false))
    }

    /// Creates a tangent 2D sketch fillet arc between two lines sharing a corner vertex.
    pub fn fillet_corner(
        &mut self,
        line_a: EntityId,
        line_b: EntityId,
        radius: f64,
    ) -> Option<EntityId> {
        self.try_fillet_corner(line_a, line_b, radius).ok()
    }

    /// Creates a 2D sketch chamfer between two lines sharing a corner vertex,
    /// returning a descriptive error when the lines are parallel, collinear, 0°, or degenerate.
    pub fn try_chamfer_corner(
        &mut self,
        line_a: EntityId,
        line_b: EntityId,
        dist: f64,
    ) -> Result<EntityId, String> {
        if line_a == line_b {
            return Err("Chamfer requires two distinct lines".to_string());
        }
        if !is_valid_pos_dim(dist) {
            return Err(
                "Chamfer distance must be finite, > 1e-4 mm, and <= MAX_SKETCH_DIM_MM".to_string(),
            );
        }
        let (a_s, a_e) = self
            .entities
            .iter()
            .find_map(|e| match e {
                SketchEntity::Line { id, start, end, .. } if *id == line_a => Some((*start, *end)),
                _ => None,
            })
            .ok_or_else(|| "First line entity not found".to_string())?;
        let (b_s, b_e) = self
            .entities
            .iter()
            .find_map(|e| match e {
                SketchEntity::Line { id, start, end, .. } if *id == line_b => Some((*start, *end)),
                _ => None,
            })
            .ok_or_else(|| "Second line entity not found".to_string())?;

        let (shared, other_a, other_b) = if a_s == b_s {
            (a_s, a_e, b_e)
        } else if a_s == b_e {
            (a_s, a_e, b_s)
        } else if a_e == b_s {
            (a_e, a_s, b_e)
        } else if a_e == b_e {
            (a_e, a_s, b_s)
        } else {
            return Err("Lines do not share a corner vertex".to_string());
        };

        let v = self
            .point_coords(shared)
            .ok_or_else(|| "Shared corner point not found".to_string())?;
        let pa = self
            .point_coords(other_a)
            .ok_or_else(|| "Line A endpoint not found".to_string())?;
        let pb = self
            .point_coords(other_b)
            .ok_or_else(|| "Line B endpoint not found".to_string())?;
        if !is_valid_xy(v) || !is_valid_xy(pa) || !is_valid_xy(pb) {
            return Err("Corner coordinates must be finite and within sketch bounds".to_string());
        }

        let da = [pa[0] - v[0], pa[1] - v[1]];
        let db = [pb[0] - v[0], pb[1] - v[1]];
        let la = da[0].hypot(da[1]);
        let lb = db[0].hypot(db[1]);
        if !la.is_finite() || !lb.is_finite() || la < 1e-6 || lb < 1e-6 {
            return Err("Cannot chamfer degenerate zero-length line segment".to_string());
        }
        let ua = [da[0] / la, da[1] / la];
        let ub = [db[0] / lb, db[1] / lb];
        let cross = ua[0] * ub[1] - ua[1] * ub[0];
        if !cross.is_finite() || cross.abs() < 1e-9 {
            return Err(
                "Cannot chamfer parallel, collinear, or 0° overlapping segments (|cross| < 1e-9)"
                    .to_string(),
            );
        }
        if dist >= la * 0.95 || dist >= lb * 0.95 {
            return Err("Chamfer distance exceeds available segment length".to_string());
        }

        let ta = [v[0] + ua[0] * dist, v[1] + ua[1] * dist];
        let tb = [v[0] + ub[0] * dist, v[1] + ub[1] * dist];
        if !is_valid_xy(ta) || !is_valid_xy(tb) || (tb[0] - ta[0]).hypot(tb[1] - ta[1]) < 1e-6 {
            return Err("Computed chamfer geometry is degenerate or out of bounds".to_string());
        }

        let p_ta = self.add_point(ta[0], ta[1], false);
        let p_tb = self.add_point(tb[0], tb[1], false);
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
        Ok(self.add_line(p_ta, p_tb, false))
    }

    /// Creates a 2D sketch chamfer between two lines sharing a corner vertex.
    pub fn chamfer_corner(
        &mut self,
        line_a: EntityId,
        line_b: EntityId,
        dist: f64,
    ) -> Option<EntityId> {
        self.try_chamfer_corner(line_a, line_b, dist).ok()
    }

    /// Duplicates all non-construction sketch entities in a 2D linear pattern.
    /// Cleanly rejects invalid counts, zero/non-finite spacing along active axes,
    /// or patterned coordinates that would exceed `MAX_SKETCH_DIM_MM`.
    pub fn linear_pattern_all(
        &mut self,
        count_x: usize,
        spacing_x: f64,
        count_y: usize,
        spacing_y: f64,
    ) -> usize {
        if count_x == 0
            || count_y == 0
            || (count_x == 1 && count_y == 1)
            || count_x.saturating_mul(count_y) > 1024
        {
            return 0;
        }
        if !spacing_x.is_finite()
            || !spacing_y.is_finite()
            || spacing_x.abs() > MAX_SKETCH_DIM_MM
            || spacing_y.abs() > MAX_SKETCH_DIM_MM
        {
            return 0;
        }
        if (count_x > 1 && spacing_x.abs() < 1e-6) || (count_y > 1 && spacing_y.abs() < 1e-6) {
            return 0;
        }

        let snapshot = self.entities.clone();
        let pt_snapshot: HashMap<EntityId, [f64; 2]> = snapshot
            .iter()
            .filter_map(|e| match e {
                SketchEntity::Point { id, x, y, .. } => Some((*id, [*x, *y])),
                _ => None,
            })
            .collect();

        // Pre-validate that all resulting coordinates stay finite and within MAX_SKETCH_DIM_MM.
        for ix in 0..count_x {
            for iy in 0..count_y {
                if ix == 0 && iy == 0 {
                    continue;
                }
                let dx = ix as f64 * spacing_x;
                let dy = iy as f64 * spacing_y;
                if !is_valid_coord(dx) || !is_valid_coord(dy) {
                    return 0;
                }
                for ent in &snapshot {
                    if ent.is_construction() {
                        continue;
                    }
                    match ent {
                        SketchEntity::Circle { center, radius, .. } => {
                            if let Some(&[cx, cy]) = pt_snapshot.get(center) {
                                if !is_valid_coord(cx + dx)
                                    || !is_valid_coord(cy + dy)
                                    || !is_valid_pos_dim(*radius)
                                {
                                    return 0;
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
                            if !is_valid_rectangle(*cx + dx, *cy + dy, *width, *height) {
                                return 0;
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
                            if !is_valid_slot(*x1 + dx, *y1 + dy, *x2 + dx, *y2 + dy, *width) {
                                return 0;
                            }
                        }
                        SketchEntity::Line { start, end, .. } => {
                            if let (Some(&s), Some(&e)) =
                                (pt_snapshot.get(start), pt_snapshot.get(end))
                            {
                                if !is_valid_coord(s[0] + dx)
                                    || !is_valid_coord(s[1] + dy)
                                    || !is_valid_coord(e[0] + dx)
                                    || !is_valid_coord(e[1] + dy)
                                {
                                    return 0;
                                }
                            }
                        }
                        SketchEntity::Arc {
                            center, start, end, ..
                        } => {
                            if let (Some(&c), Some(&s), Some(&e)) = (
                                pt_snapshot.get(center),
                                pt_snapshot.get(start),
                                pt_snapshot.get(end),
                            ) {
                                if !is_valid_coord(c[0] + dx)
                                    || !is_valid_coord(c[1] + dy)
                                    || !is_valid_coord(s[0] + dx)
                                    || !is_valid_coord(s[1] + dy)
                                    || !is_valid_coord(e[0] + dx)
                                    || !is_valid_coord(e[1] + dy)
                                {
                                    return 0;
                                }
                            }
                        }
                        SketchEntity::Ellipse {
                            center,
                            rx,
                            ry,
                            rotation_rad,
                            ..
                        } => {
                            if let Some(&[cx, cy]) = pt_snapshot.get(center) {
                                if !is_valid_coord(cx + dx)
                                    || !is_valid_coord(cy + dy)
                                    || !is_valid_ellipse_radius(*rx)
                                    || !is_valid_ellipse_radius(*ry)
                                    || !rotation_rad.is_finite()
                                {
                                    return 0;
                                }
                            }
                        }
                        SketchEntity::Spline { control_points, .. } => {
                            for pid in control_points {
                                if let Some(&p) = pt_snapshot.get(pid) {
                                    if !is_valid_coord(p[0] + dx) || !is_valid_coord(p[1] + dy) {
                                        return 0;
                                    }
                                }
                            }
                        }
                        SketchEntity::Point { .. } => {}
                    }
                }
            }
        }

        let mut added = 0;
        for ix in 0..count_x {
            for iy in 0..count_y {
                if ix == 0 && iy == 0 {
                    continue;
                }
                let dx = ix as f64 * spacing_x;
                let dy = iy as f64 * spacing_y;
                // Lazily allocate translated points only when referenced by patterned Lines/Arcs
                // so Circle centers and construction points are never duplicated as orphans.
                let mut pt_map: HashMap<EntityId, EntityId> = HashMap::new();
                let get_or_translate_pt = |sk: &mut Sketch2D,
                                           pt_map: &mut HashMap<EntityId, EntityId>,
                                           pid: EntityId|
                 -> Option<EntityId> {
                    if let Some(&mapped) = pt_map.get(&pid) {
                        return Some(mapped);
                    }
                    let [x, y] = *pt_snapshot.get(&pid)?;
                    let nx = x + dx;
                    let ny = y + dy;
                    if !is_valid_coord(nx) || !is_valid_coord(ny) {
                        return None;
                    }
                    let mapped = sk.add_point(nx, ny, false);
                    pt_map.insert(pid, mapped);
                    Some(mapped)
                };
                for ent in &snapshot {
                    if ent.is_construction() {
                        continue;
                    }
                    match ent {
                        SketchEntity::Circle { center, radius, .. } => {
                            if let Some(&[cx, cy]) = pt_snapshot.get(center) {
                                self.add_circle(cx + dx, cy + dy, *radius, false);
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
                            self.add_rectangle(*cx + dx, *cy + dy, *width, *height, false);
                            added += 1;
                        }
                        SketchEntity::Slot {
                            x1,
                            y1,
                            x2,
                            y2,
                            width,
                            ..
                        } => {
                            self.add_slot(*x1 + dx, *y1 + dy, *x2 + dx, *y2 + dy, *width, false);
                            added += 1;
                        }
                        SketchEntity::Line { start, end, .. } => {
                            if let (Some(ns), Some(ne)) = (
                                get_or_translate_pt(self, &mut pt_map, *start),
                                get_or_translate_pt(self, &mut pt_map, *end),
                            ) {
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
                            if let (Some(nc), Some(ns), Some(ne)) = (
                                get_or_translate_pt(self, &mut pt_map, *center),
                                get_or_translate_pt(self, &mut pt_map, *start),
                                get_or_translate_pt(self, &mut pt_map, *end),
                            ) {
                                self.add_arc(nc, ns, ne, *ccw, false);
                                added += 1;
                            }
                        }
                        SketchEntity::Ellipse {
                            center,
                            rx,
                            ry,
                            rotation_rad,
                            ..
                        } => {
                            if let Some(&[cx, cy]) = pt_snapshot.get(center) {
                                if self
                                    .add_ellipse(cx + dx, cy + dy, *rx, *ry, *rotation_rad, false)
                                    .is_ok()
                                {
                                    added += 1;
                                }
                            }
                        }
                        SketchEntity::Spline {
                            control_points,
                            closed,
                            ..
                        } => {
                            let min_pts = if *closed { 3 } else { 2 };
                            if control_points.len() >= min_pts {
                                let mut new_pids = Vec::with_capacity(control_points.len());
                                let mut ok = true;
                                for &pid in control_points {
                                    if let Some(np) = get_or_translate_pt(self, &mut pt_map, pid) {
                                        new_pids.push(np);
                                    } else {
                                        ok = false;
                                        break;
                                    }
                                }
                                if ok {
                                    let id = self.next_entity_id;
                                    self.next_entity_id += 1;
                                    self.entities.push(SketchEntity::Spline {
                                        id,
                                        control_points: new_pids,
                                        closed: *closed,
                                        construction: false,
                                    });
                                    added += 1;
                                }
                            }
                        }
                        SketchEntity::Point { .. } => {}
                    }
                }
            }
        }
        added
    }

    /// Duplicates all non-construction sketch entities around `(cx, cy)` in a circular pattern.
    /// Cleanly rejects invalid counts, zero/non-finite/out-of-range angles, or invalid coordinates.
    pub fn circular_pattern_all(
        &mut self,
        cx: f64,
        cy: f64,
        count: usize,
        total_angle_deg: f64,
    ) -> usize {
        if count <= 1 || count > 1024 {
            return 0;
        }
        if !is_valid_coord(cx) || !is_valid_coord(cy) {
            return 0;
        }
        if !total_angle_deg.is_finite()
            || total_angle_deg.abs() < 1e-6
            || total_angle_deg.abs() > 360.0
        {
            return 0;
        }
        let step_deg = if (total_angle_deg.abs() - 360.0).abs() < 1e-3 {
            total_angle_deg / count as f64
        } else {
            total_angle_deg / (count - 1) as f64
        };
        if !step_deg.is_finite() || step_deg.abs() < 1e-6 {
            return 0;
        }

        let snapshot = self.entities.clone();
        let pt_snapshot: HashMap<EntityId, [f64; 2]> = snapshot
            .iter()
            .filter_map(|e| match e {
                SketchEntity::Point { id, x, y, .. } => Some((*id, [*x, *y])),
                _ => None,
            })
            .collect();

        // Pre-validate that all rotated coordinates remain finite and within MAX_SKETCH_DIM_MM.
        for k in 1..count {
            let rad = (k as f64 * step_deg).to_radians();
            let (s, c) = rad.sin_cos();
            let rot = |x: f64, y: f64| -> (f64, f64) {
                let rx = x - cx;
                let ry = y - cy;
                (cx + rx * c - ry * s, cy + rx * s + ry * c)
            };
            for ent in &snapshot {
                if ent.is_construction() {
                    continue;
                }
                match ent {
                    SketchEntity::Circle { center, radius, .. } => {
                        if let Some(&[px, py]) = pt_snapshot.get(center) {
                            let (nx, ny) = rot(px, py);
                            if !is_valid_coord(nx)
                                || !is_valid_coord(ny)
                                || !is_valid_pos_dim(*radius)
                            {
                                return 0;
                            }
                        }
                    }
                    SketchEntity::Rectangle {
                        cx: rcx,
                        cy: rcy,
                        width,
                        height,
                        ..
                    } => {
                        if !is_valid_rectangle(*rcx, *rcy, *width, *height) {
                            return 0;
                        }
                        let hw = width * 0.5;
                        let hh = height * 0.5;
                        for (kx, ky) in [
                            (rcx - hw, rcy - hh),
                            (rcx + hw, rcy - hh),
                            (rcx + hw, rcy + hh),
                            (rcx - hw, rcy + hh),
                        ] {
                            let (nx, ny) = rot(kx, ky);
                            if !is_valid_coord(nx) || !is_valid_coord(ny) {
                                return 0;
                            }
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
                        let (nx1, ny1) = rot(*x1, *y1);
                        let (nx2, ny2) = rot(*x2, *y2);
                        if !is_valid_slot(nx1, ny1, nx2, ny2, *width) {
                            return 0;
                        }
                    }
                    SketchEntity::Line { start, end, .. } => {
                        if let (Some(&ps), Some(&pe)) =
                            (pt_snapshot.get(start), pt_snapshot.get(end))
                        {
                            let (sx, sy) = rot(ps[0], ps[1]);
                            let (ex, ey) = rot(pe[0], pe[1]);
                            if !is_valid_coord(sx)
                                || !is_valid_coord(sy)
                                || !is_valid_coord(ex)
                                || !is_valid_coord(ey)
                            {
                                return 0;
                            }
                        }
                    }
                    SketchEntity::Arc {
                        center, start, end, ..
                    } => {
                        if let (Some(&pc), Some(&ps), Some(&pe)) = (
                            pt_snapshot.get(center),
                            pt_snapshot.get(start),
                            pt_snapshot.get(end),
                        ) {
                            let (ncx, ncy) = rot(pc[0], pc[1]);
                            let (nsx, nsy) = rot(ps[0], ps[1]);
                            let (nex, ney) = rot(pe[0], pe[1]);
                            if !is_valid_coord(ncx)
                                || !is_valid_coord(ncy)
                                || !is_valid_coord(nsx)
                                || !is_valid_coord(nsy)
                                || !is_valid_coord(nex)
                                || !is_valid_coord(ney)
                            {
                                return 0;
                            }
                        }
                    }
                    SketchEntity::Ellipse {
                        center,
                        rx,
                        ry,
                        rotation_rad,
                        ..
                    } => {
                        if let Some(&[px, py]) = pt_snapshot.get(center) {
                            let (nx, ny) = rot(px, py);
                            if !is_valid_coord(nx)
                                || !is_valid_coord(ny)
                                || !is_valid_ellipse_radius(*rx)
                                || !is_valid_ellipse_radius(*ry)
                                || !(rotation_rad + rad).is_finite()
                            {
                                return 0;
                            }
                        }
                    }
                    SketchEntity::Spline { control_points, .. } => {
                        for pid in control_points {
                            if let Some(&p) = pt_snapshot.get(pid) {
                                let (nx, ny) = rot(p[0], p[1]);
                                if !is_valid_coord(nx) || !is_valid_coord(ny) {
                                    return 0;
                                }
                            }
                        }
                    }
                    SketchEntity::Point { .. } => {}
                }
            }
        }

        let mut added = 0;
        for k in 1..count {
            let rad = (k as f64 * step_deg).to_radians();
            let (s, c) = rad.sin_cos();
            let rot = |x: f64, y: f64| -> (f64, f64) {
                let rx = x - cx;
                let ry = y - cy;
                (cx + rx * c - ry * s, cy + rx * s + ry * c)
            };
            // Lazily allocate rotated points only when referenced by patterned Lines/Arcs
            // so Circle centers and construction points are never duplicated as orphans.
            let mut pt_map: HashMap<EntityId, EntityId> = HashMap::new();
            let get_or_rotate_pt = |sk: &mut Sketch2D,
                                    pt_map: &mut HashMap<EntityId, EntityId>,
                                    pid: EntityId|
             -> Option<EntityId> {
                if let Some(&mapped) = pt_map.get(&pid) {
                    return Some(mapped);
                }
                let [x, y] = *pt_snapshot.get(&pid)?;
                let (nx, ny) = rot(x, y);
                if !is_valid_coord(nx) || !is_valid_coord(ny) {
                    return None;
                }
                let mapped = sk.add_point(nx, ny, false);
                pt_map.insert(pid, mapped);
                Some(mapped)
            };
            for ent in &snapshot {
                if ent.is_construction() {
                    continue;
                }
                match ent {
                    SketchEntity::Circle { center, radius, .. } => {
                        if let Some(&[px, py]) = pt_snapshot.get(center) {
                            let (nx, ny) = rot(px, py);
                            self.add_circle(nx, ny, *radius, false);
                            added += 1;
                        }
                    }
                    SketchEntity::Rectangle {
                        cx: rcx,
                        cy: rcy,
                        width,
                        height,
                        ..
                    } => {
                        if s.abs() < 1e-6 {
                            let (ncx, ncy) = rot(*rcx, *rcy);
                            self.add_rectangle(ncx, ncy, *width, *height, false);
                            added += 1;
                        } else if c.abs() < 1e-6 {
                            let (ncx, ncy) = rot(*rcx, *rcy);
                            self.add_rectangle(ncx, ncy, *height, *width, false);
                            added += 1;
                        } else {
                            let hw = width * 0.5;
                            let hh = height * 0.5;
                            let corners = [
                                rot(rcx - hw, rcy - hh),
                                rot(rcx + hw, rcy - hh),
                                rot(rcx + hw, rcy + hh),
                                rot(rcx - hw, rcy + hh),
                            ];
                            let pids = [
                                self.add_point(corners[0].0, corners[0].1, false),
                                self.add_point(corners[1].0, corners[1].1, false),
                                self.add_point(corners[2].0, corners[2].1, false),
                                self.add_point(corners[3].0, corners[3].1, false),
                            ];
                            for i in 0..4 {
                                self.add_line(pids[i], pids[(i + 1) % 4], false);
                            }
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
                        let (nx1, ny1) = rot(*x1, *y1);
                        let (nx2, ny2) = rot(*x2, *y2);
                        self.add_slot(nx1, ny1, nx2, ny2, *width, false);
                        added += 1;
                    }
                    SketchEntity::Line { start, end, .. } => {
                        if let (Some(ns), Some(ne)) = (
                            get_or_rotate_pt(self, &mut pt_map, *start),
                            get_or_rotate_pt(self, &mut pt_map, *end),
                        ) {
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
                        if let (Some(nc), Some(ns), Some(ne)) = (
                            get_or_rotate_pt(self, &mut pt_map, *center),
                            get_or_rotate_pt(self, &mut pt_map, *start),
                            get_or_rotate_pt(self, &mut pt_map, *end),
                        ) {
                            self.add_arc(nc, ns, ne, *ccw, false);
                            added += 1;
                        }
                    }
                    SketchEntity::Ellipse {
                        center,
                        rx,
                        ry,
                        rotation_rad,
                        ..
                    } => {
                        if let Some(&[px, py]) = pt_snapshot.get(center) {
                            let (nx, ny) = rot(px, py);
                            if self
                                .add_ellipse(nx, ny, *rx, *ry, *rotation_rad + rad, false)
                                .is_ok()
                            {
                                added += 1;
                            }
                        }
                    }
                    SketchEntity::Spline {
                        control_points,
                        closed,
                        ..
                    } => {
                        let min_pts = if *closed { 3 } else { 2 };
                        if control_points.len() >= min_pts {
                            let mut new_pids = Vec::with_capacity(control_points.len());
                            let mut ok = true;
                            for &pid in control_points {
                                if let Some(np) = get_or_rotate_pt(self, &mut pt_map, pid) {
                                    new_pids.push(np);
                                } else {
                                    ok = false;
                                    break;
                                }
                            }
                            if ok {
                                let id = self.next_entity_id;
                                self.next_entity_id += 1;
                                self.entities.push(SketchEntity::Spline {
                                    id,
                                    control_points: new_pids,
                                    closed: *closed,
                                    construction: false,
                                });
                                added += 1;
                            }
                        }
                    }
                    SketchEntity::Point { .. } => {}
                }
            }
        }
        added
    }

    /// Infers geometric relations (Horizontal, Vertical, Coincident, Concentric) within
    /// tolerances and accepts only non-conflicting, non-redundant relations measured against
    /// the pre-inference solver baseline delta.
    pub fn infer_relations(&mut self, tol_mm: f64, tol_deg: f64) -> usize {
        if !tol_mm.is_finite()
            || tol_mm < 0.0
            || tol_mm > MAX_SKETCH_DIM_MM
            || !tol_deg.is_finite()
            || tol_deg < 0.0
            || tol_deg >= 45.0
        {
            return 0;
        }
        struct PtSnap {
            id: EntityId,
            x: f64,
            y: f64,
            fixed: bool,
        }
        let points: Vec<PtSnap> = self
            .entities
            .iter()
            .filter_map(|e| match e {
                SketchEntity::Point {
                    id, x, y, fixed, ..
                } if is_valid_coord(*x) && is_valid_coord(*y) => Some(PtSnap {
                    id: *id,
                    x: *x,
                    y: *y,
                    fixed: *fixed,
                }),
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
            } = ent
            {
                if let (Some(&pa), Some(&pb)) = (pt_map.get(start), pt_map.get(end)) {
                    let dx = pb[0] - pa[0];
                    let dy = pb[1] - pa[1];
                    let len = (dx * dx + dy * dy).sqrt();
                    if len >= 1e-6 {
                        let ang_deg = dy.abs().atan2(dx.abs()).to_degrees();
                        if ang_deg <= tol_deg {
                            if !has_hv_constraint(&self.constraints, true, *start, *end) {
                                candidates.push(SketchConstraint::Horizontal {
                                    id: 0,
                                    a: *start,
                                    b: *end,
                                });
                            }
                        } else if ang_deg >= 90.0 - tol_deg
                            && !has_hv_constraint(&self.constraints, false, *start, *end)
                        {
                            candidates.push(SketchConstraint::Vertical {
                                id: 0,
                                a: *start,
                                b: *end,
                            });
                        }
                    }
                }
            }
        }

        let circles: Vec<(EntityId, EntityId)> = self
            .entities
            .iter()
            .filter_map(|e| match e {
                SketchEntity::Circle {
                    id,
                    center,
                    construction: false,
                    ..
                }
                | SketchEntity::Arc {
                    id,
                    center,
                    construction: false,
                    ..
                }
                | SketchEntity::Ellipse {
                    id,
                    center,
                    construction: false,
                    ..
                } => Some((*id, *center)),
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

        let mut baseline = self.clone().solve();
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
            let no_new_redundancy = rep.redundant_equations <= baseline.redundant_equations;
            let no_new_conflicts =
                rep.conflicting_constraints.len() <= baseline.conflicting_constraints.len();
            let residual_ok = rep.max_residual.is_finite()
                && rep.max_residual <= baseline.max_residual.max(1e-6) + 1e-6;
            let rank_increased = rep.rank > baseline.rank;
            let severity_ok = status_severity(rep.status) <= status_severity(baseline.status);
            if no_new_redundancy && no_new_conflicts && residual_ok && rank_increased && severity_ok
            {
                self.add_constraint(cand);
                baseline = rep;
                accepted += 1;
            }
        }

        let _ = self.solve();
        accepted
    }

    pub(crate) fn build_system(&self) -> System {
        let mut var_map_pt: HashMap<EntityId, usize> = HashMap::new();
        let mut var_map_rad: HashMap<EntityId, usize> = HashMap::new();
        let mut var_map_ellipse: HashMap<EntityId, (usize, usize)> = HashMap::new();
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
                SketchEntity::Ellipse { id, rx, ry, .. } => {
                    let rx_idx = x0.len();
                    x0.push(*rx);
                    let ry_idx = x0.len();
                    x0.push(*ry);
                    var_map_ellipse.insert(*id, (rx_idx, ry_idx));
                }
                _ => {}
            }
        }

        let line_map: HashMap<EntityId, (EntityId, EntityId)> = self
            .entities
            .iter()
            .filter_map(|e| match e {
                SketchEntity::Line { id, start, end, .. } => Some((*id, (*start, *end))),
                _ => None,
            })
            .collect();

        let circle_center_map: HashMap<EntityId, EntityId> = self
            .entities
            .iter()
            .filter_map(|e| match e {
                SketchEntity::Circle { id, center, .. }
                | SketchEntity::Arc { id, center, .. }
                | SketchEntity::Ellipse { id, center, .. } => Some((*id, *center)),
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

        let mut compiled = Vec::with_capacity(self.constraints.len() + self.entities.len());

        // Implicit rigid-arc invariants: every Arc automatically enforces
        // |start - center|^2 - |end - center|^2 = 0 so arcs never drift off-radius during solving.
        for ent in &self.entities {
            if let SketchEntity::Arc {
                center, start, end, ..
            } = ent
            {
                if let (Some(pc), Some(ps), Some(pe)) =
                    (resolve_pt(*center), resolve_pt(*start), resolve_pt(*end))
                {
                    let kind = CC::ArcEqualRadius {
                        center: pc,
                        start: ps,
                        end: pe,
                    };
                    let locals = collect_cc_locals(&kind);
                    let emit = if !locals.is_empty() {
                        locals.len() <= NV
                    } else if let (PSlot::Fixed(c), PSlot::Fixed(s), PSlot::Fixed(e)) = (pc, ps, pe)
                    {
                        let r_s2 = (s[0] - c[0]).powi(2) + (s[1] - c[1]).powi(2);
                        let r_e2 = (e[0] - c[0]).powi(2) + (e[1] - c[1]).powi(2);
                        (r_s2 - r_e2).abs() > 1e-6
                    } else {
                        false
                    };
                    if emit {
                        compiled.push(Compiled {
                            id: None,
                            kind,
                            locals,
                        });
                    }
                }
            }
        }

        for c in &self.constraints {
            let cid = c.id();
            let kind_opt = match *c {
                SketchConstraint::Fixed { point, x, y, .. } => {
                    resolve_pt(point).map(|p| CC::Fixed { point: p, x, y })
                }
                SketchConstraint::Coincident { a, b, .. } => match (resolve_pt(a), resolve_pt(b)) {
                    (Some(pa), Some(pb)) => Some(CC::Coincident { a: pa, b: pb }),
                    _ => None,
                },
                SketchConstraint::Horizontal { a, b, .. } => match (resolve_pt(a), resolve_pt(b)) {
                    (Some(pa), Some(pb)) => Some(CC::Horizontal { a: pa, b: pb }),
                    _ => None,
                },
                SketchConstraint::Vertical { a, b, .. } => match (resolve_pt(a), resolve_pt(b)) {
                    (Some(pa), Some(pb)) => Some(CC::Vertical { a: pa, b: pb }),
                    _ => None,
                },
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
                    .map(|&r| CC::Radius { rad: r, value })
                    .or_else(|| {
                        var_map_ellipse
                            .get(&circle)
                            .map(|&(rx_idx, _)| CC::Radius { rad: rx_idx, value })
                    }),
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
                    Some(&(l0, l1)) => {
                        match (resolve_pt(a), resolve_pt(b), resolve_pt(l0), resolve_pt(l1)) {
                            (Some(pa), Some(pb), Some(q0), Some(q1)) => Some(CC::Symmetric {
                                a: pa,
                                b: pb,
                                q0,
                                q1,
                            }),
                            _ => None,
                        }
                    }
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
                        (Some(p0), Some(p1), Some(q0), Some(q1)) => {
                            let (sin_target, cos_target) = angle_deg.to_radians().sin_cos();
                            Some(CC::Angle {
                                p0,
                                p1,
                                q0,
                                q1,
                                sin_target,
                                cos_target,
                            })
                        }
                        _ => None,
                    },
                    _ => None,
                },
                SketchConstraint::EllipseRadii {
                    ellipse, rx, ry, ..
                } => {
                    if let Some(&(rx_idx, ry_idx)) = var_map_ellipse.get(&ellipse) {
                        let k_rx = CC::Radius {
                            rad: rx_idx,
                            value: rx,
                        };
                        let l_rx = collect_cc_locals(&k_rx);
                        compiled.push(Compiled {
                            id: Some(cid),
                            kind: k_rx,
                            locals: l_rx,
                        });
                        Some(CC::Radius {
                            rad: ry_idx,
                            value: ry,
                        })
                    } else {
                        None
                    }
                }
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
                    id: Some(cid),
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
            var_map_ellipse,
        }
    }

    /// Runs a connected-component damped Gauss-Newton (Levenberg-Marquardt) constraint solver
    /// using exact forward-mode AD sparse Jacobians, Householder QR least squares (no `J^T J`
    /// condition squaring), and QR rank-based DOF classification.
    pub fn solve(&mut self) -> SolveReport {
        let validation_errors = self.validate_inputs();
        let sys = self.build_system();
        let mut x_vec = sys.x0.clone();
        let n = x_vec.len();
        let tol = 1e-6;

        let mut var_min: Vec<Option<f64>> = vec![None; n];
        for &idx in sys.var_map_rad.values() {
            if idx < n {
                var_min[idx] = Some(0.05);
            }
        }
        for &(rx_idx, ry_idx) in sys.var_map_ellipse.values() {
            if rx_idx < n {
                var_min[rx_idx] = Some(1e-3);
            }
            if ry_idx < n {
                var_min[ry_idx] = Some(1e-3);
            }
        }

        // Validate self-contained parametric primitives (Rectangle, Slot) for honest status,
        // and detect any non-finite (NaN/Inf) coordinates, radii, or constraint parameters upfront.
        let mut invalid_primitives: HashSet<EntityId> = HashSet::new();
        let mut non_finite_entities: HashSet<EntityId> = HashSet::new();
        let mut non_finite_constraints: Vec<ConstraintId> = Vec::new();
        let mut has_non_finite_input = false;
        let mut has_invalid_non_primitive = false;

        for ent in &self.entities {
            match ent {
                SketchEntity::Point { id, x, y, .. } => {
                    if !x.is_finite() || !y.is_finite() {
                        has_non_finite_input = true;
                        non_finite_entities.insert(*id);
                    } else if !is_valid_coord(*x) || !is_valid_coord(*y) {
                        has_invalid_non_primitive = true;
                        non_finite_entities.insert(*id);
                    }
                }
                SketchEntity::Circle { id, radius, .. } => {
                    if !radius.is_finite() {
                        has_non_finite_input = true;
                        non_finite_entities.insert(*id);
                    } else if !is_valid_pos_dim(*radius) {
                        has_invalid_non_primitive = true;
                        non_finite_entities.insert(*id);
                    }
                }
                SketchEntity::Ellipse {
                    id,
                    rx,
                    ry,
                    rotation_rad,
                    ..
                } => {
                    if !rx.is_finite() || !ry.is_finite() || !rotation_rad.is_finite() {
                        has_non_finite_input = true;
                        non_finite_entities.insert(*id);
                    } else if !is_valid_ellipse_radius(*rx) || !is_valid_ellipse_radius(*ry) {
                        has_invalid_non_primitive = true;
                        non_finite_entities.insert(*id);
                    }
                }
                SketchEntity::Spline {
                    id,
                    control_points,
                    closed,
                    ..
                } => {
                    let min_pts = if *closed { 3 } else { 2 };
                    if control_points.len() < min_pts {
                        has_invalid_non_primitive = true;
                        non_finite_entities.insert(*id);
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
                    if !cx.is_finite()
                        || !cy.is_finite()
                        || !width.is_finite()
                        || !height.is_finite()
                    {
                        has_non_finite_input = true;
                        invalid_primitives.insert(*id);
                    } else if !is_valid_rectangle(*cx, *cy, *width, *height) {
                        invalid_primitives.insert(*id);
                    }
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
                    if !x1.is_finite()
                        || !y1.is_finite()
                        || !x2.is_finite()
                        || !y2.is_finite()
                        || !width.is_finite()
                    {
                        has_non_finite_input = true;
                        invalid_primitives.insert(*id);
                    } else if !is_valid_slot(*x1, *y1, *x2, *y2, *width) {
                        invalid_primitives.insert(*id);
                    }
                }
                _ => {}
            }
        }
        for c in &self.constraints {
            let (is_non_finite, is_bad_finite) = match *c {
                SketchConstraint::Fixed { x, y, .. } => (
                    !x.is_finite() || !y.is_finite(),
                    !is_valid_coord(x) || !is_valid_coord(y),
                ),
                SketchConstraint::Distance { value, .. } => {
                    (!value.is_finite(), value < 0.0 || value > MAX_SKETCH_DIM_MM)
                }
                SketchConstraint::HorizontalDistance { value, .. }
                | SketchConstraint::VerticalDistance { value, .. } => {
                    (!value.is_finite(), !is_valid_coord(value))
                }
                SketchConstraint::Radius { value, .. } => {
                    (!value.is_finite(), !is_valid_pos_dim(value))
                }
                SketchConstraint::Angle { angle_deg, .. } => {
                    (!angle_deg.is_finite(), angle_deg.abs() > 360.0)
                }
                SketchConstraint::EllipseRadii { rx, ry, .. } => (
                    !rx.is_finite() || !ry.is_finite(),
                    !is_valid_ellipse_radius(rx) || !is_valid_ellipse_radius(ry),
                ),
                _ => (false, false),
            };
            if is_non_finite {
                has_non_finite_input = true;
                non_finite_constraints.push(c.id());
            } else if is_bad_finite {
                has_invalid_non_primitive = true;
                non_finite_constraints.push(c.id());
            }
        }
        if x_vec.iter().any(|v| !v.is_finite()) {
            has_non_finite_input = true;
        }
        if has_non_finite_input {
            let mut entity_status = HashMap::new();
            for ent in &self.entities {
                let st = if non_finite_entities.contains(&ent.id())
                    || invalid_primitives.contains(&ent.id())
                {
                    SolveStatus::NotConverged
                } else {
                    SolveStatus::UnderDefined
                };
                entity_status.insert(ent.id(), st);
            }
            return SolveReport {
                status: SolveStatus::NotConverged,
                degrees_of_freedom: n as i32,
                max_residual: 1e9,
                iterations: 0,
                entity_status,
                rank: 0,
                num_variables: n,
                num_equations: 0,
                redundant_equations: 0,
                conflicting_constraints: non_finite_constraints,
                redundant_constraints: Vec::new(),
            };
        }
        let has_other_validation_err = !validation_errors.is_empty()
            && (has_invalid_non_primitive || invalid_primitives.is_empty());

        // Decompose the constraint graph into independent connected components of variables.
        let mut dsu = DisjointSet::new(n);
        let mut const_compiled: Vec<usize> = Vec::new();
        for (c_idx, c) in sys.compiled.iter().enumerate() {
            if c.locals.is_empty() {
                const_compiled.push(c_idx);
            } else {
                let first = c.locals[0];
                for &v in &c.locals[1..] {
                    dsu.union(first, v);
                }
            }
        }

        let mut root_to_comp: HashMap<usize, usize> = HashMap::new();
        let mut comp_vars: Vec<Vec<usize>> = Vec::new();
        let mut comp_compiled: Vec<Vec<usize>> = Vec::new();
        let mut global_to_local = vec![0usize; n];

        for (g, local_slot) in global_to_local.iter_mut().enumerate() {
            let root = dsu.find(g);
            let comp_id = match root_to_comp.get(&root) {
                Some(&cid) => cid,
                None => {
                    let cid = comp_vars.len();
                    root_to_comp.insert(root, cid);
                    comp_vars.push(Vec::new());
                    comp_compiled.push(Vec::new());
                    cid
                }
            };
            let local_idx = comp_vars[comp_id].len();
            *local_slot = local_idx;
            comp_vars[comp_id].push(g);
        }

        for (c_idx, c) in sys.compiled.iter().enumerate() {
            if let Some(&first) = c.locals.first() {
                let root = dsu.find(first);
                let comp_id = root_to_comp[&root];
                comp_compiled[comp_id].push(c_idx);
            }
        }

        let mut var_status = vec![SolveStatus::UnderDefined; n];
        let mut iterations = 0usize;
        let mut total_rank = 0usize;
        let mut total_equations = 0usize;
        let mut max_res = 0.0_f64;
        let mut any_non_finite_residual = false;
        let mut conflicting_constraints: Vec<ConstraintId> = non_finite_constraints;
        let mut redundant_constraints: Vec<ConstraintId> = Vec::new();

        // Solve each connected component independently with damped Householder QR.
        for comp_id in 0..comp_vars.len() {
            let vars = &comp_vars[comp_id];
            let c_indices = &comp_compiled[comp_id];
            let nc = vars.len();
            if c_indices.is_empty() {
                for &g in vars {
                    var_status[g] = SolveStatus::UnderDefined;
                }
                continue;
            }

            let x_comp_init: Vec<f64> = vars.iter().map(|&g| x_vec[g]).collect();
            let (mut r_comp, _) = sys.residuals_subset(&x_vec, c_indices);
            let mc = r_comp.len();
            let initial_cost: f64 = r_comp.iter().map(|v| v * v).sum();
            let initial_max_res = max_abs_residual(&r_comp);
            let mut cost_cur = initial_cost;
            let mut lambda = 1e-6_f64;
            let mut comp_iters = 0usize;
            let mut jac_cache: Option<Vec<Vec<(usize, f64)>>> = None;
            let mut x_best_comp = x_comp_init.clone();
            let mut comp_non_finite = initial_max_res.is_none();

            if mc > 0 && !comp_non_finite {
                for iter in 0..100 {
                    let Some(cur_max) = max_abs_residual(&r_comp) else {
                        comp_non_finite = true;
                        break;
                    };
                    if cur_max < 1e-9 {
                        break;
                    }
                    comp_iters = iter + 1;

                    let jac_local = jac_cache.get_or_insert_with(|| {
                        sys.jacobian_subset_local(&x_vec, c_indices, &global_to_local)
                    });

                    // Row equilibration: scale each equation by 1 / ||J_i||_2 so angular (rad),
                    // linear (mm), and squared-radius (mm^2) rows share uniform geometric scale
                    // in both the damped QR step and the backtracking merit function.
                    let row_weights: Vec<f64> = jac_local
                        .iter()
                        .map(|row| {
                            let rn = sparse_dot(row, row).sqrt();
                            if rn.is_finite() && rn > 1e-9 {
                                (1.0 / rn).clamp(1e-6, 1e6)
                            } else {
                                1.0
                            }
                        })
                        .collect();
                    let jac_scaled: Vec<Vec<(usize, f64)>> = jac_local
                        .iter()
                        .zip(row_weights.iter())
                        .map(|(row, &w)| row.iter().map(|&(c, v)| (c, v * w)).collect())
                        .collect();
                    let r_scaled: Vec<f64> = r_comp
                        .iter()
                        .zip(row_weights.iter())
                        .map(|(&ri, &w)| ri * w)
                        .collect();
                    let merit_cur: f64 = r_scaled.iter().map(|v| v * v).sum();
                    if !merit_cur.is_finite() {
                        comp_non_finite = true;
                        break;
                    }

                    if let Some(dx) = solve_damped_qr(mc, nc, &jac_scaled, &r_scaled, lambda) {
                        if dx.iter().any(|v| !v.is_finite()) {
                            lambda = (lambda * 10.0).min(1e6);
                            continue;
                        }
                        let mut accepted = false;
                        let mut alpha = 1.0_f64;
                        for _ls in 0..6 {
                            let mut step_in_bounds = true;
                            for (k, &g) in vars.iter().enumerate() {
                                let mut cand = x_best_comp[k] + alpha * dx[k];
                                if let Some(min_v) = var_min[g] {
                                    if cand < min_v {
                                        cand = min_v;
                                    }
                                }
                                if !cand.is_finite() || cand.abs() > MAX_SKETCH_DIM_MM {
                                    step_in_bounds = false;
                                    break;
                                }
                                x_vec[g] = cand;
                            }
                            if !step_in_bounds {
                                alpha *= 0.5;
                                continue;
                            }
                            let (r_try, _) = sys.residuals_subset(&x_vec, c_indices);
                            if max_abs_residual(&r_try).is_none() {
                                alpha *= 0.5;
                                continue;
                            }
                            let merit_new: f64 = r_try
                                .iter()
                                .zip(row_weights.iter())
                                .map(|(&ri, &w)| {
                                    let s = ri * w;
                                    s * s
                                })
                                .sum();
                            if merit_new.is_finite() && merit_new < merit_cur {
                                for (k, &g) in vars.iter().enumerate() {
                                    x_best_comp[k] = x_vec[g];
                                }
                                cost_cur = r_try.iter().map(|v| v * v).sum();
                                r_comp = r_try;
                                jac_cache = None;
                                lambda = if alpha >= 1.0 {
                                    (lambda * 0.3).max(1e-12)
                                } else {
                                    (lambda * 0.5).max(1e-12)
                                };
                                accepted = true;
                                break;
                            }
                            alpha *= 0.5;
                        }
                        if accepted {
                            match max_abs_residual(&r_comp) {
                                Some(new_max) if new_max < 1e-9 => break,
                                None => {
                                    comp_non_finite = true;
                                    break;
                                }
                                _ => {}
                            }
                        } else {
                            for (k, &g) in vars.iter().enumerate() {
                                x_vec[g] = x_best_comp[k];
                            }
                            lambda = (lambda * 5.0).min(1e6);
                        }
                    } else {
                        lambda = (lambda * 10.0).min(1e6);
                    }
                }

                // Saddle-point escape for TangentLineCircle when circle center starts exactly
                // on the tangent line (signed_dist == 0 => zero spatial gradient).
                if !comp_non_finite && max_abs_residual(&r_comp).is_some_and(|m| m > tol) {
                    let mut nudge_deltas: Vec<(usize, f64)> = Vec::new();
                    for &c_idx in c_indices {
                        if let CC::TangentLineCircle { p0, p1, c, .. } = sys.compiled[c_idx].kind {
                            let eval_p = |slot: PSlot| -> [f64; 2] {
                                match slot {
                                    PSlot::Fixed(v) => v,
                                    PSlot::Var(i) => [x_vec[i], x_vec[i + 1]],
                                }
                            };
                            let a = eval_p(p0);
                            let b = eval_p(p1);
                            let cp = eval_p(c);
                            let dx = b[0] - a[0];
                            let dy = b[1] - a[1];
                            let len = (dx * dx + dy * dy).sqrt();
                            if len > 1e-9 {
                                let sd = ((cp[0] - a[0]) * dy - (cp[1] - a[1]) * dx) / len;
                                if sd.abs() < 1e-4 {
                                    let nx = -dy / len;
                                    let ny = dx / len;
                                    let eps = 1e-2;
                                    match c {
                                        PSlot::Var(ci) => {
                                            nudge_deltas.push((ci, nx * eps));
                                            nudge_deltas.push((ci + 1, ny * eps));
                                        }
                                        PSlot::Fixed(_) => {
                                            if let PSlot::Var(pi) = p0 {
                                                nudge_deltas.push((pi, nx * eps));
                                                nudge_deltas.push((pi + 1, ny * eps));
                                            }
                                            if let PSlot::Var(pi) = p1 {
                                                nudge_deltas.push((pi, nx * eps));
                                                nudge_deltas.push((pi + 1, ny * eps));
                                            }
                                        }
                                    }
                                }
                            }
                        }
                    }
                    if !nudge_deltas.is_empty() {
                        let saved_best = x_best_comp.clone();
                        let saved_cost = cost_cur;
                        let saved_r = r_comp.clone();
                        for sign in [1.0_f64, -1.0_f64] {
                            for (k, &g) in vars.iter().enumerate() {
                                x_vec[g] = saved_best[k];
                            }
                            for &(g, delta) in &nudge_deltas {
                                x_vec[g] += sign * delta;
                            }
                            let mut x_try_best: Vec<f64> = vars.iter().map(|&g| x_vec[g]).collect();
                            let (mut r_sub, _) = sys.residuals_subset(&x_vec, c_indices);
                            let mut sub_lambda = 1e-6_f64;
                            for _ in 0..40 {
                                if max_abs_residual(&r_sub).is_none_or(|m| m < 1e-9) {
                                    break;
                                }
                                let jac_sub =
                                    sys.jacobian_subset_local(&x_vec, c_indices, &global_to_local);
                                let rw: Vec<f64> = jac_sub
                                    .iter()
                                    .map(|row| {
                                        let rn = sparse_dot(row, row).sqrt();
                                        if rn.is_finite() && rn > 1e-9 {
                                            (1.0 / rn).clamp(1e-6, 1e6)
                                        } else {
                                            1.0
                                        }
                                    })
                                    .collect();
                                let js: Vec<Vec<(usize, f64)>> = jac_sub
                                    .iter()
                                    .zip(rw.iter())
                                    .map(|(row, &w)| {
                                        row.iter().map(|&(col, v)| (col, v * w)).collect()
                                    })
                                    .collect();
                                let rs: Vec<f64> = r_sub
                                    .iter()
                                    .zip(rw.iter())
                                    .map(|(&ri, &w)| ri * w)
                                    .collect();
                                let m_cur: f64 = rs.iter().map(|v| v * v).sum();
                                if let Some(dx) = solve_damped_qr(mc, nc, &js, &rs, sub_lambda) {
                                    if dx.iter().any(|v| !v.is_finite()) {
                                        sub_lambda = (sub_lambda * 10.0).min(1e6);
                                        continue;
                                    }
                                    let mut acc = false;
                                    let mut alpha = 1.0_f64;
                                    for _ in 0..6 {
                                        let mut step_in_bounds = true;
                                        for (k, &g) in vars.iter().enumerate() {
                                            let mut cand = x_try_best[k] + alpha * dx[k];
                                            if let Some(min_v) = var_min[g] {
                                                if cand < min_v {
                                                    cand = min_v;
                                                }
                                            }
                                            if !cand.is_finite() || cand.abs() > MAX_SKETCH_DIM_MM {
                                                step_in_bounds = false;
                                                break;
                                            }
                                            x_vec[g] = cand;
                                        }
                                        if !step_in_bounds {
                                            alpha *= 0.5;
                                            continue;
                                        }
                                        let (rt, _) = sys.residuals_subset(&x_vec, c_indices);
                                        if max_abs_residual(&rt).is_none() {
                                            alpha *= 0.5;
                                            continue;
                                        }
                                        let mn: f64 = rt
                                            .iter()
                                            .zip(rw.iter())
                                            .map(|(&ri, &w)| (ri * w).powi(2))
                                            .sum();
                                        if mn.is_finite() && mn < m_cur {
                                            for (k, &g) in vars.iter().enumerate() {
                                                x_try_best[k] = x_vec[g];
                                            }
                                            r_sub = rt;
                                            sub_lambda = (sub_lambda * 0.3).max(1e-12);
                                            acc = true;
                                            break;
                                        }
                                        alpha *= 0.5;
                                    }
                                    if !acc {
                                        for (k, &g) in vars.iter().enumerate() {
                                            x_vec[g] = x_try_best[k];
                                        }
                                        sub_lambda = (sub_lambda * 5.0).min(1e6);
                                    }
                                } else {
                                    sub_lambda = (sub_lambda * 10.0).min(1e6);
                                }
                            }
                            let sub_cost: f64 = r_sub.iter().map(|v| v * v).sum();
                            if sub_cost.is_finite() && sub_cost < cost_cur {
                                x_best_comp = x_try_best;
                                cost_cur = sub_cost;
                                r_comp = r_sub;
                                if max_abs_residual(&r_comp).is_some_and(|m| m < tol) {
                                    break;
                                }
                            } else {
                                for (k, &g) in vars.iter().enumerate() {
                                    x_vec[g] = saved_best[k];
                                }
                                x_best_comp = saved_best.clone();
                                cost_cur = saved_cost;
                                r_comp = saved_r.clone();
                            }
                        }
                        for (k, &g) in vars.iter().enumerate() {
                            x_vec[g] = x_best_comp[k];
                        }
                    }
                }

                // Roll back if the trajectory produced non-finite / out-of-bounds values
                // (> MAX_SKETCH_DIM_MM) or genuinely diverged in both max residual AND unscaled
                // L2 cost (avoiding false rollbacks when row equilibration improves mixed-unit
                // max residual).
                let out_of_bounds = vars
                    .iter()
                    .any(|&g| !x_vec[g].is_finite() || x_vec[g].abs() > MAX_SKETCH_DIM_MM);
                let final_max_opt = max_abs_residual(&r_comp);
                let diverged = out_of_bounds
                    || match (final_max_opt, initial_max_res) {
                        (None, _) => true,
                        (Some(fm), Some(im)) => {
                            !cost_cur.is_finite() || (fm > im && cost_cur > initial_cost)
                        }
                        (Some(_), None) => !cost_cur.is_finite(),
                    };
                if diverged {
                    for (k, &g) in vars.iter().enumerate() {
                        x_vec[g] = x_comp_init[k];
                    }
                }
            }

            // Project radius variables to valid physical domain BEFORE evaluating
            // final residuals and status so write-back can never silently invalidate a FullyDefined report.
            for &g in vars {
                if let Some(min_v) = var_min[g] {
                    if x_vec[g].is_finite() && x_vec[g] < min_v {
                        x_vec[g] = min_v;
                    }
                }
            }

            iterations = iterations.max(comp_iters);

            let (r_fin, owners_fin) = sys.residuals_subset(&x_vec, c_indices);
            let mc_fin = r_fin.len();
            let comp_max_opt = max_abs_residual(&r_fin);
            let comp_max_res = match comp_max_opt {
                Some(v) => v,
                None => {
                    comp_non_finite = true;
                    any_non_finite_residual = true;
                    1e9
                }
            };
            max_res = max_res.max(comp_max_res);
            total_equations += mc_fin;

            let jac_fin = sys.jacobian_subset_local(&x_vec, c_indices, &global_to_local);
            let comp_rank = matrix_rank_qr(mc_fin, nc, &jac_fin);
            total_rank += comp_rank;

            let comp_dof = (nc as i32) - (comp_rank as i32);
            let comp_redundant = mc_fin.saturating_sub(comp_rank);

            if comp_redundant > 0 {
                for rcid in redundant_constraint_ids(&jac_fin, &owners_fin) {
                    if !redundant_constraints.contains(&rcid) {
                        redundant_constraints.push(rcid);
                    }
                }
            }
            if comp_non_finite || comp_max_res > tol {
                for (&val, &owner) in r_fin.iter().zip(owners_fin.iter()) {
                    if !val.is_finite() || val.abs() > tol {
                        if let Some(cid) = owner {
                            if !conflicting_constraints.contains(&cid) {
                                conflicting_constraints.push(cid);
                            }
                        }
                    }
                }
            }

            let comp_status = if comp_non_finite {
                SolveStatus::NotConverged
            } else if comp_max_res > tol {
                if comp_redundant > 0 {
                    SolveStatus::Inconsistent
                } else {
                    SolveStatus::NotConverged
                }
            } else if comp_redundant > 0 {
                SolveStatus::OverDefined
            } else if comp_dof == 0 {
                SolveStatus::FullyDefined
            } else {
                SolveStatus::UnderDefined
            };
            for &g in vars {
                var_status[g] = comp_status;
            }
        }

        // Evaluate 0-variable equations (constraints whose referenced points are all fixed).
        if !const_compiled.is_empty() {
            let (r_const, owners_const) = sys.residuals_subset(&x_vec, &const_compiled);
            total_equations += r_const.len();
            for (&val, &owner) in r_const.iter().zip(owners_const.iter()) {
                if !val.is_finite() {
                    any_non_finite_residual = true;
                    max_res = max_res.max(1e9);
                    if let Some(cid) = owner {
                        if !conflicting_constraints.contains(&cid) {
                            conflicting_constraints.push(cid);
                        }
                    }
                    continue;
                }
                max_res = max_res.max(val.abs());
                if let Some(cid) = owner {
                    if !redundant_constraints.contains(&cid) {
                        redundant_constraints.push(cid);
                    }
                    if val.abs() > tol && !conflicting_constraints.contains(&cid) {
                        conflicting_constraints.push(cid);
                    }
                }
            }
        }

        // Write solved finite, in-bounds coordinates and radii back to entities.
        if n > 0 {
            for ent in &mut self.entities {
                match ent {
                    SketchEntity::Point { id, x, y, .. } => {
                        if let Some(&idx) = sys.var_map_pt.get(id) {
                            if is_valid_coord(x_vec[idx]) && is_valid_coord(x_vec[idx + 1]) {
                                *x = x_vec[idx];
                                *y = x_vec[idx + 1];
                            }
                        }
                    }
                    SketchEntity::Circle { id, radius, .. } => {
                        if let Some(&idx) = sys.var_map_rad.get(id) {
                            if x_vec[idx].is_finite() && x_vec[idx] <= MAX_SKETCH_DIM_MM {
                                *radius = x_vec[idx].clamp(0.05, MAX_SKETCH_DIM_MM);
                            }
                        }
                    }
                    SketchEntity::Ellipse { id, rx, ry, .. } => {
                        if let Some(&(rx_idx, ry_idx)) = sys.var_map_ellipse.get(id) {
                            if x_vec[rx_idx].is_finite() && x_vec[rx_idx] <= MAX_SKETCH_DIM_MM {
                                *rx = x_vec[rx_idx].clamp(1e-3, MAX_SKETCH_DIM_MM);
                            }
                            if x_vec[ry_idx].is_finite() && x_vec[ry_idx] <= MAX_SKETCH_DIM_MM {
                                *ry = x_vec[ry_idx].clamp(1e-3, MAX_SKETCH_DIM_MM);
                            }
                        }
                    }
                    _ => {}
                }
            }
        }

        let m = total_equations;
        let rank = total_rank;
        let dof = (n as i32) - (rank as i32);
        let redundant_equations = m.saturating_sub(rank);

        let status = if any_non_finite_residual {
            max_res = max_res.max(1e9);
            SolveStatus::NotConverged
        } else if !invalid_primitives.is_empty() || has_other_validation_err {
            max_res = max_res.max(1.0);
            SolveStatus::Inconsistent
        } else if max_res > tol {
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

        // Per-entity SolidWorks Blue/Black/Amber/Red status derived from component status
        // and explicit conflict/redundancy attribution.
        let mut conflicting_entities: HashSet<EntityId> = HashSet::new();
        if !conflicting_constraints.is_empty() {
            for c in &self.constraints {
                if conflicting_constraints.contains(&c.id()) {
                    collect_constraint_entities(c, &mut conflicting_entities);
                }
            }
        }
        let mut redundant_entities: HashSet<EntityId> = HashSet::new();
        if !redundant_constraints.is_empty() {
            for c in &self.constraints {
                if redundant_constraints.contains(&c.id()) {
                    collect_constraint_entities(c, &mut redundant_entities);
                }
            }
        }

        let point_status = |pid: EntityId| -> SolveStatus {
            let base = if let Some(&idx) = sys.var_map_pt.get(&pid) {
                merge_solve_status(var_status[idx], var_status[idx + 1])
            } else {
                SolveStatus::FullyDefined
            };
            if conflicting_entities.contains(&pid) {
                SolveStatus::Inconsistent
            } else if redundant_entities.contains(&pid) {
                merge_solve_status(base, SolveStatus::OverDefined)
            } else {
                base
            }
        };

        let mut entity_status = HashMap::new();
        for ent in &self.entities {
            let eid = ent.id();
            let mut st = match ent {
                SketchEntity::Point { id, fixed, .. } => {
                    if *fixed {
                        if conflicting_entities.contains(id) {
                            SolveStatus::Inconsistent
                        } else if redundant_entities.contains(id) {
                            SolveStatus::OverDefined
                        } else {
                            SolveStatus::FullyDefined
                        }
                    } else {
                        point_status(*id)
                    }
                }
                SketchEntity::Line { start, end, .. } => {
                    merge_solve_status(point_status(*start), point_status(*end))
                }
                SketchEntity::Circle { id, center, .. } => {
                    let cs = point_status(*center);
                    let rs = sys
                        .var_map_rad
                        .get(id)
                        .map(|&idx| var_status[idx])
                        .unwrap_or(SolveStatus::UnderDefined);
                    merge_solve_status(cs, rs)
                }
                SketchEntity::Arc {
                    center, start, end, ..
                } => merge_solve_status(
                    merge_solve_status(point_status(*center), point_status(*start)),
                    point_status(*end),
                ),
                SketchEntity::Ellipse { id, center, .. } => {
                    let cs = point_status(*center);
                    let rs = sys
                        .var_map_ellipse
                        .get(id)
                        .map(|&(rxi, ryi)| merge_solve_status(var_status[rxi], var_status[ryi]))
                        .unwrap_or(SolveStatus::UnderDefined);
                    if non_finite_entities.contains(id) {
                        SolveStatus::Inconsistent
                    } else {
                        merge_solve_status(cs, rs)
                    }
                }
                SketchEntity::Spline {
                    id, control_points, ..
                } => {
                    if non_finite_entities.contains(id) {
                        SolveStatus::Inconsistent
                    } else {
                        control_points
                            .iter()
                            .fold(SolveStatus::FullyDefined, |acc, &pid| {
                                merge_solve_status(acc, point_status(pid))
                            })
                    }
                }
                SketchEntity::Rectangle { id, .. } | SketchEntity::Slot { id, .. } => {
                    if invalid_primitives.contains(id) {
                        SolveStatus::Inconsistent
                    } else {
                        SolveStatus::FullyDefined
                    }
                }
            };
            if conflicting_entities.contains(&eid) {
                st = SolveStatus::Inconsistent;
            } else if redundant_entities.contains(&eid) {
                st = merge_solve_status(st, SolveStatus::OverDefined);
            }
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

    /// SketchXpert conflict & redundancy repair engine.
    ///
    /// Analyzes an `OverDefined`, `Inconsistent`, or `NotConverged` sketch and returns up to
    /// `max_suggestions` ranked repair proposals, prioritizing minimal removals that yield
    /// `FullyDefined`, then `UnderDefined` (lowest DOF), then fewest removed constraints, then
    /// lowest residual. Returns an empty `Vec` if the sketch is already `FullyDefined` or
    /// `UnderDefined`.
    pub fn suggest_repairs(&self, max_suggestions: usize) -> Vec<SketchRepairSuggestion> {
        if max_suggestions == 0 || self.constraints.is_empty() {
            return Vec::new();
        }

        let mut base = self.clone();
        let base_report = base.solve();
        if matches!(
            base_report.status,
            SolveStatus::FullyDefined | SolveStatus::UnderDefined
        ) {
            return Vec::new();
        }

        let candidates = gather_repair_candidates(self, &base_report);
        let mut suggestions: Vec<SketchRepairSuggestion> = Vec::new();
        let mut seen_sets: HashSet<Vec<ConstraintId>> = HashSet::new();
        let mut has_clean_single = false;

        // Pass 1: evaluate single-constraint removals
        for cid in candidates {
            let mut trial = self.clone();
            if !trial.remove_constraint(cid) {
                continue;
            }
            let rep = trial.solve();
            let is_clean = matches!(
                rep.status,
                SolveStatus::FullyDefined | SolveStatus::UnderDefined
            );
            let improves_status = status_severity(rep.status) < status_severity(base_report.status);
            let reduces_redundancy = rep.redundant_equations < base_report.redundant_equations
                && rep.max_residual.is_finite()
                && rep.max_residual <= base_report.max_residual + 1e-6;
            let dramatically_reduces_residual = base_report.max_residual > 1e-6
                && rep.max_residual.is_finite()
                && rep.max_residual < base_report.max_residual * 0.1;

            if is_clean || improves_status || reduces_redundancy || dramatically_reduces_residual {
                if is_clean {
                    has_clean_single = true;
                }
                let removed = vec![cid];
                if seen_sets.insert(removed.clone()) {
                    let reason_de =
                        format_repair_reason_de(self, &removed, base_report.status, &rep);
                    suggestions.push(SketchRepairSuggestion {
                        remove_constraint_ids: removed,
                        resulting_status: rep.status,
                        resulting_dof: rep.degrees_of_freedom,
                        resulting_max_residual: rep.max_residual,
                        reason_de,
                    });
                }
            }
        }

        // Pass 2: if no single removal cleanly resolved a multi-issue sketch, greedily remove
        // up to 4 minimal redundant/conflicting constraints to produce a clean repair proposal.
        if !has_clean_single {
            let mut removed: Vec<ConstraintId> = Vec::new();
            let mut cur_report = base_report.clone();

            for _step in 0..4 {
                if matches!(
                    cur_report.status,
                    SolveStatus::FullyDefined | SolveStatus::UnderDefined
                ) {
                    break;
                }
                let mut cur_sketch = self.clone();
                for &rid in &removed {
                    cur_sketch.remove_constraint(rid);
                }
                let step_cands = gather_repair_candidates(&cur_sketch, &cur_report);
                let mut best_pick: Option<(ConstraintId, SolveReport)> = None;
                for cid in step_cands {
                    let mut trial = cur_sketch.clone();
                    if !trial.remove_constraint(cid) {
                        continue;
                    }
                    let rep = trial.solve();
                    if !is_strictly_better_report(&rep, &cur_report) {
                        continue;
                    }
                    let replace = match &best_pick {
                        None => true,
                        Some((_, best_rep)) => {
                            compare_reports(&rep, best_rep) == std::cmp::Ordering::Less
                        }
                    };
                    if replace {
                        best_pick = Some((cid, rep));
                    }
                }
                if let Some((best_cid, best_rep)) = best_pick {
                    removed.push(best_cid);
                    cur_report = best_rep;
                } else {
                    break;
                }
            }

            // Prune any unnecessary earlier removals so the proposed subset is minimal
            if removed.len() > 1 {
                let mut i = 0;
                while i < removed.len() && removed.len() > 1 {
                    let mut trial = self.clone();
                    for (j, &rid) in removed.iter().enumerate() {
                        if j != i {
                            trial.remove_constraint(rid);
                        }
                    }
                    let rep = trial.solve();
                    if status_severity(rep.status) <= status_severity(cur_report.status)
                        && rep.redundant_equations <= cur_report.redundant_equations
                        && rep.max_residual.is_finite()
                        && rep.max_residual <= cur_report.max_residual + 1e-6
                    {
                        removed.remove(i);
                        cur_report = rep;
                    } else {
                        i += 1;
                    }
                }
            }

            if !removed.is_empty() && is_strictly_better_report(&cur_report, &base_report) {
                let mut key = removed.clone();
                key.sort_unstable();
                if seen_sets.insert(key) {
                    let reason_de =
                        format_repair_reason_de(self, &removed, base_report.status, &cur_report);
                    suggestions.push(SketchRepairSuggestion {
                        remove_constraint_ids: removed,
                        resulting_status: cur_report.status,
                        resulting_dof: cur_report.degrees_of_freedom,
                        resulting_max_residual: cur_report.max_residual,
                        reason_de,
                    });
                }
            }
        }

        suggestions.sort_by(|a, b| {
            status_severity(a.resulting_status)
                .cmp(&status_severity(b.resulting_status))
                .then_with(|| a.resulting_dof.max(0).cmp(&b.resulting_dof.max(0)))
                .then_with(|| {
                    a.remove_constraint_ids
                        .len()
                        .cmp(&b.remove_constraint_ids.len())
                })
                .then_with(|| cmp_f64_asc(a.resulting_max_residual, b.resulting_max_residual))
                .then_with(|| a.remove_constraint_ids.cmp(&b.remove_constraint_ids))
        });
        suggestions.truncate(max_suggestions);
        suggestions
    }

    /// Applies the top-ranked SketchXpert repair suggestion in place (removing the suggested
    /// constraints and re-solving `self`) and returns the applied suggestion.
    pub fn auto_repair(&mut self) -> Option<SketchRepairSuggestion> {
        let mut best = self.suggest_repairs(1).into_iter().next()?;
        for &cid in &best.remove_constraint_ids {
            self.remove_constraint(cid);
        }
        let report = self.solve();
        best.resulting_status = report.status;
        best.resulting_dof = report.degrees_of_freedom;
        best.resulting_max_residual = report.max_residual;
        Some(best)
    }

    /// Imports projected 2D curves (3D-to-2D "Convert Entities") into the sketch.
    ///
    /// - Merges shared endpoints within `1e-3 mm` so projected line/arc chains immediately form
    ///   watertight closed loops.
    /// - Skips degenerate segments (`length < 1e-3 mm`) and non-finite/out-of-range curves.
    /// - Optionally anchors projected points with `fixed = fix_points`.
    /// - Returns the `EntityId`s of the created curve entities (`Line`, `Circle`, `Arc`).
    pub fn add_projected_entities(
        &mut self,
        curves: &[ProjectedInput2D],
        construction: bool,
        fix_points: bool,
    ) -> Vec<EntityId> {
        const MERGE_TOL_MM: f64 = 1e-3;
        const MIN_SEG_LEN_MM: f64 = 1e-3;

        let mut added_entities: Vec<EntityId> = Vec::new();
        let mut endpoint_pool: Vec<(EntityId, [f64; 2])> = Vec::new();
        let mut added_line_pairs: HashSet<(EntityId, EntityId)> = HashSet::new();

        let find_existing =
            |pool: &[(EntityId, [f64; 2])], p: [f64; 2]| -> Option<(EntityId, [f64; 2])> {
                pool.iter()
                    .find(|&&(_, q)| (p[0] - q[0]).hypot(p[1] - q[1]) <= MERGE_TOL_MM)
                    .copied()
            };

        let get_or_add_endpoint =
            |sk: &mut Sketch2D, pool: &mut Vec<(EntityId, [f64; 2])>, p: [f64; 2]| -> EntityId {
                if let Some((pid, _)) = find_existing(pool, p) {
                    return pid;
                }
                let pid = sk.add_point(p[0], p[1], fix_points);
                pool.push((pid, p));
                pid
            };

        for curve in curves {
            match *curve {
                ProjectedInput2D::Line { start, end } => {
                    if !is_valid_xy(start) || !is_valid_xy(end) {
                        continue;
                    }
                    let len = (end[0] - start[0]).hypot(end[1] - start[1]);
                    if !len.is_finite() || len < MIN_SEG_LEN_MM {
                        continue;
                    }
                    // Check merged endpoints before committing to avoid degenerate snapped lines
                    let s_match = find_existing(&endpoint_pool, start);
                    let e_match = find_existing(&endpoint_pool, end);
                    if let (Some((sid, _)), Some((eid, _))) = (s_match, e_match) {
                        if sid == eid {
                            continue;
                        }
                    }
                    let ps = get_or_add_endpoint(self, &mut endpoint_pool, start);
                    let pe = get_or_add_endpoint(self, &mut endpoint_pool, end);
                    if ps == pe {
                        continue;
                    }
                    let pair_key = (ps.min(pe), ps.max(pe));
                    if !added_line_pairs.insert(pair_key) {
                        continue;
                    }
                    let lid = self.add_line(ps, pe, construction);
                    added_entities.push(lid);
                }
                ProjectedInput2D::Circle { cx, cy, radius } => {
                    if !is_valid_coord(cx)
                        || !is_valid_coord(cy)
                        || !is_valid_pos_dim(radius)
                        || radius < MIN_SEG_LEN_MM
                    {
                        continue;
                    }
                    let cid = self.add_circle(cx, cy, radius, construction);
                    if fix_points {
                        if let Some(SketchEntity::Circle { center, .. }) = self.entities.last() {
                            let center_id = *center;
                            self.set_point_fixed(center_id, true);
                        }
                    }
                    added_entities.push(cid);
                }
                ProjectedInput2D::Arc3Pt { start, mid, end } => {
                    if !is_valid_xy(start) || !is_valid_xy(mid) || !is_valid_xy(end) {
                        continue;
                    }
                    let d_sm = (mid[0] - start[0]).hypot(mid[1] - start[1]);
                    let d_me = (end[0] - mid[0]).hypot(end[1] - mid[1]);
                    let d_se = (end[0] - start[0]).hypot(end[1] - start[1]);
                    if !d_sm.is_finite()
                        || !d_me.is_finite()
                        || !d_se.is_finite()
                        || d_sm < MIN_SEG_LEN_MM
                        || d_me < MIN_SEG_LEN_MM
                        || d_se < MIN_SEG_LEN_MM
                    {
                        continue;
                    }

                    // Resolve merged endpoint coordinates upfront so circumcenter satisfies
                    // exact |start - center| == |end - center| even when fix_points == true,
                    // and no orphan points are created if the arc is collinear/degenerate.
                    let s_match = find_existing(&endpoint_pool, start);
                    let e_match = find_existing(&endpoint_pool, end);
                    if let (Some((sid, _)), Some((eid, _))) = (s_match, e_match) {
                        if sid == eid {
                            continue;
                        }
                    }
                    let s_xy = s_match.map(|(_, xy)| xy).unwrap_or(start);
                    let e_xy = e_match.map(|(_, xy)| xy).unwrap_or(end);
                    let Some(([cx, cy], r, ccw)) = circumcircle_3pt(s_xy, mid, e_xy) else {
                        continue;
                    };
                    if !r.is_finite() || !(0.05..=MAX_SKETCH_DIM_MM).contains(&r) {
                        continue;
                    }

                    let ps = get_or_add_endpoint(self, &mut endpoint_pool, start);
                    let pe = get_or_add_endpoint(self, &mut endpoint_pool, end);
                    if ps == pe {
                        continue;
                    }
                    let pc = self.add_point(cx, cy, fix_points);
                    let aid = self.add_arc(pc, ps, pe, ccw, construction);
                    added_entities.push(aid);
                }
            }
        }

        added_entities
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
            match ent {
                SketchEntity::Circle {
                    id, center, radius, ..
                } => {
                    if is_valid_pos_dim(*radius) {
                        if let Some([cx, cy]) = self.point_coords(*center) {
                            if is_valid_coord(cx) && is_valid_coord(cy) {
                                profiles.push(ClosedProfile2D::Circle {
                                    entity_id: *id,
                                    cx,
                                    cy,
                                    radius: *radius,
                                });
                            }
                        }
                    }
                }
                SketchEntity::Ellipse {
                    id,
                    center,
                    rx,
                    ry,
                    rotation_rad,
                    ..
                } => {
                    if is_valid_ellipse_radius(*rx)
                        && is_valid_ellipse_radius(*ry)
                        && rotation_rad.is_finite()
                    {
                        if let Some([cx, cy]) = self.point_coords(*center) {
                            if is_valid_coord(cx) && is_valid_coord(cy) {
                                profiles.push(ClosedProfile2D::Ellipse {
                                    entity_id: *id,
                                    cx,
                                    cy,
                                    rx: *rx,
                                    ry: *ry,
                                    rotation_rad: *rotation_rad,
                                });
                            }
                        }
                    }
                }
                SketchEntity::Spline {
                    id,
                    control_points,
                    closed: true,
                    ..
                } => {
                    if control_points.len() >= 3 {
                        let mut pts = Vec::with_capacity(control_points.len());
                        let mut valid = true;
                        for &pid in control_points {
                            if let Some(xy) = self.point_coords(pid) {
                                if is_valid_xy(xy) {
                                    pts.push(xy);
                                    continue;
                                }
                            }
                            valid = false;
                            break;
                        }
                        if valid {
                            let sampled = evaluate_spline_2d(&pts, true, 8);
                            if sampled.len() >= 3 && polygon_signed_area(&sampled).abs() > 1e-6 {
                                profiles.push(ClosedProfile2D::BSplineLoop {
                                    entity_id: *id,
                                    control_points: pts,
                                });
                            }
                        }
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
                    if !is_valid_rectangle(*cx, *cy, *width, *height) {
                        continue;
                    }
                    let hw = width * 0.5;
                    let hh = height * 0.5;
                    profiles.push(ClosedProfile2D::Polygon {
                        entity_ids: vec![*id],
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
                    if !is_valid_slot(*x1, *y1, *x2, *y2, *width) {
                        continue;
                    }
                    let dx = x2 - x1;
                    let dy = y2 - y1;
                    let len = (dx * dx + dy * dy).sqrt();
                    let r = (width * 0.5).max(0.2);
                    if len < 1e-4 {
                        profiles.push(ClosedProfile2D::Circle {
                            entity_id: *id,
                            cx: *x1,
                            cy: *y1,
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
                            entity_ids: vec![*id],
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
            .filter_map(|e| match e {
                SketchEntity::Line {
                    id,
                    start,
                    end,
                    construction: false,
                } => Some(EdgePiece::Line {
                    id: *id,
                    start: *start,
                    end: *end,
                }),
                SketchEntity::Arc {
                    id,
                    center,
                    start,
                    end,
                    ccw,
                    construction: false,
                } => Some(EdgePiece::Arc {
                    id: *id,
                    center: *center,
                    start: *start,
                    end: *end,
                    ccw: *ccw,
                }),
                _ => None,
            })
            .collect();

        if !pieces.is_empty() {
            // Coincident-aware Union-Find vertex merging:
            // 1) Merge points linked by SketchConstraint::Coincident
            // 2) Merge piece endpoints within geometric coincidence tolerance (1e-3 mm)
            const COINCIDENT_TOL_MM: f64 = 1e-3;
            let mut pt_to_idx: HashMap<EntityId, usize> = HashMap::new();
            let mut pt_xy: Vec<[f64; 2]> = Vec::new();
            let mut pt_fixed: Vec<bool> = Vec::new();
            for ent in &self.entities {
                if let SketchEntity::Point {
                    id, x, y, fixed, ..
                } = ent
                {
                    if x.is_finite() && y.is_finite() {
                        let idx = pt_xy.len();
                        pt_to_idx.insert(*id, idx);
                        pt_xy.push([*x, *y]);
                        pt_fixed.push(*fixed);
                    }
                }
            }

            let mut dsu = DisjointSet::new(pt_xy.len());
            for c in &self.constraints {
                if let SketchConstraint::Coincident { a, b, .. } = *c {
                    if let (Some(&ia), Some(&ib)) = (pt_to_idx.get(&a), pt_to_idx.get(&b)) {
                        dsu.union(ia, ib);
                    }
                }
            }

            // Sweep-line geometric coincidence merge across all piece endpoints
            let mut endpoint_indices: Vec<usize> = Vec::with_capacity(pieces.len() * 2);
            let mut seen_ep: HashSet<usize> = HashSet::new();
            for p in &pieces {
                let (s, e) = p.endpoints();
                for pid in [s, e] {
                    if let Some(&idx) = pt_to_idx.get(&pid) {
                        if seen_ep.insert(idx) {
                            endpoint_indices.push(idx);
                        }
                    }
                }
            }
            endpoint_indices.sort_by(|&a, &b| {
                pt_xy[a][0]
                    .total_cmp(&pt_xy[b][0])
                    .then_with(|| pt_xy[a][1].total_cmp(&pt_xy[b][1]))
                    .then_with(|| a.cmp(&b))
            });
            for a_pos in 0..endpoint_indices.len() {
                let ia = endpoint_indices[a_pos];
                let pa = pt_xy[ia];
                for &ib in &endpoint_indices[(a_pos + 1)..] {
                    let pb = pt_xy[ib];
                    let dx = pb[0] - pa[0];
                    if dx > COINCIDENT_TOL_MM {
                        break;
                    }
                    let dy = pb[1] - pa[1];
                    if dx.hypot(dy) <= COINCIDENT_TOL_MM {
                        dsu.union(ia, ib);
                    }
                }
            }

            // Pick one watertight canonical coordinate per merged vertex cluster
            // (preferring a fixed point when present).
            let mut canon_coords: HashMap<usize, ([f64; 2], bool)> = HashMap::new();
            for idx in 0..pt_xy.len() {
                let root = dsu.find(idx);
                let is_fixed = pt_fixed[idx];
                canon_coords
                    .entry(root)
                    .and_modify(|(xy, was_fixed)| {
                        if is_fixed && !*was_fixed {
                            *xy = pt_xy[idx];
                            *was_fixed = true;
                        }
                    })
                    .or_insert((pt_xy[idx], is_fixed));
            }

            let piece_roots: Vec<Option<(usize, usize)>> = pieces
                .iter()
                .map(|p| {
                    let (s, e) = p.endpoints();
                    let rs = dsu.find(*pt_to_idx.get(&s)?);
                    let re = dsu.find(*pt_to_idx.get(&e)?);
                    if rs == re {
                        return None;
                    }
                    let (a, _) = canon_coords.get(&rs)?;
                    let (b, _) = canon_coords.get(&re)?;
                    if !is_valid_xy(*a) || !is_valid_xy(*b) {
                        return None;
                    }
                    if let EdgePiece::Arc { center, .. } = *p {
                        let c = self.point_coords(center)?;
                        if !is_valid_xy(c) {
                            return None;
                        }
                    }
                    Some((rs, re))
                })
                .collect();

            // Peel degree-1 vertices (dangling open edges) so open tails do not corrupt
            // planar half-edge face loops.
            let mut piece_active: Vec<bool> = piece_roots.iter().map(|r| r.is_some()).collect();
            let mut vert_pieces: HashMap<usize, Vec<usize>> = HashMap::new();
            let mut vert_deg: HashMap<usize, usize> = HashMap::new();
            for (i, roots) in piece_roots.iter().enumerate() {
                if let Some((rs, re)) = *roots {
                    vert_pieces.entry(rs).or_default().push(i);
                    vert_pieces.entry(re).or_default().push(i);
                    *vert_deg.entry(rs).or_insert(0) += 1;
                    *vert_deg.entry(re).or_insert(0) += 1;
                }
            }
            let mut peel_queue: Vec<usize> = vert_deg
                .iter()
                .filter_map(|(&v, &d)| if d == 1 { Some(v) } else { None })
                .collect();
            while let Some(v) = peel_queue.pop() {
                if vert_deg.get(&v).copied().unwrap_or(0) != 1 {
                    continue;
                }
                if let Some(incident) = vert_pieces.get(&v) {
                    for &pi in incident {
                        if !piece_active[pi] {
                            continue;
                        }
                        piece_active[pi] = false;
                        if let Some((rs, re)) = piece_roots[pi] {
                            for u in [rs, re] {
                                if let Some(d) = vert_deg.get_mut(&u) {
                                    *d = d.saturating_sub(1);
                                    if *d == 1 {
                                        peel_queue.push(u);
                                    }
                                }
                            }
                        }
                    }
                }
            }

            // Build planar directed half-edges (2*i = forward, 2*i+1 = backward) and sort
            // outgoing half-edges at every vertex using strict total angle ordering
            // (u64 quantized bucket modulo 2*PI + f64::total_cmp).
            #[derive(Clone, Copy)]
            struct OutHalfEdge {
                he: usize,
                bucket: u64,
                key_angle: f64,
                curvature: f64,
            }

            let num_he = pieces.len() * 2;
            let mut he_endpoints: Vec<Option<(usize, usize)>> = vec![None; num_he];
            let mut outgoing: HashMap<usize, Vec<OutHalfEdge>> = HashMap::new();

            for (i, roots) in piece_roots.iter().enumerate() {
                if !piece_active[i] {
                    continue;
                }
                let Some((rs, re)) = *roots else {
                    continue;
                };
                for (rev, (from_r, to_r)) in [(false, (rs, re)), (true, (re, rs))] {
                    let he = 2 * i + usize::from(rev);
                    he_endpoints[he] = Some((from_r, to_r));
                    let a = canon_coords[&from_r].0;
                    let b = canon_coords[&to_r].0;
                    let (theta, curvature) = match pieces[i] {
                        EdgePiece::Line { .. } => ((b[1] - a[1]).atan2(b[0] - a[0]), 0.0),
                        EdgePiece::Arc { center, ccw, .. } => {
                            let dir_ccw = if rev { !ccw } else { ccw };
                            if let Some(c) = self.point_coords(center) {
                                let rx = a[0] - c[0];
                                let ry = a[1] - c[1];
                                let r = rx.hypot(ry);
                                if r.is_finite() && r > 1e-9 {
                                    let (tx, ty) = if dir_ccw { (-ry, rx) } else { (ry, -rx) };
                                    let curv = if dir_ccw { 1.0 / r } else { -1.0 / r };
                                    (ty.atan2(tx), curv)
                                } else {
                                    ((b[1] - a[1]).atan2(b[0] - a[0]), 0.0)
                                }
                            } else {
                                ((b[1] - a[1]).atan2(b[0] - a[0]), 0.0)
                            }
                        }
                    };
                    let (bucket, key_angle) = quantize_angle_bucket(theta);
                    let safe_curv = if curvature.is_finite() {
                        curvature
                    } else {
                        0.0
                    };
                    outgoing.entry(from_r).or_default().push(OutHalfEdge {
                        he,
                        bucket,
                        key_angle,
                        curvature: safe_curv,
                    });
                }
            }

            let mut next_he: Vec<Option<usize>> = vec![None; num_he];
            for out_list in outgoing.values_mut() {
                out_list.sort_by(|a, b| {
                    a.bucket
                        .cmp(&b.bucket)
                        .then_with(|| a.curvature.total_cmp(&b.curvature))
                        .then_with(|| a.key_angle.total_cmp(&b.key_angle))
                        .then_with(|| a.he.cmp(&b.he))
                });
                let deg = out_list.len();
                if deg == 0 {
                    continue;
                }
                for pos in 0..deg {
                    let out_edge = out_list[pos].he;
                    let incoming_twin = out_edge ^ 1;
                    let next_cw = out_list[(pos + deg - 1) % deg].he;
                    next_he[incoming_twin] = Some(next_cw);
                }
            }

            let mut visited_he = vec![false; num_he];
            for start_he in 0..num_he {
                if visited_he[start_he] || he_endpoints[start_he].is_none() {
                    continue;
                }
                let mut loop_hes: Vec<usize> = Vec::new();
                let mut cur = start_he;
                let mut closed = false;
                while loop_hes.len() <= num_he {
                    if visited_he[cur] {
                        break;
                    }
                    visited_he[cur] = true;
                    loop_hes.push(cur);
                    match next_he[cur] {
                        Some(nxt) => {
                            if nxt == start_he {
                                closed = true;
                                break;
                            }
                            cur = nxt;
                        }
                        None => break,
                    }
                }

                if !closed || loop_hes.is_empty() {
                    continue;
                }

                // Reject non-simple pinched loops that traverse the same edge piece twice.
                let mut seen_pieces: HashSet<usize> = HashSet::with_capacity(loop_hes.len());
                if !loop_hes.iter().all(|&he| seen_pieces.insert(he / 2)) {
                    continue;
                }

                // Compute exact signed area (shoelace + circular segment areas) so only
                // positive-area CCW interior faces are emitted (outer CW boundaries skipped).
                let mut signed_area = 0.0_f64;
                let mut area_valid = true;
                let mut chain: Vec<(EdgePiece, bool, usize, usize)> =
                    Vec::with_capacity(loop_hes.len());
                for &he in &loop_hes {
                    let Some((from_r, to_r)) = he_endpoints[he] else {
                        area_valid = false;
                        break;
                    };
                    let (Some(&(a, _)), Some(&(b, _))) =
                        (canon_coords.get(&from_r), canon_coords.get(&to_r))
                    else {
                        area_valid = false;
                        break;
                    };
                    let pi = he / 2;
                    let rev = (he & 1) == 1;
                    signed_area += 0.5 * (a[0] * b[1] - b[0] * a[1]);
                    if let EdgePiece::Arc { center, ccw, .. } = pieces[pi] {
                        if let Some(c) = self.point_coords(center) {
                            let dir_ccw = if rev { !ccw } else { ccw };
                            let r = (a[0] - c[0]).hypot(a[1] - c[1]);
                            let sweep = arc_sweep_angle(c, a, b, dir_ccw);
                            signed_area += 0.5 * r * r * (sweep - sweep.sin());
                        } else {
                            area_valid = false;
                            break;
                        }
                    }
                    chain.push((pieces[pi].clone(), rev, from_r, to_r));
                }

                if !area_valid || !signed_area.is_finite() || signed_area <= 1e-6 {
                    continue;
                }

                let has_arc = chain
                    .iter()
                    .any(|(p, _, _, _)| matches!(p, EdgePiece::Arc { .. }));
                let eids: Vec<EntityId> = chain.iter().map(|(p, _, _, _)| p.id()).collect();
                if !has_arc && chain.len() >= 3 {
                    let mut pts = Vec::with_capacity(chain.len());
                    for (_, _, from_r, _) in &chain {
                        if let Some(&(xy, _)) = canon_coords.get(from_r) {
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
                    for (p, rev, from_r, to_r) in &chain {
                        match *p {
                            EdgePiece::Line { .. } => {
                                if let (Some(&(a, _)), Some(&(b, _))) =
                                    (canon_coords.get(from_r), canon_coords.get(to_r))
                                {
                                    segs.push(WireSegment2D::Line { start: a, end: b });
                                } else {
                                    valid = false;
                                }
                            }
                            EdgePiece::Arc { center, ccw, .. } => {
                                if let (Some(c), Some(&(a, _)), Some(&(b, _))) = (
                                    self.point_coords(center),
                                    canon_coords.get(from_r),
                                    canon_coords.get(to_r),
                                ) {
                                    let dir_ccw = if *rev { !ccw } else { ccw };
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

        profiles
    }

    /// Computes the exact 2D axis-aligned bounding box `([min_x, min_y], [max_x, max_y])`
    /// covering all valid finite entities in the sketch, or `None` if empty.
    pub fn bounding_box(&self) -> Option<([f64; 2], [f64; 2])> {
        let mut min_x = f64::INFINITY;
        let mut min_y = f64::INFINITY;
        let mut max_x = f64::NEG_INFINITY;
        let mut max_y = f64::NEG_INFINITY;
        let mut include = |x: f64, y: f64| {
            if is_valid_coord(x) && is_valid_coord(y) {
                min_x = min_x.min(x);
                min_y = min_y.min(y);
                max_x = max_x.max(x);
                max_y = max_y.max(y);
            }
        };

        for ent in &self.entities {
            match ent {
                SketchEntity::Point { x, y, .. } => {
                    include(*x, *y);
                }
                SketchEntity::Line { start, end, .. } => {
                    if let Some([x, y]) = self.point_coords(*start) {
                        include(x, y);
                    }
                    if let Some([x, y]) = self.point_coords(*end) {
                        include(x, y);
                    }
                }
                SketchEntity::Circle { center, radius, .. } => {
                    if is_valid_pos_dim(*radius) {
                        if let Some([cx, cy]) = self.point_coords(*center) {
                            include(cx - *radius, cy - *radius);
                            include(cx + *radius, cy + *radius);
                        }
                    }
                }
                SketchEntity::Arc {
                    center,
                    start,
                    end,
                    ccw,
                    ..
                } => {
                    if let (Some(c), Some(s), Some(e)) = (
                        self.point_coords(*center),
                        self.point_coords(*start),
                        self.point_coords(*end),
                    ) {
                        include(s[0], s[1]);
                        include(e[0], e[1]);
                        let mid = arc_midpoint(c, s, e, *ccw);
                        include(mid[0], mid[1]);
                        let r = (s[0] - c[0]).hypot(s[1] - c[1]);
                        if is_valid_pos_dim(r) {
                            let a0 = (s[1] - c[1]).atan2(s[0] - c[0]);
                            let sweep = arc_sweep_angle(c, s, e, *ccw);
                            for k in 0..4 {
                                let ca = (k as f64) * std::f64::consts::FRAC_PI_2;
                                let delta = if *ccw {
                                    (ca - a0).rem_euclid(std::f64::consts::TAU)
                                } else {
                                    -((a0 - ca).rem_euclid(std::f64::consts::TAU))
                                };
                                let on_arc = if *ccw {
                                    delta <= sweep + 1e-9
                                } else {
                                    delta >= sweep - 1e-9
                                };
                                if on_arc {
                                    include(c[0] + r * ca.cos(), c[1] + r * ca.sin());
                                }
                            }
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
                    if is_valid_rectangle(*cx, *cy, *width, *height) {
                        let hw = width * 0.5;
                        let hh = height * 0.5;
                        include(cx - hw, cy - hh);
                        include(cx + hw, cy + hh);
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
                    if is_valid_slot(*x1, *y1, *x2, *y2, *width) {
                        let r = width * 0.5;
                        include(x1 - r, y1 - r);
                        include(x1 + r, y1 + r);
                        include(x2 - r, y2 - r);
                        include(x2 + r, y2 + r);
                    }
                }
                SketchEntity::Ellipse {
                    center,
                    rx,
                    ry,
                    rotation_rad,
                    ..
                } => {
                    if is_valid_ellipse_radius(*rx)
                        && is_valid_ellipse_radius(*ry)
                        && rotation_rad.is_finite()
                    {
                        if let Some([cx, cy]) = self.point_coords(*center) {
                            let (sr, cr) = rotation_rad.sin_cos();
                            let hx = (rx * cr).hypot(ry * sr);
                            let hy = (rx * sr).hypot(ry * cr);
                            include(cx - hx, cy - hy);
                            include(cx + hx, cy + hy);
                        }
                    }
                }
                SketchEntity::Spline {
                    control_points,
                    closed,
                    ..
                } => {
                    let mut pts = Vec::with_capacity(control_points.len());
                    for &pid in control_points {
                        if let Some(xy) = self.point_coords(pid) {
                            if is_valid_xy(xy) {
                                include(xy[0], xy[1]);
                                pts.push(xy);
                            }
                        }
                    }
                    if pts.len() >= 2 {
                        for p in evaluate_spline_2d(&pts, *closed, 16) {
                            include(p[0], p[1]);
                        }
                    }
                }
            }
        }

        if min_x.is_finite() && min_y.is_finite() && max_x.is_finite() && max_y.is_finite() {
            Some(([min_x, min_y], [max_x, max_y]))
        } else {
            None
        }
    }
}

/// Samples `segments` evenly spaced parameter points along an analytical 2D ellipse
/// centered at `(cx, cy)` with semi-axes `rx`, `ry` and CCW rotation `rotation_rad`.
pub fn sample_ellipse_points(
    cx: f64,
    cy: f64,
    rx: f64,
    ry: f64,
    rotation_rad: f64,
    segments: usize,
) -> Vec<[f64; 2]> {
    if !cx.is_finite()
        || !cy.is_finite()
        || !rx.is_finite()
        || !ry.is_finite()
        || !rotation_rad.is_finite()
        || rx <= 0.0
        || ry <= 0.0
        || segments == 0
    {
        return Vec::new();
    }
    let n = segments.clamp(3, 4096);
    let (sin_r, cos_r) = rotation_rad.sin_cos();
    let mut out = Vec::with_capacity(n);
    for i in 0..n {
        let theta = (i as f64) * std::f64::consts::TAU / (n as f64);
        let lx = rx * theta.cos();
        let ly = ry * theta.sin();
        out.push([cx + lx * cos_r - ly * sin_r, cy + lx * sin_r + ly * cos_r]);
    }
    out
}

/// Evaluates a deterministic C1-continuous centripetal Catmull-Rom / interpolating cubic spline
/// through `pts` with `samples_per_span` subdivisions per span.
pub fn evaluate_spline_2d(
    pts: &[[f64; 2]],
    closed: bool,
    samples_per_span: usize,
) -> Vec<[f64; 2]> {
    if pts.is_empty() || pts.iter().any(|p| !p[0].is_finite() || !p[1].is_finite()) {
        return Vec::new();
    }
    if pts.len() == 1 {
        return vec![pts[0]];
    }
    let steps = samples_per_span.clamp(1, 256);
    let n = pts.len();
    if n == 2 {
        let mut out = Vec::with_capacity(if closed { 2 * steps } else { steps + 1 });
        for s in 0..steps {
            let u = s as f64 / steps as f64;
            out.push([
                pts[0][0] + (pts[1][0] - pts[0][0]) * u,
                pts[0][1] + (pts[1][1] - pts[0][1]) * u,
            ]);
        }
        if closed {
            for s in 0..steps {
                let u = s as f64 / steps as f64;
                out.push([
                    pts[1][0] + (pts[0][0] - pts[1][0]) * u,
                    pts[1][1] + (pts[0][1] - pts[1][1]) * u,
                ]);
            }
        } else {
            out.push(pts[1]);
        }
        return out;
    }

    if closed {
        let mut out = Vec::with_capacity(n * steps);
        for i in 0..n {
            let p0 = pts[(i + n - 1) % n];
            let p1 = pts[i];
            let p2 = pts[(i + 1) % n];
            let p3 = pts[(i + 2) % n];
            for s in 0..steps {
                let u = s as f64 / steps as f64;
                out.push(catmull_rom_2d(p0, p1, p2, p3, u));
            }
        }
        out
    } else {
        let mut out = Vec::with_capacity((n - 1) * steps + 1);
        for i in 0..(n - 1) {
            let p1 = pts[i];
            let p2 = pts[i + 1];
            let p0 = if i == 0 {
                [2.0 * p1[0] - p2[0], 2.0 * p1[1] - p2[1]]
            } else {
                pts[i - 1]
            };
            let p3 = if i + 2 >= n {
                [2.0 * p2[0] - p1[0], 2.0 * p2[1] - p1[1]]
            } else {
                pts[i + 2]
            };
            for s in 0..steps {
                let u = s as f64 / steps as f64;
                out.push(catmull_rom_2d(p0, p1, p2, p3, u));
            }
        }
        out.push(pts[n - 1]);
        out
    }
}

fn catmull_rom_2d(p0: [f64; 2], p1: [f64; 2], p2: [f64; 2], p3: [f64; 2], u: f64) -> [f64; 2] {
    let dist = |a: [f64; 2], b: [f64; 2]| (b[0] - a[0]).hypot(b[1] - a[1]);
    let lerp2 =
        |a: [f64; 2], b: [f64; 2], t: f64| [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t];
    let d12 = dist(p1, p2);
    if d12 < 1e-9 {
        return lerp2(p1, p2, u);
    }
    let dt01 = dist(p0, p1).sqrt().max(1e-6);
    let dt12 = d12.sqrt();
    let dt23 = dist(p2, p3).sqrt().max(1e-6);

    let t0 = 0.0;
    let t1 = dt01;
    let t2 = t1 + dt12;
    let t3 = t2 + dt23;
    let t = t1 + u * (t2 - t1);

    let a1 = lerp2(p0, p1, (t - t0) / (t1 - t0));
    let a2 = lerp2(p1, p2, (t - t1) / (t2 - t1));
    let a3 = lerp2(p2, p3, (t - t2) / (t3 - t2));
    let b1 = lerp2(a1, a2, (t - t0) / (t2 - t0));
    let b2 = lerp2(a2, a3, (t - t1) / (t3 - t1));
    lerp2(b1, b2, (t - t1) / (t2 - t1))
}

fn polygon_signed_area(pts: &[[f64; 2]]) -> f64 {
    if pts.len() < 3 {
        return 0.0;
    }
    let mut area = 0.0_f64;
    for i in 0..pts.len() {
        let a = pts[i];
        let b = pts[(i + 1) % pts.len()];
        area += 0.5 * (a[0] * b[1] - b[0] * a[1]);
    }
    area
}

const ANGLE_ORDER_BUCKETS: u64 = 1_000_000_000;

/// Quantizes an angle in radians into a strict total ordering key `(u64 bucket mod 2*PI, f64)`
/// so sorting outgoing half-edges never panics on `NaN`/`Inf` or `±PI` boundary wraparound.
fn quantize_angle_bucket(theta: f64) -> (u64, f64) {
    if !theta.is_finite() {
        return (u64::MAX, f64::INFINITY);
    }
    let mut norm = theta.rem_euclid(std::f64::consts::TAU);
    if !norm.is_finite() || norm >= std::f64::consts::TAU || norm < 0.0 {
        norm = 0.0;
    }
    let bucket = ((norm / std::f64::consts::TAU) * (ANGLE_ORDER_BUCKETS as f64)).round() as u64
        % ANGLE_ORDER_BUCKETS;
    let key_angle = if bucket == 0 && norm > std::f64::consts::PI {
        norm - std::f64::consts::TAU
    } else {
        norm
    };
    (bucket, key_angle)
}

/// Computes the circumcircle `(center, radius, ccw)` of 3 points `p1 -> pm -> p2` by translating
/// coordinates relative to `p1` before solving the 2x2 system to prevent catastrophic cancellation
/// at large coordinate offsets (e.g. `10_000 mm`).
fn circumcircle_3pt(p1: [f64; 2], pm: [f64; 2], p2: [f64; 2]) -> Option<([f64; 2], f64, bool)> {
    if !is_valid_xy(p1) || !is_valid_xy(pm) || !is_valid_xy(p2) {
        return None;
    }
    let ax = pm[0] - p1[0];
    let ay = pm[1] - p1[1];
    let bx = p2[0] - p1[0];
    let by = p2[1] - p1[1];
    let a2 = ax * ax + ay * ay;
    let b2 = bx * bx + by * by;
    let cross = ax * by - ay * bx;
    let d = 2.0 * cross;
    let scale = a2.sqrt() * b2.sqrt();
    if !d.is_finite()
        || !scale.is_finite()
        || d.abs() < 1e-9
        || scale < 1e-9
        || (cross.abs() / scale) < 1e-9
    {
        return None;
    }
    let ux = (by * a2 - ay * b2) / d;
    let uy = (ax * b2 - bx * a2) / d;
    let cx = p1[0] + ux;
    let cy = p1[1] + uy;
    let r = ux.hypot(uy);
    if !is_valid_coord(cx) || !is_valid_coord(cy) || !r.is_finite() {
        return None;
    }
    Some(([cx, cy], r, cross > 0.0))
}

fn arc_sweep_angle(center: [f64; 2], start: [f64; 2], end: [f64; 2], ccw: bool) -> f64 {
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
    sweep
}

fn arc_midpoint(center: [f64; 2], start: [f64; 2], end: [f64; 2], ccw: bool) -> [f64; 2] {
    let r = (start[0] - center[0]).hypot(start[1] - center[1]);
    let a0 = (start[1] - center[1]).atan2(start[0] - center[0]);
    let sweep = arc_sweep_angle(center, start, end, ccw);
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
        SketchConstraint::EllipseRadii { ellipse, .. } => ellipse == eid,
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
        SketchConstraint::EllipseRadii { ellipse, .. } => {
            out.insert(ellipse);
        }
    }
}

fn is_valid_coord(v: f64) -> bool {
    v.is_finite() && v.abs() <= MAX_SKETCH_DIM_MM
}

fn is_valid_xy(p: [f64; 2]) -> bool {
    is_valid_coord(p[0]) && is_valid_coord(p[1])
}

fn is_valid_pos_dim(v: f64) -> bool {
    v.is_finite() && v > 1e-4 && v <= MAX_SKETCH_DIM_MM
}

fn is_valid_ellipse_radius(v: f64) -> bool {
    v.is_finite() && v > 1e-3 && v <= MAX_SKETCH_DIM_MM
}

fn is_valid_rectangle(cx: f64, cy: f64, width: f64, height: f64) -> bool {
    is_valid_coord(cx) && is_valid_coord(cy) && is_valid_pos_dim(width) && is_valid_pos_dim(height)
}

fn is_valid_slot(x1: f64, y1: f64, x2: f64, y2: f64, width: f64) -> bool {
    is_valid_coord(x1)
        && is_valid_coord(y1)
        && is_valid_coord(x2)
        && is_valid_coord(y2)
        && is_valid_pos_dim(width)
        && (x2 - x1).hypot(y2 - y1).is_finite()
}

fn status_severity(s: SolveStatus) -> u8 {
    match s {
        SolveStatus::FullyDefined => 0,
        SolveStatus::UnderDefined => 1,
        SolveStatus::OverDefined => 2,
        SolveStatus::NotConverged => 3,
        SolveStatus::Inconsistent => 4,
    }
}

fn merge_solve_status(a: SolveStatus, b: SolveStatus) -> SolveStatus {
    if status_severity(a) >= status_severity(b) {
        a
    } else {
        b
    }
}

fn cmp_f64_asc(a: f64, b: f64) -> std::cmp::Ordering {
    match (a.is_finite(), b.is_finite()) {
        (true, true) => a.total_cmp(&b),
        (true, false) => std::cmp::Ordering::Less,
        (false, true) => std::cmp::Ordering::Greater,
        (false, false) => std::cmp::Ordering::Equal,
    }
}

fn compare_reports(a: &SolveReport, b: &SolveReport) -> std::cmp::Ordering {
    status_severity(a.status)
        .cmp(&status_severity(b.status))
        .then_with(|| a.redundant_equations.cmp(&b.redundant_equations))
        .then_with(|| {
            a.degrees_of_freedom
                .max(0)
                .cmp(&b.degrees_of_freedom.max(0))
        })
        .then_with(|| cmp_f64_asc(a.max_residual, b.max_residual))
}

fn is_strictly_better_report(cand: &SolveReport, cur: &SolveReport) -> bool {
    let sev_cand = status_severity(cand.status);
    let sev_cur = status_severity(cur.status);
    if sev_cand < sev_cur {
        return true;
    }
    if sev_cand > sev_cur {
        return false;
    }
    if cand.redundant_equations < cur.redundant_equations && cand.max_residual.is_finite() {
        return true;
    }
    if cand.redundant_equations == cur.redundant_equations
        && cur.max_residual > 1e-6
        && cand.max_residual.is_finite()
        && cand.max_residual < cur.max_residual * 0.9
    {
        return true;
    }
    false
}

/// Expands a constraint's directly referenced entities to include underlying point IDs
/// (for Lines, Circles, and Arcs) so constraints in the same connected conflict cluster
/// can be discovered without scanning unrelated components.
fn collect_constraint_expanded_entities(
    sketch: &Sketch2D,
    c: &SketchConstraint,
    out: &mut HashSet<EntityId>,
) {
    let mut direct = HashSet::new();
    collect_constraint_entities(c, &mut direct);
    for eid in direct {
        out.insert(eid);
        for ent in &sketch.entities {
            if ent.id() == eid {
                match ent {
                    SketchEntity::Line { start, end, .. } => {
                        out.insert(*start);
                        out.insert(*end);
                    }
                    SketchEntity::Circle { center, .. } | SketchEntity::Ellipse { center, .. } => {
                        out.insert(*center);
                    }
                    SketchEntity::Arc {
                        center, start, end, ..
                    } => {
                        out.insert(*center);
                        out.insert(*start);
                        out.insert(*end);
                    }
                    SketchEntity::Spline { control_points, .. } => {
                        out.extend(control_points.iter().copied());
                    }
                    _ => {}
                }
                break;
            }
        }
    }
}

/// Gathers candidate constraints to test for SketchXpert repair, prioritized by
/// `report.conflicting_constraints` and `report.redundant_constraints`, then other constraints
/// in the same connected entity cluster (falling back to all constraints if those lists are empty).
fn gather_repair_candidates(sketch: &Sketch2D, report: &SolveReport) -> Vec<ConstraintId> {
    let existing: HashSet<ConstraintId> = sketch.constraints.iter().map(|c| c.id()).collect();
    let mut ordered: Vec<ConstraintId> = Vec::new();
    let mut seen: HashSet<ConstraintId> = HashSet::new();

    for &cid in report
        .conflicting_constraints
        .iter()
        .chain(report.redundant_constraints.iter())
    {
        if existing.contains(&cid) && seen.insert(cid) {
            ordered.push(cid);
        }
    }

    if ordered.is_empty() {
        return sketch.constraints.iter().map(|c| c.id()).collect();
    }

    // BFS over constraints sharing any entity/point with the flagged constraints
    let mut touched_entities: HashSet<EntityId> = HashSet::new();
    for c in &sketch.constraints {
        if seen.contains(&c.id()) {
            collect_constraint_expanded_entities(sketch, c, &mut touched_entities);
        }
    }
    loop {
        let mut added_any = false;
        for c in &sketch.constraints {
            if seen.contains(&c.id()) {
                continue;
            }
            let mut ents = HashSet::new();
            collect_constraint_expanded_entities(sketch, c, &mut ents);
            if ents.iter().any(|e| touched_entities.contains(e)) {
                seen.insert(c.id());
                ordered.push(c.id());
                touched_entities.extend(ents);
                added_any = true;
            }
        }
        if !added_any {
            break;
        }
    }

    ordered
}

fn constraint_label_de(c: &SketchConstraint) -> String {
    match *c {
        SketchConstraint::Fixed { id, .. } => format!("Fixierung #{id}"),
        SketchConstraint::Coincident { id, .. } => format!("Deckungsgleich #{id}"),
        SketchConstraint::Horizontal { id, .. } => format!("Horizontal #{id}"),
        SketchConstraint::Vertical { id, .. } => format!("Vertikal #{id}"),
        SketchConstraint::Distance { id, value, .. } => format!("Abstand #{id} ({value:.1} mm)"),
        SketchConstraint::HorizontalDistance { id, value, .. } => {
            format!("Horiz.-Abstand #{id} ({value:.1} mm)")
        }
        SketchConstraint::VerticalDistance { id, value, .. } => {
            format!("Vert.-Abstand #{id} ({value:.1} mm)")
        }
        SketchConstraint::Radius { id, value, .. } => format!("Radius #{id} (R{value:.1} mm)"),
        SketchConstraint::Parallel { id, .. } => format!("Parallel #{id}"),
        SketchConstraint::Perpendicular { id, .. } => format!("Senkrecht #{id}"),
        SketchConstraint::EqualLength { id, .. } => format!("Gleiche Länge #{id}"),
        SketchConstraint::EqualRadius { id, .. } => format!("Gleicher Radius #{id}"),
        SketchConstraint::Concentric { id, .. } => format!("Konzentrisch #{id}"),
        SketchConstraint::TangentLineCircle { id, .. } => format!("Tangential #{id}"),
        SketchConstraint::Symmetric { id, .. } => format!("Symmetrisch #{id}"),
        SketchConstraint::Angle { id, angle_deg, .. } => {
            format!("Winkel #{id} ({angle_deg:.1}°)")
        }
        SketchConstraint::EllipseRadii { id, rx, ry, .. } => {
            format!("Ellipse #{id} ({rx:.1}x{ry:.1} mm)")
        }
    }
}

fn format_repair_reason_de(
    sketch: &Sketch2D,
    removed_ids: &[ConstraintId],
    base_status: SolveStatus,
    rep: &SolveReport,
) -> String {
    let labels: Vec<String> = removed_ids
        .iter()
        .map(|&cid| {
            sketch
                .constraints
                .iter()
                .find(|c| c.id() == cid)
                .map(constraint_label_de)
                .unwrap_or_else(|| format!("Bedingung #{cid}"))
        })
        .collect();
    let kind_word = match base_status {
        SolveStatus::OverDefined => "redundante",
        SolveStatus::Inconsistent => "widersprüchliche",
        _ => "problematische",
    };
    let outcome = match rep.status {
        SolveStatus::FullyDefined => "Skizze voll bestimmt (0 FHG)".to_string(),
        SolveStatus::UnderDefined => {
            format!("Skizze konsistent ({} FHG)", rep.degrees_of_freedom)
        }
        SolveStatus::OverDefined => format!(
            "überbestimmt reduziert ({} redundante Gl.)",
            rep.redundant_equations
        ),
        SolveStatus::Inconsistent => {
            format!("Konflikt reduziert (Residuum {:.2e})", rep.max_residual)
        }
        SolveStatus::NotConverged => {
            format!("Konvergenz verbessert (Residuum {:.2e})", rep.max_residual)
        }
    };
    if labels.len() == 1 {
        format!("Entferne {kind_word} Bedingung {} → {outcome}", labels[0])
    } else {
        format!(
            "Entferne {} {kind_word} Bedingungen ({}) → {outcome}",
            labels.len(),
            labels.join(", ")
        )
    }
}

struct DisjointSet {
    parent: Vec<usize>,
    rank: Vec<u8>,
}

impl DisjointSet {
    fn new(n: usize) -> Self {
        Self {
            parent: (0..n).collect(),
            rank: vec![0; n],
        }
    }

    fn find(&mut self, mut x: usize) -> usize {
        while self.parent[x] != x {
            let p = self.parent[x];
            self.parent[x] = self.parent[p];
            x = p;
        }
        x
    }

    fn union(&mut self, a: usize, b: usize) {
        let ra = self.find(a);
        let rb = self.find(b);
        if ra == rb {
            return;
        }
        if self.rank[ra] < self.rank[rb] {
            self.parent[ra] = rb;
        } else if self.rank[ra] > self.rank[rb] {
            self.parent[rb] = ra;
        } else {
            self.parent[rb] = ra;
            self.rank[ra] = self.rank[ra].saturating_add(1);
        }
    }
}

/// Solves the damped least-squares step `min ||J dx + r||^2 + lambda ||dx||^2`
/// via column-major Householder QR on the augmented `(mc + nc) x nc` system
/// `[J; sqrt(lambda) * I] dx ≈ [-r; 0]`, avoiding condition-number squaring of `J^T J`.
fn solve_damped_qr(
    mc: usize,
    nc: usize,
    jac_rows: &[Vec<(usize, f64)>],
    r: &[f64],
    lambda: f64,
) -> Option<Vec<f64>> {
    if nc == 0 {
        return Some(Vec::new());
    }
    let rows = mc + nc;
    let mu = lambda.max(1e-18).sqrt();

    // Column-major storage: element (row, col) is at a[col * rows + row].
    let mut a = vec![0.0_f64; nc * rows];
    for (i, row) in jac_rows.iter().enumerate() {
        for &(col, val) in row {
            a[col * rows + i] = val;
        }
    }
    for j in 0..nc {
        a[j * rows + (mc + j)] = mu;
    }

    let mut rhs = vec![0.0_f64; rows];
    for i in 0..mc {
        rhs[i] = -r[i];
    }

    let mut u = vec![0.0_f64; mc + 1];
    for k in 0..nc {
        // By induction, rows > mc + k in column k are identically zero.
        let len = mc + 1;
        let col_k_base = k * rows + k;

        let mut scale = 0.0_f64;
        for t in 0..len {
            let v = a[col_k_base + t].abs();
            if v > scale {
                scale = v;
            }
        }
        if scale < 1e-15 {
            return None;
        }
        let mut sum_sq = 0.0_f64;
        for t in 0..len {
            let s = a[col_k_base + t] / scale;
            sum_sq += s * s;
        }
        let norm = scale * sum_sq.sqrt();
        let a_kk = a[col_k_base];
        let alpha = if a_kk >= 0.0 { -norm } else { norm };
        let v0 = a_kk - alpha;
        if v0.abs() < 1e-30 {
            return None;
        }

        u[0] = 1.0;
        let mut u_sq = 1.0;
        let inv_v0 = 1.0 / v0;
        for t in 1..len {
            let ut = a[col_k_base + t] * inv_v0;
            u[t] = ut;
            u_sq += ut * ut;
        }
        let tau = 2.0 / u_sq;
        a[col_k_base] = alpha;

        for j in (k + 1)..nc {
            let col_j_base = j * rows + k;
            let mut dot = 0.0;
            for t in 0..len {
                dot += u[t] * a[col_j_base + t];
            }
            let s = tau * dot;
            if s != 0.0 {
                for t in 0..len {
                    a[col_j_base + t] -= s * u[t];
                }
            }
        }

        let mut dot_rhs = 0.0;
        for t in 0..len {
            dot_rhs += u[t] * rhs[k + t];
        }
        let s_rhs = tau * dot_rhs;
        if s_rhs != 0.0 {
            for t in 0..len {
                rhs[k + t] -= s_rhs * u[t];
            }
        }
    }

    let mut dx = vec![0.0_f64; nc];
    for k in (0..nc).rev() {
        let diag = a[k * rows + k];
        if diag.abs() < 1e-14 || !diag.is_finite() {
            return None;
        }
        let mut sum = rhs[k];
        for j in (k + 1)..nc {
            sum -= a[j * rows + k] * dx[j];
        }
        let val = sum / diag;
        if !val.is_finite() {
            return None;
        }
        dx[k] = val;
    }
    Some(dx)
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
        sin_target: f64,
        cos_target: f64,
    },
    /// Implicit rigid-arc invariant: `|start - center|^2 - |end - center|^2 = 0`.
    ArcEqualRadius {
        center: PSlot,
        start: PSlot,
        end: PSlot,
    },
}

struct Compiled {
    id: Option<ConstraintId>,
    kind: CC,
    locals: Vec<usize>,
}

pub(crate) struct System {
    pub(crate) x0: Vec<f64>,
    compiled: Vec<Compiled>,
    var_map_pt: HashMap<EntityId, usize>,
    var_map_rad: HashMap<EntityId, usize>,
    var_map_ellipse: HashMap<EntityId, (usize, usize)>,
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
        CC::ArcEqualRadius { center, start, end } => {
            push_pt_slot(&mut locals, center);
            push_pt_slot(&mut locals, start);
            push_pt_slot(&mut locals, end);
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
            let d = (dx * dx + dy * dy + T::cst(1e-18)).sqrt();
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
        CC::Radius { rad: r_idx, value } => {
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
            let la = (ux * ux + uy * uy + T::cst(1e-18)).sqrt();
            let lb = (vx * vx + vy * vy + T::cst(1e-18)).sqrt();
            out.push((ux * vy - uy * vx) / (la * lb));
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
            let la = (ux * ux + uy * uy + T::cst(1e-18)).sqrt();
            let lb = (vx * vx + vy * vy + T::cst(1e-18)).sqrt();
            out.push((ux * vx + uy * vy) / (la * lb));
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
            let la = (dx1 * dx1 + dy1 * dy1 + T::cst(1e-18)).sqrt();
            let lb = (dx2 * dx2 + dy2 * dy2 + T::cst(1e-18)).sqrt();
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
            let len = (dx * dx + dy * dy + T::cst(1e-18)).sqrt();
            let signed_dist = ((c_pt[0] - p0[0]) * dy - (c_pt[1] - p0[1]) * dx) / len;
            let r = rad(r_idx);
            let denom = T::cst(2.0) * (r * r + T::cst(1.0)).sqrt();
            out.push((signed_dist * signed_dist - r * r) / denom);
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
            let alen = (ax * ax + ay * ay + T::cst(1e-18)).sqrt();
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
            sin_target,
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
            let dot = ux * vx + uy * vy;
            let cross = ux * vy - uy * vx;
            let c0 = T::cst(cos_target);
            let s0 = T::cst(sin_target);
            let s_diff = cross * c0 - dot * s0;
            let c_diff = dot * c0 + cross * s0;
            out.push(s_diff.atan2(c_diff));
        }
        CC::ArcEqualRadius {
            ref center,
            ref start,
            ref end,
        } => {
            let pc = pt(center);
            let ps = pt(start);
            let pe = pt(end);
            let dsx = ps[0] - pc[0];
            let dsy = ps[1] - pc[1];
            let dex = pe[0] - pc[0];
            let dey = pe[1] - pc[1];
            let r_start = (dsx * dsx + dsy * dsy + T::cst(1e-18)).sqrt();
            let r_end = (dex * dex + dey * dey + T::cst(1e-18)).sqrt();
            out.push(r_start - r_end);
        }
    }
}

impl System {
    #[cfg(test)]
    pub(crate) fn residuals(&self, vars: &[f64]) -> (Vec<f64>, Vec<Option<ConstraintId>>) {
        let all: Vec<usize> = (0..self.compiled.len()).collect();
        self.residuals_subset(vars, &all)
    }

    pub(crate) fn residuals_subset(
        &self,
        vars: &[f64],
        compiled_indices: &[usize],
    ) -> (Vec<f64>, Vec<Option<ConstraintId>>) {
        let pt = |slot: &PSlot| -> [f64; 2] {
            match *slot {
                PSlot::Fixed(p) => p,
                PSlot::Var(i) => [vars[i], vars[i + 1]],
            }
        };
        let rad = |r: usize| -> f64 { vars[r] };
        let mut res = Vec::with_capacity(compiled_indices.len() * 2);
        let mut owners = Vec::with_capacity(compiled_indices.len() * 2);
        let mut tmp = Vec::with_capacity(2);
        for &idx in compiled_indices {
            let c = &self.compiled[idx];
            tmp.clear();
            eval_cc(&c.kind, &pt, &rad, &mut tmp);
            for v in &tmp {
                res.push(*v);
                owners.push(c.id);
            }
        }
        (res, owners)
    }

    #[cfg(test)]
    pub(crate) fn jacobian_sparse(&self, vars: &[f64]) -> Vec<Vec<(usize, f64)>> {
        let all: Vec<usize> = (0..self.compiled.len()).collect();
        let identity: Vec<usize> = (0..vars.len()).collect();
        self.jacobian_subset_local(vars, &all, &identity)
    }

    pub(crate) fn jacobian_subset_local(
        &self,
        vars: &[f64],
        compiled_indices: &[usize],
        global_to_local: &[usize],
    ) -> Vec<Vec<(usize, f64)>> {
        let mut rows = Vec::with_capacity(compiled_indices.len() * 2);
        let mut tmp = Vec::with_capacity(2);
        for &idx in compiled_indices {
            let c = &self.compiled[idx];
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
                        row.push((global_to_local[g], dv));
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
        SketchConstraint::Horizontal { a: ca, b: cb, .. } if horizontal => {
            (ca == a && cb == b) || (ca == b && cb == a)
        }
        SketchConstraint::Vertical { a: ca, b: cb, .. } if !horizontal => {
            (ca == a && cb == b) || (ca == b && cb == a)
        }
        _ => false,
    })
}

fn has_coincident_constraint(constraints: &[SketchConstraint], a: EntityId, b: EntityId) -> bool {
    constraints.iter().any(|c| match *c {
        SketchConstraint::Coincident { a: ca, b: cb, .. } => {
            (ca == a && cb == b) || (ca == b && cb == a)
        }
        _ => false,
    })
}

fn has_concentric_constraint(constraints: &[SketchConstraint], ca: EntityId, cb: EntityId) -> bool {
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

/// Returns `None` if any residual is non-finite (`NaN`/`Inf`), otherwise `Some(max |r|)`.
fn max_abs_residual(r: &[f64]) -> Option<f64> {
    let mut m = 0.0_f64;
    for &v in r {
        if !v.is_finite() {
            return None;
        }
        let a = v.abs();
        if a > m {
            m = a;
        }
    }
    Some(m)
}

fn redundant_constraint_ids(
    rows: &[Vec<(usize, f64)>],
    owners: &[Option<ConstraintId>],
) -> Vec<ConstraintId> {
    let mut basis: Vec<Vec<(usize, f64)>> = Vec::new();
    let mut out = Vec::new();
    for (row, &owner) in rows.iter().zip(owners.iter()) {
        let orig_norm = sparse_dot(row, row).sqrt();
        if !orig_norm.is_finite() || orig_norm <= 1e-12 {
            if let Some(cid) = owner {
                if !out.contains(&cid) {
                    out.push(cid);
                }
            }
            continue;
        }
        let mut rem: Vec<(usize, f64)> = row.iter().map(|&(c, v)| (c, v / orig_norm)).collect();
        // Two-pass Modified Gram-Schmidt for full orthogonality on row-normalized Jacobian rows.
        for _pass in 0..2 {
            for q in &basis {
                let proj = sparse_dot(&rem, q);
                if proj.is_finite() && proj != 0.0 {
                    rem = sparse_sub_scaled(&rem, q, proj);
                }
            }
        }
        let rem_norm = sparse_dot(&rem, &rem).sqrt();
        if !rem_norm.is_finite() || rem_norm < 1e-8 {
            if let Some(cid) = owner {
                if !out.contains(&cid) {
                    out.push(cid);
                }
            }
        } else {
            let inv = 1.0 / rem_norm;
            for (_, v) in &mut rem {
                *v *= inv;
            }
            rem.retain(|(_, v)| v.is_finite() && v.abs() > 1e-15);
            basis.push(rem);
        }
    }
    out
}

#[cfg(test)]
type ResidualEvalFn<'a> = dyn Fn(&[f64]) -> (Vec<f64>, Vec<Option<ConstraintId>>) + 'a;

#[cfg(test)]
fn compute_jacobian(x: &[f64], m: usize, eval: &ResidualEvalFn<'_>) -> Vec<f64> {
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

/// Computes the numerical rank of an `mc x nc` sparse Jacobian block via
/// row-normalized, column-pivoted Householder QR factorization.
fn matrix_rank_qr(mc: usize, nc: usize, jac_rows: &[Vec<(usize, f64)>]) -> usize {
    if mc == 0 || nc == 0 {
        return 0;
    }
    let mut a = vec![0.0_f64; nc * mc];
    for (i, row) in jac_rows.iter().enumerate() {
        let row_norm = sparse_dot(row, row).sqrt();
        if row_norm.is_finite() && row_norm > 1e-12 {
            let inv = 1.0 / row_norm;
            for &(col, val) in row {
                if val.is_finite() {
                    a[col * mc + i] = val * inv;
                }
            }
        }
    }

    let mut max_col_norm = 0.0_f64;
    for j in 0..nc {
        let base = j * mc;
        let mut s = 0.0;
        for i in 0..mc {
            let v = a[base + i];
            s += v * v;
        }
        let nrm = s.sqrt();
        if nrm.is_finite() && nrm > max_col_norm {
            max_col_norm = nrm;
        }
    }
    if !max_col_norm.is_finite() || max_col_norm <= 1e-12 {
        return 0;
    }
    let tol = 1e-8 * max_col_norm.max(1.0);
    let max_rank = mc.min(nc);
    let mut u = vec![0.0_f64; mc];
    let mut rank = 0usize;

    for k in 0..max_rank {
        let mut best_col = k;
        let mut best_sq = 0.0_f64;
        for j in k..nc {
            let base = j * mc;
            let mut s = 0.0;
            for i in k..mc {
                let v = a[base + i];
                s += v * v;
            }
            if s > best_sq {
                best_sq = s;
                best_col = j;
            }
        }
        let norm = best_sq.sqrt();
        if norm <= tol {
            break;
        }
        if best_col != k {
            for i in k..mc {
                a.swap(k * mc + i, best_col * mc + i);
            }
        }

        let len = mc - k;
        let col_k_base = k * mc + k;
        let a_kk = a[col_k_base];
        let alpha = if a_kk >= 0.0 { -norm } else { norm };
        let v0 = a_kk - alpha;
        if v0.abs() < 1e-30 {
            break;
        }
        u[0] = 1.0;
        let mut u_sq = 1.0;
        let inv_v0 = 1.0 / v0;
        for t in 1..len {
            let ut = a[col_k_base + t] * inv_v0;
            u[t] = ut;
            u_sq += ut * ut;
        }
        let tau = 2.0 / u_sq;
        a[col_k_base] = alpha;

        for j in (k + 1)..nc {
            let col_j_base = j * mc + k;
            let mut dot = 0.0;
            for t in 0..len {
                dot += u[t] * a[col_j_base + t];
            }
            let s = tau * dot;
            if s != 0.0 {
                for t in 0..len {
                    a[col_j_base + t] -= s * u[t];
                }
            }
        }
        rank += 1;
    }
    rank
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
        let _arc = sk.add_arc(p1, p2, p3, true, false);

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
                if free_idx.is_multiple_of(3) {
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
        let (mid_pt, _l1, l2) = sk
            .split_line_at(remaining_horiz[0].0, 10.0, 0.0)
            .expect("split");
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
        let arc_id = sk
            .add_arc_3pt(0.0, 10.0, 10.0, 20.0, 20.0, 10.0, false)
            .expect("arc3pt");
        let arc_center = sk
            .entities
            .iter()
            .find_map(|e| match *e {
                SketchEntity::Arc { id, center, .. } if id == arc_id => sk.point_coords(center),
                _ => None,
            })
            .unwrap();
        assert!((arc_center[0] - 10.0).abs() < 1e-6 && (arc_center[1] - 10.0).abs() < 1e-6);

        // Centerline is construction geometry
        let cl = sk.add_centerline(0.0, 0.0, 0.0, 50.0);
        assert!(sk
            .entities
            .iter()
            .find(|e| e.id() == cl)
            .unwrap()
            .is_construction());
    }

    #[test]
    fn sketch_validate_inputs_rejects_nan_inf_negative_and_stale_ids() {
        let mut sk = Sketch2D::new();
        sk.add_circle(0.0, 0.0, f64::NAN, false);
        assert!(
            !sk.validate_inputs().is_empty(),
            "NaN circle radius must fail validation"
        );

        let mut sk2 = Sketch2D::new();
        sk2.add_rectangle(f64::INFINITY, 0.0, 10.0, 10.0, false);
        assert!(
            !sk2.validate_inputs().is_empty(),
            "Inf rectangle center must fail validation"
        );

        let mut sk3 = Sketch2D::new();
        sk3.add_line(99, 100, false);
        assert!(
            !sk3.validate_inputs().is_empty(),
            "Stale point IDs in line must fail validation"
        );

        let mut sk4 = Sketch2D::new();
        sk4.add_circle(0.0, 0.0, 20.0, false);
        assert!(
            sk4.validate_inputs().is_empty(),
            "Valid sketch must pass validation"
        );
    }

    #[test]
    fn angle_0_90_180_deg_converge_without_singularity() {
        let cases: &[(f64, [f64; 2], [f64; 2])] = &[
            // (target_deg, initial_p3, expected_p3)
            (0.0, [15.0, 10.0], [20.0, 0.0]),
            (0.0, [19.9, 0.25], [20.0, 0.0]),
            (90.0, [15.0, 10.0], [0.0, 20.0]),
            (180.0, [-15.0, 10.0], [-20.0, 0.0]),
            (180.0, [-19.9, 0.25], [-20.0, 0.0]),
            (180.0, [10.0, 15.0], [-20.0, 0.0]),
        ];

        for &(target_deg, init_p3, expected_p3) in cases {
            let mut sk = Sketch2D::new();
            let p0 = sk.add_point(0.0, 0.0, true);
            let p1 = sk.add_point(20.0, 0.0, true);
            let p3 = sk.add_point(init_p3[0], init_p3[1], false);
            let la = sk.add_line(p0, p1, false);
            let lb = sk.add_line(p0, p3, false);

            sk.add_constraint(SketchConstraint::Distance {
                id: 0,
                a: p0,
                b: p3,
                value: 20.0,
            });
            sk.add_constraint(SketchConstraint::Angle {
                id: 0,
                line_a: la,
                line_b: lb,
                angle_deg: target_deg,
            });

            let rep = sk.solve();
            assert_eq!(
                rep.status,
                SolveStatus::FullyDefined,
                "angle={target_deg}, init={init_p3:?}, rep={rep:?}"
            );
            assert!(
                rep.iterations < 15,
                "angle={target_deg}, init={init_p3:?} took {} iters (expected < 15)",
                rep.iterations
            );
            assert!(
                rep.max_residual < 1e-6,
                "angle={target_deg} residual={}",
                rep.max_residual
            );
            let got = sk.point_coords(p3).unwrap();
            assert!(
                (got[0] - expected_p3[0]).abs() < 1e-4 && (got[1] - expected_p3[1]).abs() < 1e-4,
                "angle={target_deg}, init={init_p3:?}: got={got:?}, expected={expected_p3:?}"
            );
        }
    }

    #[test]
    fn arc_preserves_equal_start_end_radius_during_solve() {
        let mut sk = Sketch2D::new();
        // Center fixed at origin; start initially at R=20, end perturbed off-radius to (0, 31)
        let pc = sk.add_point(0.0, 0.0, true);
        let ps = sk.add_point(20.0, 2.0, false);
        let pe = sk.add_point(2.0, 31.0, false);
        let _arc = sk.add_arc(pc, ps, pe, true, false);

        // Constrain start to (25, 0) and end to be vertically aligned with center (x = 0)
        // Implicit ArcEqualRadius must automatically pull end to (0, 25) so |ps-pc| == |pe-pc|!
        sk.add_constraint(SketchConstraint::Horizontal {
            id: 0,
            a: pc,
            b: ps,
        });
        sk.add_constraint(SketchConstraint::Distance {
            id: 0,
            a: pc,
            b: ps,
            value: 25.0,
        });
        sk.add_constraint(SketchConstraint::Vertical {
            id: 0,
            a: pc,
            b: pe,
        });

        let rep = sk.solve();
        assert_eq!(rep.status, SolveStatus::FullyDefined);
        assert_eq!(rep.degrees_of_freedom, 0);
        assert!(rep.max_residual < 1e-6, "res={}", rep.max_residual);

        let c = sk.point_coords(pc).unwrap();
        let s = sk.point_coords(ps).unwrap();
        let e = sk.point_coords(pe).unwrap();
        let rs = (s[0] - c[0]).hypot(s[1] - c[1]);
        let re = (e[0] - c[0]).hypot(e[1] - c[1]);
        assert!((rs - 25.0).abs() < 1e-5, "rs={rs}");
        assert!((re - 25.0).abs() < 1e-5, "re={re}");
        assert!(
            (rs - re).abs() < 1e-7,
            "arc radius drifted: rs={rs} re={re}"
        );
    }

    #[test]
    fn extract_profiles_closes_loop_joined_by_coincident_constraints() {
        // 1) Four separate line segments (8 distinct point IDs) joined by Coincident constraints
        let mut sk = Sketch2D::new();
        let a0 = sk.add_point(0.0, 0.0, true);
        let a1 = sk.add_point(50.0, 1.0, false);
        let b0 = sk.add_point(52.0, -1.0, false);
        let b1 = sk.add_point(51.0, 30.0, false);
        let c0 = sk.add_point(49.0, 32.0, false);
        let c1 = sk.add_point(-1.0, 29.0, false);
        let d0 = sk.add_point(1.0, 31.0, false);
        let d1 = sk.add_point(2.0, -2.0, false);

        sk.add_line(a0, a1, false);
        sk.add_line(b0, b1, false);
        sk.add_line(c1, c0, false); // deliberately reversed segment direction
        sk.add_line(d0, d1, false);

        sk.add_constraint(SketchConstraint::Coincident {
            id: 0,
            a: a1,
            b: b0,
        });
        sk.add_constraint(SketchConstraint::Coincident {
            id: 0,
            a: b1,
            b: c0,
        });
        sk.add_constraint(SketchConstraint::Coincident {
            id: 0,
            a: c1,
            b: d0,
        });
        sk.add_constraint(SketchConstraint::Coincident {
            id: 0,
            a: d1,
            b: a0,
        });
        sk.add_constraint(SketchConstraint::Horizontal {
            id: 0,
            a: a0,
            b: a1,
        });
        sk.add_constraint(SketchConstraint::Vertical {
            id: 0,
            a: b0,
            b: b1,
        });
        sk.add_constraint(SketchConstraint::Horizontal {
            id: 0,
            a: c1,
            b: c0,
        });
        sk.add_constraint(SketchConstraint::Vertical {
            id: 0,
            a: d0,
            b: d1,
        });
        sk.add_constraint(SketchConstraint::HorizontalDistance {
            id: 0,
            a: a0,
            b: a1,
            value: 50.0,
        });
        sk.add_constraint(SketchConstraint::VerticalDistance {
            id: 0,
            a: a0,
            b: d0,
            value: 30.0,
        });

        let rep = sk.solve();
        assert_eq!(rep.status, SolveStatus::FullyDefined);
        assert!(rep.max_residual < 1e-6, "res={}", rep.max_residual);

        let profiles = sk.extract_profiles();
        assert_eq!(
            profiles.len(),
            1,
            "coincident-joined loop must extract 1 profile"
        );
        match &profiles[0] {
            ClosedProfile2D::Polygon { points, .. } => {
                assert_eq!(points.len(), 4);
            }
            other => panic!("expected Polygon, got {other:?}"),
        }

        // 2) Geometric coincidence tolerance (<= 1e-3 mm) without explicit Coincident constraints
        let mut sk_geo = Sketch2D::new();
        let p0 = sk_geo.add_point(0.0, 0.0, false);
        let p1 = sk_geo.add_point(40.0, 0.0, false);
        let p2 = sk_geo.add_point(40.0005, 0.0, false);
        let p3 = sk_geo.add_point(40.0, 20.0, false);
        let p4 = sk_geo.add_point(40.0, 20.0004, false);
        let p5 = sk_geo.add_point(0.0, 20.0, false);
        let p6 = sk_geo.add_point(-0.0004, 20.0, false);
        let p7 = sk_geo.add_point(0.0, -0.0005, false);
        sk_geo.add_line(p0, p1, false);
        sk_geo.add_line(p2, p3, false);
        sk_geo.add_line(p4, p5, false);
        sk_geo.add_line(p6, p7, false);
        let geo_profiles = sk_geo.extract_profiles();
        assert_eq!(
            geo_profiles.len(),
            1,
            "geometrically coincident loop must close"
        );

        // 3) Mixed Line + Arc loop joined by Coincident constraints -> watertight WireLoop
        let mut sk_arc = Sketch2D::new();
        let pc = sk_arc.add_point(0.0, 0.0, true);
        let l_start = sk_arc.add_point(-10.0, 0.0, true);
        let l_end = sk_arc.add_point(10.0, 0.0, true);
        let a_start = sk_arc.add_point(10.0, 0.0, false);
        let a_end = sk_arc.add_point(-10.0, 0.0, false);
        sk_arc.add_line(l_start, l_end, false);
        sk_arc.add_arc(pc, a_start, a_end, true, false);
        sk_arc.add_constraint(SketchConstraint::Coincident {
            id: 0,
            a: l_end,
            b: a_start,
        });
        sk_arc.add_constraint(SketchConstraint::Coincident {
            id: 0,
            a: a_end,
            b: l_start,
        });
        let arc_profiles = sk_arc.extract_profiles();
        assert_eq!(arc_profiles.len(), 1);
        match &arc_profiles[0] {
            ClosedProfile2D::WireLoop { segments, .. } => {
                assert_eq!(segments.len(), 2);
                let (s0_end, s1_start) = match (&segments[0], &segments[1]) {
                    (WireSegment2D::Line { end, .. }, WireSegment2D::Arc3Pt { start, .. }) => {
                        (*end, *start)
                    }
                    _ => panic!("expected Line + Arc3Pt"),
                };
                assert_eq!(s0_end, s1_start, "wire segments must share exact endpoints");
            }
            other => panic!("expected WireLoop, got {other:?}"),
        }
    }

    #[test]
    fn connected_components_large_sketch_solves_fast() {
        let mut sk = Sketch2D::new();
        // 100 independent constrained rectangles => n = 600 variables, m = 600 equations
        for k in 0..100 {
            let ox = (k as f64) * 100.0;
            sk.add_constrained_rect(ox, 0.0, 50.0, 30.0);
        }
        for ent in &mut sk.entities {
            if let SketchEntity::Point {
                x, y, fixed: false, ..
            } = ent
            {
                *x += 4.5;
                *y -= 3.25;
            }
        }
        let t0 = std::time::Instant::now();
        let rep = sk.solve();
        let elapsed = t0.elapsed();
        assert_eq!(rep.num_variables, 600);
        assert_eq!(rep.num_equations, 600);
        assert_eq!(rep.rank, 600);
        assert_eq!(rep.degrees_of_freedom, 0);
        assert_eq!(rep.status, SolveStatus::FullyDefined);
        assert!(rep.max_residual < 1e-6, "res={}", rep.max_residual);
        assert!(
            elapsed.as_secs_f64() < 0.5,
            "connected components solver took {:?} (expected < 0.5s)",
            elapsed
        );
    }

    #[test]
    fn tangent_line_circle_smooth_convergence() {
        let mut sk = Sketch2D::new();
        let p0 = sk.add_point(0.0, 12.0, false);
        let p1 = sk.add_point(40.0, 12.0, false);
        let line = sk.add_line(p0, p1, false);
        let c = sk.add_circle(20.0, 0.0, 20.0, false);

        // Fix circle center and radius; constrain line horizontal with fixed x endpoints
        let center_id = match sk.entities.iter().find(|e| e.id() == c).unwrap() {
            SketchEntity::Circle { center, .. } => *center,
            _ => unreachable!(),
        };
        sk.set_point_fixed(center_id, true);
        sk.add_constraint(SketchConstraint::Radius {
            id: 0,
            circle: c,
            value: 20.0,
        });
        sk.add_constraint(SketchConstraint::Horizontal {
            id: 0,
            a: p0,
            b: p1,
        });
        sk.add_constraint(SketchConstraint::HorizontalDistance {
            id: 0,
            a: center_id,
            b: p0,
            value: -20.0,
        });
        sk.add_constraint(SketchConstraint::HorizontalDistance {
            id: 0,
            a: center_id,
            b: p1,
            value: 20.0,
        });
        sk.add_constraint(SketchConstraint::TangentLineCircle {
            id: 0,
            line,
            circle: c,
        });

        let rep = sk.solve();
        assert_eq!(rep.status, SolveStatus::FullyDefined);
        assert!(rep.max_residual < 1e-6, "res={}", rep.max_residual);
        let y_line = sk.point_coords(p0).unwrap()[1];
        assert!((y_line.abs() - 20.0).abs() < 1e-5, "y_line={y_line}");
    }

    #[test]
    fn rectangle_and_slot_honest_status_and_validation() {
        let mut sk = Sketch2D::new();
        let r_id = sk.add_rectangle(0.0, 0.0, 60.0, 40.0, false);
        let s_id = sk.add_slot(-10.0, 0.0, 10.0, 0.0, 8.0, false);
        let rep = sk.solve();
        assert_eq!(rep.status, SolveStatus::FullyDefined);
        assert_eq!(
            rep.entity_status.get(&r_id),
            Some(&SolveStatus::FullyDefined)
        );
        assert_eq!(
            rep.entity_status.get(&s_id),
            Some(&SolveStatus::FullyDefined)
        );

        // Corrupt rectangle width directly -> solve() must honestly report Inconsistent
        if let SketchEntity::Rectangle { width, .. } = &mut sk.entities[0] {
            *width = -5.0;
        }
        assert!(!sk.validate_inputs().is_empty());
        let rep_bad = sk.solve();
        assert_eq!(rep_bad.status, SolveStatus::Inconsistent);
        assert_eq!(
            rep_bad.entity_status.get(&r_id),
            Some(&SolveStatus::Inconsistent)
        );
        assert_eq!(
            rep_bad.entity_status.get(&s_id),
            Some(&SolveStatus::FullyDefined)
        );
        // Invalid rectangle must be excluded from profile extraction
        assert_eq!(sk.extract_profiles().len(), 1);
    }

    #[test]
    fn parameter_dimension_hooks_update_and_validate() {
        let mut sk = Sketch2D::new();
        let p0 = sk.add_point(0.0, 0.0, true);
        let p1 = sk.add_point(30.0, 0.0, false);
        sk.add_constraint(SketchConstraint::Horizontal {
            id: 0,
            a: p0,
            b: p1,
        });
        let cid_len = sk.add_constraint(SketchConstraint::HorizontalDistance {
            id: 0,
            a: p0,
            b: p1,
            value: 30.0,
        });
        let c_id = sk.add_circle(0.0, 0.0, 10.0, false);
        let r_id = sk.add_rectangle(0.0, 0.0, 40.0, 20.0, false);

        assert!(sk.set_constraint_value(cid_len, 75.0));
        assert!(!sk.set_constraint_value(cid_len, f64::NAN));
        assert!(sk.set_circle_radius(c_id, 18.5));
        assert!(!sk.set_circle_radius(c_id, -2.0));
        assert!(sk.set_rectangle_dims(r_id, 90.0, 45.0));
        assert!(!sk.set_rectangle_dims(r_id, 0.0, 45.0));

        let mut map = HashMap::new();
        map.insert(format!("c:{cid_len}"), 120.0);
        map.insert(format!("circle:{c_id}.radius"), 22.0);
        map.insert(format!("rect:{r_id}.width"), 100.0);
        map.insert(format!("rect:{r_id}.height"), 55.0);
        assert_eq!(sk.apply_named_dimensions(&map), 4);

        let _ = sk.solve();
        assert!((sk.point_coords(p1).unwrap()[0] - 120.0).abs() < 1e-6);
        match sk.entities.iter().find(|e| e.id() == c_id).unwrap() {
            SketchEntity::Circle { radius, .. } => assert!((*radius - 22.0).abs() < 1e-9),
            _ => unreachable!(),
        }
        match sk.entities.iter().find(|e| e.id() == r_id).unwrap() {
            SketchEntity::Rectangle { width, height, .. } => {
                assert!((*width - 100.0).abs() < 1e-9);
                assert!((*height - 55.0).abs() < 1e-9);
            }
            _ => unreachable!(),
        }
    }

    #[test]
    fn disjoint_components_isolate_status_and_conflicts() {
        let mut sk = Sketch2D::new();
        // Component 1: conflicting point p_bad
        let p_fix1 = sk.add_point(0.0, 0.0, true);
        let p_bad = sk.add_point(10.0, 0.0, false);
        sk.add_constraint(SketchConstraint::HorizontalDistance {
            id: 0,
            a: p_fix1,
            b: p_bad,
            value: 20.0,
        });
        sk.add_constraint(SketchConstraint::HorizontalDistance {
            id: 0,
            a: p_fix1,
            b: p_bad,
            value: 40.0,
        });
        sk.add_constraint(SketchConstraint::Horizontal {
            id: 0,
            a: p_fix1,
            b: p_bad,
        });

        // Component 2: healthy constrained point p_good (perturbed)
        let p_fix2 = sk.add_point(100.0, 0.0, true);
        let p_good = sk.add_point(112.0, 9.0, false);
        sk.add_constraint(SketchConstraint::HorizontalDistance {
            id: 0,
            a: p_fix2,
            b: p_good,
            value: 35.0,
        });
        sk.add_constraint(SketchConstraint::VerticalDistance {
            id: 0,
            a: p_fix2,
            b: p_good,
            value: 15.0,
        });

        let rep = sk.solve();
        assert_eq!(rep.status, SolveStatus::Inconsistent);
        assert_eq!(
            rep.entity_status.get(&p_bad),
            Some(&SolveStatus::Inconsistent)
        );
        assert_eq!(
            rep.entity_status.get(&p_good),
            Some(&SolveStatus::FullyDefined)
        );
        // Healthy component still solved to exact target despite sibling conflict!
        let good_xy = sk.point_coords(p_good).unwrap();
        assert!((good_xy[0] - 135.0).abs() < 1e-6);
        assert!((good_xy[1] - 15.0).abs() < 1e-6);
    }

    #[test]
    fn nan_coordinates_and_constraints_never_report_fully_defined() {
        // 1) NaN point coordinate
        let mut sk = Sketch2D::new();
        let p0 = sk.add_point(0.0, 0.0, true);
        let p1 = sk.add_point(f64::NAN, 10.0, false);
        sk.add_constraint(SketchConstraint::Distance {
            id: 0,
            a: p0,
            b: p1,
            value: 20.0,
        });
        let rep = sk.solve();
        assert_eq!(rep.status, SolveStatus::NotConverged);
        assert!(rep.max_residual > 1.0);

        // 2) NaN constraint value
        let mut sk2 = Sketch2D::new();
        let a = sk2.add_point(0.0, 0.0, true);
        let b = sk2.add_point(10.0, 0.0, false);
        sk2.add_constraint(SketchConstraint::HorizontalDistance {
            id: 0,
            a,
            b,
            value: f64::NAN,
        });
        let rep2 = sk2.solve();
        assert_eq!(rep2.status, SolveStatus::NotConverged);
        assert!(!rep2.conflicting_constraints.is_empty());
    }

    #[test]
    fn negative_radius_target_is_rejected_and_tangent_keeps_positive_radius() {
        // 1) Negative Radius constraint value must be rejected (never FullyDefined)
        let mut sk_neg = Sketch2D::new();
        let c = sk_neg.add_circle(0.0, 0.0, 10.0, false);
        if let SketchEntity::Point { fixed, .. } = &mut sk_neg.entities[0] {
            *fixed = true;
        }
        sk_neg.add_constraint(SketchConstraint::Radius {
            id: 0,
            circle: c,
            value: -15.0,
        });
        let rep_neg = sk_neg.solve();
        assert_ne!(rep_neg.status, SolveStatus::FullyDefined);
        assert!(rep_neg.max_residual >= 1.0);

        // 2) TangentLineCircle starting from small radius near line must solve to positive radius
        let mut sk_tan = Sketch2D::new();
        let p0 = sk_tan.add_point(0.0, 20.0, true);
        let p1 = sk_tan.add_point(40.0, 20.0, true);
        let line = sk_tan.add_line(p0, p1, false);
        let circ = sk_tan.add_circle(20.0, 0.0, 0.2, false);
        let center_id = match sk_tan.entities.iter().find(|e| e.id() == circ).unwrap() {
            SketchEntity::Circle { center, .. } => *center,
            _ => unreachable!(),
        };
        sk_tan.set_point_fixed(center_id, true);
        sk_tan.add_constraint(SketchConstraint::TangentLineCircle {
            id: 0,
            line,
            circle: circ,
        });
        let rep_tan = sk_tan.solve();
        assert_eq!(rep_tan.status, SolveStatus::FullyDefined);
        assert!(rep_tan.max_residual < 1e-6, "res={}", rep_tan.max_residual);
        let solved_r = match sk_tan.entities.iter().find(|e| e.id() == circ).unwrap() {
            SketchEntity::Circle { radius, .. } => *radius,
            _ => unreachable!(),
        };
        assert!((solved_r - 20.0).abs() < 1e-4, "solved_r={solved_r}");
    }

    #[test]
    fn sketch_xpert_repairs_overdefined_sketch_to_fully_defined() {
        // 1) Single redundant constraint on a constrained point (Horizontal + VerticalDistance(0))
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

        let before = sk.solve();
        assert_eq!(before.status, SolveStatus::OverDefined);

        let suggestions = sk.suggest_repairs(5);
        assert!(!suggestions.is_empty(), "expected repair suggestions");
        assert_eq!(suggestions[0].resulting_status, SolveStatus::FullyDefined);
        assert_eq!(suggestions[0].resulting_dof, 0);
        assert!(suggestions[0].resulting_max_residual < 1e-6);
        assert_eq!(suggestions[0].remove_constraint_ids.len(), 1);
        assert!(!suggestions[0].reason_de.is_empty());
        assert!(
            suggestions
                .iter()
                .any(|s| s.remove_constraint_ids == vec![red_id]),
            "expected redundant constraint #{red_id} in suggestions: {suggestions:?}"
        );

        let applied = sk.auto_repair().expect("auto_repair must succeed");
        assert_eq!(applied.resulting_status, SolveStatus::FullyDefined);
        assert_eq!(applied.resulting_dof, 0);
        assert!(applied.resulting_max_residual < 1e-6);

        let after = sk.solve();
        assert_eq!(after.status, SolveStatus::FullyDefined);
        assert_eq!(after.degrees_of_freedom, 0);
        assert!(after.max_residual < 1e-6);

        // Already FullyDefined -> suggest_repairs & auto_repair must be no-ops
        assert!(sk.suggest_repairs(5).is_empty());
        assert!(sk.auto_repair().is_none());

        // 2) Multi-redundancy sketch (2 extra redundant constraints on a constrained rectangle)
        let mut sk_multi = Sketch2D::new();
        let rect_lines = sk_multi.add_constrained_rect(0.0, 0.0, 60.0, 40.0);
        let (_p0, p1) = sk_multi.line_endpoints(rect_lines[0]).unwrap();
        let (p2, p3) = sk_multi.line_endpoints(rect_lines[2]).unwrap();
        sk_multi.add_constraint(SketchConstraint::HorizontalDistance {
            id: 0,
            a: p3,
            b: p2,
            value: 60.0,
        });
        sk_multi.add_constraint(SketchConstraint::VerticalDistance {
            id: 0,
            a: p1,
            b: p2,
            value: 40.0,
        });
        assert_eq!(sk_multi.solve().status, SolveStatus::OverDefined);

        let applied_multi = sk_multi
            .auto_repair()
            .expect("multi-redundancy auto_repair must succeed");
        assert_eq!(applied_multi.resulting_status, SolveStatus::FullyDefined);
        assert_eq!(applied_multi.remove_constraint_ids.len(), 2);
        assert_eq!(sk_multi.solve().status, SolveStatus::FullyDefined);
    }

    #[test]
    fn sketch_xpert_repairs_conflicting_dimensions_to_consistent_sketch() {
        // 1) Single conflict: Distance(50) vs HorizontalDistance(80) + VerticalDistance(0)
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

        let before = sk.solve();
        assert_eq!(before.status, SolveStatus::Inconsistent);

        let suggestions = sk.suggest_repairs(5);
        assert!(
            !suggestions.is_empty(),
            "expected conflict repair suggestions"
        );
        // Ranking must put FullyDefined ahead of UnderDefined
        assert_eq!(suggestions[0].resulting_status, SolveStatus::FullyDefined);
        assert!(suggestions[0].resulting_max_residual < 1e-6);
        assert!(!suggestions[0].reason_de.is_empty());

        let applied = sk.auto_repair().expect("auto_repair must resolve conflict");
        assert!(matches!(
            applied.resulting_status,
            SolveStatus::FullyDefined | SolveStatus::UnderDefined
        ));
        assert!(applied.resulting_max_residual < 1e-6);

        let after = sk.solve();
        assert_eq!(after.status, SolveStatus::FullyDefined);
        assert!(after.max_residual < 1e-6, "res={}", after.max_residual);
        assert!(after.conflicting_constraints.is_empty());

        // 2) Multi-conflict sketch (3 mutually contradicting horizontal distances)
        let mut sk_multi = Sketch2D::new();
        let a = sk_multi.add_point(0.0, 0.0, true);
        let b = sk_multi.add_point(25.0, 0.0, false);
        sk_multi.add_constraint(SketchConstraint::Horizontal { id: 0, a, b });
        sk_multi.add_constraint(SketchConstraint::HorizontalDistance {
            id: 0,
            a,
            b,
            value: 30.0,
        });
        sk_multi.add_constraint(SketchConstraint::HorizontalDistance {
            id: 0,
            a,
            b,
            value: 50.0,
        });
        sk_multi.add_constraint(SketchConstraint::HorizontalDistance {
            id: 0,
            a,
            b,
            value: 80.0,
        });
        assert_eq!(sk_multi.solve().status, SolveStatus::Inconsistent);

        let applied_multi = sk_multi
            .auto_repair()
            .expect("multi-conflict auto_repair must succeed");
        assert_eq!(applied_multi.resulting_status, SolveStatus::FullyDefined);
        assert_eq!(applied_multi.remove_constraint_ids.len(), 2);
        let after_multi = sk_multi.solve();
        assert_eq!(after_multi.status, SolveStatus::FullyDefined);
        assert!(after_multi.max_residual < 1e-6);
    }

    #[test]
    fn add_projected_entities_merges_endpoints_and_extracts_closed_loops() {
        let mut sk = Sketch2D::new();

        // Projected 50x30 rectangle with <= 5e-4 mm endpoint drift + degenerate/NaN noise
        // + a projected Circle + a projected mixed Line+Arc3Pt closed D-profile
        let curves = vec![
            ProjectedInput2D::Line {
                start: [0.0, 0.0],
                end: [50.0, 0.0],
            },
            ProjectedInput2D::Line {
                start: [50.0004, -0.0003],
                end: [50.0, 30.0],
            },
            ProjectedInput2D::Line {
                start: [49.9996, 30.0002],
                end: [0.0, 30.0],
            },
            ProjectedInput2D::Line {
                start: [0.0003, 29.9997],
                end: [-0.0004, 0.0003],
            },
            // Degenerate tiny segment (< 1e-3 mm) -> must be skipped
            ProjectedInput2D::Line {
                start: [10.0, 10.0],
                end: [10.0004, 10.0003],
            },
            // Non-finite curve -> must be skipped
            ProjectedInput2D::Line {
                start: [f64::NAN, 0.0],
                end: [10.0, 0.0],
            },
            // Invalid circle -> must be skipped
            ProjectedInput2D::Circle {
                cx: 0.0,
                cy: 0.0,
                radius: f64::INFINITY,
            },
            // Valid projected circle
            ProjectedInput2D::Circle {
                cx: 25.0,
                cy: 15.0,
                radius: 6.0,
            },
            // Mixed Line + Arc3Pt closed semicircle at x in [80..100], with slight endpoint drift
            ProjectedInput2D::Line {
                start: [80.0, 0.0],
                end: [100.0, 0.0],
            },
            ProjectedInput2D::Arc3Pt {
                start: [100.0003, 0.0002],
                mid: [90.0, 10.0],
                end: [79.9997, -0.0002],
            },
        ];

        let added = sk.add_projected_entities(&curves, false, true);
        // Expect 4 rect lines + 1 circle + 1 line + 1 arc = 7 valid entities
        assert_eq!(added.len(), 7, "added={added:?}");
        assert!(
            sk.validate_inputs().is_empty(),
            "validation errors: {:?}",
            sk.validate_inputs()
        );

        // Verify the 4 rect lines share exactly 4 merged vertex points (not 8)
        let mut rect_pts: HashSet<EntityId> = HashSet::new();
        for &lid in &added[0..4] {
            let (s, e) = sk.line_endpoints(lid).expect("projected line");
            rect_pts.insert(s);
            rect_pts.insert(e);
        }
        assert_eq!(
            rect_pts.len(),
            4,
            "projected rectangle corners must merge to 4 points"
        );

        // Verify all projected points are fixed when fix_points = true
        for ent in &sk.entities {
            if let SketchEntity::Point { fixed, .. } = *ent {
                assert!(fixed, "projected points must be fixed when fix_points=true");
            }
        }

        // Verify the mixed Line+Arc3Pt endpoints also merged to identical Point IDs
        let (d_line_s, d_line_e) = sk.line_endpoints(added[5]).expect("D-profile line");
        let (d_arc_s, d_arc_e) = sk
            .entities
            .iter()
            .find_map(|e| match *e {
                SketchEntity::Arc { id, start, end, .. } if id == added[6] => Some((start, end)),
                _ => None,
            })
            .expect("D-profile arc");
        assert_eq!(d_line_e, d_arc_s);
        assert_eq!(d_arc_e, d_line_s);

        // Solve must remain clean (no spurious ArcEqualRadius error despite merged endpoints)
        let rep = sk.solve();
        assert!(
            matches!(
                rep.status,
                SolveStatus::FullyDefined | SolveStatus::UnderDefined
            ),
            "unexpected status after projection: {rep:?}"
        );
        assert!(rep.max_residual < 1e-6, "res={}", rep.max_residual);

        // Watertight profile extraction: 1 Polygon + 1 Circle + 1 WireLoop = 3 profiles
        let profiles = sk.extract_profiles();
        assert_eq!(profiles.len(), 3, "profiles={profiles:?}");
        assert!(profiles
            .iter()
            .any(|p| matches!(p, ClosedProfile2D::Polygon { points, .. } if points.len() == 4)));
        assert!(profiles.iter().any(
            |p| matches!(p, ClosedProfile2D::Circle { radius, .. } if (*radius - 6.0).abs() < 1e-6)
        ));
        assert!(profiles.iter().any(
            |p| matches!(p, ClosedProfile2D::WireLoop { segments, .. } if segments.len() == 2)
        ));

        // Construction + unfixed mode excludes curves from solid profiles and leaves points free
        let mut sk_const = Sketch2D::new();
        let added_c = sk_const.add_projected_entities(&curves[0..4], true, false);
        assert_eq!(added_c.len(), 4);
        assert_eq!(sk_const.extract_profiles().len(), 0);
        for ent in &sk_const.entities {
            if let SketchEntity::Point { fixed, .. } = *ent {
                assert!(
                    !fixed,
                    "projected points must stay unfixed when fix_points=false"
                );
            }
        }
    }

    #[test]
    fn concentric_constraint_supports_arcs_in_validation_solver_and_auto_constrain() {
        let mut sk = Sketch2D::new();
        let circle = sk.add_circle(10.0, 20.0, 15.0, false);
        let circle_center = match sk.entities.iter().find(|e| e.id() == circle).unwrap() {
            SketchEntity::Circle { center, .. } => *center,
            _ => unreachable!(),
        };
        sk.set_point_fixed(circle_center, true);

        let arc = sk
            .add_arc_3pt(11.0, 28.0, 19.0, 20.0, 11.0, 12.0, false)
            .expect("arc_3pt");
        let arc_center = match sk.entities.iter().find(|e| e.id() == arc).unwrap() {
            SketchEntity::Arc { center, .. } => *center,
            _ => unreachable!(),
        };

        sk.add_constraint(SketchConstraint::Concentric {
            id: 0,
            circle_a: circle,
            circle_b: arc,
        });

        let errs = sk.validate_inputs();
        assert!(
            errs.is_empty(),
            "Concentric(Circle, Arc) must pass validate_inputs, got: {errs:?}"
        );

        let rep = sk.solve();
        assert!(
            rep.max_residual < 1e-6,
            "Concentric(Circle, Arc) must converge, res={}",
            rep.max_residual
        );
        let cc = sk.point_coords(circle_center).unwrap();
        let ac = sk.point_coords(arc_center).unwrap();
        assert!(
            ((cc[0] - ac[0]).hypot(cc[1] - ac[1])) < 1e-5,
            "Arc center {ac:?} must match circle center {cc:?}"
        );

        // Verify infer_relations infers Concentric between an Arc and a Circle
        let mut sk2 = Sketch2D::new();
        let c2 = sk2.add_circle(0.0, 0.0, 20.0, false);
        let a2 = sk2
            .add_arc_3pt(10.1, 0.0, 0.1, 10.0, -9.9, 0.0, false)
            .expect("arc2");
        let added = sk2.infer_relations(1.0, 5.0);
        assert!(
            added >= 1,
            "expected infer_relations to add Concentric for arc"
        );
        assert!(
            sk2.constraints.iter().any(|c| matches!(
                *c,
                SketchConstraint::Concentric { circle_a, circle_b, .. }
                    if (circle_a == c2 && circle_b == a2) || (circle_a == a2 && circle_b == c2)
            )),
            "expected Concentric constraint between circle and arc"
        );
    }

    #[test]
    fn tangent_line_circle_center_on_line_has_finite_derivatives_and_converges() {
        let mut sk = Sketch2D::new();
        let p0 = sk.add_point(0.0, 0.0, true);
        let p1 = sk.add_point(40.0, 0.0, true);
        let line = sk.add_line(p0, p1, false);
        // Start with circle center lying directly on the line (signed_dist == 0)
        let circ = sk.add_circle(20.0, 0.0, 15.0, false);
        let center_id = match sk.entities.iter().find(|e| e.id() == circ).unwrap() {
            SketchEntity::Circle { center, .. } => *center,
            _ => unreachable!(),
        };
        sk.add_constraint(SketchConstraint::HorizontalDistance {
            id: 0,
            a: p0,
            b: center_id,
            value: 20.0,
        });
        sk.add_constraint(SketchConstraint::Radius {
            id: 0,
            circle: circ,
            value: 15.0,
        });
        sk.add_constraint(SketchConstraint::TangentLineCircle {
            id: 0,
            line,
            circle: circ,
        });

        // Verify exact Jacobian at signed_dist == 0 has zero NaN/Inf (no 0/0)
        let sys = sk.build_system();
        let rows = sys.jacobian_sparse(&sys.x0);
        for row in &rows {
            for &(_, v) in row {
                assert!(
                    v.is_finite(),
                    "non-finite Jacobian entry at signed_dist=0: {v}"
                );
            }
        }

        let rep = sk.solve();
        assert_eq!(rep.status, SolveStatus::FullyDefined);
        assert!(rep.max_residual < 1e-6, "res={}", rep.max_residual);
        let c_pos = sk.point_coords(center_id).unwrap();
        assert!(
            (c_pos[1].abs() - 15.0).abs() < 1e-5,
            "expected |cy| == 15.0, got {:?}",
            c_pos
        );
    }

    #[test]
    fn update_dimension_value_validates_finite_and_positive_constraints() {
        let mut sk = Sketch2D::new();
        let p0 = sk.add_point(0.0, 0.0, true);
        let p1 = sk.add_point(10.0, 5.0, false);
        let p2 = sk.add_point(20.0, 0.0, false);
        let l1 = sk.add_line(p0, p1, false);
        let l2 = sk.add_line(p0, p2, false);
        let circ = sk.add_circle(30.0, 0.0, 8.0, false);

        let dist_id = sk.add_constraint(SketchConstraint::Distance {
            id: 0,
            a: p0,
            b: p1,
            value: 12.0,
        });
        let rad_id = sk.add_constraint(SketchConstraint::Radius {
            id: 0,
            circle: circ,
            value: 8.0,
        });
        let hdist_id = sk.add_constraint(SketchConstraint::HorizontalDistance {
            id: 0,
            a: p0,
            b: p2,
            value: 20.0,
        });
        let ang_id = sk.add_constraint(SketchConstraint::Angle {
            id: 0,
            line_a: l1,
            line_b: l2,
            angle_deg: 30.0,
        });

        for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY, 0.0, -5.0] {
            assert!(!sk.update_dimension_value(dist_id, bad));
            assert!(!sk.update_dimension_value(rad_id, bad));
        }
        assert!(sk.update_dimension_value(dist_id, 25.0));
        assert!(sk.update_dimension_value(rad_id, 12.5));

        for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            assert!(!sk.update_dimension_value(hdist_id, bad));
            assert!(!sk.update_dimension_value(ang_id, bad));
        }
        assert!(sk.update_dimension_value(hdist_id, -15.0));
        assert!(sk.update_dimension_value(hdist_id, 0.0));
        assert!(!sk.update_dimension_value(ang_id, 400.0));
        assert!(sk.update_dimension_value(ang_id, 45.0));
    }

    #[test]
    fn wave4_strict_total_angle_ordering_and_planar_face_loops() {
        // 1) Verify quantize_angle_bucket forms a strict total order on NaN, Inf, ±PI, ±0, 2*PI-eps
        let mut angles = vec![
            f64::NAN,
            f64::INFINITY,
            f64::NEG_INFINITY,
            -std::f64::consts::PI,
            std::f64::consts::PI,
            -std::f64::consts::PI + 1e-12,
            std::f64::consts::PI - 1e-12,
            -0.0,
            0.0,
            1e-12,
            std::f64::consts::TAU - 1e-12,
            std::f64::consts::FRAC_PI_2,
            -std::f64::consts::FRAC_PI_2,
        ];
        angles.sort_by(|&a, &b| {
            let (ba, ka) = quantize_angle_bucket(a);
            let (bb, kb) = quantize_angle_bucket(b);
            ba.cmp(&bb).then_with(|| ka.total_cmp(&kb))
        });
        // Non-finite angles sort deterministically to the end (u64::MAX bucket)
        assert!(!angles[angles.len() - 1].is_finite());
        // -PI and +PI map to the same quantized PI bucket (halfway around the circle)
        assert_eq!(
            quantize_angle_bucket(-std::f64::consts::PI).0,
            quantize_angle_bucket(std::f64::consts::PI).0
        );
        // 2*PI - 1e-12 wraps cleanly into bucket 0 just before 0.0
        let (b_wrap, k_wrap) = quantize_angle_bucket(std::f64::consts::TAU - 1e-12);
        let (b_zero, k_zero) = quantize_angle_bucket(0.0);
        assert_eq!(b_wrap, 0);
        assert_eq!(b_zero, 0);
        assert!(k_wrap < k_zero);

        // 2) Divided rectangle with horizontal edges right along ±PI / 0 and shared interior edge
        let mut sk = Sketch2D::new();
        let p0 = sk.add_point(0.0, 0.0, true);
        let p1 = sk.add_point(20.0, 0.0, true);
        let p2 = sk.add_point(40.0, 0.0, true);
        let p3 = sk.add_point(40.0, 15.0, true);
        let p4 = sk.add_point(20.0, 15.0, true);
        let p5 = sk.add_point(0.0, 15.0, true);
        // Also attach a dangling tail at p2 to verify degree-1 peeling
        let p_tail = sk.add_point(55.0, 0.0, false);
        sk.add_line(p0, p1, false);
        sk.add_line(p1, p2, false);
        sk.add_line(p2, p3, false);
        sk.add_line(p3, p4, false);
        sk.add_line(p4, p5, false);
        sk.add_line(p5, p0, false);
        sk.add_line(p1, p4, false); // shared interior divider
        sk.add_line(p2, p_tail, false); // dangling tail

        let profiles = sk.extract_profiles();
        assert_eq!(
            profiles.len(),
            2,
            "divided rectangle must yield 2 minimal interior faces, got {profiles:?}"
        );
        for prof in &profiles {
            match prof {
                ClosedProfile2D::Polygon { points, .. } => assert_eq!(points.len(), 4),
                other => panic!("expected Polygon face, got {other:?}"),
            }
        }
    }

    #[test]
    fn wave4_fillet_and_chamfer_reject_collinear_and_zero_degree_lines() {
        // 180-degree collinear segments sharing p1
        let mut sk_col = Sketch2D::new();
        let p0 = sk_col.add_point(0.0, 0.0, true);
        let p1 = sk_col.add_point(20.0, 0.0, true);
        let p2 = sk_col.add_point(40.0, 0.0, true);
        let la = sk_col.add_line(p0, p1, false);
        let lb = sk_col.add_line(p1, p2, false);
        let before_count = sk_col.entities.len();
        assert!(sk_col.try_fillet_corner(la, lb, 3.0).is_err());
        assert!(sk_col.fillet_corner(la, lb, 3.0).is_none());
        assert!(sk_col.try_chamfer_corner(la, lb, 3.0).is_err());
        assert!(sk_col.chamfer_corner(la, lb, 3.0).is_none());
        assert_eq!(
            sk_col.entities.len(),
            before_count,
            "rejected collinear fillet/chamfer must not mutate sketch"
        );

        // 0-degree overlapping segments sharing p0
        let mut sk_zero = Sketch2D::new();
        let q0 = sk_zero.add_point(0.0, 0.0, true);
        let q1 = sk_zero.add_point(30.0, 0.0, true);
        let q2 = sk_zero.add_point(50.0, 0.0, true);
        let qa = sk_zero.add_line(q0, q1, false);
        let qb = sk_zero.add_line(q0, q2, false);
        assert!(sk_zero.try_fillet_corner(qa, qb, 2.0).is_err());
        assert!(sk_zero.try_chamfer_corner(qa, qb, 2.0).is_err());
        assert!(sk_zero.fillet_corner(qa, qa, 2.0).is_none());
        assert!(sk_zero.chamfer_corner(qa, qb, f64::NAN).is_none());
    }

    #[test]
    fn wave4_mirror_all_preserves_axisymmetric_and_half_circle_arcs() {
        // 1) Axisymmetric upper semicircle across Y-axis must not duplicate or invert
        let mut sk_sym = Sketch2D::new();
        let c = sk_sym.add_point(0.0, 0.0, true);
        let s = sk_sym.add_point(10.0, 0.0, true);
        let e = sk_sym.add_point(-10.0, 0.0, true);
        sk_sym.add_arc(c, s, e, true, false);
        assert_eq!(
            sk_sym.mirror_all(true),
            0,
            "axisymmetric arc across Y-axis must be preserved without duplication"
        );

        // 2) Right half-circle with endpoints ON Y-axis must mirror into left half-circle
        //    (midpoint (-10, 0)), forming a closed circular WireLoop
        let mut sk_half = Sketch2D::new();
        let hc = sk_half.add_point(0.0, 0.0, true);
        let hs = sk_half.add_point(0.0, -10.0, true);
        let he = sk_half.add_point(0.0, 10.0, true);
        sk_half.add_arc(hc, hs, he, true, false);
        assert_eq!(sk_half.mirror_all(true), 1);

        let arcs: Vec<(EntityId, EntityId, EntityId, bool)> = sk_half
            .entities
            .iter()
            .filter_map(|ent| match *ent {
                SketchEntity::Arc {
                    center,
                    start,
                    end,
                    ccw,
                    ..
                } => Some((center, start, end, ccw)),
                _ => None,
            })
            .collect();
        assert_eq!(arcs.len(), 2);
        let (mc, ms, me, mccw) = arcs[1];
        let mid = arc_midpoint(
            sk_half.point_coords(mc).unwrap(),
            sk_half.point_coords(ms).unwrap(),
            sk_half.point_coords(me).unwrap(),
            mccw,
        );
        assert!(
            (mid[0] - (-10.0)).abs() < 1e-6 && mid[1].abs() < 1e-6,
            "mirrored half-circle midpoint should be (-10, 0), got {mid:?}"
        );
        let profiles = sk_half.extract_profiles();
        assert_eq!(
            profiles.len(),
            1,
            "two mirrored half-circles must form 1 closed circular WireLoop, got {profiles:?}"
        );
        assert!(matches!(
            &profiles[0],
            ClosedProfile2D::WireLoop { segments, .. } if segments.len() == 2
        ));
    }

    #[test]
    fn wave4_circumcircle_large_coordinates_no_cancellation() {
        // R = 5 mm arc centered at (100_000, -100_000)
        let cx0 = 100_000.0;
        let cy0 = -100_000.0;
        let r0 = 5.0;
        let p1 = [cx0 + r0, cy0];
        let pm = [cx0, cy0 + r0];
        let p2 = [cx0 - r0, cy0];

        let mut sk = Sketch2D::new();
        let aid = sk
            .add_arc_3pt(p1[0], p1[1], pm[0], pm[1], p2[0], p2[1], false)
            .expect("large-coord add_arc_3pt must succeed");
        let center = sk
            .entities
            .iter()
            .find_map(|e| match *e {
                SketchEntity::Arc { id, center, .. } if id == aid => sk.point_coords(center),
                _ => None,
            })
            .expect("arc center");
        assert!(
            (center[0] - cx0).abs() < 1e-9 && (center[1] - cy0).abs() < 1e-9,
            "add_arc_3pt circumcenter drifted: {center:?}"
        );

        let mut sk_proj = Sketch2D::new();
        let added = sk_proj.add_projected_entities(
            &[ProjectedInput2D::Arc3Pt {
                start: p1,
                mid: pm,
                end: p2,
            }],
            false,
            true,
        );
        assert_eq!(added.len(), 1);
        let proj_center = sk_proj
            .entities
            .iter()
            .find_map(|e| match *e {
                SketchEntity::Arc { id, center, .. } if id == added[0] => {
                    sk_proj.point_coords(center)
                }
                _ => None,
            })
            .expect("projected arc center");
        assert!(
            (proj_center[0] - cx0).abs() < 1e-9 && (proj_center[1] - cy0).abs() < 1e-9,
            "projected arc circumcenter drifted: {proj_center:?}"
        );
    }

    #[test]
    fn wave4_solver_writeback_respects_max_sketch_dim_bounds() {
        // Two nearly-parallel lines constrained to meet via Coincident at an intersection
        // far beyond MAX_SKETCH_DIM_MM (> 1e6 mm) must never write out-of-bounds coords.
        let mut sk = Sketch2D::new();
        let p0 = sk.add_point(0.0, 0.0, true);
        let p1 = sk.add_point(100.0, 0.0, true);
        let p2 = sk.add_point(0.0, 10.0, true);
        let p3 = sk.add_point(100.0, 10.0 - 1e-8, true);
        let q = sk.add_point(50.0, 5.0, false);
        let l1 = sk.add_line(p0, p1, false);
        let l2 = sk.add_line(p2, p3, false);
        let lq1 = sk.add_line(p0, q, false);
        let lq2 = sk.add_line(p2, q, false);
        sk.add_constraint(SketchConstraint::Parallel {
            id: 0,
            line_a: l1,
            line_b: lq1,
        });
        sk.add_constraint(SketchConstraint::Parallel {
            id: 0,
            line_a: l2,
            line_b: lq2,
        });

        let _rep = sk.solve();
        let q_xy = sk.point_coords(q).expect("point q");
        assert!(
            is_valid_xy(q_xy),
            "solver writeback must stay finite and <= MAX_SKETCH_DIM_MM, got {q_xy:?}"
        );
        assert!(
            sk.validate_inputs().is_empty(),
            "sketch must remain valid after bounded solve: {:?}",
            sk.validate_inputs()
        );
    }

    #[test]
    fn wave4_infer_relations_baseline_delta_and_pattern_guards() {
        // 1) Baseline delta: existing unrelated OverDefined component must not block
        //    inferring valid relations on another healthy component
        let mut sk = Sketch2D::new();
        let f0 = sk.add_point(0.0, 0.0, true);
        let f1 = sk.add_point(10.0, 0.0, true);
        sk.add_line(f0, f1, false);
        // Redundant constraint on already-fixed points -> OverDefined baseline
        sk.add_constraint(SketchConstraint::Horizontal {
            id: 0,
            a: f0,
            b: f1,
        });
        // Independent healthy nearly-horizontal line
        let h0 = sk.add_point(50.0, 20.0, true);
        let h1 = sk.add_point(90.0, 20.2, false);
        sk.add_line(h0, h1, false);

        assert_eq!(sk.infer_relations(-1.0, 3.0), 0);
        assert_eq!(sk.infer_relations(1.0, 45.0), 0);
        assert_eq!(sk.infer_relations(f64::NAN, 3.0), 0);
        let inferred = sk.infer_relations(1.0, 3.0);
        assert_eq!(
            inferred, 1,
            "baseline delta must allow inferring healthy Horizontal despite unrelated OverDefined"
        );

        // 2) Linear pattern guards: zero count, zero spacing on active axis, NaN, out-of-bounds
        let mut sk_lin = Sketch2D::new();
        sk_lin.add_circle(0.0, 0.0, 5.0, false);
        let orig_len = sk_lin.entities.len();
        assert_eq!(sk_lin.linear_pattern_all(0, 10.0, 2, 10.0), 0);
        assert_eq!(sk_lin.linear_pattern_all(3, 0.0, 1, 0.0), 0);
        assert_eq!(sk_lin.linear_pattern_all(1, 0.0, 3, 0.0), 0);
        assert_eq!(sk_lin.linear_pattern_all(2, f64::NAN, 1, 0.0), 0);
        assert_eq!(
            sk_lin.linear_pattern_all(3, MAX_SKETCH_DIM_MM * 0.75, 1, 0.0),
            0
        );
        assert_eq!(
            sk_lin.entities.len(),
            orig_len,
            "rejected linear patterns must not mutate sketch"
        );
        // Active X with inactive Y (count_y == 1, spacing_y == 0.0) IS valid
        assert_eq!(sk_lin.linear_pattern_all(3, 20.0, 1, 0.0), 2);

        // 3) Circular pattern guards: count <= 1, zero angle, NaN, > 360 deg, invalid center
        let mut sk_circ = Sketch2D::new();
        sk_circ.add_circle(25.0, 0.0, 4.0, false);
        let orig_c_len = sk_circ.entities.len();
        assert_eq!(sk_circ.circular_pattern_all(0.0, 0.0, 1, 360.0), 0);
        assert_eq!(sk_circ.circular_pattern_all(0.0, 0.0, 4, 0.0), 0);
        assert_eq!(sk_circ.circular_pattern_all(0.0, 0.0, 4, f64::NAN), 0);
        assert_eq!(sk_circ.circular_pattern_all(0.0, 0.0, 4, 720.0), 0);
        assert_eq!(
            sk_circ.circular_pattern_all(f64::INFINITY, 0.0, 4, 360.0),
            0
        );
        assert_eq!(
            sk_circ.entities.len(),
            orig_c_len,
            "rejected circular patterns must not mutate sketch"
        );
        assert_eq!(sk_circ.circular_pattern_all(0.0, 0.0, 4, 360.0), 3);
    }

    #[test]
    fn v481_arc_equal_radius_converges_accurately_at_large_radius() {
        let mut sk = Sketch2D::new();
        let c = sk.add_point(0.0, 0.0, true);
        let s = sk.add_point(500.0, 0.0, true);
        // Perturbed end point at radius 499.5 mm along +Y (500 mm large-radius arc)
        let e = sk.add_point(0.0, 499.5, false);
        sk.add_arc(c, s, e, true, false);
        // Lock end.x == center.x so only end.y moves under implicit ArcEqualRadius
        sk.add_constraint(SketchConstraint::Vertical { id: 0, a: c, b: e });

        let rep = sk.solve();
        assert_eq!(
            rep.status,
            SolveStatus::FullyDefined,
            "large-radius 500 mm arc must converge to FullyDefined, got {rep:?}"
        );
        assert!(
            rep.max_residual < 1e-6,
            "max_residual must be < 1e-6 mm, got {}",
            rep.max_residual
        );
        let pc = sk.point_coords(c).unwrap();
        let ps = sk.point_coords(s).unwrap();
        let pe = sk.point_coords(e).unwrap();
        let r1 = (ps[0] - pc[0]).hypot(ps[1] - pc[1]);
        let r2 = (pe[0] - pc[0]).hypot(pe[1] - pc[1]);
        assert!(
            (r1 - r2).abs() < 1e-6 && (r2 - 500.0).abs() < 1e-6,
            "500 mm arc radii must match accurately: r1={r1}, r2={r2}"
        );
    }

    #[test]
    fn v481_linear_and_circular_pattern_preserve_arc_slot_rectangle_without_orphan_points() {
        let count_orphaned_points = |sk: &Sketch2D| -> usize {
            let mut referenced: HashSet<EntityId> = HashSet::new();
            for e in &sk.entities {
                match *e {
                    SketchEntity::Line { start, end, .. } => {
                        referenced.insert(start);
                        referenced.insert(end);
                    }
                    SketchEntity::Circle { center, .. } => {
                        referenced.insert(center);
                    }
                    SketchEntity::Arc {
                        center, start, end, ..
                    } => {
                        referenced.insert(center);
                        referenced.insert(start);
                        referenced.insert(end);
                    }
                    _ => {}
                }
            }
            sk.entities
                .iter()
                .filter(|e| matches!(e, SketchEntity::Point { id, .. } if !referenced.contains(id)))
                .count()
        };

        let make_mixed_sketch = || -> Sketch2D {
            let mut sk = Sketch2D::new();
            sk.add_circle(10.0, 0.0, 3.0, false);
            sk.add_rectangle(25.0, 0.0, 8.0, 4.0, false);
            sk.add_slot(40.0, -3.0, 40.0, 3.0, 3.0, false);
            let p0 = sk.add_point(55.0, 0.0, false);
            let p1 = sk.add_point(60.0, 5.0, false);
            sk.add_line(p0, p1, false);
            let ac = sk.add_point(70.0, 0.0, false);
            let as_ = sk.add_point(75.0, 0.0, false);
            let ae = sk.add_point(70.0, 5.0, false);
            sk.add_arc(ac, as_, ae, true, false);
            // Construction centerline must NOT be patterned or leak orphan endpoints
            sk.add_centerline(0.0, -10.0, 0.0, 10.0);
            sk
        };

        // 1) Linear pattern (3x1)
        let mut sk_lin = make_mixed_sketch();
        assert_eq!(count_orphaned_points(&sk_lin), 0);
        let added_lin = sk_lin.linear_pattern_all(3, 100.0, 1, 0.0);
        assert_eq!(added_lin, 10, "5 non-construction entities x 2 copies = 10");
        assert_eq!(
            sk_lin
                .entities
                .iter()
                .filter(|e| matches!(e, SketchEntity::Circle { .. }))
                .count(),
            3
        );
        assert_eq!(
            sk_lin
                .entities
                .iter()
                .filter(|e| matches!(e, SketchEntity::Rectangle { .. }))
                .count(),
            3
        );
        assert_eq!(
            sk_lin
                .entities
                .iter()
                .filter(|e| matches!(e, SketchEntity::Slot { .. }))
                .count(),
            3
        );
        assert_eq!(
            sk_lin
                .entities
                .iter()
                .filter(|e| matches!(e, SketchEntity::Arc { .. }))
                .count(),
            3
        );
        assert_eq!(
            count_orphaned_points(&sk_lin),
            0,
            "linear_pattern_all must not leak orphaned center or construction points"
        );

        // 2) Circular pattern (4x around origin at 90-deg steps)
        let mut sk_circ = make_mixed_sketch();
        let added_circ = sk_circ.circular_pattern_all(0.0, 0.0, 4, 360.0);
        assert_eq!(
            added_circ, 15,
            "5 non-construction entities x 3 copies = 15"
        );
        assert_eq!(
            sk_circ
                .entities
                .iter()
                .filter(|e| matches!(e, SketchEntity::Circle { .. }))
                .count(),
            4
        );
        assert_eq!(
            sk_circ
                .entities
                .iter()
                .filter(|e| matches!(e, SketchEntity::Rectangle { .. }))
                .count(),
            4
        );
        assert_eq!(
            sk_circ
                .entities
                .iter()
                .filter(|e| matches!(e, SketchEntity::Slot { .. }))
                .count(),
            4
        );
        assert_eq!(
            sk_circ
                .entities
                .iter()
                .filter(|e| matches!(e, SketchEntity::Arc { .. }))
                .count(),
            4
        );
        assert_eq!(
            count_orphaned_points(&sk_circ),
            0,
            "circular_pattern_all must not leak orphaned center or construction points"
        );

        // 3) Arbitrary-angle circular pattern of a Rectangle (6x at 60 deg) yields 6 closed profiles
        let mut sk_rect = Sketch2D::new();
        sk_rect.add_rectangle(30.0, 0.0, 10.0, 4.0, false);
        assert_eq!(sk_rect.circular_pattern_all(0.0, 0.0, 6, 360.0), 5);
        assert_eq!(count_orphaned_points(&sk_rect), 0);
        let profiles = sk_rect.extract_profiles();
        assert_eq!(
            profiles.len(),
            6,
            "6x rotated rectangles must extract 6 exact closed profiles"
        );
    }

    #[test]
    fn v481_finite_input_guards_in_offset_move_and_trim() {
        let mut sk = Sketch2D::new();
        let cid = sk.add_circle(10.0, 20.0, 5.0, false);
        let p0 = sk.add_point(0.0, 0.0, false);
        let p1 = sk.add_point(50.0, 0.0, false);
        let lid = sk.add_line(p0, p1, false);
        let before_count = sk.entities.len();

        // offset_all rejects NaN / Inf
        assert_eq!(sk.offset_all(f64::NAN), 0);
        assert_eq!(sk.offset_all(f64::INFINITY), 0);
        assert_eq!(sk.offset_all(f64::NEG_INFINITY), 0);
        assert_eq!(sk.entities.len(), before_count);

        // move_entity_delta rejects NaN / Inf without corrupting coordinates
        assert!(!sk.move_entity_delta(cid, f64::NAN, 1.0));
        assert!(!sk.move_entity_delta(cid, 1.0, f64::INFINITY));
        assert!(!sk.move_entity_delta(p0, f64::NEG_INFINITY, 0.0));
        assert_eq!(sk.point_coords(p0), Some([0.0, 0.0]));

        // trim_segment_at rejects NaN / Inf without deleting the line
        assert!(!sk.trim_segment_at(lid, f64::NAN, 0.0));
        assert!(!sk.trim_segment_at(lid, 10.0, f64::INFINITY));
        assert_eq!(sk.entities.len(), before_count);
    }

    #[test]
    fn v500_ellipse_validation_ops_concentric_and_json_roundtrip() {
        let mut sk = Sketch2D::new();
        // Validation rejects non-finite, tiny/non-positive, and out-of-bounds radii/coords
        assert!(sk
            .add_ellipse(f64::NAN, 0.0, 10.0, 5.0, 0.0, false)
            .is_err());
        assert!(sk.add_ellipse(0.0, 0.0, 1e-4, 5.0, 0.0, false).is_err());
        assert!(sk.add_ellipse(0.0, 0.0, 10.0, -2.0, 0.0, false).is_err());
        assert!(sk
            .add_ellipse(0.0, 0.0, MAX_SKETCH_DIM_MM + 1.0, 5.0, 0.0, false)
            .is_err());
        assert!(sk
            .add_ellipse(0.0, 0.0, 10.0, 5.0, f64::INFINITY, false)
            .is_err());
        assert!(
            sk.entities.is_empty(),
            "failed add_ellipse must not create orphan center points"
        );

        let rot = std::f64::consts::FRAC_PI_6; // 30 deg
        let eid = sk
            .add_ellipse(25.0, 10.0, 20.0, 10.0, rot, false)
            .expect("valid ellipse");
        let ent = sk.entities.iter().find(|e| e.entity_id() == eid).unwrap();
        assert_eq!(ent.entity_id(), eid);
        assert!(!ent.is_construction());

        // Construction toggle & set_construction
        assert!(sk.set_construction(eid, true));
        assert!(sk.extract_profiles().is_empty());
        assert!(sk.set_construction(eid, false));

        // extract_profiles emits ClosedProfile2D::Ellipse
        let profs = sk.extract_profiles();
        assert_eq!(profs.len(), 1);
        match &profs[0] {
            ClosedProfile2D::Ellipse {
                entity_id,
                cx,
                cy,
                rx,
                ry,
                rotation_rad,
            } => {
                assert_eq!(*entity_id, eid);
                assert!((*cx - 25.0).abs() < 1e-9);
                assert!((*cy - 10.0).abs() < 1e-9);
                assert!((*rx - 20.0).abs() < 1e-9);
                assert!((*ry - 10.0).abs() < 1e-9);
                assert!((*rotation_rad - rot).abs() < 1e-9);
            }
            other => panic!("expected ClosedProfile2D::Ellipse, got {other:?}"),
        }

        // Exact analytical bounding box of rotated ellipse
        let (bb_min, bb_max) = sk.bounding_box().expect("non-empty bbox");
        let expected_hx = (20.0 * rot.cos()).hypot(10.0 * rot.sin());
        let expected_hy = (20.0 * rot.sin()).hypot(10.0 * rot.cos());
        assert!((bb_min[0] - (25.0 - expected_hx)).abs() < 1e-6);
        assert!((bb_max[0] - (25.0 + expected_hx)).abs() < 1e-6);
        assert!((bb_min[1] - (10.0 - expected_hy)).abs() < 1e-6);
        assert!((bb_max[1] - (10.0 + expected_hy)).abs() < 1e-6);

        // sample_ellipse_points lies analytically on rotated ellipse
        let sampled = sample_ellipse_points(25.0, 10.0, 20.0, 10.0, rot, 64);
        assert_eq!(sampled.len(), 64);
        let (sr, cr) = rot.sin_cos();
        for p in &sampled {
            let dx = p[0] - 25.0;
            let dy = p[1] - 10.0;
            let lx = dx * cr + dy * sr;
            let ly = -dx * sr + dy * cr;
            let eq = (lx / 20.0).powi(2) + (ly / 10.0).powi(2);
            assert!((eq - 1.0).abs() < 1e-9, "point off ellipse: eq={eq}");
        }

        // offset_all creates rx + d, ry + d
        assert_eq!(sk.offset_all(5.0), 1);
        let profs_after_offset = sk.extract_profiles();
        assert_eq!(profs_after_offset.len(), 2);
        assert!(profs_after_offset.iter().any(|p| matches!(
            p,
            ClosedProfile2D::Ellipse { rx, ry, .. }
            if (*rx - 25.0).abs() < 1e-9 && (*ry - 15.0).abs() < 1e-9
        )));
        // Inward offset exceeding minor axis is safely skipped
        assert_eq!(sk.offset_all(-100.0), 0);

        // mirror_all mirrors center x -> -x and rotation -> -rot
        assert_eq!(sk.mirror_all(true), 2);
        let profs_after_mirror = sk.extract_profiles();
        assert_eq!(profs_after_mirror.len(), 4);
        assert!(profs_after_mirror.iter().any(|p| matches!(
            p,
            ClosedProfile2D::Ellipse { cx, cy, rx, ry, rotation_rad, .. }
            if (*cx + 25.0).abs() < 1e-6
                && (*cy - 10.0).abs() < 1e-6
                && (*rx - 20.0).abs() < 1e-6
                && (*ry - 10.0).abs() < 1e-6
                && (*rotation_rad + rot).abs() < 1e-6
        )));

        // Concentric constraint between fixed Circle and free Ellipse solves center accurately
        let mut sk_conc = Sketch2D::new();
        let c1 = sk_conc.add_circle(12.0, -7.0, 15.0, false);
        let c1_center = sk_conc
            .entities
            .iter()
            .find_map(|e| match e {
                SketchEntity::Circle { id, center, .. } if *id == c1 => Some(*center),
                _ => None,
            })
            .unwrap();
        assert!(sk_conc.set_point_fixed(c1_center, true));
        sk_conc.add_constraint(SketchConstraint::Radius {
            id: 0,
            circle: c1,
            value: 15.0,
        });
        let e2 = sk_conc
            .add_ellipse(40.0, 22.0, 18.0, 8.0, 0.25, false)
            .unwrap();
        let e2_center = sk_conc
            .entities
            .iter()
            .find_map(|e| match e {
                SketchEntity::Ellipse { id, center, .. } if *id == e2 => Some(*center),
                _ => None,
            })
            .unwrap();
        sk_conc.add_constraint(SketchConstraint::Concentric {
            id: 0,
            circle_a: c1,
            circle_b: e2,
        });
        assert!(sk_conc.validate_inputs().is_empty());
        let rep = sk_conc.solve();
        assert!(rep.max_residual < 1e-6, "res={}", rep.max_residual);
        assert_eq!(
            rep.degrees_of_freedom, 2,
            "only ellipse rx & ry remain free"
        );
        let solved_c = sk_conc.point_coords(e2_center).unwrap();
        assert!((solved_c[0] - 12.0).abs() < 1e-6);
        assert!((solved_c[1] + 7.0).abs() < 1e-6);

        // Linear & circular pattern support for Ellipse
        let mut sk_pat = Sketch2D::new();
        sk_pat.add_ellipse(20.0, 0.0, 6.0, 3.0, 0.0, false).unwrap();
        assert_eq!(sk_pat.linear_pattern_all(2, 30.0, 1, 0.0), 1);
        assert_eq!(sk_pat.circular_pattern_all(0.0, 0.0, 4, 360.0), 6);
        assert_eq!(sk_pat.extract_profiles().len(), 8);

        // JSON roundtrip (including backward-compatible defaults)
        let json = serde_json::to_string(&sk).expect("serialize Sketch2D with ellipses");
        let restored: Sketch2D = serde_json::from_str(&json).expect("deserialize Sketch2D");
        assert_eq!(restored.extract_profiles().len(), 4);
    }

    #[test]
    fn v500_spline_open_closed_smoothness_profiles_mirror_and_json_roundtrip() {
        let mut sk = Sketch2D::new();
        // Validation checks
        assert!(sk.add_spline(&[[0.0, 0.0]], false, false).is_err());
        assert!(sk
            .add_spline(&[[0.0, 0.0], [10.0, 0.0]], true, false)
            .is_err());
        assert!(sk
            .add_spline(&[[0.0, 0.0], [f64::NAN, 5.0]], false, false)
            .is_err());
        assert!(
            sk.entities.is_empty(),
            "failed add_spline must not create orphan points"
        );

        // Closed spline (4 control points forming an off-axis organic loop)
        let closed_pts = [[10.0, 0.0], [30.0, 0.0], [30.0, 20.0], [10.0, 20.0]];
        let closed_id = sk
            .add_spline(&closed_pts, true, false)
            .expect("closed spline");
        // Open spline (3 control points)
        let open_pts = [[40.0, 0.0], [50.0, 15.0], [60.0, 5.0]];
        let open_id = sk.add_spline(&open_pts, false, false).expect("open spline");

        // Evaluate smoothness and exact interpolation at control points
        let eval_closed = evaluate_spline_2d(&closed_pts, true, 16);
        assert_eq!(eval_closed.len(), 64);
        for (idx, &cp) in closed_pts.iter().enumerate() {
            let p = eval_closed[idx * 16];
            assert!((p[0] - cp[0]).abs() < 1e-9 && (p[1] - cp[1]).abs() < 1e-9);
        }
        // Check consecutive chord lengths & turning angles stay smooth
        for i in 0..eval_closed.len() {
            let a = eval_closed[i];
            let b = eval_closed[(i + 1) % eval_closed.len()];
            let c = eval_closed[(i + 2) % eval_closed.len()];
            let v1 = [b[0] - a[0], b[1] - a[1]];
            let v2 = [c[0] - b[0], c[1] - b[1]];
            let l1 = v1[0].hypot(v1[1]);
            let l2 = v2[0].hypot(v2[1]);
            assert!(l1 > 0.1 && l2 > 0.1);
            let cos_turn = ((v1[0] * v2[0] + v1[1] * v2[1]) / (l1 * l2)).clamp(-1.0, 1.0);
            assert!(
                cos_turn > 0.9,
                "expected smooth curve (small turning angle), cos={cos_turn}"
            );
        }

        let eval_open = evaluate_spline_2d(&open_pts, false, 12);
        assert_eq!(eval_open.len(), 25);
        assert!((eval_open[0][0] - 40.0).abs() < 1e-9);
        assert!((eval_open.last().unwrap()[0] - 60.0).abs() < 1e-9);

        // extract_profiles emits BSplineLoop ONLY for closed non-construction spline
        let profs = sk.extract_profiles();
        assert_eq!(profs.len(), 1);
        match &profs[0] {
            ClosedProfile2D::BSplineLoop {
                entity_id,
                control_points,
            } => {
                assert_eq!(*entity_id, closed_id);
                assert_eq!(control_points.len(), 4);
            }
            other => panic!("expected BSplineLoop, got {other:?}"),
        }

        // Construction flag excludes spline from profiles
        assert!(sk.set_construction(closed_id, true));
        assert!(sk.extract_profiles().is_empty());
        assert!(sk.set_construction(closed_id, false));

        // solve() tracks control-point DOFs cleanly (4 + 3 = 7 points => 14 DOF)
        let rep = sk.solve();
        assert_eq!(rep.status, SolveStatus::UnderDefined);
        assert_eq!(rep.degrees_of_freedom, 14);
        assert_eq!(
            rep.entity_status.get(&open_id),
            Some(&SolveStatus::UnderDefined)
        );

        // mirror_all mirrors both closed and open splines across Y-axis
        assert_eq!(sk.mirror_all(true), 2);
        let profs_mirrored = sk.extract_profiles();
        assert_eq!(profs_mirrored.len(), 2);
        assert!(profs_mirrored.iter().any(|p| matches!(
            p,
            ClosedProfile2D::BSplineLoop { control_points, .. }
            if control_points.iter().all(|pt| pt[0] < 0.0)
        )));

        // Bounding box covers both original positive X and mirrored negative X
        let (bb_min, bb_max) = sk.bounding_box().expect("bbox");
        assert!(bb_min[0] <= -59.9);
        assert!(bb_max[0] >= 59.9);

        // JSON roundtrip
        let json = serde_json::to_string(&sk).expect("serialize Sketch2D with splines");
        let restored: Sketch2D = serde_json::from_str(&json).expect("deserialize Sketch2D");
        assert_eq!(restored.extract_profiles().len(), 2);
    }

    #[test]
    fn v500_sketch3d_line_chain_spline_helix_and_json_roundtrip() {
        // 1) Connected Line3D chain (even with a reversed segment + ignored construction line)
        let mut s3_chain = Sketch3D::new();
        assert!(s3_chain
            .add_line([0.0, 0.0, 0.0], [0.0, 0.0, 0.0], false)
            .is_err());
        assert!(s3_chain
            .add_line([f64::NAN, 0.0, 0.0], [10.0, 0.0, 0.0], false)
            .is_err());
        s3_chain
            .add_line([0.0, 0.0, 0.0], [10.0, 0.0, 0.0], false)
            .unwrap();
        // Second segment reversed so chaining must stitch endpoint cleanly
        s3_chain
            .add_line([10.0, 20.0, 0.0], [10.0, 0.0, 0.0], false)
            .unwrap();
        s3_chain
            .add_line([10.0, 20.0, 0.0], [10.0, 20.0, 30.0], false)
            .unwrap();
        s3_chain
            .add_line([0.0, 0.0, 0.0], [0.0, 0.0, 100.0], true)
            .unwrap();
        let chain_polys = s3_chain.sample_spine_polylines(16);
        assert_eq!(
            chain_polys.len(),
            1,
            "3 connected Line3D segments form 1 chain"
        );
        assert_eq!(chain_polys[0].len(), 4);
        assert!((s3_chain.total_length_mm() - 60.0).abs() < 1e-6);

        // 2) Smooth 3D Spline3D curve
        let mut s3_spline = Sketch3D::new();
        assert!(s3_spline
            .add_spline(&[[0.0, 0.0, 0.0]], false, false)
            .is_err());
        assert!(s3_spline
            .add_spline(&[[0.0, 0.0, 0.0], [10.0, 0.0, 0.0]], true, false)
            .is_err());
        s3_spline
            .add_spline(
                &[
                    [0.0, 0.0, 0.0],
                    [10.0, 10.0, 5.0],
                    [20.0, 0.0, 15.0],
                    [30.0, 10.0, 25.0],
                ],
                false,
                false,
            )
            .unwrap();
        let sp_polys = s3_spline.sample_spine_polylines(16);
        assert_eq!(sp_polys.len(), 1);
        assert_eq!(sp_polys[0].len(), 3 * 16 + 1);
        assert!((sp_polys[0][0][0] - 0.0).abs() < 1e-9);
        assert!((sp_polys[0].last().unwrap()[2] - 25.0).abs() < 1e-9);
        assert!(s3_spline.total_length_mm() > 40.0);

        // 3) Analytical Helix3D spring geometry + exact length within 1%
        let mut s3_helix = Sketch3D::new();
        assert!(s3_helix
            .add_helix([0.0, 0.0, 0.0], [0.0, 0.0, 0.0], 10.0, 5.0, 4.0, true)
            .is_err());
        assert!(s3_helix
            .add_helix([0.0, 0.0, 0.0], [0.0, 0.0, 1.0], 0.0, 5.0, 4.0, true)
            .is_err());
        assert!(s3_helix
            .add_helix([0.0, 0.0, 0.0], [0.0, 0.0, 1.0], 10.0, 5.0, 250.0, true)
            .is_err());

        let r = 12.0_f64;
        let p = 6.0_f64;
        let turns = 5.0_f64;
        s3_helix
            .add_helix([1.0, 2.0, 3.0], [0.0, 0.0, 2.0], r, p, turns, true)
            .unwrap();
        let expected_len = turns * (std::f64::consts::TAU * r).hypot(p);
        let actual_len = s3_helix.total_length_mm();
        let rel_err = (actual_len - expected_len).abs() / expected_len;
        assert!(
            rel_err < 0.01,
            "helix length {actual_len} vs exact {expected_len} (rel_err={rel_err})"
        );
        let helix_polys = s3_helix.sample_spine_polylines(32);
        assert_eq!(helix_polys.len(), 1);
        // Every point on the helix must lie at exact radius R from the axis line through (1, 2, z)
        for pt in &helix_polys[0] {
            let radial = (pt[0] - 1.0).hypot(pt[1] - 2.0);
            assert!((radial - r).abs() < 1e-6, "radial={radial} != {r}");
        }
        assert!((helix_polys[0].first().unwrap()[2] - 3.0).abs() < 1e-6);
        assert!((helix_polys[0].last().unwrap()[2] - (3.0 + turns * p)).abs() < 1e-6);

        // JSON roundtrip for Sketch3D containing all 3 entity types
        let mut combined = Sketch3D::new();
        combined
            .add_line([0.0, 0.0, 0.0], [5.0, 0.0, 0.0], false)
            .unwrap();
        combined
            .add_spline(
                &[[0.0, 0.0, 0.0], [5.0, 5.0, 5.0], [10.0, 0.0, 10.0]],
                false,
                false,
            )
            .unwrap();
        combined
            .add_helix([0.0, 0.0, 0.0], [0.0, 0.0, 1.0], 8.0, 4.0, 3.0, false)
            .unwrap();
        let json = serde_json::to_string(&combined).expect("serialize Sketch3D");
        let restored: Sketch3D = serde_json::from_str(&json).expect("deserialize Sketch3D");
        assert_eq!(restored.entities.len(), 3);
        assert!((restored.total_length_mm() - combined.total_length_mm()).abs() < 1e-9);
    }

    #[test]
    fn phase1_ellipse_reaches_fully_defined_with_ellipse_radii_constraint() {
        let mut sk = Sketch2D::new();
        let e_id = sk.add_ellipse(0.0, 0.0, 30.0, 15.0, 0.0, false).unwrap();
        let center_id = match sk.entities.iter().find(|e| e.id() == e_id) {
            Some(SketchEntity::Ellipse { center, .. }) => *center,
            other => panic!("expected Ellipse, got {other:?}"),
        };
        sk.add_constraint(SketchConstraint::Fixed {
            id: 0,
            point: center_id,
            x: 10.0,
            y: 20.0,
        });
        sk.add_constraint(SketchConstraint::EllipseRadii {
            id: 0,
            ellipse: e_id,
            rx: 42.0,
            ry: 18.0,
        });
        let rep = sk.solve();
        assert_eq!(rep.status, SolveStatus::FullyDefined);
        assert_eq!(rep.degrees_of_freedom, 0);
        let (rx, ry) = match sk.entities.iter().find(|e| e.id() == e_id) {
            Some(SketchEntity::Ellipse { rx, ry, .. }) => (*rx, *ry),
            other => panic!("expected Ellipse, got {other:?}"),
        };
        assert!((rx - 42.0).abs() < 1e-4 && (ry - 18.0).abs() < 1e-4);

        // DoS cap on spline control points
        let too_many = vec![[0.0, 0.0]; 600];
        assert!(sk.add_spline(&too_many, false, false).is_err());
    }
}
