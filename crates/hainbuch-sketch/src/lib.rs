#![cfg_attr(
    not(test),
    deny(clippy::unwrap_used, clippy::expect_used, clippy::panic)
)]
//! Pure-Rust industrial 2D/3D parametric sketch model, iterative Gauss-Newton/LM constraint solver,
//! sketch editing ops (Offset, Mirror, Trim), and exact closed-profile extraction (including
//! analytical circles, arcs, ellipses, B-splines, slots, and polygons) for OpenCASCADE B-Rep modeling.

mod ad;
pub mod exact;
pub mod sketch3d;

pub use sketch3d::{evaluate_spline_3d, Sketch3D, Sketch3DEntity};

use ad::{Dual, Real, NV};
use serde::{Deserialize, Serialize};
use std::collections::{HashMap, HashSet};
use std::sync::atomic::{AtomicU64, Ordering};

pub type EntityId = u32;
pub type ConstraintId = u32;

/// Minimum valid positive linear/diameter dimension in mm (`1 µm` = `0.001 mm`),
/// chosen with a `10×` safety margin above OCCT `Precision::Confusion()` (`1e-4 mm`).
pub const MIN_SKETCH_DIM_MM: f64 = 1e-3;
/// Minimum valid circle/arc radius in mm (`0.5 µm` = `0.0005 mm`, corresponding to `Ø0.001 mm`).
pub const MIN_SKETCH_RADIUS_MM: f64 = 5e-4;
/// Maximum valid coordinate/dimension magnitude in mm (1 km). Prevents floating-point blowups.
pub const MAX_SKETCH_DIM_MM: f64 = 1_000_000.0;

static SOLVE_CALL_COUNT: AtomicU64 = AtomicU64::new(0);

/// Returns the monotonic count of `Sketch2D::solve()` invocations in this process.
pub fn global_solve_call_count() -> u64 {
    SOLVE_CALL_COUNT.load(Ordering::Relaxed)
}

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

fn default_true_bool() -> bool {
    true
}

/// Unified solution-branch policy governing whether geometric inversions (e.g. mirrored
/// triangle corners, flipped tangent sides, reversed non-angle-driven segments) are rejected.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum BranchPolicy {
    /// Reject and roll back any solution that flips a geometric branch relative to the
    /// pre-solve configuration (strict default for parametric edits).
    #[default]
    Preserve,
    /// Allow explicit flips/mirrors while still reporting `branch_preserved` and
    /// `branch_flips_detected` truthfully in [`SolveReport`].
    AllowExplicitFlip,
    /// Explore alternative reflected start configurations if the primary solve flips or stalls,
    /// committing the best consistent solution (preferring branch-preserving solutions first).
    ExploreAlternatives,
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
    /// True whenever non-finite (`NaN`/`Inf`) entity coordinates, constraint parameters, or
    /// solver residuals were encountered (allows conflict analysis to report `NumericalFailure`
    /// even when `max_residual` is capped for JSON serialization).
    #[serde(default)]
    pub has_non_finite: bool,
    /// Number of geometric orientation/solution-branch inversions detected relative to the
    /// pre-solve sketch configuration (e.g. mirrored triangle corners, flipped tangent sides,
    /// or reversed non-angle-driven line segments).
    #[serde(default)]
    pub branch_flips_detected: usize,
    /// True when no unexpected geometric solution-branch inversion occurred during solving.
    #[serde(default = "default_true_bool")]
    pub branch_preserved: bool,
}

/// Explicit diagnostic classification distinguishing a mathematically proven minimal conflict
/// core (MUS) from numerical non-convergence (`NotConverged`) or probe-budget exhaustion.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum ConflictAnalysis {
    /// Sketch is consistent (`FullyDefined`, `UnderDefined`, or consistent `OverDefined`).
    Consistent,
    /// Proven irreducible Minimal Unsatisfiable Subset (MUS) of conflicting constraints.
    VerifiedMinimalCore(Vec<ConstraintId>),
    /// Solver failed to converge numerically (conditioning / initialization) rather than proving
    /// a geometric contradiction.
    SuspectedConflict(Vec<ConstraintId>),
    /// Deletion-based MUS minimization hit its probe budget before verifying minimality of every
    /// remaining constraint.
    BudgetExceeded(Vec<ConstraintId>),
    /// Non-finite residuals prevented conflict classification.
    NumericalFailure,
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

fn default_next_id() -> u32 {
    1
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Sketch2D {
    pub entities: Vec<SketchEntity>,
    pub constraints: Vec<SketchConstraint>,
    #[serde(default = "default_next_id")]
    next_entity_id: EntityId,
    #[serde(default = "default_next_id")]
    next_constraint_id: ConstraintId,
    /// Dimensional constraint IDs marked as non-driving reference dimensions ("Referenzmass").
    /// Excluded from solver equations and DOF rank calculations; their values are synchronized
    /// from the solved geometry on every `solve()`. Existing `.hcad` files without this field
    /// deserialize cleanly with all constraints driving (`driven_constraints` empty).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    driven_constraints: Vec<ConstraintId>,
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
            driven_constraints: Vec::new(),
        }
    }

    /// Returns `true` if `c` is a dimensional constraint that may be toggled between
    /// driving and non-driving reference ("Referenzmass") mode.
    pub fn is_dimensional_constraint(c: &SketchConstraint) -> bool {
        matches!(
            c,
            SketchConstraint::Distance { .. }
                | SketchConstraint::HorizontalDistance { .. }
                | SketchConstraint::VerticalDistance { .. }
                | SketchConstraint::Radius { .. }
                | SketchConstraint::Angle { .. }
                | SketchConstraint::EllipseRadii { .. }
        )
    }

    /// Returns `true` when constraint `cid` is marked as a non-driving reference dimension.
    pub fn is_constraint_driven(&self, cid: ConstraintId) -> bool {
        self.driven_constraints.contains(&cid)
    }

    /// Returns the sorted slice of constraint IDs currently marked as non-driving reference dimensions.
    pub fn driven_constraint_ids(&self) -> &[ConstraintId] {
        &self.driven_constraints
    }

    /// Marks an existing dimensional constraint as driven/reference (`driven = true`) or
    /// driving (`driven = false`). Returns `false` if `cid` does not exist or is non-dimensional.
    pub fn set_constraint_driven(&mut self, cid: ConstraintId, driven: bool) -> bool {
        let Some(c) = self.constraints.iter().find(|c| c.id() == cid) else {
            return false;
        };
        if !Self::is_dimensional_constraint(c) {
            return false;
        }
        if driven {
            if !self.driven_constraints.contains(&cid) {
                self.driven_constraints.push(cid);
                self.driven_constraints.sort_unstable();
            }
            self.sync_driven_dimensions();
        } else {
            self.driven_constraints.retain(|&id| id != cid);
        }
        true
    }

    /// Adds a dimensional constraint immediately marked as a non-driving reference dimension
    /// and synchronizes its value from the current geometry. Returns `None` for non-dimensional
    /// constraint variants.
    pub fn add_reference_constraint(&mut self, c: SketchConstraint) -> Option<ConstraintId> {
        if !Self::is_dimensional_constraint(&c) {
            return None;
        }
        let cid = self.add_constraint(c);
        self.set_constraint_driven(cid, true);
        Some(cid)
    }

    /// Synchronizes the stored numeric values of all non-driving reference dimensions
    /// (`driven_constraints`) from the current solved geometry.
    pub fn sync_driven_dimensions(&mut self) {
        if self.driven_constraints.is_empty() {
            return;
        }
        let mut pts: HashMap<EntityId, [f64; 2]> = HashMap::new();
        let mut circles: HashMap<EntityId, f64> = HashMap::new();
        let mut ellipses: HashMap<EntityId, (f64, f64)> = HashMap::new();
        let mut lines: HashMap<EntityId, (EntityId, EntityId)> = HashMap::new();
        for e in &self.entities {
            match *e {
                SketchEntity::Point { id, x, y, .. } => {
                    pts.insert(id, [x, y]);
                }
                SketchEntity::Circle { id, radius, .. } => {
                    circles.insert(id, radius);
                }
                SketchEntity::Ellipse { id, rx, ry, .. } => {
                    ellipses.insert(id, (rx, ry));
                }
                SketchEntity::Line { id, start, end, .. } => {
                    lines.insert(id, (start, end));
                }
                _ => {}
            }
        }
        for c in &mut self.constraints {
            if !self.driven_constraints.contains(&c.id()) {
                continue;
            }
            match c {
                SketchConstraint::Distance { a, b, value, .. } => {
                    if let (Some(&pa), Some(&pb)) = (pts.get(a), pts.get(b)) {
                        let d = (pb[0] - pa[0]).hypot(pb[1] - pa[1]);
                        if d.is_finite() {
                            *value = d;
                        }
                    }
                }
                SketchConstraint::HorizontalDistance { a, b, value, .. } => {
                    if let (Some(&pa), Some(&pb)) = (pts.get(a), pts.get(b)) {
                        let dx = pb[0] - pa[0];
                        if dx.is_finite() {
                            *value = dx;
                        }
                    }
                }
                SketchConstraint::VerticalDistance { a, b, value, .. } => {
                    if let (Some(&pa), Some(&pb)) = (pts.get(a), pts.get(b)) {
                        let dy = pb[1] - pa[1];
                        if dy.is_finite() {
                            *value = dy;
                        }
                    }
                }
                SketchConstraint::Radius { circle, value, .. } => {
                    if let Some(&r) = circles.get(circle) {
                        if r.is_finite() {
                            *value = r;
                        }
                    } else if let Some(&(rx, _)) = ellipses.get(circle) {
                        if rx.is_finite() {
                            *value = rx;
                        }
                    }
                }
                SketchConstraint::Angle {
                    line_a,
                    line_b,
                    angle_deg,
                    ..
                } => {
                    if let (Some(&(a0, a1)), Some(&(b0, b1))) =
                        (lines.get(line_a), lines.get(line_b))
                    {
                        if let (Some(&pa0), Some(&pa1), Some(&pb0), Some(&pb1)) =
                            (pts.get(&a0), pts.get(&a1), pts.get(&b0), pts.get(&b1))
                        {
                            let ux = pa1[0] - pa0[0];
                            let uy = pa1[1] - pa0[1];
                            let vx = pb1[0] - pb0[0];
                            let vy = pb1[1] - pb0[1];
                            if ux.hypot(uy) > 1e-12 && vx.hypot(vy) > 1e-12 {
                                let cross = ux * vy - uy * vx;
                                let dot = ux * vx + uy * vy;
                                let deg = cross.atan2(dot).to_degrees();
                                if deg.is_finite() {
                                    *angle_deg = deg;
                                }
                            }
                        }
                    }
                }
                SketchConstraint::EllipseRadii {
                    ellipse, rx, ry, ..
                } => {
                    if let Some(&(erx, ery)) = ellipses.get(ellipse) {
                        if erx.is_finite() && ery.is_finite() {
                            *rx = erx;
                            *ry = ery;
                        }
                    }
                }
                _ => {}
            }
        }
    }

    /// Computes a deterministic zero-allocation 128-bit state fingerprint covering every entity
    /// coordinate/flag, constraint value/id, driven-dimension flag, and ID allocator counter.
    /// Used to key UI solver caches so any mutation, drag, Undo/Redo, or reload invalidates
    /// immediately with zero risk of stale DOF/conflict reports.
    pub fn state_fingerprint(&self) -> u128 {
        let mut h1: u64 = 0xcbf2_9ce4_8422_2325;
        let mut h2: u64 = 0x8422_2325_cbf2_9ce4;
        let mut mix = |v: u64| {
            h1 ^= v;
            h1 = h1.wrapping_mul(0x0000_0100_0000_01b3);
            h2 = h2.wrapping_add(v.wrapping_mul(0x9e37_79b9_7f4a_7c15));
            h2 ^= h2 >> 30;
            h2 = h2.wrapping_mul(0xbf58_476d_1ce4_e5b9);
        };
        let canon_f64 = |v: f64| -> u64 {
            if v.is_nan() {
                0x7ff8_0000_0000_0000
            } else if v == 0.0 {
                0.0_f64.to_bits()
            } else {
                v.to_bits()
            }
        };

        mix(self.entities.len() as u64);
        for ent in &self.entities {
            match ent {
                SketchEntity::Point {
                    id,
                    x,
                    y,
                    fixed,
                    construction,
                } => {
                    mix(1);
                    mix(u64::from(*id));
                    mix(canon_f64(*x));
                    mix(canon_f64(*y));
                    mix(u64::from(*fixed) | (u64::from(*construction) << 1));
                }
                SketchEntity::Line {
                    id,
                    start,
                    end,
                    construction,
                } => {
                    mix(2);
                    mix(u64::from(*id));
                    mix(u64::from(*start));
                    mix(u64::from(*end));
                    mix(u64::from(*construction));
                }
                SketchEntity::Circle {
                    id,
                    center,
                    radius,
                    construction,
                } => {
                    mix(3);
                    mix(u64::from(*id));
                    mix(u64::from(*center));
                    mix(canon_f64(*radius));
                    mix(u64::from(*construction));
                }
                SketchEntity::Arc {
                    id,
                    center,
                    start,
                    end,
                    ccw,
                    construction,
                } => {
                    mix(4);
                    mix(u64::from(*id));
                    mix(u64::from(*center));
                    mix(u64::from(*start));
                    mix(u64::from(*end));
                    mix(u64::from(*ccw) | (u64::from(*construction) << 1));
                }
                SketchEntity::Rectangle {
                    id,
                    cx,
                    cy,
                    width,
                    height,
                    construction,
                } => {
                    mix(5);
                    mix(u64::from(*id));
                    mix(canon_f64(*cx));
                    mix(canon_f64(*cy));
                    mix(canon_f64(*width));
                    mix(canon_f64(*height));
                    mix(u64::from(*construction));
                }
                SketchEntity::Slot {
                    id,
                    x1,
                    y1,
                    x2,
                    y2,
                    width,
                    construction,
                } => {
                    mix(6);
                    mix(u64::from(*id));
                    mix(canon_f64(*x1));
                    mix(canon_f64(*y1));
                    mix(canon_f64(*x2));
                    mix(canon_f64(*y2));
                    mix(canon_f64(*width));
                    mix(u64::from(*construction));
                }
                SketchEntity::Ellipse {
                    id,
                    center,
                    rx,
                    ry,
                    rotation_rad,
                    construction,
                } => {
                    mix(7);
                    mix(u64::from(*id));
                    mix(u64::from(*center));
                    mix(canon_f64(*rx));
                    mix(canon_f64(*ry));
                    mix(canon_f64(*rotation_rad));
                    mix(u64::from(*construction));
                }
                SketchEntity::Spline {
                    id,
                    control_points,
                    closed,
                    construction,
                } => {
                    mix(8);
                    mix(u64::from(*id));
                    mix(control_points.len() as u64);
                    for &pid in control_points {
                        mix(u64::from(pid));
                    }
                    mix(u64::from(*closed) | (u64::from(*construction) << 1));
                }
            }
        }

        mix(self.constraints.len() as u64);
        for c in &self.constraints {
            match *c {
                SketchConstraint::Fixed { id, point, x, y } => {
                    mix(101);
                    mix(u64::from(id));
                    mix(u64::from(point));
                    mix(canon_f64(x));
                    mix(canon_f64(y));
                }
                SketchConstraint::Coincident { id, a, b } => {
                    mix(102);
                    mix(u64::from(id));
                    mix(u64::from(a));
                    mix(u64::from(b));
                }
                SketchConstraint::Horizontal { id, a, b } => {
                    mix(103);
                    mix(u64::from(id));
                    mix(u64::from(a));
                    mix(u64::from(b));
                }
                SketchConstraint::Vertical { id, a, b } => {
                    mix(104);
                    mix(u64::from(id));
                    mix(u64::from(a));
                    mix(u64::from(b));
                }
                SketchConstraint::Distance { id, a, b, value } => {
                    mix(105);
                    mix(u64::from(id));
                    mix(u64::from(a));
                    mix(u64::from(b));
                    mix(canon_f64(value));
                }
                SketchConstraint::HorizontalDistance { id, a, b, value } => {
                    mix(106);
                    mix(u64::from(id));
                    mix(u64::from(a));
                    mix(u64::from(b));
                    mix(canon_f64(value));
                }
                SketchConstraint::VerticalDistance { id, a, b, value } => {
                    mix(107);
                    mix(u64::from(id));
                    mix(u64::from(a));
                    mix(u64::from(b));
                    mix(canon_f64(value));
                }
                SketchConstraint::Radius { id, circle, value } => {
                    mix(108);
                    mix(u64::from(id));
                    mix(u64::from(circle));
                    mix(canon_f64(value));
                }
                SketchConstraint::Parallel { id, line_a, line_b } => {
                    mix(109);
                    mix(u64::from(id));
                    mix(u64::from(line_a));
                    mix(u64::from(line_b));
                }
                SketchConstraint::Perpendicular { id, line_a, line_b } => {
                    mix(110);
                    mix(u64::from(id));
                    mix(u64::from(line_a));
                    mix(u64::from(line_b));
                }
                SketchConstraint::EqualLength { id, line_a, line_b } => {
                    mix(111);
                    mix(u64::from(id));
                    mix(u64::from(line_a));
                    mix(u64::from(line_b));
                }
                SketchConstraint::EqualRadius {
                    id,
                    circle_a,
                    circle_b,
                } => {
                    mix(112);
                    mix(u64::from(id));
                    mix(u64::from(circle_a));
                    mix(u64::from(circle_b));
                }
                SketchConstraint::Concentric {
                    id,
                    circle_a,
                    circle_b,
                } => {
                    mix(113);
                    mix(u64::from(id));
                    mix(u64::from(circle_a));
                    mix(u64::from(circle_b));
                }
                SketchConstraint::TangentLineCircle { id, line, circle } => {
                    mix(114);
                    mix(u64::from(id));
                    mix(u64::from(line));
                    mix(u64::from(circle));
                }
                SketchConstraint::Symmetric {
                    id,
                    a,
                    b,
                    axis_line,
                } => {
                    mix(115);
                    mix(u64::from(id));
                    mix(u64::from(a));
                    mix(u64::from(b));
                    mix(u64::from(axis_line));
                }
                SketchConstraint::Angle {
                    id,
                    line_a,
                    line_b,
                    angle_deg,
                } => {
                    mix(116);
                    mix(u64::from(id));
                    mix(u64::from(line_a));
                    mix(u64::from(line_b));
                    mix(canon_f64(angle_deg));
                }
                SketchConstraint::EllipseRadii {
                    id,
                    ellipse,
                    rx,
                    ry,
                } => {
                    mix(117);
                    mix(u64::from(id));
                    mix(u64::from(ellipse));
                    mix(canon_f64(rx));
                    mix(canon_f64(ry));
                }
            }
        }

        mix(self.driven_constraints.len() as u64);
        for &cid in &self.driven_constraints {
            mix(u64::from(cid));
        }
        mix(u64::from(self.next_entity_id));
        mix(u64::from(self.next_constraint_id));
        ((h1 as u128) << 64) | (h2 as u128)
    }

    /// Validates that a single candidate `SketchConstraint` references existing entities of the
    /// exact required kinds and has finite, physically valid parameter values.
    pub fn validate_constraint_targets(&self, c: &SketchConstraint) -> Result<(), String> {
        let is_point = |eid: EntityId| {
            self.entities
                .iter()
                .any(|e| matches!(e, SketchEntity::Point { id, .. } if *id == eid))
        };
        let is_line = |eid: EntityId| {
            self.entities
                .iter()
                .any(|e| matches!(e, SketchEntity::Line { id, .. } if *id == eid))
        };
        let is_circle = |eid: EntityId| {
            self.entities
                .iter()
                .any(|e| matches!(e, SketchEntity::Circle { id, .. } if *id == eid))
        };
        let is_arc = |eid: EntityId| {
            self.entities
                .iter()
                .any(|e| matches!(e, SketchEntity::Arc { id, .. } if *id == eid))
        };
        let is_ellipse = |eid: EntityId| {
            self.entities
                .iter()
                .any(|e| matches!(e, SketchEntity::Ellipse { id, .. } if *id == eid))
        };

        match *c {
            SketchConstraint::Fixed { point, x, y, .. } => {
                if !is_point(point) {
                    return Err(format!("Punkt #{point} fehlt oder ist kein Skizzenpunkt"));
                }
                if !is_valid_coord(x) || !is_valid_coord(y) {
                    return Err(format!("Ungueltige Fix-Koordinaten ({x}, {y})"));
                }
            }
            SketchConstraint::Coincident { a, b, .. }
            | SketchConstraint::Horizontal { a, b, .. }
            | SketchConstraint::Vertical { a, b, .. } => {
                if !is_point(a) || !is_point(b) {
                    return Err(format!(
                        "Zielpunkte #{a} / #{b} fehlen oder sind keine Skizzenpunkte"
                    ));
                }
                if a == b {
                    return Err(format!(
                        "Relation benoetigt zwei verschiedene Punkte (beide #{a})"
                    ));
                }
            }
            SketchConstraint::Distance { a, b, value, .. } => {
                if !is_point(a) || !is_point(b) {
                    return Err(format!(
                        "Abstand benoetigt zwei gueltige Punkte (#{a}, #{b} fehlen oder falscher Typ)"
                    ));
                }
                if a == b {
                    return Err(format!(
                        "Abstand benoetigt zwei verschiedene Punkte (beide #{a})"
                    ));
                }
                if !value.is_finite() || !(MIN_SKETCH_DIM_MM..=MAX_SKETCH_DIM_MM).contains(&value) {
                    return Err(format!(
                        "Ungueltiger Abstand {value} mm (erlaubt: {MIN_SKETCH_DIM_MM}..={MAX_SKETCH_DIM_MM} mm)"
                    ));
                }
            }
            SketchConstraint::HorizontalDistance { a, b, value, .. }
            | SketchConstraint::VerticalDistance { a, b, value, .. } => {
                if !is_point(a) || !is_point(b) {
                    return Err(format!(
                        "Achsenabstand benoetigt zwei gueltige Punkte (#{a}, #{b} fehlen oder falscher Typ)"
                    ));
                }
                if a == b {
                    return Err(format!(
                        "Achsenabstand benoetigt zwei verschiedene Punkte (beide #{a})"
                    ));
                }
                if !is_valid_coord(value) {
                    return Err(format!(
                        "Ungueltiger Achsenabstand {value} mm (erlaubt: ±{MAX_SKETCH_DIM_MM} mm)"
                    ));
                }
            }
            SketchConstraint::Radius { circle, value, .. } => {
                if is_circle(circle) {
                    if !value.is_finite()
                        || !(MIN_SKETCH_RADIUS_MM..=MAX_SKETCH_DIM_MM).contains(&value)
                    {
                        return Err(format!(
                            "Ungueltiger Radius {value} mm (erlaubt: {MIN_SKETCH_RADIUS_MM}..={MAX_SKETCH_DIM_MM} mm)"
                        ));
                    }
                } else if is_ellipse(circle) {
                    if !is_valid_ellipse_radius(value) {
                        return Err(format!(
                            "Ungueltige Ellipsen-Halbachse {value} mm (erlaubt: > 0.001..={MAX_SKETCH_DIM_MM} mm)"
                        ));
                    }
                } else {
                    return Err(format!(
                        "Radius-Bedingung erfordert Kreis/Ellipse (Element #{circle} fehlt oder falscher Typ)"
                    ));
                }
            }
            SketchConstraint::Parallel { line_a, line_b, .. }
            | SketchConstraint::Perpendicular { line_a, line_b, .. }
            | SketchConstraint::EqualLength { line_a, line_b, .. } => {
                if !is_line(line_a) || !is_line(line_b) {
                    return Err(format!(
                        "Linien-Relation erfordert zwei Linien (#{line_a}, #{line_b} fehlen oder falscher Typ)"
                    ));
                }
                if line_a == line_b {
                    return Err(format!(
                        "Linien-Relation erfordert zwei verschiedene Linien (beide #{line_a})"
                    ));
                }
            }
            SketchConstraint::EqualRadius {
                circle_a, circle_b, ..
            } => {
                if !is_circle(circle_a) || !is_circle(circle_b) {
                    return Err(format!(
                        "Gleicher Radius erfordert zwei Kreise (#{circle_a}, #{circle_b} fehlen oder falscher Typ)"
                    ));
                }
                if circle_a == circle_b {
                    return Err(format!(
                        "Gleicher Radius erfordert zwei verschiedene Kreise (beide #{circle_a})"
                    ));
                }
            }
            SketchConstraint::Concentric {
                circle_a, circle_b, ..
            } => {
                let ok_a = is_circle(circle_a) || is_arc(circle_a) || is_ellipse(circle_a);
                let ok_b = is_circle(circle_b) || is_arc(circle_b) || is_ellipse(circle_b);
                if !ok_a || !ok_b {
                    return Err(format!(
                        "Konzentrisch erfordert Kreis/Bogen/Ellipse (#{circle_a}, #{circle_b} fehlen oder falscher Typ)"
                    ));
                }
                if circle_a == circle_b {
                    return Err(format!(
                        "Konzentrisch erfordert zwei verschiedene Elemente (beide #{circle_a})"
                    ));
                }
            }
            SketchConstraint::TangentLineCircle { line, circle, .. } => {
                if !is_line(line) || !is_circle(circle) {
                    return Err(format!(
                        "Tangential erfordert Linie #{line} und Kreis #{circle} (fehlt oder falscher Typ)"
                    ));
                }
            }
            SketchConstraint::Symmetric {
                a, b, axis_line, ..
            } => {
                if !is_point(a) || !is_point(b) || !is_line(axis_line) {
                    return Err(format!(
                        "Symmetrisch erfordert zwei Punkte (#{a}, #{b}) und eine Achslinie (#{axis_line})"
                    ));
                }
            }
            SketchConstraint::Angle {
                line_a,
                line_b,
                angle_deg,
                ..
            } => {
                if !is_line(line_a) || !is_line(line_b) {
                    return Err(format!(
                        "Winkel erfordert zwei Linien (#{line_a}, #{line_b} fehlen oder falscher Typ)"
                    ));
                }
                if line_a == line_b {
                    return Err(format!(
                        "Winkel erfordert zwei verschiedene Linien (beide #{line_a})"
                    ));
                }
                if !angle_deg.is_finite() || angle_deg.abs() > 360.0 {
                    return Err(format!("Ungueltiger Winkel {angle_deg}°"));
                }
            }
            SketchConstraint::EllipseRadii {
                ellipse, rx, ry, ..
            } => {
                if !is_ellipse(ellipse) {
                    return Err(format!(
                        "EllipseRadii erfordert Ellipse (#{ellipse} fehlt oder falscher Typ)"
                    ));
                }
                if !is_valid_ellipse_radius(rx) || !is_valid_ellipse_radius(ry) {
                    return Err(format!("Ungueltige Ellipsen-Halbachsen ({rx}, {ry}) mm"));
                }
            }
        }
        Ok(())
    }

    fn alloc_entity_id(&mut self) -> EntityId {
        let max_existing = self
            .entities
            .iter()
            .map(SketchEntity::id)
            .max()
            .unwrap_or(0);
        let mut candidate = self.next_entity_id.max(1);
        if candidate <= max_existing {
            if let Some(next_after_max) = max_existing.checked_add(1) {
                candidate = next_after_max;
            } else {
                candidate = 1;
                while self.entities.iter().any(|e| e.id() == candidate) {
                    if let Some(next) = candidate.checked_add(1) {
                        candidate = next;
                    } else {
                        break;
                    }
                }
            }
        }
        self.next_entity_id = candidate.saturating_add(1);
        candidate
    }

    fn alloc_constraint_id(&mut self) -> ConstraintId {
        let max_existing = self
            .constraints
            .iter()
            .map(SketchConstraint::id)
            .max()
            .unwrap_or(0);
        let mut candidate = self.next_constraint_id.max(1);
        if candidate <= max_existing {
            if let Some(next_after_max) = max_existing.checked_add(1) {
                candidate = next_after_max;
            } else {
                candidate = 1;
                while self.constraints.iter().any(|c| c.id() == candidate) {
                    if let Some(next) = candidate.checked_add(1) {
                        candidate = next;
                    } else {
                        break;
                    }
                }
            }
        }
        self.next_constraint_id = candidate.saturating_add(1);
        candidate
    }

    pub fn add_point(&mut self, x: f64, y: f64, fixed: bool) -> EntityId {
        let id = self.alloc_entity_id();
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
        let id = self.alloc_entity_id();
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
        let id = self.alloc_entity_id();
        let r = if radius.is_finite() {
            radius.max(MIN_SKETCH_RADIUS_MM)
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
        let id = self.alloc_entity_id();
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
        let id = self.alloc_entity_id();
        let w = if width.is_finite() {
            width.max(MIN_SKETCH_DIM_MM)
        } else {
            width
        };
        let h = if height.is_finite() {
            height.max(MIN_SKETCH_DIM_MM)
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
        let id = self.alloc_entity_id();
        let w = if width.is_finite() {
            width.max(MIN_SKETCH_DIM_MM)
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
        let id = self.alloc_entity_id();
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
        let id = self.alloc_entity_id();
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

        let mut seen_entity_ids: HashSet<EntityId> = HashSet::with_capacity(self.entities.len());
        let mut points: HashSet<EntityId> = HashSet::new();
        let mut lines: HashSet<EntityId> = HashSet::new();
        let mut circles: HashSet<EntityId> = HashSet::new();
        let mut arcs: HashSet<EntityId> = HashSet::new();
        let mut ellipses: HashSet<EntityId> = HashSet::new();

        for ent in &self.entities {
            let eid = ent.id();
            if !seen_entity_ids.insert(eid) {
                errs.push(format!("Doppelte Element-ID #{eid}"));
            }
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

        let mut seen_constraint_ids: HashSet<ConstraintId> =
            HashSet::with_capacity(self.constraints.len());
        for c in &self.constraints {
            let cid = c.id();
            if !seen_constraint_ids.insert(cid) {
                errs.push(format!("Doppelte Bedingungs-ID #{cid}"));
            }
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
                    if circles.contains(&circle) {
                        if !ok_pos(value) {
                            errs.push(format!(
                                "Bedingung #{id} (Radius): ungültiger Radius {value}"
                            ));
                        }
                    } else if ellipses.contains(&circle) {
                        if !is_valid_ellipse_radius(value) {
                            errs.push(format!(
                                "Bedingung #{id} (Radius): ungültige Ellipsen-Halbachse {value}"
                            ));
                        }
                    } else {
                        errs.push(format!(
                            "Bedingung #{id} (Radius): Kreis/Ellipse #{circle} fehlt"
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
        let id = self.alloc_constraint_id();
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
        const AXIS_TOL: f64 = 1e-7;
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
                        let id = self.alloc_entity_id();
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

    /// Trims (removes) an entity, cascade-removes any curve entities whose required point
    /// references depended on a removed `Point`, and cleans up all constraints referencing removed entities.
    pub fn trim_entity(&mut self, entity_id: EntityId) -> bool {
        if !self.entities.iter().any(|e| e.id() == entity_id) {
            return false;
        }
        let mut removed_ids: HashSet<EntityId> = HashSet::new();
        removed_ids.insert(entity_id);

        for ent in &mut self.entities {
            match ent {
                SketchEntity::Spline {
                    id,
                    control_points,
                    closed,
                    ..
                } if *id != entity_id && control_points.contains(&entity_id) => {
                    control_points.retain(|&pid| pid != entity_id);
                    let min_pts = if *closed { 3 } else { 2 };
                    if control_points.len() < min_pts {
                        removed_ids.insert(*id);
                    }
                }
                _ => {}
            }
        }

        loop {
            let mut grew = false;
            for ent in &self.entities {
                let eid = ent.id();
                if removed_ids.contains(&eid) {
                    continue;
                }
                let depends_on_removed = match *ent {
                    SketchEntity::Line { start, end, .. } => {
                        removed_ids.contains(&start) || removed_ids.contains(&end)
                    }
                    SketchEntity::Circle { center, .. } | SketchEntity::Ellipse { center, .. } => {
                        removed_ids.contains(&center)
                    }
                    SketchEntity::Arc {
                        center, start, end, ..
                    } => {
                        removed_ids.contains(&center)
                            || removed_ids.contains(&start)
                            || removed_ids.contains(&end)
                    }
                    _ => false,
                };
                if depends_on_removed {
                    removed_ids.insert(eid);
                    grew = true;
                }
            }
            if !grew {
                break;
            }
        }

        let mut candidate_orphan_pts: Vec<EntityId> = Vec::new();
        for ent in &self.entities {
            if !removed_ids.contains(&ent.id()) {
                continue;
            }
            match ent {
                SketchEntity::Line { start, end, .. } => {
                    candidate_orphan_pts.push(*start);
                    candidate_orphan_pts.push(*end);
                }
                SketchEntity::Circle { center, .. } | SketchEntity::Ellipse { center, .. } => {
                    candidate_orphan_pts.push(*center);
                }
                SketchEntity::Arc {
                    center, start, end, ..
                } => {
                    candidate_orphan_pts.push(*center);
                    candidate_orphan_pts.push(*start);
                    candidate_orphan_pts.push(*end);
                }
                SketchEntity::Spline { control_points, .. } => {
                    candidate_orphan_pts.extend(control_points.iter().copied());
                }
                SketchEntity::Point { .. }
                | SketchEntity::Rectangle { .. }
                | SketchEntity::Slot { .. } => {}
            }
        }

        self.entities.retain(|e| !removed_ids.contains(&e.id()));
        self.constraints
            .retain(|c| !removed_ids.iter().any(|&rid| constraint_refs(c, rid)));
        self.driven_constraints
            .retain(|cid| self.constraints.iter().any(|c| c.id() == *cid));

        if !candidate_orphan_pts.is_empty() {
            let orphan_pts: HashSet<EntityId> = candidate_orphan_pts
                .into_iter()
                .filter(|&pid| {
                    if removed_ids.contains(&pid) {
                        return false;
                    }
                    let used_by_entity = self.entities.iter().any(|e| match e {
                        SketchEntity::Line { start, end, .. } => *start == pid || *end == pid,
                        SketchEntity::Circle { center, .. }
                        | SketchEntity::Ellipse { center, .. } => *center == pid,
                        SketchEntity::Arc {
                            center, start, end, ..
                        } => *center == pid || *start == pid || *end == pid,
                        SketchEntity::Spline { control_points, .. } => {
                            control_points.contains(&pid)
                        }
                        SketchEntity::Point { .. }
                        | SketchEntity::Rectangle { .. }
                        | SketchEntity::Slot { .. } => false,
                    });
                    if used_by_entity {
                        return false;
                    }
                    !self.constraints.iter().any(|c| constraint_refs(c, pid))
                })
                .collect();
            if !orphan_pts.is_empty() {
                self.entities.retain(|e| !orphan_pts.contains(&e.id()));
            }
        }
        true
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
        if !r.is_finite() || !(MIN_SKETCH_RADIUS_MM..=MAX_SKETCH_DIM_MM).contains(&r) {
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
        self.driven_constraints.retain(|&id| id != cid);
        self.constraints.len() < before
    }

    /// Updates a dimensional constraint's target value (Distance, HorizontalDistance, VerticalDistance, Radius, Angle).
    /// Rejects non-finite values (`NaN`, `±Inf`), negative values for `Distance`, non-positive values
    /// for `Radius` (`> 1e-3` on `Ellipse`, `> 1e-4` on `Circle`), driven reference dimensions,
    /// and out-of-range coordinates or angles.
    pub fn update_dimension_value(&mut self, cid: ConstraintId, new_value: f64) -> bool {
        if !new_value.is_finite() || self.is_constraint_driven(cid) {
            return false;
        }
        let entities = &self.entities;
        for c in &mut self.constraints {
            if c.id() != cid {
                continue;
            }
            match c {
                SketchConstraint::Distance { value, .. } => {
                    if !(0.0..=MAX_SKETCH_DIM_MM).contains(&new_value) {
                        return false;
                    }
                    *value = new_value;
                    return true;
                }
                SketchConstraint::Radius { circle, value, .. } => {
                    let is_ellipse = entities
                        .iter()
                        .any(|e| matches!(e, SketchEntity::Ellipse { id, .. } if *id == *circle));
                    let valid = if is_ellipse {
                        is_valid_ellipse_radius(new_value)
                    } else {
                        is_valid_pos_dim(new_value)
                    };
                    if !valid {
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
    /// Rejects non-finite, negative (for Distance), non-positive (for Radius), or out-of-range values.
    pub fn set_constraint_value(&mut self, cid: ConstraintId, value: f64) -> bool {
        if self.is_constraint_driven(cid) {
            return false;
        }
        let entities = &self.entities;
        for c in &mut self.constraints {
            if c.id() != cid {
                continue;
            }
            match c {
                SketchConstraint::Distance { value: v, .. } => {
                    if !value.is_finite() || !(0.0..=MAX_SKETCH_DIM_MM).contains(&value) {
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
                SketchConstraint::Radius {
                    circle, value: v, ..
                } => {
                    let is_ellipse = entities
                        .iter()
                        .any(|e| matches!(e, SketchEntity::Ellipse { id, .. } if *id == *circle));
                    let valid = if is_ellipse {
                        is_valid_ellipse_radius(value)
                    } else {
                        is_valid_pos_dim(value)
                    };
                    if !valid {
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
        let l1 = self.add_line(start, mid_pt, construction);
        let l2 = self.add_line(mid_pt, end, construction);
        self.trim_entity(line_id);
        Some((mid_pt, l1, l2))
    }

    /// Collects all intersection parameter values `t in [0.0, 1.0]` along segment `seg_a -> seg_b`
    /// against every other curve/primitive entity in the sketch (`Line`, `Circle`, `Rectangle`,
    /// `Arc`, `Slot`, `Ellipse`, and `Spline`).
    fn collect_segment_intersections(
        &self,
        seg_a: [f64; 2],
        seg_b: [f64; 2],
        skip_id: EntityId,
        u_tol: f64,
    ) -> Vec<f64> {
        let mut ts = Vec::new();
        let seg_dx = seg_b[0] - seg_a[0];
        let seg_dy = seg_b[1] - seg_a[1];
        let eval_seg = |t: f64| -> [f64; 2] { [seg_a[0] + t * seg_dx, seg_a[1] + t * seg_dy] };
        let u_range = (-u_tol)..=(1.0 + u_tol);

        for ent in &self.entities {
            if ent.id() == skip_id {
                continue;
            }
            match ent {
                SketchEntity::Line {
                    start: s2, end: e2, ..
                } => {
                    if let (Some(c), Some(d)) = (self.point_coords(*s2), self.point_coords(*e2)) {
                        if let Some((t, u)) = seg_seg_intersection(seg_a, seg_b, c, d) {
                            if (0.0..=1.0).contains(&t) && u_range.contains(&u) {
                                ts.push(t);
                            }
                        }
                    }
                }
                SketchEntity::Circle { center, radius, .. } => {
                    if is_valid_pos_dim(*radius) {
                        if let Some(c) = self.point_coords(*center) {
                            ts.extend(seg_circle_intersections(seg_a, seg_b, c, *radius));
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
                        let rs = (s[0] - c[0]).hypot(s[1] - c[1]);
                        let re = (e[0] - c[0]).hypot(e[1] - c[1]);
                        let r = 0.5 * (rs + re);
                        if is_valid_pos_dim(r) {
                            let a0 = (s[1] - c[1]).atan2(s[0] - c[0]);
                            let sweep = arc_sweep_angle(c, s, e, *ccw);
                            for t in seg_circle_intersections(seg_a, seg_b, c, r) {
                                let p = eval_seg(t);
                                let ap = (p[1] - c[1]).atan2(p[0] - c[0]);
                                let on_arc = if *ccw {
                                    let delta = (ap - a0).rem_euclid(std::f64::consts::TAU);
                                    delta <= sweep + 1e-4 || (std::f64::consts::TAU - delta) <= 1e-4
                                } else {
                                    let delta = (a0 - ap).rem_euclid(std::f64::consts::TAU);
                                    delta <= (-sweep) + 1e-4
                                        || (std::f64::consts::TAU - delta) <= 1e-4
                                };
                                if on_arc {
                                    ts.push(t);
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
                        let corners = [
                            [cx - hw, cy - hh],
                            [cx + hw, cy - hh],
                            [cx + hw, cy + hh],
                            [cx - hw, cy + hh],
                        ];
                        for k in 0..4 {
                            if let Some((t, u)) =
                                seg_seg_intersection(seg_a, seg_b, corners[k], corners[(k + 1) % 4])
                            {
                                if (0.0..=1.0).contains(&t) && u_range.contains(&u) {
                                    ts.push(t);
                                }
                            }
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
                    if is_valid_slot(*x1, *y1, *x2, *y2, *width) {
                        let r = width * 0.5;
                        let sdx = x2 - x1;
                        let sdy = y2 - y1;
                        let slen = sdx.hypot(sdy);
                        if slen < 1e-4 {
                            ts.extend(seg_circle_intersections(seg_a, seg_b, [*x1, *y1], r));
                        } else {
                            let ux = sdx / slen;
                            let uy = sdy / slen;
                            let nx = -uy;
                            let ny = ux;
                            let a1 = [x1 + nx * r, y1 + ny * r];
                            let a2 = [x2 + nx * r, y2 + ny * r];
                            let b2 = [x2 - nx * r, y2 - ny * r];
                            let b1 = [x1 - nx * r, y1 - ny * r];
                            for (c, d) in [(a1, a2), (b2, b1)] {
                                if let Some((t, u)) = seg_seg_intersection(seg_a, seg_b, c, d) {
                                    if (0.0..=1.0).contains(&t) && u_range.contains(&u) {
                                        ts.push(t);
                                    }
                                }
                            }
                            for t in seg_circle_intersections(seg_a, seg_b, [*x2, *y2], r) {
                                let p = eval_seg(t);
                                if (p[0] - x2) * ux + (p[1] - y2) * uy >= -1e-4 * r {
                                    ts.push(t);
                                }
                            }
                            for t in seg_circle_intersections(seg_a, seg_b, [*x1, *y1], r) {
                                let p = eval_seg(t);
                                if (p[0] - x1) * ux + (p[1] - y1) * uy <= 1e-4 * r {
                                    ts.push(t);
                                }
                            }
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
                    if is_valid_ellipse_radius(*rx)
                        && is_valid_ellipse_radius(*ry)
                        && rotation_rad.is_finite()
                    {
                        if let Some([cx, cy]) = self.point_coords(*center) {
                            let (sin_r, cos_r) = rotation_rad.sin_cos();
                            let to_unit = |p: [f64; 2]| -> [f64; 2] {
                                let vx = p[0] - cx;
                                let vy = p[1] - cy;
                                [
                                    (vx * cos_r + vy * sin_r) / *rx,
                                    (-vx * sin_r + vy * cos_r) / *ry,
                                ]
                            };
                            let ua = to_unit(seg_a);
                            let ub = to_unit(seg_b);
                            ts.extend(seg_circle_intersections(ua, ub, [0.0, 0.0], 1.0));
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
                            let poly = evaluate_spline_2d(&pts, *closed, 32);
                            if poly.len() >= 2 {
                                let seg_count = if *closed { poly.len() } else { poly.len() - 1 };
                                for k in 0..seg_count {
                                    let p0 = poly[k];
                                    let p1 = poly[(k + 1) % poly.len()];
                                    if let Some((t, u)) = seg_seg_intersection(seg_a, seg_b, p0, p1)
                                    {
                                        if (0.0..=1.0).contains(&t) && u_range.contains(&u) {
                                            ts.push(t);
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
                SketchEntity::Point { .. } => {}
            }
        }
        ts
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
        for t in self.collect_segment_intersections(a, b, line_id, 0.005) {
            if t > 0.005 && t < 0.995 {
                ts.push(t);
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

        if t_lo > 0.005 {
            let p_lo = self.add_point(a[0] + t_lo * dx, a[1] + t_lo * dy, false);
            self.add_line(start, p_lo, construction);
        }
        if t_hi < 0.995 {
            let p_hi = self.add_point(a[0] + t_hi * dx, a[1] + t_hi * dy, false);
            self.add_line(p_hi, end, construction);
        }
        self.trim_entity(line_id);
        true
    }

    /// Extends the endpoint of `line_id` nearest to `(near_x, near_y)` until it meets the closest
    /// intersecting line, circle, arc, rectangle, slot, ellipse, or spline in the sketch.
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

        const RAY_LEN: f64 = 10_000.0;
        let far = [origin[0] + dir[0] * RAY_LEN, origin[1] + dir[1] * RAY_LEN];
        let mut best_dist = f64::INFINITY;
        let mut best_xy: Option<[f64; 2]> = None;

        for t in self.collect_segment_intersections(origin, far, line_id, 1e-4) {
            let dist = t * RAY_LEN;
            if dist > 1e-3 && dist < best_dist {
                best_dist = dist;
                best_xy = Some([origin[0] + dir[0] * dist, origin[1] + dir[1] * dist]);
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

        self.rebind_trimmed_corner(shared, other_a, p_ta, ta, other_b, p_tb, tb, v);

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
        self.rebind_trimmed_corner(shared, other_a, p_ta, ta, other_b, p_tb, tb, v);
        Ok(self.add_line(p_ta, p_tb, false))
    }

    /// Migrates Horizontal/Vertical and axis-aligned dimensional constraints from a trimmed
    /// corner vertex `shared` onto the new trim endpoints `(p_ta, p_tb)` and removes `shared`
    /// if no entity references it anymore.
    #[allow(clippy::too_many_arguments)]
    fn rebind_trimmed_corner(
        &mut self,
        shared: EntityId,
        other_a: EntityId,
        p_ta: EntityId,
        ta: [f64; 2],
        other_b: EntityId,
        p_tb: EntityId,
        tb: [f64; 2],
        v: [f64; 2],
    ) {
        let ta_same_x = (ta[0] - v[0]).abs() <= 1e-9;
        let tb_same_x = (tb[0] - v[0]).abs() <= 1e-9;
        let ta_same_y = (ta[1] - v[1]).abs() <= 1e-9;
        let tb_same_y = (tb[1] - v[1]).abs() <= 1e-9;

        for c in &mut self.constraints {
            match c {
                SketchConstraint::Horizontal { a, b, .. }
                | SketchConstraint::Vertical { a, b, .. } => {
                    if *a == shared && *b == other_a {
                        *a = p_ta;
                    } else if *b == shared && *a == other_a {
                        *b = p_ta;
                    } else if *a == shared && *b == other_b {
                        *a = p_tb;
                    } else if *b == shared && *a == other_b {
                        *b = p_tb;
                    }
                }
                SketchConstraint::HorizontalDistance { a, b, .. }
                    if *a == shared || *b == shared =>
                {
                    let repl = if tb_same_x && *a != other_b && *b != other_b {
                        Some(p_tb)
                    } else if ta_same_x && *a != other_a && *b != other_a {
                        Some(p_ta)
                    } else {
                        None
                    };
                    if let Some(np) = repl {
                        if *a == shared {
                            *a = np;
                        } else {
                            *b = np;
                        }
                    }
                }
                SketchConstraint::VerticalDistance { a, b, .. } if *a == shared || *b == shared => {
                    let repl = if ta_same_y && *a != other_a && *b != other_a {
                        Some(p_ta)
                    } else if tb_same_y && *a != other_b && *b != other_b {
                        Some(p_tb)
                    } else {
                        None
                    };
                    if let Some(np) = repl {
                        if *a == shared {
                            *a = np;
                        } else {
                            *b = np;
                        }
                    }
                }
                _ => {}
            }
        }

        let still_used_by_entity = self.entities.iter().any(|e| match e {
            SketchEntity::Line { start, end, .. } => *start == shared || *end == shared,
            SketchEntity::Circle { center, .. } | SketchEntity::Ellipse { center, .. } => {
                *center == shared
            }
            SketchEntity::Arc {
                center, start, end, ..
            } => *center == shared || *start == shared || *end == shared,
            SketchEntity::Spline { control_points, .. } => control_points.contains(&shared),
            _ => false,
        });
        if !still_used_by_entity {
            self.entities.retain(|e| e.id() != shared);
            self.constraints.retain(|c| !constraint_refs(c, shared));
        }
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
                                    let id = self.alloc_entity_id();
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
                                let id = self.alloc_entity_id();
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

        for c in &self.constraints {
            let cid = c.id();
            if self.is_constraint_driven(cid) {
                continue;
            }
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

        // Push implicit rigid-arc invariants AFTER explicit user constraints so sequential
        // redundancy detection blames the implicit equation instead of user Distance constraints.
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
                        let r_s = ((s[0] - c[0]).powi(2) + (s[1] - c[1]).powi(2) + 1e-18).sqrt();
                        let r_e = ((e[0] - c[0]).powi(2) + (e[1] - c[1]).powi(2) + 1e-18).sqrt();
                        (r_s - r_e).abs() > 1e-6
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
        SOLVE_CALL_COUNT.fetch_add(1, Ordering::Relaxed);
        let validation_errors = self.validate_inputs();
        let sys = self.build_system();
        let mut x_vec = sys.x0.clone();
        let n = x_vec.len();
        let tol = 1e-6;

        let mut var_min: Vec<Option<f64>> = vec![None; n];
        for &idx in sys.var_map_rad.values() {
            if idx < n {
                var_min[idx] = Some(1e-4);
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
        let mut seen_ent_ids: HashSet<EntityId> = HashSet::with_capacity(self.entities.len());
        let mut point_ids_set: HashSet<EntityId> = HashSet::new();
        for ent in &self.entities {
            if !seen_ent_ids.insert(ent.id()) {
                has_invalid_non_primitive = true;
                non_finite_entities.insert(ent.id());
            }
            if let SketchEntity::Point { id, .. } = ent {
                point_ids_set.insert(*id);
            }
        }

        for ent in &self.entities {
            match ent {
                SketchEntity::Line { id, start, end, .. } => {
                    if start == end
                        || !point_ids_set.contains(start)
                        || !point_ids_set.contains(end)
                    {
                        has_invalid_non_primitive = true;
                        non_finite_entities.insert(*id);
                    }
                }
                SketchEntity::Arc {
                    id,
                    center,
                    start,
                    end,
                    ..
                } => {
                    if center == start
                        || center == end
                        || !point_ids_set.contains(center)
                        || !point_ids_set.contains(start)
                        || !point_ids_set.contains(end)
                    {
                        has_invalid_non_primitive = true;
                        non_finite_entities.insert(*id);
                    }
                }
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
            }
        }
        for c in &self.constraints {
            if self.is_constraint_driven(c.id()) {
                continue;
            }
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
                SketchConstraint::Radius { circle, value, .. } => {
                    let valid_r = if sys.var_map_ellipse.contains_key(&circle) {
                        is_valid_ellipse_radius(value)
                    } else {
                        is_valid_pos_dim(value)
                    };
                    (!value.is_finite(), !valid_r)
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
                has_non_finite: true,
                branch_flips_detected: 0,
                branch_preserved: true,
            };
        }
        let has_structural_validation_err = !validation_errors.is_empty()
            || !invalid_primitives.is_empty()
            || has_invalid_non_primitive;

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

        // Pre-index point slots & geometric edges for connected-component solution-branch tracking.
        let mut pt_slot_map: HashMap<EntityId, PSlot> = HashMap::new();
        for ent in &self.entities {
            if let SketchEntity::Point {
                id, x, y, fixed, ..
            } = *ent
            {
                if fixed {
                    pt_slot_map.insert(id, PSlot::Fixed([x, y]));
                } else if let Some(&idx) = sys.var_map_pt.get(&id) {
                    pt_slot_map.insert(id, PSlot::Var(idx));
                }
            }
        }
        let mut angle_driven_lines: HashSet<EntityId> = HashSet::new();
        for c in &self.constraints {
            if let SketchConstraint::Angle { line_a, line_b, .. } = *c {
                angle_driven_lines.insert(line_a);
                angle_driven_lines.insert(line_b);
            }
        }
        // Adjacency list for topological corner-orientation invariants (Lines, Arcs, Distance pairs).
        let mut point_neighbors: HashMap<EntityId, Vec<EntityId>> = HashMap::new();
        let mut add_undirected_edge = |u: EntityId, v: EntityId| {
            if u != v {
                let nu = point_neighbors.entry(u).or_default();
                if !nu.contains(&v) {
                    nu.push(v);
                }
                let nv = point_neighbors.entry(v).or_default();
                if !nv.contains(&u) {
                    nv.push(u);
                }
            }
        };
        let mut non_angle_line_slots: Vec<(PSlot, PSlot)> = Vec::new();
        for ent in &self.entities {
            match *ent {
                SketchEntity::Line { id, start, end, .. } => {
                    add_undirected_edge(start, end);
                    if !angle_driven_lines.contains(&id) {
                        if let (Some(&sa), Some(&sb)) =
                            (pt_slot_map.get(&start), pt_slot_map.get(&end))
                        {
                            non_angle_line_slots.push((sa, sb));
                        }
                    }
                }
                SketchEntity::Arc {
                    center, start, end, ..
                } => {
                    add_undirected_edge(center, start);
                    add_undirected_edge(center, end);
                }
                _ => {}
            }
        }
        for c in &self.constraints {
            if let SketchConstraint::Distance { a, b, .. } = *c {
                add_undirected_edge(a, b);
            }
        }

        let mut var_status = vec![SolveStatus::UnderDefined; n];
        let mut iterations = 0usize;
        let mut total_rank = 0usize;
        let mut total_equations = 0usize;
        let mut max_res = 0.0_f64;
        let mut any_non_finite_residual = false;
        let mut any_comp_inconsistent = false;
        let mut any_comp_not_converged = false;
        let mut any_comp_over_defined = false;
        let mut total_branch_flips = 0usize;
        let mut conflicting_constraints: Vec<ConstraintId> = non_finite_constraints;
        let mut redundant_constraints: Vec<ConstraintId> = Vec::new();

        // Solve each connected component independently with damped Householder QR
        // + residual homotopy continuation guard to preserve geometric solution branches.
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
            let comp_var_set: HashSet<usize> = vars.iter().copied().collect();
            let invariants = BranchInvariants::build_for_component(
                &x_vec,
                &comp_var_set,
                &pt_slot_map,
                &point_neighbors,
                &non_angle_line_slots,
                &sys,
                c_indices,
            );
            let (mut r_comp, _) = sys.residuals_subset(&x_vec, c_indices);
            let r_comp_init = r_comp.clone();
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
                // Deterministic coincident-point singularity escape for Distance(value > 0):
                // if two Distance-constrained points start at identical coordinates (dx=dy=0),
                // the Euclidean distance Jacobian row vanishes. Separate non-fixed point(s) by a
                // tiny deterministic oblique vector before running LM while preserving x_comp_init.
                if initial_max_res.is_some_and(|m| m > tol) {
                    let mut nudged_any = false;
                    let mut pair_k = 0usize;
                    for &c_idx in c_indices {
                        if let CC::Distance { a, b, value } = sys.compiled[c_idx].kind {
                            if value > 1e-9 {
                                let pa = match a {
                                    PSlot::Fixed(v) => v,
                                    PSlot::Var(i) => [x_vec[i], x_vec[i + 1]],
                                };
                                let pb = match b {
                                    PSlot::Fixed(v) => v,
                                    PSlot::Var(i) => [x_vec[i], x_vec[i + 1]],
                                };
                                if (pb[0] - pa[0]).hypot(pb[1] - pa[1]) < 1e-9 {
                                    let theta = 0.643_501_108_793_284_4
                                        + (pair_k as f64) * 2.399_963_229_728_653;
                                    let (uy, ux) = theta.sin_cos();
                                    let eps = (value * 0.05).clamp(1e-3, 1.0);
                                    match (a, b) {
                                        (PSlot::Fixed(_), PSlot::Var(bi)) => {
                                            x_vec[bi] += ux * eps;
                                            x_vec[bi + 1] += uy * eps;
                                            nudged_any = true;
                                            pair_k += 1;
                                        }
                                        (PSlot::Var(ai), PSlot::Fixed(_)) => {
                                            x_vec[ai] -= ux * eps;
                                            x_vec[ai + 1] -= uy * eps;
                                            nudged_any = true;
                                            pair_k += 1;
                                        }
                                        (PSlot::Var(ai), PSlot::Var(bi)) if ai != bi => {
                                            x_vec[ai] -= 0.5 * ux * eps;
                                            x_vec[ai + 1] -= 0.5 * uy * eps;
                                            x_vec[bi] += 0.5 * ux * eps;
                                            x_vec[bi + 1] += 0.5 * uy * eps;
                                            nudged_any = true;
                                            pair_k += 1;
                                        }
                                        _ => {}
                                    }
                                }
                            }
                        }
                    }
                    if nudged_any {
                        let (r_nudged, _) = sys.residuals_subset(&x_vec, c_indices);
                        if max_abs_residual(&r_nudged).is_some() {
                            for (k, &g) in vars.iter().enumerate() {
                                x_best_comp[k] = x_vec[g];
                            }
                            cost_cur = r_nudged.iter().map(|v| v * v).sum();
                            r_comp = r_nudged;
                        } else {
                            for (k, &g) in vars.iter().enumerate() {
                                x_vec[g] = x_comp_init[k];
                            }
                        }
                    }
                }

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

                // Saddle-point escape for TangentLineCircle (circle center on tangent line)
                // and Distance(value > 0) (points landed coincident during intermediate steps).
                if !comp_non_finite && max_abs_residual(&r_comp).is_some_and(|m| m > tol) {
                    let mut nudge_deltas: Vec<(usize, f64)> = Vec::new();
                    let mut dist_pair_k = 0usize;
                    for &c_idx in c_indices {
                        let eval_p = |slot: PSlot| -> [f64; 2] {
                            match slot {
                                PSlot::Fixed(v) => v,
                                PSlot::Var(i) => [x_vec[i], x_vec[i + 1]],
                            }
                        };
                        match sys.compiled[c_idx].kind {
                            CC::TangentLineCircle { p0, p1, c, .. } => {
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
                            CC::Distance { a, b, value } if value > 1e-9 => {
                                let pa = eval_p(a);
                                let pb = eval_p(b);
                                if (pb[0] - pa[0]).hypot(pb[1] - pa[1]) < 1e-6 {
                                    let theta = 0.643_501_108_793_284_4
                                        + (dist_pair_k as f64) * 2.399_963_229_728_653;
                                    let (uy, ux) = theta.sin_cos();
                                    let eps = (value * 0.05).clamp(1e-3, 1.0);
                                    match (a, b) {
                                        (PSlot::Fixed(_), PSlot::Var(bi)) => {
                                            nudge_deltas.push((bi, ux * eps));
                                            nudge_deltas.push((bi + 1, uy * eps));
                                            dist_pair_k += 1;
                                        }
                                        (PSlot::Var(ai), PSlot::Fixed(_)) => {
                                            nudge_deltas.push((ai, -ux * eps));
                                            nudge_deltas.push((ai + 1, -uy * eps));
                                            dist_pair_k += 1;
                                        }
                                        (PSlot::Var(ai), PSlot::Var(bi)) if ai != bi => {
                                            nudge_deltas.push((ai, -0.5 * ux * eps));
                                            nudge_deltas.push((ai + 1, -0.5 * uy * eps));
                                            nudge_deltas.push((bi, 0.5 * ux * eps));
                                            nudge_deltas.push((bi + 1, 0.5 * uy * eps));
                                            dist_pair_k += 1;
                                        }
                                        _ => {}
                                    }
                                }
                            }
                            _ => {}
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
                                let mut cand = x_vec[g] + sign * delta;
                                if let Some(min_v) = var_min[g] {
                                    if cand < min_v {
                                        cand = min_v;
                                    }
                                }
                                if cand.is_finite() {
                                    x_vec[g] = cand.clamp(-MAX_SKETCH_DIM_MM, MAX_SKETCH_DIM_MM);
                                }
                            }
                            let mut x_try_best: Vec<f64> = vars.iter().map(|&g| x_vec[g]).collect();
                            let (mut r_sub, _) = sys.residuals_subset(&x_vec, c_indices);
                            let mut sub_lambda = 1e-6_f64;
                            for _ in 0..80 {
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
                            let sub_max = max_abs_residual(&r_sub);
                            let cur_max = max_abs_residual(&r_comp);
                            let improved = match (sub_max, cur_max) {
                                (Some(sm), Some(cm)) => {
                                    sub_cost.is_finite()
                                        && (sm < cm - 1e-9
                                            || (sm <= cm + 1e-9 && sub_cost < cost_cur))
                                }
                                _ => false,
                            };
                            if improved {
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

                // Residual Homotopy Continuation guard:
                // When direct Gauss-Newton jumped to a mirrored/flipped solution branch (`flips > 0`)
                // OR stalled on a large parameter jump (`direct_max > tol`), trace the continuous
                // manifold H(x, t) = r(x) - (1 - t)*r(x_0) = 0 from t = 0 to t = 1 using the exact
                // AD Jacobian J(x). Adopt the homotopy branch whenever it strictly reduces branch
                // flips (or rescues convergence without adding flips).
                let direct_max_opt = max_abs_residual(&r_comp);
                let direct_flips = if !comp_non_finite {
                    invariants.count_flips(&x_vec)
                } else {
                    0
                };
                let needs_homotopy = initial_max_res.is_some_and(|im| im > tol)
                    && ((direct_max_opt.is_some_and(|dm| dm <= tol) && direct_flips > 0)
                        || direct_max_opt.is_none_or(|dm| dm > tol));
                if needs_homotopy {
                    if let Some((x_hom_comp, r_hom, hom_iters)) = solve_component_homotopy(
                        &sys,
                        c_indices,
                        vars,
                        &global_to_local,
                        &var_min,
                        &x_vec,
                        &x_comp_init,
                        &r_comp_init,
                        &invariants,
                    ) {
                        let mut x_probe = x_vec.clone();
                        for (k, &g) in vars.iter().enumerate() {
                            x_probe[g] = x_hom_comp[k];
                        }
                        let hom_max_opt = max_abs_residual(&r_hom);
                        let hom_flips = invariants.count_flips(&x_probe);
                        let direct_disp: f64 = vars
                            .iter()
                            .enumerate()
                            .map(|(k, &g)| (x_vec[g] - x_comp_init[k]).powi(2))
                            .sum::<f64>()
                            .sqrt();
                        let hom_disp: f64 = vars
                            .iter()
                            .enumerate()
                            .map(|(k, _)| (x_hom_comp[k] - x_comp_init[k]).powi(2))
                            .sum::<f64>()
                            .sqrt();
                        let adopt_homotopy = match (direct_max_opt, hom_max_opt) {
                            (Some(dm), Some(hm)) if dm <= tol => {
                                hm <= tol
                                    && (hom_flips < direct_flips
                                        || (hom_flips == direct_flips
                                            && hom_disp + 1e-6 < direct_disp))
                            }
                            (Some(dm), Some(hm)) => {
                                (hm <= tol && dm > tol)
                                    || (hm < dm - 1e-6 && hom_flips <= direct_flips)
                            }
                            (None, Some(_)) => true,
                            _ => false,
                        };
                        if adopt_homotopy {
                            for (k, &g) in vars.iter().enumerate() {
                                x_vec[g] = x_hom_comp[k];
                            }
                            cost_cur = r_hom.iter().map(|v| v * v).sum();
                            r_comp = r_hom;
                            comp_iters = comp_iters.max(hom_iters);
                            comp_non_finite = false;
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

            // Guard against degenerate zero-length lines trivially satisfying Parallel / Perpendicular /
            // Symmetric / Angle constraints with residual 0.0.
            let eval_slot = |slot: &PSlot| -> [f64; 2] {
                match *slot {
                    PSlot::Fixed(v) => v,
                    PSlot::Var(i) => [x_vec[i], x_vec[i + 1]],
                }
            };
            let seg_degenerate = |a: &PSlot, b: &PSlot| -> bool {
                let pa = eval_slot(a);
                let pb = eval_slot(b);
                (pb[0] - pa[0]).hypot(pb[1] - pa[1]) < 1e-7
            };
            let mut comp_degen_line = false;
            for &c_idx in c_indices {
                let c_item = &sys.compiled[c_idx];
                let bad = match &c_item.kind {
                    CC::Parallel { p0, p1, q0, q1 }
                    | CC::Perpendicular { p0, p1, q0, q1 }
                    | CC::Angle { p0, p1, q0, q1, .. } => {
                        seg_degenerate(p0, p1) || seg_degenerate(q0, q1)
                    }
                    CC::Symmetric { q0, q1, .. } => seg_degenerate(q0, q1),
                    CC::TangentLineCircle { p0, p1, .. } => seg_degenerate(p0, p1),
                    _ => false,
                };
                if bad {
                    comp_degen_line = true;
                    if let Some(cid) = c_item.id {
                        if !conflicting_constraints.contains(&cid) {
                            conflicting_constraints.push(cid);
                        }
                    }
                }
            }
            if comp_degen_line {
                max_res = max_res.max(1.0);
            }

            let comp_status = if comp_non_finite {
                SolveStatus::NotConverged
            } else if comp_degen_line {
                SolveStatus::Inconsistent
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
            match comp_status {
                SolveStatus::Inconsistent => any_comp_inconsistent = true,
                SolveStatus::NotConverged => any_comp_not_converged = true,
                SolveStatus::OverDefined => any_comp_over_defined = true,
                SolveStatus::FullyDefined | SolveStatus::UnderDefined => {}
            }
            // Transactional per-component rollback: NEVER leave a failed/inconsistent component
            // with corrupted intermediate or nudged coordinates! Healthy disjoint components still commit.
            if matches!(
                comp_status,
                SolveStatus::Inconsistent | SolveStatus::NotConverged
            ) || has_structural_validation_err
            {
                for (k, &g) in vars.iter().enumerate() {
                    x_vec[g] = x_comp_init[k];
                }
            } else {
                total_branch_flips += invariants.count_flips(&x_vec);
            }
            for &g in vars {
                var_status[g] = comp_status;
            }
        }

        // Evaluate 0-variable equations (constraints whose referenced points are all fixed).
        if !const_compiled.is_empty() {
            let (r_const, owners_const) = sys.residuals_subset(&x_vec, &const_compiled);
            total_equations += r_const.len();
            let eval_slot_const = |slot: &PSlot| -> [f64; 2] {
                match *slot {
                    PSlot::Fixed(v) => v,
                    PSlot::Var(i) => [x_vec[i], x_vec[i + 1]],
                }
            };
            let seg_degenerate_const = |a: &PSlot, b: &PSlot| -> bool {
                let pa = eval_slot_const(a);
                let pb = eval_slot_const(b);
                (pb[0] - pa[0]).hypot(pb[1] - pa[1]) < 1e-7
            };
            let mut const_inconsistent = false;
            for &c_idx in &const_compiled {
                let c_item = &sys.compiled[c_idx];
                let bad = match &c_item.kind {
                    CC::Parallel { p0, p1, q0, q1 }
                    | CC::Perpendicular { p0, p1, q0, q1 }
                    | CC::Angle { p0, p1, q0, q1, .. } => {
                        seg_degenerate_const(p0, p1) || seg_degenerate_const(q0, q1)
                    }
                    CC::Symmetric { q0, q1, .. } => seg_degenerate_const(q0, q1),
                    CC::TangentLineCircle { p0, p1, .. } => seg_degenerate_const(p0, p1),
                    _ => false,
                };
                if bad {
                    const_inconsistent = true;
                    max_res = max_res.max(1.0);
                    if let Some(cid) = c_item.id {
                        if !conflicting_constraints.contains(&cid) {
                            conflicting_constraints.push(cid);
                        }
                    }
                }
            }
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
                    if val.abs() > tol {
                        const_inconsistent = true;
                        if !conflicting_constraints.contains(&cid) {
                            conflicting_constraints.push(cid);
                        }
                    }
                } else if val.abs() > tol {
                    const_inconsistent = true;
                }
            }
            if const_inconsistent {
                any_comp_inconsistent = true;
            } else if !r_const.is_empty() {
                any_comp_over_defined = true;
            }
        }

        // Transactional write-back: ONLY write solved coordinates for variables belonging to
        // converged components (never mutate geometry of Inconsistent/NotConverged components or
        // sketches with structural validation errors).
        let is_committable_var = |idx: usize| -> bool {
            idx < var_status.len()
                && matches!(
                    var_status[idx],
                    SolveStatus::FullyDefined
                        | SolveStatus::UnderDefined
                        | SolveStatus::OverDefined
                )
        };
        if n > 0 && !any_non_finite_residual && !has_structural_validation_err {
            for ent in &mut self.entities {
                match ent {
                    SketchEntity::Point { id, x, y, .. } => {
                        if let Some(&idx) = sys.var_map_pt.get(id) {
                            if is_committable_var(idx)
                                && is_committable_var(idx + 1)
                                && is_valid_coord(x_vec[idx])
                                && is_valid_coord(x_vec[idx + 1])
                            {
                                *x = x_vec[idx];
                                *y = x_vec[idx + 1];
                            }
                        }
                    }
                    SketchEntity::Circle { id, radius, .. } => {
                        if let Some(&idx) = sys.var_map_rad.get(id) {
                            if is_committable_var(idx)
                                && x_vec[idx].is_finite()
                                && x_vec[idx] <= MAX_SKETCH_DIM_MM
                            {
                                *radius = x_vec[idx].clamp(1e-4, MAX_SKETCH_DIM_MM);
                            }
                        }
                    }
                    SketchEntity::Ellipse { id, rx, ry, .. } => {
                        if let Some(&(rx_idx, ry_idx)) = sys.var_map_ellipse.get(id) {
                            if is_committable_var(rx_idx)
                                && x_vec[rx_idx].is_finite()
                                && x_vec[rx_idx] <= MAX_SKETCH_DIM_MM
                            {
                                *rx = x_vec[rx_idx].clamp(1e-3, MAX_SKETCH_DIM_MM);
                            }
                            if is_committable_var(ry_idx)
                                && x_vec[ry_idx].is_finite()
                                && x_vec[ry_idx] <= MAX_SKETCH_DIM_MM
                            {
                                *ry = x_vec[ry_idx].clamp(1e-3, MAX_SKETCH_DIM_MM);
                            }
                        }
                    }
                    _ => {}
                }
            }
        }

        if !any_non_finite_residual && !has_structural_validation_err {
            self.sync_driven_dimensions();
        }

        let m = total_equations;
        let rank = total_rank;
        let dof = (n as i32) - (rank as i32);
        let redundant_equations = m.saturating_sub(rank);

        // Aggregate per-component status strictly so a disjoint OverDefined component + a disjoint
        // NotConverged component can NEVER be conflated into Inconsistent.
        let status = if any_non_finite_residual {
            max_res = max_res.max(1e9);
            SolveStatus::NotConverged
        } else if has_structural_validation_err || any_comp_inconsistent {
            if has_structural_validation_err {
                max_res = max_res.max(1.0);
            }
            SolveStatus::Inconsistent
        } else if any_comp_not_converged {
            SolveStatus::NotConverged
        } else if any_comp_over_defined || redundant_equations > 0 {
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
            has_non_finite: any_non_finite_residual,
            branch_flips_detected: total_branch_flips,
            branch_preserved: total_branch_flips == 0,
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

    /// Classifies sketch constraint health with strict semantic separation between:
    /// - [`ConflictAnalysis::Consistent`]: solvable sketch with zero conflicts,
    /// - [`ConflictAnalysis::VerifiedMinimalCore`]: proven irreducible Minimal Unsatisfiable Subset (MUS),
    /// - [`ConflictAnalysis::SuspectedConflict`]: solver failed to converge (`NotConverged` — numerical
    ///   conditioning / bad seed rather than a proven geometric contradiction),
    /// - [`ConflictAnalysis::BudgetExceeded`]: probe budget exhausted before verifying minimality,
    /// - [`ConflictAnalysis::NumericalFailure`]: non-finite residual encountered.
    pub fn analyze_conflicts(&self) -> ConflictAnalysis {
        self.analyze_conflicts_with_budget(128)
    }

    /// Runs deletion-based conflict analysis with an explicit solver-probe budget.
    pub fn analyze_conflicts_with_budget(&self, max_probes: usize) -> ConflictAnalysis {
        if self.constraints.is_empty() {
            return ConflictAnalysis::Consistent;
        }
        let mut base = self.clone();
        let base_report = base.solve();
        if base_report.has_non_finite || !base_report.max_residual.is_finite() {
            return ConflictAnalysis::NumericalFailure;
        }
        if matches!(
            base_report.status,
            SolveStatus::FullyDefined | SolveStatus::UnderDefined | SolveStatus::OverDefined
        ) && base_report.conflicting_constraints.is_empty()
            && base_report.max_residual <= 1e-5
        {
            return ConflictAnalysis::Consistent;
        }

        // FIX-07: Strictly separate `NotConverged` (numerical conditioning / local minimum)
        // from proven `Inconsistent` geometric contradictions!
        if base_report.status == SolveStatus::NotConverged {
            let mut suspected = base_report.conflicting_constraints;
            suspected.sort_unstable();
            return ConflictAnalysis::SuspectedConflict(suspected);
        }

        // Guard against entity-level invalidity (e.g. degenerate zero-width Rectangle/Slot or
        // duplicate EntityId): if removing ALL constraints still leaves the sketch Inconsistent,
        // the conflict is NOT a constraint MUS and must NEVER return `VerifiedMinimalCore(vec![])`.
        let mut entity_only = self.clone();
        entity_only.constraints.clear();
        let entity_rep = entity_only.solve();
        if entity_rep.has_non_finite || !entity_rep.max_residual.is_finite() {
            return ConflictAnalysis::NumericalFailure;
        }
        if matches!(
            entity_rep.status,
            SolveStatus::Inconsistent | SolveStatus::NotConverged
        ) {
            return ConflictAnalysis::SuspectedConflict(Vec::new());
        }

        // Order deletion attempts with non-conflicting constraints FIRST so healthy geometry
        // constraints are stripped immediately, leaving the minimal contradictory core intact.
        let mut try_order: Vec<ConstraintId> = Vec::with_capacity(self.constraints.len());
        for c in &self.constraints {
            if !base_report.conflicting_constraints.contains(&c.id()) {
                try_order.push(c.id());
            }
        }
        for c in &self.constraints {
            if base_report.conflicting_constraints.contains(&c.id()) {
                try_order.push(c.id());
            }
        }

        let mut reduced = self.clone();
        let mut probes = 0usize;
        let mut budget_exceeded = false;
        let mut saw_numerical_ambiguity = false;

        for cid in try_order {
            if probes >= max_probes {
                budget_exceeded = true;
                break;
            }
            let mut trial = reduced.clone();
            if !trial.remove_constraint(cid) {
                continue;
            }
            probes += 1;
            let rep = trial.solve();
            if rep.has_non_finite || !rep.max_residual.is_finite() {
                saw_numerical_ambiguity = true;
                continue;
            }
            if rep.status == SolveStatus::Inconsistent {
                // Still geometrically inconsistent without `cid` -> `cid` is NOT needed for this MUS.
                reduced.remove_constraint(cid);
            } else if rep.status == SolveStatus::NotConverged {
                // Ambiguous numerical non-convergence when dropping `cid`: keep `cid` and avoid
                // falsely claiming proven minimality.
                saw_numerical_ambiguity = true;
            }
        }

        let mut core: Vec<ConstraintId> = reduced.constraints.iter().map(|c| c.id()).collect();
        core.sort_unstable();
        if budget_exceeded {
            ConflictAnalysis::BudgetExceeded(core)
        } else if saw_numerical_ambiguity || core.is_empty() {
            ConflictAnalysis::SuspectedConflict(core)
        } else {
            ConflictAnalysis::VerifiedMinimalCore(core)
        }
    }

    /// Convenience wrapper returning the conflict constraint IDs when a conflict or suspected core
    /// exists (empty for consistent sketches). Callers that must distinguish verified minimal cores
    /// from probe-budget limits or numerical non-convergence should call [`Self::analyze_conflicts`].
    pub fn find_minimal_conflict_core(&self) -> Vec<ConstraintId> {
        match self.analyze_conflicts() {
            ConflictAnalysis::Consistent | ConflictAnalysis::NumericalFailure => Vec::new(),
            ConflictAnalysis::VerifiedMinimalCore(ids)
            | ConflictAnalysis::SuspectedConflict(ids)
            | ConflictAnalysis::BudgetExceeded(ids) => ids,
        }
    }

    /// Unified transactional solve honoring [`BranchPolicy`]:
    /// - [`BranchPolicy::Preserve`]: commits ONLY on clean convergence, zero conflicts, finite
    ///   residual `<= 1e-6`, AND zero geometric branch inversions (`branch_preserved && branch_flips_detected == 0`).
    /// - [`BranchPolicy::AllowExplicitFlip`]: commits on clean convergence, zero conflicts, and
    ///   finite residual `<= 1e-6` while truthfully reporting any geometric flips in `SolveReport`.
    /// - [`BranchPolicy::ExploreAlternatives`]: tries the primary solve first and, if it stalls or
    ///   flips a branch, explores reflected alternative start branches around the free-entity
    ///   centroid to pick the lowest-residual consistent branch (preferring zero-flip solutions).
    ///
    /// On failure, `self` is left completely untouched and `Err(report)` is returned.
    pub fn solve_with_policy(
        &mut self,
        policy: BranchPolicy,
    ) -> Result<SolveReport, Box<SolveReport>> {
        let is_consistent = |rep: &SolveReport| -> bool {
            matches!(
                rep.status,
                SolveStatus::FullyDefined | SolveStatus::UnderDefined | SolveStatus::OverDefined
            ) && rep.max_residual.is_finite()
                && rep.max_residual <= 1e-6
                && rep.conflicting_constraints.is_empty()
        };

        let mut primary = self.clone();
        let primary_rep = primary.solve();
        let primary_ok = is_consistent(&primary_rep);
        let primary_no_flip =
            primary_rep.branch_preserved && primary_rep.branch_flips_detected == 0;

        match policy {
            BranchPolicy::Preserve => {
                if primary_ok && primary_no_flip {
                    *self = primary;
                    Ok(primary_rep)
                } else {
                    Err(Box::new(primary_rep))
                }
            }
            BranchPolicy::AllowExplicitFlip => {
                if primary_ok {
                    *self = primary;
                    Ok(primary_rep)
                } else {
                    Err(Box::new(primary_rep))
                }
            }
            BranchPolicy::ExploreAlternatives => {
                if primary_ok && primary_no_flip {
                    *self = primary;
                    return Ok(primary_rep);
                }
                let mut best: Option<(Sketch2D, SolveReport)> = if primary_ok {
                    Some((primary, primary_rep.clone()))
                } else {
                    None
                };

                // Compute centroid of fixed points (or all points if none fixed) for deterministic reflections.
                let mut sum = [0.0_f64; 2];
                let mut cnt = 0usize;
                for e in &self.entities {
                    if let SketchEntity::Point {
                        x, y, fixed: true, ..
                    } = *e
                    {
                        if x.is_finite() && y.is_finite() {
                            sum[0] += x;
                            sum[1] += y;
                            cnt += 1;
                        }
                    }
                }
                if cnt == 0 {
                    for e in &self.entities {
                        if let SketchEntity::Point { x, y, .. } = *e {
                            if x.is_finite() && y.is_finite() {
                                sum[0] += x;
                                sum[1] += y;
                                cnt += 1;
                            }
                        }
                    }
                }
                let pivot = if cnt > 0 {
                    [sum[0] / cnt as f64, sum[1] / cnt as f64]
                } else {
                    [0.0, 0.0]
                };

                for (sx, sy) in [
                    (1.0_f64, -1.0_f64),
                    (-1.0_f64, 1.0_f64),
                    (-1.0_f64, -1.0_f64),
                ] {
                    let mut alt = self.clone();
                    for e in &mut alt.entities {
                        if let SketchEntity::Point {
                            x, y, fixed: false, ..
                        } = e
                        {
                            *x = pivot[0] + (*x - pivot[0]) * sx;
                            *y = pivot[1] + (*y - pivot[1]) * sy;
                        }
                    }
                    let mut rep = alt.solve();
                    if !is_consistent(&rep) {
                        continue;
                    }
                    // P0: Always measure branch inversions relative to the ORIGINAL unmodified
                    // sketch `self` — never relative to the artificially mirrored start `alt`!
                    let flips_vs_orig = self.count_branch_flips_vs(&alt);
                    rep.branch_flips_detected = flips_vs_orig;
                    rep.branch_preserved = flips_vs_orig == 0;
                    let better = match &best {
                        None => true,
                        Some((_, cur)) => {
                            let cur_clean = cur.branch_preserved && cur.branch_flips_detected == 0;
                            let new_clean = rep.branch_preserved && rep.branch_flips_detected == 0;
                            (new_clean && !cur_clean)
                                || (new_clean == cur_clean
                                    && rep.branch_flips_detected < cur.branch_flips_detected)
                                || (new_clean == cur_clean
                                    && rep.branch_flips_detected == cur.branch_flips_detected
                                    && rep.max_residual + 1e-12 < cur.max_residual)
                        }
                    };
                    if better {
                        best = Some((alt, rep));
                    }
                }

                if let Some((best_sk, best_rep)) = best {
                    *self = best_sk;
                    Ok(best_rep)
                } else {
                    Err(Box::new(primary_rep))
                }
            }
        }
    }

    /// Counts geometric solution-branch inversions in `candidate` relative to the original
    /// configuration `self` (topological corners, non-angle-driven line directions, and
    /// tangent-line/circle half-planes). Used so alternative/reflected start explorations always
    /// report `branch_preserved` honestly against the user's original geometry.
    pub fn count_branch_flips_vs(&self, candidate: &Sketch2D) -> usize {
        let mut orig_pts: HashMap<EntityId, [f64; 2]> = HashMap::new();
        for e in &self.entities {
            if let SketchEntity::Point { id, x, y, .. } = *e {
                if x.is_finite() && y.is_finite() {
                    orig_pts.insert(id, [x, y]);
                }
            }
        }
        let mut cand_pts: HashMap<EntityId, [f64; 2]> = HashMap::new();
        for e in &candidate.entities {
            if let SketchEntity::Point { id, x, y, .. } = *e {
                if x.is_finite() && y.is_finite() {
                    cand_pts.insert(id, [x, y]);
                }
            }
        }
        let mut angle_lines: HashSet<EntityId> = HashSet::new();
        for c in &self.constraints {
            if let SketchConstraint::Angle { line_a, line_b, .. } = *c {
                angle_lines.insert(line_a);
                angle_lines.insert(line_b);
            }
        }
        let mut point_neighbors: HashMap<EntityId, Vec<EntityId>> = HashMap::new();
        let mut line_endpoints: HashMap<EntityId, (EntityId, EntityId)> = HashMap::new();
        let mut flips = 0usize;

        for e in &self.entities {
            if let SketchEntity::Line { id, start, end, .. } = *e {
                line_endpoints.insert(id, (start, end));
                point_neighbors.entry(start).or_default().push(end);
                point_neighbors.entry(end).or_default().push(start);
                if !angle_lines.contains(&id) {
                    if let (Some(&pa0), Some(&pb0), Some(&pa1), Some(&pb1)) = (
                        orig_pts.get(&start),
                        orig_pts.get(&end),
                        cand_pts.get(&start),
                        cand_pts.get(&end),
                    ) {
                        let d0 = [pb0[0] - pa0[0], pb0[1] - pa0[1]];
                        let d1 = [pb1[0] - pa1[0], pb1[1] - pa1[1]];
                        let l0 = d0[0].hypot(d0[1]);
                        let l1 = d1[0].hypot(d1[1]);
                        if l0 > 1e-3 && l1 > 1e-4 {
                            let dot = (d0[0] * d1[0] + d0[1] * d1[1]) / (l0 * l1);
                            if dot < -std::f64::consts::FRAC_1_SQRT_2 {
                                flips += 1;
                            }
                        }
                    }
                }
            }
        }

        for (pivot, nbrs) in &point_neighbors {
            if nbrs.len() < 2 {
                continue;
            }
            let (Some(&p0), Some(&p1)) = (orig_pts.get(pivot), cand_pts.get(pivot)) else {
                continue;
            };
            let m = nbrs.len().min(12);
            for i in 0..m {
                let a_id = nbrs[i];
                let (Some(&a0), Some(&a1)) = (orig_pts.get(&a_id), cand_pts.get(&a_id)) else {
                    continue;
                };
                for &c_id in &nbrs[(i + 1)..m] {
                    let (Some(&c0), Some(&c1)) = (orig_pts.get(&c_id), cand_pts.get(&c_id)) else {
                        continue;
                    };
                    let va0 = [a0[0] - p0[0], a0[1] - p0[1]];
                    let vc0 = [c0[0] - p0[0], c0[1] - p0[1]];
                    let la0 = va0[0].hypot(va0[1]);
                    let lc0 = vc0[0].hypot(vc0[1]);
                    if la0 <= 1e-3 || lc0 <= 1e-3 {
                        continue;
                    }
                    let cr0 = va0[0] * vc0[1] - va0[1] * vc0[0];
                    if cr0.abs() <= 0.02 * la0 * lc0 {
                        continue;
                    }
                    let s0 = exact::orient2d_sign(p0, a0, c0).unwrap_or(0);
                    if s0 == 0 {
                        continue;
                    }
                    let va1 = [a1[0] - p1[0], a1[1] - p1[1]];
                    let vc1 = [c1[0] - p1[0], c1[1] - p1[1]];
                    let la1 = va1[0].hypot(va1[1]);
                    let lc1 = vc1[0].hypot(vc1[1]);
                    if la1 > 1e-4 && lc1 > 1e-4 {
                        let cr1 = va1[0] * vc1[1] - va1[1] * vc1[0];
                        let s1 = exact::orient2d_sign(p1, a1, c1).unwrap_or(0);
                        if s1 == -s0 && cr1.abs() > 0.01 * la1 * lc1 {
                            flips += 1;
                        }
                    }
                }
            }
        }

        for c in &self.constraints {
            if let SketchConstraint::TangentLineCircle { line, circle, .. } = *c {
                let Some(&(s_id, e_id)) = line_endpoints.get(&line) else {
                    continue;
                };
                let center_id = self.entities.iter().find_map(|ent| match *ent {
                    SketchEntity::Circle { id, center, .. }
                    | SketchEntity::Arc { id, center, .. }
                        if id == circle =>
                    {
                        Some(center)
                    }
                    _ => None,
                });
                let Some(cid) = center_id else {
                    continue;
                };
                if let (Some(&a0), Some(&b0), Some(&c0), Some(&a1), Some(&b1), Some(&c1)) = (
                    orig_pts.get(&s_id),
                    orig_pts.get(&e_id),
                    orig_pts.get(&cid),
                    cand_pts.get(&s_id),
                    cand_pts.get(&e_id),
                    cand_pts.get(&cid),
                ) {
                    let dx0 = b0[0] - a0[0];
                    let dy0 = b0[1] - a0[1];
                    let l0 = dx0.hypot(dy0);
                    let dx1 = b1[0] - a1[0];
                    let dy1 = b1[1] - a1[1];
                    let l1 = dx1.hypot(dy1);
                    if l0 > 1e-3 && l1 > 1e-4 {
                        let sd0 = ((c0[0] - a0[0]) * dy0 - (c0[1] - a0[1]) * dx0) / l0;
                        let sd1 = ((c1[0] - a1[0]) * dy1 - (c1[1] - a1[1]) * dx1) / l1;
                        if sd0.abs() > 1e-3 && sd1 * sd0.signum() < -1e-4 {
                            flips += 1;
                        }
                    }
                }
            }
        }

        flips
    }

    /// All-or-nothing transactional sketch solve under [`BranchPolicy::Preserve`]: evaluates on a
    /// clone and commits to `self` ONLY if the entire sketch converges cleanly with zero conflicts,
    /// finite residual `<= 1e-6`, AND zero unintended geometric solution-branch inversions.
    /// Otherwise leaves `self` completely untouched and returns `Err(report)` with full diagnostics.
    pub fn solve_transactional(&mut self) -> Result<SolveReport, Box<SolveReport>> {
        self.solve_with_policy(BranchPolicy::Preserve)
    }

    /// Branch-preserving transactional sketch solve (delegates to
    /// [`Self::solve_with_policy`] with [`BranchPolicy::Preserve`]).
    pub fn solve_preserving_branch(&mut self) -> Result<SolveReport, Box<SolveReport>> {
        self.solve_with_policy(BranchPolicy::Preserve)
    }

    /// Applies the top-ranked SketchXpert repair suggestion in place (removing the suggested
    /// constraints and re-solving `self`) and returns the applied suggestion.
    /// Never mutates `self` if the repair does not strictly improve solver health.
    pub fn auto_repair(&mut self) -> Option<SketchRepairSuggestion> {
        let mut base_clone = self.clone();
        let base_report = base_clone.solve();
        let mut best = self.suggest_repairs(1).into_iter().next()?;
        let mut trial = self.clone();
        for &cid in &best.remove_constraint_ids {
            trial.remove_constraint(cid);
        }
        let report = trial.solve();
        if !is_strictly_better_report(&report, &base_report) {
            return None;
        }
        *self = trial;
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
                    let r = width * 0.5;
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
    let rs = (start[0] - center[0]).hypot(start[1] - center[1]);
    let re = (end[0] - center[0]).hypot(end[1] - center[1]);
    let r_avg = 0.5 * (rs + re);
    let sweep = arc_sweep_angle(center, start, end, ccw);
    let dx = end[0] - start[0];
    let dy = end[1] - start[1];
    let chord = dx.hypot(dy);
    if chord >= 1e-9 && r_avg >= 1e-9 {
        let (mut nx, mut ny) = (dy / chord, -dx / chord);
        if !ccw {
            nx = -nx;
            ny = -ny;
        }
        let sag = r_avg * (1.0 - (0.5 * sweep.abs()).cos());
        let mx = 0.5 * (start[0] + end[0]);
        let my = 0.5 * (start[1] + end[1]);
        return [mx + sag * nx, my + sag * ny];
    }
    let a0 = (start[1] - center[1]).atan2(start[0] - center[0]);
    let am = a0 + 0.5 * sweep;
    [center[0] + r_avg * am.cos(), center[1] + r_avg * am.sin()]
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

/// RCM-reordered sparse symmetric `LDL^T` normal-equations solver for large coupled sketch
/// components (`nc > 80`), solving `(J^T J + lambda * I) dx = -J^T r` in `O(nc * bw^2)` with
/// one iterative-refinement pass. Returns `None` if ill-conditioned so caller falls back safely
/// to exact dense Householder QR.
fn solve_damped_sparse_ldlt(
    _mc: usize,
    nc: usize,
    jac_rows: &[Vec<(usize, f64)>],
    r: &[f64],
    lambda: f64,
) -> Option<Vec<f64>> {
    use std::collections::VecDeque;

    let lam = lambda.max(1e-18);
    // 1. Assemble symmetric upper-triangle A = J^T J + lam * I and rhs = -J^T r in O(nnz).
    let mut upper_cols: Vec<Vec<(usize, f64)>> = vec![Vec::new(); nc];
    let mut diag = vec![lam; nc];
    let mut rhs = vec![0.0_f64; nc];
    for (row, &ri) in jac_rows.iter().zip(r.iter()) {
        for a in 0..row.len() {
            let (ca, va) = row[a];
            if ca >= nc || !va.is_finite() {
                return None;
            }
            rhs[ca] -= va * ri;
            diag[ca] += va * va;
            for &(cb, vb) in &row[(a + 1)..] {
                if cb >= nc || !vb.is_finite() {
                    return None;
                }
                let (lo, hi) = if ca < cb { (ca, cb) } else { (cb, ca) };
                upper_cols[hi].push((lo, va * vb));
            }
        }
    }
    let mut adj: Vec<Vec<usize>> = vec![Vec::new(); nc];
    let mut max_diag = 0.0_f64;
    for j in 0..nc {
        if !diag[j].is_finite() || diag[j] <= 0.0 {
            return None;
        }
        max_diag = max_diag.max(diag[j]);
        let col = &mut upper_cols[j];
        col.sort_unstable_by_key(|&(row, _)| row);
        let mut write = 0usize;
        for read in 0..col.len() {
            let (ri, v) = col[read];
            if write > 0 && col[write - 1].0 == ri {
                col[write - 1].1 += v;
            } else {
                col[write] = (ri, v);
                write += 1;
            }
        }
        col.truncate(write);
        for &(ri, _) in col.iter() {
            adj[j].push(ri);
            adj[ri].push(j);
        }
    }

    // 2. Reverse Cuthill-McKee (RCM) bandwidth-reducing permutation.
    let deg: Vec<usize> = adj.iter().map(|nbrs| nbrs.len()).collect();
    for nbrs in &mut adj {
        nbrs.sort_unstable_by_key(|&u| (deg[u], u));
    }
    let mut visited = vec![false; nc];
    let mut perm = Vec::with_capacity(nc);
    let mut order_by_deg: Vec<usize> = (0..nc).collect();
    order_by_deg.sort_unstable_by_key(|&u| (deg[u], u));
    let mut q = VecDeque::new();
    for &start in &order_by_deg {
        if visited[start] {
            continue;
        }
        visited[start] = true;
        q.push_back(start);
        let comp_start = perm.len();
        while let Some(u) = q.pop_front() {
            perm.push(u);
            for &v in &adj[u] {
                if !visited[v] {
                    visited[v] = true;
                    q.push_back(v);
                }
            }
        }
        perm[comp_start..].reverse();
    }
    let mut inv_perm = vec![0usize; nc];
    for (new_i, &old_i) in perm.iter().enumerate() {
        inv_perm[old_i] = new_i;
    }

    // 3. Build permuted upper-triangle CSC matrix A_p.
    let mut a_cols: Vec<Vec<(usize, f64)>> = vec![Vec::new(); nc];
    let mut a_diag = vec![0.0_f64; nc];
    for old_j in 0..nc {
        let nj = inv_perm[old_j];
        a_diag[nj] = diag[old_j];
        for &(old_i, val) in &upper_cols[old_j] {
            let ni = inv_perm[old_i];
            let (lo, hi) = if ni < nj { (ni, nj) } else { (nj, ni) };
            a_cols[hi].push((lo, val));
        }
    }
    for col in &mut a_cols {
        col.sort_unstable_by_key(|&(ri, _)| ri);
    }

    // 4. Symbolic elimination tree & column nonzero counts (Timothy Davis LDL).
    let mut parent = vec![usize::MAX; nc];
    let mut flag = vec![usize::MAX; nc];
    let mut l_nz = vec![0usize; nc];
    for k in 0..nc {
        flag[k] = k;
        for &(mut i, _) in &a_cols[k] {
            while i < k && flag[i] != k {
                if parent[i] == usize::MAX {
                    parent[i] = k;
                }
                l_nz[i] += 1;
                flag[i] = k;
                i = parent[i];
            }
        }
    }
    let mut l_ptr = vec![0usize; nc + 1];
    for k in 0..nc {
        l_ptr[k + 1] = l_ptr[k] + l_nz[k];
    }
    let nnz_l = l_ptr[nc];
    // Bail out safely if fill-in is excessively dense (rare star graphs).
    if nnz_l > nc * nc / 2 + 128 {
        return None;
    }
    let mut l_idx = vec![0usize; nnz_l];
    let mut l_val = vec![0.0_f64; nnz_l];
    let mut d_vec = vec![0.0_f64; nc];
    let mut y = vec![0.0_f64; nc];
    let mut pattern = vec![0usize; nc];
    let mut cur_nz = vec![0usize; nc];
    flag.fill(usize::MAX);

    let pivot_floor = 1e-14 * max_diag.max(1.0);
    let mut min_pivot = f64::INFINITY;
    // 5. Numeric sparse LDL^T factorization with pivot-conditioning guard.
    for k in 0..nc {
        y[k] = 0.0;
        let mut top = nc;
        flag[k] = k;
        for &(mut i, val) in &a_cols[k] {
            y[i] += val;
            let mut len = 0usize;
            while i < k && flag[i] != k {
                pattern[len] = i;
                len += 1;
                flag[i] = k;
                i = parent[i];
            }
            while len > 0 {
                len -= 1;
                top -= 1;
                pattern[top] = pattern[len];
            }
        }
        let mut d_k = a_diag[k];
        while top < nc {
            let i = pattern[top];
            top += 1;
            let yi = y[i];
            y[i] = 0.0;
            let p_end = l_ptr[i] + cur_nz[i];
            for p in l_ptr[i]..p_end {
                y[l_idx[p]] -= l_val[p] * yi;
            }
            let l_ki = yi / d_vec[i];
            d_k -= l_ki * yi;
            let dest = p_end;
            l_idx[dest] = k;
            l_val[dest] = l_ki;
            cur_nz[i] += 1;
        }
        if !d_k.is_finite() || d_k <= pivot_floor {
            return None;
        }
        if d_k < min_pivot {
            min_pivot = d_k;
        }
        d_vec[k] = d_k;
    }
    // Conditioning gate: if normal-equation pivot spread exceeds 1e10 (kappa(J) >= ~1e5),
    // reject normal equations and switch to orthogonal Sparse Givens QR to avoid kappa(J)^2 loss!
    if !min_pivot.is_finite() || max_diag / min_pivot.max(1e-30) > 1e10 {
        return None;
    }

    let solve_permuted = |b_p: &[f64]| -> Vec<f64> {
        let mut x = b_p.to_vec();
        for j in 0..nc {
            let xj = x[j];
            if xj != 0.0 {
                for p in l_ptr[j]..l_ptr[j + 1] {
                    x[l_idx[p]] -= l_val[p] * xj;
                }
            }
        }
        for j in 0..nc {
            x[j] /= d_vec[j];
        }
        for j in (0..nc).rev() {
            let mut s = x[j];
            for p in l_ptr[j]..l_ptr[j + 1] {
                s -= l_val[p] * x[l_idx[p]];
            }
            x[j] = s;
        }
        x
    };

    let matvec_permuted = |x: &[f64]| -> Vec<f64> {
        let mut out = vec![0.0_f64; nc];
        for j in 0..nc {
            let xj = x[j];
            out[j] += a_diag[j] * xj;
            for &(i, val) in &a_cols[j] {
                out[i] += val * xj;
                out[j] += val * x[i];
            }
        }
        out
    };

    let mut rhs_p = vec![0.0_f64; nc];
    for new_i in 0..nc {
        rhs_p[new_i] = rhs[perm[new_i]];
    }
    let mut x_p = solve_permuted(&rhs_p);
    // One iterative-refinement step to restore full double-precision accuracy.
    let ax = matvec_permuted(&x_p);
    let mut res_p = vec![0.0_f64; nc];
    let mut rhs_norm_sq = 0.0_f64;
    for i in 0..nc {
        res_p[i] = rhs_p[i] - ax[i];
        rhs_norm_sq += rhs_p[i] * rhs_p[i];
    }
    let corr = solve_permuted(&res_p);
    for i in 0..nc {
        x_p[i] += corr[i];
    }
    let ax2 = matvec_permuted(&x_p);
    let res2_sq: f64 = (0..nc).map(|i| (rhs_p[i] - ax2[i]).powi(2)).sum();
    if !res2_sq.is_finite() || res2_sq.sqrt() > 1e-4 * rhs_norm_sq.sqrt() + 1e-9 {
        return None;
    }

    let mut dx = vec![0.0_f64; nc];
    for new_i in 0..nc {
        let v = x_p[new_i];
        if !v.is_finite() {
            return None;
        }
        dx[perm[new_i]] = v;
    }
    Some(dx)
}

/// Orthogonal Row-Sparse Givens QR solver on the augmented damped least-squares system
/// `[J; sqrt(lambda) * I] dx ≈ [-r; 0]`. Avoids `J^T J` condition-number squaring AND avoids
/// dense `(mc + nc) * nc` allocation for ill-conditioned large coupled components (`nc > 80`).
fn solve_damped_sparse_qr(
    nc: usize,
    jac_rows: &[Vec<(usize, f64)>],
    r: &[f64],
    lambda: f64,
) -> Option<Vec<f64>> {
    let mu = lambda.max(1e-18).sqrt();
    let mut r_rows: Vec<Vec<(usize, f64)>> = vec![Vec::new(); nc];
    let mut q_rhs = vec![0.0_f64; nc];

    let mut insert_row = |mut row: Vec<(usize, f64)>, mut b: f64| -> bool {
        row.retain(|&(c, v)| c < nc && v.is_finite() && v.abs() > 1e-16);
        row.sort_unstable_by_key(|&(c, _)| c);
        if !b.is_finite() {
            return false;
        }
        while let Some(&(piv_col, x_piv)) = row.first() {
            if x_piv.abs() <= 1e-16 {
                row.remove(0);
                continue;
            }
            if r_rows[piv_col].is_empty() {
                r_rows[piv_col] = row;
                q_rhs[piv_col] = b;
                return true;
            }
            let r_piv = r_rows[piv_col][0].1;
            let hyp = r_piv.hypot(x_piv);
            if !hyp.is_finite() || hyp <= 1e-30 {
                return false;
            }
            let c = r_piv / hyp;
            let s = x_piv / hyp;
            let r_old = &r_rows[piv_col];
            let mut new_r = Vec::with_capacity(r_old.len() + row.len());
            let mut new_x = Vec::with_capacity(r_old.len() + row.len());
            let (mut ir, mut ix) = (0usize, 0usize);
            while ir < r_old.len() || ix < row.len() {
                let (col, rv, xv) = match (r_old.get(ir), row.get(ix)) {
                    (Some(&(cr, vr)), Some(&(cx, vx))) if cr == cx => {
                        ir += 1;
                        ix += 1;
                        (cr, vr, vx)
                    }
                    (Some(&(cr, vr)), Some(&(cx, _))) if cr < cx => {
                        ir += 1;
                        (cr, vr, 0.0)
                    }
                    (Some(&(cr, vr)), None) => {
                        ir += 1;
                        (cr, vr, 0.0)
                    }
                    (_, Some(&(cx, vx))) => {
                        ix += 1;
                        (cx, 0.0, vx)
                    }
                    (None, None) => break,
                };
                if col == piv_col {
                    new_r.push((col, hyp));
                } else {
                    let nr = c * rv + s * xv;
                    let nx = -s * rv + c * xv;
                    if nr.abs() > 1e-15 {
                        new_r.push((col, nr));
                    }
                    if nx.abs() > 1e-15 {
                        new_x.push((col, nx));
                    }
                }
            }
            let nb_r = c * q_rhs[piv_col] + s * b;
            let nb_x = -s * q_rhs[piv_col] + c * b;
            r_rows[piv_col] = new_r;
            q_rhs[piv_col] = nb_r;
            row = new_x;
            b = nb_x;
        }
        true
    };

    for (jrow, &ri) in jac_rows.iter().zip(r.iter()) {
        if !insert_row(jrow.clone(), -ri) {
            return None;
        }
    }
    for j in 0..nc {
        if !insert_row(vec![(j, mu)], 0.0) {
            return None;
        }
    }

    let mut dx = vec![0.0_f64; nc];
    for k in (0..nc).rev() {
        let row = &r_rows[k];
        if row.is_empty() {
            return None;
        }
        let diag = row[0].1;
        if !diag.is_finite() || diag.abs() < 1e-14 {
            return None;
        }
        let mut sum = q_rhs[k];
        for &(col, val) in &row[1..] {
            sum -= val * dx[col];
        }
        let v = sum / diag;
        if !v.is_finite() {
            return None;
        }
        dx[k] = v;
    }
    Some(dx)
}

/// Hybrid condition-aware damped least-squares solver for `min ||J dx + r||^2 + lambda ||dx||^2`:
/// - `nc <= 80`: exact column-major Householder QR on `[J; sqrt(lambda) * I]` (`kappa(J)` accuracy).
/// - `nc > 80` well-conditioned: RCM-reordered sparse `LDL^T` with iterative refinement & pivot-spread gate.
/// - `nc > 80` ill-conditioned (`kappa(J^T J) > 1e10`): orthogonal Row-Sparse Givens QR directly on
///   `[J; sqrt(lambda) * I]` (no `J^T J` condition squaring, no dense matrix allocation), falling back
///   to Householder QR only on numerical singularity.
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
    if nc > 80 {
        if let Some(dx) = solve_damped_sparse_ldlt(mc, nc, jac_rows, r, lambda) {
            return Some(dx);
        }
        if let Some(dx) = solve_damped_sparse_qr(nc, jac_rows, r, lambda) {
            return Some(dx);
        }
    }
    solve_damped_dense_qr(mc, nc, jac_rows, r, lambda)
}

/// Exact column-major Householder QR solver for `min ||J dx + r||^2 + lambda ||dx||^2`.
fn solve_damped_dense_qr(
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
            if value <= 1e-9 {
                out.push(dx);
                out.push(dy);
            } else {
                let d = (dx * dx + dy * dy + T::cst(1e-18)).sqrt();
                out.push(d - T::cst(value));
            }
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
                        let dx = locals
                            .iter()
                            .position(|&g| g == gx)
                            .map_or_else(|| Dual::cst(vars[gx]), |kx| Dual::var(vars[gx], kx));
                        let dy = locals.iter().position(|&g| g == gx + 1).map_or_else(
                            || Dual::cst(vars[gx + 1]),
                            |ky| Dual::var(vars[gx + 1], ky),
                        );
                        [dx, dy]
                    }
                }
            };
            let rad = |gr: usize| -> Dual {
                locals
                    .iter()
                    .position(|&g| g == gr)
                    .map_or_else(|| Dual::cst(vars[gr]), |kr| Dual::var(vars[gr], kr))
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

/// Computes the numerical rank of a large sparse Jacobian block via incremental row-sparse
/// Givens QR without ever allocating a dense `mc x nc` matrix.
fn matrix_rank_sparse_qr(nc: usize, jac_rows: &[Vec<(usize, f64)>]) -> usize {
    let mut r_rows: Vec<Option<Vec<(usize, f64)>>> = vec![None; nc];
    let mut rank = 0usize;
    let tol = 1e-8;

    for row in jac_rows {
        let row_norm = sparse_dot(row, row).sqrt();
        if !row_norm.is_finite() || row_norm <= 1e-12 {
            continue;
        }
        let inv = 1.0 / row_norm;
        let mut cur: Vec<(usize, f64)> = row
            .iter()
            .filter_map(|&(c, v)| {
                let s = v * inv;
                if c < nc && s.is_finite() && s.abs() > 1e-15 {
                    Some((c, s))
                } else {
                    None
                }
            })
            .collect();
        cur.sort_unstable_by_key(|&(c, _)| c);

        while let Some(&(p, val_p)) = cur.first() {
            if val_p.abs() <= 1e-13 {
                cur.remove(0);
                continue;
            }
            if let Some(ref mut r_row) = r_rows[p] {
                let r_pp = r_row[0].1;
                let hypot = r_pp.hypot(val_p);
                if hypot <= 1e-15 {
                    cur.remove(0);
                    continue;
                }
                let c = r_pp / hypot;
                let s = val_p / hypot;
                let mut new_r = Vec::with_capacity(r_row.len() + cur.len());
                let mut new_cur = Vec::with_capacity(r_row.len() + cur.len());
                let (mut ia, mut ib) = (0usize, 0usize);
                while ia < r_row.len() || ib < cur.len() {
                    let (col, va, vb) = match (r_row.get(ia), cur.get(ib)) {
                        (Some(&(ca, a)), Some(&(cb, b))) if ca == cb => {
                            ia += 1;
                            ib += 1;
                            (ca, a, b)
                        }
                        (Some(&(ca, a)), Some(&(cb, _))) if ca < cb => {
                            ia += 1;
                            (ca, a, 0.0)
                        }
                        (Some(&(ca, a)), None) => {
                            ia += 1;
                            (ca, a, 0.0)
                        }
                        (_, Some(&(cb, b))) => {
                            ib += 1;
                            (cb, 0.0, b)
                        }
                        (None, None) => break,
                    };
                    let nr = c * va + s * vb;
                    let nc_v = -s * va + c * vb;
                    if col == p {
                        new_r.push((col, hypot));
                    } else {
                        if nr.abs() > 1e-14 {
                            new_r.push((col, nr));
                        }
                        if nc_v.abs() > 1e-14 {
                            new_cur.push((col, nc_v));
                        }
                    }
                }
                *r_row = new_r;
                cur = new_cur;
            } else if val_p.abs() > tol {
                if val_p < 0.0 {
                    for (_, v) in &mut cur {
                        *v = -*v;
                    }
                }
                r_rows[p] = Some(cur);
                rank += 1;
                break;
            } else {
                cur.remove(0);
            }
        }
    }
    rank
}

/// Computes the numerical rank of an `mc x nc` sparse Jacobian block via
/// row-normalized, column-pivoted Householder QR factorization (or incremental row-sparse
/// Givens QR for large coupled components with `nc > 80 && mc > 80`).
fn matrix_rank_qr(mc: usize, nc: usize, jac_rows: &[Vec<(usize, f64)>]) -> usize {
    if mc == 0 || nc == 0 {
        return 0;
    }
    if nc > 80 && mc > 80 {
        return matrix_rank_sparse_qr(nc, jac_rows);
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

struct BranchInvariants {
    /// Topological corners `(a, pivot, c, initial_sign)` where initial signed area was well away from 0.
    corners: Vec<(PSlot, PSlot, PSlot, f64)>,
    /// Directed non-angle-driven line segments `(start, end, initial_unit_dir)`.
    segments: Vec<(PSlot, PSlot, [f64; 2])>,
    /// Circle/line half-plane invariants `(line_p0, line_p1, circle_center, initial_sign)`.
    tangent_sides: Vec<(PSlot, PSlot, PSlot, f64)>,
}

impl BranchInvariants {
    fn eval_slot(slot: PSlot, x: &[f64]) -> [f64; 2] {
        match slot {
            PSlot::Fixed(v) => v,
            PSlot::Var(i) => [x[i], x[i + 1]],
        }
    }

    fn slot_in_comp(slot: PSlot, comp_vars: &HashSet<usize>) -> bool {
        match slot {
            PSlot::Fixed(_) => false,
            PSlot::Var(i) => comp_vars.contains(&i),
        }
    }

    fn build_for_component(
        x_init: &[f64],
        comp_vars: &HashSet<usize>,
        pt_slot_map: &HashMap<EntityId, PSlot>,
        point_neighbors: &HashMap<EntityId, Vec<EntityId>>,
        non_angle_line_slots: &[(PSlot, PSlot)],
        sys: &System,
        c_indices: &[usize],
    ) -> Self {
        let mut corners = Vec::new();
        for (&pivot_id, nbrs) in point_neighbors {
            if nbrs.len() < 2 {
                continue;
            }
            let Some(&p_slot) = pt_slot_map.get(&pivot_id) else {
                continue;
            };
            let p = Self::eval_slot(p_slot, x_init);
            // Cap pairwise combinations per hub to keep large star graphs fast.
            let m = nbrs.len().min(12);
            for i in 0..m {
                let Some(&a_slot) = pt_slot_map.get(&nbrs[i]) else {
                    continue;
                };
                for &nbr_j in &nbrs[(i + 1)..m] {
                    let Some(&c_slot) = pt_slot_map.get(&nbr_j) else {
                        continue;
                    };
                    if !Self::slot_in_comp(p_slot, comp_vars)
                        && !Self::slot_in_comp(a_slot, comp_vars)
                        && !Self::slot_in_comp(c_slot, comp_vars)
                    {
                        continue;
                    }
                    let a = Self::eval_slot(a_slot, x_init);
                    let c = Self::eval_slot(c_slot, x_init);
                    let va = [a[0] - p[0], a[1] - p[1]];
                    let vc = [c[0] - p[0], c[1] - p[1]];
                    let la = va[0].hypot(va[1]);
                    let lc = vc[0].hypot(vc[1]);
                    if la > 1e-3 && lc > 1e-3 {
                        let cross = va[0] * vc[1] - va[1] * vc[0];
                        if cross.abs() > 0.02 * la * lc {
                            corners.push((a_slot, p_slot, c_slot, cross.signum()));
                        }
                    }
                }
            }
        }

        let mut segments = Vec::new();
        for &(sa, sb) in non_angle_line_slots {
            if !Self::slot_in_comp(sa, comp_vars) && !Self::slot_in_comp(sb, comp_vars) {
                continue;
            }
            let pa = Self::eval_slot(sa, x_init);
            let pb = Self::eval_slot(sb, x_init);
            let dx = pb[0] - pa[0];
            let dy = pb[1] - pa[1];
            let len = dx.hypot(dy);
            if len > 1e-3 {
                segments.push((sa, sb, [dx / len, dy / len]));
            }
        }

        let mut tangent_sides = Vec::new();
        for &c_idx in c_indices {
            if let CC::TangentLineCircle { p0, p1, c, .. } = sys.compiled[c_idx].kind {
                let a = Self::eval_slot(p0, x_init);
                let b = Self::eval_slot(p1, x_init);
                let cp = Self::eval_slot(c, x_init);
                let dx = b[0] - a[0];
                let dy = b[1] - a[1];
                let len = dx.hypot(dy);
                if len > 1e-3 {
                    let sd = ((cp[0] - a[0]) * dy - (cp[1] - a[1]) * dx) / len;
                    if sd.abs() > 1e-3 {
                        tangent_sides.push((p0, p1, c, sd.signum()));
                    }
                }
            }
        }

        Self {
            corners,
            segments,
            tangent_sides,
        }
    }

    fn count_flips(&self, x: &[f64]) -> usize {
        let mut flips = 0usize;
        for &(a_slot, p_slot, c_slot, init_sign) in &self.corners {
            let a = Self::eval_slot(a_slot, x);
            let p = Self::eval_slot(p_slot, x);
            let c = Self::eval_slot(c_slot, x);
            let va = [a[0] - p[0], a[1] - p[1]];
            let vc = [c[0] - p[0], c[1] - p[1]];
            let la = va[0].hypot(va[1]);
            let lc = vc[0].hypot(vc[1]);
            if la > 1e-4 && lc > 1e-4 {
                let cross = va[0] * vc[1] - va[1] * vc[0];
                if cross * init_sign < -0.01 * la * lc {
                    flips += 1;
                }
            }
        }
        for &(sa, sb, u0) in &self.segments {
            let pa = Self::eval_slot(sa, x);
            let pb = Self::eval_slot(sb, x);
            let dx = pb[0] - pa[0];
            let dy = pb[1] - pa[1];
            let len = dx.hypot(dy);
            if len > 1e-4 {
                let dot = (dx * u0[0] + dy * u0[1]) / len;
                if dot < -std::f64::consts::FRAC_1_SQRT_2 {
                    flips += 1;
                }
            }
        }
        for &(p0, p1, c, init_sign) in &self.tangent_sides {
            let a = Self::eval_slot(p0, x);
            let b = Self::eval_slot(p1, x);
            let cp = Self::eval_slot(c, x);
            let dx = b[0] - a[0];
            let dy = b[1] - a[1];
            let len = dx.hypot(dy);
            if len > 1e-4 {
                let sd = ((cp[0] - a[0]) * dy - (cp[1] - a[1]) * dx) / len;
                if sd * init_sign < -1e-4 {
                    flips += 1;
                }
            }
        }
        flips
    }
}

/// Solves a connected component along the continuous residual homotopy
/// `H(x, t) = r(x) - (1 - t) * r(x_0) = 0` from `t = 0` to `t = 1` using the exact AD Jacobian
/// `J(x)` and branch-aware backtracking, preserving the physical solution branch across large
/// parametric dimension jumps.
#[allow(clippy::too_many_arguments)]
fn solve_component_homotopy(
    sys: &System,
    c_indices: &[usize],
    vars: &[usize],
    global_to_local: &[usize],
    var_min: &[Option<f64>],
    x_template: &[f64],
    x_comp_init: &[f64],
    r0: &[f64],
    invariants: &BranchInvariants,
) -> Option<(Vec<f64>, Vec<f64>, usize)> {
    let mc = r0.len();
    let nc = vars.len();
    if mc == 0 || nc == 0 {
        return None;
    }
    let mut x_work = x_template.to_vec();
    for (k, &g) in vars.iter().enumerate() {
        x_work[g] = x_comp_init[k];
    }
    let mut x_stage_best = x_comp_init.to_vec();
    let mut total_iters = 0usize;

    // Adaptive homotopy schedule: start with 12 uniform steps and subdivide if a stage stalls.
    let mut t_cur = 0.0_f64;
    let mut dt = 1.0 / 12.0;
    let mut stage_count = 0usize;

    while t_cur < 1.0 - 1e-12 && stage_count < 48 {
        stage_count += 1;
        let t_next = (t_cur + dt).min(1.0);
        let one_minus_t = 1.0 - t_next;
        let is_final = (1.0 - t_next) <= 1e-12;
        let stage_tol = if is_final { 1e-9 } else { 1e-4 };
        let max_stage_iters = if is_final { 50 } else { 20 };

        let x_saved = x_stage_best.clone();
        for (k, &g) in vars.iter().enumerate() {
            x_work[g] = x_stage_best[k];
        }
        let mut x_cur = x_stage_best.clone();
        let (r_raw0, _) = sys.residuals_subset(&x_work, c_indices);
        let mut r_hom: Vec<f64> = r_raw0
            .iter()
            .zip(r0.iter())
            .map(|(&ri, &r0i)| ri - one_minus_t * r0i)
            .collect();
        let mut lambda = 1e-3_f64;
        let mut cur_flips = invariants.count_flips(&x_work);

        for _ in 0..max_stage_iters {
            let Some(cur_max) = max_abs_residual(&r_hom) else {
                break;
            };
            if cur_max < stage_tol {
                break;
            }
            total_iters += 1;
            let jac_local = sys.jacobian_subset_local(&x_work, c_indices, global_to_local);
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
            let r_scaled: Vec<f64> = r_hom
                .iter()
                .zip(row_weights.iter())
                .map(|(&ri, &w)| ri * w)
                .collect();
            let merit_cur: f64 = r_scaled.iter().map(|v| v * v).sum();
            if !merit_cur.is_finite() {
                break;
            }
            let Some(dx) = solve_damped_qr(mc, nc, &jac_scaled, &r_scaled, lambda) else {
                lambda = (lambda * 10.0).min(1e6);
                continue;
            };
            if dx.iter().any(|v| !v.is_finite()) {
                lambda = (lambda * 10.0).min(1e6);
                continue;
            }

            // Two-pass line search: first pass strictly forbids introducing new branch flips;
            // fallback pass allows it only if no non-flipping descent exists (e.g. forced inversion).
            let mut accepted = false;
            for forbid_new_flips in [true, false] {
                if accepted {
                    break;
                }
                let mut alpha = 1.0_f64;
                for _ls in 0..8 {
                    let mut in_bounds = true;
                    for (k, &g) in vars.iter().enumerate() {
                        let mut cand = x_cur[k] + alpha * dx[k];
                        if let Some(min_v) = var_min[g] {
                            if cand < min_v {
                                cand = min_v;
                            }
                        }
                        if !cand.is_finite() || cand.abs() > MAX_SKETCH_DIM_MM {
                            in_bounds = false;
                            break;
                        }
                        x_work[g] = cand;
                    }
                    if !in_bounds {
                        alpha *= 0.5;
                        continue;
                    }
                    let cand_flips = invariants.count_flips(&x_work);
                    if forbid_new_flips && cand_flips > cur_flips {
                        alpha *= 0.5;
                        continue;
                    }
                    let (r_try_raw, _) = sys.residuals_subset(&x_work, c_indices);
                    let r_try_hom: Vec<f64> = r_try_raw
                        .iter()
                        .zip(r0.iter())
                        .map(|(&ri, &r0i)| ri - one_minus_t * r0i)
                        .collect();
                    if max_abs_residual(&r_try_hom).is_none() {
                        alpha *= 0.5;
                        continue;
                    }
                    let merit_new: f64 = r_try_hom
                        .iter()
                        .zip(row_weights.iter())
                        .map(|(&ri, &w)| (ri * w).powi(2))
                        .sum();
                    if merit_new.is_finite() && merit_new < merit_cur {
                        for (k, &g) in vars.iter().enumerate() {
                            x_cur[k] = x_work[g];
                        }
                        r_hom = r_try_hom;
                        cur_flips = cand_flips;
                        lambda = if alpha >= 1.0 {
                            (lambda * 0.35).max(1e-12)
                        } else {
                            (lambda * 0.6).max(1e-12)
                        };
                        accepted = true;
                        break;
                    }
                    alpha *= 0.5;
                }
            }
            if !accepted {
                for (k, &g) in vars.iter().enumerate() {
                    x_work[g] = x_cur[k];
                }
                lambda = (lambda * 5.0).min(1e6);
            }
        }

        let stage_ok = max_abs_residual(&r_hom).is_some_and(|m| m <= (stage_tol * 100.0).max(1e-2));
        if stage_ok {
            x_stage_best = x_cur;
            t_cur = t_next;
            if dt < 1.0 / 12.0 {
                dt = (dt * 1.5).min(1.0 / 12.0);
            }
        } else if dt > 1.0 / 64.0 {
            // Subdivide homotopy step when crossing a curved/stiff region.
            x_stage_best = x_saved;
            dt *= 0.5;
        } else {
            // Minimum homotopy step failed to converge — abort cleanly rather than advancing
            // an unconverged state along the continuation path.
            return None;
        }
    }

    for (k, &g) in vars.iter().enumerate() {
        x_work[g] = x_stage_best[k];
    }
    if x_stage_best
        .iter()
        .any(|v| !v.is_finite() || v.abs() > MAX_SKETCH_DIM_MM)
    {
        return None;
    }
    let (r_final, _) = sys.residuals_subset(&x_work, c_indices);
    max_abs_residual(&r_final)?;
    Some((x_stage_best, r_final, total_iters))
}

#[cfg(test)]
mod tests;

#[cfg(test)]
mod cycle14_tests {
    use super::*;

    #[test]
    fn driven_reference_dimensions_serde_backwards_compat_and_live_sync() {
        // 1. Legacy JSON without `driven_constraints` deserializes with all constraints driving
        let mut sk = Sketch2D::new();
        let _ = sk.add_constrained_rect(0.0, 0.0, 40.0, 20.0);
        let json_default = serde_json::to_string(&sk).expect("serialize");
        assert!(
            !json_default.contains("driven_constraints"),
            "empty driven_constraints must be omitted for backwards-compatible JSON"
        );
        let decoded: Sketch2D = serde_json::from_str(&json_default).expect("deserialize legacy");
        assert!(decoded.driven_constraint_ids().is_empty());

        // 2. Add a consistent redundant 40 mm dimension on bottom edge (p0-p1) -> OverDefined
        let p0 = sk.entities[0].id();
        let p1 = sk.entities[1].id();
        let dup_cid = sk.add_constraint(SketchConstraint::Distance {
            id: 0,
            a: p0,
            b: p1,
            value: 40.0,
        });
        let rep_over = sk.solve();
        assert_eq!(rep_over.status, SolveStatus::OverDefined);
        assert!(rep_over.conflicting_constraints.is_empty());
        assert!(rep_over.max_residual <= 1e-6);

        // 3. Mark redundant dimension as non-driving reference -> returns to FullyDefined (0 DOF)!
        assert!(sk.set_constraint_driven(dup_cid, true));
        assert!(sk.is_constraint_driven(dup_cid));
        let rep_full = sk.solve();
        assert_eq!(rep_full.status, SolveStatus::FullyDefined);
        assert_eq!(rep_full.degrees_of_freedom, 0);
        assert_eq!(rep_full.redundant_equations, 0);

        // 4. Driven dimension rejects direct driving value edit and auto-syncs when driving dim changes!
        assert!(!sk.update_dimension_value(dup_cid, 99.0));
        let hdist_cid = sk
            .constraints
            .iter()
            .find_map(|c| match *c {
                SketchConstraint::HorizontalDistance { id, .. } => Some(id),
                _ => None,
            })
            .expect("HorizontalDistance");
        assert!(sk.update_dimension_value(hdist_cid, 55.0));
        let rep_55 = sk
            .solve_with_policy(BranchPolicy::Preserve)
            .expect("solve 55");
        assert_eq!(rep_55.status, SolveStatus::FullyDefined);
        let synced_val = sk
            .constraints
            .iter()
            .find_map(|c| match *c {
                SketchConstraint::Distance { id, value, .. } if id == dup_cid => Some(value),
                _ => None,
            })
            .expect("driven distance");
        assert!(
            (synced_val - 55.0).abs() < 1e-9,
            "driven reference dimension must live-track solved geometry (got {synced_val})"
        );

        // 5. JSON round-trip preserves driven_constraints
        let json_driven = serde_json::to_string(&sk).expect("serialize driven");
        assert!(json_driven.contains("driven_constraints"));
        let rt: Sketch2D = serde_json::from_str(&json_driven).expect("deserialize driven");
        assert!(rt.is_constraint_driven(dup_cid));
        assert_eq!(rt.clone().solve().status, SolveStatus::FullyDefined);
    }

    #[test]
    fn micro_precision_002mm_and_5um_step_solve_and_extract_profiles() {
        // 0.02 mm x 0.02 mm micro-rectangle + 5 um (0.005 mm) step edit -> 0.025 mm
        let mut sk = Sketch2D::new();
        let _ = sk.add_constrained_rect(0.0, 0.0, 0.020, 0.020);
        let rep0 = sk
            .solve_with_policy(BranchPolicy::Preserve)
            .expect("0.020 rect");
        assert_eq!(rep0.status, SolveStatus::FullyDefined);
        assert!(rep0.max_residual < 1e-12);
        assert_eq!(sk.extract_profiles().len(), 1);

        let hcid = sk
            .constraints
            .iter()
            .find_map(|c| match *c {
                SketchConstraint::HorizontalDistance { id, .. } => Some(id),
                _ => None,
            })
            .expect("HorizontalDistance");
        assert!(sk.update_dimension_value(hcid, 0.025));
        let rep1 = sk
            .solve_with_policy(BranchPolicy::Preserve)
            .expect("0.025 rect");
        assert_eq!(rep1.status, SolveStatus::FullyDefined);
        assert!(rep1.max_residual < 1e-12);
        let p1 = sk.point_coords(sk.entities[1].id()).expect("p1");
        assert!((p1[0] - 0.025).abs() < 1e-12);
        assert!(((p1[0] - 0.020) - 0.005).abs() < 1e-12);

        // Ø0.02 mm (R=0.01 mm) micro-circle must NOT be silently inflated to R=0.05 mm!
        let mut sk_c = Sketch2D::new();
        let cid = sk_c.add_circle(0.0, 0.0, 0.01, false);
        if let Some(SketchEntity::Circle { center, .. }) =
            sk_c.entities.iter().find(|e| e.id() == cid).cloned()
        {
            sk_c.set_point_fixed(center, true);
        }
        sk_c.add_constraint(SketchConstraint::Radius {
            id: 0,
            circle: cid,
            value: 0.01,
        });
        let rep_c = sk_c
            .solve_with_policy(BranchPolicy::Preserve)
            .expect("micro circle");
        assert_eq!(rep_c.status, SolveStatus::FullyDefined);
        match sk_c.extract_profiles().as_slice() {
            [ClosedProfile2D::Circle { radius, .. }] => {
                assert!(
                    (*radius - 0.01).abs() < 1e-12,
                    "radius must stay 0.01 mm (Ø0.02 mm)"
                );
            }
            other => panic!("expected 1 micro Circle profile, got {other:?}"),
        }
    }

    #[test]
    fn state_fingerprint_detects_all_mutations_and_validate_targets_rejects_wrong_kinds() {
        let mut sk = Sketch2D::new();
        let p0 = sk.add_point(0.0, 0.0, true);
        let p1 = sk.add_point(20.0, 0.0, false);
        let line = sk.add_line(p0, p1, false);

        let fp0 = sk.state_fingerprint();
        assert_eq!(fp0, sk.state_fingerprint());

        assert!(sk.set_point_coords(p1, 20.001, 0.0));
        let fp1 = sk.state_fingerprint();
        assert_ne!(fp0, fp1, "coordinate change must alter fingerprint");

        let dcid = sk.add_constraint(SketchConstraint::Distance {
            id: 0,
            a: p0,
            b: p1,
            value: 20.0,
        });
        let fp2 = sk.state_fingerprint();
        assert_ne!(fp1, fp2, "constraint addition must alter fingerprint");

        assert!(sk.set_constraint_driven(dcid, true));
        let fp3 = sk.state_fingerprint();
        assert_ne!(fp2, fp3, "driven flag toggle must alter fingerprint");

        // Wrong entity kinds and invalid bounds must be rejected by validate_constraint_targets
        assert!(sk
            .validate_constraint_targets(&SketchConstraint::Radius {
                id: 0,
                circle: line,
                value: 5.0,
            })
            .is_err());
        assert!(sk
            .validate_constraint_targets(&SketchConstraint::Distance {
                id: 0,
                a: p0,
                b: 9999,
                value: 10.0,
            })
            .is_err());
        assert!(sk
            .validate_constraint_targets(&SketchConstraint::Distance {
                id: 0,
                a: p0,
                b: p0,
                value: 10.0,
            })
            .is_err());
        assert!(sk
            .validate_constraint_targets(&SketchConstraint::Distance {
                id: 0,
                a: p0,
                b: p1,
                value: f64::NAN,
            })
            .is_err());
        assert!(sk
            .validate_constraint_targets(&SketchConstraint::Distance {
                id: 0,
                a: p0,
                b: p1,
                value: 0.0001,
            })
            .is_err());
    }
}
