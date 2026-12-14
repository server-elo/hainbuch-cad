//! Pure-Rust industrial 2D parametric sketch model, iterative Gauss-Newton/LM constraint solver,
//! sketch editing ops (Offset, Mirror, Trim), and exact closed-profile extraction (including
//! analytical circles, arcs, slots, and polygons) for OpenCASCADE B-Rep modeling.

use serde::{Deserialize, Serialize};
use std::collections::{HashMap, HashSet};
use thiserror::Error;

pub type EntityId = u32;
pub type ConstraintId = u32;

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
        self.entities.push(SketchEntity::Circle {
            id,
            center,
            radius: radius.max(0.05),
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
        self.entities.push(SketchEntity::Rectangle {
            id,
            cx,
            cy,
            width: width.max(0.1),
            height: height.max(0.1),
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
        self.entities.push(SketchEntity::Slot {
            id,
            x1,
            y1,
            x2,
            y2,
            width: width.max(0.2),
            construction,
        });
        id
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

    /// Runs a damped Gauss-Newton (Levenberg-Marquardt) constraint solver in pure Rust.
    pub fn solve(&mut self) -> SolveReport {
        let mut var_map_pt: HashMap<EntityId, usize> = HashMap::new();
        let mut var_map_rad: HashMap<EntityId, usize> = HashMap::new();
        let mut fixed_pts: HashMap<EntityId, [f64; 2]> = HashMap::new();
        let mut x_vec: Vec<f64> = Vec::new();

        for ent in &self.entities {
            match ent {
                SketchEntity::Point {
                    id, x, y, fixed, ..
                } => {
                    if *fixed {
                        fixed_pts.insert(*id, [*x, *y]);
                    } else {
                        let idx = x_vec.len();
                        var_map_pt.insert(*id, idx);
                        x_vec.push(*x);
                        x_vec.push(*y);
                    }
                }
                SketchEntity::Circle { id, radius, .. } => {
                    let idx = x_vec.len();
                    var_map_rad.insert(*id, idx);
                    x_vec.push(*radius);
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

        let n = x_vec.len();
        let eval_residuals = |vars: &[f64]| -> (Vec<f64>, Vec<ConstraintId>) {
            let get_pt = |pid: EntityId| -> Option<[f64; 2]> {
                if let Some(&p) = fixed_pts.get(&pid) {
                    Some(p)
                } else {
                    var_map_pt.get(&pid).map(|&i| [vars[i], vars[i + 1]])
                }
            };

            let mut res = Vec::new();
            let mut owners = Vec::new();
            let mut push_eq = |cid: ConstraintId, val: f64| {
                res.push(val);
                owners.push(cid);
            };
            for c in &self.constraints {
                let cid = c.id();
                match *c {
                    SketchConstraint::Fixed { point, x, y, .. } => {
                        if let Some(p) = get_pt(point) {
                            push_eq(cid, p[0] - x);
                            push_eq(cid, p[1] - y);
                        }
                    }
                    SketchConstraint::Coincident { a, b, .. } => {
                        if let (Some(pa), Some(pb)) = (get_pt(a), get_pt(b)) {
                            push_eq(cid, pa[0] - pb[0]);
                            push_eq(cid, pa[1] - pb[1]);
                        }
                    }
                    SketchConstraint::Horizontal { a, b, .. } => {
                        if let (Some(pa), Some(pb)) = (get_pt(a), get_pt(b)) {
                            push_eq(cid, pa[1] - pb[1]);
                        }
                    }
                    SketchConstraint::Vertical { a, b, .. } => {
                        if let (Some(pa), Some(pb)) = (get_pt(a), get_pt(b)) {
                            push_eq(cid, pa[0] - pb[0]);
                        }
                    }
                    SketchConstraint::Distance { a, b, value, .. } => {
                        if let (Some(pa), Some(pb)) = (get_pt(a), get_pt(b)) {
                            let dx = pb[0] - pa[0];
                            let dy = pb[1] - pa[1];
                            let d = (dx * dx + dy * dy).sqrt().max(1e-9);
                            push_eq(cid, d - value);
                        }
                    }
                    SketchConstraint::HorizontalDistance { a, b, value, .. } => {
                        if let (Some(pa), Some(pb)) = (get_pt(a), get_pt(b)) {
                            push_eq(cid, (pb[0] - pa[0]) - value);
                        }
                    }
                    SketchConstraint::VerticalDistance { a, b, value, .. } => {
                        if let (Some(pa), Some(pb)) = (get_pt(a), get_pt(b)) {
                            push_eq(cid, (pb[1] - pa[1]) - value);
                        }
                    }
                    SketchConstraint::Radius { circle, value, .. } => {
                        if let Some(&i) = var_map_rad.get(&circle) {
                            push_eq(cid, vars[i] - value);
                        }
                    }
                    SketchConstraint::Parallel { line_a, line_b, .. } => {
                        if let (Some(&(a0, a1)), Some(&(b0, b1))) =
                            (line_map.get(&line_a), line_map.get(&line_b))
                        {
                            if let (Some(p0), Some(p1), Some(q0), Some(q1)) =
                                (get_pt(a0), get_pt(a1), get_pt(b0), get_pt(b1))
                            {
                                let ux = p1[0] - p0[0];
                                let uy = p1[1] - p0[1];
                                let vx = q1[0] - q0[0];
                                let vy = q1[1] - q0[1];
                                let scale = ((ux * ux + uy * uy).sqrt()
                                    * (vx * vx + vy * vy).sqrt())
                                .max(1e-6);
                                push_eq(cid, (ux * vy - uy * vx) / scale);
                            }
                        }
                    }
                    SketchConstraint::Perpendicular { line_a, line_b, .. } => {
                        if let (Some(&(a0, a1)), Some(&(b0, b1))) =
                            (line_map.get(&line_a), line_map.get(&line_b))
                        {
                            if let (Some(p0), Some(p1), Some(q0), Some(q1)) =
                                (get_pt(a0), get_pt(a1), get_pt(b0), get_pt(b1))
                            {
                                let ux = p1[0] - p0[0];
                                let uy = p1[1] - p0[1];
                                let vx = q1[0] - q0[0];
                                let vy = q1[1] - q0[1];
                                let scale = ((ux * ux + uy * uy).sqrt()
                                    * (vx * vx + vy * vy).sqrt())
                                .max(1e-6);
                                push_eq(cid, (ux * vx + uy * vy) / scale);
                            }
                        }
                    }
                    SketchConstraint::EqualLength { line_a, line_b, .. } => {
                        if let (Some(&(a0, a1)), Some(&(b0, b1))) =
                            (line_map.get(&line_a), line_map.get(&line_b))
                        {
                            if let (Some(p0), Some(p1), Some(q0), Some(q1)) =
                                (get_pt(a0), get_pt(a1), get_pt(b0), get_pt(b1))
                            {
                                let la = ((p1[0] - p0[0]).powi(2) + (p1[1] - p0[1]).powi(2)).sqrt();
                                let lb = ((q1[0] - q0[0]).powi(2) + (q1[1] - q0[1]).powi(2)).sqrt();
                                push_eq(cid, la - lb);
                            }
                        }
                    }
                    SketchConstraint::EqualRadius {
                        circle_a, circle_b, ..
                    } => {
                        if let (Some(&ia), Some(&ib)) =
                            (var_map_rad.get(&circle_a), var_map_rad.get(&circle_b))
                        {
                            push_eq(cid, vars[ia] - vars[ib]);
                        }
                    }
                    SketchConstraint::Concentric {
                        circle_a, circle_b, ..
                    } => {
                        if let (Some(&ca), Some(&cb)) = (
                            circle_center_map.get(&circle_a),
                            circle_center_map.get(&circle_b),
                        ) {
                            if let (Some(pa), Some(pb)) = (get_pt(ca), get_pt(cb)) {
                                push_eq(cid, pa[0] - pb[0]);
                                push_eq(cid, pa[1] - pb[1]);
                            }
                        }
                    }
                    SketchConstraint::TangentLineCircle { line, circle, .. } => {
                        if let (Some(&(a0, a1)), Some(&cid_pt), Some(&ri)) = (
                            line_map.get(&line),
                            circle_center_map.get(&circle),
                            var_map_rad.get(&circle),
                        ) {
                            if let (Some(p0), Some(p1), Some(c_pt)) =
                                (get_pt(a0), get_pt(a1), get_pt(cid_pt))
                            {
                                let dx = p1[0] - p0[0];
                                let dy = p1[1] - p0[1];
                                let len = (dx * dx + dy * dy).sqrt().max(1e-6);
                                let dist =
                                    ((c_pt[0] - p0[0]) * dy - (c_pt[1] - p0[1]) * dx).abs() / len;
                                push_eq(cid, dist - vars[ri]);
                            }
                        }
                    }
                    SketchConstraint::Symmetric {
                        a, b, axis_line, ..
                    } => {
                        if let Some(&(l0, l1)) = line_map.get(&axis_line) {
                            if let (Some(pa), Some(pb), Some(q0), Some(q1)) =
                                (get_pt(a), get_pt(b), get_pt(l0), get_pt(l1))
                            {
                                let ax = q1[0] - q0[0];
                                let ay = q1[1] - q0[1];
                                let alen = (ax * ax + ay * ay).sqrt().max(1e-6);
                                let ux = ax / alen;
                                let uy = ay / alen;
                                // 1. Midpoint lies on axis line
                                let mx = 0.5 * (pa[0] + pb[0]) - q0[0];
                                let my = 0.5 * (pa[1] + pb[1]) - q0[1];
                                push_eq(cid, mx * uy - my * ux);
                                // 2. Segment (b - a) is perpendicular to axis line
                                let sx = pb[0] - pa[0];
                                let sy = pb[1] - pa[1];
                                push_eq(cid, sx * ux + sy * uy);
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
                            (line_map.get(&line_a), line_map.get(&line_b))
                        {
                            if let (Some(p0), Some(p1), Some(q0), Some(q1)) =
                                (get_pt(a0), get_pt(a1), get_pt(b0), get_pt(b1))
                            {
                                let ux = p1[0] - p0[0];
                                let uy = p1[1] - p0[1];
                                let vx = q1[0] - q0[0];
                                let vy = q1[1] - q0[1];
                                let lu = (ux * ux + uy * uy).sqrt().max(1e-6);
                                let lv = (vx * vx + vy * vy).sqrt().max(1e-6);
                                let cos_actual = (ux * vx + uy * vy) / (lu * lv);
                                let cos_target = angle_deg.to_radians().cos();
                                push_eq(cid, cos_actual - cos_target);
                            }
                        }
                    }
                }
            }
            (res, owners)
        };

        let x_initial = x_vec.clone();
        let (r0, _) = eval_residuals(&x_vec);
        let m = r0.len();
        let mut iterations = 0usize;

        if n > 0 && m > 0 {
            let initial_cost: f64 = r0.iter().map(|v| v * v).sum();
            let mut lambda = 1e-4_f64;

            for iter in 0..100 {
                iterations = iter + 1;
                let (r, _) = eval_residuals(&x_vec);
                let max_res = r.iter().map(|v| v.abs()).fold(0.0, f64::max);
                if max_res < 1e-9 {
                    break;
                }

                let jac = compute_jacobian(&x_vec, m, &eval_residuals);

                let mut a = vec![0.0_f64; n * n];
                let mut b = vec![0.0_f64; n];
                for j in 0..n {
                    for i in 0..m {
                        let jij = jac[i * n + j];
                        b[j] -= jij * r[i];
                        for k in j..n {
                            a[j * n + k] += jij * jac[i * n + k];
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
                    let (r_try, _) = eval_residuals(&x_try);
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

            let (r_post, _) = eval_residuals(&x_vec);
            let final_cost: f64 = r_post.iter().map(|v| v * v).sum();
            if !final_cost.is_finite() || final_cost > initial_cost {
                x_vec = x_initial;
            }

            for ent in &mut self.entities {
                match ent {
                    SketchEntity::Point { id, x, y, .. } => {
                        if let Some(&idx) = var_map_pt.get(id) {
                            *x = x_vec[idx];
                            *y = x_vec[idx + 1];
                        }
                    }
                    SketchEntity::Circle { id, radius, .. } => {
                        if let Some(&idx) = var_map_rad.get(id) {
                            *radius = x_vec[idx].max(0.05);
                        }
                    }
                    _ => {}
                }
            }
        }

        let (r_final, owners) = eval_residuals(&x_vec);
        let max_res = r_final.iter().map(|v| v.abs()).fold(0.0, f64::max);
        let tol = 1e-6;

        let rank = if n > 0 && m > 0 {
            let jac_final = compute_jacobian(&x_vec, m, &eval_residuals);
            matrix_rank(m, n, &jac_final)
        } else {
            0
        };
        let dof = (n as i32) - (rank as i32);
        let redundant_equations = m.saturating_sub(rank);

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
}
