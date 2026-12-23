//! Geometric signature fallback for edge and face topological resolution
//! (used as secondary fallback behind OCCT `BRepTools_History` TNP in [`crate::tnp`]).

use hainbuch_kernel::{CurveKind, EdgeInfo, FaceInfo, RenderMesh, SurfaceKind};
use serde::{Deserialize, Serialize};

/// Persistent geometric/topological signature for an edge so targeted Fillets & Chamfers
/// survive upstream parametric sketch/depth edits even when OCCT renumbers raw edge indices.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct EdgeSignature {
    pub midpoint: [f32; 3],
    pub length_mm: f64,
    pub is_circular: bool,
    pub radius_mm: f64,
    #[serde(default)]
    pub curve_type: Option<CurveKind>,
    #[serde(default)]
    pub tangent: Option<[f32; 3]>,
    #[serde(default)]
    pub bbox_min: Option<[f32; 3]>,
    #[serde(default)]
    pub bbox_max: Option<[f32; 3]>,
    #[serde(default)]
    pub adjacent_normals: Vec<[f32; 3]>,
    #[serde(default)]
    pub adjacent_surface_types: Vec<SurfaceKind>,
}

impl From<&EdgeInfo> for EdgeSignature {
    fn from(e: &EdgeInfo) -> Self {
        Self {
            midpoint: e.midpoint,
            length_mm: e.length_mm,
            is_circular: e.is_circular,
            radius_mm: e.radius_mm,
            curve_type: Some(e.curve_type),
            tangent: Some(e.tangent),
            bbox_min: Some(e.bbox_min),
            bbox_max: Some(e.bbox_max),
            adjacent_normals: e.adjacent_normals.clone(),
            adjacent_surface_types: e.adjacent_surface_types.clone(),
        }
    }
}

/// Persistent geometric/topological signature for a face so targeted Shell openings
/// survive upstream edits.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct FaceSignature {
    pub centroid: [f32; 3],
    pub normal: [f32; 3],
    pub is_planar: bool,
    pub is_cylindrical: bool,
    pub radius_mm: f64,
    #[serde(default)]
    pub surface_type: Option<SurfaceKind>,
    #[serde(default)]
    pub bbox_min: Option<[f32; 3]>,
    #[serde(default)]
    pub bbox_max: Option<[f32; 3]>,
    #[serde(default)]
    pub area_mm2: Option<f64>,
    #[serde(default)]
    pub is_internal: Option<bool>,
    #[serde(default)]
    pub adjacency_hash: u64,
}

impl FaceSignature {
    /// Returns true when this signature has been explicitly cleared (e.g. via `repair_broken_reference`)
    /// so face resolution relies directly on the newly bound raw `face_id` / TNP reference.
    pub fn is_cleared(&self) -> bool {
        !self.is_planar
            && !self.is_cylindrical
            && self.surface_type.is_none()
            && self.area_mm2.is_none()
            && vec3_norm(self.normal) < 1e-6
    }

    /// Verifies that a live B-Rep `FaceInfo` still matches this stored geometric signature
    /// within tight precision bounds (surface kind, internal/external concavity, normal alignment
    /// `< 5.7°`, centroid drift `<= clamp(0.1% * L_char, 0.001..=0.25) mm`, relative area `<= 5%`,
    /// and cylinder radius `<= max(0.05 mm, 0.5% * R)`). Prevents stale numeric face IDs from
    /// silently re-binding PMI/BCs to a different renumbered face after parametric edits.
    pub fn matches_live_face(&self, f: &FaceInfo, char_length_mm: f64) -> bool {
        if self.is_cleared() {
            return false;
        }
        if let Some(st) = self.surface_type {
            if st != f.surface_type {
                return false;
            }
        }
        if self.is_planar != f.is_planar || self.is_cylindrical != f.is_cylindrical {
            return false;
        }
        if let Some(int) = self.is_internal {
            if int != f.is_internal {
                return false;
            }
        }
        let n1 = vec3_norm(self.normal);
        let n2 = vec3_norm(f.normal);
        if n1 > 1e-6 && n2 > 1e-6 {
            let dot = vec3_dot(self.normal, f.normal) / (n1 * n2);
            if !dot.is_finite() || dot < 0.995 {
                return false;
            }
        }
        let centroid_tol = (char_length_mm.max(1.0) * 1e-3).clamp(1e-3, 0.25);
        let dist = vec3_dist(self.centroid, f.centroid);
        if !dist.is_finite() || dist > centroid_tol {
            return false;
        }
        if let Some(area) = self.area_mm2 {
            if area.is_finite() && f.area_mm2.is_finite() {
                let denom = area.abs().max(f.area_mm2.abs()).max(1e-6);
                if (area - f.area_mm2).abs() / denom > 0.05 {
                    return false;
                }
            }
        }
        if self.is_cylindrical && self.radius_mm.is_finite() && self.radius_mm > 0.0 {
            let r_tol = (self.radius_mm * 0.005).max(0.05);
            if !f.radius_mm.is_finite() || (self.radius_mm - f.radius_mm).abs() > r_tol {
                return false;
            }
        }
        true
    }
}

impl From<&FaceInfo> for FaceSignature {
    fn from(f: &FaceInfo) -> Self {
        Self {
            centroid: f.centroid,
            normal: f.normal,
            is_planar: f.is_planar,
            is_cylindrical: f.is_cylindrical,
            radius_mm: f.radius_mm,
            surface_type: Some(f.surface_type),
            bbox_min: Some(f.bbox_min),
            bbox_max: Some(f.bbox_max),
            area_mm2: Some(f.area_mm2),
            is_internal: Some(f.is_internal),
            adjacency_hash: f.adjacency_hash,
        }
    }
}

pub(crate) struct Resolution {
    pub(crate) ids: Vec<u32>,
    pub(crate) ambiguous: Vec<usize>,
    pub(crate) missing: Vec<usize>,
    pub(crate) uncertain: Vec<(usize, f64)>,
}

fn vec3_dot(a: [f32; 3], b: [f32; 3]) -> f64 {
    (a[0] * b[0] + a[1] * b[1] + a[2] * b[2]) as f64
}

fn vec3_norm(a: [f32; 3]) -> f64 {
    vec3_dot(a, a).sqrt()
}

fn vec3_dist(a: [f32; 3], b: [f32; 3]) -> f64 {
    let dx = (a[0] - b[0]) as f64;
    let dy = (a[1] - b[1]) as f64;
    let dz = (a[2] - b[2]) as f64;
    (dx * dx + dy * dy + dz * dz).sqrt()
}

fn vec3_l1(a: [f32; 3], b: [f32; 3]) -> f64 {
    ((a[0] - b[0]).abs() + (a[1] - b[1]).abs() + (a[2] - b[2]).abs()) as f64
}

fn mesh_characteristic_diagonal(mesh: &RenderMesh) -> f64 {
    let mut min_p = [f64::INFINITY; 3];
    let mut max_p = [f64::NEG_INFINITY; 3];
    for f in &mesh.faces {
        for k in 0..3 {
            min_p[k] = min_p[k].min(f.bbox_min[k] as f64);
            max_p[k] = max_p[k].max(f.bbox_max[k] as f64);
        }
    }
    if !min_p[0].is_finite() {
        for e in &mesh.edges {
            for k in 0..3 {
                min_p[k] = min_p[k].min(e.bbox_min[k] as f64);
                max_p[k] = max_p[k].max(e.bbox_max[k] as f64);
            }
        }
    }
    if min_p[0].is_finite() && max_p[0].is_finite() {
        let dx = (max_p[0] - min_p[0]).max(0.0);
        let dy = (max_p[1] - min_p[1]).max(0.0);
        let dz = (max_p[2] - min_p[2]).max(0.0);
        (dx * dx + dy * dy + dz * dz).sqrt().max(50.0)
    } else {
        100.0
    }
}

fn surface_kind_mismatch_count(a: &[SurfaceKind], b: &[SurfaceKind]) -> usize {
    let mut rem: Vec<SurfaceKind> = b.to_vec();
    let mut mismatches = 0usize;
    for kind in a {
        if let Some(pos) = rem.iter().position(|k| k == kind) {
            rem.swap_remove(pos);
        } else {
            mismatches += 1;
        }
    }
    mismatches + rem.len()
}

pub(crate) fn resolve_edges(
    mesh: &RenderMesh,
    raw_ids: &[u32],
    sigs: &[EdgeSignature],
) -> Resolution {
    if sigs.is_empty() {
        return Resolution {
            ids: raw_ids.to_vec(),
            ambiguous: Vec::new(),
            missing: Vec::new(),
            uncertain: Vec::new(),
        };
    }
    let max_score = (mesh_characteristic_diagonal(mesh) * 0.5).clamp(60.0, 250.0);
    let mut ids = Vec::with_capacity(sigs.len());
    let mut ambiguous = Vec::new();
    let mut missing = Vec::new();
    let mut uncertain = Vec::new();

    for (idx, sig) in sigs.iter().enumerate() {
        let mut best_id: Option<u32> = None;
        let mut best_score = f64::MAX;
        let mut second_score = f64::MAX;

        for e in &mesh.edges {
            if let Some(ct) = sig.curve_type {
                if e.curve_type != ct {
                    continue;
                }
            } else if e.is_circular != sig.is_circular {
                continue;
            }

            let mut score = vec3_dist(e.midpoint, sig.midpoint)
                + 0.1 * (e.length_mm - sig.length_mm).abs()
                + 0.5 * (e.radius_mm - sig.radius_mm).abs();

            if let Some(st) = sig.tangent {
                let n1 = vec3_norm(st);
                let n2 = vec3_norm(e.tangent);
                if n1 > 1e-6 && n2 > 1e-6 {
                    let dot = (vec3_dot(st, e.tangent) / (n1 * n2)).abs().min(1.0);
                    score += 15.0 * (1.0 - dot);
                }
            }

            if let (Some(bmin), Some(bmax)) = (sig.bbox_min, sig.bbox_max) {
                score += 0.1 * (vec3_l1(e.bbox_min, bmin) + vec3_l1(e.bbox_max, bmax));
            }

            if !sig.adjacent_normals.is_empty() && !e.adjacent_normals.is_empty() {
                let adj_sum: f64 = sig
                    .adjacent_normals
                    .iter()
                    .map(|sn| {
                        let max_match = e
                            .adjacent_normals
                            .iter()
                            .map(|en| vec3_dot(*sn, *en).abs().min(1.0))
                            .fold(0.0_f64, f64::max);
                        1.0 - max_match
                    })
                    .sum();
                score += 8.0 * (adj_sum / sig.adjacent_normals.len() as f64);
            }

            if !sig.adjacent_surface_types.is_empty() && !e.adjacent_surface_types.is_empty() {
                let mm = surface_kind_mismatch_count(
                    &sig.adjacent_surface_types,
                    &e.adjacent_surface_types,
                );
                score += 12.0 * (mm as f64);
            }

            if score < best_score {
                if best_id != Some(e.id) {
                    second_score = best_score;
                }
                best_score = score;
                best_id = Some(e.id);
            } else if best_id != Some(e.id) && score < second_score {
                second_score = score;
            }
        }

        match best_id {
            None => missing.push(idx),
            Some(id) if best_score > max_score => {
                let _ = id;
                missing.push(idx);
            }
            Some(id) => {
                if (second_score < f64::MAX
                    && (second_score - best_score) < 1e-3 + 0.01 * best_score)
                    || ids.contains(&id)
                {
                    ambiguous.push(idx);
                } else {
                    if best_score > 10.0 {
                        uncertain.push((idx, best_score));
                    }
                    ids.push(id);
                }
            }
        }
    }

    Resolution {
        ids,
        ambiguous,
        missing,
        uncertain,
    }
}

pub(crate) fn resolve_faces(
    mesh: &RenderMesh,
    raw_ids: &[u32],
    sigs: &[FaceSignature],
) -> Resolution {
    if sigs.is_empty() {
        return Resolution {
            ids: raw_ids.to_vec(),
            ambiguous: Vec::new(),
            missing: Vec::new(),
            uncertain: Vec::new(),
        };
    }
    let max_score = (mesh_characteristic_diagonal(mesh) * 0.5).clamp(60.0, 250.0);
    let mut ids = Vec::with_capacity(sigs.len());
    let mut ambiguous = Vec::new();
    let mut missing = Vec::new();
    let mut uncertain = Vec::new();

    for (idx, sig) in sigs.iter().enumerate() {
        let mut best_id: Option<u32> = None;
        let mut best_score = f64::MAX;
        let mut second_score = f64::MAX;
        let is_planar_sig = sig
            .surface_type
            .map(|st| st == SurfaceKind::Plane)
            .unwrap_or(sig.is_planar);

        for f in &mesh.faces {
            if let Some(st) = sig.surface_type {
                if f.surface_type != st {
                    continue;
                }
            } else if f.is_planar != sig.is_planar {
                continue;
            }
            if let Some(want_internal) = sig.is_internal {
                if (sig.is_cylindrical || f.is_cylindrical) && f.is_internal != want_internal {
                    continue;
                }
            }

            let ndot = vec3_dot(f.normal, sig.normal);
            if is_planar_sig && ndot < 0.90 {
                continue;
            }
            let d = if is_planar_sig {
                ndot.min(1.0)
            } else {
                ndot.abs().min(1.0)
            };
            let mut score = vec3_dist(f.centroid, sig.centroid)
                + 100.0 * (1.0 - d).max(0.0)
                + 0.5 * (f.radius_mm - sig.radius_mm).abs();

            if let Some(want_internal) = sig.is_internal {
                if f.is_internal != want_internal {
                    score += 40.0;
                }
            }
            if let Some(area) = sig.area_mm2 {
                score += 0.05 * (f.area_mm2 - area).abs().sqrt();
            }
            if let (Some(bmin), Some(bmax)) = (sig.bbox_min, sig.bbox_max) {
                score += 0.1 * (vec3_l1(f.bbox_min, bmin) + vec3_l1(f.bbox_max, bmax));
            }
            if sig.adjacency_hash != 0 && f.adjacency_hash == sig.adjacency_hash {
                // Deterministic tie-break score bonus for exact topological neighborhood match.
                score -= 2.0;
            }

            if score < best_score {
                if best_id != Some(f.id) {
                    second_score = best_score;
                }
                best_score = score;
                best_id = Some(f.id);
            } else if best_id != Some(f.id) && score < second_score {
                second_score = score;
            }
        }

        match best_id {
            None => missing.push(idx),
            Some(id) if best_score > max_score => {
                let _ = id;
                missing.push(idx);
            }
            Some(id) => {
                if (second_score < f64::MAX
                    && (second_score - best_score) < 1e-3 + 0.01 * best_score.max(0.0))
                    || ids.contains(&id)
                {
                    ambiguous.push(idx);
                } else {
                    if best_score > 10.0 {
                        uncertain.push((idx, best_score));
                    }
                    ids.push(id);
                }
            }
        }
    }

    Resolution {
        ids,
        ambiguous,
        missing,
        uncertain,
    }
}
