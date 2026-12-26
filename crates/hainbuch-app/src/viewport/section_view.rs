//! Real OpenCASCADE Closed-Cap Section View Manager:
//! Uses `BrepSolid::section_half_space()` to build true watertight sectioned B-Rep solids with
//! closed planar cap faces (preserving hollow bores!), multi-plane quarter sections, and saved presets.

use hainbuch_kernel::{BrepSolid, EdgeInfo, FaceInfo, RenderMesh};
use std::collections::HashMap;
use std::sync::Arc;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SectionAxis {
    ZFront,
    XRight,
    YTop,
}

impl SectionAxis {
    pub fn label_de(self) -> &'static str {
        match self {
            SectionAxis::ZFront => "Z (Vorne)",
            SectionAxis::XRight => "X (Rechts)",
            SectionAxis::YTop => "Y (Oben)",
        }
    }

    pub fn normal(self, flip: bool) -> [f64; 3] {
        let s = if flip { -1.0 } else { 1.0 };
        match self {
            SectionAxis::ZFront => [0.0, 0.0, s],
            SectionAxis::XRight => [s, 0.0, 0.0],
            SectionAxis::YTop => [0.0, s, 0.0],
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SectionPlaneCfg {
    pub enabled: bool,
    pub axis: SectionAxis,
    pub offset_mm: f64,
    pub flip: bool,
}

#[derive(Debug, Clone)]
pub struct SectionPreset {
    pub name: String,
    pub plane1: SectionPlaneCfg,
    pub plane2: SectionPlaneCfg,
}

pub struct SectionViewManager {
    pub enabled: bool,
    pub plane1: SectionPlaneCfg,
    pub plane2: SectionPlaneCfg,
    pub cap_color: [f32; 3],
    pub presets: Vec<SectionPreset>,

    // Cached sectioned mesh & cap face IDs keyed by (base_revision, params)
    cached_base_rev: u64,
    cached_key: (bool, i64, u8, bool, bool, i64, u8, bool),
    cached_attempted: bool,
    #[cfg(test)]
    compute_count: u64,
    pub sectioned_mesh: Option<Arc<RenderMesh>>,
    pub sectioned_revision: u64,
    pub cap_face_ids: Vec<u32>,
    pub display_to_base_face: HashMap<u32, u32>,
    pub display_to_base_edge: HashMap<u32, u32>,
    pub last_error: Option<String>,
}

impl Default for SectionViewManager {
    fn default() -> Self {
        Self {
            enabled: false,
            plane1: SectionPlaneCfg {
                enabled: true,
                axis: SectionAxis::ZFront,
                offset_mm: 0.0,
                flip: false,
            },
            plane2: SectionPlaneCfg {
                enabled: false,
                axis: SectionAxis::XRight,
                offset_mm: 0.0,
                flip: false,
            },
            cap_color: [0.82, 0.20, 0.22], // Industrial Hainbuch red-tinted machined cap
            presets: vec![
                SectionPreset {
                    name: "Halbschnitt Z=0".into(),
                    plane1: SectionPlaneCfg {
                        enabled: true,
                        axis: SectionAxis::ZFront,
                        offset_mm: 0.0,
                        flip: false,
                    },
                    plane2: SectionPlaneCfg {
                        enabled: false,
                        axis: SectionAxis::XRight,
                        offset_mm: 0.0,
                        flip: false,
                    },
                },
                SectionPreset {
                    name: "Viertelschnitt X+Z".into(),
                    plane1: SectionPlaneCfg {
                        enabled: true,
                        axis: SectionAxis::ZFront,
                        offset_mm: 0.0,
                        flip: false,
                    },
                    plane2: SectionPlaneCfg {
                        enabled: true,
                        axis: SectionAxis::XRight,
                        offset_mm: 0.0,
                        flip: false,
                    },
                },
            ],
            cached_base_rev: 0,
            cached_key: (false, 0, 0, false, false, 0, 0, false),
            cached_attempted: false,
            #[cfg(test)]
            compute_count: 0,
            sectioned_mesh: None,
            sectioned_revision: 100_000,
            cap_face_ids: Vec::new(),
            display_to_base_face: HashMap::new(),
            display_to_base_edge: HashMap::new(),
            last_error: None,
        }
    }
}

impl SectionViewManager {
    pub fn clear(&mut self) {
        self.enabled = false;
        self.cached_base_rev = 0;
        self.cached_attempted = false;
        self.sectioned_mesh = None;
        self.cap_face_ids.clear();
        self.display_to_base_face.clear();
        self.display_to_base_edge.clear();
        self.last_error = None;
    }

    /// Returns `true` when an active boolean section cut mesh is currently displayed.
    pub fn is_active(&self) -> bool {
        self.enabled && self.sectioned_mesh.is_some()
    }

    /// Returns `true` if `display_fid` is a virtual section-cut cap face on the active sectioned mesh.
    pub fn is_cap_face(&self, display_fid: u32) -> bool {
        self.is_active() && self.cap_face_ids.contains(&display_fid)
    }

    /// Maps a picked `display_mesh` `face_id` back to the canonical `base_mesh` (`ctrl.mesh`) `face_id`,
    /// returning `None` for virtual section-cap faces (`cap_face_ids.contains(&display_fid)`).
    pub fn map_picked_face(
        &self,
        display_mesh: &RenderMesh,
        base_mesh: &RenderMesh,
        display_fid: u32,
        hit_point_mm_f64: Option<[f64; 3]>,
    ) -> Option<u32> {
        if display_fid == 0 {
            return None;
        }
        if !self.is_active() {
            return Some(display_fid);
        }
        if self.cap_face_ids.contains(&display_fid) {
            return None;
        }
        map_section_face_to_base(
            display_mesh,
            base_mesh,
            &self.cap_face_ids,
            display_fid,
            hit_point_mm_f64,
        )
        .or_else(|| self.display_to_base_face.get(&display_fid).copied())
    }

    /// Maps a picked `display_mesh` `edge_id` back to the canonical `base_mesh` (`ctrl.mesh`) `edge_id`,
    /// returning `None` for virtual cut-cap boundary edges.
    pub fn map_picked_edge(
        &self,
        display_mesh: &RenderMesh,
        base_mesh: &RenderMesh,
        display_eid: u32,
        hit_point_mm_f64: Option<[f64; 3]>,
    ) -> Option<u32> {
        if display_eid == 0 {
            return None;
        }
        if !self.is_active() {
            return Some(display_eid);
        }
        map_section_edge_to_base(
            display_mesh,
            base_mesh,
            &self.cap_face_ids,
            &self.display_to_base_face,
            display_eid,
            hit_point_mm_f64,
        )
        .or_else(|| self.display_to_base_edge.get(&display_eid).copied())
    }

    /// Maps a marquee list of `display_mesh` face IDs back to deduplicated canonical `base_mesh` face IDs.
    pub fn map_marquee_faces(
        &self,
        display_mesh: &RenderMesh,
        base_mesh: &RenderMesh,
        display_fids: &[u32],
    ) -> Vec<u32> {
        if !self.is_active() {
            return display_fids.to_vec();
        }
        let mut out = Vec::with_capacity(display_fids.len());
        for &dfid in display_fids {
            if let Some(bfid) = self.map_picked_face(display_mesh, base_mesh, dfid, None) {
                if !out.contains(&bfid) {
                    out.push(bfid);
                }
            }
        }
        out
    }

    /// Maps a marquee list of `display_mesh` edge IDs back to deduplicated canonical `base_mesh` edge IDs.
    pub fn map_marquee_edges(
        &self,
        display_mesh: &RenderMesh,
        base_mesh: &RenderMesh,
        display_eids: &[u32],
    ) -> Vec<u32> {
        if !self.is_active() {
            return display_eids.to_vec();
        }
        let mut out = Vec::with_capacity(display_eids.len());
        for &deid in display_eids {
            if let Some(beid) = self.map_picked_edge(display_mesh, base_mesh, deid, None) {
                if !out.contains(&beid) {
                    out.push(beid);
                }
            }
        }
        out
    }

    /// Maps canonical `base_mesh` face IDs onto the active `display_mesh` face IDs for 3D shader highlighting.
    pub fn base_faces_to_display(&self, base_fids: &[u32]) -> Vec<u32> {
        if !self.is_active() || base_fids.is_empty() {
            return base_fids.to_vec();
        }
        let mut out = Vec::new();
        for (&dfid, &bfid) in &self.display_to_base_face {
            if base_fids.contains(&bfid) && !out.contains(&dfid) {
                out.push(dfid);
            }
        }
        out
    }

    /// Maps a single canonical `base_mesh` hover face ID onto a `display_mesh` face ID for 3D shader highlighting.
    pub fn base_face_to_display(&self, base_fid: Option<u32>) -> Option<u32> {
        let bfid = base_fid?;
        if !self.is_active() {
            return Some(bfid);
        }
        self.display_to_base_face
            .iter()
            .find_map(|(&dfid, &mapped)| (mapped == bfid).then_some(dfid))
    }

    /// Maps canonical `base_mesh` edge IDs onto the active `display_mesh` edge IDs for 3D shader highlighting.
    pub fn base_edges_to_display(&self, base_eids: &[u32]) -> Vec<u32> {
        if !self.is_active() || base_eids.is_empty() {
            return base_eids.to_vec();
        }
        let mut out = Vec::new();
        for (&deid, &beid) in &self.display_to_base_edge {
            if base_eids.contains(&beid) && !out.contains(&deid) {
                out.push(deid);
            }
        }
        out
    }

    /// Maps a single canonical `base_mesh` hover edge ID onto a `display_mesh` edge ID for 3D shader highlighting.
    pub fn base_edge_to_display(&self, base_eid: Option<u32>) -> Option<u32> {
        let beid = base_eid?;
        if !self.is_active() {
            return Some(beid);
        }
        self.display_to_base_edge
            .iter()
            .find_map(|(&deid, &mapped)| (mapped == beid).then_some(deid))
    }

    fn param_key(&self) -> (bool, i64, u8, bool, bool, i64, u8, bool) {
        (
            self.plane1.enabled,
            (self.plane1.offset_mm * 1000.0).round() as i64,
            self.plane1.axis as u8,
            self.plane1.flip,
            self.plane2.enabled,
            (self.plane2.offset_mm * 1000.0).round() as i64,
            self.plane2.axis as u8,
            self.plane2.flip,
        )
    }

    pub fn save_current_preset(&mut self) {
        let n = self.presets.len() + 1;
        self.presets.push(SectionPreset {
            name: format!("Schnitt #{n}"),
            plane1: self.plane1,
            plane2: self.plane2,
        });
    }

    pub fn apply_preset(&mut self, idx: usize) {
        if let Some(p) = self.presets.get(idx) {
            self.plane1 = p.plane1;
            self.plane2 = p.plane2;
            self.enabled = true;
            self.cached_attempted = false;
        }
    }

    /// Ensures the real OpenCASCADE closed-cap sectioned mesh is up to date when `enabled == true`.
    /// Returns `(mesh_to_render, revision_to_render, cap_face_ids)`.
    pub fn resolve_display_mesh(
        &mut self,
        base_solid: Option<&BrepSolid>,
        base_mesh: &Arc<RenderMesh>,
        base_revision: u64,
    ) -> (Arc<RenderMesh>, u64, Vec<u32>) {
        if !self.enabled {
            return (base_mesh.clone(), base_revision, Vec::new());
        }
        let Some(solid) = base_solid else {
            return (base_mesh.clone(), base_revision, Vec::new());
        };
        let key = self.param_key();
        if self.cached_base_rev == base_revision && self.cached_key == key && self.cached_attempted
        {
            if let Some(mesh) = &self.sectioned_mesh {
                return (
                    mesh.clone(),
                    self.sectioned_revision,
                    self.cap_face_ids.clone(),
                );
            }
            return (base_mesh.clone(), base_revision, Vec::new());
        }

        // Key or mesh revision changed (or first attempt): reset and compute once for this key.
        self.cached_attempted = false;
        self.cached_base_rev = base_revision;
        self.cached_key = key;
        self.sectioned_mesh = None;
        self.cap_face_ids.clear();
        self.display_to_base_face.clear();
        self.display_to_base_edge.clear();
        self.last_error = None;
        self.cached_attempted = true;
        #[cfg(test)]
        {
            self.compute_count += 1;
        }

        let mut active_planes: Vec<([f64; 3], f64)> = Vec::new();
        let mut cur = match solid.deep_copy() {
            Ok(s) => s,
            Err(e) => {
                self.last_error = Some(e.to_string());
                return (base_mesh.clone(), base_revision, Vec::new());
            }
        };

        for cfg in [self.plane1, self.plane2] {
            if !cfg.enabled {
                continue;
            }
            let n = cfg.axis.normal(cfg.flip);
            let off = if cfg.flip {
                -cfg.offset_mm
            } else {
                cfg.offset_mm
            };
            match cur.section_half_space(n, off) {
                Ok(cut_solid) => {
                    cur = cut_solid;
                    active_planes.push((n, off));
                }
                Err(e) => {
                    self.last_error = Some(e.message);
                    self.sectioned_mesh = None;
                    self.cap_face_ids.clear();
                    self.display_to_base_face.clear();
                    self.display_to_base_edge.clear();
                    return (base_mesh.clone(), base_revision, Vec::new());
                }
            }
        }

        if active_planes.is_empty() {
            return (base_mesh.clone(), base_revision, Vec::new());
        }

        let sec_mesh = cur.tessellate(0.18, 0.25);
        // Identify exact newly created planar cap faces lying on any active cut plane
        let mut caps = Vec::new();
        for f in &sec_mesh.faces {
            if !f.is_planar {
                continue;
            }
            for &(n, off) in &active_planes {
                let c64 = f.centroid_world_f64();
                let dot_n = f.normal[0] as f64 * n[0]
                    + f.normal[1] as f64 * n[1]
                    + f.normal[2] as f64 * n[2];
                let dist = (c64[0] * n[0] + c64[1] * n[1] + c64[2] * n[2] - off).abs();
                if dot_n.abs() > 0.985 && dist < 0.08 {
                    caps.push(f.id);
                    break;
                }
            }
        }

        let mut face_map = HashMap::new();
        for df in &sec_mesh.faces {
            if caps.contains(&df.id) {
                continue;
            }
            if let Some(bfid) = map_section_face_to_base(&sec_mesh, base_mesh, &caps, df.id, None) {
                face_map.insert(df.id, bfid);
            }
        }
        let mut edge_map = HashMap::new();
        for de in &sec_mesh.edges {
            if let Some(beid) =
                map_section_edge_to_base(&sec_mesh, base_mesh, &caps, &face_map, de.id, None)
            {
                edge_map.insert(de.id, beid);
            }
        }

        let arc = Arc::new(sec_mesh);
        self.sectioned_mesh = Some(arc.clone());
        self.sectioned_revision = self.sectioned_revision.wrapping_add(1);
        self.cap_face_ids = caps.clone();
        self.display_to_base_face = face_map;
        self.display_to_base_edge = edge_map;
        (arc, self.sectioned_revision, caps)
    }
}

fn dot3(a: [f32; 3], b: [f32; 3]) -> f64 {
    (a[0] as f64) * (b[0] as f64) + (a[1] as f64) * (b[1] as f64) + (a[2] as f64) * (b[2] as f64)
}

fn dot3_f64(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn dist3_f64(a: [f64; 3], b: [f64; 3]) -> f64 {
    let dx = a[0] - b[0];
    let dy = a[1] - b[1];
    let dz = a[2] - b[2];
    (dx * dx + dy * dy + dz * dz).sqrt()
}

fn cross_len3(a: [f64; 3], b: [f64; 3]) -> f64 {
    let cx = a[1] * b[2] - a[2] * b[1];
    let cy = a[2] * b[0] - a[0] * b[2];
    let cz = a[0] * b[1] - a[1] * b[0];
    (cx * cx + cy * cy + cz * cz).sqrt()
}

fn point_bbox_excess_f64(pt: [f64; 3], bmin: [f64; 3], bmax: [f64; 3]) -> f64 {
    let mut ex = 0.0_f64;
    for k in 0..3 {
        let p = pt[k];
        let lo = bmin[k];
        let hi = bmax[k];
        if p < lo {
            ex = ex.max(lo - p);
        } else if p > hi {
            ex = ex.max(p - hi);
        }
    }
    ex
}

fn sub_bbox_excess_f64(
    sub_min: [f64; 3],
    sub_max: [f64; 3],
    parent_min: [f64; 3],
    parent_max: [f64; 3],
) -> f64 {
    point_bbox_excess_f64(sub_min, parent_min, parent_max)
        .max(point_bbox_excess_f64(sub_max, parent_min, parent_max))
}

fn dist_pt_seg3_f64(p: [f64; 3], a: [f64; 3], b: [f64; 3]) -> f64 {
    let ab = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
    let len2 = ab[0] * ab[0] + ab[1] * ab[1] + ab[2] * ab[2];
    if len2 < 1e-12 {
        return dist3_f64(p, a);
    }
    let ap = [p[0] - a[0], p[1] - a[1], p[2] - a[2]];
    let t = ((ap[0] * ab[0] + ap[1] * ab[1] + ap[2] * ab[2]) / len2).clamp(0.0, 1.0);
    let proj = [a[0] + t * ab[0], a[1] + t * ab[1], a[2] + t * ab[2]];
    dist3_f64(p, proj)
}

/// Deterministically maps a picked `display_mesh` face ID on a boolean section-cut mesh
/// back to its original `base_mesh` face ID, returning `None` for virtual cut-cap faces.
/// Evaluates all plane, coaxial, and bounding-box distances in `f64` using OCCT `f64` centroids,
/// axis origins, and bboxes so mapping stays accurate at `250,000+ mm` / `750,000+ mm`.
pub fn map_section_face_to_base(
    sec_mesh: &RenderMesh,
    base_mesh: &RenderMesh,
    cap_face_ids: &[u32],
    display_fid: u32,
    hit_point_mm_f64: Option<[f64; 3]>,
) -> Option<u32> {
    if display_fid == 0 || cap_face_ids.contains(&display_fid) {
        return None;
    }
    let df: &FaceInfo = sec_mesh.faces.iter().find(|f| f.id == display_fid)?;
    let df_c = df.centroid_world_f64();
    let df_ao = df.axis_origin_world_f64();
    let df_bmin = df.bbox_min_world_f64();
    let df_bmax = df.bbox_max_world_f64();
    let query_pt = hit_point_mm_f64.unwrap_or(df_c);

    let mut best_id: Option<u32> = None;
    let mut best_score = f64::MAX;

    for bf in &base_mesh.faces {
        if bf.surface_type != df.surface_type
            || bf.is_planar != df.is_planar
            || bf.is_cylindrical != df.is_cylindrical
        {
            continue;
        }
        let bf_c = bf.centroid_world_f64();
        let bf_ao = bf.axis_origin_world_f64();
        let bf_bmin = bf.bbox_min_world_f64();
        let bf_bmax = bf.bbox_max_world_f64();
        let bbox_ex = sub_bbox_excess_f64(df_bmin, df_bmax, bf_bmin, bf_bmax)
            .max(point_bbox_excess_f64(query_pt, bf_bmin, bf_bmax));
        if bbox_ex > 0.9 {
            continue;
        }

        let score = if df.is_planar {
            let ndot = dot3(df.normal, bf.normal);
            if ndot < 0.96 {
                continue;
            }
            let bf_n = [
                f64::from(bf.normal[0]),
                f64::from(bf.normal[1]),
                f64::from(bf.normal[2]),
            ];
            let diff_q = [
                query_pt[0] - bf_c[0],
                query_pt[1] - bf_c[1],
                query_pt[2] - bf_c[2],
            ];
            let diff_c = [df_c[0] - bf_c[0], df_c[1] - bf_c[1], df_c[2] - bf_c[2]];
            let plane_d_q = dot3_f64(diff_q, bf_n).abs();
            let plane_d_c = dot3_f64(diff_c, bf_n).abs();
            if plane_d_q > 0.35 || plane_d_c > 0.35 {
                continue;
            }
            plane_d_q * 50.0
                + plane_d_c * 30.0
                + (1.0 - ndot.min(1.0)) * 100.0
                + bbox_ex * 10.0
                + dist3_f64(query_pt, bf_c) * 0.05
                + dist3_f64(df_c, bf_c) * 0.05
        } else if df.is_cylindrical {
            if bf.is_internal != df.is_internal {
                continue;
            }
            let rad_tol = 0.35_f64.max(bf.radius_mm.abs() * 0.025);
            let rad_err = (bf.radius_mm - df.radius_mm).abs();
            if rad_err > rad_tol {
                continue;
            }
            let ax_dot = dot3(df.normal, bf.normal).abs();
            if ax_dot < 0.96 {
                continue;
            }
            let ax_norm = (bf.normal[0] as f64)
                .hypot(bf.normal[1] as f64)
                .hypot(bf.normal[2] as f64);
            let ax_unit = if ax_norm > 1e-6 {
                [
                    bf.normal[0] as f64 / ax_norm,
                    bf.normal[1] as f64 / ax_norm,
                    bf.normal[2] as f64 / ax_norm,
                ]
            } else {
                [0.0, 0.0, 1.0]
            };
            let d_origin = [
                df_ao[0] - bf_ao[0],
                df_ao[1] - bf_ao[1],
                df_ao[2] - bf_ao[2],
            ];
            let coaxial_err = cross_len3(d_origin, ax_unit);
            if coaxial_err > 0.5 {
                continue;
            }
            let dq = [
                query_pt[0] - bf_ao[0],
                query_pt[1] - bf_ao[1],
                query_pt[2] - bf_ao[2],
            ];
            let q_rad_err = (cross_len3(dq, ax_unit) - bf.radius_mm).abs();
            if q_rad_err > 0.6 {
                continue;
            }
            coaxial_err * 30.0
                + rad_err * 25.0
                + q_rad_err * 20.0
                + (1.0 - ax_dot.min(1.0)) * 100.0
                + bbox_ex * 10.0
                + dist3_f64(query_pt, bf_c) * 0.05
        } else {
            let rad_err = (bf.radius_mm - df.radius_mm).abs();
            if df.radius_mm > 1e-3 && rad_err > 0.5_f64.max(bf.radius_mm * 0.04) {
                continue;
            }
            bbox_ex * 20.0
                + rad_err * 5.0
                + dist3_f64(query_pt, bf_c) * 0.4
                + dist3_f64(df_c, bf_c) * 0.4
        };

        if score < best_score {
            best_score = score;
            best_id = Some(bf.id);
        }
    }

    best_id
}

/// Deterministically maps a picked `display_mesh` edge ID on a boolean section-cut mesh
/// back to its original `base_mesh` edge ID, returning `None` for virtual cut-cap boundary edges.
/// Uses exact `f64` edge midpoints, floating-origin `edge_world_position_f64`, and `f64` bboxes.
pub fn map_section_edge_to_base(
    sec_mesh: &RenderMesh,
    base_mesh: &RenderMesh,
    cap_face_ids: &[u32],
    face_map: &HashMap<u32, u32>,
    display_eid: u32,
    hit_point_mm_f64: Option<[f64; 3]>,
) -> Option<u32> {
    if display_eid == 0 {
        return None;
    }
    let de: &EdgeInfo = sec_mesh.edges.iter().find(|e| e.id == display_eid)?;

    // Edges whose adjacent faces are all virtual cap faces (e.g. intersection of two cut planes) are always virtual.
    if !de.face_ids.is_empty() && de.face_ids.iter().all(|fid| cap_face_ids.contains(fid)) {
        return None;
    }
    let touches_cap = de.face_ids.iter().any(|fid| cap_face_ids.contains(fid));

    let de_mid = de.midpoint_world_f64();
    let de_bmin = de.bbox_min_world_f64();
    let de_bmax = de.bbox_max_world_f64();

    // Collect exact `f64` sample points along the picked display edge polyline.
    let mut sample_pts: Vec<[f64; 3]> = Vec::with_capacity(6);
    if let Some(hp) = hit_point_mm_f64 {
        sample_pts.push(hp);
    }
    sample_pts.push(de_mid);
    let sec_seg_count = sec_mesh.edge_positions.len() / 2;
    let mut first_pt: Option<[f64; 3]> = None;
    let mut last_pt: Option<[f64; 3]> = None;
    for s in 0..sec_seg_count {
        if sec_mesh.edge_segment_ids.get(2 * s).copied() == Some(display_eid) {
            if let (Some(pa), Some(pb)) = (
                sec_mesh.edge_world_position_f64(2 * s),
                sec_mesh.edge_world_position_f64(2 * s + 1),
            ) {
                if first_pt.is_none() {
                    first_pt = Some(pa);
                }
                last_pt = Some(pb);
            }
        }
    }
    if let Some(fp) = first_pt {
        sample_pts.push(fp);
    }
    if let Some(lp) = last_pt {
        sample_pts.push(lp);
    }

    let mapped_adj_faces: Vec<u32> = de
        .face_ids
        .iter()
        .filter_map(|fid| face_map.get(fid).copied())
        .collect();

    let base_seg_count = base_mesh.edge_positions.len() / 2;
    let mut best_id: Option<u32> = None;
    let mut best_score = f64::MAX;
    let poly_tol = if touches_cap { 0.12 } else { 0.45 };

    for be in &base_mesh.edges {
        if be.curve_type != de.curve_type && be.is_circular != de.is_circular {
            continue;
        }
        if de.is_circular {
            let r_tol = 0.35_f64.max(be.radius_mm.abs() * 0.025);
            if (be.radius_mm - de.radius_mm).abs() > r_tol {
                continue;
            }
        }
        let be_mid = be.midpoint_world_f64();
        let be_bmin = be.bbox_min_world_f64();
        let be_bmax = be.bbox_max_world_f64();
        let bbox_ex = sub_bbox_excess_f64(de_bmin, de_bmax, be_bmin, be_bmax);
        if bbox_ex > 0.9 {
            continue;
        }
        if !de.is_circular {
            let tn_d = dot3(de.tangent, de.tangent).sqrt();
            let tn_b = dot3(be.tangent, be.tangent).sqrt();
            if tn_d > 1e-4 && tn_b > 1e-4 {
                let tdot = (dot3(de.tangent, be.tangent) / (tn_d * tn_b)).abs();
                if tdot < 0.96 {
                    continue;
                }
            }
        }

        let mut max_poly_d = 0.0_f64;
        let mut has_base_segs = false;
        for &sp in &sample_pts {
            let mut min_d = f64::MAX;
            for s in 0..base_seg_count {
                if base_mesh.edge_segment_ids.get(2 * s).copied() == Some(be.id) {
                    if let (Some(pa), Some(pb)) = (
                        base_mesh.edge_world_position_f64(2 * s),
                        base_mesh.edge_world_position_f64(2 * s + 1),
                    ) {
                        has_base_segs = true;
                        min_d = min_d.min(dist_pt_seg3_f64(sp, pa, pb));
                    }
                }
            }
            if !has_base_segs {
                min_d = dist3_f64(sp, be_mid);
            }
            max_poly_d = max_poly_d.max(min_d);
            if max_poly_d > poly_tol {
                break;
            }
        }
        if max_poly_d > poly_tol {
            continue;
        }

        let shared_faces = mapped_adj_faces
            .iter()
            .filter(|bfid| be.face_ids.contains(bfid))
            .count();
        if touches_cap && shared_faces < 2 && base_mesh.faces.len() >= 2 {
            continue;
        }

        let mut score = max_poly_d * 40.0
            + bbox_ex * 10.0
            + dist3_f64(de_mid, be_mid) * 0.1
            + (de.radius_mm - be.radius_mm).abs() * 2.0;
        score -= (shared_faces as f64) * 3.0;

        if score < best_score {
            best_score = score;
            best_id = Some(be.id);
        }
    }

    best_id
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn missed_section_cut_caches_attempt_and_avoids_recompute_on_same_key() {
        let solid = BrepSolid::make_cylinder(20.0, 30.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0])
            .expect("cylinder solid");
        let base_mesh = Arc::new(solid.tessellate(0.2, 0.25));

        let mut mgr = SectionViewManager {
            enabled: true,
            plane1: SectionPlaneCfg {
                enabled: true,
                axis: SectionAxis::YTop,
                offset_mm: -500.0,
                flip: false,
            },
            ..SectionViewManager::default()
        };
        mgr.plane2.enabled = false;

        // Pick a direction/offset where the half-space completely cuts away the solid (missed cut).
        let (mesh1, rev1, caps1) = mgr.resolve_display_mesh(Some(&solid), &base_mesh, 1);
        if mgr.sectioned_mesh.is_some() {
            // Try flipped direction if unflipped kept the entire solid
            mgr.plane1.flip = true;
            mgr.compute_count = 0;
            let (m_flip, r_flip, c_flip) = mgr.resolve_display_mesh(Some(&solid), &base_mesh, 1);
            assert_eq!(r_flip, 1);
            assert!(c_flip.is_empty());
            assert!(Arc::ptr_eq(&m_flip, &base_mesh));
        } else {
            assert_eq!(rev1, 1);
            assert!(caps1.is_empty());
            assert!(Arc::ptr_eq(&mesh1, &base_mesh));
        }

        assert!(
            mgr.sectioned_mesh.is_none(),
            "missed section cut must leave sectioned_mesh as None"
        );
        assert!(
            mgr.cached_attempted,
            "missed section cut must set cached_attempted = true"
        );
        assert_eq!(mgr.compute_count, 1);

        // Repeated calls with identical key/revision must NOT re-run the failing OCCT boolean
        for _ in 0..10 {
            let (m_again, r_again, c_again) = mgr.resolve_display_mesh(Some(&solid), &base_mesh, 1);
            assert_eq!(r_again, 1);
            assert!(c_again.is_empty());
            assert!(Arc::ptr_eq(&m_again, &base_mesh));
        }
        assert_eq!(
            mgr.compute_count, 1,
            "subsequent frames with same key must not recompute failed section cut"
        );

        // Changing parameters triggers recomputation once
        mgr.plane1.offset_mm = 15.0;
        mgr.plane1.flip = false;
        let (_m2, _r2, _c2) = mgr.resolve_display_mesh(Some(&solid), &base_mesh, 1);
        assert_eq!(mgr.compute_count, 2);
        assert!(mgr.cached_attempted);

        // Changing mesh revision triggers recomputation once
        let (_m3, _r3, _c3) = mgr.resolve_display_mesh(Some(&solid), &base_mesh, 2);
        assert_eq!(mgr.compute_count, 3);
        assert!(mgr.cached_attempted);

        // clear() resets cached_attempted = false
        mgr.clear();
        assert!(!mgr.cached_attempted);
        assert!(!mgr.enabled);
    }

    #[test]
    fn section_view_rejects_cap_faces_and_maps_real_faces_and_edges_to_base_mesh() {
        let doc = hainbuch_core::PartDocument::sample_hainbuch_flange();
        let out = doc.rebuild(0.25);
        let solid = out.solid.as_ref().expect("sample flange solid");
        let base_mesh = Arc::new(out.mesh.clone());

        let mut mgr = SectionViewManager {
            enabled: true,
            plane1: SectionPlaneCfg {
                enabled: true,
                axis: SectionAxis::XRight,
                offset_mm: 0.0,
                flip: false,
            },
            ..SectionViewManager::default()
        };
        let (sec_mesh, _rev, cap_faces) = mgr.resolve_display_mesh(Some(solid), &base_mesh, 1);
        assert!(mgr.is_active());
        assert!(
            !cap_faces.is_empty(),
            "sectioning flange through X=0 must create virtual cut-cap faces"
        );

        // 1. Virtual section-cap faces MUST be rejected (return None)
        for &cap_fid in &cap_faces {
            assert!(mgr.is_cap_face(cap_fid));
            assert_eq!(
                mgr.map_picked_face(&sec_mesh, &base_mesh, cap_fid, None),
                None,
                "virtual section-cap face #{cap_fid} must never be pickable"
            );
        }

        // 2. Real non-cap planar & cylindrical faces on sectioned mesh map back to valid base_mesh faces
        let mut mapped_planar = 0usize;
        let mut mapped_cyl = 0usize;
        for df in &sec_mesh.faces {
            if cap_faces.contains(&df.id) {
                continue;
            }
            if let Some(bfid) =
                mgr.map_picked_face(&sec_mesh, &base_mesh, df.id, Some(df.centroid_world_f64()))
            {
                let bf = base_mesh
                    .faces
                    .iter()
                    .find(|f| f.id == bfid)
                    .expect("mapped base face exists");
                assert_eq!(bf.surface_type, df.surface_type);
                if df.is_planar {
                    mapped_planar += 1;
                }
                if df.is_cylindrical {
                    assert!((bf.radius_mm - df.radius_mm).abs() < 0.5);
                    mapped_cyl += 1;
                }
            }
        }
        assert!(
            mapped_planar >= 2,
            "must map sectioned planar faces back to base mesh"
        );
        assert!(
            mapped_cyl >= 2,
            "must map sectioned cylindrical faces back to base mesh"
        );

        // 3. Marquee mapping strips all virtual cap faces and deduplicates base face IDs
        let all_display_fids: Vec<u32> = sec_mesh.faces.iter().map(|f| f.id).collect();
        let marquee_mapped = mgr.map_marquee_faces(&sec_mesh, &base_mesh, &all_display_fids);
        assert!(!marquee_mapped.is_empty());
        for &bfid in &marquee_mapped {
            assert!(base_mesh.faces.iter().any(|f| f.id == bfid));
        }

        // 4. Real surviving edges map back to valid base_mesh edges, while virtual cut edges on X=0 are excluded
        let mut mapped_edges = 0usize;
        for de in &sec_mesh.edges {
            if let Some(beid) =
                mgr.map_picked_edge(&sec_mesh, &base_mesh, de.id, Some(de.midpoint_world_f64()))
            {
                assert!(base_mesh.edges.iter().any(|e| e.id == beid));
                mapped_edges += 1;
            }
        }
        assert!(
            mapped_edges >= 2,
            "must map surviving real edges back to base mesh"
        );
    }

    #[test]
    fn section_view_mapping_preserves_1um_step_faces_and_edges_at_250m_and_750m() {
        use crate::viewport::{
            pick_mesh_bvh, MeshBvh, OrbitCamera, PickPrecision, SelectionFilter, StandardView,
        };

        let w = 800.0_f32;
        let h = 600.0_f32;
        let aspect = w / h;

        for (label, origin) in [
            ("250m", [250_000.0_f64, 250_000.0, -250_000.0]),
            ("750m", [500_000.0_f64, 900_000.0, -750_000.0]),
        ] {
            let [ox, oy, oz] = origin;
            let base = BrepSolid::make_box([10.0, 10.0, 10.0], [ox, oy, oz]).expect("base");
            let step =
                BrepSolid::make_box([5.0, 10.0, 0.001], [ox, oy, oz + 10.0]).expect("1um step");
            let solid = base.fuse(&step).expect("fuse");
            let base_mesh = Arc::new(solid.tessellate(0.05, 0.25));

            // Identify ground-truth base face IDs for the 1 um step (+Z at oz+10.001) & base (+Z at oz+10.000)
            let base_step_fid = base_mesh
                .faces
                .iter()
                .find(|f| {
                    f.is_planar
                        && f.normal[2] > 0.99
                        && (f.centroid_world_f64()[2] - (oz + 10.001)).abs() < 1e-4
                })
                .expect("base step face")
                .id;
            let base_flat_fid = base_mesh
                .faces
                .iter()
                .find(|f| {
                    f.is_planar
                        && f.normal[2] > 0.99
                        && (f.centroid_world_f64()[2] - (oz + 10.000)).abs() < 1e-4
                })
                .expect("base flat face")
                .id;
            assert_ne!(base_step_fid, base_flat_fid);

            // Cut cleanly through Y = oy + 5.0 (keeps half of BOTH the 1 um step and the base face)
            let mut mgr = SectionViewManager {
                enabled: true,
                plane1: SectionPlaneCfg {
                    enabled: true,
                    axis: SectionAxis::YTop,
                    offset_mm: oy + 5.0,
                    flip: false,
                },
                ..SectionViewManager::default()
            };
            let (sec_mesh, _rev, cap_faces) = mgr.resolve_display_mesh(Some(&solid), &base_mesh, 1);
            assert!(mgr.is_active(), "{label}: section view must activate");
            assert!(
                !cap_faces.is_empty(),
                "{label}: sectioning at Y={} must detect virtual cap face via f64 centroid",
                oy + 5.0
            );
            for &cap_fid in &cap_faces {
                assert_eq!(
                    mgr.map_picked_face(&sec_mesh, &base_mesh, cap_fid, None),
                    None,
                    "{label}: virtual cap face must be rejected"
                );
            }

            // Pick BOTH sectioned faces via floating-origin BVH and map them back using exact hit_point_mm_f64
            let sec_bvh = MeshBvh::build(&sec_mesh, 1);
            let mut cam = OrbitCamera::default();
            cam.set_standard_view(StandardView::Front);
            // Surviving half after YTop section at oy+5.0: probe whichever Y side survived!
            let sec_step_face = sec_mesh
                .faces
                .iter()
                .find(|f| {
                    !cap_faces.contains(&f.id)
                        && f.is_planar
                        && f.normal[2] > 0.99
                        && (f.centroid_world_f64()[2] - (oz + 10.001)).abs() < 1e-4
                })
                .expect("sectioned step face");
            let probe_y = sec_step_face.centroid_world_f64()[1];
            cam.set_target_f64([ox + 5.0, probe_y, oz + 10.0]);
            cam.distance = 35.0;

            let (u_s, v_s) = cam
                .project_world_f64_to_uv([ox + 2.5, probe_y, oz + 10.001], aspect)
                .expect("sec step uv");
            let (u_b, v_b) = cam
                .project_world_f64_to_uv([ox + 7.5, probe_y, oz + 10.000], aspect)
                .expect("sec base uv");
            let pick_s = pick_mesh_bvh(
                &sec_mesh,
                &sec_bvh,
                &cam,
                u_s,
                v_s,
                w,
                h,
                false,
                SelectionFilter::FacesOnly,
            )
            .expect("pick sectioned step face");
            let pick_b = pick_mesh_bvh(
                &sec_mesh,
                &sec_bvh,
                &cam,
                u_b,
                v_b,
                w,
                h,
                false,
                SelectionFilter::FacesOnly,
            )
            .expect("pick sectioned base face");
            assert_eq!(pick_s.precision, PickPrecision::FloatingOriginF64);
            assert_eq!(pick_b.precision, PickPrecision::FloatingOriginF64);

            let mapped_step = mgr.map_picked_face(
                &sec_mesh,
                &base_mesh,
                pick_s.face_id.expect("sec step id"),
                Some(pick_s.hit_point_mm_f64),
            );
            let mapped_flat = mgr.map_picked_face(
                &sec_mesh,
                &base_mesh,
                pick_b.face_id.expect("sec base id"),
                Some(pick_b.hit_point_mm_f64),
            );
            assert_eq!(
                mapped_step,
                Some(base_step_fid),
                "{label}: sectioned +1 um step face must map back to exact base step face"
            );
            assert_eq!(
                mapped_flat,
                Some(base_flat_fid),
                "{label}: sectioned base face must map back to exact base flat face"
            );

            // Surviving step outer edge (X=ox, Z=oz+10.001) and base outer edge (X=ox+10, Z=oz+10.000)
            let base_step_eid = base_mesh
                .edges
                .iter()
                .find(|e| {
                    let m = e.midpoint_world_f64();
                    (m[0] - ox).abs() < 0.05 && (m[2] - (oz + 10.001)).abs() < 1e-4
                })
                .expect("base step edge")
                .id;
            let sec_step_edge = sec_mesh
                .edges
                .iter()
                .find(|e| {
                    let m = e.midpoint_world_f64();
                    (m[0] - ox).abs() < 0.05
                        && (m[2] - (oz + 10.001)).abs() < 1e-4
                        && e.length_mm > 1.0
                })
                .expect("sectioned step edge");
            let mapped_step_edge = mgr.map_picked_edge(
                &sec_mesh,
                &base_mesh,
                sec_step_edge.id,
                Some(sec_step_edge.midpoint_world_f64()),
            );
            assert_eq!(
                mapped_step_edge,
                Some(base_step_eid),
                "{label}: sectioned +1 um step edge must map back to exact base step edge via f64 edge positions"
            );
        }

        // Legacy-mesh fallback sanity: stripping f64 metadata and local buffers near origin still maps safely
        let solid0 = BrepSolid::make_box([20.0, 20.0, 20.0], [0.0, 0.0, 0.0]).expect("origin box");
        let mut legacy_base = solid0.tessellate(0.1, 0.25);
        legacy_base.origin_offset_mm = [0.0; 3];
        legacy_base.local_positions.clear();
        legacy_base.local_edge_positions.clear();
        for f in &mut legacy_base.faces {
            f.centroid_f64 = None;
            f.axis_origin_f64 = None;
            f.bbox_min_f64 = None;
            f.bbox_max_f64 = None;
        }
        for e in &mut legacy_base.edges {
            e.midpoint_f64 = None;
            e.bbox_min_f64 = None;
            e.bbox_max_f64 = None;
        }
        let legacy_base_arc = Arc::new(legacy_base);
        let mut legacy_mgr = SectionViewManager {
            enabled: true,
            plane1: SectionPlaneCfg {
                enabled: true,
                axis: SectionAxis::YTop,
                offset_mm: 10.0,
                flip: false,
            },
            ..SectionViewManager::default()
        };
        let (legacy_sec, _rev, legacy_caps) =
            legacy_mgr.resolve_display_mesh(Some(&solid0), &legacy_base_arc, 1);
        assert!(legacy_mgr.is_active());
        assert!(!legacy_caps.is_empty());
        let non_cap = legacy_sec
            .faces
            .iter()
            .find(|f| !legacy_caps.contains(&f.id))
            .expect("non-cap face on legacy sectioned box");
        assert!(
            legacy_mgr
                .map_picked_face(&legacy_sec, &legacy_base_arc, non_cap.id, None)
                .is_some(),
            "legacy f32 base mesh must still map non-cap sectioned faces safely without panics"
        );
    }
}
