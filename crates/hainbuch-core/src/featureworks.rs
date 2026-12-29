//! STEP / B-Rep FeatureWorks Automatic Feature Recognizer.
//!
//! Analyzes any OpenCASCADE `BrepSolid` + `RenderMesh` (whether natively authored or imported
//! from STEP/IGES) to recognize holes, threads, blend fillets, chamfers, recessed planar pockets
//! and slots, and combines them with a full B-Rep `GeometryAuditReport`.

use crate::threads::{recognize_threads_from_mesh, DetectedThread};
use hainbuch_kernel::{
    BrepHoleInfo, BrepSolid, EdgeInfo, FaceInfo, GeometryAuditReport, HoleClassification,
    RenderMesh, SurfaceKind,
};
use serde::{Deserialize, Serialize};
use std::collections::{HashMap, HashSet};

/// A recognized cylindrical hole (through, blind, or uncertain) from exact `f64` B-Rep topology.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RecognizedHole {
    pub face_ids: Vec<u32>,
    pub diameter_mm: f64,
    pub depth_mm: f64,
    pub axis_origin: [f64; 3],
    pub axis_dir: [f64; 3],
    pub is_through: bool,
    pub label_de: String,
    #[serde(default)]
    pub classification: HoleClassification,
    #[serde(default)]
    pub wall_face_ids: Vec<u32>,
    #[serde(default)]
    pub bottom_face_ids: Vec<u32>,
    #[serde(default)]
    pub all_face_ids: Vec<u32>,
    #[serde(default)]
    pub entry_point_f64: [f64; 3],
    #[serde(default)]
    pub bottom_point_f64: [f64; 3],
    #[serde(default)]
    pub cyl_depth_mm: f64,
    #[serde(default)]
    pub coverage_deg: f64,
    #[serde(default)]
    pub solid_index: u32,
    #[serde(default)]
    pub solid_count: u32,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub remaining_wall_mm: Option<f64>,
    #[serde(default)]
    pub editable: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub edit_blocked_reason: Option<String>,
}

/// A recognized cylindrical or toroidal blend fillet face.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RecognizedFillet {
    pub face_id: u32,
    pub radius_mm: f64,
    pub is_concave: bool,
    pub surface_kind: SurfaceKind,
    pub centroid: [f32; 3],
    pub area_mm2: f64,
}

/// A recognized planar or conical bevel chamfer face.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RecognizedChamfer {
    pub face_id: u32,
    pub width_mm: f64,
    pub angle_deg: f64,
    pub centroid: [f32; 3],
    pub area_mm2: f64,
}

/// A recognized recessed planar pocket or keyway slot.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RecognizedPocket {
    pub floor_face_id: u32,
    pub wall_face_ids: Vec<u32>,
    pub depth_mm: f64,
    pub area_mm2: f64,
    pub normal: [f32; 3],
    pub centroid: [f32; 3],
    pub label_de: String,
}

/// Recognition status distinguishing analytic B-Rep evaluation from fail-closed faceted-mesh
/// rejection (e.g. STL triangle meshes).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum FeatureWorksRecognitionStatus {
    /// Input geometry was evaluated as an analytic B-Rep solid.
    #[default]
    AnalyticBRepCompleted,
    /// Input geometry is a faceted triangle mesh (e.g. STL), NOT an analytic parametric B-Rep.
    /// Analytic hole/fillet/chamfer/pocket recognition is blocked fail-closed (`0` features).
    FacetedMeshNotAnalyticBRep,
}

/// Complete FeatureWorks B-Rep recognition and geometry quality audit report.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct FeatureWorksReport {
    pub holes: Vec<RecognizedHole>,
    #[serde(default)]
    pub uncertain_holes: Vec<RecognizedHole>,
    pub threads: Vec<DetectedThread>,
    pub fillets: Vec<RecognizedFillet>,
    pub chamfers: Vec<RecognizedChamfer>,
    pub pockets: Vec<RecognizedPocket>,
    pub geometry_audit: GeometryAuditReport,
    #[serde(default)]
    pub recognition_status: FeatureWorksRecognitionStatus,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub recognition_diagnostic: Option<String>,
    pub summary_de: String,
}

#[inline]
fn dot3(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

#[inline]
fn sub3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

#[inline]
fn norm3(v: [f64; 3]) -> f64 {
    dot3(v, v).sqrt()
}

#[inline]
fn normalize3(v: [f64; 3]) -> [f64; 3] {
    let l = norm3(v);
    if l > 1e-12 && l.is_finite() {
        [v[0] / l, v[1] / l, v[2] / l]
    } else {
        [0.0, 1.0, 0.0]
    }
}

#[inline]
fn f32_to_f64_3(v: [f32; 3]) -> [f64; 3] {
    [v[0] as f64, v[1] as f64, v[2] as f64]
}

fn bbox_projection_range(f: &FaceInfo, origin: [f64; 3], dir: [f64; 3]) -> (f64, f64) {
    let xs = [f.bbox_min[0] as f64, f.bbox_max[0] as f64];
    let ys = [f.bbox_min[1] as f64, f.bbox_max[1] as f64];
    let zs = [f.bbox_min[2] as f64, f.bbox_max[2] as f64];
    let mut t_min = f64::INFINITY;
    let mut t_max = f64::NEG_INFINITY;
    for &x in &xs {
        for &y in &ys {
            for &z in &zs {
                let t = dot3(sub3([x, y, z], origin), dir);
                if t < t_min {
                    t_min = t;
                }
                if t > t_max {
                    t_max = t;
                }
            }
        }
    }
    if t_min.is_finite() && t_max.is_finite() {
        (t_min, t_max)
    } else {
        (0.0, 0.0)
    }
}

fn bbox_span_along(f: &FaceInfo, dir: [f64; 3]) -> f64 {
    let (lo, hi) = bbox_projection_range(f, [0.0, 0.0, 0.0], dir);
    (hi - lo).max(0.0)
}

/// Projects actual mesh vertices of `f` onto `(origin, dir)`, falling back to AABB corners
/// only when vertex triangulation is absent. Eliminates AABB corner inflation on inclined faces.
fn face_projection_range(
    mesh: &RenderMesh,
    f: &FaceInfo,
    origin: [f64; 3],
    dir: [f64; 3],
) -> (f64, f64) {
    if !mesh.positions.is_empty() && mesh.positions.len() == mesh.vert_face_ids.len() {
        let mut t_min = f64::INFINITY;
        let mut t_max = f64::NEG_INFINITY;
        let mut count = 0usize;
        for (pos, &fid) in mesh.positions.iter().zip(mesh.vert_face_ids.iter()) {
            if fid == f.id {
                let t = dot3(sub3(f32_to_f64_3(*pos), origin), dir);
                if t < t_min {
                    t_min = t;
                }
                if t > t_max {
                    t_max = t;
                }
                count += 1;
            }
        }
        if count >= 2 && t_min.is_finite() && t_max.is_finite() {
            return (t_min, t_max);
        }
    }
    bbox_projection_range(f, origin, dir)
}

fn face_span_along(mesh: &RenderMesh, f: &FaceInfo, dir: [f64; 3]) -> f64 {
    let (lo, hi) = face_projection_range(mesh, f, [0.0, 0.0, 0.0], dir);
    (hi - lo).max(0.0)
}

fn recognized_hole_from_brep(h: BrepHoleInfo) -> RecognizedHole {
    let is_through = h.classification == HoleClassification::Through;
    let label_de = match h.classification {
        HoleClassification::Through => {
            format!(
                "Durchgangsbohrung Ø{:.1} × {:.1} mm",
                h.diameter_mm, h.depth_mm
            )
        }
        HoleClassification::BlindFlat => {
            format!("Sackloch Ø{:.1} × {:.1} mm", h.diameter_mm, h.depth_mm)
        }
        HoleClassification::BlindConical => {
            format!(
                "Sackloch (konisch) Ø{:.1} × {:.1} mm",
                h.diameter_mm, h.depth_mm
            )
        }
        HoleClassification::BlindRoundedSphere => {
            format!(
                "Sackloch (Rundboden) Ø{:.1} × {:.1} mm",
                h.diameter_mm, h.depth_mm
            )
        }
        HoleClassification::BlindFilletedFlat => {
            format!(
                "Sackloch (Boden verrundet) Ø{:.1} × {:.1} mm",
                h.diameter_mm, h.depth_mm
            )
        }
        HoleClassification::Uncertain => {
            format!(
                "Unsichere Bohrung Ø{:.1} × {:.1} mm",
                h.diameter_mm, h.depth_mm
            )
        }
    };
    RecognizedHole {
        face_ids: h.wall_face_ids.clone(),
        diameter_mm: h.diameter_mm,
        depth_mm: h.depth_mm,
        axis_origin: h.axis_origin,
        axis_dir: h.axis_dir,
        is_through,
        label_de,
        classification: h.classification,
        wall_face_ids: h.wall_face_ids,
        bottom_face_ids: h.bottom_face_ids,
        all_face_ids: h.all_face_ids,
        entry_point_f64: h.entry_point,
        bottom_point_f64: h.bottom_point,
        cyl_depth_mm: h.cyl_depth_mm,
        coverage_deg: h.coverage_deg,
        solid_index: h.solid_index,
        solid_count: h.solid_count,
        remaining_wall_mm: h.remaining_wall_mm,
        editable: h.editable,
        edit_blocked_reason: h.edit_blocked_reason,
    }
}

fn sort_recognized_holes(list: &mut [RecognizedHole]) {
    list.sort_by(|a, b| {
        b.diameter_mm
            .total_cmp(&a.diameter_mm)
            .then_with(|| a.solid_index.cmp(&b.solid_index))
            .then_with(|| a.entry_point_f64[0].total_cmp(&b.entry_point_f64[0]))
            .then_with(|| a.entry_point_f64[1].total_cmp(&b.entry_point_f64[1]))
            .then_with(|| a.entry_point_f64[2].total_cmp(&b.entry_point_f64[2]))
            .then_with(|| a.wall_face_ids.cmp(&b.wall_face_ids))
    });
}

/// Detects imported faceted triangle meshes (e.g. STL converted to planar triangle B-Rep faces)
/// so analytic FeatureWorks recognition never hallucinates parametric chamfers, fillets, or holes
/// on tessellated triangles.
///
/// Strict zero-false-positive criteria for analytic B-Rep solids:
/// - Zero curved analytic surfaces (`Plane` only) AND zero circular/curved edges (`Line` only).
/// - At least `48` faces total with `>= 32` literal 3-edge triangular faces (`>= 65%` of faces).
/// - At least `24` adjacent triangle-to-triangle seams meeting at shallow dihedral angles
///   (`0.5°..=35.0°`), confirming triangulated curvature approximation rather than prismatic faces.
fn detect_faceted_triangle_mesh(
    mesh: &RenderMesh,
    face_by_id: &HashMap<u32, &FaceInfo>,
    adj_faces: &HashMap<u32, Vec<u32>>,
    face_edges: &HashMap<u32, Vec<&EdgeInfo>>,
) -> Option<String> {
    let total_faces = mesh.faces.len();
    if total_faces < 48 {
        return None;
    }
    let has_any_curved_face = mesh
        .faces
        .iter()
        .any(|f| !f.is_planar || f.surface_type != SurfaceKind::Plane);
    if has_any_curved_face {
        return None;
    }
    let has_any_curved_edge = mesh
        .edges
        .iter()
        .any(|e| e.is_circular || e.curve_type != hainbuch_kernel::CurveKind::Line);
    if has_any_curved_edge {
        return None;
    }

    let mut tri_face_ids: HashSet<u32> = HashSet::with_capacity(total_faces);
    for face in &mesh.faces {
        if face_edges.get(&face.id).map_or(0, Vec::len) == 3 {
            tri_face_ids.insert(face.id);
        }
    }
    let tri_count = tri_face_ids.len();
    let tri_ratio = (tri_count as f64) / (total_faces as f64);
    if tri_count < 32 || tri_ratio < 0.65 {
        return None;
    }

    let mut shallow_tri_seams = 0usize;
    for &fid in &tri_face_ids {
        let Some(f) = face_by_id.get(&fid) else {
            continue;
        };
        let n_a = normalize3(f32_to_f64_3(f.normal));
        if let Some(nbs) = adj_faces.get(&fid) {
            for &nb_id in nbs {
                if nb_id <= fid || !tri_face_ids.contains(&nb_id) {
                    continue;
                }
                let Some(nb) = face_by_id.get(&nb_id) else {
                    continue;
                };
                let n_b = normalize3(f32_to_f64_3(nb.normal));
                let ang = dot3(n_a, n_b).clamp(-1.0, 1.0).acos().to_degrees();
                if ang.is_finite() && (0.5..=35.0).contains(&ang) {
                    shallow_tri_seams += 1;
                }
            }
        }
    }
    if shallow_tri_seams < 24 {
        return None;
    }

    Some(format!(
        "FacetedMeshNotAnalyticBRep: Geometrie besteht aus {total_faces} rein planaren Dreiecksfacetten ({tri_count} 3-Kanten-Dreiecke = {:.1}%, {shallow_tri_seams} flache Facettenwinkel <= 35°, 0 analytische Kurven-/Zylinderflaechen) — typisches tesselliertes STL-Dreiecksnetz, kein analytischer parametrischer B-Rep.",
        tri_ratio * 100.0
    ))
}

fn faceted_mesh_blocked_report(
    geometry_audit: GeometryAuditReport,
    diagnostic: String,
) -> FeatureWorksReport {
    let validity_de = if geometry_audit.is_valid {
        "Gültig (wasserdichtes Facettennetz)"
    } else {
        "Fehler erkannt"
    };
    let summary_de = format!(
        "Feature-Erkennung blockiert (FacetedMeshNotAnalyticBRep): 0 Bohrungen, 0 Gewinde, 0 Verrundungen, 0 Fasen, 0 Taschen — Dreiecksnetz (STL) ist kein analytischer parametrischer B-Rep | Geometrie: {validity_de}"
    );
    FeatureWorksReport {
        holes: Vec::new(),
        uncertain_holes: Vec::new(),
        threads: Vec::new(),
        fillets: Vec::new(),
        chamfers: Vec::new(),
        pockets: Vec::new(),
        geometry_audit,
        recognition_status: FeatureWorksRecognitionStatus::FacetedMeshNotAnalyticBRep,
        recognition_diagnostic: Some(diagnostic),
        summary_de,
    }
}

/// Runs automatic B-Rep FeatureWorks recognition on `solid` and `mesh`, integrating
/// `threads::recognize_threads_from_mesh` and `solid.validate_geometry_report()`.
///
/// Includes a built-in geometric faceted-mesh guard so tessellated STL meshes fail closed as
/// [`FeatureWorksRecognitionStatus::FacetedMeshNotAnalyticBRep`] with `0` hallucinated features.
/// When document [`crate::GeometrySourceProvenance`] is available, prefer
/// [`recognize_brep_features_with_provenance`].
pub fn recognize_brep_features(
    solid: &BrepSolid,
    mesh: &RenderMesh,
    explicit_threads: &[DetectedThread],
) -> FeatureWorksReport {
    recognize_brep_features_with_provenance(solid, mesh, explicit_threads, None)
}

/// Alias for [`recognize_brep_features_with_provenance`] for ergonomics across CLI/MCP/Desktop callers.
pub fn recognize_features_with_provenance(
    solid: &BrepSolid,
    mesh: &RenderMesh,
    explicit_threads: &[DetectedThread],
    provenance: Option<&crate::GeometrySourceProvenance>,
) -> FeatureWorksReport {
    recognize_brep_features_with_provenance(solid, mesh, explicit_threads, provenance)
}

/// Runs automatic B-Rep FeatureWorks recognition with explicit [`crate::GeometrySourceProvenance`]
/// awareness: immediately blocks faceted meshes (`ImportedFacetedMesh` such as STL) fail-closed
/// with [`FeatureWorksRecognitionStatus::FacetedMeshNotAnalyticBRep`] and `0` recognized features,
/// and additionally applies the geometric faceted-triangle-mesh guard when provenance is omitted.
pub fn recognize_brep_features_with_provenance(
    solid: &BrepSolid,
    mesh: &RenderMesh,
    explicit_threads: &[DetectedThread],
    provenance: Option<&crate::GeometrySourceProvenance>,
) -> FeatureWorksReport {
    let geometry_audit = solid.validate_geometry_report();

    if let Some(crate::GeometrySourceProvenance::ImportedFacetedMesh {
        format,
        triangle_face_count,
        ..
    }) = provenance
    {
        return faceted_mesh_blocked_report(
            geometry_audit,
            format!(
                "FacetedMeshNotAnalyticBRep: Importiertes {} ({triangle_face_count} Dreiecksfacetten) ist ein tesselliertes Facettennetz und kein analytischer parametrischer B-Rep; analytische FeatureWorks-Erkennung blockiert.",
                format.label()
            ),
        );
    }

    let face_by_id: HashMap<u32, &FaceInfo> = mesh.faces.iter().map(|f| (f.id, f)).collect();
    let mut adj_faces: HashMap<u32, Vec<u32>> = HashMap::with_capacity(mesh.faces.len());
    let mut face_edges: HashMap<u32, Vec<&EdgeInfo>> = HashMap::with_capacity(mesh.faces.len());

    for edge in &mesh.edges {
        for &fid in &edge.face_ids {
            face_edges.entry(fid).or_default().push(edge);
        }
        if edge.face_ids.len() >= 2 {
            let a = edge.face_ids[0];
            let b = edge.face_ids[1];
            if a != b {
                let la = adj_faces.entry(a).or_default();
                if !la.contains(&b) {
                    la.push(b);
                }
                let lb = adj_faces.entry(b).or_default();
                if !lb.contains(&a) {
                    lb.push(a);
                }
            }
        }
    }

    if let Some(faceted_diag) =
        detect_faceted_triangle_mesh(mesh, &face_by_id, &adj_faces, &face_edges)
    {
        return faceted_mesh_blocked_report(geometry_audit, faceted_diag);
    }

    let threads = recognize_threads_from_mesh(mesh, explicit_threads);

    // -------------------------------------------------------------------------
    // 1. Blend Fillet Recognition (Cylindrical & Toroidal small-radius blends)
    // -------------------------------------------------------------------------
    let mut fillets: Vec<RecognizedFillet> = Vec::new();
    let mut fillet_face_ids: HashSet<u32> = HashSet::new();

    for face in &mesh.faces {
        if !face.area_mm2.is_finite() || face.area_mm2 <= 1e-4 {
            continue;
        }
        let neighbors = adj_faces.get(&face.id).map(Vec::as_slice).unwrap_or(&[]);

        match face.surface_type {
            SurfaceKind::Torus => {
                // Estimate minor radius of a toroidal fillet from circular boundary edge radii
                // or axial bounding-box span along the torus axis.
                let mut radius = if face.radius_mm.is_finite() && face.radius_mm > 0.05 {
                    face.radius_mm
                } else {
                    0.0
                };
                if radius <= 0.05 {
                    let circ_radii: Vec<f64> = face_edges
                        .get(&face.id)
                        .map(|es| {
                            es.iter()
                                .filter(|e| {
                                    e.is_circular && e.radius_mm.is_finite() && e.radius_mm > 0.05
                                })
                                .map(|e| e.radius_mm)
                                .collect()
                        })
                        .unwrap_or_default();
                    if circ_radii.len() >= 2 {
                        let r_min = circ_radii.iter().copied().fold(f64::INFINITY, f64::min);
                        let r_max = circ_radii.iter().copied().fold(f64::NEG_INFINITY, f64::max);
                        if r_max - r_min > 0.05 && r_max - r_min <= 25.0 {
                            radius = r_max - r_min;
                        }
                    }
                }
                if radius <= 0.05 {
                    let axis = normalize3(f32_to_f64_3(face.normal));
                    let span = bbox_span_along(face, axis);
                    if span > 0.05 && span <= 25.0 {
                        radius = span;
                    }
                }

                if (0.05..=25.0).contains(&radius) && neighbors.len() >= 2 {
                    fillet_face_ids.insert(face.id);
                    fillets.push(RecognizedFillet {
                        face_id: face.id,
                        radius_mm: radius,
                        is_concave: face.is_internal,
                        surface_kind: SurfaceKind::Torus,
                        centroid: face.centroid,
                        area_mm2: face.area_mm2,
                    });
                }
            }
            SurfaceKind::Cylinder
                if (0.05..=25.0).contains(&face.radius_mm) && neighbors.len() >= 2 =>
            {
                let axis = normalize3(f32_to_f64_3(face.normal));
                let height = face_span_along(mesh, face, axis);
                if height > 0.05 {
                    // A fillet blend is a partial cylindrical strip (typically ~90 deg = PI/2),
                    // NOT a full 360-degree bore or shaft.
                    let sweep_rad = face.area_mm2 / (face.radius_mm * height);
                    let has_angled_neighbors = neighbors_span_distinct_orientations(
                        neighbors,
                        &face_by_id,
                        axis,
                        f32_to_f64_3(face.centroid),
                    );
                    if sweep_rad > 0.2 && sweep_rad < 3.4 && has_angled_neighbors {
                        fillet_face_ids.insert(face.id);
                        fillets.push(RecognizedFillet {
                            face_id: face.id,
                            radius_mm: face.radius_mm,
                            is_concave: face.is_internal,
                            surface_kind: SurfaceKind::Cylinder,
                            centroid: face.centroid,
                            area_mm2: face.area_mm2,
                        });
                    }
                }
            }
            _ => {}
        }
    }

    // -------------------------------------------------------------------------
    // 2. Internal Cylindrical Hole Recognition (exact f64 OCCT B-Rep topology)
    // -------------------------------------------------------------------------
    let mut holes: Vec<RecognizedHole> = Vec::new();
    let mut uncertain_holes: Vec<RecognizedHole> = Vec::new();
    for raw_hole in solid.analyze_holes_f64() {
        if !raw_hole.wall_face_ids.is_empty()
            && raw_hole
                .wall_face_ids
                .iter()
                .all(|fid| fillet_face_ids.contains(fid))
        {
            continue;
        }
        let rec = recognized_hole_from_brep(raw_hole);
        if rec.classification == HoleClassification::Uncertain {
            uncertain_holes.push(rec);
        } else {
            holes.push(rec);
        }
    }
    sort_recognized_holes(&mut holes);
    sort_recognized_holes(&mut uncertain_holes);

    // -------------------------------------------------------------------------
    // 3. Chamfer Recognition (narrow planar bevel faces angled ~25°-65°, + conical chamfers)
    // -------------------------------------------------------------------------
    let mut chamfers: Vec<RecognizedChamfer> = Vec::new();
    let mut chamfer_face_ids: HashSet<u32> = HashSet::new();

    for face in &mesh.faces {
        if !face.area_mm2.is_finite() || face.area_mm2 <= 0.01 {
            continue;
        }
        let neighbors = adj_faces.get(&face.id).map(Vec::as_slice).unwrap_or(&[]);

        if face.is_planar {
            let n = normalize3(f32_to_f64_3(face.normal));
            let mut bevel_neighbors: Vec<(f64, f64)> = Vec::new();
            for &nb_id in neighbors {
                let Some(nb) = face_by_id.get(&nb_id) else {
                    continue;
                };
                if nb.is_planar {
                    let nn = normalize3(f32_to_f64_3(nb.normal));
                    let ang = dot3(n, nn).abs().clamp(0.0, 1.0).acos().to_degrees();
                    if (15.0..=75.0).contains(&ang) {
                        bevel_neighbors.push((nb.area_mm2, ang));
                    }
                }
            }
            if bevel_neighbors.len() >= 2 {
                let max_edge = face_edges
                    .get(&face.id)
                    .and_then(|es| {
                        es.iter()
                            .map(|e| e.length_mm)
                            .filter(|l| l.is_finite() && *l > 1e-4)
                            .fold(None, |acc: Option<f64>, v| {
                                Some(acc.map_or(v, |a| a.max(v)))
                            })
                    })
                    .unwrap_or(0.0);
                let width_mm = if max_edge > 1e-3 {
                    face.area_mm2 / max_edge
                } else {
                    face.area_mm2.sqrt()
                };
                let max_bevel_nb_area = bevel_neighbors
                    .iter()
                    .map(|(area, _)| *area)
                    .fold(0.0_f64, f64::max);
                // Primary walls of hexagonal/octagonal prisms (e.g. 60° hex heads, nuts, Allen sockets)
                // meet adjacent primary walls of equal area (`face.area_mm2 ~ max_bevel_nb_area`),
                // whereas true edge/corner bevel chamfers are strictly smaller than the parent faces
                // they truncate.
                let is_primary_prism_wall =
                    max_bevel_nb_area > 0.0 && face.area_mm2 >= 0.72 * max_bevel_nb_area;
                if (0.05..=20.0).contains(&width_mm) && !is_primary_prism_wall {
                    // Use the real bevel angle measured against the primary (largest-area) neighbor
                    // face rather than averaging complementary angles (which always collapses to 45 deg!).
                    let real_angle = bevel_neighbors
                        .iter()
                        .max_by(|a, b| a.0.total_cmp(&b.0))
                        .map(|(_, ang)| *ang)
                        .unwrap_or(45.0);
                    chamfer_face_ids.insert(face.id);
                    chamfers.push(RecognizedChamfer {
                        face_id: face.id,
                        width_mm,
                        angle_deg: real_angle,
                        centroid: face.centroid,
                        area_mm2: face.area_mm2,
                    });
                }
            }
        } else if face.surface_type == SurfaceKind::Cone && neighbors.len() >= 2 {
            // Circular-edge chamfer produces a narrow conical frustum between a cylinder and plane.
            let axis = normalize3(f32_to_f64_3(face.normal));
            let axial_span = face_span_along(mesh, face, axis);
            let plane_nb = neighbors
                .iter()
                .filter_map(|id| face_by_id.get(id))
                .find(|nb| nb.is_planar)
                .copied();
            let has_cyl_nb = neighbors
                .iter()
                .filter_map(|id| face_by_id.get(id))
                .any(|nb| nb.is_cylindrical);
            if let (Some(p_nb), true) = (plane_nb, has_cyl_nb) {
                if (0.05..=15.0).contains(&axial_span) {
                    // Compute true conical bevel angle via face-normal projection against plane normal
                    let plane_n = normalize3(f32_to_f64_3(p_nb.normal));
                    let mut ang_sum = 0.0_f64;
                    let mut ang_cnt = 0usize;
                    if !mesh.normals.is_empty() && mesh.normals.len() == mesh.vert_face_ids.len() {
                        for (vn, &fid) in mesh.normals.iter().zip(mesh.vert_face_ids.iter()) {
                            if fid == face.id {
                                let sn = normalize3(f32_to_f64_3(*vn));
                                let a = dot3(sn, plane_n).abs().clamp(0.0, 1.0).acos().to_degrees();
                                if a.is_finite() && (5.0..=85.0).contains(&a) {
                                    ang_sum += a;
                                    ang_cnt += 1;
                                }
                            }
                        }
                    }
                    let real_angle = if ang_cnt > 0 {
                        ang_sum / (ang_cnt as f64)
                    } else {
                        // Fallback from circular boundary edge radii vs axial span
                        let circ_r: Vec<f64> = face_edges
                            .get(&face.id)
                            .map(|es| {
                                es.iter()
                                    .filter(|e| {
                                        e.is_circular
                                            && e.radius_mm.is_finite()
                                            && e.radius_mm > 0.0
                                    })
                                    .map(|e| e.radius_mm)
                                    .collect()
                            })
                            .unwrap_or_default();
                        if circ_r.len() >= 2 {
                            let r_min = circ_r.iter().copied().fold(f64::INFINITY, f64::min);
                            let r_max = circ_r.iter().copied().fold(f64::NEG_INFINITY, f64::max);
                            let dr = (r_max - r_min).abs();
                            if dr > 1e-4 {
                                (axial_span / dr).atan().to_degrees()
                            } else {
                                45.0
                            }
                        } else {
                            45.0
                        }
                    };
                    chamfer_face_ids.insert(face.id);
                    chamfers.push(RecognizedChamfer {
                        face_id: face.id,
                        width_mm: axial_span,
                        angle_deg: real_angle,
                        centroid: face.centroid,
                        area_mm2: face.area_mm2,
                    });
                }
            }
        }
    }

    // -------------------------------------------------------------------------
    // 4. Recessed Planar Pocket / Slot Recognition
    // -------------------------------------------------------------------------
    let mut pockets: Vec<RecognizedPocket> = Vec::new();
    for face in &mesh.faces {
        if !face.is_planar
            || chamfer_face_ids.contains(&face.id)
            || !face.area_mm2.is_finite()
            || face.area_mm2 < 1.0
        {
            continue;
        }
        let n_floor = normalize3(f32_to_f64_3(face.normal));
        let floor_c = f32_to_f64_3(face.centroid);

        // Gather direct neighbors plus 1-hop neighbors across bottom blend fillets.
        let mut candidate_walls: Vec<u32> = Vec::new();
        let mut seen: HashSet<u32> = HashSet::new();
        seen.insert(face.id);
        if let Some(direct) = adj_faces.get(&face.id) {
            for &nb_id in direct {
                if seen.insert(nb_id) {
                    if fillet_face_ids.contains(&nb_id) {
                        if let Some(hop2) = adj_faces.get(&nb_id) {
                            for &w_id in hop2 {
                                if seen.insert(w_id) {
                                    candidate_walls.push(w_id);
                                }
                            }
                        }
                    } else {
                        candidate_walls.push(nb_id);
                    }
                }
            }
        }

        let mut rising_wall_ids: Vec<u32> = Vec::new();
        let mut planar_rising_count = 0usize;
        let mut max_rise = 0.0_f64;

        for wid in candidate_walls {
            let Some(w) = face_by_id.get(&wid) else {
                continue;
            };
            if fillet_face_ids.contains(&wid) || chamfer_face_ids.contains(&wid) {
                continue;
            }
            let is_orthogonal_wall = if w.is_planar {
                let wn = normalize3(f32_to_f64_3(w.normal));
                dot3(n_floor, wn).abs() < 0.15
            } else if w.is_cylindrical && w.is_internal {
                let wax = normalize3(f32_to_f64_3(w.normal));
                dot3(n_floor, wax).abs() > 0.90
            } else {
                false
            };

            if !is_orthogonal_wall {
                continue;
            }

            let wall_c = f32_to_f64_3(w.centroid);
            let centroid_rise = dot3(sub3(wall_c, floor_c), n_floor);
            if centroid_rise > 0.25 {
                // Project actual wall face vertices onto the floor normal so inclined pockets
                // measure exact perpendicular depth without world-AABB inflation.
                let (_w_lo, w_hi) = face_projection_range(mesh, w, floor_c, n_floor);
                if w_hi > 0.5 {
                    rising_wall_ids.push(wid);
                    if w.is_planar {
                        planar_rising_count += 1;
                    }
                    if w_hi > max_rise {
                        max_rise = w_hi;
                    }
                }
            }
        }

        // Require at least 2 orthogonal walls rising above the planar floor (pocket or keyway slot)
        if rising_wall_ids.len() >= 2 && planar_rising_count >= 2 && max_rise >= 0.5 {
            let kind_de = if rising_wall_ids.len() >= 4 {
                "Tasche"
            } else {
                "Nut/Tasche"
            };
            pockets.push(RecognizedPocket {
                floor_face_id: face.id,
                wall_face_ids: rising_wall_ids,
                depth_mm: max_rise,
                area_mm2: face.area_mm2,
                normal: face.normal,
                centroid: face.centroid,
                label_de: format!(
                    "{kind_de} (Tiefe {max_rise:.1} mm, Fläche {:.1} mm²)",
                    face.area_mm2
                ),
            });
        }
    }

    let validity_de = if geometry_audit.is_valid {
        "Gültig (wasserdicht)"
    } else {
        "Fehler erkannt"
    };
    let uncertain_suffix = if uncertain_holes.is_empty() {
        String::new()
    } else {
        format!(" ({} unsicher)", uncertain_holes.len())
    };
    let summary_de = format!(
        "Feature-Erkennung: {} Bohrung(en){}, {} Gewinde, {} Verrundung(en), {} Fase(n), {} Tasche(n)/Nut(en) | Geometrie: {}",
        holes.len(),
        uncertain_suffix,
        threads.len(),
        fillets.len(),
        chamfers.len(),
        pockets.len(),
        validity_de
    );

    FeatureWorksReport {
        holes,
        uncertain_holes,
        threads,
        fillets,
        chamfers,
        pockets,
        geometry_audit,
        recognition_status: FeatureWorksRecognitionStatus::AnalyticBRepCompleted,
        recognition_diagnostic: None,
        summary_de,
    }
}

fn neighbors_span_distinct_orientations(
    neighbors: &[u32],
    face_by_id: &HashMap<u32, &FaceInfo>,
    cyl_axis: [f64; 3],
    face_centroid: [f64; 3],
) -> bool {
    let mut dirs: Vec<[f64; 3]> = Vec::new();
    for &nid in neighbors {
        let Some(nb) = face_by_id.get(&nid) else {
            continue;
        };
        if nb.is_planar {
            let n = normalize3(f32_to_f64_3(nb.normal));
            // Exclude end-cap planes perpendicular to the cylinder axis
            if dot3(n, cyl_axis).abs() < 0.85 {
                dirs.push(n);
            }
        } else if nb.is_cylindrical {
            // Compute translation-invariant surface orientation relative to the fillet centroid /
            // neighbor cylinder axis (never relative to world origin [0, 0, 0]).
            let nb_axis = normalize3(f32_to_f64_3(nb.normal));
            if dot3(nb_axis, cyl_axis).abs() > 0.85 {
                let rel = sub3(face_centroid, f32_to_f64_3(nb.axis_origin));
                let axial = dot3(rel, nb_axis);
                let radial = [
                    rel[0] - nb_axis[0] * axial,
                    rel[1] - nb_axis[1] * axial,
                    rel[2] - nb_axis[2] * axial,
                ];
                if dot3(radial, radial).sqrt() > 1e-5 {
                    dirs.push(normalize3(radial));
                } else {
                    let delta = sub3(f32_to_f64_3(nb.centroid), face_centroid);
                    let d_ax = dot3(delta, cyl_axis);
                    let perp = [
                        delta[0] - cyl_axis[0] * d_ax,
                        delta[1] - cyl_axis[1] * d_ax,
                        delta[2] - cyl_axis[2] * d_ax,
                    ];
                    if dot3(perp, perp).sqrt() > 1e-5 {
                        dirs.push(normalize3(perp));
                    }
                }
            } else {
                dirs.push(nb_axis);
            }
        }
    }
    for i in 0..dirs.len() {
        for j in (i + 1)..dirs.len() {
            if dot3(dirs[i], dirs[j]).abs() < 0.96 {
                return true;
            }
        }
    }
    false
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{BasePlane, FeatureKind, PartDocument, PlaneRef};
    use hainbuch_sketch::Sketch2D;

    #[test]
    fn featureworks_recognizes_holes_fillets_pockets_and_valid_audit_on_sample_flange() {
        let doc = PartDocument::sample_hainbuch_flange();
        let out = doc.rebuild(0.25);
        assert!(
            !out.has_errors(),
            "sample flange errors: {:?}",
            out.diagnostics
        );
        let solid = out.solid.as_ref().expect("sample flange solid");

        let report = recognize_brep_features(solid, &out.mesh, &out.detected_threads);

        // Must report a clean watertight geometry audit
        assert!(
            report.geometry_audit.is_valid,
            "sample flange must pass geometry audit, issues={:?}",
            report.geometry_audit.issues
        );
        assert_eq!(report.geometry_audit.solid_count, 1);
        assert_eq!(report.geometry_audit.open_shell_count, 0);

        // Must recognize central Ø34 bore + 6× Ø10.5 bolt holes = 7 through-holes
        assert!(
            report.holes.len() >= 7,
            "expected >= 7 holes (central Ø34 + 6x Ø10.5), got {}: {:?}",
            report.holes.len(),
            report.holes
        );
        assert!(
            report
                .holes
                .iter()
                .any(|h| (h.diameter_mm - 34.0).abs() < 0.5 && h.is_through),
            "expected central Ø34 through-bore, got: {:?}",
            report.holes
        );
        let bolt_holes = report
            .holes
            .iter()
            .filter(|h| (h.diameter_mm - 10.5).abs() < 0.5 && h.is_through)
            .count();
        assert_eq!(
            bolt_holes, 6,
            "expected 6x Ø10.5 bolt circle holes, got {bolt_holes}"
        );

        // Must recognize the R1.0 fillets across the machined flange
        assert!(
            !report.fillets.is_empty(),
            "expected recognized R1.0 fillets on sample flange"
        );
        assert!(
            report
                .fillets
                .iter()
                .any(|f| (f.radius_mm - 1.0).abs() < 0.35),
            "expected ~R1.0 fillet radius, got: {:?}",
            report.fillets
        );

        // Must recognize the recessed Mitnehmernut keyway slot
        assert!(
            !report.pockets.is_empty(),
            "expected recognized keyway pocket/slot on sample flange"
        );
        assert!(report.summary_de.contains("Feature-Erkennung:"));
    }

    #[test]
    fn featureworks_recognizes_chamfers_blind_holes_and_milled_pocket() {
        let mut doc = PartDocument::empty("FeatureWorksChamferPocketTest");
        // Base block 80x25x60
        let mut sk_base = Sketch2D::new();
        sk_base.add_rectangle(0.0, 0.0, 80.0, 60.0, false);
        let sk_base_id = doc.push_feature(
            "SkizzeBasis",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk_base,
            },
        );
        doc.push_feature(
            "Basisblock",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_base_id,
                depth_mm: 25.0,
                symmetric: false,
                reverse: false,
            },
        );

        // Recessed rectangular pocket 30x20, 8mm deep from top face (Y=25 down to Y=17)
        let mut sk_pocket = Sketch2D::new();
        sk_pocket.add_rectangle(-15.0, 0.0, 30.0, 20.0, false);
        let sk_pocket_id = doc.push_feature(
            "SkizzeTasche",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 25.0),
                plane_feature_id: None,
                sketch: sk_pocket,
            },
        );
        doc.push_feature(
            "Tasche",
            FeatureKind::ExtrudeCut {
                sketch_id: sk_pocket_id,
                depth_mm: 8.0,
                through_all: false,
                symmetric: false,
                reverse: true,
            },
        );

        // Blind hole Ø10, depth 12mm at (+22, 0) from bottom upward
        doc.push_feature(
            "Sackloch",
            FeatureKind::HoleWizard {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                x_mm: 22.0,
                y_mm: 0.0,
                diameter_mm: 10.0,
                depth_mm: 12.0,
                through_all: false,
                counterbore_dia_mm: 0.0,
                counterbore_depth_mm: 0.0,
                thread_designation: None,
                countersink_dia_mm: 0.0,
                countersink_angle_deg: 90.0,
                modeled_thread_3d: false,
            },
        );

        // 2mm 45-degree chamfer on outer top edges
        let pre_mesh = doc.rebuild(0.3).mesh;
        let top_outer_edge = pre_mesh
            .edges
            .iter()
            .find(|e| (e.midpoint[1] - 25.0).abs() < 0.1 && e.length_mm > 50.0)
            .expect("long top edge");
        doc.push_feature(
            "Fase2mm",
            FeatureKind::Chamfer {
                edge_ids: vec![top_outer_edge.id],
                edge_signatures: Vec::new(),
                distance_mm: 2.0,
            },
        );

        let out = doc.rebuild(0.25);
        assert!(!out.has_errors(), "errors: {:?}", out.diagnostics);
        let solid = out.solid.as_ref().expect("solid");
        let rep = recognize_brep_features(solid, &out.mesh, &out.detected_threads);

        assert!(rep.geometry_audit.is_valid);
        assert!(
            rep.chamfers
                .iter()
                .any(|c| (c.angle_deg - 45.0).abs() < 5.0),
            "expected 45-deg chamfer, got: {:?}",
            rep.chamfers
        );
        assert!(
            rep.holes
                .iter()
                .any(|h| (h.diameter_mm - 10.0).abs() < 0.2 && !h.is_through),
            "expected blind Ø10 hole, got: {:?}",
            rep.holes
        );
        assert!(
            rep.pockets
                .iter()
                .any(|p| (p.depth_mm - 8.0).abs() < 0.5 && p.wall_face_ids.len() >= 4),
            "expected 4-walled 8mm pocket, got: {:?}",
            rep.pockets
        );
    }

    #[test]
    fn wave4_thin_walled_sleeve_through_bore_and_real_asymmetric_chamfer_angle() {
        // 1. Thin-walled sleeve (R_outer = 12 mm, R_inner = 10 mm, H = 30 mm):
        // Annular end faces have centroid on the bore axis and area pi*(12^2-10^2) < pi*10^2,
        // yet the bore is a THROUGH-bore, NOT a blind hole!
        let mut sleeve = PartDocument::empty("ThinSleeve");
        let mut sk = Sketch2D::new();
        sk.add_circle(0.0, 0.0, 12.0, false);
        sk.add_circle(0.0, 0.0, 10.0, false);
        let sk_id = sleeve.push_feature(
            "SkSleeve",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        sleeve.push_feature(
            "SleeveBody",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_id,
                depth_mm: 30.0,
                symmetric: false,
                reverse: false,
            },
        );
        let out_s = sleeve.rebuild(0.25);
        assert!(
            !out_s.has_errors(),
            "sleeve errors: {:?}",
            out_s.diagnostics
        );
        let rep_s = recognize_brep_features(
            out_s.solid.as_ref().unwrap(),
            &out_s.mesh,
            &out_s.detected_threads,
        );
        assert!(
            rep_s
                .holes
                .iter()
                .any(|h| (h.diameter_mm - 20.0).abs() < 0.3 && h.is_through),
            "thin-walled sleeve inner bore must be classified as THROUGH-bore, got: {:?}",
            rep_s.holes
        );

        // 2. Asymmetric chamfer (d1=2 mm, d2=4 mm -> ~26.57 deg / 63.43 deg, NOT fake 45 deg!)
        let mut blk = PartDocument::empty("AsymChamferAngle");
        let mut sk_b = Sketch2D::new();
        sk_b.add_rectangle(0.0, 0.0, 60.0, 40.0, false);
        let sk_b_id = blk.push_feature(
            "SkBlk",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk_b,
            },
        );
        blk.push_feature(
            "Blk",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_b_id,
                depth_mm: 20.0,
                symmetric: false,
                reverse: false,
            },
        );
        let pre = blk.rebuild(0.3).mesh;
        let top_edge = pre
            .edges
            .iter()
            .find(|e| (e.midpoint[1] - 20.0).abs() < 0.1 && e.length_mm > 50.0)
            .expect("top long edge");
        blk.push_feature(
            "AsymChamfer",
            FeatureKind::AsymmetricChamfer {
                edge_ids: vec![top_edge.id],
                edge_signatures: Vec::new(),
                dist1_mm: 2.0,
                dist2_mm: 4.0,
            },
        );
        let out_c = blk.rebuild(0.25);
        let rep_c = recognize_brep_features(
            out_c.solid.as_ref().unwrap(),
            &out_c.mesh,
            &out_c.detected_threads,
        );
        assert!(
            rep_c.chamfers.iter().any(|c| (c.angle_deg - 45.0).abs() > 10.0),
            "asymmetric chamfer must report real angle (~26.6 or ~63.4 deg), not averaged 45 deg: {:?}",
            rep_c.chamfers
        );
    }

    #[test]
    fn v481_fillet_recognition_is_translation_invariant() {
        let doc = PartDocument::sample_hainbuch_flange();
        let out = doc.rebuild(0.3);
        let solid_orig = out.solid.as_ref().expect("flange solid");
        let rep_orig = recognize_brep_features(solid_orig, &out.mesh, &[]);
        assert!(
            !rep_orig.fillets.is_empty(),
            "expected fillets on origin-centered flange"
        );

        let shifted = solid_orig
            .transformed([650.0, -420.0, 880.0], [0.0; 3])
            .expect("translate solid far from origin");
        let shifted_mesh = shifted.tessellate(0.3, 0.3);
        let rep_shifted = recognize_brep_features(&shifted, &shifted_mesh, &[]);
        assert_eq!(
            rep_shifted.fillets.len(),
            rep_orig.fillets.len(),
            "fillet recognition must be translation-invariant (orig={}, shifted={})",
            rep_orig.fillets.len(),
            rep_shifted.fillets.len()
        );

        // Regular 60° hexagonal prism (e.g. M10 hex head / nut s = 16 mm) must NOT have its
        // 6 equal-area primary vertical walls misclassified as bevel chamfers!
        let mut hex_doc = PartDocument::empty("HexPrismNoFakeChamfers");
        let mut sk_hex = Sketch2D::new();
        let r_circ = 16.0 / 3.0_f64.sqrt();
        sk_hex.add_polygon(0.0, 0.0, r_circ, 6, false);
        let hid = hex_doc.push_feature(
            "HexSk",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk_hex,
            },
        );
        hex_doc.push_feature(
            "HexBody",
            FeatureKind::ExtrudeBoss {
                sketch_id: hid,
                depth_mm: 8.0,
                symmetric: false,
                reverse: false,
            },
        );
        let hout = hex_doc.rebuild(0.25);
        let hsolid = hout.solid.as_ref().expect("hex prism solid");
        let hrep = recognize_brep_features(hsolid, &hout.mesh, &[]);
        assert!(
            hrep.chamfers.is_empty(),
            "60° hex prism primary side walls must not be tagged as chamfers: {:?}",
            hrep.chamfers
        );
    }
}
