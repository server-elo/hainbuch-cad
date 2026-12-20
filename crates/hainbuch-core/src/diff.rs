//! Deterministic 3D CAD Revision Diff Engine (`cad_diff_models`).
//!
//! Compares two [`PartDocument`] revisions at both the parametric feature/equation level AND
//! the rebuilt 3D OpenCASCADE B-Rep physical level (volume, mass, surface area, bounding box,
//! face/edge topology counts) for Git-friendly engineering reviews and AI-native pipelines.

use crate::{FeatureId, PartDocument};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, HashMap};

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum FeatureDiffKind {
    Added,
    Removed,
    Modified,
    SuppressionChanged { from: bool, to: bool },
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct FeatureDiffEntry {
    pub feature_id: FeatureId,
    pub name: String,
    pub feature_kind: String,
    pub change: FeatureDiffKind,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ParameterDiffEntry {
    pub name: String,
    pub before: Option<String>,
    pub after: Option<String>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CadDiffReport {
    pub base_name: String,
    pub target_name: String,
    pub identical_geometry: bool,
    pub material_changed: Option<(String, String)>,
    pub feature_changes: Vec<FeatureDiffEntry>,
    pub parameter_changes: Vec<ParameterDiffEntry>,
    pub volume_before_mm3: f64,
    pub volume_after_mm3: f64,
    pub delta_volume_mm3: f64,
    pub delta_volume_pct: f64,
    pub mass_before_g: f64,
    pub mass_after_g: f64,
    pub delta_mass_g: f64,
    pub surface_area_delta_mm2: f64,
    pub face_count_delta: i64,
    pub edge_count_delta: i64,
    pub bbox_delta_mm: [f64; 3],
    pub summary_de: String,
}

/// Computes a deterministic spatial distribution check between two rebuilt meshes so symmetric
/// geometric edits that preserve volume, surface area, bounding box, and center of mass
/// (e.g. rotating/mirroring holes inside a square block) are never misclassified as identical.
fn meshes_spatially_equivalent(
    a: &hainbuch_kernel::RenderMesh,
    b: &hainbuch_kernel::RenderMesh,
) -> bool {
    if a.faces.len() != b.faces.len() {
        return false;
    }
    // 1. Every B-Rep face in `a` must match a distinct B-Rep face in `b` by surface kind,
    //    internal flag, area, radius, centroid, and normal.
    let mut used_b = vec![false; b.faces.len()];
    for fa in &a.faces {
        let found = b.faces.iter().enumerate().position(|(idx, fb)| {
            if used_b[idx] || fa.surface_type != fb.surface_type || fa.is_internal != fb.is_internal
            {
                return false;
            }
            let area_tol = (fa.area_mm2.abs() * 1e-2).max(0.05);
            if (fa.area_mm2 - fb.area_mm2).abs() > area_tol {
                return false;
            }
            if (fa.is_cylindrical || fb.is_cylindrical)
                && (fa.radius_mm - fb.radius_mm).abs() > 0.05
            {
                return false;
            }
            let dc = ((fa.centroid[0] - fb.centroid[0]).powi(2)
                + (fa.centroid[1] - fb.centroid[1]).powi(2)
                + (fa.centroid[2] - fb.centroid[2]).powi(2))
            .sqrt();
            if dc > 0.1 {
                return false;
            }
            if fa.is_planar {
                let dn = ((fa.normal[0] - fb.normal[0]).powi(2)
                    + (fa.normal[1] - fb.normal[1]).powi(2)
                    + (fa.normal[2] - fb.normal[2]).powi(2))
                .sqrt();
                if dn > 0.05 {
                    return false;
                }
            }
            true
        });
        match found {
            Some(idx) => used_b[idx] = true,
            None => return false,
        }
    }

    // 2. Compare sampled area-weighted surface moments (2nd & 3rd order) across mesh triangles
    //    to catch freeform / B-spline / STEP face deformations with identical face counts.
    let surface_moments = |m: &hainbuch_kernel::RenderMesh| -> [f64; 9] {
        let mut acc = [0.0_f64; 9];
        let n_pos = m.positions.len();
        let tri_count = m.indices.len() / 3;
        let stride = (tri_count / 4096).max(1);
        let mut t = 0usize;
        while t < tri_count {
            let i0 = m.indices[t * 3] as usize;
            let i1 = m.indices[t * 3 + 1] as usize;
            let i2 = m.indices[t * 3 + 2] as usize;
            if i0 < n_pos && i1 < n_pos && i2 < n_pos {
                let p0 = m.positions[i0];
                let p1 = m.positions[i1];
                let p2 = m.positions[i2];
                let ux = (p1[0] - p0[0]) as f64;
                let uy = (p1[1] - p0[1]) as f64;
                let uz = (p1[2] - p0[2]) as f64;
                let vx = (p2[0] - p0[0]) as f64;
                let vy = (p2[1] - p0[1]) as f64;
                let vz = (p2[2] - p0[2]) as f64;
                let nx = uy * vz - uz * vy;
                let ny = uz * vx - ux * vz;
                let nz = ux * vy - uy * vx;
                let area = 0.5 * (nx * nx + ny * ny + nz * nz).sqrt() * (stride as f64);
                let cx = ((p0[0] as f64) + (p1[0] as f64) + (p2[0] as f64)) / 3.0;
                let cy = ((p0[1] as f64) + (p1[1] as f64) + (p2[1] as f64)) / 3.0;
                let cz = ((p0[2] as f64) + (p1[2] as f64) + (p2[2] as f64)) / 3.0;
                acc[0] += area * cx * cx;
                acc[1] += area * cy * cy;
                acc[2] += area * cz * cz;
                acc[3] += area * cx * cy;
                acc[4] += area * cx * cz;
                acc[5] += area * cy * cz;
                acc[6] += area * cx * cx * cy;
                acc[7] += area * cy * cy * cz;
                acc[8] += area * cz * cz * cx;
            }
            t += stride;
        }
        acc
    };
    let ma = surface_moments(a);
    let mb = surface_moments(b);
    for k in 0..9 {
        let scale = ma[k].abs().max(mb[k].abs()).max(1.0);
        if (ma[k] - mb[k]).abs() > scale * 2e-2 {
            return false;
        }
    }
    true
}

/// Computes a full deterministic parametric + 3D B-Rep diff between `base` and `target`.
pub fn diff_part_documents(
    base: &PartDocument,
    target: &PartDocument,
    deflection_mm: f64,
) -> CadDiffReport {
    let mut feature_changes = Vec::new();
    let base_map: HashMap<FeatureId, &_> = base.features.iter().map(|f| (f.id, f)).collect();
    let target_map: HashMap<FeatureId, &_> = target.features.iter().map(|f| (f.id, f)).collect();
    let base_shared_order: Vec<FeatureId> = base
        .features
        .iter()
        .filter(|f| target_map.contains_key(&f.id))
        .map(|f| f.id)
        .collect();
    let target_shared_order: Vec<FeatureId> = target
        .features
        .iter()
        .filter(|f| base_map.contains_key(&f.id))
        .map(|f| f.id)
        .collect();
    let base_shared_pos: HashMap<FeatureId, usize> = base_shared_order
        .iter()
        .enumerate()
        .map(|(idx, &id)| (id, idx))
        .collect();
    let target_shared_pos: HashMap<FeatureId, usize> = target_shared_order
        .iter()
        .enumerate()
        .map(|(idx, &id)| (id, idx))
        .collect();
    let base_active_limit = base
        .rollback_count
        .unwrap_or(base.features.len())
        .min(base.features.len());
    let target_active_limit = target
        .rollback_count
        .unwrap_or(target.features.len())
        .min(target.features.len());
    let base_rolled_back: std::collections::HashSet<FeatureId> = base.features[base_active_limit..]
        .iter()
        .map(|f| f.id)
        .collect();
    let target_rolled_back: std::collections::HashSet<FeatureId> = target.features
        [target_active_limit..]
        .iter()
        .map(|f| f.id)
        .collect();

    for f in &base.features {
        match target_map.get(&f.id) {
            None => feature_changes.push(FeatureDiffEntry {
                feature_id: f.id,
                name: f.name.clone(),
                feature_kind: f.kind.kind_label().to_string(),
                change: FeatureDiffKind::Removed,
            }),
            Some(tf) => {
                if f.suppressed != tf.suppressed {
                    feature_changes.push(FeatureDiffEntry {
                        feature_id: f.id,
                        name: tf.name.clone(),
                        feature_kind: tf.kind.kind_label().to_string(),
                        change: FeatureDiffKind::SuppressionChanged {
                            from: f.suppressed,
                            to: tf.suppressed,
                        },
                    });
                }
                let j_a = serde_json::to_string(&f.kind).unwrap_or_default();
                let j_b = serde_json::to_string(&tf.kind).unwrap_or_default();
                let reordered = base_shared_pos.get(&f.id) != target_shared_pos.get(&f.id);
                let rollback_state_changed =
                    base_rolled_back.contains(&f.id) != target_rolled_back.contains(&f.id);
                if j_a != j_b || f.name != tf.name || reordered || rollback_state_changed {
                    feature_changes.push(FeatureDiffEntry {
                        feature_id: f.id,
                        name: tf.name.clone(),
                        feature_kind: tf.kind.kind_label().to_string(),
                        change: FeatureDiffKind::Modified,
                    });
                }
            }
        }
    }
    for tf in &target.features {
        if !base_map.contains_key(&tf.id) {
            feature_changes.push(FeatureDiffEntry {
                feature_id: tf.id,
                name: tf.name.clone(),
                feature_kind: tf.kind.kind_label().to_string(),
                change: FeatureDiffKind::Added,
            });
        }
    }

    // Compare global parameters, parameter_bindings, and rollback_count deterministically via BTreeMap
    let mut parameter_changes = Vec::new();
    let p_base: BTreeMap<&str, &str> = base
        .parameters
        .iter()
        .map(|p| (p.name.as_str(), p.expr.as_str()))
        .collect();
    let p_target: BTreeMap<&str, &str> = target
        .parameters
        .iter()
        .map(|p| (p.name.as_str(), p.expr.as_str()))
        .collect();
    for (&k, &v) in &p_base {
        match p_target.get(k) {
            None => parameter_changes.push(ParameterDiffEntry {
                name: k.to_string(),
                before: Some(v.to_string()),
                after: None,
            }),
            Some(&tv) if tv != v => parameter_changes.push(ParameterDiffEntry {
                name: k.to_string(),
                before: Some(v.to_string()),
                after: Some(tv.to_string()),
            }),
            _ => {}
        }
    }
    for (&k, &v) in &p_target {
        if !p_base.contains_key(k) {
            parameter_changes.push(ParameterDiffEntry {
                name: k.to_string(),
                before: None,
                after: Some(v.to_string()),
            });
        }
    }

    let b_base: BTreeMap<String, &str> = base
        .parameter_bindings
        .iter()
        .map(|b| {
            (
                format!("binding:{}:{}", b.feature_id, b.field),
                b.expr.as_str(),
            )
        })
        .collect();
    let b_target: BTreeMap<String, &str> = target
        .parameter_bindings
        .iter()
        .map(|b| {
            (
                format!("binding:{}:{}", b.feature_id, b.field),
                b.expr.as_str(),
            )
        })
        .collect();
    for (k, &v) in &b_base {
        match b_target.get(k) {
            None => parameter_changes.push(ParameterDiffEntry {
                name: k.clone(),
                before: Some(v.to_string()),
                after: None,
            }),
            Some(&tv) if tv != v => parameter_changes.push(ParameterDiffEntry {
                name: k.clone(),
                before: Some(v.to_string()),
                after: Some(tv.to_string()),
            }),
            _ => {}
        }
    }
    for (k, &v) in &b_target {
        if !b_base.contains_key(k) {
            parameter_changes.push(ParameterDiffEntry {
                name: k.clone(),
                before: None,
                after: Some(v.to_string()),
            });
        }
    }

    if base.rollback_count != target.rollback_count {
        parameter_changes.push(ParameterDiffEntry {
            name: "$rollback_count".to_string(),
            before: base.rollback_count.map(|c| c.to_string()),
            after: target.rollback_count.map(|c| c.to_string()),
        });
    }

    let out_a = base.rebuild(deflection_mm);
    let out_b = target.rebuild(deflection_mm);

    let va = out_a.mass_props.volume_mm3;
    let vb = out_b.mass_props.volume_mm3;
    let dv = vb - va;
    let dv_pct = if va.abs() > 1e-6 {
        (dv / va) * 100.0
    } else {
        0.0
    };
    let span_a = [
        out_a.mass_props.bbox_max[0] - out_a.mass_props.bbox_min[0],
        out_a.mass_props.bbox_max[1] - out_a.mass_props.bbox_min[1],
        out_a.mass_props.bbox_max[2] - out_a.mass_props.bbox_min[2],
    ];
    let span_b = [
        out_b.mass_props.bbox_max[0] - out_b.mass_props.bbox_min[0],
        out_b.mass_props.bbox_max[1] - out_b.mass_props.bbox_min[1],
        out_b.mass_props.bbox_max[2] - out_b.mass_props.bbox_min[2],
    ];
    let bbox_delta = [
        span_b[0] - span_a[0],
        span_b[1] - span_a[1],
        span_b[2] - span_a[2],
    ];
    let face_delta = (out_b.mass_props.num_faces as i64) - (out_a.mass_props.num_faces as i64);
    let edge_delta = (out_b.mass_props.num_edges as i64) - (out_a.mass_props.num_edges as i64);
    let area_delta = out_b.mass_props.surface_area_mm2 - out_a.mass_props.surface_area_mm2;
    let mass_delta = out_b.mass_grams - out_a.mass_grams;
    let material_changed = if base.material != target.material {
        Some((
            base.material.name().to_string(),
            target.material.name().to_string(),
        ))
    } else {
        None
    };

    let cog_same = (0..3).all(|k| {
        (out_b.mass_props.center_of_mass[k] - out_a.mass_props.center_of_mass[k]).abs() < 1e-2
    });
    let bounds_same = (0..3).all(|k| {
        (out_b.mass_props.bbox_min[k] - out_a.mass_props.bbox_min[k]).abs() < 1e-2
            && (out_b.mass_props.bbox_max[k] - out_a.mass_props.bbox_max[k]).abs() < 1e-2
    });
    let both_built_clean = out_a.solid.is_some()
        && out_b.solid.is_some()
        && !out_a.has_errors()
        && !out_b.has_errors();
    let identical_geometry = both_built_clean
        && dv.abs() < 1e-3
        && area_delta.abs() < 1e-2
        && face_delta == 0
        && edge_delta == 0
        && bbox_delta.iter().all(|d| d.abs() < 1e-3)
        && cog_same
        && bounds_same
        && meshes_spatially_equivalent(&out_a.mesh, &out_b.mesh);

    let summary_de = format!(
        "3D-Diff '{}' -> '{}': {} Feature-Aenderung(en), {} Parameter-Aenderung(en), Volumen {:+.2} mm^3 ({:+.2}%), Masse {:+.2} g, Flaechen {:+}, Kanten {:+}",
        base.name,
        target.name,
        feature_changes.len(),
        parameter_changes.len(),
        dv,
        dv_pct,
        mass_delta,
        face_delta,
        edge_delta
    );

    CadDiffReport {
        base_name: base.name.clone(),
        target_name: target.name.clone(),
        identical_geometry,
        material_changed,
        feature_changes,
        parameter_changes,
        volume_before_mm3: va,
        volume_after_mm3: vb,
        delta_volume_mm3: dv,
        delta_volume_pct: dv_pct,
        mass_before_g: out_a.mass_grams,
        mass_after_g: out_b.mass_grams,
        delta_mass_g: mass_delta,
        surface_area_delta_mm2: area_delta,
        face_count_delta: face_delta,
        edge_count_delta: edge_delta,
        bbox_delta_mm: bbox_delta,
        summary_de,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{FeatureKind, MaterialKind};

    #[test]
    fn cad_diff_detects_extrude_depth_and_material_change() {
        let base = PartDocument::sample_hainbuch_flange();
        let mut rev_b = base.clone();
        rev_b.name = "Spannflansch_RevB".into();
        rev_b.material = MaterialKind::Aluminum6061;
        rev_b.set_parameter("Flansch_H", "24", "mm", "Erhoehte Flanschhoehe");
        for f in &mut rev_b.features {
            if let FeatureKind::ExtrudeBoss { depth_mm, .. } = &mut f.kind {
                *depth_mm = 24.0;
                break;
            }
        }
        let report = diff_part_documents(&base, &rev_b, 0.4);
        assert!(!report.identical_geometry);
        assert!(report.material_changed.is_some());
        assert!(!report.parameter_changes.is_empty());
        assert!(report.delta_volume_mm3 > 100.0);
        assert!(report
            .feature_changes
            .iter()
            .any(|c| c.change == FeatureDiffKind::Modified));
    }

    #[test]
    fn cad_diff_detects_rollback_binding_feature_order_and_symmetric_hole_relocation() {
        use crate::{BasePlane, PlaneRef};
        use hainbuch_sketch::Sketch2D;

        let base = PartDocument::sample_hainbuch_flange();

        // 1. Rollback bar movement
        let mut rolled = base.clone();
        rolled.rollback_count = Some(2);
        let r_rep = diff_part_documents(&base, &rolled, 0.4);
        assert!(!r_rep.identical_geometry);
        assert!(r_rep
            .parameter_changes
            .iter()
            .any(|p| p.name == "$rollback_count"));

        // 2. Parameter binding expression change
        let mut rebound = base.clone();
        rebound.parameter_bindings[0].expr = "Flansch_D * 0.6".into();
        let b_rep = diff_part_documents(&base, &rebound, 0.4);
        assert!(!b_rep.identical_geometry);
        assert!(b_rep.parameter_bindings_changed_or_params_check_helper());

        // 3. Symmetric hole relocation with IDENTICAL volume, area, face/edge count, CoG, and AABB
        let make_sym_plate = |diag_sign: f64| -> PartDocument {
            let mut doc = PartDocument::empty("SymPlate");
            let mut sk = Sketch2D::new();
            sk.add_rectangle(0.0, 0.0, 40.0, 40.0, false);
            let sid = doc.push_feature(
                "Sk",
                FeatureKind::Sketch {
                    plane: PlaneRef::new(BasePlane::Top, 0.0),
                    plane_feature_id: None,
                    sketch: sk,
                },
            );
            doc.push_feature(
                "Plate",
                FeatureKind::ExtrudeBoss {
                    sketch_id: sid,
                    depth_mm: 10.0,
                    symmetric: false,
                    reverse: false,
                },
            );
            for s in [-1.0_f64, 1.0_f64] {
                doc.push_feature(
                    "Hole",
                    FeatureKind::HoleWizard {
                        plane: PlaneRef::new(BasePlane::Top, 10.0),
                        x_mm: 10.0 * s,
                        y_mm: 10.0 * s * diag_sign,
                        diameter_mm: 6.0,
                        depth_mm: 10.0,
                        through_all: true,
                        counterbore_dia_mm: 0.0,
                        counterbore_depth_mm: 0.0,
                        thread_designation: None,
                        countersink_dia_mm: 0.0,
                        countersink_angle_deg: 90.0,
                        modeled_thread_3d: false,
                    },
                );
            }
            doc
        };
        let plate_a = make_sym_plate(1.0);
        let plate_b = make_sym_plate(-1.0);
        let sym_rep = diff_part_documents(&plate_a, &plate_b, 0.3);
        assert!(sym_rep.delta_volume_mm3.abs() < 1e-3);
        assert!(
            !sym_rep.identical_geometry,
            "Relocating symmetric holes (+10,+10)/(-10,-10) -> (+10,-10)/(-10,+10) must NOT report identical_geometry!"
        );
    }

    impl CadDiffReport {
        fn parameter_bindings_changed_or_params_check_helper(&self) -> bool {
            self.parameter_changes
                .iter()
                .any(|p| p.name.starts_with("binding:"))
        }
    }
}
