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

/// Computes a full deterministic parametric + 3D B-Rep diff between `base` and `target`.
pub fn diff_part_documents(
    base: &PartDocument,
    target: &PartDocument,
    deflection_mm: f64,
) -> CadDiffReport {
    let mut feature_changes = Vec::new();
    let base_map: HashMap<FeatureId, &_> = base.features.iter().map(|f| (f.id, f)).collect();
    let target_map: HashMap<FeatureId, &_> = target.features.iter().map(|f| (f.id, f)).collect();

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
                if j_a != j_b || f.name != tf.name {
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

    // Compare global parameters / equations deterministically via BTreeMap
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
        && bounds_same;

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
}
