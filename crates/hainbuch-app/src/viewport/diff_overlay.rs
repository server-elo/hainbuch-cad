//! Visual 3D Geometric Revision Diff Overlay (`v10.0.0`):
//! Computes true OCCT boolean geometric deltas between the active PartDocument and a baseline
//! `.hcad` or `.step` revision:
//! - **Added Material** (`current \ baseline`): Emerald Green
//! - **Removed Material** (`baseline \ current`): Crimson Red
//! - **Unchanged Core** (`current AND baseline`): Neutral Light Gray

use crate::viewport::renderer::{InstanceRaw, InstancedMeshBatch};
use hainbuch_core::diff::{CadDiffReport, FeatureDiffEntry, FeatureDiffKind, ParameterDiffEntry};
use hainbuch_core::project::ProjectPackage;
use hainbuch_core::{FeatureId, PartDocument};
use hainbuch_kernel::{BrepSolid, MassProperties, RenderMesh};
use std::collections::{BTreeMap, HashMap};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::Arc;

static DIFF_TEMP_SEQ: AtomicU64 = AtomicU64::new(1);

/// Active visual 3D revision diff state displayed in the main 3D viewport + HUD banner.
#[derive(Clone)]
pub struct VisualDiffState {
    pub baseline_label: String,
    pub added_volume_mm3: f64,
    pub removed_volume_mm3: f64,
    pub unchanged_volume_mm3: f64,
    pub delta_volume_mm3: f64,
    pub delta_mass_grams: f64,
    pub part_diff_report: Option<CadDiffReport>,
    pub show_added: bool,
    pub show_removed: bool,
    pub show_unchanged: bool,
    pub added_mesh: Option<Arc<RenderMesh>>,
    pub removed_mesh: Option<Arc<RenderMesh>>,
    pub unchanged_mesh: Option<Arc<RenderMesh>>,
    pub revision: u64,
}

impl VisualDiffState {
    /// Builds the active GPU-instanced diff batches respecting the Added/Removed/Unchanged toggles.
    pub fn build_gpu_batches(&self) -> Vec<InstancedMeshBatch> {
        let mut batches = Vec::with_capacity(3);
        if self.show_unchanged {
            if let Some(ref m) = self.unchanged_mesh {
                if !m.positions.is_empty() && !m.indices.is_empty() {
                    batches.push(InstancedMeshBatch {
                        geometry_key: 0xD1FF_0001_u64,
                        local_mesh: Arc::clone(m),
                        instances: vec![InstanceRaw::identity([0.74, 0.77, 0.81], 1, 0)],
                    });
                }
            }
        }
        if self.show_added {
            if let Some(ref m) = self.added_mesh {
                if !m.positions.is_empty() && !m.indices.is_empty() {
                    batches.push(InstancedMeshBatch {
                        geometry_key: 0xD1FF_0002_u64,
                        local_mesh: Arc::clone(m),
                        instances: vec![InstanceRaw::identity([0.12, 0.78, 0.35], 2, 0)],
                    });
                }
            }
        }
        if self.show_removed {
            if let Some(ref m) = self.removed_mesh {
                if !m.positions.is_empty() && !m.indices.is_empty() {
                    batches.push(InstancedMeshBatch {
                        geometry_key: 0xD1FF_0003_u64,
                        local_mesh: Arc::clone(m),
                        instances: vec![InstanceRaw::identity([0.88, 0.16, 0.16], 3, 0)],
                    });
                }
            }
        }
        batches
    }
}

/// Computes true OCCT boolean geometric diff solids (`Added = current - baseline`,
/// `Removed = baseline - current`, `Unchanged = current AND baseline`) and tessellated GPU meshes.
pub fn compute_visual_3d_solid_diff(
    current: &BrepSolid,
    baseline: &BrepSolid,
    baseline_label: impl Into<String>,
    density_g_cm3: f64,
    part_diff_report: Option<CadDiffReport>,
    revision: u64,
) -> VisualDiffState {
    let mp_cur = current.mass_properties();
    let mp_base = baseline.mass_properties();

    let added_solid = current.cut(baseline).ok();
    let removed_solid = baseline.cut(current).ok();
    let unchanged_solid = current.intersect(baseline).ok();

    let added_vol = added_solid
        .as_ref()
        .map(|s| s.mass_properties().volume_mm3.max(0.0))
        .unwrap_or(0.0);
    let removed_vol = removed_solid
        .as_ref()
        .map(|s| s.mass_properties().volume_mm3.max(0.0))
        .unwrap_or(0.0);
    let unchanged_vol = unchanged_solid
        .as_ref()
        .map(|s| s.mass_properties().volume_mm3.max(0.0))
        .unwrap_or(0.0);

    let added_mesh = added_solid
        .filter(|s| s.mass_properties().volume_mm3 > 1e-3)
        .map(|s| Arc::new(s.tessellate(0.25, 0.3)));
    let removed_mesh = removed_solid
        .filter(|s| s.mass_properties().volume_mm3 > 1e-3)
        .map(|s| Arc::new(s.tessellate(0.25, 0.3)));
    let unchanged_mesh = unchanged_solid
        .filter(|s| s.mass_properties().volume_mm3 > 1e-3)
        .map(|s| Arc::new(s.tessellate(0.25, 0.3)));

    let delta_vol = mp_cur.volume_mm3 - mp_base.volume_mm3;
    let delta_mass_g = (delta_vol / 1000.0) * density_g_cm3;

    VisualDiffState {
        baseline_label: baseline_label.into(),
        added_volume_mm3: added_vol,
        removed_volume_mm3: removed_vol,
        unchanged_volume_mm3: unchanged_vol,
        delta_volume_mm3: delta_vol,
        delta_mass_grams: delta_mass_g,
        part_diff_report,
        show_added: true,
        show_removed: true,
        show_unchanged: true,
        added_mesh,
        removed_mesh,
        unchanged_mesh,
        revision,
    }
}

fn create_private_hcproj_diff_dir() -> Result<PathBuf, String> {
    let base = std::env::temp_dir();
    let pid = std::process::id();
    for _ in 0..64 {
        let seq = DIFF_TEMP_SEQ.fetch_add(1, Ordering::Relaxed);
        let nanos = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map(|d| d.subsec_nanos())
            .unwrap_or(0);
        let candidate = base.join(format!("hainbuch_diff_proj_{pid}_{seq}_{nanos:09}"));
        #[cfg(unix)]
        {
            use std::os::unix::fs::DirBuilderExt;
            let mut builder = std::fs::DirBuilder::new();
            builder.mode(0o700);
            match builder.create(&candidate) {
                Ok(()) => return Ok(candidate),
                Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => continue,
                Err(e) => return Err(format!("Temp-Verzeichnis-Fehler: {e}")),
            }
        }
        #[cfg(not(unix))]
        {
            match std::fs::create_dir(&candidate) {
                Ok(()) => return Ok(candidate),
                Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => continue,
                Err(e) => return Err(format!("Temp-Verzeichnis-Fehler: {e}")),
            }
        }
    }
    Err("Temp-Verzeichnis fuer .hcproj Diff konnte nicht erstellt werden".into())
}

/// Builds a semantic + physical [`CadDiffReport`] directly from already-evaluated B-Rep solids
/// and mass properties without triggering redundant OCCT rebuilds of either document.
#[allow(clippy::too_many_arguments)]
fn build_part_diff_report_no_rebuild(
    base: &PartDocument,
    mp_a: &MassProperties,
    mass_a_g: f64,
    base_clean: bool,
    target: &PartDocument,
    mp_b: &MassProperties,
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
                let j_a = format!("{:?}", f.kind);
                let j_b = format!("{:?}", tf.kind);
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

    let va = mp_a.volume_mm3;
    let vb = mp_b.volume_mm3;
    let dv = vb - va;
    let dv_pct = if va.abs() > 1e-6 {
        (dv / va) * 100.0
    } else {
        0.0
    };
    let mass_b_g = (vb / 1000.0) * target.material.density_g_cm3();
    let mass_delta = mass_b_g - mass_a_g;
    let span_a = [
        mp_a.bbox_max[0] - mp_a.bbox_min[0],
        mp_a.bbox_max[1] - mp_a.bbox_min[1],
        mp_a.bbox_max[2] - mp_a.bbox_min[2],
    ];
    let span_b = [
        mp_b.bbox_max[0] - mp_b.bbox_min[0],
        mp_b.bbox_max[1] - mp_b.bbox_min[1],
        mp_b.bbox_max[2] - mp_b.bbox_min[2],
    ];
    let bbox_delta = [
        span_b[0] - span_a[0],
        span_b[1] - span_a[1],
        span_b[2] - span_a[2],
    ];
    let face_delta = (mp_b.num_faces as i64) - (mp_a.num_faces as i64);
    let edge_delta = (mp_b.num_edges as i64) - (mp_a.num_edges as i64);
    let area_delta = mp_b.surface_area_mm2 - mp_a.surface_area_mm2;
    let material_changed = if base.material != target.material {
        Some((
            base.material.name().to_string(),
            target.material.name().to_string(),
        ))
    } else {
        None
    };
    let cog_same = (0..3).all(|k| (mp_b.center_of_mass[k] - mp_a.center_of_mass[k]).abs() < 1e-2);
    let bounds_same = (0..3).all(|k| {
        (mp_b.bbox_min[k] - mp_a.bbox_min[k]).abs() < 1e-2
            && (mp_b.bbox_max[k] - mp_a.bbox_max[k]).abs() < 1e-2
    });
    let identical_geometry = base_clean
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
        mass_before_g: mass_a_g,
        mass_after_g: mass_b_g,
        delta_mass_g: mass_delta,
        surface_area_delta_mm2: area_delta,
        face_count_delta: face_delta,
        edge_count_delta: edge_delta,
        bbox_delta_mm: bbox_delta,
        summary_de,
    }
}

/// Loads a baseline `.hcad`, `.hcpart`, `.hcproj`, `.json`, `.step`, `.iges`, or `.brep` file
/// from disk and computes both semantic feature diff and true OCCT 3D boolean geometric diff:
/// - Reuses `current_solid_opt` when provided (zero rebuild of `current_doc`).
/// - Rebuilds `baseline_doc` **only once** (`rebuild(0.28)`), reusing it for both the semantic
///   report and B-Rep boolean `Added` / `Removed` / `Unchanged` meshes.
pub fn compute_visual_3d_diff_with_solid(
    current_doc: &PartDocument,
    current_solid_opt: Option<&BrepSolid>,
    baseline_path: &Path,
    baseline_label: String,
    revision: u64,
) -> Result<VisualDiffState, String> {
    let owned_cur_out;
    let current_solid: &BrepSolid = match current_solid_opt {
        Some(s) => s,
        None => {
            owned_cur_out = current_doc.rebuild(0.28);
            owned_cur_out
                .solid
                .as_ref()
                .ok_or_else(|| "Aktives Bauteil enthaelt keinen gueltigen 3D-Koerper".to_string())?
        }
    };

    let ext = baseline_path
        .extension()
        .and_then(|e| e.to_str())
        .unwrap_or("")
        .to_ascii_lowercase();

    if matches!(ext.as_str(), "hcad" | "hcpart" | "json" | "hcproj") {
        let (base_doc, proj_extract_dir) = if ext == "hcproj" {
            let dir = create_private_hcproj_diff_dir()?;
            match ProjectPackage::open_hcproj(baseline_path, &dir) {
                Ok(pkg) => (pkg.part, Some(dir)),
                Err(e) => {
                    let _ = std::fs::remove_dir_all(&dir);
                    return Err(format!("Baseline .hcproj Ladefehler: {e}"));
                }
            }
        } else {
            let d = PartDocument::load_from_file(baseline_path)
                .map_err(|e| format!("Baseline .hcad Ladefehler: {e}"))?;
            (d, None)
        };

        let base_out = base_doc.rebuild(0.28);
        if let Some(ref dir) = proj_extract_dir {
            let _ = std::fs::remove_dir_all(dir);
        }
        let Some(ref base_solid) = base_out.solid else {
            return Err("Baseline-Dokument enthaelt keinen gueltigen 3D-Koerper".into());
        };
        let mp_cur = current_solid.mass_properties();
        let report = build_part_diff_report_no_rebuild(
            &base_doc,
            &base_out.mass_props,
            base_out.mass_grams,
            !base_out.has_errors(),
            current_doc,
            &mp_cur,
        );
        Ok(compute_visual_3d_solid_diff(
            current_solid,
            base_solid,
            baseline_label,
            current_doc.material.density_g_cm3(),
            Some(report),
            revision,
        ))
    } else if matches!(
        ext.as_str(),
        "step" | "stp" | "iges" | "igs" | "brep" | "brp"
    ) {
        let base_solid = match ext.as_str() {
            "iges" | "igs" => BrepSolid::import_iges(baseline_path),
            "brep" | "brp" => BrepSolid::import_brep(baseline_path),
            _ => BrepSolid::import_step(baseline_path),
        }
        .map_err(|e| format!("Baseline CAD-Import fehlgeschlagen: {e}"))?;
        Ok(compute_visual_3d_solid_diff(
            current_solid,
            &base_solid,
            baseline_label,
            current_doc.material.density_g_cm3(),
            None,
            revision,
        ))
    } else {
        Err(format!(
            "Nicht unterstuetztes Vergleichsformat '.{ext}' (erwartet .hcad, .hcpart, .hcproj, .step, .iges oder .brep)"
        ))
    }
}

/// Loads a baseline `.hcad`, `.hcpart`, `.hcproj`, or `.step` file from disk and runs both
/// semantic feature diff and true OCCT 3D boolean geometric diff against `current_doc` & `current_solid`.
#[allow(dead_code)]
pub fn compute_visual_3d_diff_from_path(
    current_doc: &PartDocument,
    current_solid: &BrepSolid,
    baseline_path: &Path,
    revision: u64,
) -> Result<VisualDiffState, String> {
    let label = baseline_path
        .file_name()
        .and_then(|n| n.to_str())
        .unwrap_or("Baseline")
        .to_string();
    compute_visual_3d_diff_with_solid(
        current_doc,
        Some(current_solid),
        baseline_path,
        label,
        revision,
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn visual_3d_solid_diff_classifies_added_removed_and_unchanged_volumes_accurately() {
        // Baseline: 40 x 40 x 40 mm cube (V = 64,000 mm^3)
        let baseline = BrepSolid::make_box([40.0, 40.0, 40.0], [0.0, 0.0, 0.0]).unwrap();
        // Current: shifted +10 mm in X -> 30x40x40 unchanged (48,000), 10x40x40 added (16,000), 10x40x40 removed (16,000)
        let current = BrepSolid::make_box([40.0, 40.0, 40.0], [10.0, 0.0, 0.0]).unwrap();

        let diff = compute_visual_3d_solid_diff(&current, &baseline, "Rev_A.hcad", 7.85, None, 1);
        assert!(
            (diff.unchanged_volume_mm3 - 48_000.0).abs() < 200.0,
            "Expected 48,000 mm^3 unchanged, got {:.1}",
            diff.unchanged_volume_mm3
        );
        assert!(
            (diff.added_volume_mm3 - 16_000.0).abs() < 200.0,
            "Expected 16,000 mm^3 added, got {:.1}",
            diff.added_volume_mm3
        );
        assert!(
            (diff.removed_volume_mm3 - 16_000.0).abs() < 200.0,
            "Expected 16,000 mm^3 removed, got {:.1}",
            diff.removed_volume_mm3
        );
        let batches = diff.build_gpu_batches();
        assert_eq!(
            batches.len(),
            3,
            "Expected Unchanged + Added + Removed GPU batches"
        );
    }
}
