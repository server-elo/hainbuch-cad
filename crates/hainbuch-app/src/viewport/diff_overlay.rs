//! Visual 3D Geometric Revision Diff Overlay (`v10.0.0`):
//! Computes true OCCT boolean geometric deltas between the active PartDocument and a baseline
//! `.hcad` or `.step` revision:
//! - **Added Material** (`current \ baseline`): Emerald Green
//! - **Removed Material** (`baseline \ current`): Crimson Red
//! - **Unchanged Core** (`current AND baseline`): Neutral Light Gray

use crate::viewport::renderer::{InstanceRaw, InstancedMeshBatch};
use hainbuch_core::diff::{diff_part_documents, CadDiffReport};
use hainbuch_core::PartDocument;
use hainbuch_kernel::{BrepSolid, RenderMesh};
use std::path::Path;
use std::sync::Arc;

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
        .map(|s| Arc::new(s.tessellate(0.25, 0.3)))
        .or_else(|| Some(Arc::new(current.tessellate(0.25, 0.3))));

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

/// Loads a baseline `.hcad` or `.step` file from disk and runs both semantic feature diff and
/// true OCCT 3D boolean geometric diff against the active `current_doc` & `current_solid`.
pub fn compute_visual_3d_diff_from_path(
    current_doc: &PartDocument,
    current_solid: &BrepSolid,
    baseline_path: &Path,
    revision: u64,
) -> Result<VisualDiffState, String> {
    let ext = baseline_path
        .extension()
        .and_then(|e| e.to_str())
        .unwrap_or("")
        .to_ascii_lowercase();
    let label = baseline_path
        .file_name()
        .and_then(|n| n.to_str())
        .unwrap_or("Baseline")
        .to_string();

    if ext == "hcad" || ext == "json" {
        let base_doc = PartDocument::load_from_file(baseline_path)
            .map_err(|e| format!("Baseline .hcad Ladefehler: {e}"))?;
        let base_out = base_doc.rebuild(0.25);
        let Some(ref base_solid) = base_out.solid else {
            return Err("Baseline .hcad enthaelt keinen gueltigen 3D-Koerper".into());
        };
        let report = diff_part_documents(&base_doc, current_doc, 0.25);
        Ok(compute_visual_3d_solid_diff(
            current_solid,
            base_solid,
            label,
            current_doc.material.density_g_cm3(),
            Some(report),
            revision,
        ))
    } else if matches!(ext.as_str(), "step" | "stp" | "iges" | "igs" | "brep") {
        let base_solid = match ext.as_str() {
            "iges" | "igs" => BrepSolid::import_iges(baseline_path),
            "brep" => BrepSolid::import_brep(baseline_path),
            _ => BrepSolid::import_step(baseline_path),
        }
        .map_err(|e| format!("Baseline CAD-Import fehlgeschlagen: {e}"))?;
        Ok(compute_visual_3d_solid_diff(
            current_solid,
            &base_solid,
            label,
            current_doc.material.density_g_cm3(),
            None,
            revision,
        ))
    } else {
        Err(format!(
            "Nicht unterstuetztes Vergleichsformat '.{ext}' (erwartet .hcad, .step, .iges oder .brep)"
        ))
    }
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
