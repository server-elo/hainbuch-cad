//! Security & DoS-Protection Layer for `hainbuch-web`:
//! - Strict external CAD file path sandboxing (only session-imported temp files or already-authorized paths)
//! - Deterministic payload size/complexity caps for 2D/3D sketches, patterns, sheet metal, parts, and assemblies.

use crate::{PrivateTempDir, ServerState};
use hainbuch_core::assembly::{AssemblyDocument, ComponentSource};
use hainbuch_core::{FeatureKind, PartDocument};
use hainbuch_sketch::Sketch2D;
use std::collections::HashSet;
use std::path::{Path, PathBuf};

pub(crate) fn collect_part_external_paths(doc: &PartDocument, out: &mut HashSet<PathBuf>) {
    for feat in &doc.features {
        if let FeatureKind::ImportedStep { path } = &feat.kind {
            out.insert(path.clone());
        }
    }
}

pub(crate) fn collect_assembly_external_paths(asm: &AssemblyDocument, out: &mut HashSet<PathBuf>) {
    for comp in &asm.components {
        match &comp.source {
            ComponentSource::StepFile { path } => {
                out.insert(path.clone());
            }
            ComponentSource::EmbeddedPart(part) => {
                collect_part_external_paths(part, out);
            }
            ComponentSource::SubAssembly(sub) => {
                collect_assembly_external_paths(sub, out);
            }
        }
    }
}

pub(crate) fn is_external_cad_path_allowed(
    candidate: &Path,
    existing_allowed: &HashSet<PathBuf>,
    import_temp_dirs: &[PrivateTempDir],
) -> bool {
    if existing_allowed.contains(candidate) {
        return true;
    }
    if candidate.as_os_str().is_empty() {
        return false;
    }
    let Ok(canon_candidate) = std::fs::canonicalize(candidate) else {
        return false;
    };
    if !canon_candidate.is_file() {
        return false;
    }
    import_temp_dirs.iter().any(|dir| {
        std::fs::canonicalize(dir.path()).is_ok_and(|canon_dir| {
            canon_candidate.starts_with(&canon_dir) && canon_candidate != canon_dir
        })
    })
}

pub(crate) fn validate_sketch2d_dos_caps(sketch: &Sketch2D) -> Result<(), String> {
    if sketch.entities.len() > 512 {
        return Err("Sketch exceeds maximum entity count (512)".into());
    }
    if sketch.constraints.len() > 1024 {
        return Err("Sketch exceeds maximum constraint count (1024)".into());
    }
    for ent in &sketch.entities {
        if let hainbuch_sketch::SketchEntity::Spline { control_points, .. } = ent {
            if control_points.len() > 512 {
                return Err("Spline exceeds maximum control point limit (512)".into());
            }
        }
    }
    Ok(())
}

pub(crate) fn validate_part_dos_caps(doc: &PartDocument) -> Result<(), String> {
    if doc.features.len() > 256 {
        return Err("PartDocument exceeds maximum allowed feature count (256)".into());
    }
    for feat in &doc.features {
        match &feat.kind {
            FeatureKind::Sketch { sketch, .. } | FeatureKind::SketchOnFace { sketch, .. } => {
                validate_sketch2d_dos_caps(sketch)?;
            }
            FeatureKind::Sketch3D { sketch } => {
                if sketch.entities.len() > 256 {
                    return Err("Sketch3D exceeds maximum entity count (256)".into());
                }
                for ent in &sketch.entities {
                    if let hainbuch_sketch::Sketch3DEntity::Spline3D { points, .. } = ent {
                        if points.len() > 512 {
                            return Err(
                                "Sketch3D Spline3D exceeds maximum point limit (512)".into()
                            );
                        }
                    }
                }
            }
            FeatureKind::SweepProfile { spine_points, .. }
            | FeatureKind::SweepPipe { spine_points, .. }
                if spine_points.len() > 512 =>
            {
                return Err("Sweep spine exceeds maximum point limit (512)".into());
            }
            FeatureKind::LinearPattern {
                count_x, count_z, ..
            } if *count_x > 64 || *count_z > 64 || (*count_x as u64) * (*count_z as u64) > 256 => {
                return Err(
                    "LinearPattern exceeds maximum instance limit (64 per axis, 256 total)".into(),
                );
            }
            FeatureKind::CircularBodyPattern { count, .. }
            | FeatureKind::CircularHolePattern { count, .. }
                if *count > 128 =>
            {
                return Err("Circular pattern exceeds maximum count (128)".into());
            }
            FeatureKind::SheetMetal { part } => {
                if part.holes.len() > 512 {
                    return Err("SheetMetal exceeds maximum hole count (512)".into());
                }
                if part.flanges.len() > 64 {
                    return Err("SheetMetal exceeds maximum flange count (64)".into());
                }
            }
            FeatureKind::FillPatch { boundary_3d, .. } if boundary_3d.len() > 512 => {
                return Err("FillPatch exceeds maximum boundary point limit (512)".into());
            }
            _ => {}
        }
    }
    Ok(())
}

pub(crate) fn validate_assembly_dos_caps(asm: &AssemblyDocument) -> Result<(), String> {
    if asm.components.len() > 128 {
        return Err("Assembly exceeds maximum component count (128)".into());
    }
    if asm.mates.len() > 256 {
        return Err("Assembly exceeds maximum mate count (256)".into());
    }
    for c in &asm.components {
        match &c.source {
            ComponentSource::EmbeddedPart(doc) => validate_part_dos_caps(doc)?,
            ComponentSource::SubAssembly(sub) => validate_assembly_dos_caps(sub)?,
            _ => {}
        }
    }
    Ok(())
}

pub(crate) fn validate_part_external_paths(
    doc: &PartDocument,
    st: &ServerState,
) -> Result<(), PathBuf> {
    let mut existing = HashSet::new();
    collect_part_external_paths(&st.doc, &mut existing);
    for feat in &doc.features {
        if let FeatureKind::ImportedStep { path } = &feat.kind {
            if !is_external_cad_path_allowed(path, &existing, &st.import_temp_dirs) {
                return Err(path.clone());
            }
        }
    }
    Ok(())
}

pub(crate) fn validate_assembly_external_paths(
    asm: &AssemblyDocument,
    st: &ServerState,
) -> Result<(), PathBuf> {
    let mut existing = HashSet::new();
    collect_assembly_external_paths(&st.assembly, &mut existing);
    collect_part_external_paths(&st.doc, &mut existing);

    fn check_asm(
        asm: &AssemblyDocument,
        existing: &HashSet<PathBuf>,
        temp_dirs: &[PrivateTempDir],
    ) -> Result<(), PathBuf> {
        for comp in &asm.components {
            match &comp.source {
                ComponentSource::StepFile { path } => {
                    if !is_external_cad_path_allowed(path, existing, temp_dirs) {
                        return Err(path.clone());
                    }
                }
                ComponentSource::EmbeddedPart(part) => {
                    for feat in &part.features {
                        if let FeatureKind::ImportedStep { path } = &feat.kind {
                            if !is_external_cad_path_allowed(path, existing, temp_dirs) {
                                return Err(path.clone());
                            }
                        }
                    }
                }
                ComponentSource::SubAssembly(sub) => {
                    check_asm(sub, existing, temp_dirs)?;
                }
            }
        }
        Ok(())
    }

    check_asm(asm, &existing, &st.import_temp_dirs)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dos_caps_reject_excessive_patterns_and_sketches() {
        let mut sk = Sketch2D::new();
        for i in 0..513 {
            sk.add_point(i as f64, 0.0, false);
        }
        assert!(validate_sketch2d_dos_caps(&sk).is_err());

        let mut doc = PartDocument::empty("OversizedPattern");
        doc.push_feature(
            "HugePattern",
            FeatureKind::LinearPattern {
                count_x: 32,
                spacing_x_mm: 10.0,
                count_z: 32, // 1024 > 256 limit
                spacing_z_mm: 10.0,
            },
        );
        assert!(validate_part_dos_caps(&doc).is_err());
    }
}
