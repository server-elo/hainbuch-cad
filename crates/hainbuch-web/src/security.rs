//! Security & DoS-Protection Layer for `hainbuch-web`:
//! - Strict external CAD file path sandboxing (canonicalized symlink-escape protection + max file size)
//! - Deterministic per-document AND cumulative global assembly resource budgets
//! - Recursive sub-assembly depth limit to defeat nesting bombs.

use crate::{PrivateTempDir, ServerState};
use hainbuch_core::assembly::{AssemblyDocument, AssemblyPattern, ComponentSource};
use hainbuch_core::drawing::DrawingDocument;
use hainbuch_core::{FeatureKind, PartDocument};
use hainbuch_sketch::Sketch2D;
use std::collections::HashSet;
use std::path::{Path, PathBuf};

/// Maximum permitted recursive `SubAssembly` nesting depth.
pub(crate) const MAX_ASSEMBLY_NESTING_DEPTH: usize = 8;
/// Maximum permitted size of an external CAD file referenced via session imports (64 MiB).
pub(crate) const MAX_IMPORTED_FILE_BYTES: u64 = 64 * 1024 * 1024;
/// Cumulative global budgets across an entire assembly tree (all embedded parts & sub-assemblies).
pub(crate) const MAX_GLOBAL_ASSEMBLY_COMPONENTS: usize = 128;
pub(crate) const MAX_GLOBAL_ASSEMBLY_MATES: usize = 256;
pub(crate) const MAX_GLOBAL_ASSEMBLY_FEATURES: usize = 1024;
pub(crate) const MAX_GLOBAL_ASSEMBLY_SKETCH_ENTITIES: usize = 4096;
pub(crate) const MAX_GLOBAL_ASSEMBLY_PATTERN_INSTANCES: usize = 1024;

/// Maximum permitted custom HLR/section/detail/broken views and sheets per `DrawingDocument`.
pub(crate) const MAX_DRAWING_AUX_VIEWS: usize = 16;
pub(crate) const MAX_DRAWING_OFFSET_SECTIONS: usize = 16;
pub(crate) const MAX_DRAWING_DETAIL_VIEWS: usize = 16;
pub(crate) const MAX_DRAWING_BROKEN_VIEWS: usize = 16;
pub(crate) const MAX_DRAWING_SHEETS: usize = 16;
pub(crate) const MAX_DRAWING_MANUAL_DIMENSIONS: usize = 512;
pub(crate) const MAX_DRAWING_SECTION_STEPS: usize = 32;

#[derive(Default)]
struct GlobalResourceUsage {
    components: usize,
    mates: usize,
    features: usize,
    sketch_entities: usize,
    pattern_instances: usize,
}

pub(crate) fn collect_part_external_paths(doc: &PartDocument, out: &mut HashSet<PathBuf>) {
    for feat in &doc.features {
        if let FeatureKind::ImportedStep { path } = &feat.kind {
            out.insert(path.clone());
        }
    }
}

pub(crate) fn collect_assembly_external_paths(asm: &AssemblyDocument, out: &mut HashSet<PathBuf>) {
    fn walk(asm: &AssemblyDocument, depth: usize, out: &mut HashSet<PathBuf>) {
        if depth > MAX_ASSEMBLY_NESTING_DEPTH {
            return;
        }
        for comp in &asm.components {
            match &comp.source {
                ComponentSource::StepFile { path } => {
                    out.insert(path.clone());
                }
                ComponentSource::EmbeddedPart(part) => {
                    collect_part_external_paths(part, out);
                }
                ComponentSource::SubAssembly(sub) => {
                    walk(sub, depth + 1, out);
                }
            }
        }
    }
    walk(asm, 0, out);
}

pub(crate) fn is_external_cad_path_allowed(
    candidate: &Path,
    existing_allowed: &HashSet<PathBuf>,
    import_temp_dirs: &[PrivateTempDir],
) -> bool {
    if candidate.as_os_str().is_empty() {
        return false;
    }
    if existing_allowed.contains(candidate) {
        return true;
    }
    // Canonicalize resolves all `..` segments and symlinks so symlink escapes outside
    // `import_temp_dirs` are always rejected.
    let Ok(canon_candidate) = std::fs::canonicalize(candidate) else {
        return false;
    };
    let Ok(meta) = std::fs::metadata(&canon_candidate) else {
        return false;
    };
    if !meta.is_file() || meta.len() > MAX_IMPORTED_FILE_BYTES {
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

fn validate_part_dos_caps_with_budget(
    doc: &PartDocument,
    budget: Option<&mut GlobalResourceUsage>,
) -> Result<(), String> {
    if doc.features.len() > 256 {
        return Err("PartDocument exceeds maximum allowed feature count (256)".into());
    }
    let mut part_sketch_entities = 0usize;
    let mut part_pattern_instances = 0usize;
    let mut chained_pattern_product = 1usize;

    for feat in &doc.features {
        match &feat.kind {
            FeatureKind::Sketch { sketch, .. } | FeatureKind::SketchOnFace { sketch, .. } => {
                validate_sketch2d_dos_caps(sketch)?;
                part_sketch_entities = part_sketch_entities.saturating_add(sketch.entities.len());
            }
            FeatureKind::Sketch3D { sketch } => {
                if sketch.entities.len() > 256 {
                    return Err("Sketch3D exceeds maximum entity count (256)".into());
                }
                part_sketch_entities = part_sketch_entities.saturating_add(sketch.entities.len());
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
            } => {
                let total = (*count_x as u64).saturating_mul(*count_z as u64);
                if *count_x > 64 || *count_z > 64 || total > 256 {
                    return Err(
                        "LinearPattern exceeds maximum instance limit (64 per axis, 256 total)"
                            .into(),
                    );
                }
                part_pattern_instances = part_pattern_instances.saturating_add(total as usize);
                if !feat.suppressed && total > 1 {
                    chained_pattern_product =
                        chained_pattern_product.saturating_mul(total as usize);
                }
            }
            FeatureKind::CircularBodyPattern { count, .. } => {
                if *count > 128 {
                    return Err("Circular pattern exceeds maximum count (128)".into());
                }
                part_pattern_instances = part_pattern_instances.saturating_add(*count as usize);
                if !feat.suppressed && *count > 1 {
                    chained_pattern_product =
                        chained_pattern_product.saturating_mul(*count as usize);
                }
            }
            FeatureKind::CircularHolePattern { count, .. } => {
                if *count > 128 {
                    return Err("Circular pattern exceeds maximum count (128)".into());
                }
                part_pattern_instances = part_pattern_instances.saturating_add(*count as usize);
            }
            FeatureKind::MirrorBody { .. } => {
                part_pattern_instances = part_pattern_instances.saturating_add(2);
                if !feat.suppressed {
                    chained_pattern_product = chained_pattern_product.saturating_mul(2);
                }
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
            FeatureKind::RuledSurface {
                loop_a_3d,
                loop_b_3d,
                ..
            } if loop_a_3d.len() > 512 || loop_b_3d.len() > 512 => {
                return Err("RuledSurface exceeds maximum loop point limit (512)".into());
            }
            FeatureKind::BoundaryPatchG2 {
                boundary_3d,
                interior_guides_3d,
                ..
            } if boundary_3d.len() > 512 || interior_guides_3d.len() > 256 => {
                return Err("BoundaryPatchG2 exceeds maximum point limit (512/256)".into());
            }
            FeatureKind::WeldmentFrame { spec } if spec.members.len() > 256 => {
                return Err("WeldmentFrame exceeds maximum member limit (256)".into());
            }
            FeatureKind::GuideLoft {
                start_loop_3d,
                end_loop_3d,
                guide_curve_3d,
                num_sections,
                ..
            } if start_loop_3d.len() > 256
                || end_loop_3d.len() > 256
                || guide_curve_3d.len() > 256
                || *num_sections > 24 =>
            {
                return Err("GuideLoft exceeds maximum profile/section limit".into());
            }
            FeatureKind::CurveDrivenPattern {
                curve_3d, count, ..
            } => {
                if curve_3d.len() > 256 || *count > 64 {
                    return Err("CurveDrivenPattern exceeds maximum point/count limit".into());
                }
                part_pattern_instances = part_pattern_instances.saturating_add(*count as usize);
                if !feat.suppressed && *count > 1 {
                    chained_pattern_product =
                        chained_pattern_product.saturating_mul(*count as usize);
                }
            }
            FeatureKind::PipeRouting { spec } if spec.waypoints_mm.len() > 128 => {
                return Err("PipeRouting exceeds maximum waypoint limit (128)".into());
            }
            _ => {}
        }
    }

    if part_pattern_instances > MAX_GLOBAL_ASSEMBLY_PATTERN_INSTANCES
        || chained_pattern_product > MAX_GLOBAL_ASSEMBLY_PATTERN_INSTANCES
    {
        return Err(format!(
            "PartDocument exceeds cumulative/chained pattern instance budget ({MAX_GLOBAL_ASSEMBLY_PATTERN_INSTANCES})"
        ));
    }

    if let Some(usage) = budget {
        usage.features = usage.features.saturating_add(doc.features.len());
        usage.sketch_entities = usage.sketch_entities.saturating_add(part_sketch_entities);
        usage.pattern_instances = usage
            .pattern_instances
            .saturating_add(part_pattern_instances);
        if usage.features > MAX_GLOBAL_ASSEMBLY_FEATURES {
            return Err(format!(
                "Assembly exceeds global cumulative feature budget ({MAX_GLOBAL_ASSEMBLY_FEATURES})"
            ));
        }
        if usage.sketch_entities > MAX_GLOBAL_ASSEMBLY_SKETCH_ENTITIES {
            return Err(format!(
                "Assembly exceeds global cumulative sketch entity budget ({MAX_GLOBAL_ASSEMBLY_SKETCH_ENTITIES})"
            ));
        }
        if usage.pattern_instances > MAX_GLOBAL_ASSEMBLY_PATTERN_INSTANCES {
            return Err(format!(
                "Assembly exceeds global cumulative pattern instance budget ({MAX_GLOBAL_ASSEMBLY_PATTERN_INSTANCES})"
            ));
        }
    }
    Ok(())
}

pub(crate) fn validate_part_dos_caps(doc: &PartDocument) -> Result<(), String> {
    validate_part_dos_caps_with_budget(doc, None)
}

pub(crate) fn validate_assembly_dos_caps(asm: &AssemblyDocument) -> Result<(), String> {
    fn walk(
        asm: &AssemblyDocument,
        depth: usize,
        usage: &mut GlobalResourceUsage,
    ) -> Result<(), String> {
        if depth > MAX_ASSEMBLY_NESTING_DEPTH {
            return Err(format!(
                "Assembly exceeds maximum recursive nesting depth ({MAX_ASSEMBLY_NESTING_DEPTH})"
            ));
        }
        usage.components = usage.components.saturating_add(asm.components.len());
        if usage.components > MAX_GLOBAL_ASSEMBLY_COMPONENTS {
            return Err(format!(
                "Assembly exceeds global component count limit ({MAX_GLOBAL_ASSEMBLY_COMPONENTS})"
            ));
        }
        usage.mates = usage.mates.saturating_add(asm.mates.len());
        if usage.mates > MAX_GLOBAL_ASSEMBLY_MATES {
            return Err(format!(
                "Assembly exceeds global mate count limit ({MAX_GLOBAL_ASSEMBLY_MATES})"
            ));
        }
        if asm.patterns.len() > 64 {
            return Err("Assembly exceeds maximum pattern count (64)".into());
        }
        for pat in &asm.patterns {
            let pat_instances = match pat {
                AssemblyPattern::Linear {
                    count_1, count_2, ..
                } => {
                    if *count_1 > 128 || *count_2 > 128 {
                        return Err(
                            "Assembly Linear pattern exceeds maximum per-axis count (128)".into(),
                        );
                    }
                    count_1.saturating_mul(*count_2)
                }
                AssemblyPattern::Circular { count, .. } => {
                    if *count > 128 {
                        return Err("Assembly Circular pattern exceeds maximum count (128)".into());
                    }
                    *count
                }
                AssemblyPattern::Mirror { .. } => 2,
            };
            usage.pattern_instances = usage.pattern_instances.saturating_add(pat_instances);
            if usage.pattern_instances > MAX_GLOBAL_ASSEMBLY_PATTERN_INSTANCES {
                return Err(format!(
                    "Assembly exceeds global cumulative pattern instance budget ({MAX_GLOBAL_ASSEMBLY_PATTERN_INSTANCES})"
                ));
            }
        }
        for c in &asm.components {
            match &c.source {
                ComponentSource::EmbeddedPart(doc) => {
                    validate_part_dos_caps_with_budget(doc, Some(usage))?;
                }
                ComponentSource::SubAssembly(sub) => {
                    walk(sub, depth + 1, usage)?;
                }
                ComponentSource::StepFile { .. } => {}
            }
        }
        Ok(())
    }

    let mut usage = GlobalResourceUsage::default();
    walk(asm, 0, &mut usage)
}

pub(crate) fn validate_drawing_dos_caps(cfg: &DrawingDocument) -> Result<(), String> {
    if cfg.auxiliary_views.len() > MAX_DRAWING_AUX_VIEWS {
        return Err(format!(
            "DrawingDocument exceeds maximum auxiliary_views limit ({MAX_DRAWING_AUX_VIEWS})"
        ));
    }
    if cfg.offset_sections.len() > MAX_DRAWING_OFFSET_SECTIONS {
        return Err(format!(
            "DrawingDocument exceeds maximum offset_sections limit ({MAX_DRAWING_OFFSET_SECTIONS})"
        ));
    }
    for sec in &cfg.offset_sections {
        if sec.step_offsets_mm.len() > MAX_DRAWING_SECTION_STEPS {
            return Err(format!(
                "OffsetSectionSpec exceeds maximum step_offsets_mm limit ({MAX_DRAWING_SECTION_STEPS})"
            ));
        }
    }
    if cfg.detail_views.len() > MAX_DRAWING_DETAIL_VIEWS {
        return Err(format!(
            "DrawingDocument exceeds maximum detail_views limit ({MAX_DRAWING_DETAIL_VIEWS})"
        ));
    }
    if cfg.broken_views.len() > MAX_DRAWING_BROKEN_VIEWS {
        return Err(format!(
            "DrawingDocument exceeds maximum broken_views limit ({MAX_DRAWING_BROKEN_VIEWS})"
        ));
    }
    if cfg.sheets.len() > MAX_DRAWING_SHEETS {
        return Err(format!(
            "DrawingDocument exceeds maximum sheets limit ({MAX_DRAWING_SHEETS})"
        ));
    }
    if cfg.manual_dimensions.len() > MAX_DRAWING_MANUAL_DIMENSIONS {
        return Err(format!(
            "DrawingDocument exceeds maximum manual_dimensions limit ({MAX_DRAWING_MANUAL_DIMENSIONS})"
        ));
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
        depth: usize,
        existing: &HashSet<PathBuf>,
        temp_dirs: &[PrivateTempDir],
    ) -> Result<(), PathBuf> {
        if depth > MAX_ASSEMBLY_NESTING_DEPTH {
            return Err(PathBuf::from("max_assembly_nesting_depth_exceeded"));
        }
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
                    check_asm(sub, depth + 1, existing, temp_dirs)?;
                }
            }
        }
        Ok(())
    }

    check_asm(asm, 0, &existing, &st.import_temp_dirs)
}

#[cfg(test)]
mod tests {
    use super::*;
    use hainbuch_core::assembly::AssemblyComponent;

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

        // Chained CurveDrivenPattern multiplication > 1024 must be rejected even when each count <= 64
        let mut chained = PartDocument::empty("ChainedCurvePatterns");
        let curve = vec![[0.0, 0.0, 0.0], [50.0, 0.0, 0.0], [100.0, 0.0, 0.0]];
        chained.push_feature(
            "CDP1",
            FeatureKind::CurveDrivenPattern {
                curve_3d: curve.clone(),
                count: 40,
                align_tangent: false,
            },
        );
        chained.push_feature(
            "CDP2",
            FeatureKind::CurveDrivenPattern {
                curve_3d: curve,
                count: 40, // 40 * 40 = 1600 > 1024
                align_tangent: false,
            },
        );
        assert!(validate_part_dos_caps(&chained).is_err());

        // Assembly patterns: per-pattern count > 128 and cumulative instances > 1024 must be rejected
        let mut asm_over_single = AssemblyDocument::empty("OverSinglePat");
        asm_over_single.patterns.push(AssemblyPattern::Circular {
            id: 1,
            name: "TooManyBolts".into(),
            source_component_id: 1,
            axis_origin: [0.0; 3],
            axis_dir: [0.0, 1.0, 0.0],
            count: 129,
            total_angle_deg: 360.0,
        });
        assert!(validate_assembly_dos_caps(&asm_over_single).is_err());

        let mut asm_over_total = AssemblyDocument::empty("OverTotalPats");
        for pid in 1..=10 {
            asm_over_total.patterns.push(AssemblyPattern::Circular {
                id: pid,
                name: format!("Ring{pid}"),
                source_component_id: 1,
                axis_origin: [0.0; 3],
                axis_dir: [0.0, 1.0, 0.0],
                count: 120, // 10 * 120 = 1200 > 1024
                total_angle_deg: 360.0,
            });
        }
        assert!(validate_assembly_dos_caps(&asm_over_total).is_err());
    }

    #[test]
    fn assembly_dos_caps_reject_recursive_depth_bomb_and_global_feature_budget() {
        // 1. Recursive depth > MAX_ASSEMBLY_NESTING_DEPTH must be rejected
        let mut nested = AssemblyDocument::empty("Leaf");
        for lvl in 0..=(MAX_ASSEMBLY_NESTING_DEPTH + 1) {
            let mut parent = AssemblyDocument::empty(format!("Level{lvl}"));
            parent.components.push(AssemblyComponent {
                id: 1,
                name: format!("Sub{lvl}"),
                part_number: String::new(),
                source: ComponentSource::SubAssembly(Box::new(nested)),
                translation_mm: [0.0; 3],
                rotation_deg: [0.0; 3],
                fixed: false,
                color: [0.7, 0.7, 0.7],
                material: Some(hainbuch_core::MaterialKind::AlloySteel42CrMo4),
                suppressed: false,
                flexible: false,
            });
            nested = parent;
        }
        let depth_err = validate_assembly_dos_caps(&nested).unwrap_err();
        assert!(depth_err.contains("nesting depth"), "{depth_err}");

        // 2. Cumulative global feature budget: 8 embedded parts x 150 features = 1200 > 1024
        let mut fat_part = PartDocument::empty("FatPart");
        for i in 0..150 {
            fat_part.push_feature(format!("Heal{i}"), FeatureKind::DeepHeal);
        }
        assert!(validate_part_dos_caps(&fat_part).is_ok()); // individual part is under 256
        let mut asm = AssemblyDocument::empty("GlobalBudgetTest");
        for cid in 1..=8 {
            asm.components.push(AssemblyComponent {
                id: cid,
                name: format!("Comp{cid}"),
                part_number: String::new(),
                source: ComponentSource::EmbeddedPart(Box::new(fat_part.clone())),
                translation_mm: [0.0; 3],
                rotation_deg: [0.0; 3],
                fixed: false,
                color: [0.7, 0.7, 0.7],
                material: Some(hainbuch_core::MaterialKind::AlloySteel42CrMo4),
                suppressed: false,
                flexible: false,
            });
        }
        let budget_err = validate_assembly_dos_caps(&asm).unwrap_err();
        assert!(
            budget_err.contains("global cumulative feature"),
            "{budget_err}"
        );
    }

    #[cfg(unix)]
    #[test]
    fn symlink_escape_outside_import_temp_dir_is_blocked() {
        let sandbox = PrivateTempDir::new("sec_symlink").expect("temp dir");
        let outside = std::env::temp_dir().join(format!(
            "hainbuch_outside_secret_{}.step",
            std::process::id()
        ));
        std::fs::write(&outside, b"ISO-10303-21;").expect("write outside");

        let link_inside = sandbox.path().join("evil_link.step");
        let _ = std::fs::remove_file(&link_inside);
        std::os::unix::fs::symlink(&outside, &link_inside).expect("create symlink");

        let allowed_existing = HashSet::new();
        let dirs = vec![sandbox];
        // Symlink inside sandbox pointing outside MUST be rejected after canonicalization!
        assert!(!is_external_cad_path_allowed(
            &link_inside,
            &allowed_existing,
            &dirs
        ));

        // Regular file genuinely inside sandbox MUST be allowed
        let legit = dirs[0].path().join("legit.step");
        std::fs::write(&legit, b"ISO-10303-21;").expect("write legit");
        assert!(is_external_cad_path_allowed(
            &legit,
            &allowed_existing,
            &dirs
        ));

        let _ = std::fs::remove_file(&outside);
    }

    #[test]
    fn drawing_dos_caps_reject_excessive_hlr_views_sheets_and_dimensions() {
        use hainbuch_core::drawing::{
            AuxiliaryViewSpec, BrokenViewSpec, DetailViewSpec, DrawingSheetSpec, ManualDimension,
            ManualDimensionKind, OffsetSectionSpec, SheetOrientation, SheetSize,
        };

        assert!(validate_drawing_dos_caps(&DrawingDocument::default()).is_ok());

        let mut over_aux = DrawingDocument::default();
        for i in 0..=MAX_DRAWING_AUX_VIEWS {
            over_aux.auxiliary_views.push(AuxiliaryViewSpec {
                label: format!("Aux{i}"),
                direction: [1.0, 1.0, 1.0],
            });
        }
        assert!(validate_drawing_dos_caps(&over_aux).is_err());

        let mut over_sec = DrawingDocument::default();
        for i in 0..=MAX_DRAWING_OFFSET_SECTIONS {
            over_sec.offset_sections.push(OffsetSectionSpec {
                label: format!("Sec{i}"),
                step_offsets_mm: vec![0.0, 10.0],
                axis: "Z".into(),
            });
        }
        assert!(validate_drawing_dos_caps(&over_sec).is_err());

        let mut over_detail = DrawingDocument::default();
        for i in 0..=MAX_DRAWING_DETAIL_VIEWS {
            over_detail.detail_views.push(DetailViewSpec {
                label: format!("D{i}"),
                source_view: "front".into(),
                center_u_mm: 0.0,
                center_v_mm: 0.0,
                radius_mm: 10.0,
                zoom_scale: 2.0,
            });
        }
        assert!(validate_drawing_dos_caps(&over_detail).is_err());

        let mut over_broken = DrawingDocument::default();
        for _ in 0..=MAX_DRAWING_BROKEN_VIEWS {
            over_broken.broken_views.push(BrokenViewSpec {
                view_name: "front".into(),
                axis: "X".into(),
                break_start_mm: 10.0,
                break_end_mm: 50.0,
                visual_gap_mm: 6.0,
            });
        }
        assert!(validate_drawing_dos_caps(&over_broken).is_err());

        let mut over_sheets = DrawingDocument::default();
        for i in 0..=MAX_DRAWING_SHEETS {
            over_sheets.sheets.push(DrawingSheetSpec {
                sheet_number: (i + 1) as u32,
                title: format!("Sheet{i}"),
                size: SheetSize::A4Landscape,
                orientation: SheetOrientation::Landscape,
                scale: 1.0,
            });
        }
        assert!(validate_drawing_dos_caps(&over_sheets).is_err());

        let mut over_dims = DrawingDocument::default();
        for i in 0..=MAX_DRAWING_MANUAL_DIMENSIONS {
            over_dims.manual_dimensions.push(ManualDimension {
                id: (i + 1) as u32,
                kind: ManualDimensionKind::Linear,
                x1_mm: 0.0,
                y1_mm: 0.0,
                x2_mm: 10.0,
                y2_mm: 0.0,
                text_x_mm: 5.0,
                text_y_mm: 5.0,
                value_text: "10".into(),
                tolerance_fit: String::new(),
                tnp_face_key: None,
                associative: None,
                orphaned: false,
            });
        }
        assert!(validate_drawing_dos_caps(&over_dims).is_err());
    }
}
