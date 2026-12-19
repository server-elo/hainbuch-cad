//! Unified Compile-Time Exhaustive Feature Descriptor (`FeatureMeta`).
//!
//! Centralizes feature metadata (category, base-solid requirements, editable numeric/boolean
//! parameters, and pattern compatibility) so adding a new `FeatureKind` variant can never
//! silently omit descriptor metadata across MCP, PropertyManager, Design Tables, or DAG checks.

use crate::FeatureKind;
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum FeatureCategory {
    Sketch,
    SolidBase,
    SolidModify,
    DirectEdit,
    Reference,
    SheetMetal,
    Surface,
    Import,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FeatureDescriptor {
    pub type_code: &'static str,
    pub category: FeatureCategory,
    pub requires_base_solid: bool,
    pub editable_numeric_fields: &'static [&'static str],
    pub editable_bool_fields: &'static [&'static str],
}

pub trait FeatureMeta {
    fn descriptor(&self) -> FeatureDescriptor;
}

impl FeatureMeta for FeatureKind {
    fn descriptor(&self) -> FeatureDescriptor {
        match self {
            FeatureKind::Sketch { .. } => FeatureDescriptor {
                type_code: "sketch",
                category: FeatureCategory::Sketch,
                requires_base_solid: false,
                editable_numeric_fields: &["offset_mm", "angle_deg"],
                editable_bool_fields: &[],
            },
            FeatureKind::SketchOnFace { .. } => FeatureDescriptor {
                type_code: "sketch_on_face",
                category: FeatureCategory::Sketch,
                requires_base_solid: true,
                editable_numeric_fields: &[],
                editable_bool_fields: &[],
            },
            FeatureKind::Sketch3D { .. } => FeatureDescriptor {
                type_code: "sketch_3d",
                category: FeatureCategory::Sketch,
                requires_base_solid: false,
                editable_numeric_fields: &[],
                editable_bool_fields: &[],
            },
            FeatureKind::ExtrudeBoss { .. } => FeatureDescriptor {
                type_code: "extrude_boss",
                category: FeatureCategory::SolidBase,
                requires_base_solid: false,
                editable_numeric_fields: &["depth_mm"],
                editable_bool_fields: &["symmetric", "reverse"],
            },
            FeatureKind::ExtrudeCut { .. } => FeatureDescriptor {
                type_code: "extrude_cut",
                category: FeatureCategory::SolidModify,
                requires_base_solid: true,
                editable_numeric_fields: &["depth_mm"],
                editable_bool_fields: &["through_all", "symmetric", "reverse"],
            },
            FeatureKind::HoleWizard { .. } => FeatureDescriptor {
                type_code: "hole_wizard",
                category: FeatureCategory::SolidModify,
                requires_base_solid: true,
                editable_numeric_fields: &[
                    "diameter_mm",
                    "depth_mm",
                    "x_mm",
                    "y_mm",
                    "counterbore_dia_mm",
                    "counterbore_depth_mm",
                    "countersink_dia_mm",
                    "countersink_angle_deg",
                ],
                editable_bool_fields: &["through_all", "modeled_thread_3d"],
            },
            FeatureKind::CircularHolePattern { .. } => FeatureDescriptor {
                type_code: "circular_hole_pattern",
                category: FeatureCategory::SolidModify,
                requires_base_solid: true,
                editable_numeric_fields: &["bolt_circle_dia_mm", "hole_dia_mm", "depth_mm"],
                editable_bool_fields: &[],
            },
            FeatureKind::Fillet { .. } => FeatureDescriptor {
                type_code: "fillet",
                category: FeatureCategory::SolidModify,
                requires_base_solid: true,
                editable_numeric_fields: &["radius_mm"],
                editable_bool_fields: &[],
            },
            FeatureKind::Chamfer { .. } => FeatureDescriptor {
                type_code: "chamfer",
                category: FeatureCategory::SolidModify,
                requires_base_solid: true,
                editable_numeric_fields: &["distance_mm"],
                editable_bool_fields: &[],
            },
            FeatureKind::AsymmetricChamfer { .. } => FeatureDescriptor {
                type_code: "asymmetric_chamfer",
                category: FeatureCategory::SolidModify,
                requires_base_solid: true,
                editable_numeric_fields: &["dist1_mm", "dist2_mm"],
                editable_bool_fields: &[],
            },
            FeatureKind::Shell { .. } => FeatureDescriptor {
                type_code: "shell",
                category: FeatureCategory::SolidModify,
                requires_base_solid: true,
                editable_numeric_fields: &["thickness_mm"],
                editable_bool_fields: &[],
            },
            FeatureKind::LoftConic { .. } => FeatureDescriptor {
                type_code: "loft_conic",
                category: FeatureCategory::SolidBase,
                requires_base_solid: false,
                editable_numeric_fields: &[
                    "bottom_dia_mm",
                    "mid_dia_mm",
                    "top_dia_mm",
                    "height_mm",
                ],
                editable_bool_fields: &[],
            },
            FeatureKind::MultiSketchLoft { .. } => FeatureDescriptor {
                type_code: "multi_sketch_loft",
                category: FeatureCategory::SolidBase,
                requires_base_solid: false,
                editable_numeric_fields: &[],
                editable_bool_fields: &["ruled"],
            },
            FeatureKind::RevolveBoss { .. } => FeatureDescriptor {
                type_code: "revolve_boss",
                category: FeatureCategory::SolidBase,
                requires_base_solid: false,
                editable_numeric_fields: &["angle_deg"],
                editable_bool_fields: &[],
            },
            FeatureKind::RevolveCut { .. } => FeatureDescriptor {
                type_code: "revolve_cut",
                category: FeatureCategory::SolidModify,
                requires_base_solid: true,
                editable_numeric_fields: &["angle_deg"],
                editable_bool_fields: &[],
            },
            FeatureKind::SweepPipe { .. } => FeatureDescriptor {
                type_code: "sweep_pipe",
                category: FeatureCategory::SolidBase,
                requires_base_solid: false,
                editable_numeric_fields: &["outer_dia_mm", "wall_mm"],
                editable_bool_fields: &["cut"],
            },
            FeatureKind::SweepProfile { .. } => FeatureDescriptor {
                type_code: "sweep_profile",
                category: FeatureCategory::SolidBase,
                requires_base_solid: false,
                editable_numeric_fields: &[],
                editable_bool_fields: &["cut"],
            },
            FeatureKind::MirrorBody { .. } => FeatureDescriptor {
                type_code: "mirror_body",
                category: FeatureCategory::SolidModify,
                requires_base_solid: true,
                editable_numeric_fields: &["offset_mm"],
                editable_bool_fields: &[],
            },
            FeatureKind::Draft { .. } => FeatureDescriptor {
                type_code: "draft",
                category: FeatureCategory::SolidModify,
                requires_base_solid: true,
                editable_numeric_fields: &["angle_deg"],
                editable_bool_fields: &[],
            },
            FeatureKind::LinearPattern { .. } => FeatureDescriptor {
                type_code: "linear_pattern",
                category: FeatureCategory::SolidModify,
                requires_base_solid: true,
                editable_numeric_fields: &["spacing_x_mm", "spacing_z_mm"],
                editable_bool_fields: &[],
            },
            FeatureKind::CircularBodyPattern { .. } => FeatureDescriptor {
                type_code: "circular_body_pattern",
                category: FeatureCategory::SolidModify,
                requires_base_solid: true,
                editable_numeric_fields: &["total_angle_deg"],
                editable_bool_fields: &[],
            },
            FeatureKind::RefPlane { .. } => FeatureDescriptor {
                type_code: "ref_plane",
                category: FeatureCategory::Reference,
                requires_base_solid: false,
                editable_numeric_fields: &["offset_mm", "angle_deg", "angle_v_deg"],
                editable_bool_fields: &["visible"],
            },
            FeatureKind::RefAxis { .. } => FeatureDescriptor {
                type_code: "ref_axis",
                category: FeatureCategory::Reference,
                requires_base_solid: false,
                editable_numeric_fields: &[],
                editable_bool_fields: &[],
            },
            FeatureKind::RefPoint { .. } => FeatureDescriptor {
                type_code: "ref_point",
                category: FeatureCategory::Reference,
                requires_base_solid: false,
                editable_numeric_fields: &[],
                editable_bool_fields: &[],
            },
            FeatureKind::Rib { .. } => FeatureDescriptor {
                type_code: "rib",
                category: FeatureCategory::SolidModify,
                requires_base_solid: true,
                editable_numeric_fields: &["thickness_mm", "height_mm"],
                editable_bool_fields: &[],
            },
            FeatureKind::BooleanCombine { .. } => FeatureDescriptor {
                type_code: "boolean_combine",
                category: FeatureCategory::SolidModify,
                requires_base_solid: true,
                editable_numeric_fields: &["depth_mm"],
                editable_bool_fields: &[],
            },
            FeatureKind::ImportedStep { .. } => FeatureDescriptor {
                type_code: "imported_step",
                category: FeatureCategory::Import,
                requires_base_solid: false,
                editable_numeric_fields: &[],
                editable_bool_fields: &[],
            },
            FeatureKind::Thread { .. } => FeatureDescriptor {
                type_code: "thread",
                category: FeatureCategory::SolidModify,
                requires_base_solid: true,
                editable_numeric_fields: &[
                    "nominal_dia_mm",
                    "pitch_mm",
                    "length_mm",
                    "x_mm",
                    "y_mm",
                ],
                editable_bool_fields: &[
                    "through_all",
                    "is_internal",
                    "left_hand",
                    "modeled_3d",
                    "add_chamfer_lead",
                ],
            },
            FeatureKind::Knurl { .. } => FeatureDescriptor {
                type_code: "knurl",
                category: FeatureCategory::SolidModify,
                requires_base_solid: true,
                editable_numeric_fields: &["pitch_mm", "length_mm", "offset_mm", "depth_mm"],
                editable_bool_fields: &["modeled_3d"],
            },
            FeatureKind::Groove { .. } => FeatureDescriptor {
                type_code: "groove",
                category: FeatureCategory::SolidModify,
                requires_base_solid: true,
                editable_numeric_fields: &["offset_mm", "width_mm", "depth_mm"],
                editable_bool_fields: &["is_internal"],
            },
            FeatureKind::DeleteFace { .. } => FeatureDescriptor {
                type_code: "delete_face",
                category: FeatureCategory::DirectEdit,
                requires_base_solid: true,
                editable_numeric_fields: &[],
                editable_bool_fields: &[],
            },
            FeatureKind::MoveFace { .. } => FeatureDescriptor {
                type_code: "move_face",
                category: FeatureCategory::DirectEdit,
                requires_base_solid: true,
                editable_numeric_fields: &["offset_mm"],
                editable_bool_fields: &[],
            },
            FeatureKind::SplitFace { .. } => FeatureDescriptor {
                type_code: "split_face",
                category: FeatureCategory::DirectEdit,
                requires_base_solid: true,
                editable_numeric_fields: &["offset_mm", "angle_deg"],
                editable_bool_fields: &[],
            },
            FeatureKind::DeepHeal => FeatureDescriptor {
                type_code: "deep_heal",
                category: FeatureCategory::DirectEdit,
                requires_base_solid: true,
                editable_numeric_fields: &[],
                editable_bool_fields: &[],
            },
            FeatureKind::SheetMetal { .. } => FeatureDescriptor {
                type_code: "sheet_metal",
                category: FeatureCategory::SheetMetal,
                requires_base_solid: false,
                editable_numeric_fields: &[
                    "thickness_mm",
                    "bend_radius_mm",
                    "k_factor",
                    "base_width_mm",
                    "base_depth_mm",
                    "relief_width_mm",
                    "relief_depth_mm",
                ],
                editable_bool_fields: &[],
            },
            FeatureKind::TextEngrave { .. } => FeatureDescriptor {
                type_code: "text_engrave",
                category: FeatureCategory::SolidModify,
                requires_base_solid: true,
                editable_numeric_fields: &["height_mm", "depth_mm", "spacing_mm"],
                editable_bool_fields: &["emboss"],
            },
            FeatureKind::ThickenSurface { .. } => FeatureDescriptor {
                type_code: "thicken_surface",
                category: FeatureCategory::Surface,
                requires_base_solid: true,
                editable_numeric_fields: &["thickness_mm"],
                editable_bool_fields: &["both_sides"],
            },
            FeatureKind::FillPatch { .. } => FeatureDescriptor {
                type_code: "fill_patch",
                category: FeatureCategory::Surface,
                requires_base_solid: false,
                editable_numeric_fields: &["thickness_mm"],
                editable_bool_fields: &[],
            },
            FeatureKind::SheetBaseFlange { .. } => FeatureDescriptor {
                type_code: "sheet_base_flange",
                category: FeatureCategory::SheetMetal,
                requires_base_solid: false,
                editable_numeric_fields: &[
                    "base_width_mm",
                    "base_depth_mm",
                    "thickness_mm",
                    "bend_radius_mm",
                    "k_factor",
                ],
                editable_bool_fields: &[],
            },
            FeatureKind::SheetEdgeFlange { .. } => FeatureDescriptor {
                type_code: "sheet_edge_flange",
                category: FeatureCategory::SheetMetal,
                requires_base_solid: true,
                editable_numeric_fields: &["length_mm", "angle_deg"],
                editable_bool_fields: &[],
            },
            FeatureKind::SheetUnfold { .. } => FeatureDescriptor {
                type_code: "sheet_unfold",
                category: FeatureCategory::SheetMetal,
                requires_base_solid: true,
                editable_numeric_fields: &[],
                editable_bool_fields: &["unfolded"],
            },
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::PartDocument;

    #[test]
    fn feature_meta_covers_all_sample_features_cleanly() {
        let doc = PartDocument::sample_hainbuch_flange();
        assert!(!doc.features.is_empty());
        for f in &doc.features {
            let desc = f.kind.descriptor();
            assert!(!desc.type_code.is_empty());
        }
    }
}
