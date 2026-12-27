//! Interactive PropertyManager Feature Command with Live 3D Ghost Preview & Atomic OK/Cancel.
//! Eliminates silent hardcoded default creation: every 3D modeling feature opens in the
//! PropertyManager first, renders a live translucent preview, and only commits 1 Undo step on OK.

use crate::document::DocumentController;
use hainbuch_core::threads::{
    cylinder_face_axial_interval, match_external_nominal_diameter, match_internal_core_diameter,
};
use hainbuch_core::{
    BasePlane, BooleanOp, FaceSignature, FeatureId, FeatureKind, KnurlPattern, PartDocument,
    PlaneRef, RebuildCache, RefPlaneDef, ResolvedRefPlane, SheetMetalPart, Sketch3D,
};
use hainbuch_kernel::{BrepSolid, DeepHealReport, PlaneFrame, RenderMesh};
use std::sync::Arc;
use std::time::{Duration, Instant};

const PREVIEW_DEBOUNCE: Duration = Duration::from_millis(60);

/// Ready-to-use industrial 3D curve presets for creating or resetting a `FeatureKind::Sketch3D`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Sketch3DCreateMode {
    Helix,
    Spline3D,
    Polyline3D,
}

impl Sketch3DCreateMode {
    pub fn label_de(self) -> &'static str {
        match self {
            Sketch3DCreateMode::Helix => "3D-Helix / Feder",
            Sketch3DCreateMode::Spline3D => "3D-B-Spline",
            Sketch3DCreateMode::Polyline3D => "3D-Linienzug",
        }
    }

    pub fn default_feature_name(self) -> &'static str {
        match self {
            Sketch3DCreateMode::Helix => "3D-Skizze (Helix)",
            Sketch3DCreateMode::Spline3D => "3D-Skizze (B-Spline)",
            Sketch3DCreateMode::Polyline3D => "3D-Skizze (Linienzug)",
        }
    }

    /// Builds a validated ready-to-use industrial `Sketch3D` preset for this creation mode.
    pub fn build_default_sketch(self) -> Sketch3D {
        let mut sk = Sketch3D::new();
        match self {
            Sketch3DCreateMode::Helix => {
                let _ = sk.add_helix([0.0, 0.0, 0.0], [0.0, 1.0, 0.0], 20.0, 12.0, 3.0, true);
            }
            Sketch3DCreateMode::Spline3D => {
                let _ = sk.add_spline(
                    &[
                        [0.0, 0.0, 0.0],
                        [15.0, 20.0, 10.0],
                        [35.0, 45.0, -10.0],
                        [55.0, 70.0, 0.0],
                    ],
                    false,
                    false,
                );
            }
            Sketch3DCreateMode::Polyline3D => {
                let pts = [
                    [0.0, 0.0, 0.0],
                    [0.0, 35.0, 0.0],
                    [30.0, 35.0, 0.0],
                    [30.0, 35.0, 35.0],
                ];
                for seg in pts.windows(2) {
                    let _ = sk.add_line(seg[0], seg[1], false);
                }
            }
        }
        sk
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PendingFeatureType {
    Sketch3D,
    ExtrudeBoss,
    ExtrudeCut,
    RevolveBoss,
    RevolveCut,
    SweepPipe,
    SweepProfile,
    HoleWizard,
    BoltCircle,
    Fillet,
    Chamfer,
    AsymmetricChamfer,
    Shell,
    LoftConic,
    MirrorBody,
    Draft,
    LinearPattern,
    CircularBodyPattern,
    BooleanCombine,
    Rib,
    Thread,
    Knurl,
    Groove,
    DeleteFace,
    MoveFace,
    SplitFace,
    DeepHeal,
    RefPlane,
    RefAxis,
    RefPoint,
    SheetMetal,
    TextEngrave,
    ThickenSurface,
    FillPatch,
    SurfaceKnit,
    RuledSurface,
    SurfaceTrim,
    SurfaceExtend,
    BoundaryPatchG2,
    GuideLoft,
    CurveDrivenPattern,
    WeldmentFrame,
    PipeRouting,
}

impl PendingFeatureType {
    pub fn title_de(self) -> &'static str {
        match self {
            PendingFeatureType::Sketch3D => "3D-SKIZZE (LEITKURVE)",
            PendingFeatureType::ExtrudeBoss => "LINEAR AUSTRAGEN (BOSS)",
            PendingFeatureType::ExtrudeCut => "LINEAR AUSGESCHNITTEN (CUT)",
            PendingFeatureType::RevolveBoss => "ROTATION (REVOLVE)",
            PendingFeatureType::RevolveCut => "ROTATIONSSCHNITT (REVOLVE CUT)",
            PendingFeatureType::SweepPipe => "ROHR-SWEEP (3D-LEITKURVE)",
            PendingFeatureType::SweepProfile => "PROFIL-SWEEP",
            PendingFeatureType::HoleWizard => "BOHRUNGSASSISTENT (ISO)",
            PendingFeatureType::BoltCircle => "LOCHKREIS-MUSTER",
            PendingFeatureType::Fillet => "VERRUNDUNG (FILLET)",
            PendingFeatureType::Chamfer => "FASE (CHAMFER)",
            PendingFeatureType::AsymmetricChamfer => "ASYMMETRISCHE FASE",
            PendingFeatureType::Shell => "WANDUNG (SHELL)",
            PendingFeatureType::LoftConic => "AUSFORMUNG (LOFT)",
            PendingFeatureType::MirrorBody => "KOERPER SPIEGELN",
            PendingFeatureType::Draft => "FORMSCHRAEGE (DRAFT)",
            PendingFeatureType::LinearPattern => "LINEARES MUSTER",
            PendingFeatureType::CircularBodyPattern => "KREISMUSTER (KOERPER)",
            PendingFeatureType::BooleanCombine => "BOOLESCHE OPERATION",
            PendingFeatureType::Rib => "RIPPE (RIB)",
            PendingFeatureType::Thread => "GEWINDE (ISO / DIN)",
            PendingFeatureType::Knurl => "RAENDELN (DIN 82)",
            PendingFeatureType::Groove => "EINSTICH / FREISTICH",
            PendingFeatureType::DeleteFace => "FLAECHE LOESCHEN (DEFEATURING)",
            PendingFeatureType::MoveFace => "FLAECHE VERSCHIEBEN",
            PendingFeatureType::SplitFace => "FLAECHE TEILEN",
            PendingFeatureType::DeepHeal => "GEOMETRIE HEILEN (DEEP HEAL)",
            PendingFeatureType::RefPlane => "REFERENZEBENE",
            PendingFeatureType::RefAxis => "REFERENZACHSE",
            PendingFeatureType::RefPoint => "REFERENZPUNKT",
            PendingFeatureType::SheetMetal => "BASIS-BLECH (DIN 6935)",
            PendingFeatureType::TextEngrave => "3D-TEXT-GRAVUR / PRAEGEN",
            PendingFeatureType::ThickenSurface => "FLAECHE AUFDICKEN",
            PendingFeatureType::FillPatch => "FLAECHE FUELLEN (3D-PATCH)",
            PendingFeatureType::SurfaceKnit => "FLAECHEN ZUSAMMENFUEGEN (KNIT)",
            PendingFeatureType::RuledSurface => "REGELFLAECHE (RULED SURFACE)",
            PendingFeatureType::SurfaceTrim => "FLAECHE TRIMMEN (SURFACE TRIM)",
            PendingFeatureType::SurfaceExtend => "FLAECHE VERLAENGERN (EXTEND)",
            PendingFeatureType::BoundaryPatchG2 => "G2-GRENZFLICKEN (BOUNDARY PATCH)",
            PendingFeatureType::GuideLoft => "LEITKURVEN-LOFT (GUIDE LOFT)",
            PendingFeatureType::CurveDrivenPattern => "KURVENMUSTER (CURVE PATTERN)",
            PendingFeatureType::WeldmentFrame => "SCHWEISSKONSTRUKTION (STAHLPROFIL)",
            PendingFeatureType::PipeRouting => "ROHRLEITUNG (DIN 2605 ROUTING)",
        }
    }

    pub fn is_subtractive(self) -> bool {
        matches!(
            self,
            PendingFeatureType::ExtrudeCut
                | PendingFeatureType::RevolveCut
                | PendingFeatureType::HoleWizard
                | PendingFeatureType::BoltCircle
                | PendingFeatureType::Shell
                | PendingFeatureType::Thread
                | PendingFeatureType::Knurl
                | PendingFeatureType::Groove
                | PendingFeatureType::DeleteFace
        )
    }

    pub fn wants_edges(self) -> bool {
        matches!(
            self,
            PendingFeatureType::Fillet
                | PendingFeatureType::Chamfer
                | PendingFeatureType::AsymmetricChamfer
        )
    }

    pub fn wants_faces(self) -> bool {
        matches!(
            self,
            PendingFeatureType::Shell
                | PendingFeatureType::RefPlane
                | PendingFeatureType::Thread
                | PendingFeatureType::Knurl
                | PendingFeatureType::Groove
                | PendingFeatureType::DeleteFace
                | PendingFeatureType::MoveFace
                | PendingFeatureType::SplitFace
                | PendingFeatureType::TextEngrave
                | PendingFeatureType::ThickenSurface
                | PendingFeatureType::SurfaceExtend
        )
    }

    /// Direct-editing commands that strictly require an explicit 3D face selection
    /// before starting (zero silent fallback to face #1).
    pub fn requires_selected_face(self) -> bool {
        matches!(
            self,
            PendingFeatureType::DeleteFace
                | PendingFeatureType::MoveFace
                | PendingFeatureType::SplitFace
        )
    }
}

/// Interactive 2-step mouse placement workflow for `HoleWizard`:
/// Step 1 (`SelectFace`): click a planar 3D face to align the hole plane & inward drill axis.
/// Step 2 (`PlacePoint`): move cursor over that face (live 3D crosshair) and click exact `(x_mm, y_mm)`.
/// Step 3 (`PointPlaced`): live 3D OCCT hole preview at the clicked point; click again to reposition or OK.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HolePickStage {
    SelectFace,
    PlacePoint { face_id: u32 },
    PointPlaced { face_id: u32 },
}

pub struct PendingFeatureCmd {
    pub cmd_type: PendingFeatureType,
    pub name: String,
    pub kind: FeatureKind,
    pub preview_enabled: bool,
    pub preview_dirty: bool,
    pub preview_mesh: Option<Arc<RenderMesh>>,
    pub preview_plane_frame: Option<PlaneFrame>,
    pub preview_heal_report: Option<DeepHealReport>,
    pub preview_revision: u64,
    pub preview_error: Option<String>,
    pub preview_warning: Option<String>,
    pub preview_failure_report: Option<hainbuch_core::failure::GeometryFailureReport>,
    pub preview_elapsed_ms: f64,
    pub hole_pick_stage: Option<HolePickStage>,
    pub hole_hover_world: Option<[f64; 3]>,
    dirty_since: Option<Instant>,
    has_initial_preview: bool,
    rebuild_cache: RebuildCache,
    async_worker: Option<crate::commands::preview_worker::AsyncPreviewWorker>,
}

impl PendingFeatureCmd {
    #[cfg(test)]
    pub fn start(
        cmd_type: PendingFeatureType,
        sketch_id: Option<FeatureId>,
        selected_edges: &[u32],
        selected_faces: &[u32],
    ) -> Self {
        Self::start_with_mesh(cmd_type, sketch_id, selected_edges, selected_faces, None)
    }

    /// Checked entry point that enforces strict explicit 3D face selection for
    /// direct-editing commands (`DeleteFace`, `MoveFace`, `SplitFace`) with zero silent fallback.
    pub fn try_start_with_mesh(
        cmd_type: PendingFeatureType,
        sketch_id: Option<FeatureId>,
        selected_edges: &[u32],
        selected_faces: &[u32],
        mesh: Option<&RenderMesh>,
    ) -> Result<Self, String> {
        if cmd_type.requires_selected_face() && selected_faces.is_empty() {
            let msg = match cmd_type {
                PendingFeatureType::DeleteFace => {
                    "Flaeche loeschen: Bitte zuerst mindestens eine 3D-Flaeche im Viewport auswaehlen (kein automatischer Fallback)."
                }
                PendingFeatureType::MoveFace => {
                    "Flaeche verschieben: Bitte zuerst eine planare oder zylindrische 3D-Flaeche im Viewport auswaehlen (kein automatischer Fallback)."
                }
                PendingFeatureType::SplitFace => {
                    "Flaeche teilen: Bitte zuerst eine 3D-Flaeche im Viewport auswaehlen (kein automatischer Fallback)."
                }
                _ => "Bitte zuerst eine 3D-Flaeche im Viewport auswaehlen.",
            };
            return Err(msg.to_string());
        }
        Ok(Self::start_with_mesh(
            cmd_type,
            sketch_id,
            selected_edges,
            selected_faces,
            mesh,
        ))
    }

    pub fn start_with_mesh(
        cmd_type: PendingFeatureType,
        sketch_id: Option<FeatureId>,
        selected_edges: &[u32],
        selected_faces: &[u32],
        mesh: Option<&RenderMesh>,
    ) -> Self {
        let sk_id = sketch_id.unwrap_or(1);
        let (name, kind) = match cmd_type {
            PendingFeatureType::Sketch3D => (
                Sketch3DCreateMode::Helix.default_feature_name().into(),
                FeatureKind::Sketch3D {
                    sketch: Sketch3DCreateMode::Helix.build_default_sketch(),
                },
            ),
            PendingFeatureType::ExtrudeBoss => (
                "Austragen".into(),
                FeatureKind::ExtrudeBoss {
                    sketch_id: sk_id,
                    depth_mm: 20.0,
                    symmetric: false,
                    reverse: false,
                },
            ),
            PendingFeatureType::ExtrudeCut => (
                "Schnitt".into(),
                FeatureKind::ExtrudeCut {
                    sketch_id: sk_id,
                    depth_mm: 20.0,
                    through_all: true,
                    symmetric: false,
                    reverse: false,
                },
            ),
            PendingFeatureType::RevolveBoss => (
                "Rotation".into(),
                FeatureKind::RevolveBoss {
                    sketch_id: sk_id,
                    angle_deg: 360.0,
                },
            ),
            PendingFeatureType::RevolveCut => (
                "Rotationsschnitt".into(),
                FeatureKind::RevolveCut {
                    sketch_id: sk_id,
                    angle_deg: 360.0,
                },
            ),
            PendingFeatureType::SweepPipe => (
                "Rohr-Sweep".into(),
                FeatureKind::SweepPipe {
                    spine_points: vec![[0.0, 0.0, 0.0], [0.0, 35.0, 0.0], [30.0, 60.0, 0.0]],
                    spine_sketch_3d_id: None,
                    outer_dia_mm: 12.0,
                    wall_mm: 2.0,
                    cut: false,
                },
            ),
            PendingFeatureType::SweepProfile => (
                "Profil-Sweep".into(),
                FeatureKind::SweepProfile {
                    sketch_id: sk_id,
                    spine_points: vec![[0.0, 0.0, 0.0], [0.0, 35.0, 0.0], [25.0, 65.0, 0.0]],
                    spine_sketch_3d_id: None,
                    cut: false,
                },
            ),
            PendingFeatureType::HoleWizard => {
                let preselected_planar = mesh.and_then(|m| {
                    selected_faces.iter().rev().find_map(|&fid| {
                        m.faces
                            .iter()
                            .find(|f| f.id == fid && f.is_planar)
                            .and_then(|f| Self::try_hole_plane_from_face(f).ok().map(|pl| (f, pl)))
                    })
                });
                let (plane, x_mm, y_mm) = if let Some((fm, pl)) = preselected_planar {
                    let (cx, cy) =
                        Self::project_world_onto_plane(pl, fm.centroid_world_f64(), false);
                    (pl, cx, cy)
                } else {
                    (PlaneRef::new(BasePlane::Top, 0.0), 0.0, 0.0)
                };
                (
                    "ISO-Bohrung M10".into(),
                    FeatureKind::HoleWizard {
                        plane,
                        x_mm,
                        y_mm,
                        diameter_mm: 10.5,
                        depth_mm: 30.0,
                        through_all: true,
                        counterbore_dia_mm: 18.0,
                        counterbore_depth_mm: 10.0,
                        thread_designation: None,
                        countersink_dia_mm: 0.0,
                        countersink_angle_deg: 90.0,
                        modeled_thread_3d: false,
                    },
                )
            }
            PendingFeatureType::BoltCircle => (
                "Lochkreis".into(),
                FeatureKind::CircularHolePattern {
                    plane: PlaneRef::new(BasePlane::Top, 0.0),
                    bolt_circle_dia_mm: 80.0,
                    hole_dia_mm: 8.5,
                    count: 6,
                    start_angle_deg: 0.0,
                    depth_mm: 25.0,
                    through_all: true,
                },
            ),
            PendingFeatureType::Fillet => (
                "Verrundung".into(),
                FeatureKind::Fillet {
                    edge_ids: selected_edges.to_vec(),
                    edge_signatures: Vec::new(),
                    radius_mm: 1.5,
                    radius_end_mm: None,
                },
            ),
            PendingFeatureType::Chamfer => (
                "Fase".into(),
                FeatureKind::Chamfer {
                    edge_ids: selected_edges.to_vec(),
                    edge_signatures: Vec::new(),
                    distance_mm: 1.5,
                },
            ),
            PendingFeatureType::AsymmetricChamfer => (
                "Asym. Fase".into(),
                FeatureKind::AsymmetricChamfer {
                    edge_ids: selected_edges.to_vec(),
                    edge_signatures: Vec::new(),
                    dist1_mm: 1.5,
                    dist2_mm: 3.0,
                },
            ),
            PendingFeatureType::Shell => (
                "Wandung".into(),
                FeatureKind::Shell {
                    // STRICT: never silently default to face #1 - user must pick opening face(s)
                    remove_face_ids: selected_faces.to_vec(),
                    face_signatures: Vec::new(),
                    thickness_mm: 3.0,
                    face_thickness_overrides: vec![],
                },
            ),
            PendingFeatureType::LoftConic => (
                "Ausformung".into(),
                FeatureKind::LoftConic {
                    plane: PlaneRef::new(BasePlane::Top, 0.0),
                    bottom_dia_mm: 80.0,
                    mid_dia_mm: 65.0,
                    top_dia_mm: 45.0,
                    height_mm: 40.0,
                    ruled: false,
                },
            ),
            PendingFeatureType::MirrorBody => (
                "Spiegeln".into(),
                FeatureKind::MirrorBody {
                    plane: PlaneRef::new(BasePlane::Right, 0.0),
                    fuse: true,
                },
            ),
            PendingFeatureType::Draft => (
                "Formschraege".into(),
                FeatureKind::Draft {
                    neutral_plane: PlaneRef::new(BasePlane::Top, 0.0),
                    angle_deg: 3.0,
                },
            ),
            PendingFeatureType::LinearPattern => (
                "Lineares Muster".into(),
                FeatureKind::LinearPattern {
                    count_x: 2,
                    spacing_x_mm: 130.0,
                    count_z: 1,
                    spacing_z_mm: 130.0,
                },
            ),
            PendingFeatureType::CircularBodyPattern => (
                "Kreismuster".into(),
                FeatureKind::CircularBodyPattern {
                    axis_plane: PlaneRef::new(BasePlane::Top, 0.0),
                    axis_ref: None,
                    count: 4,
                    total_angle_deg: 360.0,
                },
            ),
            PendingFeatureType::BooleanCombine => (
                "Boolesche Kombination".into(),
                FeatureKind::BooleanCombine {
                    op: BooleanOp::Fuse,
                    secondary_sketch_id: sk_id,
                    depth_mm: 20.0,
                    symmetric: false,
                },
            ),
            PendingFeatureType::Rib => (
                "Rippe".into(),
                FeatureKind::Rib {
                    plane: PlaneRef::new(BasePlane::Front, 0.0),
                    x1_mm: -20.0,
                    y1_mm: 0.0,
                    x2_mm: 20.0,
                    y2_mm: 20.0,
                    thickness_mm: 6.0,
                    height_mm: 15.0,
                },
            ),
            PendingFeatureType::Thread => {
                let mut name = "Gewinde M8".to_string();
                let mut face_id = 0u32;
                let mut face_signature = None;
                let mut designation = "M8".to_string();
                let mut nominal_dia_mm = 8.0_f64;
                let mut pitch_mm = 1.25_f64;
                let mut length_mm = 16.0_f64;
                let mut is_internal = true;

                if let Some(m) = mesh {
                    if let Some(f) = selected_faces.iter().rev().find_map(|&fid| {
                        m.faces.iter().find(|fi| fi.id == fid && fi.is_cylindrical)
                    }) {
                        face_id = f.id;
                        face_signature = Some(FaceSignature::from(f));
                        is_internal = f.is_internal;
                        let dia = f.radius_mm * 2.0;
                        if let Some((_, _, t_min, t_max)) = cylinder_face_axial_interval(f, m) {
                            let span = (t_max - t_min).abs();
                            if span > 1.0 {
                                length_mm = (span * 10.0).round() / 10.0;
                            }
                        }
                        let matched = if is_internal {
                            match_internal_core_diameter(dia, 0.25)
                                .or_else(|| match_external_nominal_diameter(dia, 0.25))
                        } else {
                            match_external_nominal_diameter(dia, 0.35)
                        };
                        if let Some(spec) = matched {
                            designation = spec.designation.to_string();
                            nominal_dia_mm = spec.nominal_dia_mm;
                            pitch_mm = spec.pitch_mm;
                            let kind_lbl = if is_internal { "Innen" } else { "Aussen" };
                            name = format!("Gewinde {} ({kind_lbl})", spec.designation);
                        } else if dia > 1.0 {
                            nominal_dia_mm = (dia * 10.0).round() / 10.0;
                            name = format!("Gewinde #{face_id}");
                        }
                    }
                }
                (
                    name,
                    FeatureKind::Thread {
                        face_id,
                        face_signature,
                        plane: PlaneRef::new(BasePlane::Top, 0.0),
                        x_mm: 0.0,
                        y_mm: 0.0,
                        designation,
                        nominal_dia_mm,
                        pitch_mm,
                        length_mm,
                        through_all: false,
                        is_internal,
                        left_hand: false,
                        modeled_3d: false,
                        add_chamfer_lead: false,
                    },
                )
            }
            PendingFeatureType::Knurl => {
                let mut face_id = 0u32;
                let mut face_signature = None;
                let mut length_mm = 15.0_f64;
                if let Some(m) = mesh {
                    if let Some(f) = selected_faces.iter().rev().find_map(|&fid| {
                        m.faces.iter().find(|fi| fi.id == fid && fi.is_cylindrical)
                    }) {
                        face_id = f.id;
                        face_signature = Some(FaceSignature::from(f));
                        if let Some((_, _, t_min, t_max)) = cylinder_face_axial_interval(f, m) {
                            let span = (t_max - t_min).abs();
                            if span > 1.0 {
                                length_mm = (span * 10.0).round() / 10.0;
                            }
                        }
                    }
                }
                (
                    "Raendeln RGE 0,8".into(),
                    FeatureKind::Knurl {
                        face_id,
                        face_signature,
                        plane: PlaneRef::new(BasePlane::Top, 0.0),
                        pattern: KnurlPattern::DiamondRGE,
                        pitch_mm: 0.8,
                        length_mm,
                        offset_mm: 0.0,
                        depth_mm: 0.35,
                        modeled_3d: false,
                    },
                )
            }
            PendingFeatureType::Groove => {
                let mut face_id = 0u32;
                let mut face_signature = None;
                let mut is_internal = false;
                let mut offset_mm = 5.0_f64;
                if let Some(m) = mesh {
                    if let Some(f) = selected_faces.iter().rev().find_map(|&fid| {
                        m.faces.iter().find(|fi| fi.id == fid && fi.is_cylindrical)
                    }) {
                        face_id = f.id;
                        face_signature = Some(FaceSignature::from(f));
                        is_internal = f.is_internal;
                        if let Some((_, _, t_min, t_max)) = cylinder_face_axial_interval(f, m) {
                            let span = (t_max - t_min).abs();
                            if span > 2.0 {
                                offset_mm = ((span * 0.5) * 10.0).round() / 10.0;
                            }
                        }
                    }
                }
                (
                    "Einstich".into(),
                    FeatureKind::Groove {
                        face_id,
                        face_signature,
                        plane: PlaneRef::new(BasePlane::Top, 0.0),
                        offset_mm,
                        width_mm: 3.0,
                        depth_mm: 1.5,
                        is_internal,
                    },
                )
            }
            PendingFeatureType::DeleteFace => {
                let face_ids = selected_faces.to_vec();
                let face_signatures = match mesh {
                    Some(m) => face_ids
                        .iter()
                        .filter_map(|&fid| {
                            m.faces
                                .iter()
                                .find(|f| f.id == fid)
                                .map(FaceSignature::from)
                        })
                        .collect(),
                    None => Vec::new(),
                };
                (
                    "Flaeche loeschen".into(),
                    FeatureKind::DeleteFace {
                        face_ids,
                        face_signatures,
                    },
                )
            }
            PendingFeatureType::MoveFace => {
                let face_id = selected_faces.last().copied().unwrap_or(0);
                let face_signature = mesh.and_then(|m| {
                    m.faces
                        .iter()
                        .find(|f| f.id == face_id)
                        .map(FaceSignature::from)
                });
                let name = if face_id != 0 {
                    format!("Flaeche #{face_id} verschieben")
                } else {
                    "Flaeche verschieben".into()
                };
                (
                    name,
                    FeatureKind::MoveFace {
                        face_id,
                        face_signature,
                        offset_mm: 5.0,
                    },
                )
            }
            PendingFeatureType::SplitFace => {
                let face_id = selected_faces.last().copied().unwrap_or(0);
                let face_info = mesh.and_then(|m| m.faces.iter().find(|f| f.id == face_id));
                let face_signature = face_info.map(FaceSignature::from);
                let default_base = match face_info {
                    Some(fi) if fi.normal[0].abs() > 0.7 => BasePlane::Front,
                    _ => BasePlane::Right,
                };
                let name = if face_id != 0 {
                    format!("Flaeche #{face_id} teilen")
                } else {
                    "Flaeche teilen".into()
                };
                (
                    name,
                    FeatureKind::SplitFace {
                        face_id,
                        face_signature,
                        plane: PlaneRef::new(default_base, 0.0),
                        plane_feature_id: None,
                    },
                )
            }
            PendingFeatureType::DeepHeal => ("Geometrie heilen".into(), FeatureKind::DeepHeal),
            PendingFeatureType::RefPlane => (
                "Referenzebene".into(),
                FeatureKind::RefPlane {
                    plane: PlaneRef::new(BasePlane::Top, 30.0),
                    definition: Some(RefPlaneDef::OffsetAngle {
                        parent_plane_id: None,
                        base: BasePlane::Top,
                        offset_mm: 30.0,
                        angle_deg: 0.0,
                        angle_v_deg: 0.0,
                    }),
                    visible: true,
                },
            ),
            PendingFeatureType::RefAxis => (
                "Referenzachse".into(),
                FeatureKind::RefAxis {
                    origin: [0.0, 0.0, 0.0],
                    direction: [0.0, 1.0, 0.0],
                },
            ),
            PendingFeatureType::RefPoint => (
                "Referenzpunkt".into(),
                FeatureKind::RefPoint {
                    position: [0.0, 20.0, 0.0],
                },
            ),
            PendingFeatureType::SheetMetal => (
                "Blech-U-Winkel".into(),
                FeatureKind::SheetMetal {
                    part: SheetMetalPart::sample_bracket(),
                },
            ),
            PendingFeatureType::TextEngrave => {
                let mut face_id = None;
                let mut face_signature = None;
                if let Some(m) = mesh {
                    if let Some(fm) = selected_faces
                        .iter()
                        .rev()
                        .find_map(|&fid| m.faces.iter().find(|f| f.id == fid && f.is_planar))
                    {
                        face_id = Some(fm.id);
                        face_signature = Some(FaceSignature::from(fm));
                    }
                }
                (
                    "3D-Gravur".into(),
                    FeatureKind::TextEngrave {
                        text: "HAINBUCH".into(),
                        plane: PlaneRef::new(BasePlane::Top, 0.0),
                        plane_feature_id: None,
                        face_id,
                        face_signature,
                        height_mm: 8.0,
                        depth_mm: 1.0,
                        spacing_mm: 1.5,
                        emboss: false,
                    },
                )
            }
            PendingFeatureType::ThickenSurface => {
                let face_id = selected_faces.last().copied().unwrap_or(0);
                let face_signature = mesh.and_then(|m| {
                    m.faces
                        .iter()
                        .find(|f| f.id == face_id)
                        .map(FaceSignature::from)
                });
                let name = if face_id != 0 {
                    format!("Aufdicken Fl. #{face_id}")
                } else {
                    "Flaeche aufdicken".into()
                };
                (
                    name,
                    FeatureKind::ThickenSurface {
                        face_id,
                        face_signature,
                        thickness_mm: 3.0,
                        both_sides: false,
                    },
                )
            }
            PendingFeatureType::FillPatch => (
                "Flaeche fuellen".into(),
                FeatureKind::FillPatch {
                    boundary_3d: vec![
                        [-25.0, 0.0, -15.0],
                        [25.0, 0.0, -15.0],
                        [25.0, 0.0, 15.0],
                        [-25.0, 0.0, 15.0],
                    ],
                    thickness_mm: 3.0,
                },
            ),
            PendingFeatureType::SurfaceKnit => (
                "Flaechen-Knit".into(),
                FeatureKind::SurfaceKnit {
                    tolerance_mm: 0.001,
                },
            ),
            PendingFeatureType::RuledSurface => (
                "Regelflaeche".into(),
                FeatureKind::RuledSurface {
                    loop_a_3d: vec![
                        [-25.0, 0.0, -20.0],
                        [25.0, 0.0, -20.0],
                        [25.0, 0.0, 20.0],
                        [-25.0, 0.0, 20.0],
                    ],
                    loop_b_3d: vec![
                        [-15.0, 30.0, -12.0],
                        [15.0, 30.0, -12.0],
                        [15.0, 30.0, 12.0],
                        [-15.0, 30.0, 12.0],
                    ],
                    thickness_mm: 0.0,
                },
            ),
            PendingFeatureType::SurfaceTrim => (
                "Flaeche trimmen".into(),
                FeatureKind::SurfaceTrim {
                    plane_origin_mm: [0.0, 0.0, 0.0],
                    plane_normal: [0.0, 1.0, 0.0],
                },
            ),
            PendingFeatureType::SurfaceExtend => {
                let fid = selected_faces.first().copied().unwrap_or(1);
                let sig = mesh.and_then(|m| {
                    m.faces
                        .iter()
                        .find(|f| f.id == fid)
                        .map(FaceSignature::from)
                });
                (
                    "Flaeche verlaengern".into(),
                    FeatureKind::SurfaceExtend {
                        face_id: fid,
                        face_signature: sig,
                        distance_mm: 10.0,
                    },
                )
            }
            PendingFeatureType::BoundaryPatchG2 => (
                "G2-Grenzflicken".into(),
                FeatureKind::BoundaryPatchG2 {
                    boundary_3d: vec![
                        [-30.0, 0.0, -20.0],
                        [30.0, 0.0, -20.0],
                        [30.0, 0.0, 20.0],
                        [-30.0, 0.0, 20.0],
                    ],
                    interior_guides_3d: vec![[0.0, 10.0, 0.0]],
                    thickness_mm: 3.0,
                    support_face_id: selected_faces.first().copied(),
                },
            ),
            PendingFeatureType::GuideLoft => (
                "Leitkurven-Loft".into(),
                FeatureKind::GuideLoft {
                    start_loop_3d: vec![
                        [-25.0, 0.0, -20.0],
                        [25.0, 0.0, -20.0],
                        [25.0, 0.0, 20.0],
                        [-25.0, 0.0, 20.0],
                    ],
                    end_loop_3d: vec![
                        [-12.0, 0.0, -10.0],
                        [12.0, 0.0, -10.0],
                        [12.0, 0.0, 10.0],
                        [-12.0, 0.0, 10.0],
                    ],
                    guide_curve_3d: vec![[0.0, 0.0, 0.0], [18.0, 35.0, 0.0], [0.0, 70.0, 0.0]],
                    num_sections: 8,
                    twist_deg: 0.0,
                },
            ),
            PendingFeatureType::CurveDrivenPattern => (
                "Kurvenmuster".into(),
                FeatureKind::CurveDrivenPattern {
                    curve_3d: vec![[0.0, 0.0, 0.0], [40.0, 0.0, 15.0], [80.0, 0.0, 0.0]],
                    count: 4,
                    align_tangent: true,
                },
            ),
            PendingFeatureType::WeldmentFrame => (
                "Stahlrahmen (SHS 40x40x3)".into(),
                FeatureKind::WeldmentFrame {
                    spec: hainbuch_core::weldments::WeldmentFrameSpec::default(),
                },
            ),
            PendingFeatureType::PipeRouting => (
                "Rohrleitung (DIN 2605 DN25)".into(),
                FeatureKind::PipeRouting {
                    spec: hainbuch_core::routing::PipeRouteSpec::default(),
                },
            ),
        };

        let hole_pick_stage = if cmd_type == PendingFeatureType::HoleWizard {
            if let Some(m) = mesh {
                if let Some(fm) = selected_faces.iter().rev().find_map(|&fid| {
                    m.faces.iter().find(|f| {
                        f.id == fid && f.is_planar && Self::try_hole_plane_from_face(f).is_ok()
                    })
                }) {
                    Some(HolePickStage::PlacePoint { face_id: fm.id })
                } else {
                    Some(HolePickStage::SelectFace)
                }
            } else {
                None
            }
        } else {
            None
        };

        Self {
            cmd_type,
            name,
            kind,
            preview_enabled: true,
            preview_dirty: true,
            preview_mesh: None,
            preview_plane_frame: None,
            preview_heal_report: None,
            preview_revision: 500_000,
            preview_error: None,
            preview_warning: None,
            preview_failure_report: None,
            preview_elapsed_ms: 0.0,
            hole_pick_stage,
            hole_hover_world: None,
            dirty_since: None,
            has_initial_preview: false,
            rebuild_cache: RebuildCache::default(),
            async_worker: None,
        }
    }

    /// Starts a 3D-Skizze PropertyManager command pre-populated with a ready-to-use preset
    /// (`Helix`, `Spline3D`, or `Polyline3D`).
    #[cfg(test)]
    pub fn start_sketch_3d(mode: Sketch3DCreateMode) -> Self {
        let mut cmd = Self::start_with_mesh(PendingFeatureType::Sketch3D, None, &[], &[], None);
        cmd.set_sketch_3d_mode(mode);
        cmd
    }

    /// Switches an active `Sketch3D` command to one of the 3 ready-to-use industrial presets.
    pub fn set_sketch_3d_mode(&mut self, mode: Sketch3DCreateMode) {
        self.name = mode.default_feature_name().to_string();
        self.kind = FeatureKind::Sketch3D {
            sketch: mode.build_default_sketch(),
        };
        self.preview_dirty = true;
    }

    /// Starts a RefPlane PropertyManager command pre-configured as an offset from a standard or user plane.
    pub fn start_ref_plane_offset(
        base: BasePlane,
        parent_plane_id: Option<FeatureId>,
        parent_label: &str,
        offset_mm: f64,
    ) -> Self {
        Self {
            cmd_type: PendingFeatureType::RefPlane,
            name: format!("Ebene ({parent_label} +{offset_mm:.0}mm)"),
            kind: FeatureKind::RefPlane {
                plane: PlaneRef::new(base, offset_mm),
                definition: Some(RefPlaneDef::OffsetAngle {
                    parent_plane_id,
                    base,
                    offset_mm,
                    angle_deg: 0.0,
                    angle_v_deg: 0.0,
                }),
                visible: true,
            },
            preview_enabled: true,
            preview_dirty: true,
            preview_mesh: None,
            preview_plane_frame: None,
            preview_heal_report: None,
            preview_revision: 500_000,
            preview_error: None,
            preview_warning: None,
            preview_failure_report: None,
            preview_elapsed_ms: 0.0,
            hole_pick_stage: None,
            hole_hover_world: None,
            dirty_since: None,
            has_initial_preview: false,
            rebuild_cache: RebuildCache::default(),
            async_worker: None,
        }
    }

    /// Solves for an exact `PlaneRef` seated flush on a clicked planar 3D face (cardinal OR
    /// single-axis tilted chamfer/draft/angled-plane face) with its normal pointing **inward**
    /// (`-face.normal`) so `HoleWizard` drills strictly perpendicular into the solid.
    ///
    /// Returns `Err(...)` when the planar face has a compound tilt that `PlaneRef` cannot
    /// represent within `< 2.5 deg` (`dot >= 0.999`), preventing off-axis or floating holes.
    pub fn try_hole_plane_from_face(face: &hainbuch_kernel::FaceInfo) -> Result<PlaneRef, String> {
        let nx = -(face.normal[0] as f64);
        let ny = -(face.normal[1] as f64);
        let nz = -(face.normal[2] as f64);
        let nlen = (nx * nx + ny * ny + nz * nz).sqrt();
        let drill = if nlen > 1e-9 {
            [nx / nlen, ny / nlen, nz / nlen]
        } else {
            [0.0, -1.0, 0.0]
        };

        let [cx, cy, cz] = face.centroid_world_f64();

        type HolePlaneCandidate = ((i64, f64), BasePlane, f64, f64, f64);
        let mut best: Option<HolePlaneCandidate> = None;
        for bp in BasePlane::ALL_SIX {
            let bf = bp.frame();
            let dn = drill[0] * bf.normal[0] + drill[1] * bf.normal[1] + drill[2] * bf.normal[2];
            if dn <= 0.02 {
                continue;
            }
            let dv = drill[0] * bf.v_axis[0] + drill[1] * bf.v_axis[1] + drill[2] * bf.v_axis[2];
            let angle_deg = (-dv).atan2(dn).to_degrees();
            let rot_n = PlaneRef::with_angle(bp, 0.0, angle_deg).to_frame().normal;
            let align = rot_n[0] * drill[0] + rot_n[1] * drill[1] + rot_n[2] * drill[2];
            let denom = bf.normal[0] * rot_n[0] + bf.normal[1] * rot_n[1] + bf.normal[2] * rot_n[2];
            if denom.abs() <= 0.02 {
                continue;
            }
            // PlaneRef::to_frame() applies .offset(offset_mm) along bp.normal BEFORE .rotated_around_u(angle_deg),
            // so origin = bp.normal * offset_mm and (centroid - origin) . rot_n == 0 => offset_mm = (centroid . rot_n) / (bp.normal . rot_n).
            let offset_mm = (cx * rot_n[0] + cy * rot_n[1] + cz * rot_n[2]) / denom;
            if !offset_mm.is_finite() || offset_mm.abs() > 1_000_000.0 {
                continue;
            }
            let align_rank = (align * 1e7).round() as i64;
            let take = match best {
                None => true,
                Some(((best_rank, best_dn), _, _, _, _)) => {
                    align_rank > best_rank || (align_rank == best_rank && dn > best_dn)
                }
            };
            if take {
                best = Some(((align_rank, dn), bp, offset_mm, angle_deg, align));
            }
        }

        if let Some((_, best_base, offset_mm, angle_deg, align)) = best {
            if align >= 0.999 {
                let clean_off = (offset_mm * 10_000.0).round() / 10_000.0;
                let clean_ang = if angle_deg.abs() < 1e-4 {
                    0.0
                } else {
                    (angle_deg * 10_000.0).round() / 10_000.0
                };
                return Ok(PlaneRef::with_angle(best_base, clean_off, clean_ang));
            }
        }

        Err(format!(
            "Flaeche F{} ist mehrachsig geneigt - bitte 'Skizze auf Flaeche' + 'Linear ausgetragener Schnitt' fuer diese Raumlage verwenden.",
            face.id
        ))
    }

    /// Projects an exact `f64` world point (mm) onto `plane`'s local `(u, v)` coordinates without
    /// snap rounding, preserving sub-micron precision even at `250,000+ mm` / `750,000+ mm`.
    pub fn project_world_onto_plane_exact(plane: PlaneRef, world_pt: [f64; 3]) -> (f64, f64) {
        let frame = plane.to_frame();
        let rx = world_pt[0] - frame.origin[0];
        let ry = world_pt[1] - frame.origin[1];
        let rz = world_pt[2] - frame.origin[2];
        let u = rx * frame.u_axis[0] + ry * frame.u_axis[1] + rz * frame.u_axis[2];
        let v = rx * frame.v_axis[0] + ry * frame.v_axis[1] + rz * frame.v_axis[2];
        (u, v)
    }

    fn project_world_onto_plane(
        plane: PlaneRef,
        world_pt: [f64; 3],
        fine_snap: bool,
    ) -> (f64, f64) {
        let (u, v) = Self::project_world_onto_plane_exact(plane, world_pt);
        let step = if fine_snap { 0.1 } else { 0.5 };
        let su = ((u / step).round() * step * 1000.0).round() / 1000.0;
        let sv = ((v / step).round() * step * 1000.0).round() / 1000.0;
        (su, sv)
    }

    /// Step 1 of 2: selects a planar 3D face for `HoleWizard` and advances to `PlacePoint`.
    pub fn select_hole_face(&mut self, face: &hainbuch_kernel::FaceInfo) -> Result<String, String> {
        if !face.is_planar {
            return Err(format!(
                "Flaeche F{} ist nicht planar - bitte eine ebene 3D-Flaeche fuer die Bohrung anklicken.",
                face.id
            ));
        }
        let pl = Self::try_hole_plane_from_face(face)?;
        let (cx, cy) = Self::project_world_onto_plane(pl, face.centroid_world_f64(), false);
        if let FeatureKind::HoleWizard {
            plane, x_mm, y_mm, ..
        } = &mut self.kind
        {
            *plane = pl;
            *x_mm = cx;
            *y_mm = cy;
            self.hole_pick_stage = Some(HolePickStage::PlacePoint { face_id: face.id });
            self.hole_hover_world = None;
            self.preview_mesh = None;
            self.preview_error = None;
            self.preview_dirty = false;
            return Ok(format!(
                "Bohrung Schritt 2/2: Flaeche F{} ({}) gewaehlt - jetzt Punkt auf der Flaeche anklicken",
                face.id,
                pl.base.short_label()
            ));
        }
        Err("Aktiver Befehl ist kein Bohrungsassistent.".into())
    }

    /// Projects an exact `f64` 3D cursor position onto the active `HoleWizard` plane's local `(x_mm, y_mm)`.
    pub fn project_hole_point_local(
        &self,
        world_pt: [f64; 3],
        fine_snap: bool,
    ) -> Option<(f64, f64)> {
        if let FeatureKind::HoleWizard { plane, .. } = &self.kind {
            Some(Self::project_world_onto_plane(*plane, world_pt, fine_snap))
        } else {
            None
        }
    }

    /// Projects an exact `f64` 3D point onto the active `HoleWizard` plane without grid snapping.
    #[cfg(test)]
    pub fn project_hole_point_local_exact(&self, world_pt: [f64; 3]) -> Option<(f64, f64)> {
        if let FeatureKind::HoleWizard { plane, .. } = &self.kind {
            Some(Self::project_world_onto_plane_exact(*plane, world_pt))
        } else {
            None
        }
    }

    /// Step 2 of 2: places (or repositions) the hole center at the clicked exact `f64` 3D point on the target face.
    pub fn place_hole_point(
        &mut self,
        world_pt: [f64; 3],
        fine_snap: bool,
    ) -> Result<(f64, f64), String> {
        let Some((u, v)) = self.project_hole_point_local(world_pt, fine_snap) else {
            return Err("Aktiver Befehl ist kein Bohrungsassistent.".into());
        };
        let face_id = match self.hole_pick_stage {
            Some(HolePickStage::PlacePoint { face_id })
            | Some(HolePickStage::PointPlaced { face_id }) => face_id,
            _ => 0,
        };
        if let FeatureKind::HoleWizard { x_mm, y_mm, .. } = &mut self.kind {
            *x_mm = u;
            *y_mm = v;
            self.hole_pick_stage = Some(HolePickStage::PointPlaced { face_id });
            self.preview_dirty = true;
            self.has_initial_preview = false;
            return Ok((u, v));
        }
        Err("Aktiver Befehl ist kein Bohrungsassistent.".into())
    }

    /// Returns to Step 1 (`SelectFace`) so the user can choose a different planar 3D face.
    pub fn reset_hole_face_selection(&mut self) {
        if self.cmd_type == PendingFeatureType::HoleWizard {
            self.hole_pick_stage = Some(HolePickStage::SelectFace);
            self.hole_hover_world = None;
            self.preview_mesh = None;
            self.preview_error = None;
            self.preview_dirty = false;
        }
    }

    /// Active `PlaneFrame` of a pending `HoleWizard`.
    pub fn hole_plane_frame(&self) -> Option<PlaneFrame> {
        if let FeatureKind::HoleWizard { plane, .. } = self.kind {
            Some(plane.to_frame())
        } else {
            None
        }
    }

    /// Current exact `f64` 3D world-space center of a pending `HoleWizard` on its plane.
    pub fn hole_center_world(&self) -> Option<[f64; 3]> {
        if let FeatureKind::HoleWizard {
            plane, x_mm, y_mm, ..
        } = self.kind
        {
            let f = plane.to_frame();
            Some([
                f.origin[0] + x_mm * f.u_axis[0] + y_mm * f.v_axis[0],
                f.origin[1] + x_mm * f.u_axis[1] + y_mm * f.v_axis[1],
                f.origin[2] + x_mm * f.u_axis[2] + y_mm * f.v_axis[2],
            ])
        } else {
            None
        }
    }

    /// Hole bore diameter and outer (counterbore/countersink) diameter in mm for 3D cursor target ring.
    pub fn hole_preview_diameters_mm(&self) -> Option<(f64, f64)> {
        if let FeatureKind::HoleWizard {
            diameter_mm,
            counterbore_dia_mm,
            countersink_dia_mm,
            ..
        } = self.kind
        {
            let outer = diameter_mm.max(counterbore_dia_mm).max(countersink_dia_mm);
            Some((diameter_mm, outer))
        } else {
            None
        }
    }

    /// Returns the cached live 3D preview `PlaneFrame` without re-evaluating OCCT per frame.
    pub fn cached_ref_plane_frame(&self) -> Option<PlaneFrame> {
        if !self.preview_enabled {
            return None;
        }
        self.preview_plane_frame
    }

    pub fn ghost_color(&self) -> [f32; 4] {
        let subtractive = self.cmd_type.is_subtractive()
            || matches!(self.kind, FeatureKind::TextEngrave { emboss: false, .. });
        if subtractive {
            [0.92, 0.24, 0.22, 0.42]
        } else {
            [0.14, 0.72, 0.46, 0.42]
        }
    }

    /// Synchronizes viewport multi-selection (edges or faces) into edge/face-based commands.
    pub fn sync_viewport_selection(&mut self, edges: &[u32], faces: &[u32], mesh: &RenderMesh) {
        match &mut self.kind {
            FeatureKind::Fillet { edge_ids, .. }
            | FeatureKind::Chamfer { edge_ids, .. }
            | FeatureKind::AsymmetricChamfer { edge_ids, .. } => {
                if *edge_ids != edges {
                    *edge_ids = edges.to_vec();
                    self.preview_dirty = true;
                }
            }
            FeatureKind::Shell {
                remove_face_ids,
                face_signatures,
                ..
            } => {
                if *remove_face_ids != faces {
                    *remove_face_ids = faces.to_vec();
                    *face_signatures = faces
                        .iter()
                        .filter_map(|&fid| mesh.faces.iter().find(|f| f.id == fid))
                        .map(FaceSignature::from)
                        .collect();
                    self.preview_dirty = true;
                }
            }
            FeatureKind::RefPlane {
                definition:
                    Some(RefPlaneDef::ParallelToFace {
                        face_id,
                        face_signature,
                        ..
                    }),
                ..
            } => {
                if let Some(&fid) = faces.last() {
                    if fid != *face_id {
                        if let Some(fm) = mesh.faces.iter().find(|f| f.id == fid && f.is_planar) {
                            *face_id = fid;
                            *face_signature = FaceSignature::from(fm);
                            self.preview_dirty = true;
                        }
                    }
                }
            }
            FeatureKind::RefPlane {
                definition:
                    Some(RefPlaneDef::MidplaneBetweenFaces {
                        face1_id,
                        face1_signature,
                        face2_id,
                        face2_signature,
                    }),
                ..
            } => {
                let planar: Vec<_> = faces
                    .iter()
                    .filter_map(|&fid| mesh.faces.iter().find(|f| f.id == fid && f.is_planar))
                    .collect();
                if planar.len() >= 2 {
                    let f1 = planar[planar.len() - 2];
                    let f2 = planar[planar.len() - 1];
                    if *face1_id != f1.id || *face2_id != f2.id {
                        *face1_id = f1.id;
                        *face1_signature = FaceSignature::from(f1);
                        *face2_id = f2.id;
                        *face2_signature = FaceSignature::from(f2);
                        self.preview_dirty = true;
                    }
                }
            }
            FeatureKind::RefPlane {
                definition:
                    Some(RefPlaneDef::TangentToCylinder {
                        face_id,
                        face_signature,
                        ..
                    }),
                ..
            } => {
                if let Some(&fid) = faces.last() {
                    if fid != *face_id {
                        if let Some(fm) =
                            mesh.faces.iter().find(|f| f.id == fid && f.is_cylindrical)
                        {
                            *face_id = fid;
                            *face_signature = FaceSignature::from(fm);
                            self.preview_dirty = true;
                        }
                    }
                }
            }
            FeatureKind::Thread {
                face_id,
                face_signature,
                designation,
                nominal_dia_mm,
                pitch_mm,
                length_mm,
                is_internal,
                ..
            } => {
                if let Some(&fid) = faces.last() {
                    if fid != *face_id {
                        if let Some(fm) =
                            mesh.faces.iter().find(|f| f.id == fid && f.is_cylindrical)
                        {
                            *face_id = fid;
                            *face_signature = Some(FaceSignature::from(fm));
                            *is_internal = fm.is_internal;
                            let dia = fm.radius_mm * 2.0;
                            if let Some((_, _, t_min, t_max)) =
                                cylinder_face_axial_interval(fm, mesh)
                            {
                                let span = (t_max - t_min).abs();
                                if span > 1.0 {
                                    *length_mm = (span * 10.0).round() / 10.0;
                                }
                            }
                            let matched = if fm.is_internal {
                                match_internal_core_diameter(dia, 0.25)
                                    .or_else(|| match_external_nominal_diameter(dia, 0.25))
                            } else {
                                match_external_nominal_diameter(dia, 0.35)
                            };
                            if let Some(spec) = matched {
                                *designation = spec.designation.to_string();
                                *nominal_dia_mm = spec.nominal_dia_mm;
                                *pitch_mm = spec.pitch_mm;
                            }
                            self.preview_dirty = true;
                        }
                    }
                }
            }
            FeatureKind::Knurl {
                face_id,
                face_signature,
                length_mm,
                ..
            } => {
                if let Some(&fid) = faces.last() {
                    if fid != *face_id {
                        if let Some(fm) =
                            mesh.faces.iter().find(|f| f.id == fid && f.is_cylindrical)
                        {
                            *face_id = fid;
                            *face_signature = Some(FaceSignature::from(fm));
                            if let Some((_, _, t_min, t_max)) =
                                cylinder_face_axial_interval(fm, mesh)
                            {
                                let span = (t_max - t_min).abs();
                                if span > 1.0 {
                                    *length_mm = (span * 10.0).round() / 10.0;
                                }
                            }
                            self.preview_dirty = true;
                        }
                    }
                }
            }
            FeatureKind::Groove {
                face_id,
                face_signature,
                is_internal,
                ..
            } => {
                if let Some(&fid) = faces.last() {
                    if fid != *face_id {
                        if let Some(fm) =
                            mesh.faces.iter().find(|f| f.id == fid && f.is_cylindrical)
                        {
                            *face_id = fid;
                            *face_signature = Some(FaceSignature::from(fm));
                            *is_internal = fm.is_internal;
                            self.preview_dirty = true;
                        }
                    }
                }
            }
            FeatureKind::DeleteFace {
                face_ids,
                face_signatures,
            } => {
                if !faces.is_empty() && *face_ids != faces {
                    *face_ids = faces.to_vec();
                    *face_signatures = faces
                        .iter()
                        .filter_map(|&fid| mesh.faces.iter().find(|f| f.id == fid))
                        .map(FaceSignature::from)
                        .collect();
                    self.preview_dirty = true;
                }
            }
            FeatureKind::MoveFace {
                face_id,
                face_signature,
                ..
            } => {
                if let Some(&fid) = faces.last() {
                    if fid != *face_id {
                        if let Some(fm) = mesh
                            .faces
                            .iter()
                            .find(|f| f.id == fid && (f.is_planar || f.is_cylindrical))
                        {
                            *face_id = fid;
                            *face_signature = Some(FaceSignature::from(fm));
                            self.preview_dirty = true;
                        }
                    }
                }
            }
            FeatureKind::SplitFace {
                face_id,
                face_signature,
                ..
            } => {
                if let Some(&fid) = faces.last() {
                    if fid != *face_id {
                        if let Some(fm) = mesh.faces.iter().find(|f| f.id == fid) {
                            *face_id = fid;
                            *face_signature = Some(FaceSignature::from(fm));
                            self.preview_dirty = true;
                        }
                    }
                }
            }
            FeatureKind::TextEngrave {
                face_id,
                face_signature,
                ..
            } => {
                if let Some(&fid) = faces.last() {
                    if *face_id != Some(fid) {
                        if let Some(fm) = mesh.faces.iter().find(|f| f.id == fid && f.is_planar) {
                            *face_id = Some(fid);
                            *face_signature = Some(FaceSignature::from(fm));
                            self.preview_dirty = true;
                        }
                    }
                }
            }
            FeatureKind::ThickenSurface {
                face_id,
                face_signature,
                ..
            }
            | FeatureKind::SurfaceExtend {
                face_id,
                face_signature,
                ..
            } => {
                if let Some(&fid) = faces.last() {
                    if fid != *face_id || face_signature.is_none() {
                        if let Some(fm) = mesh.faces.iter().find(|f| f.id == fid) {
                            *face_id = fid;
                            *face_signature = Some(FaceSignature::from(fm));
                            self.preview_dirty = true;
                        }
                    }
                }
            }
            _ => {}
        }
    }

    /// Recomputes live 3D Ghost Preview mesh or cached `RefPlane` frame ONLY when `preview_dirty`
    /// is true, with a 60ms debounce cooldown during rapid slider/gizmo dragging and an internal
    /// incremental `RebuildCache` (never mutates `doc`, never cold-rebuilds upstream features!).
    ///
    /// Returns `true` if a debounced preview rebuild is still pending (caller should schedule a short repaint).
    pub fn update_preview_if_needed(
        &mut self,
        doc: &PartDocument,
        resolved_planes: &[ResolvedRefPlane],
        solid: Option<&BrepSolid>,
        existing_mesh: Option<&RenderMesh>,
    ) -> bool {
        if !self.preview_enabled {
            self.preview_mesh = None;
            self.preview_plane_frame = None;
            self.dirty_since = None;
            return false;
        }
        if !self.preview_dirty {
            self.dirty_since = None;
            return false;
        }

        // RefPlane preview is pure O(1) frame math - always update immediately with zero lag
        if let FeatureKind::RefPlane {
            plane, definition, ..
        } = &self.kind
        {
            self.preview_dirty = false;
            self.dirty_since = None;
            self.preview_error = None;
            self.preview_mesh = None;
            self.has_initial_preview = true;
            self.preview_plane_frame = match definition {
                Some(def) => def.resolve_preview_with_mesh(resolved_planes, solid, existing_mesh),
                None => Some(plane.to_frame()),
            };
            if self.preview_plane_frame.is_none() {
                self.preview_error =
                    Some("Ebene nicht aufloesbar (Flaeche/Zylinder/Punkte/Eltern pruefen)".into());
            }
            return false;
        }

        // RefAxis / RefPoint preview is non-mesh metadata - validate cleanly in O(1)
        if let FeatureKind::RefAxis { direction, .. } = &self.kind {
            self.preview_dirty = false;
            self.dirty_since = None;
            self.preview_mesh = None;
            self.preview_plane_frame = None;
            self.has_initial_preview = true;
            let len_sq = direction[0] * direction[0]
                + direction[1] * direction[1]
                + direction[2] * direction[2];
            self.preview_error = if len_sq < 1e-12 {
                Some("Richtungsvektor darf nicht (0, 0, 0) sein".into())
            } else {
                None
            };
            return false;
        }
        if matches!(self.kind, FeatureKind::RefPoint { .. }) {
            self.preview_dirty = false;
            self.dirty_since = None;
            self.preview_mesh = None;
            self.preview_plane_frame = None;
            self.preview_error = None;
            self.has_initial_preview = true;
            return false;
        }
        if let FeatureKind::Sketch3D { sketch } = &self.kind {
            self.preview_dirty = false;
            self.dirty_since = None;
            self.preview_mesh = None;
            self.preview_plane_frame = None;
            self.has_initial_preview = true;
            let polylines = sketch.sample_spine_polylines(24);
            self.preview_error = if polylines.is_empty() {
                Some("3D-Skizze enthaelt keine gueltige 3D-Leitkurve (Parameter pruefen)".into())
            } else {
                None
            };
            return false;
        }

        // 60ms debounce for interactive dragging after initial preview has rendered
        if self.has_initial_preview {
            let now = Instant::now();
            match self.dirty_since {
                None => {
                    self.dirty_since = Some(now);
                    return true;
                }
                Some(t0) if now.duration_since(t0) < PREVIEW_DEBOUNCE => {
                    return true;
                }
                Some(_) => {}
            }
        }

        self.preview_dirty = false;
        self.dirty_since = None;
        self.preview_error = None;
        self.preview_warning = None;
        self.preview_failure_report = None;
        self.has_initial_preview = true;

        if let FeatureKind::Shell {
            remove_face_ids, ..
        } = &self.kind
        {
            if remove_face_ids.is_empty() {
                self.preview_mesh = None;
                self.preview_plane_frame = None;
                self.preview_error = Some(
                    "Bitte mindestens 1 Oeffnungsflaeche im 3D-Viewport anklicken (kein automatischer Fallback)"
                        .into(),
                );
                return false;
            }
        }

        if let FeatureKind::DeleteFace { face_ids, .. } = &self.kind {
            if face_ids.is_empty() {
                self.preview_mesh = None;
                self.preview_plane_frame = None;
                self.preview_error = Some(
                    "Bitte mindestens 1 Flaeche im 3D-Viewport zum Loeschen auswaehlen (kein automatischer Fallback)"
                        .into(),
                );
                return false;
            }
        }
        if let FeatureKind::MoveFace {
            face_id, offset_mm, ..
        } = &self.kind
        {
            if *face_id == 0 {
                self.preview_mesh = None;
                self.preview_plane_frame = None;
                self.preview_error = Some(
                    "Bitte eine planare oder zylindrische Flaeche im 3D-Viewport auswaehlen (kein automatischer Fallback)"
                        .into(),
                );
                return false;
            }
            if !offset_mm.is_finite() || offset_mm.abs() < 1e-4 {
                self.preview_mesh = None;
                self.preview_plane_frame = None;
                self.preview_error = Some("Versatz muss ungleich 0 mm sein".into());
                return false;
            }
        }
        if let FeatureKind::SplitFace { face_id, .. } = &self.kind {
            if *face_id == 0 {
                self.preview_mesh = None;
                self.preview_plane_frame = None;
                self.preview_error = Some(
                    "Bitte eine 3D-Flaeche zum Teilen auswaehlen (kein automatischer Fallback)"
                        .into(),
                );
                return false;
            }
        }
        if let FeatureKind::ThickenSurface {
            face_id,
            thickness_mm,
            ..
        } = &self.kind
        {
            if *face_id == 0 {
                self.preview_mesh = None;
                self.preview_plane_frame = None;
                self.preview_error =
                    Some("Bitte eine 3D-Flaeche zum Aufdicken im Viewport auswaehlen.".into());
                return false;
            }
            if !thickness_mm.is_finite() || *thickness_mm <= 1e-4 {
                self.preview_mesh = None;
                self.preview_plane_frame = None;
                self.preview_error = Some("Wanddicke muss > 0,0001 mm sein.".into());
                return false;
            }
        }
        if let FeatureKind::SheetMetal { part } = &self.kind {
            if let Err(err) = hainbuch_core::sheet_metal::validate_sheet_metal_part(part) {
                self.preview_mesh = None;
                self.preview_plane_frame = None;
                self.preview_error = Some(err);
                return false;
            }
        }
        if let FeatureKind::FillPatch {
            boundary_3d,
            thickness_mm,
        } = &self.kind
        {
            if boundary_3d.len() < 3 {
                self.preview_mesh = None;
                self.preview_plane_frame = None;
                self.preview_error = Some("Randkurve benoetigt mindestens 3 3D-Eckpunkte.".into());
                return false;
            }
            if !thickness_mm.is_finite() || *thickness_mm <= 1e-4 {
                self.preview_mesh = None;
                self.preview_plane_frame = None;
                self.preview_error = Some("Patch-Dicke muss > 0,0001 mm sein.".into());
                return false;
            }
        }

        self.preview_plane_frame = None;
        self.preview_heal_report = None;

        // Fast direct-editing & DeepHeal live ghost preview directly on the active B-Rep solid
        if let Some(s) = solid {
            match &self.kind {
                FeatureKind::DeleteFace { face_ids, .. } => {
                    match s.delete_faces(face_ids) {
                        Ok(res) => {
                            let m = res.tessellate(0.28, 0.35);
                            if !m.positions.is_empty() {
                                self.preview_mesh = Some(Arc::new(m));
                                self.preview_revision = self.preview_revision.wrapping_add(1);
                            } else {
                                self.preview_mesh = None;
                            }
                        }
                        Err(e) => {
                            self.preview_error = Some(e.to_string());
                            self.preview_mesh = None;
                        }
                    }
                    return false;
                }
                FeatureKind::MoveFace {
                    face_id, offset_mm, ..
                } => {
                    match s.move_face(*face_id, *offset_mm) {
                        Ok(res) => {
                            let m = res.tessellate(0.28, 0.35);
                            if !m.positions.is_empty() {
                                self.preview_mesh = Some(Arc::new(m));
                                self.preview_revision = self.preview_revision.wrapping_add(1);
                            } else {
                                self.preview_mesh = None;
                            }
                        }
                        Err(e) => {
                            self.preview_error = Some(e.to_string());
                            self.preview_mesh = None;
                        }
                    }
                    return false;
                }
                FeatureKind::SplitFace {
                    face_id,
                    plane,
                    plane_feature_id,
                    ..
                } => {
                    let frame = if let Some(pid) = plane_feature_id {
                        match resolved_planes.iter().find(|p| p.feature_id == Some(*pid)) {
                            Some(rp) => rp.frame,
                            None => {
                                self.preview_error =
                                    Some(format!("Bezugsebene #{pid} nicht aufgeloest"));
                                self.preview_mesh = None;
                                return false;
                            }
                        }
                    } else {
                        plane.to_frame()
                    };
                    match s.split_face(*face_id, &frame) {
                        Ok(res) => {
                            let m = res.tessellate(0.28, 0.35);
                            if !m.positions.is_empty() {
                                self.preview_mesh = Some(Arc::new(m));
                                self.preview_revision = self.preview_revision.wrapping_add(1);
                            } else {
                                self.preview_mesh = None;
                            }
                        }
                        Err(e) => {
                            self.preview_error = Some(e.to_string());
                            self.preview_mesh = None;
                        }
                    }
                    return false;
                }
                FeatureKind::DeepHeal => {
                    match s.deep_heal() {
                        Ok((healed, report)) => {
                            self.preview_heal_report = Some(report);
                            let m = healed.tessellate(0.28, 0.35);
                            if !m.positions.is_empty() {
                                self.preview_mesh = Some(Arc::new(m));
                                self.preview_revision = self.preview_revision.wrapping_add(1);
                            } else {
                                self.preview_mesh = None;
                            }
                        }
                        Err(e) => {
                            self.preview_error = Some(e.to_string());
                            self.preview_mesh = None;
                        }
                    }
                    return false;
                }
                _ => {}
            }
        }

        if matches!(
            self.hole_pick_stage,
            Some(HolePickStage::SelectFace | HolePickStage::PlacePoint { .. })
        ) {
            self.preview_dirty = false;
            self.preview_mesh = None;
            self.preview_error = None;
            self.preview_warning = None;
            self.preview_failure_report = None;
            return false;
        }

        let mut scratch = doc.clone();
        // Match AsyncPreviewWorker & commit: preserve active rollback bar position when rolled back!
        let fid = if let Some(rb) = scratch.rollback_count {
            let insert_idx = rb.min(scratch.features.len());
            let new_fid = scratch.push_feature(self.name.clone(), self.kind.clone());
            if let Some(node) = scratch.features.pop() {
                scratch.features.insert(insert_idx, node);
            }
            scratch.rollback_count = Some(insert_idx + 1);
            new_fid
        } else {
            scratch.push_feature(self.name.clone(), self.kind.clone())
        };
        let out = scratch.rebuild_incremental(&mut self.rebuild_cache, 0.28);
        self.preview_heal_report = out.last_heal_report;
        let err_diag = out
            .diagnostics
            .iter()
            .filter(|d| d.feature_id == fid && d.severity == hainbuch_core::eval::Severity::Error)
            .max_by_key(|d| usize::from(d.failure_report.is_some()));
        let warn_diag = out
            .diagnostics
            .iter()
            .find(|d| d.feature_id == fid && d.severity != hainbuch_core::eval::Severity::Error);
        if let Some(diag) = err_diag {
            self.preview_error = Some(diag.message.clone());
            self.preview_warning = None;
            self.preview_failure_report = diag.failure_report.clone();
            self.preview_mesh = None;
        } else {
            self.preview_error = None;
            if let Some(wdiag) = warn_diag {
                self.preview_warning = Some(wdiag.message.clone());
                self.preview_failure_report = wdiag.failure_report.clone();
            } else {
                self.preview_warning = None;
                self.preview_failure_report = None;
            }
            if !out.mesh.positions.is_empty() {
                self.preview_mesh = Some(Arc::new(out.mesh));
                self.preview_revision = self.preview_revision.wrapping_add(1);
            } else {
                self.preview_mesh = None;
            }
        }
        false
    }

    /// Non-blocking asynchronous 3D feature preview dispatcher for the 60 FPS interactive UI loop.
    ///
    /// Fast `O(1)` previews (`RefPlane`, `RefAxis`, `RefPoint`, `Sketch3D`) and input validation
    /// complete immediately without spawning work, while all OCCT B-Rep rebuilds run on a dedicated
    /// reusable [`crate::commands::preview_worker::AsyncPreviewWorker`] with latest-wins coalescing
    /// and instant cancellation. Returns `true` while a debounced or background preview is active.
    pub fn poll_or_dispatch_async_preview(
        &mut self,
        doc: &PartDocument,
        resolved_planes: &[ResolvedRefPlane],
        solid: Option<&BrepSolid>,
        existing_mesh: Option<&RenderMesh>,
    ) -> bool {
        // 1. Always check busy BEFORE polling (linearizable with publish-then-clear-busy in worker)
        //    so a finished job can never slip between `poll_result()` and `is_preview_computing()`.
        let mut harvested = false;
        let still_busy = self.is_preview_computing();
        if let Some(ref worker) = self.async_worker {
            if let Some(res) = worker.poll_result() {
                harvested = true;
                self.preview_elapsed_ms = res.elapsed_ms;
                self.preview_heal_report = res.heal_report;
                self.preview_error = res.error;
                self.preview_warning = res.warning;
                self.preview_failure_report = res.failure_report;
                if let Some(m) = res.mesh {
                    self.preview_mesh = Some(m);
                    self.preview_revision = self.preview_revision.wrapping_add(1);
                } else {
                    self.preview_mesh = None;
                }
            }
        }

        if !self.preview_enabled {
            self.cancel_preview();
            self.preview_mesh = None;
            self.preview_plane_frame = None;
            self.preview_warning = None;
            self.preview_failure_report = None;
            self.dirty_since = None;
            return false;
        }

        if !self.preview_dirty {
            self.dirty_since = None;
            return if harvested {
                self.is_preview_computing()
            } else {
                still_busy || self.is_preview_computing()
            };
        }

        // 2. Instant O(1) metadata/plane previews & prerequisite validation stay immediate
        let is_instant = matches!(
            self.kind,
            FeatureKind::RefPlane { .. }
                | FeatureKind::RefAxis { .. }
                | FeatureKind::RefPoint { .. }
                | FeatureKind::Sketch3D { .. }
        ) || matches!(
            self.hole_pick_stage,
            Some(HolePickStage::SelectFace | HolePickStage::PlacePoint { .. })
        ) || match &self.kind {
            FeatureKind::Shell {
                remove_face_ids, ..
            } => remove_face_ids.is_empty(),
            FeatureKind::DeleteFace { face_ids, .. } => face_ids.is_empty(),
            FeatureKind::MoveFace {
                face_id, offset_mm, ..
            } => *face_id == 0 || !offset_mm.is_finite() || offset_mm.abs() < 1e-4,
            FeatureKind::SplitFace { face_id, .. } => *face_id == 0,
            FeatureKind::ThickenSurface {
                face_id,
                thickness_mm,
                ..
            } => *face_id == 0 || !thickness_mm.is_finite() || *thickness_mm <= 1e-4,
            FeatureKind::FillPatch {
                boundary_3d,
                thickness_mm,
            } => boundary_3d.len() < 3 || !thickness_mm.is_finite() || *thickness_mm <= 1e-4,
            FeatureKind::SheetMetal { part } => {
                hainbuch_core::sheet_metal::validate_sheet_metal_part(part).is_err()
            }
            _ => false,
        };
        if is_instant {
            // Cancel any superseded background worker job WITHOUT clearing `preview_dirty` so
            // `update_preview_if_needed` actually runs the instant plane/validation update!
            if let Some(ref mut worker) = self.async_worker {
                worker.cancel_current();
            }
            self.dirty_since = None;
            return self.update_preview_if_needed(doc, resolved_planes, solid, existing_mesh);
        }

        // 3. 60ms debounce during continuous slider/gizmo drag after first preview
        if self.has_initial_preview {
            let now = Instant::now();
            match self.dirty_since {
                None => {
                    self.dirty_since = Some(now);
                    return true;
                }
                Some(t0) if now.duration_since(t0) < PREVIEW_DEBOUNCE => {
                    return true;
                }
                Some(_) => {}
            }
        }

        self.preview_dirty = false;
        self.dirty_since = None;
        self.has_initial_preview = true;
        self.preview_plane_frame = None;
        self.preview_failure_report = None;

        // 4. Dispatch non-blocking OCCT rebuild to reusable background worker (cancels any superseded preview!)
        let worker = self
            .async_worker
            .get_or_insert_with(crate::commands::preview_worker::AsyncPreviewWorker::new);
        let _ = worker.submit(doc.clone(), self.name.clone(), self.kind.clone());
        true
    }

    /// Cancels any active or queued background preview job immediately (< 1 us).
    pub fn cancel_preview(&mut self) {
        if let Some(ref mut worker) = self.async_worker {
            worker.cancel_current();
        }
        self.preview_dirty = false;
        self.dirty_since = None;
    }

    /// Returns `true` while an asynchronous OCCT preview rebuild is currently running.
    pub fn is_preview_computing(&self) -> bool {
        self.async_worker
            .as_ref()
            .is_some_and(crate::commands::preview_worker::AsyncPreviewWorker::is_busy)
    }

    /// Validates strict face / parameter prerequisites before committing to the document.
    pub fn validate_before_commit(&self) -> Result<(), String> {
        if let Some(stage) = self.hole_pick_stage {
            match stage {
                HolePickStage::SelectFace => {
                    return Err(
                        "Bohrung Schritt 1/2: Bitte zuerst eine ebene Ziel-Flaeche im 3D-Viewport anklicken."
                            .into(),
                    );
                }
                HolePickStage::PlacePoint { face_id } => {
                    return Err(format!(
                        "Bohrung Schritt 2/2: Bitte noch den Bohrungspunkt auf Flaeche F{face_id} mit der Maus anklicken."
                    ));
                }
                HolePickStage::PointPlaced { .. } => {}
            }
        }
        match &self.kind {
            FeatureKind::Shell {
                remove_face_ids, ..
            } if remove_face_ids.is_empty() => Err(
                "Wandstaerke (Shell) erfordert mindestens 1 ausgewaehlte Oeffnungsflaeche im 3D-Viewport."
                    .into(),
            ),
            FeatureKind::DeleteFace { face_ids, .. } if face_ids.is_empty() => Err(
                "Flaeche loeschen erfordert mindestens 1 ausgewaehlte Flaeche im 3D-Viewport."
                    .into(),
            ),
            FeatureKind::MoveFace {
                face_id, offset_mm, ..
            } => {
                if *face_id == 0 {
                    return Err(
                        "Flaeche verschieben erfordert eine ausgewaehlte Flaeche im 3D-Viewport."
                            .into(),
                    );
                }
                if !offset_mm.is_finite() || offset_mm.abs() < 1e-4 {
                    return Err("Flaeche verschieben: Versatz darf nicht 0 mm sein.".into());
                }
                Ok(())
            }
            FeatureKind::SplitFace { face_id, .. } if *face_id == 0 => Err(
                "Flaeche teilen erfordert eine ausgewaehlte Flaeche im 3D-Viewport.".into(),
            ),
            FeatureKind::Sketch3D { sketch } if sketch.sample_spine_polylines(12).is_empty() => {
                Err("3D-Skizze erfordert mindestens eine gueltige 3D-Kurve (Helix, Spline oder Linienzug).".into())
            }
            FeatureKind::SheetMetal { part } => {
                hainbuch_core::sheet_metal::validate_sheet_metal_part(part)
            }
            FeatureKind::TextEngrave {
                text,
                height_mm,
                depth_mm,
                ..
            } => {
                if text.trim().is_empty() {
                    return Err("3D-Gravur: Bitte einen Gravurtext eingeben.".into());
                }
                if !height_mm.is_finite() || !(1.0..=500.0).contains(height_mm) {
                    return Err("3D-Gravur: Texthoehe muss zwischen 1,0 und 500,0 mm liegen.".into());
                }
                if !depth_mm.is_finite() || !(0.05..=50.0).contains(depth_mm) {
                    return Err("3D-Gravur: Tiefe muss zwischen 0,05 und 50,0 mm liegen.".into());
                }
                Ok(())
            }
            FeatureKind::ThickenSurface {
                face_id,
                thickness_mm,
                ..
            } => {
                if *face_id == 0 {
                    return Err(
                        "Flaeche aufdicken erfordert eine ausgewaehlte 3D-Flaeche im Viewport."
                            .into(),
                    );
                }
                if !thickness_mm.is_finite() || *thickness_mm <= 1e-4 {
                    return Err("Flaeche aufdicken: Dicke muss > 0 mm sein.".into());
                }
                Ok(())
            }
            FeatureKind::FillPatch {
                boundary_3d,
                thickness_mm,
            } => {
                if boundary_3d.len() < 3 {
                    return Err(
                        "Flaeche fuellen erfordert mindestens 3 3D-Eckpunkte.".into(),
                    );
                }
                if !thickness_mm.is_finite() || *thickness_mm <= 1e-4 {
                    return Err("Flaeche fuellen: Dicke muss > 0 mm sein.".into());
                }
                Ok(())
            }
            _ => Ok(()),
        }
    }

    /// Commits this pending command into `ctrl` atomically with a single Undo snapshot,
    /// staging all feature creation, rollback-bar alignment, TNP binding, and OCCT B-Rep rebuild
    /// on a cloned candidate document first so any rebuild failure rolls back with ZERO mutation
    /// to `ctrl.doc`, `ctrl.undo`, `ctrl.redo_labels`, `ctrl.active_tx`, `ctrl.rebuild_cache`,
    /// or `ctrl.mesh`.
    pub fn commit(mut self, ctrl: &mut DocumentController) -> Result<FeatureId, String> {
        fn error_diag_identity(
            d: &hainbuch_core::FeatureDiagnostic,
        ) -> (FeatureId, String, Option<String>, String) {
            (
                d.feature_id,
                format!("{:?}", d.code),
                d.kernel_code.map(|kc| format!("{kc:?}")),
                d.message.clone(),
            )
        }

        self.validate_before_commit()?;
        // Stop any active background preview worker BEFORE touching OCCT on commit so the worker
        // never contends for `g_occt_kernel_mutex` during staged rebuild.
        self.cancel_preview();

        let prev_error_identities: std::collections::HashSet<_> = ctrl
            .diagnostics
            .iter()
            .filter(|d| d.severity == hainbuch_core::eval::Severity::Error)
            .map(error_diag_identity)
            .collect();

        let feature_label = format!("Feature: {}", self.name);
        let feature_name_for_err = self.name.clone();
        let mesh_ref = (!ctrl.mesh.faces.is_empty()).then_some(ctrl.mesh.as_ref());
        let mut candidate = ctrl.doc.clone();
        let prev_len = candidate.features.len();

        let fid = match self.kind {
            FeatureKind::DeleteFace {
                face_ids,
                face_signatures,
            } => {
                let id = candidate.add_delete_face(self.name, face_ids, mesh_ref);
                if !face_signatures.is_empty() {
                    if let Some(node) = candidate.feature_mut(id) {
                        if let FeatureKind::DeleteFace {
                            face_signatures: ref mut sigs,
                            ..
                        } = node.kind
                        {
                            if sigs.is_empty() {
                                *sigs = face_signatures;
                            }
                        }
                    }
                }
                id
            }
            FeatureKind::MoveFace {
                face_id,
                face_signature,
                offset_mm,
            } => {
                let id = candidate.add_move_face(self.name, face_id, offset_mm, mesh_ref);
                if let Some(sig) = face_signature {
                    if let Some(node) = candidate.feature_mut(id) {
                        if let FeatureKind::MoveFace {
                            face_signature: ref mut s,
                            ..
                        } = node.kind
                        {
                            if s.is_none() {
                                *s = Some(sig);
                            }
                        }
                    }
                }
                id
            }
            FeatureKind::SplitFace {
                face_id,
                face_signature,
                plane,
                plane_feature_id,
            } => {
                let id = candidate.add_split_face(self.name, face_id, plane, mesh_ref);
                if let Some(node) = candidate.feature_mut(id) {
                    if let FeatureKind::SplitFace {
                        face_signature: ref mut s,
                        plane_feature_id: ref mut pfid,
                        ..
                    } = node.kind
                    {
                        if s.is_none() {
                            *s = face_signature;
                        }
                        *pfid = plane_feature_id;
                    }
                }
                id
            }
            FeatureKind::DeepHeal => candidate.add_deep_heal(self.name),
            FeatureKind::Sketch3D { sketch } => candidate.add_sketch_3d(self.name, sketch),
            FeatureKind::SheetMetal { part } => candidate.add_sheet_metal(self.name, part),
            FeatureKind::TextEngrave {
                text,
                plane,
                plane_feature_id,
                face_id,
                face_signature,
                height_mm,
                depth_mm,
                spacing_mm,
                emboss,
            } => {
                let id = candidate.add_text_engrave(
                    self.name,
                    text,
                    plane,
                    plane_feature_id,
                    face_id,
                    height_mm,
                    depth_mm,
                    spacing_mm,
                    emboss,
                    mesh_ref,
                );
                if let Some(sig) = face_signature {
                    if let Some(node) = candidate.feature_mut(id) {
                        if let FeatureKind::TextEngrave {
                            face_signature: ref mut s,
                            ..
                        } = node.kind
                        {
                            if s.is_none() {
                                *s = Some(sig);
                            }
                        }
                    }
                }
                id
            }
            FeatureKind::ThickenSurface {
                face_id,
                face_signature,
                thickness_mm,
                both_sides,
            } => {
                let id = candidate.add_thicken_surface(
                    self.name,
                    face_id,
                    thickness_mm,
                    both_sides,
                    mesh_ref,
                );
                if let Some(sig) = face_signature {
                    if let Some(node) = candidate.feature_mut(id) {
                        if let FeatureKind::ThickenSurface {
                            face_signature: ref mut s,
                            ..
                        } = node.kind
                        {
                            if s.is_none() {
                                *s = Some(sig);
                            }
                        }
                    }
                }
                id
            }
            FeatureKind::FillPatch {
                boundary_3d,
                thickness_mm,
            } => candidate.add_fill_patch(self.name, boundary_3d, thickness_mm),
            FeatureKind::SurfaceKnit { tolerance_mm } => {
                candidate.add_surface_knit(self.name, tolerance_mm)
            }
            FeatureKind::RuledSurface {
                loop_a_3d,
                loop_b_3d,
                thickness_mm,
            } => candidate.add_ruled_surface(self.name, loop_a_3d, loop_b_3d, thickness_mm),
            FeatureKind::SurfaceTrim {
                plane_origin_mm,
                plane_normal,
            } => candidate.add_surface_trim(self.name, plane_origin_mm, plane_normal),
            FeatureKind::SurfaceExtend {
                face_id,
                face_signature,
                distance_mm,
            } => candidate.add_surface_extend(self.name, face_id, face_signature, distance_mm),
            FeatureKind::BoundaryPatchG2 {
                boundary_3d,
                interior_guides_3d,
                thickness_mm,
                support_face_id,
            } => candidate.push_feature(
                self.name,
                FeatureKind::BoundaryPatchG2 {
                    boundary_3d,
                    interior_guides_3d,
                    thickness_mm,
                    support_face_id,
                },
            ),
            FeatureKind::GuideLoft {
                start_loop_3d,
                end_loop_3d,
                guide_curve_3d,
                num_sections,
                twist_deg,
            } => candidate.add_guide_loft(
                self.name,
                start_loop_3d,
                end_loop_3d,
                guide_curve_3d,
                num_sections,
                twist_deg,
            ),
            FeatureKind::CurveDrivenPattern {
                curve_3d,
                count,
                align_tangent,
            } => candidate.add_curve_driven_pattern(self.name, curve_3d, count, align_tangent),
            FeatureKind::WeldmentFrame { spec } => candidate.add_weldment_frame(self.name, spec),
            FeatureKind::PipeRouting { spec } => candidate.add_pipe_routing(self.name, spec),
            other => candidate.push_feature(self.name, other),
        };
        // Align committed insertion position with sync & async preview when rollback bar is active:
        // unconditionally advance `rollback_count = Some(insert_idx + 1)` whenever rolled back
        // (including `rb == prev_len` end-of-tree and `rb == 0` on empty docs) so the newly
        // committed feature is never silently hidden behind the rollback bar.
        if let Some(rb) = candidate.rollback_count {
            let insert_idx = rb.min(prev_len);
            if let Some(cur_pos) = candidate.features.iter().position(|f| f.id == fid) {
                if cur_pos > insert_idx {
                    let node = candidate.features.remove(cur_pos);
                    candidate.features.insert(insert_idx, node);
                }
                candidate.rollback_count = Some(insert_idx + 1);
            }
        }
        candidate.auto_bind_tnp_for_feature(fid, &ctrl.tnp_registry);

        let deflection = ctrl.mesh_quality_preset.deflection_mm();
        let mut staged_cache = std::mem::take(&mut self.rebuild_cache);
        let out = candidate.rebuild_incremental(&mut staged_cache, deflection);
        let new_errors: Vec<String> = out
            .diagnostics
            .iter()
            .filter(|d| {
                d.severity == hainbuch_core::eval::Severity::Error
                    && (d.feature_id == fid
                        || !prev_error_identities.contains(&error_diag_identity(d)))
            })
            .map(|d| format!("[{:?}] {}", d.code, d.message))
            .collect();
        if !new_errors.is_empty() {
            return Err(format!(
                "Feature '{feature_name_for_err}' konnte nicht uebernommen werden (atomarer Rollback): {}",
                new_errors.join("; ")
            ));
        }

        ctrl.commit_staged_document_with_undo(candidate, out, staged_cache, feature_label);
        Ok(fid)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pending_feature_preview_computes_ghost_without_mutating_document() {
        let doc = PartDocument::sample_hainbuch_flange();
        let orig_len = doc.features.len();
        let mut cmd = PendingFeatureCmd::start(PendingFeatureType::HoleWizard, None, &[], &[]);
        cmd.update_preview_if_needed(&doc, &[], None, None);
        assert_eq!(
            doc.features.len(),
            orig_len,
            "preview must never mutate real document"
        );
        assert!(cmd.preview_error.is_none());
        assert!(cmd.preview_mesh.is_some());
    }

    #[test]
    fn shell_command_requires_explicit_face_selection_no_default_face_1() {
        let doc = PartDocument::sample_hainbuch_flange();
        let mut cmd = PendingFeatureCmd::start(PendingFeatureType::Shell, None, &[], &[]);
        match &cmd.kind {
            FeatureKind::Shell {
                remove_face_ids, ..
            } => assert!(
                remove_face_ids.is_empty(),
                "Shell must NOT silently default to face 1 when no face is selected"
            ),
            other => panic!("expected Shell, got {other:?}"),
        }
        cmd.update_preview_if_needed(&doc, &[], None, None);
        assert!(
            cmd.preview_error.is_some(),
            "Shell without selected faces must surface a clear preview error"
        );
        assert!(cmd.preview_mesh.is_none());
    }

    #[test]
    fn thread_command_on_6_8mm_internal_cylinder_auto_selects_iso_m8() {
        use hainbuch_kernel::{FaceInfo, SurfaceKind};

        let mut mesh = RenderMesh::default();
        mesh.faces.push(FaceInfo {
            id: 7,
            area_mm2: 340.0,
            centroid: [0.0, 10.0, 0.0],
            normal: [0.0, 0.0, 1.0],
            is_planar: false,
            is_cylindrical: true,
            is_internal: true,
            radius_mm: 3.4, // Ø6.8 mm = DIN 336 core drill for ISO M8
            axis_origin: [0.0, 10.0, 0.0],
            surface_type: SurfaceKind::Cylinder,
            bbox_min: [-3.4, 6.6, 0.0],
            bbox_max: [3.4, 13.4, 20.0],
            adjacency_hash: 0,
            ..Default::default()
        });

        let cmd = PendingFeatureCmd::start_with_mesh(
            PendingFeatureType::Thread,
            None,
            &[],
            &[7],
            Some(&mesh),
        );
        match &cmd.kind {
            FeatureKind::Thread {
                face_id,
                face_signature,
                designation,
                nominal_dia_mm,
                pitch_mm,
                is_internal,
                ..
            } => {
                assert_eq!(*face_id, 7);
                assert!(face_signature.is_some());
                assert_eq!(designation, "M8");
                assert!((*nominal_dia_mm - 8.0).abs() < 1e-6);
                assert!((*pitch_mm - 1.25).abs() < 1e-6);
                assert!(*is_internal);
            }
            other => panic!("expected Thread, got {other:?}"),
        }
    }

    #[test]
    fn direct_edit_commands_reject_empty_face_selection_without_fallback() {
        for cmd_ty in [
            PendingFeatureType::DeleteFace,
            PendingFeatureType::MoveFace,
            PendingFeatureType::SplitFace,
        ] {
            let res = PendingFeatureCmd::try_start_with_mesh(cmd_ty, None, &[], &[], None);
            assert!(
                res.is_err(),
                "{cmd_ty:?} must fail strictly when no face is selected"
            );
        }
        // DeepHeal does not require a face selection
        let heal = PendingFeatureCmd::try_start_with_mesh(
            PendingFeatureType::DeepHeal,
            None,
            &[],
            &[],
            None,
        );
        assert!(heal.is_ok());
    }

    #[test]
    fn direct_edit_move_split_delete_and_deep_heal_preview_and_commit_with_undo() {
        // Build a simple 60x20x60 box with a through-hole so DeleteFace, MoveFace, SplitFace, and DeepHeal all succeed
        let mut doc = PartDocument::empty("DirectEditTest");
        let mut sk = hainbuch_sketch::Sketch2D::default();
        sk.add_rectangle(0.0, 0.0, 60.0, 60.0, false);
        let sk_id = doc.push_feature(
            "Basis",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        doc.push_feature(
            "Quader",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_id,
                depth_mm: 20.0,
                symmetric: false,
                reverse: false,
            },
        );
        doc.push_feature(
            "Bohrung",
            FeatureKind::HoleWizard {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                x_mm: 15.0,
                y_mm: 0.0,
                diameter_mm: 10.0,
                depth_mm: 30.0,
                through_all: true,
                counterbore_dia_mm: 0.0,
                counterbore_depth_mm: 0.0,
                thread_designation: None,
                countersink_dia_mm: 0.0,
                countersink_angle_deg: 90.0,
                modeled_thread_3d: false,
            },
        );

        let mut ctrl = DocumentController::new(doc);
        let orig_vol = ctrl.mass_props.volume_mm3;
        assert!(ctrl.solid.is_some());

        // 1. MoveFace on top planar face (+5 mm -> volume increases)
        let top_face = ctrl
            .mesh
            .faces
            .iter()
            .find(|f| f.is_planar && f.normal[1] > 0.9)
            .expect("top planar face")
            .id;
        let mut move_cmd = PendingFeatureCmd::try_start_with_mesh(
            PendingFeatureType::MoveFace,
            None,
            &[],
            &[top_face],
            Some(&ctrl.mesh),
        )
        .expect("MoveFace with selected face");
        move_cmd.update_preview_if_needed(
            &ctrl.doc,
            &ctrl.resolved_planes,
            ctrl.solid.as_ref(),
            Some(&ctrl.mesh),
        );
        assert!(
            move_cmd.preview_error.is_none(),
            "MoveFace preview error: {:?}",
            move_cmd.preview_error
        );
        assert!(move_cmd.preview_mesh.is_some());
        let move_fid = move_cmd.commit(&mut ctrl).expect("MoveFace commit");
        assert!(matches!(
            ctrl.doc.feature(move_fid).unwrap().kind,
            FeatureKind::MoveFace { .. }
        ));
        assert!(ctrl.mass_props.volume_mm3 > orig_vol + 100.0);
        assert!(ctrl.undo.can_undo());

        // 2. SplitFace on top planar face with Right plane (X=0) -> increases face count
        let faces_before_split = ctrl.mesh.faces.len();
        let top_face2 = ctrl
            .mesh
            .faces
            .iter()
            .find(|f| f.is_planar && f.normal[1] > 0.9)
            .expect("top planar face")
            .id;
        let mut split_cmd = PendingFeatureCmd::try_start_with_mesh(
            PendingFeatureType::SplitFace,
            None,
            &[],
            &[top_face2],
            Some(&ctrl.mesh),
        )
        .expect("SplitFace with selected face");
        split_cmd.update_preview_if_needed(
            &ctrl.doc,
            &ctrl.resolved_planes,
            ctrl.solid.as_ref(),
            Some(&ctrl.mesh),
        );
        assert!(
            split_cmd.preview_error.is_none(),
            "SplitFace preview error: {:?}",
            split_cmd.preview_error
        );
        assert!(split_cmd.preview_mesh.is_some());
        let split_fid = split_cmd.commit(&mut ctrl).expect("SplitFace commit");
        assert!(matches!(
            ctrl.doc.feature(split_fid).unwrap().kind,
            FeatureKind::SplitFace { .. }
        ));
        assert!(ctrl.mesh.faces.len() > faces_before_split);

        // 3. DeleteFace on the internal cylindrical hole face(s) -> fills the hole
        let vol_with_hole = ctrl.mass_props.volume_mm3;
        let hole_faces: Vec<u32> = ctrl
            .mesh
            .faces
            .iter()
            .filter(|f| f.is_cylindrical && f.is_internal)
            .map(|f| f.id)
            .collect();
        assert!(!hole_faces.is_empty(), "internal hole face(s) must exist");
        let mut del_cmd = PendingFeatureCmd::try_start_with_mesh(
            PendingFeatureType::DeleteFace,
            None,
            &[],
            &hole_faces,
            Some(&ctrl.mesh),
        )
        .expect("DeleteFace with selected hole face(s)");
        del_cmd.update_preview_if_needed(
            &ctrl.doc,
            &ctrl.resolved_planes,
            ctrl.solid.as_ref(),
            Some(&ctrl.mesh),
        );
        assert!(
            del_cmd.preview_error.is_none(),
            "DeleteFace preview error: {:?}",
            del_cmd.preview_error
        );
        assert!(del_cmd.preview_mesh.is_some());
        let del_fid = del_cmd.commit(&mut ctrl).expect("DeleteFace commit");
        assert!(matches!(
            ctrl.doc.feature(del_fid).unwrap().kind,
            FeatureKind::DeleteFace { .. }
        ));
        assert!(
            ctrl.diagnostics.is_empty(),
            "DeleteFace diagnostics: {:?}",
            ctrl.diagnostics
        );
        assert!(
            ctrl.mass_props.volume_mm3 > vol_with_hole + 500.0,
            "DeleteFace should fill hole: before={vol_with_hole}, after={}",
            ctrl.mass_props.volume_mm3
        );

        // 4. DeepHeal preview + commit populates last_heal_report
        let mut heal_cmd = PendingFeatureCmd::try_start_with_mesh(
            PendingFeatureType::DeepHeal,
            None,
            &[],
            &[],
            Some(&ctrl.mesh),
        )
        .expect("DeepHeal start");
        heal_cmd.update_preview_if_needed(
            &ctrl.doc,
            &ctrl.resolved_planes,
            ctrl.solid.as_ref(),
            Some(&ctrl.mesh),
        );
        assert!(
            heal_cmd.preview_error.is_none(),
            "DeepHeal preview error: {:?}",
            heal_cmd.preview_error
        );
        assert!(heal_cmd.preview_mesh.is_some());
        assert!(heal_cmd.preview_heal_report.is_some());
        let heal_fid = heal_cmd.commit(&mut ctrl).expect("DeepHeal commit");
        assert!(matches!(
            ctrl.doc.feature(heal_fid).unwrap().kind,
            FeatureKind::DeepHeal
        ));
        assert!(ctrl.last_heal_report.is_some());
        assert!(ctrl.last_heal_report.as_ref().unwrap().is_valid_after);

        // Undo removes DeepHeal cleanly
        assert!(ctrl.undo_step());
        assert!(ctrl.doc.feature(heal_fid).is_none());
    }

    #[test]
    fn pending_sketch_3d_helix_creates_feature_and_drives_sweep_pipe() {
        use hainbuch_core::Sketch3DEntity;

        let mut ctrl = DocumentController::new(PartDocument::empty("Sketch3DTest"));
        let mut cmd = PendingFeatureCmd::start(PendingFeatureType::Sketch3D, None, &[], &[]);
        assert_eq!(cmd.cmd_type.title_de(), "3D-SKIZZE (LEITKURVE)");
        cmd.update_preview_if_needed(&ctrl.doc, &ctrl.resolved_planes, None, None);
        assert!(
            cmd.preview_error.is_none(),
            "Sketch3D Helix preview must be valid: {:?}",
            cmd.preview_error
        );
        let helix_fid = cmd.commit(&mut ctrl).expect("commit Sketch3D Helix");
        let helix_node = ctrl.doc.feature(helix_fid).expect("Sketch3D feature");
        match &helix_node.kind {
            FeatureKind::Sketch3D { sketch } => {
                assert_eq!(sketch.entities.len(), 1);
                assert!(matches!(sketch.entities[0], Sketch3DEntity::Helix3D { .. }));
                assert!(sketch.total_length_mm() > 100.0);
            }
            other => panic!("expected FeatureKind::Sketch3D, got {other:?}"),
        }

        // Also test Spline3D and Polyline3D presets
        let spline_cmd = PendingFeatureCmd::start_sketch_3d(Sketch3DCreateMode::Spline3D);
        let spline_fid = spline_cmd
            .commit(&mut ctrl)
            .expect("commit Sketch3D Spline");
        assert!(matches!(
            ctrl.doc.feature(spline_fid).unwrap().kind,
            FeatureKind::Sketch3D { .. }
        ));

        let poly_cmd = PendingFeatureCmd::start_sketch_3d(Sketch3DCreateMode::Polyline3D);
        let poly_fid = poly_cmd
            .commit(&mut ctrl)
            .expect("commit Sketch3D Polyline");
        assert!(matches!(
            ctrl.doc.feature(poly_fid).unwrap().kind,
            FeatureKind::Sketch3D { .. }
        ));

        // Bind PendingFeatureType::SweepPipe to the created 3D Helix sketch
        let mut sweep_cmd = PendingFeatureCmd::start(PendingFeatureType::SweepPipe, None, &[], &[]);
        if let FeatureKind::SweepPipe {
            ref mut spine_sketch_3d_id,
            ref mut outer_dia_mm,
            ref mut wall_mm,
            ..
        } = sweep_cmd.kind
        {
            assert!(spine_sketch_3d_id.is_none());
            *spine_sketch_3d_id = Some(helix_fid);
            *outer_dia_mm = 4.0;
            *wall_mm = 0.0;
        }
        let sweep_fid = sweep_cmd
            .commit(&mut ctrl)
            .expect("commit SweepPipe on Sketch3D");
        assert!(
            ctrl.solid.is_some(),
            "SweepPipe along 3D Helix must build a solid"
        );
        assert!(ctrl.mass_props.volume_mm3 > 100.0);
        assert!(ctrl.dag.parents_of(sweep_fid).contains(&helix_fid));
    }

    #[test]
    fn pending_v5_sheet_metal_text_engrave_thicken_and_fill_patch_preview_and_commit() {
        // 1. SheetMetal (DIN 6935 U-bracket)
        let mut sm_ctrl = DocumentController::new(PartDocument::empty("V5SheetMetal"));
        let mut sm_cmd = PendingFeatureCmd::start(PendingFeatureType::SheetMetal, None, &[], &[]);
        sm_cmd.update_preview_if_needed(&sm_ctrl.doc, &sm_ctrl.resolved_planes, None, None);
        assert!(
            sm_cmd.preview_error.is_none(),
            "SheetMetal preview error: {:?}",
            sm_cmd.preview_error
        );
        assert!(sm_cmd.preview_mesh.is_some());
        let sm_fid = sm_cmd.commit(&mut sm_ctrl).expect("commit SheetMetal");
        assert!(matches!(
            sm_ctrl.doc.feature(sm_fid).unwrap().kind,
            FeatureKind::SheetMetal { .. }
        ));
        assert!(sm_ctrl.solid.is_some());
        assert!(sm_ctrl.mass_props.volume_mm3 > 1000.0);

        // 2. TextEngrave on a planar face of a solid box
        let mut box_doc = PartDocument::empty("V5TextAndThicken");
        let mut sk = hainbuch_sketch::Sketch2D::new();
        sk.add_rectangle(-30.0, -20.0, 30.0, 20.0, false);
        let sk_id = box_doc.push_feature(
            "BasisSkizze",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        box_doc.push_feature(
            "BasisBlock",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_id,
                depth_mm: 15.0,
                symmetric: false,
                reverse: false,
            },
        );
        let mut txt_ctrl = DocumentController::new(box_doc.clone());
        let top_planar_face = txt_ctrl
            .mesh
            .faces
            .iter()
            .find(|f| f.is_planar && f.normal[1] > 0.8)
            .expect("top planar face")
            .id;

        let mut txt_cmd = PendingFeatureCmd::start_with_mesh(
            PendingFeatureType::TextEngrave,
            None,
            &[],
            &[top_planar_face],
            Some(&txt_ctrl.mesh),
        );
        if let FeatureKind::TextEngrave {
            ref mut text,
            ref mut height_mm,
            ref mut depth_mm,
            ref mut emboss,
            ..
        } = txt_cmd.kind
        {
            *text = "HB".to_string();
            *height_mm = 6.0;
            *depth_mm = 0.8;
            *emboss = true;
        }
        txt_cmd.update_preview_if_needed(
            &txt_ctrl.doc,
            &txt_ctrl.resolved_planes,
            txt_ctrl.solid.as_ref(),
            Some(&txt_ctrl.mesh),
        );
        assert!(
            txt_cmd.preview_error.is_none(),
            "TextEngrave preview error: {:?}",
            txt_cmd.preview_error
        );
        assert!(txt_cmd.preview_mesh.is_some());
        let txt_fid = txt_cmd.commit(&mut txt_ctrl).expect("commit TextEngrave");
        assert!(matches!(
            txt_ctrl.doc.feature(txt_fid).unwrap().kind,
            FeatureKind::TextEngrave { .. }
        ));
        assert!(txt_ctrl.solid.is_some());

        // 3. ThickenSurface on a selected planar face
        let mut th_ctrl = DocumentController::new(box_doc);
        let th_face = th_ctrl
            .mesh
            .faces
            .iter()
            .find(|f| f.is_planar && f.normal[1] > 0.8)
            .expect("top planar face for thicken")
            .id;
        let mut th_cmd = PendingFeatureCmd::start_with_mesh(
            PendingFeatureType::ThickenSurface,
            None,
            &[],
            &[th_face],
            Some(&th_ctrl.mesh),
        );
        th_cmd.update_preview_if_needed(
            &th_ctrl.doc,
            &th_ctrl.resolved_planes,
            th_ctrl.solid.as_ref(),
            Some(&th_ctrl.mesh),
        );
        assert!(
            th_cmd.preview_error.is_none(),
            "ThickenSurface preview error: {:?}",
            th_cmd.preview_error
        );
        assert!(th_cmd.preview_mesh.is_some());
        let th_fid = th_cmd.commit(&mut th_ctrl).expect("commit ThickenSurface");
        assert!(matches!(
            th_ctrl.doc.feature(th_fid).unwrap().kind,
            FeatureKind::ThickenSurface { .. }
        ));
        assert!(th_ctrl.solid.is_some());
        assert!(th_ctrl.mass_props.volume_mm3 > 100.0);

        // 4. FillPatch on a 3D boundary loop
        let mut fp_ctrl = DocumentController::new(PartDocument::empty("V5FillPatch"));
        let mut fp_cmd = PendingFeatureCmd::start(PendingFeatureType::FillPatch, None, &[], &[]);
        fp_cmd.update_preview_if_needed(&fp_ctrl.doc, &fp_ctrl.resolved_planes, None, None);
        assert!(
            fp_cmd.preview_error.is_none(),
            "FillPatch preview error: {:?}",
            fp_cmd.preview_error
        );
        assert!(fp_cmd.preview_mesh.is_some());
        let fp_fid = fp_cmd.commit(&mut fp_ctrl).expect("commit FillPatch");
        assert!(matches!(
            fp_ctrl.doc.feature(fp_fid).unwrap().kind,
            FeatureKind::FillPatch { .. }
        ));
        assert!(fp_ctrl.solid.is_some());
        assert!(fp_ctrl.mass_props.volume_mm3 > 100.0);

        // 5. RuledSurface + SurfaceKnit pending command preview & commit
        let mut rl_ctrl = DocumentController::new(PartDocument::empty("V81RuledKnit"));
        let mut rl_cmd = PendingFeatureCmd::start(PendingFeatureType::RuledSurface, None, &[], &[]);
        rl_cmd.update_preview_if_needed(&rl_ctrl.doc, &rl_ctrl.resolved_planes, None, None);
        assert!(rl_cmd.preview_error.is_none());
        assert!(rl_cmd.preview_mesh.is_some());
        let rl_fid = rl_cmd.commit(&mut rl_ctrl).expect("commit RuledSurface");
        assert!(matches!(
            rl_ctrl.doc.feature(rl_fid).unwrap().kind,
            FeatureKind::RuledSurface { .. }
        ));
        let mut kn_cmd = PendingFeatureCmd::start(PendingFeatureType::SurfaceKnit, None, &[], &[]);
        kn_cmd.update_preview_if_needed(
            &rl_ctrl.doc,
            &rl_ctrl.resolved_planes,
            rl_ctrl.solid.as_ref(),
            Some(&rl_ctrl.mesh),
        );
        assert!(kn_cmd.preview_error.is_none());
        let kn_fid = kn_cmd.commit(&mut rl_ctrl).expect("commit SurfaceKnit");
        assert!(matches!(
            rl_ctrl.doc.feature(kn_fid).unwrap().kind,
            FeatureKind::SurfaceKnit { .. }
        ));
        assert!(rl_ctrl.solid.is_some());
        assert!(rl_ctrl.mass_props.volume_mm3 > 38_000.0);
    }

    #[test]
    fn hole_wizard_two_step_face_then_point_click_drills_exact_clicked_location() {
        let mut doc = PartDocument::empty("HoleTwoStepTest");
        let mut sk = hainbuch_sketch::Sketch2D::default();
        sk.add_rectangle(0.0, 0.0, 80.0, 60.0, false);
        let sk_id = doc.push_feature(
            "Basis",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        doc.push_feature(
            "Block",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_id,
                depth_mm: 30.0,
                symmetric: false,
                reverse: false,
            },
        );
        let mut ctrl = DocumentController::new(doc);
        let base_vol = ctrl.mass_props.volume_mm3;
        assert!(
            (base_vol - 80.0 * 60.0 * 30.0).abs() < 5.0,
            "unexpected base block volume: {base_vol}"
        );

        // Start HoleWizard with no face selected -> must start in Step 1 (SelectFace)
        let mut cmd = PendingFeatureCmd::start_with_mesh(
            PendingFeatureType::HoleWizard,
            None,
            &[],
            &[],
            Some(&ctrl.mesh),
        );
        assert_eq!(cmd.hole_pick_stage, Some(HolePickStage::SelectFace));
        assert!(
            cmd.validate_before_commit().is_err(),
            "must block commit before face selection"
        );

        // Step 1: click top planar face (outward normal +Y at y = 30 mm)
        let top_face = ctrl
            .mesh
            .faces
            .iter()
            .find(|f| f.is_planar && f.normal[1] > 0.95 && f.centroid[1] > 29.0)
            .expect("top planar face at y=30")
            .clone();
        let msg = cmd.select_hole_face(&top_face).expect("select top face");
        assert!(msg.contains("Schritt 2/2"));
        assert_eq!(
            cmd.hole_pick_stage,
            Some(HolePickStage::PlacePoint {
                face_id: top_face.id
            })
        );
        assert!(
            cmd.validate_before_commit().is_err(),
            "must block commit before point placement"
        );

        // Step 2: click exact point (20, 30, -10) on the top face, blind 15 mm dia 10 mm
        if let FeatureKind::HoleWizard {
            diameter_mm,
            depth_mm,
            through_all,
            counterbore_dia_mm,
            counterbore_depth_mm,
            ..
        } = &mut cmd.kind
        {
            *diameter_mm = 10.0;
            *depth_mm = 15.0;
            *through_all = false;
            *counterbore_dia_mm = 0.0;
            *counterbore_depth_mm = 0.0;
        }
        let (u, v) = cmd
            .place_hole_point([20.2, 30.0, -10.1], false)
            .expect("place point");
        assert!((u - 20.0).abs() < 1e-6);
        assert!((v - 10.0).abs() < 1e-6 || (v + 10.0).abs() < 1e-6);
        assert_eq!(
            cmd.hole_pick_stage,
            Some(HolePickStage::PointPlaced {
                face_id: top_face.id
            })
        );
        let world = cmd.hole_center_world().expect("hole world center");
        assert!((world[0] - 20.0).abs() < 0.01);
        assert!((world[1] - 30.0).abs() < 0.01);
        assert!((world[2] - (-10.0)).abs() < 0.01);

        // Live preview and commit must drill exact blind cylinder volume pi * 5^2 * 15 = 1178.1 mm^3
        cmd.update_preview_if_needed(
            &ctrl.doc,
            &ctrl.resolved_planes,
            ctrl.solid.as_ref(),
            Some(&ctrl.mesh),
        );
        assert!(cmd.preview_error.is_none());
        assert!(cmd.preview_mesh.is_some());

        cmd.commit(&mut ctrl).expect("commit 2-step hole");
        let removed = base_vol - ctrl.mass_props.volume_mm3;
        let expected = std::f64::consts::PI * 5.0 * 5.0 * 15.0;
        assert!(
            (removed - expected).abs() < 8.0,
            "expected blind hole volume ~{expected:.1} mm^3, removed {removed:.1} mm^3"
        );
    }

    #[test]
    fn hole_wizard_two_step_on_45_deg_chamfer_drills_perpendicular_and_rejects_compound_tilt() {
        // 1. Build a 60 x 40 x 60 mm box with a 14 mm 45-degree edge chamfer on a top edge
        let mut doc = PartDocument::empty("HoleChamfer45Test");
        let mut sk = hainbuch_sketch::Sketch2D::default();
        sk.add_rectangle(0.0, 0.0, 60.0, 60.0, false);
        let sk_id = doc.push_feature(
            "BaseSketch",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        doc.push_feature(
            "BaseExtrude",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_id,
                depth_mm: 40.0,
                symmetric: false,
                reverse: false,
            },
        );
        let mut ctrl = DocumentController::new(doc);
        // Find a top horizontal edge parallel to X or Z at y = 40
        let top_edge_id = ctrl
            .mesh
            .edges
            .iter()
            .find(|e| (e.midpoint[1] - 40.0).abs() < 0.2 && e.length_mm > 50.0)
            .expect("top box edge")
            .id;
        ctrl.doc.push_feature(
            "TopChamfer14",
            FeatureKind::Chamfer {
                edge_ids: vec![top_edge_id],
                edge_signatures: Vec::new(),
                distance_mm: 14.0,
            },
        );
        ctrl.rebuild_no_autosave();
        let pre_hole_vol = ctrl.mass_props.volume_mm3;

        // Locate the 45-degree planar chamfer face (0.5 < ny < 0.85)
        let chamfer_face = ctrl
            .mesh
            .faces
            .iter()
            .find(|f| f.is_planar && f.normal[1] > 0.5 && f.normal[1] < 0.85)
            .expect("45-deg planar chamfer face")
            .clone();

        let mut cmd = PendingFeatureCmd::start_with_mesh(
            PendingFeatureType::HoleWizard,
            None,
            &[],
            &[],
            Some(&ctrl.mesh),
        );
        cmd.select_hole_face(&chamfer_face)
            .expect("select 45-deg chamfer face");
        let pf = cmd.hole_plane_frame().expect("chamfer hole frame");
        let dot_inward = pf.normal[0] * (-(chamfer_face.normal[0] as f64))
            + pf.normal[1] * (-(chamfer_face.normal[1] as f64))
            + pf.normal[2] * (-(chamfer_face.normal[2] as f64));
        assert!(
            dot_inward > 0.9999,
            "hole drill normal must be perpendicular (-face.normal) to 45-deg chamfer, got dot={dot_inward}"
        );

        // Place an off-centroid point along the chamfer face (shifted +12 mm along u_axis)
        let cf_c = chamfer_face.centroid_world_f64();
        let off_pt = [
            cf_c[0] + pf.u_axis[0] * 12.0,
            cf_c[1] + pf.u_axis[1] * 12.0,
            cf_c[2] + pf.u_axis[2] * 12.0,
        ];
        if let FeatureKind::HoleWizard {
            diameter_mm,
            depth_mm,
            through_all,
            counterbore_dia_mm,
            counterbore_depth_mm,
            ..
        } = &mut cmd.kind
        {
            *diameter_mm = 6.0;
            *depth_mm = 10.0;
            *through_all = false;
            *counterbore_dia_mm = 0.0;
            *counterbore_depth_mm = 0.0;
        }
        cmd.place_hole_point(off_pt, true)
            .expect("place off-centroid point on 45-deg chamfer");
        let world_center = cmd.hole_center_world().expect("hole world center");
        let surface_dist = ((world_center[0] - cf_c[0]) * f64::from(chamfer_face.normal[0])
            + (world_center[1] - cf_c[1]) * f64::from(chamfer_face.normal[1])
            + (world_center[2] - cf_c[2]) * f64::from(chamfer_face.normal[2]))
        .abs();
        assert!(
            surface_dist < 0.02,
            "off-centroid hole start must lie flush on tilted chamfer face, got surface_dist={surface_dist}"
        );

        cmd.commit(&mut ctrl)
            .expect("commit perpendicular chamfer hole");
        let removed = pre_hole_vol - ctrl.mass_props.volume_mm3;
        let expected = std::f64::consts::PI * 3.0 * 3.0 * 10.0;
        assert!(
            (removed - expected).abs() < 6.0,
            "expected perpendicular blind hole volume ~{expected:.1} mm^3, removed {removed:.1} mm^3"
        );

        // 2. Compound 3-axis tilted face (1/sqrt(3), 1/sqrt(3), 1/sqrt(3)) must be rejected cleanly
        let s3 = (1.0_f32 / 3.0_f32).sqrt();
        let compound_face = hainbuch_kernel::FaceInfo {
            id: 99,
            is_planar: true,
            is_cylindrical: false,
            is_internal: false,
            area_mm2: 100.0,
            radius_mm: 0.0,
            normal: [s3, s3, s3],
            centroid: [10.0, 10.0, 10.0],
            axis_origin: [0.0, 0.0, 0.0],
            surface_type: hainbuch_kernel::SurfaceKind::Plane,
            bbox_min: [0.0, 0.0, 0.0],
            bbox_max: [20.0, 20.0, 20.0],
            adjacency_hash: 0,
            ..Default::default()
        };
        let mut cmd2 = PendingFeatureCmd::start_with_mesh(
            PendingFeatureType::HoleWizard,
            None,
            &[],
            &[],
            Some(&ctrl.mesh),
        );
        assert!(
            cmd2.select_hole_face(&compound_face).is_err(),
            "compound 2-axis tilt not representable by PlaneRef must return Err instead of drilling off-axis"
        );
    }

    #[test]
    fn poll_or_dispatch_async_preview_renders_instant_ref_plane_immediately() {
        let doc = PartDocument::sample_hainbuch_flange();
        let mut cmd = PendingFeatureCmd::start_ref_plane_offset(BasePlane::Top, None, "Oben", 25.0);
        assert!(cmd.preview_dirty);
        assert!(cmd.preview_plane_frame.is_none());
        let computing = cmd.poll_or_dispatch_async_preview(&doc, &[], None, None);
        assert!(!computing);
        assert!(
            cmd.preview_plane_frame.is_some(),
            "instant RefPlane preview must populate preview_plane_frame instead of clearing preview_dirty before updating"
        );
    }

    #[test]
    fn hole_placement_preserves_1um_offset_and_local_coords_at_250m_and_750m() {
        use crate::viewport::{
            pick_mesh_bvh, MeshBvh, OrbitCamera, PickPrecision, SelectionFilter, StandardView,
        };
        use hainbuch_kernel::BrepSolid;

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
            let mesh = solid.tessellate(0.05, 0.25);
            let bvh = MeshBvh::build(&mesh, 1);

            let mut cam = OrbitCamera::default();
            cam.set_standard_view(StandardView::Front);
            cam.set_target_f64([ox + 5.0, oy + 5.0, oz + 10.0]);
            cam.distance = 35.0;

            let (u_s, v_s) = cam
                .project_world_f64_to_uv([ox + 2.5, oy + 5.0, oz + 10.001], aspect)
                .expect("step uv");
            let (u_b, v_b) = cam
                .project_world_f64_to_uv([ox + 7.5, oy + 5.0, oz + 10.000], aspect)
                .expect("base uv");
            let pick_s = pick_mesh_bvh(
                &mesh,
                &bvh,
                &cam,
                u_s,
                v_s,
                w,
                h,
                false,
                SelectionFilter::FacesOnly,
            )
            .expect("pick step");
            let pick_b = pick_mesh_bvh(
                &mesh,
                &bvh,
                &cam,
                u_b,
                v_b,
                w,
                h,
                false,
                SelectionFilter::FacesOnly,
            )
            .expect("pick base");
            assert_eq!(pick_s.precision, PickPrecision::FloatingOriginF64);

            let f_step = mesh
                .faces
                .iter()
                .find(|f| Some(f.id) == pick_s.face_id)
                .expect("step face info");
            let f_base = mesh
                .faces
                .iter()
                .find(|f| Some(f.id) == pick_b.face_id)
                .expect("base face info");

            let mut cmd_s = PendingFeatureCmd::start_with_mesh(
                PendingFeatureType::HoleWizard,
                None,
                &[],
                &[],
                Some(&mesh),
            );
            let mut cmd_b = PendingFeatureCmd::start_with_mesh(
                PendingFeatureType::HoleWizard,
                None,
                &[],
                &[],
                Some(&mesh),
            );
            cmd_s
                .select_hole_face(f_step)
                .unwrap_or_else(|e| panic!("{label}: select_hole_face on step failed: {e}"));
            cmd_b
                .select_hole_face(f_base)
                .unwrap_or_else(|e| panic!("{label}: select_hole_face on base failed: {e}"));

            let fr_s = cmd_s.hole_plane_frame().expect("step frame");
            let fr_b = cmd_b.hole_plane_frame().expect("base frame");
            assert!(
                ((fr_s.origin[2] - fr_b.origin[2]) - 0.001).abs() < 1e-6,
                "{label}: HoleWizard plane Z origin must preserve exact 1 um step, got diff={:.8}",
                fr_s.origin[2] - fr_b.origin[2]
            );

            // Two picked points 1 um apart in X on the step face must remain 1 um apart in exact local (u, v)!
            let (u_p1, v_p1) = cam
                .project_world_f64_to_uv([ox + 2.500, oy + 5.0, oz + 10.001], aspect)
                .expect("p1 uv");
            let (u_p2, v_p2) = cam
                .project_world_f64_to_uv([ox + 2.501, oy + 5.0, oz + 10.001], aspect)
                .expect("p2 uv");
            let h1 = pick_mesh_bvh(
                &mesh,
                &bvh,
                &cam,
                u_p1,
                v_p1,
                w,
                h,
                false,
                SelectionFilter::FacesOnly,
            )
            .expect("h1");
            let h2 = pick_mesh_bvh(
                &mesh,
                &bvh,
                &cam,
                u_p2,
                v_p2,
                w,
                h,
                false,
                SelectionFilter::FacesOnly,
            )
            .expect("h2");
            let (lu1, _lv1) = cmd_s
                .project_hole_point_local_exact(h1.hit_point_mm_f64)
                .expect("exact local 1");
            let (lu2, _lv2) = cmd_s
                .project_hole_point_local_exact(h2.hit_point_mm_f64)
                .expect("exact local 2");
            assert!(
                ((lu2 - lu1).abs() - 0.001).abs() < 5e-5,
                "{label}: HoleWizard local U projection must preserve 1 um delta, got {:.8} mm",
                (lu2 - lu1).abs()
            );

            // Fine-snapped placement keeps hole_center_world flush on the 1 um step plane in f64
            cmd_s
                .place_hole_point(h1.hit_point_mm_f64, true)
                .expect("place hole point");
            let wc = cmd_s.hole_center_world().expect("hole world center f64");
            assert!(
                (wc[2] - (oz + 10.001)).abs() < 1e-4,
                "{label}: hole_center_world Z must sit flush on +1 um step ({:.6}), got {:.6}",
                oz + 10.001,
                wc[2]
            );
        }
    }

    #[test]
    fn rollback_bar_end_of_tree_and_mid_tree_preview_commit_undo_redo_parity() {
        let mut doc = PartDocument::empty("RollbackParityTest");
        let mut sk = hainbuch_sketch::Sketch2D::default();
        sk.add_rectangle(0.0, 0.0, 60.0, 60.0, false);
        let sk_id = doc.push_feature(
            "BaseSketch",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        doc.push_feature(
            "BaseExtrude",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_id,
                depth_mm: 20.0,
                symmetric: false,
                reverse: false,
            },
        );
        // Case 1: Rollback bar explicitly parked at end-of-tree (Some(n) where n == features.len())
        assert_eq!(doc.features.len(), 2);
        doc.rollback_count = Some(2);

        let mut ctrl = DocumentController::new(doc);
        let base_vol = ctrl.mass_props.volume_mm3;
        assert!(
            (base_vol - 60.0 * 60.0 * 20.0).abs() < 10.0,
            "unexpected base volume: {base_vol}"
        );

        let mut hole_cmd = PendingFeatureCmd::start(PendingFeatureType::HoleWizard, None, &[], &[]);
        if let FeatureKind::HoleWizard {
            x_mm,
            y_mm,
            diameter_mm,
            depth_mm,
            through_all,
            counterbore_dia_mm,
            counterbore_depth_mm,
            ..
        } = &mut hole_cmd.kind
        {
            *x_mm = 0.0;
            *y_mm = 0.0;
            *diameter_mm = 12.0;
            *depth_mm = 30.0;
            *through_all = true;
            *counterbore_dia_mm = 0.0;
            *counterbore_depth_mm = 0.0;
        }
        // Sync preview must show the new hole (rollback_count -> Some(3))
        hole_cmd.preview_dirty = true;
        hole_cmd.update_preview_if_needed(
            &ctrl.doc,
            &ctrl.resolved_planes,
            ctrl.solid.as_ref(),
            Some(&ctrl.mesh),
        );
        assert!(
            hole_cmd.preview_error.is_none(),
            "sync preview error: {:?}",
            hole_cmd.preview_error
        );
        let sync_preview_faces = hole_cmd
            .preview_mesh
            .as_ref()
            .expect("sync preview mesh")
            .faces
            .len();
        assert!(
            sync_preview_faces > ctrl.mesh.faces.len(),
            "sync preview must show hole cylindrical face(s): preview={sync_preview_faces} vs base={}",
            ctrl.mesh.faces.len()
        );

        // Async preview must also show the new hole
        hole_cmd.preview_mesh = None;
        hole_cmd.preview_dirty = true;
        hole_cmd.has_initial_preview = false;
        let dispatched = hole_cmd.poll_or_dispatch_async_preview(
            &ctrl.doc,
            &ctrl.resolved_planes,
            ctrl.solid.as_ref(),
            Some(&ctrl.mesh),
        );
        assert!(dispatched, "async preview must dispatch");
        let deadline = std::time::Instant::now() + std::time::Duration::from_secs(45);
        while std::time::Instant::now() < deadline {
            let busy = hole_cmd.poll_or_dispatch_async_preview(
                &ctrl.doc,
                &ctrl.resolved_planes,
                ctrl.solid.as_ref(),
                Some(&ctrl.mesh),
            );
            if !busy && (hole_cmd.preview_mesh.is_some() || hole_cmd.preview_error.is_some()) {
                break;
            }
            std::thread::sleep(std::time::Duration::from_millis(15));
        }
        assert!(hole_cmd.preview_error.is_none());
        let async_preview_faces = hole_cmd
            .preview_mesh
            .as_ref()
            .expect("async preview mesh")
            .faces
            .len();
        assert_eq!(async_preview_faces, sync_preview_faces);

        // Commit MUST advance rollback_count from Some(2) -> Some(3) so the hole is NOT hidden!
        let hole1_fid = hole_cmd.commit(&mut ctrl).expect("commit end-of-tree hole");
        assert_eq!(ctrl.doc.features.len(), 3);
        assert_eq!(
            ctrl.doc.rollback_count,
            Some(3),
            "commit at end-of-tree rollback_count=Some(n) must advance rollback_count to Some(n+1)"
        );
        let expected_hole_vol = std::f64::consts::PI * 6.0 * 6.0 * 20.0;
        let hole1_vol = ctrl.mass_props.volume_mm3;
        assert!(
            ((base_vol - hole1_vol) - expected_hole_vol).abs() < 15.0,
            "committed hole must be active and match preview (removed {:.1}, expected {:.1})",
            base_vol - hole1_vol,
            expected_hole_vol
        );
        assert_eq!(ctrl.mesh.faces.len(), sync_preview_faces);

        // Undo & Redo must preserve exact rollback_count & geometry
        assert!(ctrl.undo_step());
        assert_eq!(ctrl.doc.features.len(), 2);
        assert_eq!(ctrl.doc.rollback_count, Some(2));
        assert!((ctrl.mass_props.volume_mm3 - base_vol).abs() < 5.0);

        assert!(ctrl.redo_step());
        assert_eq!(ctrl.doc.features.len(), 3);
        assert_eq!(ctrl.doc.rollback_count, Some(3));
        assert!((ctrl.mass_props.volume_mm3 - hole1_vol).abs() < 5.0);

        // Case 2: Mid-tree rollback bar (add a second hole at index 2 while rolled back to Some(2))
        ctrl.doc.rollback_count = Some(2);
        ctrl.rebuild_no_autosave();
        assert!((ctrl.mass_props.volume_mm3 - base_vol).abs() < 5.0);

        let mut hole2_cmd =
            PendingFeatureCmd::start(PendingFeatureType::HoleWizard, None, &[], &[]);
        hole2_cmd.name = "MidTreeHole".into();
        if let FeatureKind::HoleWizard {
            x_mm,
            y_mm,
            diameter_mm,
            depth_mm,
            through_all,
            counterbore_dia_mm,
            counterbore_depth_mm,
            ..
        } = &mut hole2_cmd.kind
        {
            *x_mm = 18.0;
            *y_mm = 0.0;
            *diameter_mm = 8.0;
            *depth_mm = 30.0;
            *through_all = true;
            *counterbore_dia_mm = 0.0;
            *counterbore_depth_mm = 0.0;
        }
        hole2_cmd.preview_dirty = true;
        hole2_cmd.update_preview_if_needed(
            &ctrl.doc,
            &ctrl.resolved_planes,
            ctrl.solid.as_ref(),
            Some(&ctrl.mesh),
        );
        assert!(hole2_cmd.preview_error.is_none());
        let hole2_fid = hole2_cmd.commit(&mut ctrl).expect("commit mid-tree hole");
        assert_eq!(ctrl.doc.features.len(), 4);
        assert_eq!(
            ctrl.doc.features[2].id, hole2_fid,
            "mid-tree committed feature must be inserted at rollback position 2"
        );
        assert_eq!(
            ctrl.doc.features[3].id, hole1_fid,
            "previously downstream feature must remain behind rollback bar at index 3"
        );
        assert_eq!(ctrl.doc.rollback_count, Some(3));
        let expected_h2_vol = std::f64::consts::PI * 4.0 * 4.0 * 20.0;
        assert!(
            ((base_vol - ctrl.mass_props.volume_mm3) - expected_h2_vol).abs() < 15.0,
            "only mid-tree hole2 should be active behind rollback_count=Some(3)"
        );

        // Undo mid-tree commit restores rollback_count=Some(2) & 3 features; Redo restores 4 features & Some(3)
        assert!(ctrl.undo_step());
        assert_eq!(ctrl.doc.features.len(), 3);
        assert_eq!(ctrl.doc.rollback_count, Some(2));
        assert!(ctrl.redo_step());
        assert_eq!(ctrl.doc.features.len(), 4);
        assert_eq!(ctrl.doc.rollback_count, Some(3));

        // Rolling forward to end (None) evaluates BOTH holes cleanly
        ctrl.doc.rollback_count = None;
        ctrl.rebuild_no_autosave();
        assert!(
            ((base_vol - ctrl.mass_props.volume_mm3) - (expected_hole_vol + expected_h2_vol)).abs()
                < 25.0,
            "unrolling to end must evaluate both hole1 and hole2"
        );

        // Case 3: Empty document with rollback_count = Some(0)
        let mut empty_doc = PartDocument::empty("EmptyRollbackZero");
        empty_doc.rollback_count = Some(0);
        let mut empty_ctrl = DocumentController::new(empty_doc);
        let rp_cmd = PendingFeatureCmd::start_ref_plane_offset(BasePlane::Top, None, "Oben", 15.0);
        let _rp_fid = rp_cmd
            .commit(&mut empty_ctrl)
            .expect("commit RefPlane at rollback_count=Some(0)");
        assert_eq!(
            empty_ctrl.doc.rollback_count,
            Some(1),
            "commit on empty doc with rollback_count=Some(0) must advance to Some(1)"
        );
    }

    #[test]
    fn failed_feature_commit_rolls_back_atomically_preserving_doc_undo_redo_and_solid() {
        let mut doc = PartDocument::empty("AtomicCommitRollbackTest");
        let mut sk = hainbuch_sketch::Sketch2D::default();
        sk.add_rectangle(-10.0, -10.0, 20.0, 20.0, false);
        let sk_id = doc.push_feature(
            "BaseSketch",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        doc.push_feature(
            "BaseBlock",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_id,
                depth_mm: 20.0,
                symmetric: false,
                reverse: false,
            },
        );
        let mut ctrl = DocumentController::new(doc);

        // Commit two valid features and undo one so BOTH undo & redo stacks are populated!
        let rp1 = PendingFeatureCmd::start_ref_plane_offset(BasePlane::Top, None, "Oben", 10.0);
        rp1.commit(&mut ctrl).expect("commit rp1");
        let rp2 = PendingFeatureCmd::start_ref_plane_offset(BasePlane::Top, None, "Oben", 25.0);
        rp2.commit(&mut ctrl).expect("commit rp2");
        assert!(ctrl.undo_step());
        assert!(ctrl.undo.can_undo());
        assert!(ctrl.undo.can_redo());
        assert_eq!(ctrl.undo_labels.len(), 1);
        assert_eq!(ctrl.redo_labels.len(), 1);

        let before_doc_json = serde_json::to_string(&ctrl.doc).expect("before doc json");
        let before_undo_labels = ctrl.undo_labels.clone();
        let before_redo_labels = ctrl.redo_labels.clone();
        let before_mesh_rev = ctrl.mesh_revision;
        let before_vol = ctrl.mass_props.volume_mm3;
        let before_diag_len = ctrl.diagnostics.len();
        let first_edge = ctrl.mesh.edges[0].id;

        // 1. Oversized Fillet (R=25 mm on 20 mm cube) must fail commit & roll back atomically!
        let mut bad_fillet = PendingFeatureCmd::start_with_mesh(
            PendingFeatureType::Fillet,
            None,
            &[first_edge],
            &[],
            Some(&ctrl.mesh),
        );
        if let FeatureKind::Fillet { radius_mm, .. } = &mut bad_fillet.kind {
            *radius_mm = 25.0;
        }
        let err1 = bad_fillet.commit(&mut ctrl);
        assert!(
            err1.is_err(),
            "oversized Fillet commit must return Err and roll back atomically"
        );

        // 2. ExtrudeBoss referencing non-existent sketch ID must fail commit & roll back atomically!
        let bad_extrude =
            PendingFeatureCmd::start(PendingFeatureType::ExtrudeBoss, Some(999_999), &[], &[]);
        let err2 = bad_extrude.commit(&mut ctrl);
        assert!(
            err2.is_err(),
            "ExtrudeBoss with missing sketch_id must return Err and roll back atomically"
        );

        // 3. MoveFace referencing non-existent face ID must fail commit & roll back atomically!
        let mut bad_move =
            PendingFeatureCmd::start(PendingFeatureType::MoveFace, None, &[], &[999_999]);
        if let FeatureKind::MoveFace {
            face_id, offset_mm, ..
        } = &mut bad_move.kind
        {
            *face_id = 999_999;
            *offset_mm = 5.0;
        }
        let err3 = bad_move.commit(&mut ctrl);
        assert!(
            err3.is_err(),
            "MoveFace with non-existent face_id must return Err and roll back atomically"
        );

        // Assert ZERO mutation to doc, undo stack, redo stack, mesh revision, volume, and diagnostics!
        assert_eq!(
            serde_json::to_string(&ctrl.doc).expect("after doc json"),
            before_doc_json,
            "failed feature commits must leave DocumentController.doc bit-for-bit unchanged"
        );
        assert_eq!(ctrl.undo_labels, before_undo_labels);
        assert_eq!(ctrl.redo_labels, before_redo_labels);
        assert!(ctrl.undo.can_undo());
        assert!(
            ctrl.undo.can_redo(),
            "failed feature commit must NEVER clear redo history"
        );
        assert_eq!(ctrl.mesh_revision, before_mesh_rev);
        assert!((ctrl.mass_props.volume_mm3 - before_vol).abs() < 1e-6);
        assert_eq!(ctrl.diagnostics.len(), before_diag_len);
    }
}
