//! Interactive PropertyManager Feature Command with Live 3D Ghost Preview & Atomic OK/Cancel.
//! Eliminates silent hardcoded default creation: every 3D modeling feature opens in the
//! PropertyManager first, renders a live translucent preview, and only commits 1 Undo step on OK.

use crate::commands::preview_worker::AsyncPreviewWorker;
pub use crate::commands::preview_worker::PreviewRequestIdentity;
use crate::document::DocumentController;
use hainbuch_core::job::CancellationToken;
use hainbuch_core::threads::{
    cylinder_face_axial_interval, match_external_nominal_diameter, match_internal_core_diameter,
};
use hainbuch_core::tnp::TnpRegistry;
use hainbuch_core::{
    BasePlane, BooleanOp, BoundaryPatchMode, EdgeSignature, FaceSignature, FeatureId, FeatureKind,
    HoleClassification, KnurlPattern, PartDocument, PlaneRef, RebuildCache, RecognizedHole,
    RecognizedHoleEditKind, RefPlaneDef, ResolvedRefPlane, SheetMetalPart, Sketch3D,
    SurfaceGuideRef, SurfaceProfileRef, SurfaceSeamContinuityReport,
};
#[cfg(test)]
use hainbuch_kernel::MassProperties;
use hainbuch_kernel::{BrepSolid, DeepHealReport, PlaneFrame, RenderMesh};
use std::sync::Arc;
use std::time::{Duration, Instant};

const PREVIEW_DEBOUNCE: Duration = Duration::from_millis(60);

static NEXT_PENDING_CMD_UI_ID: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(1);

fn next_pending_cmd_ui_id() -> u64 {
    NEXT_PENDING_CMD_UI_ID.fetch_add(1, std::sync::atomic::Ordering::Relaxed)
}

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
    EditRecognizedHole,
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
            PendingFeatureType::EditRecognizedHole => "BOHRUNG BEARBEITEN (FEATUREWORKS)",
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
            PendingFeatureType::BoundaryPatchG2 => "GRENZFLICKEN (BOUNDARY PATCH G0/G1/G2)",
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
    /// Optional authoritative ISO/DIN thread attached when creating a `CircularHolePattern`.
    pub pending_pattern_thread: Option<hainbuch_core::document::PatternThreadSpec>,
    /// Optional feature-tree index when editing an existing feature (hashed into [`PreviewRequestIdentity`]).
    pub edit_index: Option<usize>,
    pub preview_enabled: bool,
    pub preview_dirty: bool,
    /// Explicit staleness flag: `true` whenever inputs changed, preview is debouncing/computing,
    /// or preview was cancelled/invalidated so the UI never displays an outdated ghost as current.
    pub preview_stale: bool,
    pub preview_mesh: Option<Arc<RenderMesh>>,
    pub preview_plane_frame: Option<PlaneFrame>,
    pub preview_heal_report: Option<DeepHealReport>,
    /// Live B-Rep seam continuity verification report for surfacing commands (cleared when stale/dirty).
    pub preview_surface_continuity: Option<SurfaceSeamContinuityReport>,
    /// Optional visual-only Zebra / Curvature Comb viewport diagnostic toggle (never alters geometry or proves continuity).
    pub show_surface_zebra_diagnostic: bool,
    /// Analytical OCCT B-Rep mass properties matching the current fresh preview (cleared when stale/error).
    #[cfg(test)]
    pub preview_mass_props: Option<MassProperties>,
    /// Canonical OCCT B-Rep SHA-256 of the current fresh preview solid (cleared when stale/error).
    #[cfg(test)]
    pub preview_brep_sha256: Option<String>,
    /// Post-preview TNP registry of the current fresh preview solid (cleared when stale/error).
    #[cfg(test)]
    pub preview_tnp_registry: Option<TnpRegistry>,
    pub preview_revision: u64,
    pub preview_error: Option<String>,
    /// Transient PropertyManager input-validation error (e.g., rejected typed `drag_length_mm` text).
    /// Blocks OK button, green "gültig" banners, and `commit()` until cleared by valid input.
    pub active_input_error: Option<String>,
    /// Unique per-command UI salt preventing stale `egui` text-edit error state from leaking across
    /// cancelled/restarted pending commands.
    pub ui_instance_id: u64,
    pub preview_warning: Option<String>,
    pub preview_failure_report: Option<hainbuch_core::failure::GeometryFailureReport>,
    pub preview_elapsed_ms: f64,
    pub hole_pick_stage: Option<HolePickStage>,
    pub hole_hover_world: Option<[f64; 3]>,
    /// Optional remaining-wall / web thickness readout (mm) captured from `RecognizedHole` for UI transparency.
    pub recognized_hole_remaining_wall_mm: Option<f64>,
    request_generation: u64,
    current_identity: Option<PreviewRequestIdentity>,
    mesh_identity: Option<PreviewRequestIdentity>,
    mesh_generation: u64,
    dispatched_generation: u64,
    dirty_since: Option<Instant>,
    has_initial_preview: bool,
    rebuild_cache: RebuildCache,
    async_worker: Option<AsyncPreviewWorker>,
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
            PendingFeatureType::EditRecognizedHole => (
                "Bohrung bearbeiten".into(),
                FeatureKind::EditRecognizedHole {
                    classification: HoleClassification::Uncertain,
                    edit_kind: RecognizedHoleEditKind::DiameterOnly,
                    wall_face_ids: Vec::new(),
                    bottom_face_ids: Vec::new(),
                    wall_face_signatures: Vec::new(),
                    bottom_face_signatures: Vec::new(),
                    expected_entry_point_f64: [0.0; 3],
                    expected_axis_dir_f64: [0.0, 1.0, 0.0],
                    original_diameter_mm: 0.0,
                    original_depth_mm: 0.0,
                    target_diameter_mm: None,
                    target_depth_mm: None,
                },
            ),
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
            PendingFeatureType::FillPatch => {
                let boundary_ref = if !selected_edges.is_empty() && selected_faces.is_empty() {
                    let edge_signatures = Self::collect_edge_signatures(mesh, selected_edges);
                    Some(SurfaceProfileRef::EdgeChain {
                        edge_ids: selected_edges.to_vec(),
                        edge_signatures,
                        flip_orientation: false,
                    })
                } else if selected_faces.len() == 1 && selected_edges.is_empty() {
                    let fid = selected_faces[0];
                    Some(SurfaceProfileRef::FaceOuterLoop {
                        face_id: fid,
                        face_signature: Self::find_face_signature(mesh, fid),
                        flip_orientation: false,
                    })
                } else {
                    None
                };
                (
                    "Flaeche fuellen".into(),
                    FeatureKind::FillPatch {
                        boundary_3d: Vec::new(),
                        boundary_ref,
                        thickness_mm: 3.0,
                    },
                )
            }
            PendingFeatureType::SurfaceKnit => (
                "Flaechen-Knit".into(),
                FeatureKind::SurfaceKnit {
                    tolerance_mm: 0.001,
                },
            ),
            PendingFeatureType::RuledSurface => {
                let (profile_a_ref, profile_b_ref) =
                    if selected_edges.is_empty() && selected_faces.len() == 2 {
                        let fa = selected_faces[0];
                        let fb = selected_faces[1];
                        (
                            Some(SurfaceProfileRef::FaceOuterLoop {
                                face_id: fa,
                                face_signature: Self::find_face_signature(mesh, fa),
                                flip_orientation: false,
                            }),
                            Some(SurfaceProfileRef::FaceOuterLoop {
                                face_id: fb,
                                face_signature: Self::find_face_signature(mesh, fb),
                                flip_orientation: false,
                            }),
                        )
                    } else if selected_edges.is_empty() && selected_faces.len() == 1 {
                        let fa = selected_faces[0];
                        (
                            Some(SurfaceProfileRef::FaceOuterLoop {
                                face_id: fa,
                                face_signature: Self::find_face_signature(mesh, fa),
                                flip_orientation: false,
                            }),
                            None,
                        )
                    } else {
                        (None, None)
                    };
                (
                    "Regelflaeche".into(),
                    FeatureKind::RuledSurface {
                        loop_a_3d: Vec::new(),
                        loop_b_3d: Vec::new(),
                        profile_a_ref,
                        profile_b_ref,
                        thickness_mm: 0.0,
                    },
                )
            }
            PendingFeatureType::SurfaceTrim => (
                "Flaeche trimmen".into(),
                FeatureKind::SurfaceTrim {
                    plane_origin_mm: [0.0, 0.0, 0.0],
                    plane_normal: [0.0, 1.0, 0.0],
                },
            ),
            PendingFeatureType::SurfaceExtend => {
                let fid = selected_faces.first().copied().unwrap_or(0);
                let sig = if fid > 0 {
                    Self::find_face_signature(mesh, fid)
                } else {
                    None
                };
                (
                    "Flaeche verlaengern".into(),
                    FeatureKind::SurfaceExtend {
                        face_id: fid,
                        face_signature: sig,
                        distance_mm: 10.0,
                    },
                )
            }
            PendingFeatureType::BoundaryPatchG2 => {
                let support_face_id = if selected_faces.len() == 1 {
                    selected_faces.first().copied().filter(|&id| id > 0)
                } else {
                    None
                };
                let support_face_signature =
                    support_face_id.and_then(|fid| Self::find_face_signature(mesh, fid));
                let continuity_mode = if support_face_id.is_some() {
                    Some(BoundaryPatchMode::SupportedG1Tangent)
                } else {
                    Some(BoundaryPatchMode::FreeC0Plate)
                };
                let boundary_ref = if !selected_edges.is_empty() {
                    let edge_signatures = Self::collect_edge_signatures(mesh, selected_edges);
                    Some(SurfaceProfileRef::EdgeChain {
                        edge_ids: selected_edges.to_vec(),
                        edge_signatures,
                        flip_orientation: false,
                    })
                } else {
                    None
                };
                (
                    "Grenzflicken".into(),
                    FeatureKind::BoundaryPatchG2 {
                        boundary_3d: Vec::new(),
                        boundary_ref,
                        interior_guides_3d: Vec::new(),
                        thickness_mm: 3.0,
                        support_face_id,
                        support_face_signature,
                        continuity_mode,
                    },
                )
            }
            PendingFeatureType::GuideLoft => {
                let (start_profile_ref, end_profile_ref) =
                    if selected_edges.is_empty() && selected_faces.len() == 2 {
                        let fa = selected_faces[0];
                        let fb = selected_faces[1];
                        (
                            Some(SurfaceProfileRef::FaceOuterLoop {
                                face_id: fa,
                                face_signature: Self::find_face_signature(mesh, fa),
                                flip_orientation: false,
                            }),
                            Some(SurfaceProfileRef::FaceOuterLoop {
                                face_id: fb,
                                face_signature: Self::find_face_signature(mesh, fb),
                                flip_orientation: false,
                            }),
                        )
                    } else {
                        (None, None)
                    };
                let guide_ref = if !selected_edges.is_empty() && selected_faces.is_empty() {
                    let edge_signatures = Self::collect_edge_signatures(mesh, selected_edges);
                    Some(SurfaceGuideRef::EdgeChain {
                        edge_ids: selected_edges.to_vec(),
                        edge_signatures,
                        flip_orientation: false,
                    })
                } else {
                    None
                };
                (
                    "Leitkurven-Loft".into(),
                    FeatureKind::GuideLoft {
                        start_loop_3d: Vec::new(),
                        end_loop_3d: Vec::new(),
                        guide_curve_3d: Vec::new(),
                        start_profile_ref,
                        end_profile_ref,
                        guide_ref,
                        num_sections: 8,
                        twist_deg: 0.0,
                    },
                )
            }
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
            pending_pattern_thread: None,
            edit_index: None,
            preview_enabled: true,
            preview_dirty: true,
            preview_stale: true,
            preview_mesh: None,
            preview_plane_frame: None,
            preview_heal_report: None,
            preview_surface_continuity: None,
            show_surface_zebra_diagnostic: false,
            #[cfg(test)]
            preview_mass_props: None,
            #[cfg(test)]
            preview_brep_sha256: None,
            #[cfg(test)]
            preview_tnp_registry: None,
            preview_revision: 500_000,
            preview_error: None,
            active_input_error: None,
            ui_instance_id: next_pending_cmd_ui_id(),
            preview_warning: None,
            preview_failure_report: None,
            preview_elapsed_ms: 0.0,
            hole_pick_stage,
            hole_hover_world: None,
            recognized_hole_remaining_wall_mm: None,
            request_generation: 1,
            current_identity: None,
            mesh_identity: None,
            mesh_generation: 0,
            dispatched_generation: 0,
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
        self.mark_dirty();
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
            pending_pattern_thread: None,
            edit_index: None,
            preview_enabled: true,
            preview_dirty: true,
            preview_stale: true,
            preview_mesh: None,
            preview_plane_frame: None,
            preview_heal_report: None,
            preview_surface_continuity: None,
            show_surface_zebra_diagnostic: false,
            #[cfg(test)]
            preview_mass_props: None,
            #[cfg(test)]
            preview_brep_sha256: None,
            #[cfg(test)]
            preview_tnp_registry: None,
            preview_revision: 500_000,
            preview_error: None,
            active_input_error: None,
            ui_instance_id: next_pending_cmd_ui_id(),
            preview_warning: None,
            preview_failure_report: None,
            preview_elapsed_ms: 0.0,
            hole_pick_stage: None,
            hole_hover_world: None,
            recognized_hole_remaining_wall_mm: None,
            request_generation: 1,
            current_identity: None,
            mesh_identity: None,
            mesh_generation: 0,
            dispatched_generation: 0,
            dirty_since: None,
            has_initial_preview: false,
            rebuild_cache: RebuildCache::default(),
            async_worker: None,
        }
    }

    /// Checked fail-closed constructor for direct reversible editing of a FeatureWorks-recognized
    /// `BlindFlat` or `Through` hole on a single watertight B-Rep solid.
    pub fn try_start_edit_recognized_hole(
        hole: &RecognizedHole,
        mesh: Option<&RenderMesh>,
    ) -> Result<Self, String> {
        if !hole.editable || !hole.classification.supports_direct_edit() {
            return Err(hole.edit_blocked_reason.clone().unwrap_or_else(|| {
                format!(
                    "Bohrung ({:?}) wird nicht direkt unterstuetzt (E_UNSUPPORTED).",
                    hole.classification
                )
            }));
        }
        if hole.solid_count > 1 {
            return Err(format!(
                "Mehrkoerper-Bauteil (solid_count={}) — direkte Bohrungsbearbeitung erfordert exakt 1 Solid (fail-closed).",
                hole.solid_count
            ));
        }
        let wall_face_ids = if !hole.wall_face_ids.is_empty() {
            hole.wall_face_ids.clone()
        } else {
            hole.face_ids.clone()
        };
        if wall_face_ids.is_empty() || wall_face_ids.contains(&0) {
            return Err(
                "Bohrungsbearbeitung erfordert gueltige Wandflaechen-IDs (fail-closed).".into(),
            );
        }
        let bottom_face_ids = hole.bottom_face_ids.clone();
        if hole.classification == HoleClassification::BlindFlat
            && (bottom_face_ids.is_empty() || bottom_face_ids.contains(&0))
        {
            return Err(
                "Flaches Sackloch (BlindFlat) erfordert eine gueltige Bodenflaechen-Referenz (fail-closed)."
                    .into(),
            );
        }
        if hole.classification == HoleClassification::Through && !bottom_face_ids.is_empty() {
            return Err(
                "Durchgangsbohrung (Through) darf keine Bodenflaechen-Referenz enthalten (fail-closed)."
                    .into(),
            );
        }
        let collect_sigs = |ids: &[u32]| -> Result<Vec<FaceSignature>, String> {
            match mesh {
                Some(m) => {
                    let mut sigs = Vec::with_capacity(ids.len());
                    for &fid in ids {
                        let Some(f) = m.faces.iter().find(|f| f.id == fid) else {
                            return Err(format!(
                                "Bohrungsflaeche #{fid} im aktuellen Mesh nicht gefunden (Bericht veraltet — bitte neu analysieren)."
                            ));
                        };
                        sigs.push(FaceSignature::from(f));
                    }
                    Ok(sigs)
                }
                None => Ok(Vec::new()),
            }
        };
        let wall_face_signatures = collect_sigs(&wall_face_ids)?;
        let bottom_face_signatures = collect_sigs(&bottom_face_ids)?;
        let edit_kind = match hole.classification {
            HoleClassification::Through => RecognizedHoleEditKind::DiameterOnly,
            HoleClassification::BlindFlat => RecognizedHoleEditKind::DepthOnly,
            _ => RecognizedHoleEditKind::DiameterOnly,
        };
        let target_depth_mm = if hole.classification == HoleClassification::BlindFlat {
            Some(hole.depth_mm)
        } else {
            None
        };
        let name = format!("Bohrung Ø{:.1} bearbeiten", hole.diameter_mm);
        Ok(Self {
            cmd_type: PendingFeatureType::EditRecognizedHole,
            name,
            kind: FeatureKind::EditRecognizedHole {
                classification: hole.classification,
                edit_kind,
                wall_face_ids,
                bottom_face_ids,
                wall_face_signatures,
                bottom_face_signatures,
                expected_entry_point_f64: hole.entry_point_f64,
                expected_axis_dir_f64: hole.axis_dir,
                original_diameter_mm: hole.diameter_mm,
                original_depth_mm: hole.depth_mm,
                target_diameter_mm: Some(hole.diameter_mm),
                target_depth_mm,
            },
            pending_pattern_thread: None,
            edit_index: None,
            preview_enabled: true,
            preview_dirty: true,
            preview_stale: true,
            preview_mesh: None,
            preview_plane_frame: None,
            preview_heal_report: None,
            preview_surface_continuity: None,
            show_surface_zebra_diagnostic: false,
            #[cfg(test)]
            preview_mass_props: None,
            #[cfg(test)]
            preview_brep_sha256: None,
            #[cfg(test)]
            preview_tnp_registry: None,
            preview_revision: 500_000,
            preview_error: None,
            active_input_error: None,
            ui_instance_id: next_pending_cmd_ui_id(),
            preview_warning: None,
            preview_failure_report: None,
            preview_elapsed_ms: 0.0,
            hole_pick_stage: None,
            hole_hover_world: None,
            recognized_hole_remaining_wall_mm: hole.remaining_wall_mm,
            request_generation: 1,
            current_identity: None,
            mesh_identity: None,
            mesh_generation: 0,
            dispatched_generation: 0,
            dirty_since: None,
            has_initial_preview: false,
            rebuild_cache: RebuildCache::default(),
            async_worker: None,
        })
    }

    /// Synchronizes `edit_kind` on `BlindFlat` `FeatureKind::EditRecognizedHole` from target
    /// diameter/depth without silently stripping an illegal depth target on `Through` holes
    /// (so `Through` + depth stays strictly fail-closed).
    pub fn normalize_edit_recognized_hole_kind(kind: &mut FeatureKind) {
        if let FeatureKind::EditRecognizedHole {
            classification,
            edit_kind,
            original_diameter_mm,
            original_depth_mm,
            target_diameter_mm,
            target_depth_mm,
            ..
        } = kind
        {
            if *classification == HoleClassification::BlindFlat {
                let dia_changed = target_diameter_mm
                    .is_some_and(|d| !d.is_finite() || (d - *original_diameter_mm).abs() >= 2e-4);
                let depth_changed = target_depth_mm
                    .is_some_and(|h| !h.is_finite() || (h - *original_depth_mm).abs() >= 1e-4);
                *edit_kind = match (dia_changed, depth_changed) {
                    (true, true) => RecognizedHoleEditKind::DiameterAndDepth,
                    (true, false) => RecognizedHoleEditKind::DiameterOnly,
                    (false, true) => RecognizedHoleEditKind::DepthOnly,
                    (false, false) => RecognizedHoleEditKind::DepthOnly,
                };
            }
        }
    }

    /// Strict fail-closed input validation for `FeatureKind::EditRecognizedHole` (used in instant
    /// preview gating, PropertyManager OK gating, and atomic commit).
    pub fn validate_edit_recognized_hole_kind(kind: &FeatureKind) -> Result<(), String> {
        let FeatureKind::EditRecognizedHole {
            classification,
            edit_kind,
            wall_face_ids,
            bottom_face_ids,
            original_diameter_mm,
            original_depth_mm,
            target_diameter_mm,
            target_depth_mm,
            ..
        } = kind
        else {
            return Ok(());
        };
        if !classification.supports_direct_edit() {
            return Err(format!(
                "Nicht unterstuetzte Bohrungsgeometrie (E_UNSUPPORTED): {:?} wird nicht direkt bearbeitet.",
                classification
            ));
        }
        if wall_face_ids.is_empty() || wall_face_ids.contains(&0) {
            return Err(
                "Bohrungsbearbeitung erfordert mindestens eine gueltige Wandflaechen-Referenz."
                    .into(),
            );
        }
        if bottom_face_ids.contains(&0) {
            return Err("Ungueltige Bodenflaechen-ID #0 in Bohrungsreferenz.".into());
        }
        if *classification == HoleClassification::BlindFlat && bottom_face_ids.is_empty() {
            return Err(
                "Sackloch-Bearbeitung (BlindFlat) erfordert eine Bodenflaechen-Referenz.".into(),
            );
        }
        if *classification == HoleClassification::Through {
            if !bottom_face_ids.is_empty() {
                return Err(
                    "Durchgangsbohrung (Through) darf keine Bodenflaechen-Referenz enthalten."
                        .into(),
                );
            }
            if target_depth_mm.is_some()
                || matches!(
                    edit_kind,
                    RecognizedHoleEditKind::DepthOnly | RecognizedHoleEditKind::DiameterAndDepth
                )
            {
                return Err(
                    "Tiefenaenderung auf einer Durchgangsbohrung ist nicht zulaessig (fail-closed)."
                        .into(),
                );
            }
        }
        if let Some(d) = *target_diameter_mm {
            if !d.is_finite() || d <= 0.1 || d > 1e5 {
                return Err(
                    "Ziel-Durchmesser muss endlich und groesser als 0,1 mm (<= 100000 mm) sein."
                        .into(),
                );
            }
        }
        if let Some(h) = *target_depth_mm {
            if !h.is_finite() || h <= 0.1 || h > 1e5 {
                return Err(
                    "Ziel-Tiefe muss endlich und groesser als 0,1 mm (<= 100000 mm) sein.".into(),
                );
            }
        }
        let dia_changed =
            target_diameter_mm.is_some_and(|d| (d - *original_diameter_mm).abs() >= 2e-4);
        let depth_changed = *classification == HoleClassification::BlindFlat
            && target_depth_mm.is_some_and(|h| (h - *original_depth_mm).abs() >= 1e-4);
        if !dia_changed && !depth_changed {
            return Err(if *classification == HoleClassification::Through {
                "Keine Aenderung (No-op): Bitte Ziel-Durchmesser aendern.".into()
            } else {
                "Keine Aenderung (No-op): Bitte Ziel-Durchmesser oder Ziel-Tiefe aendern.".into()
            });
        }
        let wants_dia = matches!(
            edit_kind,
            RecognizedHoleEditKind::DiameterOnly | RecognizedHoleEditKind::DiameterAndDepth
        );
        let wants_depth = matches!(
            edit_kind,
            RecognizedHoleEditKind::DepthOnly | RecognizedHoleEditKind::DiameterAndDepth
        );
        if wants_dia && target_diameter_mm.is_none() {
            return Err("Ziel-Durchmesser fehlt fuer Durchmesseraenderung.".into());
        }
        if wants_depth && target_depth_mm.is_none() {
            return Err("Ziel-Tiefe fehlt fuer Tiefenaenderung.".into());
        }
        Ok(())
    }

    /// Fail-closed UI OK-button readiness check for `EditRecognizedHole`: OK is enabled ONLY when
    /// inputs are valid AND a fresh, error-free Async-`f64` preview exists for the exact current state.
    pub fn edit_recognized_hole_ok_block_reason(&self) -> Option<String> {
        if !matches!(self.kind, FeatureKind::EditRecognizedHole { .. }) {
            return None;
        }
        if let Err(err) = Self::validate_edit_recognized_hole_kind(&self.kind) {
            return Some(err);
        }
        if !self.preview_enabled {
            return Some(
                "Bitte 3D-Vorschau aktivieren — OK erfordert eine frische, gueltige Async-f64-Vorschau."
                    .into(),
            );
        }
        if let Some(ref err) = self.preview_error {
            return Some(err.clone());
        }
        if !self.is_preview_current() || self.current_preview_mesh_if_fresh().is_none() {
            return Some(
                "Async-f64-Vorschau wird berechnet oder ist veraltet — OK erst nach gueltiger Vorschau aktiv."
                    .into(),
            );
        }
        None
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
            self.cancel_preview();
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
            self.mark_dirty();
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
            self.cancel_preview();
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

    /// Returns the cached live 3D preview `PlaneFrame` ONLY when preview is enabled and fresh.
    pub fn cached_ref_plane_frame(&self) -> Option<PlaneFrame> {
        self.current_ref_plane_frame_if_fresh()
    }

    /// Returns the live 3D preview `PlaneFrame` ONLY when the preview is enabled and matches
    /// the current `(request_generation, current_identity)`.
    pub fn current_ref_plane_frame_if_fresh(&self) -> Option<PlaneFrame> {
        if !self.preview_enabled || !self.is_preview_current() {
            return None;
        }
        self.preview_plane_frame
    }

    fn hole_pick_stage_tag(&self) -> Option<&'static str> {
        match self.hole_pick_stage {
            None => None,
            Some(HolePickStage::SelectFace) => Some("SelectFace"),
            Some(HolePickStage::PlacePoint { .. }) => Some("PlacePoint"),
            Some(HolePickStage::PointPlaced { .. }) => Some("PointPlaced"),
        }
    }

    fn find_face_signature(mesh: Option<&RenderMesh>, face_id: u32) -> Option<FaceSignature> {
        if face_id == 0 {
            return None;
        }
        mesh.and_then(|m| {
            m.faces
                .iter()
                .find(|f| f.id == face_id)
                .map(FaceSignature::from)
        })
    }

    fn collect_edge_signatures(mesh: Option<&RenderMesh>, edge_ids: &[u32]) -> Vec<EdgeSignature> {
        let Some(m) = mesh else {
            return Vec::new();
        };
        let mut sigs = Vec::with_capacity(edge_ids.len());
        for &eid in edge_ids {
            if let Some(edge) = m.edges.iter().find(|e| e.id == eid) {
                sigs.push(EdgeSignature::from(edge));
            }
        }
        if sigs.len() == edge_ids.len() {
            sigs
        } else {
            Vec::new()
        }
    }

    fn backfill_surface_profile_ref_signatures(
        profile_ref: &mut SurfaceProfileRef,
        mesh: Option<&RenderMesh>,
    ) {
        match profile_ref {
            SurfaceProfileRef::FaceOuterLoop {
                face_id,
                face_signature,
                ..
            } => {
                if face_signature.is_none() && *face_id > 0 {
                    *face_signature = Self::find_face_signature(mesh, *face_id);
                }
            }
            SurfaceProfileRef::EdgeChain {
                edge_ids,
                edge_signatures,
                ..
            } => {
                if edge_signatures.len() != edge_ids.len() && !edge_ids.is_empty() {
                    *edge_signatures = Self::collect_edge_signatures(mesh, edge_ids);
                }
            }
            SurfaceProfileRef::SketchProfile { .. } | SurfaceProfileRef::ManualPoints3D { .. } => {}
        }
    }

    fn backfill_surface_guide_ref_signatures(
        guide_ref: &mut SurfaceGuideRef,
        mesh: Option<&RenderMesh>,
    ) {
        if let SurfaceGuideRef::EdgeChain {
            edge_ids,
            edge_signatures,
            ..
        } = guide_ref
        {
            if edge_signatures.len() != edge_ids.len() && !edge_ids.is_empty() {
                *edge_signatures = Self::collect_edge_signatures(mesh, edge_ids);
            }
        }
    }

    fn validate_points_3d_loop(label: &str, pts: &[[f64; 3]]) -> Result<(), String> {
        if pts.len() < 3 {
            return Err(format!(
                "{label}: Mindestens 3 3D-Eckpunkte fuer geschlossene Randkurve erforderlich (aktuell: {}) / At least 3 points required.",
                pts.len()
            ));
        }
        for (idx, p) in pts.iter().enumerate() {
            if !p[0].is_finite() || !p[1].is_finite() || !p[2].is_finite() {
                return Err(format!(
                    "{label}: Punkt P{} enthaelt ungueltige (nicht endliche) Koordinaten.",
                    idx + 1
                ));
            }
        }
        let mut distinct: Vec<[f64; 3]> = Vec::with_capacity(pts.len());
        let mut perimeter = 0.0_f64;
        for (i, &p) in pts.iter().enumerate() {
            let next = pts[(i + 1) % pts.len()];
            let dx = next[0] - p[0];
            let dy = next[1] - p[1];
            let dz = next[2] - p[2];
            perimeter += (dx * dx + dy * dy + dz * dz).sqrt();
            let already_present = distinct.iter().any(|q| {
                let ex = q[0] - p[0];
                let ey = q[1] - p[1];
                let ez = q[2] - p[2];
                (ex * ex + ey * ey + ez * ez) <= 1e-12
            });
            if !already_present {
                distinct.push(p);
            }
        }
        if distinct.len() < 3 || perimeter <= 1e-4 {
            return Err(format!(
                "{label}: Randkurve ist degeneriert (weniger als 3 eindeutige Punkte oder Umfang <= 0,0001 mm)."
            ));
        }
        let p0 = distinct[0];
        let mut max_area2 = 0.0_f64;
        for i in 1..distinct.len() {
            let ax = distinct[i][0] - p0[0];
            let ay = distinct[i][1] - p0[1];
            let az = distinct[i][2] - p0[2];
            for q in distinct.iter().skip(i + 1) {
                let bx = q[0] - p0[0];
                let by = q[1] - p0[1];
                let bz = q[2] - p0[2];
                let cx = ay * bz - az * by;
                let cy = az * bx - ax * bz;
                let cz = ax * by - ay * bx;
                let cross_norm = (cx * cx + cy * cy + cz * cz).sqrt();
                if cross_norm > max_area2 {
                    max_area2 = cross_norm;
                }
            }
        }
        if max_area2 <= 1e-8 {
            return Err(format!(
                "{label}: Randkurve ist kollinear/degeneriert (keine eingeschlossene Flaeche)."
            ));
        }
        Ok(())
    }

    fn validate_points_3d_curve(label: &str, pts: &[[f64; 3]]) -> Result<(), String> {
        if pts.len() < 2 {
            return Err(format!(
                "{label}: Mindestens 2 3D-Punkte fuer Leitkurve erforderlich (aktuell: {}) / At least 2 points required.",
                pts.len()
            ));
        }
        for (idx, p) in pts.iter().enumerate() {
            if !p[0].is_finite() || !p[1].is_finite() || !p[2].is_finite() {
                return Err(format!(
                    "{label}: Leitpunkt P{} enthaelt ungueltige (nicht endliche) Koordinaten.",
                    idx + 1
                ));
            }
        }
        let mut length = 0.0_f64;
        for pair in pts.windows(2) {
            let dx = pair[1][0] - pair[0][0];
            let dy = pair[1][1] - pair[0][1];
            let dz = pair[1][2] - pair[0][2];
            length += (dx * dx + dy * dy + dz * dz).sqrt();
        }
        if length <= 1e-4 {
            return Err(format!(
                "{label}: Leitkurve ist degeneriert (Laenge <= 0,0001 mm)."
            ));
        }
        Ok(())
    }

    fn validate_surface_profile_input(
        label: &str,
        profile_ref: Option<&SurfaceProfileRef>,
        legacy_pts: &[[f64; 3]],
    ) -> Result<(), String> {
        match profile_ref {
            Some(SurfaceProfileRef::SketchProfile { sketch_id, .. }) => {
                if *sketch_id == 0 {
                    return Err(format!(
                        "{label}: Bitte eine gueltige 2D-/3D-Skizze auswaehlen / Please select a valid 2D/3D sketch."
                    ));
                }
                Ok(())
            }
            Some(SurfaceProfileRef::FaceOuterLoop {
                face_id,
                face_signature,
                ..
            }) => {
                if *face_id == 0 && face_signature.is_none() {
                    return Err(format!(
                        "{label}: Keine 3D-Flaeche fuer Aussenkontur gebunden / No 3D face bound for outer loop."
                    ));
                }
                Ok(())
            }
            Some(SurfaceProfileRef::EdgeChain {
                edge_ids,
                edge_signatures,
                ..
            }) => {
                if edge_ids.is_empty() && edge_signatures.is_empty() {
                    return Err(format!(
                        "{label}: Kantenkette ist leer — bitte 3D-Kanten waehlen / Edge chain is empty."
                    ));
                }
                if edge_ids.contains(&0) {
                    return Err(format!(
                        "{label}: Kantenkette enthaelt ungueltige Kanten-ID #0."
                    ));
                }
                Ok(())
            }
            Some(SurfaceProfileRef::ManualPoints3D { points_3d, .. }) => {
                Self::validate_points_3d_loop(label, points_3d)
            }
            None => {
                if legacy_pts.is_empty() {
                    return Err(format!(
                        "{label}: Kein Profil / keine Randkurve gewaehlt — bitte 2D-/3D-Skizze, 3D-Flaeche oder Kantenkette waehlen / Missing required profile or boundary."
                    ));
                }
                Self::validate_points_3d_loop(label, legacy_pts)
            }
        }
    }

    fn validate_surface_guide_input(
        label: &str,
        guide_ref: Option<&SurfaceGuideRef>,
        legacy_pts: &[[f64; 3]],
    ) -> Result<(), String> {
        match guide_ref {
            Some(SurfaceGuideRef::SketchCurve { sketch_id, .. }) => {
                if *sketch_id == 0 {
                    return Err(format!(
                        "{label}: Bitte eine gueltige 3D-/2D-Leitkurvenskizze waehlen / Please select a valid guide sketch."
                    ));
                }
                Ok(())
            }
            Some(SurfaceGuideRef::EdgeChain {
                edge_ids,
                edge_signatures,
                ..
            }) => {
                if edge_ids.is_empty() && edge_signatures.is_empty() {
                    return Err(format!(
                        "{label}: Leitkurven-Kantenkette ist leer / Guide edge chain is empty."
                    ));
                }
                if edge_ids.contains(&0) {
                    return Err(format!(
                        "{label}: Leitkurven-Kantenkette enthaelt ungueltige Kanten-ID #0."
                    ));
                }
                Ok(())
            }
            Some(SurfaceGuideRef::ManualPoints3D { points_3d, .. }) => {
                Self::validate_points_3d_curve(label, points_3d)
            }
            None => {
                if legacy_pts.is_empty() {
                    return Err(format!(
                        "{label}: Keine Leitkurve gewaehlt — bitte 3D-Skizze, 2D-Skizze oder 3D-Kantenkette waehlen / Missing required guide curve."
                    ));
                }
                Self::validate_points_3d_curve(label, legacy_pts)
            }
        }
    }

    fn profiles_are_identically_bound(
        a: Option<&SurfaceProfileRef>,
        b: Option<&SurfaceProfileRef>,
    ) -> bool {
        match (a, b) {
            (
                Some(SurfaceProfileRef::SketchProfile {
                    sketch_id: sa,
                    profile_index: pa,
                    ..
                }),
                Some(SurfaceProfileRef::SketchProfile {
                    sketch_id: sb,
                    profile_index: pb,
                    ..
                }),
            ) => *sa > 0 && sa == sb && pa == pb,
            (
                Some(SurfaceProfileRef::FaceOuterLoop { face_id: fa, .. }),
                Some(SurfaceProfileRef::FaceOuterLoop { face_id: fb, .. }),
            ) => *fa > 0 && fa == fb,
            _ => false,
        }
    }

    fn validate_surfacing_kind(&self) -> Result<(), String> {
        match &self.kind {
            FeatureKind::FillPatch {
                boundary_3d,
                boundary_ref,
                thickness_mm,
            } => {
                Self::validate_surface_profile_input(
                    "Flaeche fuellen (Randkurve)",
                    boundary_ref.as_ref(),
                    boundary_3d,
                )?;
                if !thickness_mm.is_finite() || *thickness_mm <= 1e-4 || *thickness_mm > 500.0 {
                    return Err(
                        "Flaeche fuellen: Patch-Dicke muss endlich und zwischen 0,0001 und 500 mm liegen."
                            .into(),
                    );
                }
                Ok(())
            }
            FeatureKind::RuledSurface {
                loop_a_3d,
                loop_b_3d,
                profile_a_ref,
                profile_b_ref,
                thickness_mm,
            } => {
                Self::validate_surface_profile_input(
                    "Regelflaeche Profil A",
                    profile_a_ref.as_ref(),
                    loop_a_3d,
                )?;
                Self::validate_surface_profile_input(
                    "Regelflaeche Profil B",
                    profile_b_ref.as_ref(),
                    loop_b_3d,
                )?;
                if Self::profiles_are_identically_bound(
                    profile_a_ref.as_ref(),
                    profile_b_ref.as_ref(),
                ) {
                    return Err(
                        "Regelflaeche: Profil A und Profil B duerfen nicht identisch sein (keine degenerierte Null-Flaeche)."
                            .into(),
                    );
                }
                if !thickness_mm.is_finite() || *thickness_mm < 0.0 || *thickness_mm > 500.0 {
                    return Err(
                        "Regelflaeche: Wanddicke muss endlich und in [0, 500] mm liegen.".into(),
                    );
                }
                Ok(())
            }
            FeatureKind::SurfaceExtend {
                face_id,
                face_signature,
                distance_mm,
            } => {
                if *face_id == 0 && face_signature.is_none() {
                    return Err(
                        "Flaeche verlaengern: Keine Flaeche gewaehlt — bitte 3D-Flaeche im Viewport waehlen (kein automatischer Fallback) / No face selected."
                            .into(),
                    );
                }
                if !distance_mm.is_finite() || *distance_mm < 0.05 || *distance_mm > 5000.0 {
                    return Err(
                        "Flaeche verlaengern: Verlaengerung muss endlich und in [0,05, 5000] mm liegen."
                            .into(),
                    );
                }
                Ok(())
            }
            FeatureKind::BoundaryPatchG2 {
                boundary_3d,
                boundary_ref,
                interior_guides_3d,
                thickness_mm,
                support_face_id,
                support_face_signature,
                continuity_mode,
            } => {
                Self::validate_surface_profile_input(
                    "Grenzflicken (Randkurve)",
                    boundary_ref.as_ref(),
                    boundary_3d,
                )?;
                for (idx, pt) in interior_guides_3d.iter().enumerate() {
                    if !pt[0].is_finite() || !pt[1].is_finite() || !pt[2].is_finite() {
                        return Err(format!(
                            "Grenzflicken: Innenleitpunkt #{} enthaelt nicht-endliche Koordinaten.",
                            idx + 1
                        ));
                    }
                }
                if !thickness_mm.is_finite() || *thickness_mm <= 1e-4 || *thickness_mm > 500.0 {
                    return Err(
                        "Grenzflicken: Patch-Dicke muss endlich und zwischen 0,0001 und 500 mm liegen."
                            .into(),
                    );
                }
                let has_support =
                    support_face_id.is_some_and(|id| id > 0) || support_face_signature.is_some();
                let mode = BoundaryPatchMode::effective_for_legacy(*continuity_mode, has_support);
                if mode.requires_support_face() && !has_support {
                    let mode_lbl = match mode {
                        BoundaryPatchMode::SupportedG1Tangent => "G1-Tangential",
                        BoundaryPatchMode::SupportedG2Curvature => "G2-Kruemmungsstetig",
                        BoundaryPatchMode::FreeC0Plate => "C0",
                    };
                    return Err(format!(
                        "Grenzflicken ({mode_lbl}): Stuetzflaeche erforderlich — bitte 3D-Stuetzflaeche binden oder Modus auf 'Freie C0-Plattenflaeche' stellen / Support face required."
                    ));
                }
                Ok(())
            }
            FeatureKind::GuideLoft {
                start_loop_3d,
                end_loop_3d,
                guide_curve_3d,
                start_profile_ref,
                end_profile_ref,
                guide_ref,
                num_sections,
                twist_deg,
            } => {
                Self::validate_surface_profile_input(
                    "Leitkurven-Loft Start-Profil",
                    start_profile_ref.as_ref(),
                    start_loop_3d,
                )?;
                Self::validate_surface_profile_input(
                    "Leitkurven-Loft End-Profil",
                    end_profile_ref.as_ref(),
                    end_loop_3d,
                )?;
                if Self::profiles_are_identically_bound(
                    start_profile_ref.as_ref(),
                    end_profile_ref.as_ref(),
                ) {
                    return Err(
                        "Leitkurven-Loft: Start- und End-Profil duerfen nicht identisch sein."
                            .into(),
                    );
                }
                Self::validate_surface_guide_input(
                    "Leitkurven-Loft Leitkurve",
                    guide_ref.as_ref(),
                    guide_curve_3d,
                )?;
                if *num_sections < 2 || *num_sections > 64 {
                    return Err(
                        "Leitkurven-Loft: Zwischenschnitte muessen zwischen 2 und 64 liegen."
                            .into(),
                    );
                }
                if !twist_deg.is_finite() || twist_deg.abs() > 720.0 {
                    return Err(
                        "Leitkurven-Loft: Torsion muss endlich und in [-720, 720] deg liegen."
                            .into(),
                    );
                }
                Ok(())
            }
            FeatureKind::SurfaceKnit { tolerance_mm } => {
                if !tolerance_mm.is_finite() || *tolerance_mm < 1e-6 || *tolerance_mm > 10.0 {
                    return Err(
                        "Flaechen-Knit: Naehtoleranz muss endlich und in [1e-6, 10.0] mm liegen."
                            .into(),
                    );
                }
                Ok(())
            }
            FeatureKind::SurfaceTrim {
                plane_origin_mm,
                plane_normal,
            } => {
                if !plane_origin_mm.iter().all(|v| v.is_finite())
                    || !plane_normal.iter().all(|v| v.is_finite())
                {
                    return Err("Flaeche trimmen: Schnittebene enthaelt ungueltige Werte.".into());
                }
                let n2 = plane_normal[0] * plane_normal[0]
                    + plane_normal[1] * plane_normal[1]
                    + plane_normal[2] * plane_normal[2];
                if n2 < 1e-12 {
                    return Err("Flaeche trimmen: Normalenvektor darf nicht (0, 0, 0) sein.".into());
                }
                Ok(())
            }
            _ => Ok(()),
        }
    }

    fn clear_stale_preview_output(&mut self) {
        self.preview_mesh = None;
        self.preview_plane_frame = None;
        self.preview_heal_report = None;
        self.preview_surface_continuity = None;
        #[cfg(test)]
        {
            self.preview_mass_props = None;
            self.preview_brep_sha256 = None;
            self.preview_tnp_registry = None;
        }
        self.preview_error = None;
        self.preview_warning = None;
        self.preview_failure_report = None;
        self.mesh_identity = None;
        self.mesh_generation = 0;
    }

    /// Returns the live B-Rep seam continuity verification report ONLY when the preview is current
    /// (matches active `(request_generation, current_identity)` and is never stale).
    pub fn current_preview_surface_continuity_if_fresh(
        &self,
    ) -> Option<&SurfaceSeamContinuityReport> {
        if !self.is_preview_current() {
            return None;
        }
        self.preview_surface_continuity.as_ref()
    }

    /// Computes the immutable cryptographic [`PreviewRequestIdentity`] for the current
    /// document, resolved planes, active solid, optional mesh/TNP registry, and command parameters.
    pub fn compute_preview_request_identity(
        &self,
        doc: &PartDocument,
        resolved_planes: &[ResolvedRefPlane],
        solid: Option<&BrepSolid>,
        existing_mesh: Option<&RenderMesh>,
        tnp_registry: Option<&TnpRegistry>,
    ) -> PreviewRequestIdentity {
        PreviewRequestIdentity::compute(
            doc,
            resolved_planes,
            solid,
            existing_mesh,
            tnp_registry,
            &self.name,
            &self.kind,
            self.edit_index,
            self.hole_pick_stage_tag(),
        )
    }

    /// Marks the command dirty immediately (pre-debounce): monotonically increments
    /// `request_generation`, cancels/invalidates any superseded background worker job,
    /// clears stale preview output, and sets `preview_dirty = true` / `preview_stale = true`.
    pub fn mark_dirty(&mut self) {
        Self::normalize_edit_recognized_hole_kind(&mut self.kind);
        self.request_generation = self.request_generation.saturating_add(1);
        self.preview_dirty = true;
        self.preview_stale = true;
        self.clear_stale_preview_output();
        if let Some(ref mut worker) = self.async_worker {
            worker.invalidate_before_generation(self.request_generation);
        }
    }

    /// Immediately invalidates the active preview after an external document change (Undo/Redo,
    /// parameter edit, document open, or file switch). Clears any stale Ghost mesh, bumps
    /// `request_generation`, cancels superseded worker jobs, and triggers an immediate rebuild
    /// on the next poll (without waiting for the 60ms slider debounce).
    pub fn invalidate_for_external_change(&mut self) {
        self.request_generation = self.request_generation.saturating_add(1);
        self.current_identity = None;
        self.clear_stale_preview_output();
        self.preview_dirty = true;
        self.preview_stale = true;
        self.dirty_since = None;
        self.has_initial_preview = false;
        if let Some(ref mut worker) = self.async_worker {
            worker.invalidate_before_generation(self.request_generation);
        }
    }

    /// Returns `true` ONLY when the displayed preview output (mesh, plane frame, or diagnostic)
    /// was computed for the exact active `(request_generation, current_identity)` and is neither
    /// dirty, stale, nor superseded by an active background computation.
    pub fn is_preview_current(&self) -> bool {
        self.preview_enabled
            && !self.preview_dirty
            && !self.preview_stale
            && self.current_identity.is_some()
            && self.mesh_identity == self.current_identity
            && self.mesh_generation == self.request_generation
            && !self.is_preview_computing()
    }

    /// Returns the live 3D ghost mesh ONLY when [`Self::is_preview_current`] is `true`,
    /// no preview error is active, and interactive face/point picking is not hiding the ghost.
    /// Stale or errored meshes are NEVER returned.
    pub fn current_preview_mesh_if_fresh(&self) -> Option<&Arc<RenderMesh>> {
        if !self.is_preview_current() || self.preview_error.is_some() {
            return None;
        }
        if matches!(
            self.hole_pick_stage,
            Some(HolePickStage::SelectFace | HolePickStage::PlacePoint { .. })
        ) {
            return None;
        }
        self.preview_mesh.as_ref()
    }

    /// Returns `true` when preview is enabled and is currently dirty, debouncing, computing,
    /// or waiting for an up-to-date result (so the UI can display an explicit pending/stale state).
    pub fn preview_is_stale_or_computing(&self) -> bool {
        self.preview_enabled
            && (self.preview_dirty
                || self.preview_stale
                || self.is_preview_computing()
                || !self.is_preview_current())
    }

    /// Current monotonic request generation owned by this command (incremented pre-debounce).
    #[cfg(test)]
    pub fn request_generation(&self) -> u64 {
        self.request_generation
    }

    /// Generation that produced the currently installed preview output (`0` if none/stale).
    #[cfg(test)]
    pub fn mesh_generation(&self) -> u64 {
        self.mesh_generation
    }

    /// Current observed [`PreviewRequestIdentity`] for this command's live inputs.
    #[cfg(test)]
    pub fn current_identity(&self) -> Option<&PreviewRequestIdentity> {
        self.current_identity.as_ref()
    }

    /// [`PreviewRequestIdentity`] that produced the currently installed preview output.
    #[cfg(test)]
    pub fn mesh_identity(&self) -> Option<&PreviewRequestIdentity> {
        self.mesh_identity.as_ref()
    }

    /// Total count of stale or identity-mismatched background results rejected fail-closed.
    #[cfg(test)]
    pub fn stale_results_discarded(&self) -> u64 {
        self.async_worker
            .as_ref()
            .map_or(0, AsyncPreviewWorker::stale_discarded_count)
    }

    /// Concise human-readable status string explicitly distinguishing fresh, stale/pending,
    /// computing, errored, and disabled preview states (and noting preview is NOT a release).
    pub fn preview_status_summary(&self) -> &'static str {
        if !self.preview_enabled {
            "3D-Vorschau deaktiviert"
        } else if self.is_preview_computing() {
            "3D-Vorschau rechnet..."
        } else if !self.is_preview_current() {
            "3D-Vorschau veraltet (Aktualisierung ausstehend)"
        } else if self.preview_error.is_some() {
            "3D-Vorschau fehlerhaft"
        } else {
            "3D-Vorschau aktuell (keine Fertigungsfreigabe)"
        }
    }

    #[cfg(test)]
    pub fn ensure_async_worker_for_test(&mut self) -> &mut AsyncPreviewWorker {
        self.async_worker
            .get_or_insert_with(AsyncPreviewWorker::new)
    }

    /// Pre-debounce invalidation gate shared by async and sync preview paths.
    /// Runs BEFORE harvesting any worker result and BEFORE the 60ms debounce window.
    fn reconcile_live_identity_pre_debounce(&mut self, live_id: &PreviewRequestIdentity) {
        let identity_changed = self.current_identity.as_ref() != Some(live_id);
        let needs_generation_bump = if self.current_identity.is_some() {
            identity_changed
                || (self.preview_dirty
                    && (self.mesh_generation == self.request_generation
                        || self.dispatched_generation == self.request_generation))
        } else {
            self.mesh_generation == self.request_generation
                || self.dispatched_generation == self.request_generation
        };

        if needs_generation_bump {
            self.request_generation = self.request_generation.saturating_add(1);
        }

        if identity_changed || needs_generation_bump || self.preview_dirty {
            self.current_identity = Some(live_id.clone());
            if let Some(ref mut worker) = self.async_worker {
                worker.invalidate_before_generation(self.request_generation);
            }
            if self.mesh_identity.as_ref() != Some(live_id)
                || self.mesh_generation != self.request_generation
            {
                self.clear_stale_preview_output();
            }
            self.preview_stale = true;
            self.preview_dirty = true;
        }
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
        let mut changed = false;
        match &mut self.kind {
            FeatureKind::Fillet { edge_ids, .. }
            | FeatureKind::Chamfer { edge_ids, .. }
            | FeatureKind::AsymmetricChamfer { edge_ids, .. } => {
                if *edge_ids != edges {
                    *edge_ids = edges.to_vec();
                    changed = true;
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
                    changed = true;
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
                            changed = true;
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
                        changed = true;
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
                            changed = true;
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
                            changed = true;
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
                            changed = true;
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
                            changed = true;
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
                    changed = true;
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
                            changed = true;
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
                            changed = true;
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
                            changed = true;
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
                            changed = true;
                        }
                    }
                }
            }
            _ => {}
        }
        if changed {
            self.mark_dirty();
        }
    }

    /// Recomputes live 3D Ghost Preview mesh or cached `RefPlane` frame ONLY when `preview_dirty`
    /// is true or the live [`PreviewRequestIdentity`] changed, with a 60ms debounce cooldown
    /// during rapid slider/gizmo dragging and an internal incremental `RebuildCache`
    /// (never mutates `doc`, never cold-rebuilds upstream features!).
    ///
    /// Returns `true` if a debounced preview rebuild is still pending (caller should schedule a short repaint).
    #[cfg(test)]
    pub fn update_preview_if_needed(
        &mut self,
        doc: &PartDocument,
        resolved_planes: &[ResolvedRefPlane],
        solid: Option<&BrepSolid>,
        existing_mesh: Option<&RenderMesh>,
    ) -> bool {
        self.update_preview_if_needed_with_tnp_at(
            doc,
            resolved_planes,
            solid,
            existing_mesh,
            None,
            Instant::now(),
        )
    }

    /// Same as [`Self::update_preview_if_needed`] with explicit TNP registry provenance binding.
    pub fn update_preview_if_needed_with_tnp(
        &mut self,
        doc: &PartDocument,
        resolved_planes: &[ResolvedRefPlane],
        solid: Option<&BrepSolid>,
        existing_mesh: Option<&RenderMesh>,
        tnp_registry: Option<&TnpRegistry>,
    ) -> bool {
        self.update_preview_if_needed_with_tnp_at(
            doc,
            resolved_planes,
            solid,
            existing_mesh,
            tnp_registry,
            Instant::now(),
        )
    }

    /// Same as [`Self::update_preview_if_needed`] with an injectable clock (`now`) for deterministic testing.
    #[cfg(test)]
    pub fn update_preview_if_needed_at(
        &mut self,
        doc: &PartDocument,
        resolved_planes: &[ResolvedRefPlane],
        solid: Option<&BrepSolid>,
        existing_mesh: Option<&RenderMesh>,
        now: Instant,
    ) -> bool {
        self.update_preview_if_needed_with_tnp_at(
            doc,
            resolved_planes,
            solid,
            existing_mesh,
            None,
            now,
        )
    }

    /// Full synchronous preview update accepting optional [`TnpRegistry`] provenance and an
    /// injectable clock `now` (never relies on sleeping for debounce tests).
    pub fn update_preview_if_needed_with_tnp_at(
        &mut self,
        doc: &PartDocument,
        resolved_planes: &[ResolvedRefPlane],
        solid: Option<&BrepSolid>,
        existing_mesh: Option<&RenderMesh>,
        tnp_registry: Option<&TnpRegistry>,
        now: Instant,
    ) -> bool {
        if !self.preview_enabled {
            self.cancel_preview();
            return false;
        }
        Self::normalize_edit_recognized_hole_kind(&mut self.kind);

        let live_id = self.compute_preview_request_identity(
            doc,
            resolved_planes,
            solid,
            existing_mesh,
            tnp_registry,
        );
        self.reconcile_live_identity_pre_debounce(&live_id);

        if !self.preview_dirty {
            self.dirty_since = None;
            return false;
        }

        // RefPlane preview is pure O(1) frame math - always update immediately with zero lag
        if let FeatureKind::RefPlane {
            plane, definition, ..
        } = &self.kind
        {
            let resolved_frame = match definition {
                Some(def) => def.resolve_preview_with_mesh(resolved_planes, solid, existing_mesh),
                None => Some(plane.to_frame()),
            };
            self.preview_dirty = false;
            self.dirty_since = None;
            self.clear_stale_preview_output();
            self.has_initial_preview = true;
            self.preview_plane_frame = resolved_frame;
            if self.preview_plane_frame.is_none() {
                self.preview_error =
                    Some("Ebene nicht aufloesbar (Flaeche/Zylinder/Punkte/Eltern pruefen)".into());
            }
            self.mesh_identity = Some(live_id);
            self.mesh_generation = self.request_generation;
            self.preview_stale = false;
            return false;
        }

        // RefAxis / RefPoint / Sketch3D previews are O(1) non-mesh metadata
        if let FeatureKind::RefAxis { direction, .. } = &self.kind {
            let len_sq = direction[0] * direction[0]
                + direction[1] * direction[1]
                + direction[2] * direction[2];
            self.preview_dirty = false;
            self.dirty_since = None;
            self.clear_stale_preview_output();
            self.has_initial_preview = true;
            self.preview_error = if len_sq < 1e-12 {
                Some("Richtungsvektor darf nicht (0, 0, 0) sein".into())
            } else {
                None
            };
            self.mesh_identity = Some(live_id);
            self.mesh_generation = self.request_generation;
            self.preview_stale = false;
            return false;
        }
        if matches!(self.kind, FeatureKind::RefPoint { .. }) {
            self.preview_dirty = false;
            self.dirty_since = None;
            self.clear_stale_preview_output();
            self.has_initial_preview = true;
            self.mesh_identity = Some(live_id);
            self.mesh_generation = self.request_generation;
            self.preview_stale = false;
            return false;
        }
        if let FeatureKind::Sketch3D { sketch } = &self.kind {
            let polylines = sketch.sample_spine_polylines(24);
            self.preview_dirty = false;
            self.dirty_since = None;
            self.clear_stale_preview_output();
            self.has_initial_preview = true;
            self.preview_error = if polylines.is_empty() {
                Some("3D-Skizze enthaelt keine gueltige 3D-Leitkurve (Parameter pruefen)".into())
            } else {
                None
            };
            self.mesh_identity = Some(live_id);
            self.mesh_generation = self.request_generation;
            self.preview_stale = false;
            return false;
        }

        // Interactive 2-step HoleWizard picking hides ghost until point is placed
        if matches!(
            self.hole_pick_stage,
            Some(HolePickStage::SelectFace | HolePickStage::PlacePoint { .. })
        ) {
            self.preview_dirty = false;
            self.dirty_since = None;
            self.clear_stale_preview_output();
            self.mesh_identity = Some(live_id);
            self.mesh_generation = self.request_generation;
            self.preview_stale = false;
            return false;
        }

        // Instant O(1) prerequisite validation runs immediately without waiting for debounce
        if let Some(err_msg) = self.instant_prerequisite_validation_error_for_doc(doc) {
            self.preview_dirty = false;
            self.dirty_since = None;
            self.clear_stale_preview_output();
            self.has_initial_preview = true;
            self.preview_error = Some(err_msg);
            self.mesh_identity = Some(live_id);
            self.mesh_generation = self.request_generation;
            self.preview_stale = false;
            return false;
        }

        // 60ms debounce for interactive dragging after initial preview has rendered
        if self.has_initial_preview {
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
        self.clear_stale_preview_output();
        self.has_initial_preview = true;

        // Fast direct-editing & DeepHeal live ghost preview directly on the active B-Rep solid
        if let Some(s) = solid {
            match &self.kind {
                FeatureKind::DeleteFace { face_ids, .. } => {
                    match s.delete_faces(face_ids) {
                        Ok(res) => {
                            let m = res.tessellate(0.28, 0.35);
                            #[cfg(test)]
                            {
                                self.preview_mass_props = Some(res.mass_properties());
                                self.preview_brep_sha256 = res.canonical_brep_sha256().ok();
                            }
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
                            #[cfg(test)]
                            {
                                self.preview_mass_props = None;
                                self.preview_brep_sha256 = None;
                            }
                        }
                    }
                    self.mesh_identity = Some(live_id);
                    self.mesh_generation = self.request_generation;
                    self.preview_stale = false;
                    return false;
                }
                FeatureKind::MoveFace {
                    face_id, offset_mm, ..
                } => {
                    match s.move_face(*face_id, *offset_mm) {
                        Ok(res) => {
                            let m = res.tessellate(0.28, 0.35);
                            #[cfg(test)]
                            {
                                self.preview_mass_props = Some(res.mass_properties());
                                self.preview_brep_sha256 = res.canonical_brep_sha256().ok();
                            }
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
                            #[cfg(test)]
                            {
                                self.preview_mass_props = None;
                                self.preview_brep_sha256 = None;
                            }
                        }
                    }
                    self.mesh_identity = Some(live_id);
                    self.mesh_generation = self.request_generation;
                    self.preview_stale = false;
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
                                self.mesh_identity = Some(live_id);
                                self.mesh_generation = self.request_generation;
                                self.preview_stale = false;
                                return false;
                            }
                        }
                    } else {
                        plane.to_frame()
                    };
                    match s.split_face(*face_id, &frame) {
                        Ok(res) => {
                            let m = res.tessellate(0.28, 0.35);
                            #[cfg(test)]
                            {
                                self.preview_mass_props = Some(res.mass_properties());
                                self.preview_brep_sha256 = res.canonical_brep_sha256().ok();
                            }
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
                            #[cfg(test)]
                            {
                                self.preview_mass_props = None;
                                self.preview_brep_sha256 = None;
                            }
                        }
                    }
                    self.mesh_identity = Some(live_id);
                    self.mesh_generation = self.request_generation;
                    self.preview_stale = false;
                    return false;
                }
                FeatureKind::DeepHeal => {
                    match s.deep_heal() {
                        Ok((healed, report)) => {
                            self.preview_heal_report = Some(report);
                            #[cfg(test)]
                            {
                                self.preview_mass_props = Some(healed.mass_properties());
                                self.preview_brep_sha256 = healed.canonical_brep_sha256().ok();
                            }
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
                            #[cfg(test)]
                            {
                                self.preview_mass_props = None;
                                self.preview_brep_sha256 = None;
                            }
                        }
                    }
                    self.mesh_identity = Some(live_id);
                    self.mesh_generation = self.request_generation;
                    self.preview_stale = false;
                    return false;
                }
                _ => {}
            }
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
        if let Some(ref pspec) = self.pending_pattern_thread {
            if matches!(
                scratch.feature(fid).map(|f| &f.kind),
                Some(FeatureKind::CircularHolePattern { .. })
            ) {
                let _ = scratch.set_circular_hole_pattern_thread(
                    fid,
                    &pspec.designation,
                    pspec.modeled_3d,
                    pspec.left_hand,
                );
            }
        }
        let out = scratch.rebuild_incremental(&mut self.rebuild_cache, 0.28);
        self.preview_heal_report = out.last_heal_report;
        self.preview_surface_continuity = out.surface_continuity_reports.get(&fid).cloned();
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
            self.preview_error = Some(Self::format_preview_error_for_kind(
                &self.kind,
                &diag.message,
            ));
            self.preview_warning = None;
            self.preview_failure_report = diag.failure_report.clone();
            self.preview_mesh = None;
            #[cfg(test)]
            {
                self.preview_mass_props = None;
                self.preview_brep_sha256 = None;
                self.preview_tnp_registry = None;
            }
        } else {
            self.preview_error = None;
            if let Some(wdiag) = warn_diag {
                self.preview_warning = Some(wdiag.message.clone());
                self.preview_failure_report = wdiag.failure_report.clone();
            } else {
                self.preview_warning = None;
                self.preview_failure_report = None;
            }
            #[cfg(test)]
            {
                self.preview_mass_props = out.solid.as_ref().map(|_| out.mass_props);
                self.preview_brep_sha256 = out
                    .solid
                    .as_ref()
                    .and_then(|s| s.canonical_brep_sha256().ok());
                self.preview_tnp_registry = Some(out.tnp_registry);
            }
            if !out.mesh.positions.is_empty() {
                self.preview_mesh = Some(Arc::new(out.mesh));
                self.preview_revision = self.preview_revision.wrapping_add(1);
            } else {
                self.preview_mesh = None;
            }
        }
        self.mesh_identity = Some(live_id);
        self.mesh_generation = self.request_generation;
        self.preview_stale = false;
        false
    }

    /// Returns `true` for all sheet-metal feature variants.
    pub fn is_sheet_metal_kind(kind: &FeatureKind) -> bool {
        matches!(
            kind,
            FeatureKind::SheetMetal { .. }
                | FeatureKind::SheetBaseFlange { .. }
                | FeatureKind::SheetEdgeFlange { .. }
                | FeatureKind::SheetUnfold { .. }
        )
    }

    fn format_preview_error_for_kind(kind: &FeatureKind, msg: &str) -> String {
        if Self::is_sheet_metal_kind(kind) && !msg.starts_with("Blech") {
            format!("Blech ungültig: {msg}")
        } else {
            msg.to_string()
        }
    }

    fn has_active_prior_sheet_metal_body(doc: &PartDocument) -> bool {
        let limit = doc
            .rollback_count
            .unwrap_or(doc.features.len())
            .min(doc.features.len());
        doc.features[..limit].iter().any(|f| {
            !f.suppressed
                && matches!(
                    f.kind,
                    FeatureKind::SheetBaseFlange { .. } | FeatureKind::SheetMetal { .. }
                )
        })
    }

    /// Validates intrinsic parameters and DIN 6935 flat-pattern feasibility for sheet-metal kinds.
    pub fn validate_sheet_metal_kind(kind: &FeatureKind) -> Result<(), String> {
        match kind {
            FeatureKind::SheetMetal { part } => {
                hainbuch_core::sheet_metal::compute_flat_pattern(part)
                    .map(|_| ())
                    .map_err(|err| format!("Blech ungültig: {err}"))
            }
            FeatureKind::SheetBaseFlange {
                base_width_mm,
                base_depth_mm,
                params,
            } => {
                if !base_width_mm.is_finite() || *base_width_mm <= 0.0 {
                    return Err(format!(
                        "Blech ungültig: Grundplatten-Breite muss endlich und > 0 sein (erhalten: {base_width_mm})"
                    ));
                }
                if !base_depth_mm.is_finite() || *base_depth_mm <= 0.0 {
                    return Err(format!(
                        "Blech ungültig: Grundplatten-Tiefe muss endlich und > 0 sein (erhalten: {base_depth_mm})"
                    ));
                }
                if !params.thickness_mm.is_finite() || params.thickness_mm <= 0.0 {
                    return Err(format!(
                        "Blech ungültig: Blechdicke muss endlich und > 0 sein (erhalten: {})",
                        params.thickness_mm
                    ));
                }
                if !params.bend_radius_mm.is_finite() || params.bend_radius_mm <= 0.0 {
                    return Err(format!(
                        "Blech ungültig: Biegeradius muss endlich und > 0 sein (erhalten: {})",
                        params.bend_radius_mm
                    ));
                }
                if !params.k_factor.is_finite() || !(0.05..=0.95).contains(&params.k_factor) {
                    return Err(format!(
                        "Blech ungültig: K-Faktor muss im Bereich [0.05, 0.95] liegen (erhalten: {})",
                        params.k_factor
                    ));
                }
                if !params.relief_width_mm.is_finite()
                    || params.relief_width_mm < 0.0
                    || !params.relief_depth_mm.is_finite()
                    || params.relief_depth_mm < 0.0
                {
                    return Err(format!(
                        "Blech ungültig: Freischnitt-Maße müssen endlich und >= 0 sein (Breite: {}, Tiefe: {})",
                        params.relief_width_mm, params.relief_depth_mm
                    ));
                }
                let sm = SheetMetalPart {
                    name: "Basisflansch".to_string(),
                    params: *params,
                    base_width_mm: *base_width_mm,
                    base_depth_mm: *base_depth_mm,
                    flanges: Vec::new(),
                    hems: Vec::new(),
                    jogs: Vec::new(),
                    holes: Vec::new(),
                };
                hainbuch_core::sheet_metal::compute_flat_pattern(&sm)
                    .map(|_| ())
                    .map_err(|err| format!("Blech ungültig: {err}"))
            }
            FeatureKind::SheetEdgeFlange { flange } => {
                if !flange.length_mm.is_finite() || flange.length_mm <= 0.0 {
                    return Err(format!(
                        "Blech ungültig: Flanschlänge an {} muss endlich und > 0 sein (erhalten: {})",
                        flange.edge.label_de(),
                        flange.length_mm
                    ));
                }
                if !flange.angle_deg.is_finite() || !(10.0..=170.0).contains(&flange.angle_deg) {
                    return Err(format!(
                        "Blech ungültig: Biegewinkel an {} muss in [10°, 170°] liegen (erhalten: {}°)",
                        flange.edge.label_de(),
                        flange.angle_deg
                    ));
                }
                if let Some(r) = flange.bend_radius_mm {
                    if !r.is_finite() || r <= 0.0 {
                        return Err(format!(
                            "Blech ungültig: Biegeradius an {} muss endlich und > 0 sein (erhalten: {r})",
                            flange.edge.label_de()
                        ));
                    }
                }
                if let Some(rw) = flange.relief_width_mm {
                    if !rw.is_finite() || rw < 0.0 {
                        return Err(format!(
                            "Blech ungültig: Freischnitt-Breite an {} muss endlich und >= 0 sein (erhalten: {rw})",
                            flange.edge.label_de()
                        ));
                    }
                }
                if let Some(rd) = flange.relief_depth_mm {
                    if !rd.is_finite() || rd < 0.0 {
                        return Err(format!(
                            "Blech ungültig: Freischnitt-Tiefe an {} muss endlich und >= 0 sein (erhalten: {rd})",
                            flange.edge.label_de()
                        ));
                    }
                }
                Ok(())
            }
            FeatureKind::SheetUnfold { .. } => Ok(()),
            _ => Ok(()),
        }
    }

    /// Document-aware sheet-metal validation used by preview gating, PropertyManager OK gating,
    /// and atomic commit so invalid sheet metal or missing base bodies can NEVER appear valid.
    pub fn validate_sheet_metal_for_doc(&self, doc: &PartDocument) -> Result<(), String> {
        Self::validate_sheet_metal_kind(&self.kind)?;
        match &self.kind {
            FeatureKind::SheetEdgeFlange { .. } => {
                if !Self::has_active_prior_sheet_metal_body(doc) {
                    return Err(
                        "Blech ungültig: Kantenlasche erfordert einen vorherigen aktiven Blech-Basisflansch."
                            .into(),
                    );
                }
                Ok(())
            }
            FeatureKind::SheetUnfold { .. } => {
                if !Self::has_active_prior_sheet_metal_body(doc) {
                    return Err(
                        "Blech ungültig: Abwicklung erfordert einen vorherigen aktiven Blech-Basisflansch."
                            .into(),
                    );
                }
                Ok(())
            }
            _ => Ok(()),
        }
    }

    fn instant_prerequisite_validation_error_for_doc(&self, doc: &PartDocument) -> Option<String> {
        match &self.kind {
            FeatureKind::Shell {
                remove_face_ids, ..
            } if remove_face_ids.is_empty() => Some(
                "Bitte mindestens 1 Oeffnungsflaeche im 3D-Viewport anklicken (kein automatischer Fallback)"
                    .into(),
            ),
            FeatureKind::DeleteFace { face_ids, .. } if face_ids.is_empty() => Some(
                "Bitte mindestens 1 Flaeche im 3D-Viewport zum Loeschen auswaehlen (kein automatischer Fallback)"
                    .into(),
            ),
            FeatureKind::DeleteFace { face_ids, .. } if face_ids.contains(&0) => Some(
                "Ungueltige Flaechen-ID #0 in Flaeche loeschen (IDs sind 1-basiert)".into(),
            ),
            FeatureKind::MoveFace {
                face_id, offset_mm, ..
            } => {
                if *face_id == 0 {
                    Some(
                        "Bitte eine planare oder zylindrische Flaeche im 3D-Viewport auswaehlen (kein automatischer Fallback)"
                            .into(),
                    )
                } else if !offset_mm.is_finite()
                    || offset_mm.abs() < 1e-4
                    || offset_mm.abs() > 1e5
                {
                    Some(
                        "Versatz muss endlich sein und betragsmaessig zwischen 0,0001 mm und 100000 mm liegen"
                            .into(),
                    )
                } else {
                    None
                }
            }
            FeatureKind::SplitFace { face_id, .. } if *face_id == 0 => Some(
                "Bitte eine 3D-Flaeche zum Teilen auswaehlen (kein automatischer Fallback)".into(),
            ),
            FeatureKind::EditRecognizedHole { .. } => {
                Self::validate_edit_recognized_hole_kind(&self.kind).err()
            }
            FeatureKind::ThickenSurface {
                face_id,
                thickness_mm,
                ..
            } => {
                if *face_id == 0 {
                    Some("Bitte eine 3D-Flaeche zum Aufdicken im Viewport auswaehlen.".into())
                } else if !thickness_mm.is_finite() || *thickness_mm <= 1e-4 {
                    Some("Wanddicke muss > 0,0001 mm sein.".into())
                } else {
                    None
                }
            }
            FeatureKind::SheetMetal { .. }
            | FeatureKind::SheetBaseFlange { .. }
            | FeatureKind::SheetEdgeFlange { .. }
            | FeatureKind::SheetUnfold { .. } => self.validate_sheet_metal_for_doc(doc).err(),
            FeatureKind::FillPatch { .. }
            | FeatureKind::RuledSurface { .. }
            | FeatureKind::SurfaceExtend { .. }
            | FeatureKind::BoundaryPatchG2 { .. }
            | FeatureKind::GuideLoft { .. }
            | FeatureKind::SurfaceKnit { .. }
            | FeatureKind::SurfaceTrim { .. } => self.validate_surfacing_kind().err(),
            _ => None,
        }
    }

    /// Non-blocking asynchronous 3D feature preview dispatcher for the 60 FPS interactive UI loop.
    ///
    /// Computes the live [`PreviewRequestIdentity`] and performs pre-debounce invalidation FIRST
    /// (BEFORE harvesting any worker result and BEFORE the 60ms debounce window) so stale ghosts,
    /// errors, or warnings from earlier inputs, Undo/Redo, cancel, or document switches can NEVER
    /// overwrite newer edits or bump `preview_revision`.
    #[cfg(test)]
    pub fn poll_or_dispatch_async_preview(
        &mut self,
        doc: &PartDocument,
        resolved_planes: &[ResolvedRefPlane],
        solid: Option<&BrepSolid>,
        existing_mesh: Option<&RenderMesh>,
    ) -> bool {
        self.poll_or_dispatch_async_preview_with_tnp_at(
            doc,
            resolved_planes,
            solid,
            existing_mesh,
            None,
            Instant::now(),
        )
    }

    /// Same as [`Self::poll_or_dispatch_async_preview`] with explicit live [`TnpRegistry`] binding.
    pub fn poll_or_dispatch_async_preview_with_tnp(
        &mut self,
        doc: &PartDocument,
        resolved_planes: &[ResolvedRefPlane],
        solid: Option<&BrepSolid>,
        existing_mesh: Option<&RenderMesh>,
        tnp_registry: Option<&TnpRegistry>,
    ) -> bool {
        self.poll_or_dispatch_async_preview_with_tnp_at(
            doc,
            resolved_planes,
            solid,
            existing_mesh,
            tnp_registry,
            Instant::now(),
        )
    }

    /// Same as [`Self::poll_or_dispatch_async_preview`] with an injectable clock `now` for
    /// 100% deterministic debounce testing (zero `thread::sleep` dependency).
    #[cfg(test)]
    pub fn poll_or_dispatch_async_preview_at(
        &mut self,
        doc: &PartDocument,
        resolved_planes: &[ResolvedRefPlane],
        solid: Option<&BrepSolid>,
        existing_mesh: Option<&RenderMesh>,
        now: Instant,
    ) -> bool {
        self.poll_or_dispatch_async_preview_with_tnp_at(
            doc,
            resolved_planes,
            solid,
            existing_mesh,
            None,
            now,
        )
    }

    /// Full non-blocking async preview dispatcher accepting optional [`TnpRegistry`] provenance
    /// and an injectable clock `now`.
    pub fn poll_or_dispatch_async_preview_with_tnp_at(
        &mut self,
        doc: &PartDocument,
        resolved_planes: &[ResolvedRefPlane],
        solid: Option<&BrepSolid>,
        existing_mesh: Option<&RenderMesh>,
        tnp_registry: Option<&TnpRegistry>,
        now: Instant,
    ) -> bool {
        if !self.preview_enabled {
            self.cancel_preview();
            return false;
        }
        Self::normalize_edit_recognized_hole_kind(&mut self.kind);

        // Step 1: Compute live immutable PreviewRequestIdentity BEFORE touching worker results!
        let live_id = self.compute_preview_request_identity(
            doc,
            resolved_planes,
            solid,
            existing_mesh,
            tnp_registry,
        );

        // Step 2: Pre-debounce change detection & immediate invalidation!
        // Any edit (`preview_dirty`) OR external context/doc/TNP/solid/kind change bumps
        // `request_generation`, cancels superseded worker jobs `< request_generation`, and clears
        // stale preview output BEFORE harvesting or waiting on the 60ms debounce.
        self.reconcile_live_identity_pre_debounce(&live_id);

        // Step 3: Safe fail-closed harvesting!
        // ONLY harvest when `!self.preview_dirty` AND the result matches BOTH exact
        // `self.request_generation` AND exact `live_id`.
        if !self.preview_dirty {
            let mut harvested = false;
            // Always check busy BEFORE polling (linearizable with publish-then-clear-busy in worker)
            // so a finished job can never slip between `poll_result_for()` and `is_preview_computing()`.
            let still_busy = self.is_preview_computing();
            if let Some(ref worker) = self.async_worker {
                if let Some(res) = worker.poll_result_for(self.request_generation, &live_id) {
                    harvested = true;
                    self.preview_elapsed_ms = res.elapsed_ms;
                    self.preview_heal_report = res.heal_report;
                    self.preview_surface_continuity = res.surface_continuity;
                    self.preview_error = res
                        .error
                        .as_deref()
                        .map(|msg| Self::format_preview_error_for_kind(&self.kind, msg));
                    self.preview_warning = res.warning;
                    self.preview_failure_report = res.failure_report;
                    #[cfg(test)]
                    {
                        self.preview_mass_props = if self.preview_error.is_some() {
                            None
                        } else {
                            res.mass_props
                        };
                        self.preview_brep_sha256 = if self.preview_error.is_some() {
                            None
                        } else {
                            res.brep_sha256
                        };
                        self.preview_tnp_registry = if self.preview_error.is_some() {
                            None
                        } else {
                            res.tnp_registry
                        };
                    }
                    if self.preview_error.is_some() {
                        self.preview_mesh = None;
                    } else if let Some(m) = res.mesh {
                        self.preview_mesh = Some(m);
                        self.preview_revision = self.preview_revision.wrapping_add(1);
                    } else {
                        self.preview_mesh = None;
                    }
                    self.mesh_identity = Some(res.identity);
                    self.mesh_generation = res.generation;
                    self.preview_stale = false;
                }
            }
            self.dirty_since = None;
            return if harvested {
                self.is_preview_computing()
            } else {
                still_busy || self.is_preview_computing()
            };
        }

        // While `preview_dirty == true` (e.g. during 60ms debounce), NEVER harvest a late result as
        // current; drain any stale older/mismatched results fail-closed without disturbing newer jobs.
        if let Some(ref worker) = self.async_worker {
            let _ = worker.discard_stale_results(self.request_generation, Some(&live_id));
        }

        // Step 4: Instant O(1) metadata/plane previews & prerequisite validation stay immediate
        let is_instant = matches!(
            self.kind,
            FeatureKind::RefPlane { .. }
                | FeatureKind::RefAxis { .. }
                | FeatureKind::RefPoint { .. }
                | FeatureKind::Sketch3D { .. }
        ) || matches!(
            self.hole_pick_stage,
            Some(HolePickStage::SelectFace | HolePickStage::PlacePoint { .. })
        ) || self
            .instant_prerequisite_validation_error_for_doc(doc)
            .is_some();
        if is_instant {
            if let Some(ref mut worker) = self.async_worker {
                worker.invalidate_before_generation(self.request_generation);
            }
            self.dirty_since = None;
            return self.update_preview_if_needed_with_tnp_at(
                doc,
                resolved_planes,
                solid,
                existing_mesh,
                tnp_registry,
                now,
            );
        }

        // Step 5: 60ms debounce during continuous slider/gizmo drag after first preview
        if self.has_initial_preview {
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
        self.preview_stale = true;
        self.preview_plane_frame = None;
        self.preview_surface_continuity = None;
        self.preview_failure_report = None;
        self.dispatched_generation = self.request_generation;

        // Step 6: Dispatch non-blocking OCCT rebuild stamped with `(request_generation, live_id)`
        let dispatch_gen = self.request_generation;
        let worker = self
            .async_worker
            .get_or_insert_with(AsyncPreviewWorker::new);
        let _ = worker.submit_with_generation(
            dispatch_gen,
            live_id,
            doc.clone(),
            self.name.clone(),
            self.kind.clone(),
        );
        true
    }

    /// Cancels any active or queued background preview job immediately (< 1 us), bumps
    /// `request_generation`, and clears any stale preview mesh/diagnostics so a late result
    /// from the cancelled job can NEVER resurface.
    pub fn cancel_preview(&mut self) {
        self.request_generation = self.request_generation.saturating_add(1);
        if let Some(ref mut worker) = self.async_worker {
            worker.invalidate_before_generation(self.request_generation);
        }
        self.clear_stale_preview_output();
        self.preview_dirty = false;
        self.preview_stale = true;
        self.dirty_since = None;
    }

    /// Returns `true` while a non-superseded asynchronous OCCT preview rebuild is currently running.
    pub fn is_preview_computing(&self) -> bool {
        self.async_worker
            .as_ref()
            .is_some_and(AsyncPreviewWorker::is_busy)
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
            FeatureKind::DeleteFace { face_ids, .. } if face_ids.contains(&0) => Err(
                "Flaeche loeschen: Flaechen-IDs muessen 1-basiert sein (ID #0 ungueltig).".into(),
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
                if !offset_mm.is_finite() || offset_mm.abs() < 1e-4 || offset_mm.abs() > 1e5 {
                    return Err(
                        "Flaeche verschieben: Versatz muss endlich sein und betragsmaessig zwischen 0,0001 mm und 100000 mm liegen."
                            .into(),
                    );
                }
                Ok(())
            }
            FeatureKind::SplitFace { face_id, .. } if *face_id == 0 => Err(
                "Flaeche teilen erfordert eine ausgewaehlte Flaeche im 3D-Viewport.".into(),
            ),
            FeatureKind::EditRecognizedHole { .. } => {
                Self::validate_edit_recognized_hole_kind(&self.kind)
            }
            FeatureKind::Sketch3D { sketch } if sketch.sample_spine_polylines(12).is_empty() => {
                Err("3D-Skizze erfordert mindestens eine gueltige 3D-Kurve (Helix, Spline oder Linienzug).".into())
            }
            FeatureKind::SheetMetal { .. }
            | FeatureKind::SheetBaseFlange { .. }
            | FeatureKind::SheetEdgeFlange { .. }
            | FeatureKind::SheetUnfold { .. } => Self::validate_sheet_metal_kind(&self.kind),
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
            FeatureKind::FillPatch { .. }
            | FeatureKind::RuledSurface { .. }
            | FeatureKind::SurfaceExtend { .. }
            | FeatureKind::BoundaryPatchG2 { .. }
            | FeatureKind::GuideLoft { .. }
            | FeatureKind::SurfaceKnit { .. }
            | FeatureKind::SurfaceTrim { .. } => self.validate_surfacing_kind(),
            _ => Ok(()),
        }
    }

    /// Document-aware pre-commit validation including active prior sheet-metal body checks.
    pub fn validate_before_commit_for_doc(&self, doc: &PartDocument) -> Result<(), String> {
        self.validate_before_commit()?;
        self.validate_sheet_metal_for_doc(doc)
    }

    /// Commits this pending command into `ctrl` atomically with a single Undo snapshot,
    /// staging all feature creation, rollback-bar alignment, TNP binding, and OCCT B-Rep rebuild
    /// on a cloned candidate document first so any rebuild failure rolls back with ZERO mutation
    /// to `ctrl.doc`, `ctrl.undo`, `ctrl.redo_labels`, `ctrl.active_tx`, `ctrl.rebuild_cache`,
    /// or `ctrl.mesh`.
    #[cfg(test)]
    pub fn commit(self, ctrl: &mut DocumentController) -> Result<FeatureId, String> {
        self.commit_cancellable(ctrl, None)
    }

    /// Cooperative-cancellation-aware atomic commit matching [`Self::commit`]: if `cancel` is
    /// triggered before or during OCCT rebuild (e.g. direct-edit defeaturing cancellation),
    /// aborts atomically with **0** commit, **0** Undo push, and **0** mutation to `ctrl`.
    pub fn commit_cancellable(
        mut self,
        ctrl: &mut DocumentController,
        cancel: Option<&CancellationToken>,
    ) -> Result<FeatureId, String> {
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

        if cancel.is_some_and(CancellationToken::is_cancelled) {
            self.cancel_preview();
            return Err(format!(
                "Feature '{}' abgebrochen (kooperative Stornierung, atomarer Rollback — 0 Aenderungen).",
                self.name
            ));
        }

        if let Some(input_err) = self.active_input_error.clone() {
            self.cancel_preview();
            return Err(if Self::is_sheet_metal_kind(&self.kind) {
                format!("Blech ungültig (Eingabefehler): {input_err}")
            } else {
                format!("Ungültige Eingabe: {input_err}")
            });
        }

        Self::normalize_edit_recognized_hole_kind(&mut self.kind);
        self.validate_before_commit_for_doc(&ctrl.doc)?;
        // Stop any active background preview worker BEFORE touching OCCT on commit so the worker
        // never contends for `g_occt_kernel_mutex` during staged rebuild.
        self.cancel_preview();
        let is_direct_edit = matches!(
            self.kind,
            FeatureKind::DeleteFace { .. } | FeatureKind::MoveFace { .. }
        );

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
            FeatureKind::EditRecognizedHole {
                classification,
                edit_kind,
                wall_face_ids,
                bottom_face_ids,
                wall_face_signatures,
                bottom_face_signatures,
                expected_entry_point_f64,
                expected_axis_dir_f64,
                original_diameter_mm,
                original_depth_mm,
                target_diameter_mm,
                target_depth_mm,
            } => {
                let mut all_face_ids =
                    Vec::with_capacity(wall_face_ids.len() + bottom_face_ids.len());
                all_face_ids.extend(wall_face_ids.iter().copied());
                all_face_ids.extend(bottom_face_ids.iter().copied());
                all_face_ids.sort_unstable();
                all_face_ids.dedup();
                let hole_proxy = RecognizedHole {
                    face_ids: wall_face_ids.clone(),
                    diameter_mm: original_diameter_mm,
                    depth_mm: original_depth_mm,
                    axis_origin: expected_entry_point_f64,
                    axis_dir: expected_axis_dir_f64,
                    is_through: classification == HoleClassification::Through,
                    label_de: self.name.clone(),
                    classification,
                    wall_face_ids: wall_face_ids.clone(),
                    bottom_face_ids: bottom_face_ids.clone(),
                    all_face_ids,
                    entry_point_f64: expected_entry_point_f64,
                    bottom_point_f64: expected_entry_point_f64,
                    cyl_depth_mm: original_depth_mm,
                    coverage_deg: 360.0,
                    solid_index: 0,
                    solid_count: 1,
                    remaining_wall_mm: self.recognized_hole_remaining_wall_mm,
                    editable: classification.supports_direct_edit(),
                    edit_blocked_reason: None,
                };
                let id = candidate.add_edit_recognized_hole(
                    self.name,
                    &hole_proxy,
                    edit_kind,
                    target_diameter_mm,
                    target_depth_mm,
                    mesh_ref,
                );
                if let Some(node) = candidate.feature_mut(id) {
                    if let FeatureKind::EditRecognizedHole {
                        wall_face_signatures: ref mut ws,
                        bottom_face_signatures: ref mut bs,
                        ..
                    } = node.kind
                    {
                        if ws.len() != wall_face_ids.len()
                            && wall_face_signatures.len() == wall_face_ids.len()
                        {
                            *ws = wall_face_signatures;
                        }
                        if bs.len() != bottom_face_ids.len()
                            && bottom_face_signatures.len() == bottom_face_ids.len()
                        {
                            *bs = bottom_face_signatures;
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
                mut boundary_ref,
                thickness_mm,
            } => {
                if let Some(ref mut pref) = boundary_ref {
                    Self::backfill_surface_profile_ref_signatures(pref, mesh_ref);
                }
                candidate.push_feature(
                    self.name,
                    FeatureKind::FillPatch {
                        boundary_3d,
                        boundary_ref,
                        thickness_mm,
                    },
                )
            }
            FeatureKind::SurfaceKnit { tolerance_mm } => {
                candidate.add_surface_knit(self.name, tolerance_mm)
            }
            FeatureKind::RuledSurface {
                loop_a_3d,
                loop_b_3d,
                mut profile_a_ref,
                mut profile_b_ref,
                thickness_mm,
            } => {
                if let Some(ref mut pa) = profile_a_ref {
                    Self::backfill_surface_profile_ref_signatures(pa, mesh_ref);
                }
                if let Some(ref mut pb) = profile_b_ref {
                    Self::backfill_surface_profile_ref_signatures(pb, mesh_ref);
                }
                candidate.push_feature(
                    self.name,
                    FeatureKind::RuledSurface {
                        loop_a_3d,
                        loop_b_3d,
                        profile_a_ref,
                        profile_b_ref,
                        thickness_mm,
                    },
                )
            }
            FeatureKind::SurfaceTrim {
                plane_origin_mm,
                plane_normal,
            } => candidate.add_surface_trim(self.name, plane_origin_mm, plane_normal),
            FeatureKind::SurfaceExtend {
                face_id,
                mut face_signature,
                distance_mm,
            } => {
                if face_signature.is_none() && face_id > 0 {
                    face_signature = Self::find_face_signature(mesh_ref, face_id);
                }
                candidate.add_surface_extend(self.name, face_id, face_signature, distance_mm)
            }
            FeatureKind::BoundaryPatchG2 {
                boundary_3d,
                mut boundary_ref,
                interior_guides_3d,
                thickness_mm,
                support_face_id,
                mut support_face_signature,
                continuity_mode,
            } => {
                if let Some(ref mut pref) = boundary_ref {
                    Self::backfill_surface_profile_ref_signatures(pref, mesh_ref);
                }
                if support_face_signature.is_none() {
                    if let Some(sfid) = support_face_id.filter(|&id| id > 0) {
                        support_face_signature = Self::find_face_signature(mesh_ref, sfid);
                    }
                }
                candidate.push_feature(
                    self.name,
                    FeatureKind::BoundaryPatchG2 {
                        boundary_3d,
                        boundary_ref,
                        interior_guides_3d,
                        thickness_mm,
                        support_face_id,
                        support_face_signature,
                        continuity_mode,
                    },
                )
            }
            FeatureKind::GuideLoft {
                start_loop_3d,
                end_loop_3d,
                guide_curve_3d,
                mut start_profile_ref,
                mut end_profile_ref,
                mut guide_ref,
                num_sections,
                twist_deg,
            } => {
                if let Some(ref mut pa) = start_profile_ref {
                    Self::backfill_surface_profile_ref_signatures(pa, mesh_ref);
                }
                if let Some(ref mut pb) = end_profile_ref {
                    Self::backfill_surface_profile_ref_signatures(pb, mesh_ref);
                }
                if let Some(ref mut gref) = guide_ref {
                    Self::backfill_surface_guide_ref_signatures(gref, mesh_ref);
                }
                candidate.push_feature(
                    self.name,
                    FeatureKind::GuideLoft {
                        start_loop_3d,
                        end_loop_3d,
                        guide_curve_3d,
                        start_profile_ref,
                        end_profile_ref,
                        guide_ref,
                        num_sections,
                        twist_deg,
                    },
                )
            }
            FeatureKind::CurveDrivenPattern {
                curve_3d,
                count,
                align_tangent,
            } => candidate.add_curve_driven_pattern(self.name, curve_3d, count, align_tangent),
            FeatureKind::WeldmentFrame { spec } => candidate.add_weldment_frame(self.name, spec),
            FeatureKind::PipeRouting { spec } => candidate.add_pipe_routing(self.name, spec),
            other => candidate.push_feature(self.name, other),
        };
        if let Some(ref pspec) = self.pending_pattern_thread {
            if matches!(
                candidate.feature(fid).map(|f| &f.kind),
                Some(FeatureKind::CircularHolePattern { .. })
            ) {
                candidate.set_circular_hole_pattern_thread(
                    fid,
                    &pspec.designation,
                    pspec.modeled_3d,
                    pspec.left_hand,
                )?;
            }
        }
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
        let mut out =
            candidate.rebuild_incremental_cancellable(&mut staged_cache, deflection, cancel);
        if out.cancelled || cancel.is_some_and(CancellationToken::is_cancelled) {
            return Err(format!(
                "Feature '{feature_name_for_err}' abgebrochen (kooperative Stornierung, atomarer Rollback — 0 Aenderungen)."
            ));
        }
        let linked_audit = candidate.reconcile_linked_cad_sources(Some(&out));
        if !linked_audit.effective_material_verified {
            out.mass_grams = 0.0;
        }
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
        if is_direct_edit && ctrl.solid.is_some() && out.solid.is_none() {
            return Err(format!(
                "Feature '{feature_name_for_err}' konnte nicht uebernommen werden (atomarer Rollback): Kein gueltiger 3D-Koerper nach Direct-Edit-Operation."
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
        // Default (0, 0) falls inside the Ø50 mm central bore -> air-cut guard must reject cleanly
        cmd.update_preview_if_needed(&doc, &[], None, None);
        assert_eq!(
            doc.features.len(),
            orig_len,
            "preview must never mutate real document"
        );
        assert!(
            cmd.preview_error
                .as_deref()
                .is_some_and(|m| m.contains("0,00 mm³")),
            "HoleWizard at (0,0) inside DN110 central bore must surface air-cut preview error, got {:?}",
            cmd.preview_error
        );

        // Moving onto the solid flange web (r = 45 mm @ 30°) computes a valid ghost preview
        if let FeatureKind::HoleWizard { x_mm, y_mm, .. } = &mut cmd.kind {
            *x_mm = 39.0;
            *y_mm = 22.5;
        }
        cmd.preview_dirty = true;
        let t1 = Instant::now();
        let _ = cmd.update_preview_if_needed_at(&doc, &[], None, None, t1);
        let _ = cmd.update_preview_if_needed_at(
            &doc,
            &[],
            None,
            None,
            t1 + std::time::Duration::from_secs(1),
        );
        assert_eq!(
            doc.features.len(),
            orig_len,
            "preview must never mutate real document"
        );
        assert!(
            cmd.preview_error.is_none(),
            "valid flange-web HoleWizard preview must succeed, got {:?}",
            cmd.preview_error
        );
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

        // 4. FillPatch: empty start MUST fail closed (zero hardcoded rectangle); real asymmetric 2D sketch succeeds!
        let mut fp_doc = PartDocument::empty("V5FillPatch");
        let mut fp_sk = hainbuch_sketch::Sketch2D::new();
        let fp_p0 = fp_sk.add_point(12.0, -4.0, true);
        let fp_p1 = fp_sk.add_point(58.0, -7.0, true);
        let fp_p2 = fp_sk.add_point(50.0, 29.0, true);
        let fp_p3 = fp_sk.add_point(8.0, 21.0, true);
        fp_sk.add_line(fp_p0, fp_p1, false);
        fp_sk.add_line(fp_p1, fp_p2, false);
        fp_sk.add_line(fp_p2, fp_p3, false);
        fp_sk.add_line(fp_p3, fp_p0, false);
        let fp_sk_id = fp_doc.push_feature(
            "AsymFillSkizze",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: fp_sk,
            },
        );
        let mut fp_ctrl = DocumentController::new(fp_doc);
        let mut fp_empty = PendingFeatureCmd::start(PendingFeatureType::FillPatch, None, &[], &[]);
        assert!(
            fp_empty.validate_before_commit().is_err(),
            "empty FillPatch must fail closed without hardcoded default rectangle"
        );
        fp_empty.update_preview_if_needed(&fp_ctrl.doc, &fp_ctrl.resolved_planes, None, None);
        assert!(fp_empty.preview_error.is_some());
        assert!(fp_empty.preview_mesh.is_none());
        assert!(fp_empty.commit(&mut fp_ctrl).is_err());
        assert!(!fp_ctrl.undo.can_undo());

        let mut fp_cmd = PendingFeatureCmd::start(PendingFeatureType::FillPatch, None, &[], &[]);
        if let FeatureKind::FillPatch {
            ref mut boundary_ref,
            ref mut thickness_mm,
            ..
        } = fp_cmd.kind
        {
            *boundary_ref = Some(SurfaceProfileRef::SketchProfile {
                sketch_id: fp_sk_id,
                profile_index: 0,
                flip_orientation: false,
            });
            *thickness_mm = 4.0;
        }
        fp_cmd.mark_dirty();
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
        // Asymmetric quad area ~1332.5 mm^2 * 4.0 mm ~ 5330 mm^3 (NOT hardcoded 50x30x3 = 4500 mm^3!)
        assert!(
            fp_ctrl.mass_props.volume_mm3 > 4_800.0 && fp_ctrl.mass_props.volume_mm3 < 6_000.0,
            "FillPatch volume must match real asymmetric sketch, got {}",
            fp_ctrl.mass_props.volume_mm3
        );

        // 5. RuledSurface + SurfaceKnit: empty start MUST fail closed; two real asymmetric 2D sketches succeed!
        let mut rl_doc = PartDocument::empty("V81RuledKnit");
        let mut sk_a = hainbuch_sketch::Sketch2D::new();
        let a0 = sk_a.add_point(5.0, -10.0, true);
        let a1 = sk_a.add_point(65.0, -14.0, true);
        let a2 = sk_a.add_point(58.0, 26.0, true);
        let a3 = sk_a.add_point(10.0, 22.0, true);
        sk_a.add_line(a0, a1, false);
        sk_a.add_line(a1, a2, false);
        sk_a.add_line(a2, a3, false);
        sk_a.add_line(a3, a0, false);
        let sk_a_id = rl_doc.push_feature(
            "RuledProfilA",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk_a,
            },
        );
        let mut sk_b = hainbuch_sketch::Sketch2D::new();
        let b0 = sk_b.add_point(18.0, -5.0, true);
        let b1 = sk_b.add_point(52.0, -8.0, true);
        let b2 = sk_b.add_point(48.0, 18.0, true);
        let b3 = sk_b.add_point(20.0, 15.0, true);
        sk_b.add_line(b0, b1, false);
        sk_b.add_line(b1, b2, false);
        sk_b.add_line(b2, b3, false);
        sk_b.add_line(b3, b0, false);
        let sk_b_id = rl_doc.push_feature(
            "RuledProfilB",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 35.0),
                plane_feature_id: None,
                sketch: sk_b,
            },
        );
        let mut rl_ctrl = DocumentController::new(rl_doc);
        let mut rl_empty =
            PendingFeatureCmd::start(PendingFeatureType::RuledSurface, None, &[], &[]);
        assert!(rl_empty.validate_before_commit().is_err());
        rl_empty.update_preview_if_needed(&rl_ctrl.doc, &rl_ctrl.resolved_planes, None, None);
        assert!(rl_empty.preview_error.is_some());
        assert!(rl_empty.preview_mesh.is_none());
        assert!(rl_empty.commit(&mut rl_ctrl).is_err());

        let mut rl_cmd = PendingFeatureCmd::start(PendingFeatureType::RuledSurface, None, &[], &[]);
        if let FeatureKind::RuledSurface {
            ref mut profile_a_ref,
            ref mut profile_b_ref,
            ..
        } = rl_cmd.kind
        {
            *profile_a_ref = Some(SurfaceProfileRef::SketchProfile {
                sketch_id: sk_a_id,
                profile_index: 0,
                flip_orientation: false,
            });
            *profile_b_ref = Some(SurfaceProfileRef::SketchProfile {
                sketch_id: sk_b_id,
                profile_index: 0,
                flip_orientation: false,
            });
        }
        rl_cmd.mark_dirty();
        rl_cmd.update_preview_if_needed(&rl_ctrl.doc, &rl_ctrl.resolved_planes, None, None);
        assert!(
            rl_cmd.preview_error.is_none(),
            "RuledSurface preview error: {:?}",
            rl_cmd.preview_error
        );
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
        assert!(
            rl_ctrl.mass_props.volume_mm3 > 30_000.0,
            "Asymmetric RuledSurface + Knit volume expected > 30000 mm^3, got {}",
            rl_ctrl.mass_props.volume_mm3
        );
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

    fn make_40x20_sketch_doc(name: &str) -> (PartDocument, FeatureId) {
        let mut doc = PartDocument::empty(name);
        let mut sk = hainbuch_sketch::Sketch2D::new();
        sk.add_rectangle(0.0, 0.0, 40.0, 20.0, false);
        let sk_id = doc.push_feature(
            "BaseSketch",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        (doc, sk_id)
    }

    fn make_40x20x20_box_ctrl(name: &str) -> (DocumentController, FeatureId) {
        let (mut doc, sk_id) = make_40x20_sketch_doc(name);
        doc.push_feature(
            "BaseBlock",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_id,
                depth_mm: 20.0,
                symmetric: false,
                reverse: false,
            },
        );
        (DocumentController::new(doc), sk_id)
    }

    fn run_async_preview_to_completion_deterministic(
        cmd: &mut PendingFeatureCmd,
        doc: &PartDocument,
        resolved_planes: &[ResolvedRefPlane],
        solid: Option<&BrepSolid>,
        existing_mesh: Option<&RenderMesh>,
        tnp_registry: Option<&TnpRegistry>,
        t_start: Instant,
    ) {
        let mut now = t_start;
        let _ = cmd.poll_or_dispatch_async_preview_with_tnp_at(
            doc,
            resolved_planes,
            solid,
            existing_mesh,
            tnp_registry,
            now,
        );
        if cmd.preview_dirty {
            now += Duration::from_millis(80);
            let _ = cmd.poll_or_dispatch_async_preview_with_tnp_at(
                doc,
                resolved_planes,
                solid,
                existing_mesh,
                tnp_registry,
                now,
            );
        }
        let target_gen = cmd.request_generation();
        if cmd.is_preview_computing() {
            assert!(
                cmd.ensure_async_worker_for_test()
                    .wait_until_generation_settled_for_test(target_gen, Duration::from_secs(45)),
                "generation {target_gen} must settle deterministically via Condvar"
            );
        }
        now += Duration::from_millis(5);
        let still_busy = cmd.poll_or_dispatch_async_preview_with_tnp_at(
            doc,
            resolved_planes,
            solid,
            existing_mesh,
            tnp_registry,
            now,
        );
        assert!(
            !still_busy,
            "preview must be idle immediately after settled generation {target_gen} is harvested"
        );
    }

    #[test]
    fn deterministic_debounce_race_extrude_10_to_20_rejects_stale_ghost_a_without_sleep() {
        let (doc, sk_id) = make_40x20_sketch_doc("DebounceExtrudeRace");
        let mut cmd =
            PendingFeatureCmd::start(PendingFeatureType::ExtrudeBoss, Some(sk_id), &[], &[]);
        if let FeatureKind::ExtrudeBoss { depth_mm, .. } = &mut cmd.kind {
            *depth_mm = 10.0;
        }

        let t0 = Instant::now();
        let rev_initial = cmd.preview_revision;
        let id_a = cmd.compute_preview_request_identity(&doc, &[], None, None, None);

        // Hold Job A (gen 1) right after OCCT completes and right before publish using Condvar barrier
        let gen_a = cmd.request_generation();
        assert_eq!(gen_a, 1);
        let gate_a = cmd
            .ensure_async_worker_for_test()
            .install_publish_gate_for_test(gen_a);

        assert!(cmd.poll_or_dispatch_async_preview_at(&doc, &[], None, None, t0));
        assert!(
            gate_a.wait_until_arrived(Duration::from_secs(30)),
            "Job A (Extrude 10 mm) must reach publish barrier deterministically"
        );

        // User edits Extrude 10 mm -> 20 mm BEFORE debounce expires (even without explicit mark_dirty)
        if let FeatureKind::ExtrudeBoss { depth_mm, .. } = &mut cmd.kind {
            *depth_mm = 20.0;
        }
        cmd.preview_dirty = true;
        let id_b = cmd.compute_preview_request_identity(&doc, &[], None, None, None);
        assert_ne!(id_a, id_b);

        // Poll at t0 + 15ms (inside 60ms debounce window): must bump generation IMMEDIATELY!
        let pending = cmd.poll_or_dispatch_async_preview_at(
            &doc,
            &[],
            None,
            None,
            t0 + Duration::from_millis(15),
        );
        assert!(pending, "must remain pending during 60ms debounce");
        let gen_b = cmd.request_generation();
        assert!(
            gen_b > gen_a,
            "request_generation must increment pre-debounce ({gen_a} -> {gen_b})"
        );
        assert!(!cmd.is_preview_current());
        assert!(cmd.preview_stale);
        assert!(cmd.preview_is_stale_or_computing());
        assert!(cmd.current_preview_mesh_if_fresh().is_none());
        assert_eq!(cmd.preview_revision, rev_initial);

        // Release Job A right in the middle of the 60ms debounce window
        gate_a.release();
        assert!(
            gate_a.wait_until_finished(Duration::from_secs(10)),
            "gated Job A must complete its drop cleanly"
        );

        // Poll at t0 + 30ms (still inside 60ms debounce): Job A must NOT be installed!
        assert!(cmd.poll_or_dispatch_async_preview_at(
            &doc,
            &[],
            None,
            None,
            t0 + Duration::from_millis(30),
        ));
        assert!(
            cmd.preview_mesh.is_none(),
            "stale Ghost A must NOT be installed"
        );
        assert!(cmd.current_preview_mesh_if_fresh().is_none());
        assert!(!cmd.is_preview_current());
        assert_eq!(
            cmd.preview_revision, rev_initial,
            "stale Result A must NEVER bump preview_revision"
        );
        assert!(cmd.preview_error.is_none());
        assert!(cmd.preview_warning.is_none());
        assert!(cmd.stale_results_discarded() >= 1);

        // Also inject a late completed Result A directly into the worker mailbox during debounce
        let stale_discards_before = cmd.stale_results_discarded();
        cmd.ensure_async_worker_for_test()
            .inject_completed_result_for_test(crate::commands::preview_worker::PreviewJobResult {
                generation: gen_a,
                identity: id_a,
                mesh: Some(Arc::new(RenderMesh::default())),
                mass_props: None,
                brep_sha256: None,
                tnp_registry: None,
                error: Some("stale error from A".into()),
                warning: Some("stale warning from A".into()),
                failure_report: None,
                heal_report: None,
                surface_continuity: None,
                elapsed_ms: 1.0,
            });
        assert!(cmd.poll_or_dispatch_async_preview_at(
            &doc,
            &[],
            None,
            None,
            t0 + Duration::from_millis(45),
        ));
        assert!(cmd.preview_mesh.is_none());
        assert!(cmd.preview_error.is_none());
        assert!(cmd.preview_warning.is_none());
        assert_eq!(cmd.preview_revision, rev_initial);
        assert!(cmd.stale_results_discarded() > stale_discards_before);

        // Advance injectable clock past 60ms debounce (t0 + 80ms) -> dispatches Job B (depth 20 mm)
        assert!(cmd.poll_or_dispatch_async_preview_at(
            &doc,
            &[],
            None,
            None,
            t0 + Duration::from_millis(80),
        ));
        assert!(
            cmd.ensure_async_worker_for_test()
                .wait_until_generation_settled_for_test(gen_b, Duration::from_secs(30)),
            "Job B (Extrude 20 mm) must complete deterministically"
        );
        assert!(!cmd.poll_or_dispatch_async_preview_at(
            &doc,
            &[],
            None,
            None,
            t0 + Duration::from_millis(85),
        ));

        // Finalized preview must match exact Extrude 20 mm (40x20x20 = 16000 mm^3, NOT 8000 mm^3)
        assert!(cmd.is_preview_current());
        assert!(!cmd.preview_stale);
        assert!(!cmd.preview_is_stale_or_computing());
        assert_eq!(cmd.mesh_generation(), gen_b);
        assert_eq!(cmd.mesh_identity(), Some(&id_b));
        assert_eq!(cmd.preview_revision, rev_initial + 1);
        let mesh_b = cmd
            .current_preview_mesh_if_fresh()
            .expect("fresh Ghost B mesh");
        let y_max = mesh_b
            .positions
            .iter()
            .map(|p| p[1])
            .fold(f32::NEG_INFINITY, f32::max);
        assert!(
            (y_max - 20.0).abs() < 0.05,
            "fresh preview must be 20.0 mm tall (not stale 10.0 mm), got {y_max}"
        );
        let vol_b = cmd.preview_mass_props.expect("mass props B").volume_mm3;
        assert!(
            (vol_b - 16_000.0).abs() < 1.0,
            "fresh preview volume must be 16000 mm^3, got {vol_b}"
        );
    }

    #[test]
    fn deterministic_debounce_race_fillet_r1_to_r2_and_invalid_r999_preserves_newer_job() {
        let (ctrl, _sk_id) = make_40x20x20_box_ctrl("DebounceFilletRace");
        let first_edge = ctrl.mesh.edges[0].id;

        // Part A: Valid Fillet R1 -> Valid Fillet R2 (late R1 during debounce rejected, newer R2 preserved)
        let mut cmd = PendingFeatureCmd::start_with_mesh(
            PendingFeatureType::Fillet,
            None,
            &[first_edge],
            &[],
            Some(&ctrl.mesh),
        );
        if let FeatureKind::Fillet { radius_mm, .. } = &mut cmd.kind {
            *radius_mm = 1.0;
        }
        let t0 = Instant::now();
        let rev0 = cmd.preview_revision;
        let gen_a = cmd.request_generation();
        let gate_a = cmd
            .ensure_async_worker_for_test()
            .install_publish_gate_for_test(gen_a);

        assert!(cmd.poll_or_dispatch_async_preview_with_tnp_at(
            &ctrl.doc,
            &ctrl.resolved_planes,
            ctrl.solid.as_ref(),
            Some(&ctrl.mesh),
            Some(&ctrl.tnp_registry),
            t0,
        ));
        assert!(gate_a.wait_until_arrived(Duration::from_secs(30)));

        // Mutate Fillet R1 -> R2 during debounce
        if let FeatureKind::Fillet { radius_mm, .. } = &mut cmd.kind {
            *radius_mm = 2.0;
        }
        cmd.mark_dirty();
        assert!(cmd.poll_or_dispatch_async_preview_with_tnp_at(
            &ctrl.doc,
            &ctrl.resolved_planes,
            ctrl.solid.as_ref(),
            Some(&ctrl.mesh),
            Some(&ctrl.tnp_registry),
            t0 + Duration::from_millis(10),
        ));
        let gen_b = cmd.request_generation();
        assert!(gen_b > gen_a);

        // Release R1 during debounce -> rejected fail-closed!
        gate_a.release();
        assert!(gate_a.wait_until_finished(Duration::from_secs(10)));
        assert!(cmd.poll_or_dispatch_async_preview_with_tnp_at(
            &ctrl.doc,
            &ctrl.resolved_planes,
            ctrl.solid.as_ref(),
            Some(&ctrl.mesh),
            Some(&ctrl.tnp_registry),
            t0 + Duration::from_millis(30),
        ));
        assert!(cmd.preview_mesh.is_none());
        assert_eq!(cmd.preview_revision, rev0);
        assert!(cmd.stale_results_discarded() >= 1);

        // Advance past debounce -> dispatches R2 (gen_b)
        assert!(cmd.poll_or_dispatch_async_preview_with_tnp_at(
            &ctrl.doc,
            &ctrl.resolved_planes,
            ctrl.solid.as_ref(),
            Some(&ctrl.mesh),
            Some(&ctrl.tnp_registry),
            t0 + Duration::from_millis(80),
        ));
        assert!(cmd
            .ensure_async_worker_for_test()
            .wait_until_generation_settled_for_test(gen_b, Duration::from_secs(30)));

        // Calling discard_stale_results for gen_a must NEVER delete newer completed Job B (gen_b)!
        let dropped_newer = cmd
            .ensure_async_worker_for_test()
            .discard_stale_results(gen_a, None);
        assert_eq!(
            dropped_newer, 0,
            "older discard check must NEVER delete newer Job B result"
        );

        assert!(!cmd.poll_or_dispatch_async_preview_with_tnp_at(
            &ctrl.doc,
            &ctrl.resolved_planes,
            ctrl.solid.as_ref(),
            Some(&ctrl.mesh),
            Some(&ctrl.tnp_registry),
            t0 + Duration::from_millis(90),
        ));
        assert!(cmd.is_preview_current());
        assert!(cmd.preview_error.is_none());
        assert!(cmd.current_preview_mesh_if_fresh().is_some());
        let vol_r2 = cmd.preview_mass_props.expect("R2 mass props").volume_mm3;
        assert!(
            vol_r2 < 16_000.0 - 15.0,
            "Fillet R2 must remove > 15 mm^3 (R1 would only remove ~4-8 mm^3), got vol={vol_r2}"
        );

        // Part B: Valid Fillet R1 -> Impossible Fillet R999 (late valid R1 rejected during debounce!)
        let mut cmd2 = PendingFeatureCmd::start_with_mesh(
            PendingFeatureType::Fillet,
            None,
            &[first_edge],
            &[],
            Some(&ctrl.mesh),
        );
        if let FeatureKind::Fillet { radius_mm, .. } = &mut cmd2.kind {
            *radius_mm = 1.0;
        }
        let t1 = Instant::now();
        let rev2_init = cmd2.preview_revision;
        let gen2_a = cmd2.request_generation();
        let id2_a = cmd2.compute_preview_request_identity(
            &ctrl.doc,
            &ctrl.resolved_planes,
            ctrl.solid.as_ref(),
            Some(&ctrl.mesh),
            Some(&ctrl.tnp_registry),
        );
        let gate2_a = cmd2
            .ensure_async_worker_for_test()
            .install_publish_gate_for_test(gen2_a);

        assert!(cmd2.poll_or_dispatch_async_preview_with_tnp_at(
            &ctrl.doc,
            &ctrl.resolved_planes,
            ctrl.solid.as_ref(),
            Some(&ctrl.mesh),
            Some(&ctrl.tnp_registry),
            t1,
        ));
        assert!(gate2_a.wait_until_arrived(Duration::from_secs(30)));

        // Mutate to impossible Fillet R999
        if let FeatureKind::Fillet { radius_mm, .. } = &mut cmd2.kind {
            *radius_mm = 999.0;
        }
        cmd2.preview_dirty = true;
        assert!(cmd2.poll_or_dispatch_async_preview_with_tnp_at(
            &ctrl.doc,
            &ctrl.resolved_planes,
            ctrl.solid.as_ref(),
            Some(&ctrl.mesh),
            Some(&ctrl.tnp_registry),
            t1 + Duration::from_millis(10),
        ));
        let gen2_b = cmd2.request_generation();
        assert!(gen2_b > gen2_a);

        // Release valid R1 during debounce AND inject a late R1 result with warning
        gate2_a.release();
        assert!(gate2_a.wait_until_finished(Duration::from_secs(10)));
        cmd2.ensure_async_worker_for_test()
            .inject_completed_result_for_test(crate::commands::preview_worker::PreviewJobResult {
                generation: gen2_a,
                identity: id2_a,
                mesh: Some(Arc::new(RenderMesh::default())),
                mass_props: None,
                brep_sha256: None,
                tnp_registry: None,
                error: None,
                warning: Some("stale R1 warning".into()),
                failure_report: None,
                heal_report: None,
                surface_continuity: None,
                elapsed_ms: 1.0,
            });
        assert!(cmd2.poll_or_dispatch_async_preview_with_tnp_at(
            &ctrl.doc,
            &ctrl.resolved_planes,
            ctrl.solid.as_ref(),
            Some(&ctrl.mesh),
            Some(&ctrl.tnp_registry),
            t1 + Duration::from_millis(30),
        ));
        assert!(
            cmd2.preview_mesh.is_none(),
            "stale valid R1 ghost must NEVER be shown while R999 is pending"
        );
        assert!(cmd2.preview_warning.is_none());
        assert_eq!(cmd2.preview_revision, rev2_init);

        // Advance past debounce -> R999 runs and surfaces a real OCCT error (no mesh, no rev bump)
        assert!(cmd2.poll_or_dispatch_async_preview_with_tnp_at(
            &ctrl.doc,
            &ctrl.resolved_planes,
            ctrl.solid.as_ref(),
            Some(&ctrl.mesh),
            Some(&ctrl.tnp_registry),
            t1 + Duration::from_millis(80),
        ));
        assert!(cmd2
            .ensure_async_worker_for_test()
            .wait_until_generation_settled_for_test(gen2_b, Duration::from_secs(30)));
        assert!(!cmd2.poll_or_dispatch_async_preview_with_tnp_at(
            &ctrl.doc,
            &ctrl.resolved_planes,
            ctrl.solid.as_ref(),
            Some(&ctrl.mesh),
            Some(&ctrl.tnp_registry),
            t1 + Duration::from_millis(90),
        ));
        assert!(cmd2.is_preview_current());
        assert!(
            cmd2.preview_error.is_some(),
            "impossible Fillet R999 must surface a real OCCT preview error"
        );
        assert!(cmd2.preview_mesh.is_none());
        assert!(cmd2.current_preview_mesh_if_fresh().is_none());
        assert_eq!(cmd2.preview_revision, rev2_init);
    }

    #[test]
    fn late_result_rejected_after_cancel_doc_switch_undo_redo_and_identity_mismatch() {
        let (doc1, sk1) = make_40x20_sketch_doc("PartAlpha");
        let t0 = Instant::now();

        // 1. Late Result A arriving after cancel_preview() -> rejected fail-closed!
        let mut cancel_cmd =
            PendingFeatureCmd::start(PendingFeatureType::ExtrudeBoss, Some(sk1), &[], &[]);
        let gen1 = cancel_cmd.request_generation();
        let id1 = cancel_cmd.compute_preview_request_identity(&doc1, &[], None, None, None);
        let gate = cancel_cmd
            .ensure_async_worker_for_test()
            .install_publish_gate_for_test(gen1);
        assert!(cancel_cmd.poll_or_dispatch_async_preview_at(&doc1, &[], None, None, t0));
        assert!(gate.wait_until_arrived(Duration::from_secs(30)));

        let rev_before_cancel = cancel_cmd.preview_revision;
        cancel_cmd.cancel_preview();
        assert!(!cancel_cmd.is_preview_computing());
        assert!(!cancel_cmd.is_preview_current());
        assert!(cancel_cmd.preview_stale);
        assert!(cancel_cmd.current_preview_mesh_if_fresh().is_none());

        gate.release();
        assert!(gate.wait_until_finished(Duration::from_secs(10)));
        cancel_cmd
            .ensure_async_worker_for_test()
            .inject_completed_result_for_test(crate::commands::preview_worker::PreviewJobResult {
                generation: gen1,
                identity: id1.clone(),
                mesh: Some(Arc::new(RenderMesh::default())),
                mass_props: None,
                brep_sha256: None,
                tnp_registry: None,
                error: None,
                warning: None,
                failure_report: None,
                heal_report: None,
                surface_continuity: None,
                elapsed_ms: 1.0,
            });
        assert!(!cancel_cmd.poll_or_dispatch_async_preview_at(
            &doc1,
            &[],
            None,
            None,
            t0 + Duration::from_millis(15),
        ));
        assert!(cancel_cmd.preview_mesh.is_none());
        assert!(cancel_cmd.current_preview_mesh_if_fresh().is_none());
        assert_eq!(cancel_cmd.preview_revision, rev_before_cancel);
        assert!(cancel_cmd.stale_results_discarded() >= 1);

        // 2. Document switch (doc_name + doc_content_hash change) WITHOUT calling mark_dirty()
        let mut switch_cmd =
            PendingFeatureCmd::start(PendingFeatureType::ExtrudeBoss, Some(sk1), &[], &[]);
        if let FeatureKind::ExtrudeBoss { depth_mm, .. } = &mut switch_cmd.kind {
            *depth_mm = 10.0;
        }
        run_async_preview_to_completion_deterministic(
            &mut switch_cmd,
            &doc1,
            &[],
            None,
            None,
            None,
            t0,
        );
        assert!(switch_cmd.is_preview_current());
        assert!(!switch_cmd.preview_dirty);
        let id_doc1 = switch_cmd.mesh_identity().expect("doc1 identity").clone();
        let gen_doc1 = switch_cmd.mesh_generation();
        let rev_doc1 = switch_cmd.preview_revision;
        assert_eq!(id_doc1.doc_name, "PartAlpha");

        // Switch to PartBeta (80x20 rectangle) WITHOUT calling mark_dirty()!
        let mut doc2 = PartDocument::empty("PartBeta");
        let mut sk2 = hainbuch_sketch::Sketch2D::new();
        sk2.add_rectangle(0.0, 0.0, 80.0, 20.0, false);
        let _ = doc2.push_feature(
            "BaseSketch",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk2,
            },
        );
        let t_sw = t0 + Duration::from_millis(200);
        // Must IMMEDIATELY detect doc switch, invalidate old PartAlpha ghost, and enter debounce!
        assert!(switch_cmd.poll_or_dispatch_async_preview_at(&doc2, &[], None, None, t_sw));
        assert!(!switch_cmd.is_preview_current());
        assert!(switch_cmd.preview_stale);
        assert!(
            switch_cmd.preview_mesh.is_none(),
            "old PartAlpha ghost must be cleared immediately on doc switch"
        );
        assert!(switch_cmd.current_preview_mesh_if_fresh().is_none());

        // Inject late Result for PartAlpha during debounce -> rejected fail-closed!
        switch_cmd
            .ensure_async_worker_for_test()
            .inject_completed_result_for_test(crate::commands::preview_worker::PreviewJobResult {
                generation: gen_doc1,
                identity: id_doc1,
                mesh: Some(Arc::new(RenderMesh::default())),
                mass_props: None,
                brep_sha256: None,
                tnp_registry: None,
                error: None,
                warning: None,
                failure_report: None,
                heal_report: None,
                surface_continuity: None,
                elapsed_ms: 1.0,
            });
        assert!(switch_cmd.poll_or_dispatch_async_preview_at(
            &doc2,
            &[],
            None,
            None,
            t_sw + Duration::from_millis(20),
        ));
        assert!(switch_cmd.preview_mesh.is_none());
        assert_eq!(switch_cmd.preview_revision, rev_doc1);

        // Complete preview for PartBeta -> fresh mesh has 80x20x10 = 16000 mm^3!
        run_async_preview_to_completion_deterministic(
            &mut switch_cmd,
            &doc2,
            &[],
            None,
            None,
            None,
            t_sw + Duration::from_millis(80),
        );
        assert!(switch_cmd.is_preview_current());
        assert_eq!(
            switch_cmd.mesh_identity().expect("doc2 identity").doc_name,
            "PartBeta"
        );
        let vol_beta = switch_cmd
            .preview_mass_props
            .expect("doc2 mass props")
            .volume_mm3;
        assert!((vol_beta - 16_000.0).abs() < 1.0);

        // 3. Undo/Redo on DocumentController invalidates preview automatically + via explicit hook!
        let (mut ctrl, _sk_id) = make_40x20x20_box_ctrl("UndoRedoPreviewPart");
        let mut hole_commit =
            PendingFeatureCmd::start(PendingFeatureType::HoleWizard, None, &[], &[]);
        if let FeatureKind::HoleWizard {
            diameter_mm,
            through_all,
            counterbore_dia_mm,
            counterbore_depth_mm,
            ..
        } = &mut hole_commit.kind
        {
            *diameter_mm = 8.0;
            *through_all = true;
            *counterbore_dia_mm = 0.0;
            *counterbore_depth_mm = 0.0;
        }
        hole_commit.commit(&mut ctrl).expect("commit hole");

        let edge_id = ctrl.mesh.edges[0].id;
        let mut undo_cmd = PendingFeatureCmd::start_with_mesh(
            PendingFeatureType::Fillet,
            None,
            &[edge_id],
            &[],
            Some(&ctrl.mesh),
        );
        run_async_preview_to_completion_deterministic(
            &mut undo_cmd,
            &ctrl.doc,
            &ctrl.resolved_planes,
            ctrl.solid.as_ref(),
            Some(&ctrl.mesh),
            Some(&ctrl.tnp_registry),
            t0 + Duration::from_millis(400),
        );
        assert!(undo_cmd.is_preview_current());
        let id_pre_undo = undo_cmd.mesh_identity().expect("pre-undo id").clone();
        let gen_pre_undo = undo_cmd.mesh_generation();
        let rev_pre_undo = undo_cmd.preview_revision;

        // Undo hole WITHOUT calling mark_dirty() -> must detect doc+B-Rep+TNP change immediately!
        assert!(ctrl.undo_step());
        let t_undo = t0 + Duration::from_millis(500);
        assert!(undo_cmd.poll_or_dispatch_async_preview_with_tnp_at(
            &ctrl.doc,
            &ctrl.resolved_planes,
            ctrl.solid.as_ref(),
            Some(&ctrl.mesh),
            Some(&ctrl.tnp_registry),
            t_undo,
        ));
        assert!(!undo_cmd.is_preview_current());
        assert!(undo_cmd.preview_mesh.is_none());
        let id_post_undo = undo_cmd
            .current_identity()
            .expect("post-undo identity")
            .clone();
        assert_ne!(id_pre_undo.doc_content_hash, id_post_undo.doc_content_hash);
        assert_ne!(
            id_pre_undo.brep_solid_sha256,
            id_post_undo.brep_solid_sha256
        );
        assert_ne!(
            id_pre_undo.tnp_fingerprint_sha256,
            id_post_undo.tnp_fingerprint_sha256
        );

        // Late pre-Undo result injected after Undo -> rejected fail-closed!
        undo_cmd
            .ensure_async_worker_for_test()
            .inject_completed_result_for_test(crate::commands::preview_worker::PreviewJobResult {
                generation: gen_pre_undo,
                identity: id_pre_undo,
                mesh: Some(Arc::new(RenderMesh::default())),
                mass_props: None,
                brep_sha256: None,
                tnp_registry: None,
                error: None,
                warning: None,
                failure_report: None,
                heal_report: None,
                surface_continuity: None,
                elapsed_ms: 1.0,
            });
        assert!(undo_cmd.poll_or_dispatch_async_preview_with_tnp_at(
            &ctrl.doc,
            &ctrl.resolved_planes,
            ctrl.solid.as_ref(),
            Some(&ctrl.mesh),
            Some(&ctrl.tnp_registry),
            t_undo + Duration::from_millis(15),
        ));
        assert!(undo_cmd.preview_mesh.is_none());
        assert_eq!(undo_cmd.preview_revision, rev_pre_undo);

        // Redo + explicit invalidate_for_external_change() -> rebuilds immediately without 60ms wait!
        assert!(ctrl.redo_step());
        undo_cmd.invalidate_for_external_change();
        assert!(!undo_cmd.is_preview_current());
        assert!(undo_cmd.preview_dirty);
        assert!(undo_cmd.poll_or_dispatch_async_preview_with_tnp_at(
            &ctrl.doc,
            &ctrl.resolved_planes,
            ctrl.solid.as_ref(),
            Some(&ctrl.mesh),
            Some(&ctrl.tnp_registry),
            t_undo + Duration::from_millis(20),
        ));
        assert!(
            !undo_cmd.preview_dirty,
            "invalidate_for_external_change must dispatch immediately without 60ms drag debounce"
        );
        let redo_gen = undo_cmd.request_generation();
        assert!(undo_cmd
            .ensure_async_worker_for_test()
            .wait_until_generation_settled_for_test(redo_gen, Duration::from_secs(30)));
        assert!(!undo_cmd.poll_or_dispatch_async_preview_with_tnp_at(
            &ctrl.doc,
            &ctrl.resolved_planes,
            ctrl.solid.as_ref(),
            Some(&ctrl.mesh),
            Some(&ctrl.tnp_registry),
            t_undo + Duration::from_millis(25),
        ));
        assert!(undo_cmd.is_preview_current());

        // 4. Matching generation with mismatched PreviewRequestIdentity (including edit_index!) -> rejected fail-closed!
        let mut mismatch_cmd =
            PendingFeatureCmd::start(PendingFeatureType::ExtrudeBoss, Some(sk1), &[], &[]);
        let t_mm = t0 + Duration::from_millis(700);
        let id_live = mismatch_cmd.compute_preview_request_identity(&doc1, &[], None, None, None);
        let mut forged_id = id_live.clone();
        mismatch_cmd.edit_index = Some(42);
        let id_with_edit_index =
            mismatch_cmd.compute_preview_request_identity(&doc1, &[], None, None, None);
        assert_ne!(
            id_live.feature_kind_sha256, id_with_edit_index.feature_kind_sha256,
            "edit_index must change feature_kind_sha256"
        );
        mismatch_cmd.edit_index = None;
        forged_id.feature_kind_sha256 = id_with_edit_index.feature_kind_sha256;
        forged_id.combined_sha256 = id_with_edit_index.combined_sha256;

        // Prime mismatch_cmd so current_identity == Some(id_live), preview_dirty == false, active gen == G
        let gen_mm = mismatch_cmd.request_generation();
        let gate_mm = mismatch_cmd
            .ensure_async_worker_for_test()
            .install_publish_gate_for_test(gen_mm);
        assert!(mismatch_cmd.poll_or_dispatch_async_preview_at(&doc1, &[], None, None, t_mm));
        assert!(gate_mm.wait_until_arrived(Duration::from_secs(30)));
        let rev_mm = mismatch_cmd.preview_revision;
        let discards_mm = mismatch_cmd.stale_results_discarded();

        // Inject result with EXACT matching generation `gen_mm`, but forged/mismatched identity!
        mismatch_cmd
            .ensure_async_worker_for_test()
            .inject_completed_result_for_test(crate::commands::preview_worker::PreviewJobResult {
                generation: gen_mm,
                identity: forged_id,
                mesh: Some(Arc::new(RenderMesh::default())),
                mass_props: None,
                brep_sha256: None,
                tnp_registry: None,
                error: None,
                warning: None,
                failure_report: None,
                heal_report: None,
                surface_continuity: None,
                elapsed_ms: 1.0,
            });
        let _ = mismatch_cmd.poll_or_dispatch_async_preview_at(
            &doc1,
            &[],
            None,
            None,
            t_mm + Duration::from_millis(5),
        );
        assert!(
            mismatch_cmd.preview_mesh.is_none(),
            "matching generation with mismatched PreviewRequestIdentity must NEVER be accepted"
        );
        assert!(!mismatch_cmd.is_preview_current());
        assert_eq!(mismatch_cmd.preview_revision, rev_mm);
        assert!(mismatch_cmd.stale_results_discarded() > discards_mm);

        // Clean up gate before drop
        gate_mm.release();
        let _ = gate_mm.wait_until_finished(Duration::from_secs(10));
    }

    #[test]
    fn preview_vs_commit_real_occt_parity_extrude_cut_fillet_chamfer_and_impossible_fillet_rollback(
    ) {
        fn assert_preview_matches_committed_brep(
            label: &str,
            preview_mp: MassProperties,
            preview_brep_sha: &str,
            preview_mesh: &RenderMesh,
            preview_tnp: &TnpRegistry,
            ctrl: &DocumentController,
        ) {
            let committed_solid = ctrl.solid.as_ref().expect("committed solid");
            let committed_mp = ctrl.mass_props;
            let committed_brep_sha = committed_solid
                .canonical_brep_sha256()
                .expect("committed canonical brep sha256");

            assert!(
                (preview_mp.volume_mm3 - committed_mp.volume_mm3).abs() < 1e-4,
                "{label}: preview analytical volume ({:.6}) must match committed ({:.6})",
                preview_mp.volume_mm3,
                committed_mp.volume_mm3
            );
            assert!(
                (preview_mp.surface_area_mm2 - committed_mp.surface_area_mm2).abs() < 1e-4,
                "{label}: preview surface area ({:.6}) must match committed ({:.6})",
                preview_mp.surface_area_mm2,
                committed_mp.surface_area_mm2
            );
            for axis in 0..3 {
                assert!(
                    (preview_mp.bbox_min[axis] - committed_mp.bbox_min[axis]).abs() < 1e-4,
                    "{label}: bbox_min[{axis}] mismatch: preview={} vs committed={}",
                    preview_mp.bbox_min[axis],
                    committed_mp.bbox_min[axis]
                );
                assert!(
                    (preview_mp.bbox_max[axis] - committed_mp.bbox_max[axis]).abs() < 1e-4,
                    "{label}: bbox_max[{axis}] mismatch: preview={} vs committed={}",
                    preview_mp.bbox_max[axis],
                    committed_mp.bbox_max[axis]
                );
            }
            assert_eq!(
                preview_mp.num_faces, committed_mp.num_faces,
                "{label}: num_faces parity"
            );
            assert_eq!(
                preview_mp.num_edges, committed_mp.num_edges,
                "{label}: num_edges parity"
            );
            assert_eq!(
                preview_brep_sha, committed_brep_sha,
                "{label}: canonical B-Rep SHA-256 must match identically between preview and commit"
            );

            let mut preview_face_ids: Vec<u32> = preview_mesh.faces.iter().map(|f| f.id).collect();
            let mut committed_face_ids: Vec<u32> = ctrl.mesh.faces.iter().map(|f| f.id).collect();
            preview_face_ids.sort_unstable();
            committed_face_ids.sort_unstable();
            assert_eq!(
                preview_face_ids, committed_face_ids,
                "{label}: Face IDs must match identically between preview and commit"
            );
            assert_eq!(
                preview_tnp.face_id_to_key, ctrl.tnp_registry.face_id_to_key,
                "{label}: TNP face_id_to_key bindings must match identically"
            );
            assert_eq!(
                preview_tnp.edge_id_to_key, ctrl.tnp_registry.edge_id_to_key,
                "{label}: TNP edge_id_to_key bindings must match identically"
            );
        }

        let (base_doc, sk_id) = make_40x20_sketch_doc("PreviewCommitParityPart");
        let mut ctrl = DocumentController::new(base_doc);
        let t0 = Instant::now();

        // 1. ExtrudeBoss: 40 x 20 x 10 mm -> exact analytical volume = 8,000.0 mm^3
        let mut ext_cmd =
            PendingFeatureCmd::start(PendingFeatureType::ExtrudeBoss, Some(sk_id), &[], &[]);
        if let FeatureKind::ExtrudeBoss { depth_mm, .. } = &mut ext_cmd.kind {
            *depth_mm = 10.0;
        }
        run_async_preview_to_completion_deterministic(
            &mut ext_cmd,
            &ctrl.doc,
            &ctrl.resolved_planes,
            ctrl.solid.as_ref(),
            Some(&ctrl.mesh),
            Some(&ctrl.tnp_registry),
            t0,
        );
        assert!(ext_cmd.is_preview_current());
        assert!(
            ext_cmd
                .preview_status_summary()
                .contains("keine Fertigungsfreigabe"),
            "preview status must explicitly state preview is NOT a manufacturing release"
        );
        let ext_mp = ext_cmd
            .preview_mass_props
            .expect("extrude preview mass props");
        let ext_sha = ext_cmd
            .preview_brep_sha256
            .clone()
            .expect("extrude preview brep sha");
        let ext_mesh = ext_cmd
            .current_preview_mesh_if_fresh()
            .expect("extrude preview mesh")
            .clone();
        let ext_tnp = ext_cmd
            .preview_tnp_registry
            .clone()
            .expect("extrude preview tnp");
        assert!((ext_mp.volume_mm3 - 8_000.0).abs() < 0.5);

        let _ext_fid = ext_cmd.commit(&mut ctrl).expect("commit ExtrudeBoss");
        assert_preview_matches_committed_brep(
            "ExtrudeBoss",
            ext_mp,
            &ext_sha,
            &ext_mesh,
            &ext_tnp,
            &ctrl,
        );

        // 2. ExtrudeCut: through-circle Ø10 mm (R=5) -> analytical remaining volume = 8000 - pi*25*10 = 7214.602 mm^3
        let mut cut_sk = hainbuch_sketch::Sketch2D::new();
        cut_sk.add_circle(0.0, 0.0, 5.0, false);
        let cut_sk_id = ctrl.doc.push_feature(
            "CutHoleSketch",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 10.0),
                plane_feature_id: None,
                sketch: cut_sk,
            },
        );
        ctrl.rebuild_no_autosave();

        let mut cut_cmd =
            PendingFeatureCmd::start(PendingFeatureType::ExtrudeCut, Some(cut_sk_id), &[], &[]);
        if let FeatureKind::ExtrudeCut {
            depth_mm,
            through_all,
            reverse,
            ..
        } = &mut cut_cmd.kind
        {
            *depth_mm = 10.0;
            *through_all = true;
            *reverse = true;
        }
        run_async_preview_to_completion_deterministic(
            &mut cut_cmd,
            &ctrl.doc,
            &ctrl.resolved_planes,
            ctrl.solid.as_ref(),
            Some(&ctrl.mesh),
            Some(&ctrl.tnp_registry),
            t0 + Duration::from_millis(100),
        );
        assert!(cut_cmd.is_preview_current());
        let cut_mp = cut_cmd.preview_mass_props.expect("cut preview mass props");
        let cut_sha = cut_cmd
            .preview_brep_sha256
            .clone()
            .expect("cut preview brep sha");
        let cut_mesh = cut_cmd
            .current_preview_mesh_if_fresh()
            .expect("cut preview mesh")
            .clone();
        let cut_tnp = cut_cmd
            .preview_tnp_registry
            .clone()
            .expect("cut preview tnp");
        let expected_after_cut = 8_000.0 - std::f64::consts::PI * 25.0 * 10.0;
        assert!(
            (cut_mp.volume_mm3 - expected_after_cut).abs() < 1.0,
            "ExtrudeCut analytical volume mismatch: got {:.3}, expected {:.3}",
            cut_mp.volume_mm3,
            expected_after_cut
        );

        let _cut_fid = cut_cmd.commit(&mut ctrl).expect("commit ExtrudeCut");
        assert_preview_matches_committed_brep(
            "ExtrudeCut",
            cut_mp,
            &cut_sha,
            &cut_mesh,
            &cut_tnp,
            &ctrl,
        );

        // 3. Fillet: R = 2.0 mm on top long straight edge (z = +10, y = 10, len = 40 mm)
        let fillet_edge = ctrl
            .mesh
            .edges
            .iter()
            .find(|e| {
                !e.is_circular
                    && (e.midpoint[1] - 10.0).abs() < 0.2
                    && e.midpoint[2] > 9.5
                    && (e.length_mm - 40.0).abs() < 0.5
            })
            .expect("top +Z 40 mm straight edge for Fillet")
            .id;
        let mut fil_cmd = PendingFeatureCmd::start_with_mesh(
            PendingFeatureType::Fillet,
            None,
            &[fillet_edge],
            &[],
            Some(&ctrl.mesh),
        );
        if let FeatureKind::Fillet { radius_mm, .. } = &mut fil_cmd.kind {
            *radius_mm = 2.0;
        }
        run_async_preview_to_completion_deterministic(
            &mut fil_cmd,
            &ctrl.doc,
            &ctrl.resolved_planes,
            ctrl.solid.as_ref(),
            Some(&ctrl.mesh),
            Some(&ctrl.tnp_registry),
            t0 + Duration::from_millis(200),
        );
        assert!(fil_cmd.is_preview_current());
        let fil_mp = fil_cmd
            .preview_mass_props
            .expect("fillet preview mass props");
        let fil_sha = fil_cmd
            .preview_brep_sha256
            .clone()
            .expect("fillet preview brep sha");
        let fil_mesh = fil_cmd
            .current_preview_mesh_if_fresh()
            .expect("fillet preview mesh")
            .clone();
        let fil_tnp = fil_cmd
            .preview_tnp_registry
            .clone()
            .expect("fillet preview tnp");
        let expected_after_fillet = expected_after_cut - (4.0 - std::f64::consts::PI) * 40.0;
        assert!(
            (fil_mp.volume_mm3 - expected_after_fillet).abs() < 1.0,
            "Fillet R2 analytical volume mismatch: got {:.3}, expected {:.3}",
            fil_mp.volume_mm3,
            expected_after_fillet
        );

        let fil_fid = fil_cmd.commit(&mut ctrl).expect("commit Fillet");
        assert!(
            ctrl.doc.tnp_edge_refs.contains_key(&fil_fid),
            "committed Fillet must carry TNP edge bindings"
        );
        assert_preview_matches_committed_brep(
            "Fillet", fil_mp, &fil_sha, &fil_mesh, &fil_tnp, &ctrl,
        );

        // 4. Chamfer: d = 1.5 mm on opposite top long straight edge (z = -10, y = 10, len = 40 mm)
        let chamfer_edge = ctrl
            .mesh
            .edges
            .iter()
            .find(|e| {
                !e.is_circular
                    && (e.midpoint[1] - 10.0).abs() < 0.2
                    && e.midpoint[2] < -9.5
                    && (e.length_mm - 40.0).abs() < 0.5
            })
            .expect("top -Z 40 mm straight edge for Chamfer")
            .id;
        let mut ch_cmd = PendingFeatureCmd::start_with_mesh(
            PendingFeatureType::Chamfer,
            None,
            &[chamfer_edge],
            &[],
            Some(&ctrl.mesh),
        );
        if let FeatureKind::Chamfer { distance_mm, .. } = &mut ch_cmd.kind {
            *distance_mm = 1.5;
        }
        run_async_preview_to_completion_deterministic(
            &mut ch_cmd,
            &ctrl.doc,
            &ctrl.resolved_planes,
            ctrl.solid.as_ref(),
            Some(&ctrl.mesh),
            Some(&ctrl.tnp_registry),
            t0 + Duration::from_millis(300),
        );
        assert!(ch_cmd.is_preview_current());
        let ch_mp = ch_cmd
            .preview_mass_props
            .expect("chamfer preview mass props");
        let ch_sha = ch_cmd
            .preview_brep_sha256
            .clone()
            .expect("chamfer preview brep sha");
        let ch_mesh = ch_cmd
            .current_preview_mesh_if_fresh()
            .expect("chamfer preview mesh")
            .clone();
        let ch_tnp = ch_cmd
            .preview_tnp_registry
            .clone()
            .expect("chamfer preview tnp");
        let expected_after_chamfer = expected_after_fillet - 0.5 * 1.5 * 1.5 * 40.0;
        assert!(
            (ch_mp.volume_mm3 - expected_after_chamfer).abs() < 1.0,
            "Chamfer 1.5 mm analytical volume mismatch: got {:.3}, expected {:.3}",
            ch_mp.volume_mm3,
            expected_after_chamfer
        );

        let ch_fid = ch_cmd.commit(&mut ctrl).expect("commit Chamfer");
        assert!(
            ctrl.doc.tnp_edge_refs.contains_key(&ch_fid),
            "committed Chamfer must carry TNP edge bindings"
        );
        assert_preview_matches_committed_brep("Chamfer", ch_mp, &ch_sha, &ch_mesh, &ch_tnp, &ctrl);

        // 5. Impossible Fillet (R = 999 mm) preview & commit rollback must leave doc, Undo/Redo,
        //    and active B-Rep solid 100% unchanged!
        let rp = PendingFeatureCmd::start_ref_plane_offset(BasePlane::Top, None, "Oben", 35.0);
        rp.commit(&mut ctrl)
            .expect("commit RefPlane for redo stack");
        assert!(ctrl.undo_step(), "populate both undo and redo stacks");
        assert!(ctrl.undo.can_undo());
        assert!(ctrl.undo.can_redo());

        let before_doc_json = serde_json::to_string(&ctrl.doc).expect("doc json before");
        let before_solid_sha = ctrl
            .solid
            .as_ref()
            .expect("solid before")
            .canonical_brep_sha256()
            .expect("brep sha before");
        let before_vol = ctrl.mass_props.volume_mm3;
        let before_undo = ctrl.undo_labels.clone();
        let before_redo = ctrl.redo_labels.clone();
        let before_rev = ctrl.mesh_revision;
        let any_edge = ctrl.mesh.edges[0].id;

        let mut bad_fillet = PendingFeatureCmd::start_with_mesh(
            PendingFeatureType::Fillet,
            None,
            &[any_edge],
            &[],
            Some(&ctrl.mesh),
        );
        if let FeatureKind::Fillet { radius_mm, .. } = &mut bad_fillet.kind {
            *radius_mm = 999.0;
        }
        run_async_preview_to_completion_deterministic(
            &mut bad_fillet,
            &ctrl.doc,
            &ctrl.resolved_planes,
            ctrl.solid.as_ref(),
            Some(&ctrl.mesh),
            Some(&ctrl.tnp_registry),
            t0 + Duration::from_millis(400),
        );
        assert!(bad_fillet.is_preview_current());
        assert!(bad_fillet.preview_error.is_some());
        assert!(bad_fillet.preview_mesh.is_none());
        assert!(bad_fillet.current_preview_mesh_if_fresh().is_none());
        assert!(bad_fillet.preview_mass_props.is_none());
        assert!(bad_fillet.preview_brep_sha256.is_none());

        assert!(
            bad_fillet.commit(&mut ctrl).is_err(),
            "impossible Fillet R999 commit must fail closed and roll back atomically"
        );
        assert_eq!(
            serde_json::to_string(&ctrl.doc).expect("doc json after"),
            before_doc_json
        );
        assert_eq!(
            ctrl.solid
                .as_ref()
                .expect("solid after")
                .canonical_brep_sha256()
                .expect("brep sha after"),
            before_solid_sha
        );
        assert!((ctrl.mass_props.volume_mm3 - before_vol).abs() < 1e-6);
        assert_eq!(ctrl.undo_labels, before_undo);
        assert_eq!(ctrl.redo_labels, before_redo);
        assert!(ctrl.undo.can_undo());
        assert!(ctrl.undo.can_redo());
        assert_eq!(ctrl.mesh_revision, before_rev);
    }

    #[test]
    fn sync_update_preview_if_needed_at_tracks_identity_and_pre_debounce_staleness() {
        let (doc1, sk1) = make_40x20_sketch_doc("SyncPreviewDocA");
        let mut cmd =
            PendingFeatureCmd::start(PendingFeatureType::ExtrudeBoss, Some(sk1), &[], &[]);
        if let FeatureKind::ExtrudeBoss { depth_mm, .. } = &mut cmd.kind {
            *depth_mm = 10.0;
        }
        let t0 = Instant::now();
        assert!(!cmd.update_preview_if_needed_at(&doc1, &[], None, None, t0));
        assert!(cmd.is_preview_current());
        assert!(!cmd.preview_stale);
        assert!(cmd.current_preview_mesh_if_fresh().is_some());
        let gen1 = cmd.mesh_generation();

        // Mutate depth 10 -> 25 mm WITHOUT setting preview_dirty manually -> detected & debounced!
        if let FeatureKind::ExtrudeBoss { depth_mm, .. } = &mut cmd.kind {
            *depth_mm = 25.0;
        }
        assert!(
            cmd.update_preview_if_needed_at(&doc1, &[], None, None, t0 + Duration::from_millis(10)),
            "sync path must enter 60ms debounce after initial preview"
        );
        assert!(!cmd.is_preview_current());
        assert!(cmd.preview_stale);
        assert!(cmd.current_preview_mesh_if_fresh().is_none());
        assert!(cmd.request_generation() > gen1);

        // Advance injectable clock past 60ms debounce -> completes fresh 25 mm preview!
        assert!(!cmd.update_preview_if_needed_at(
            &doc1,
            &[],
            None,
            None,
            t0 + Duration::from_millis(80),
        ));
        assert!(cmd.is_preview_current());
        assert_eq!(cmd.mesh_generation(), cmd.request_generation());
        let vol = cmd.preview_mass_props.expect("sync mass props").volume_mm3;
        assert!((vol - 40.0 * 20.0 * 25.0).abs() < 1.0);
    }

    #[test]
    fn surfacing_commands_start_empty_fail_closed_and_preselect_unambiguously() {
        let (mut ctrl, _sk_id) = make_40x20x20_box_ctrl("SurfacingEmptyFailClosed");
        let orig_feat_count = ctrl.doc.features.len();
        let orig_undo = ctrl.undo_labels.len();

        for cmd_ty in [
            PendingFeatureType::FillPatch,
            PendingFeatureType::RuledSurface,
            PendingFeatureType::SurfaceExtend,
            PendingFeatureType::BoundaryPatchG2,
            PendingFeatureType::GuideLoft,
        ] {
            let mut cmd =
                PendingFeatureCmd::start_with_mesh(cmd_ty, None, &[], &[], Some(&ctrl.mesh));
            match &cmd.kind {
                FeatureKind::FillPatch {
                    boundary_3d,
                    boundary_ref,
                    ..
                } => {
                    assert!(boundary_3d.is_empty());
                    assert!(boundary_ref.is_none());
                }
                FeatureKind::RuledSurface {
                    loop_a_3d,
                    loop_b_3d,
                    profile_a_ref,
                    profile_b_ref,
                    ..
                } => {
                    assert!(loop_a_3d.is_empty());
                    assert!(loop_b_3d.is_empty());
                    assert!(profile_a_ref.is_none());
                    assert!(profile_b_ref.is_none());
                }
                FeatureKind::SurfaceExtend {
                    face_id,
                    face_signature,
                    ..
                } => {
                    assert_eq!(
                        *face_id, 0,
                        "SurfaceExtend must NEVER default to face 1 when no face is selected"
                    );
                    assert!(face_signature.is_none());
                }
                FeatureKind::BoundaryPatchG2 {
                    boundary_3d,
                    boundary_ref,
                    interior_guides_3d,
                    support_face_id,
                    support_face_signature,
                    continuity_mode,
                    ..
                } => {
                    assert!(boundary_3d.is_empty());
                    assert!(boundary_ref.is_none());
                    assert!(interior_guides_3d.is_empty());
                    assert!(support_face_id.is_none());
                    assert!(support_face_signature.is_none());
                    assert_eq!(*continuity_mode, Some(BoundaryPatchMode::FreeC0Plate));
                }
                FeatureKind::GuideLoft {
                    start_loop_3d,
                    end_loop_3d,
                    guide_curve_3d,
                    start_profile_ref,
                    end_profile_ref,
                    guide_ref,
                    ..
                } => {
                    assert!(start_loop_3d.is_empty());
                    assert!(end_loop_3d.is_empty());
                    assert!(guide_curve_3d.is_empty());
                    assert!(start_profile_ref.is_none());
                    assert!(end_profile_ref.is_none());
                    assert!(guide_ref.is_none());
                }
                other => panic!("unexpected surfacing variant: {other:?}"),
            }
            assert!(
                cmd.validate_before_commit().is_err(),
                "{cmd_ty:?} must fail closed before commit when unconfigured"
            );
            cmd.update_preview_if_needed(
                &ctrl.doc,
                &ctrl.resolved_planes,
                ctrl.solid.as_ref(),
                Some(&ctrl.mesh),
            );
            assert!(
                cmd.preview_error.is_some(),
                "{cmd_ty:?} must surface instant preview error when unconfigured"
            );
            assert!(cmd.preview_mesh.is_none());
            assert!(cmd.preview_surface_continuity.is_none());
            assert!(
                cmd.commit(&mut ctrl).is_err(),
                "{cmd_ty:?} commit must fail closed with 0 Undo"
            );
            assert_eq!(ctrl.doc.features.len(), orig_feat_count);
            assert_eq!(ctrl.undo_labels.len(), orig_undo);
        }

        // Pre-selecting 1 face before starting BoundaryPatchG2 binds support_face_id + signature + SupportedG1Tangent
        // WITHOUT fabricating a fake rectangle!
        let first_face_id = ctrl.mesh.faces[0].id;
        let pre_bp = PendingFeatureCmd::start_with_mesh(
            PendingFeatureType::BoundaryPatchG2,
            None,
            &[],
            &[first_face_id],
            Some(&ctrl.mesh),
        );
        match &pre_bp.kind {
            FeatureKind::BoundaryPatchG2 {
                boundary_3d,
                boundary_ref,
                support_face_id,
                support_face_signature,
                continuity_mode,
                ..
            } => {
                assert!(boundary_3d.is_empty());
                assert!(boundary_ref.is_none());
                assert_eq!(*support_face_id, Some(first_face_id));
                assert!(support_face_signature.is_some());
                assert_eq!(
                    *continuity_mode,
                    Some(BoundaryPatchMode::SupportedG1Tangent)
                );
            }
            other => panic!("expected BoundaryPatchG2, got {other:?}"),
        }
        assert!(
            pre_bp.validate_before_commit().is_err(),
            "BoundaryPatchG2 with support face but no boundary must still fail closed"
        );

        // SupportedG1Tangent / SupportedG2Curvature with valid boundary but NO support face must fail closed
        for mode in [
            BoundaryPatchMode::SupportedG1Tangent,
            BoundaryPatchMode::SupportedG2Curvature,
        ] {
            let mut missing_sf =
                PendingFeatureCmd::start(PendingFeatureType::BoundaryPatchG2, None, &[], &[]);
            if let FeatureKind::BoundaryPatchG2 {
                ref mut boundary_ref,
                ref mut continuity_mode,
                ..
            } = missing_sf.kind
            {
                *boundary_ref = Some(SurfaceProfileRef::ManualPoints3D {
                    points_3d: vec![[0.0, 0.0, 0.0], [30.0, 0.0, 0.0], [15.0, 0.0, 25.0]],
                    flip_orientation: false,
                });
                *continuity_mode = Some(mode);
            }
            assert!(
                missing_sf.validate_before_commit().is_err(),
                "{mode:?} without support face must fail closed"
            );
        }

        // Degenerate/collinear and NaN ManualPoints3D must fail closed
        let mut degen_fp = PendingFeatureCmd::start(PendingFeatureType::FillPatch, None, &[], &[]);
        if let FeatureKind::FillPatch {
            ref mut boundary_ref,
            ..
        } = degen_fp.kind
        {
            *boundary_ref = Some(SurfaceProfileRef::ManualPoints3D {
                points_3d: vec![[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [20.0, 0.0, 0.0]],
                flip_orientation: false,
            });
        }
        assert!(degen_fp.validate_before_commit().is_err());
    }

    #[test]
    fn surfacing_asymmetric_guide_loft_and_boundary_patch_continuity_preview_identity() {
        use hainbuch_core::SeamContinuityLevel;

        let mut doc = PartDocument::empty("SurfacingAsymmetricCycle18");
        let mut sk_start = hainbuch_sketch::Sketch2D::new();
        let s0 = sk_start.add_point(10.0, -6.0, true);
        let s1 = sk_start.add_point(56.0, -10.0, true);
        let s2 = sk_start.add_point(48.0, 24.0, true);
        let s3 = sk_start.add_point(14.0, 18.0, true);
        sk_start.add_line(s0, s1, false);
        sk_start.add_line(s1, s2, false);
        sk_start.add_line(s2, s3, false);
        sk_start.add_line(s3, s0, false);
        let sk_start_id = doc.push_feature(
            "AsymStart",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk_start,
            },
        );

        let mut sk_end = hainbuch_sketch::Sketch2D::new();
        let e0 = sk_end.add_point(16.0, -2.0, true);
        let e1 = sk_end.add_point(44.0, -4.0, true);
        let e2 = sk_end.add_point(40.0, 16.0, true);
        let e3 = sk_end.add_point(18.0, 12.0, true);
        sk_end.add_line(e0, e1, false);
        sk_end.add_line(e1, e2, false);
        sk_end.add_line(e2, e3, false);
        sk_end.add_line(e3, e0, false);
        let sk_end_id = doc.push_feature(
            "AsymEnd",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk_end,
            },
        );

        let mut sk3d = Sketch3D::new();
        let _ = sk3d.add_spline(
            &[[32.0, 0.0, 5.0], [46.0, 28.0, 11.0], [36.0, 60.0, 1.0]],
            false,
            false,
        );
        let guide_id = doc.push_feature("AsymGuide3D", FeatureKind::Sketch3D { sketch: sk3d });

        // 1. GuideLoft with asymmetric 2D profiles + 3D guide curve succeeds and reflects real geometry
        let mut loft_ctrl = DocumentController::new(doc.clone());
        let mut loft_cmd = PendingFeatureCmd::start(PendingFeatureType::GuideLoft, None, &[], &[]);
        if let FeatureKind::GuideLoft {
            ref mut start_profile_ref,
            ref mut end_profile_ref,
            ref mut guide_ref,
            ..
        } = loft_cmd.kind
        {
            *start_profile_ref = Some(SurfaceProfileRef::SketchProfile {
                sketch_id: sk_start_id,
                profile_index: 0,
                flip_orientation: false,
            });
            *end_profile_ref = Some(SurfaceProfileRef::SketchProfile {
                sketch_id: sk_end_id,
                profile_index: 0,
                flip_orientation: false,
            });
            *guide_ref = Some(SurfaceGuideRef::SketchCurve {
                sketch_id: guide_id,
                entity_index: 0,
                flip_orientation: false,
            });
        }
        loft_cmd.mark_dirty();
        loft_cmd.update_preview_if_needed(&loft_ctrl.doc, &loft_ctrl.resolved_planes, None, None);
        assert!(
            loft_cmd.preview_error.is_none(),
            "GuideLoft preview error: {:?}",
            loft_cmd.preview_error
        );
        assert!(loft_cmd.preview_mesh.is_some());
        let loft_preview_vol = loft_cmd
            .preview_mass_props
            .expect("GuideLoft preview mass props")
            .volume_mm3;
        let loft_fid = loft_cmd.commit(&mut loft_ctrl).expect("commit GuideLoft");
        assert!(matches!(
            loft_ctrl.doc.feature(loft_fid).unwrap().kind,
            FeatureKind::GuideLoft { .. }
        ));
        assert!(loft_ctrl.mass_props.volume_mm3 > 10_000.0);
        assert!(
            (loft_preview_vol - loft_ctrl.mass_props.volume_mm3).abs() < 1.0,
            "GuideLoft preview volume ({loft_preview_vol:.3}) must match committed ({:.3})",
            loft_ctrl.mass_props.volume_mm3
        );
        // Verify real asymmetric X offset along user guide rail (min X >= 5.0 mm, max X >= 55.0 mm;
        // NEVER hardcoded [-25..25] rectangle or [0..18] default guide!)
        assert!(
            loft_ctrl.mass_props.bbox_min[0] > 5.0 && loft_ctrl.mass_props.bbox_max[0] > 55.0,
            "GuideLoft bbox X must reflect user asymmetric profile + guide, got [{}, {}]",
            loft_ctrl.mass_props.bbox_min[0],
            loft_ctrl.mass_props.bbox_max[0]
        );

        // 2. BoundaryPatchG2 in FreeC0Plate mode: honest G0 continuity report (NEVER G2!),
        // PreviewRequestIdentity changes on field mutations, and mark_dirty clears continuity immediately!
        let bp_ctrl = DocumentController::new(doc);
        let mut bp_cmd =
            PendingFeatureCmd::start(PendingFeatureType::BoundaryPatchG2, None, &[], &[]);
        if let FeatureKind::BoundaryPatchG2 {
            ref mut boundary_ref,
            ref mut continuity_mode,
            ref mut thickness_mm,
            ..
        } = bp_cmd.kind
        {
            *boundary_ref = Some(SurfaceProfileRef::SketchProfile {
                sketch_id: sk_start_id,
                profile_index: 0,
                flip_orientation: false,
            });
            *continuity_mode = Some(BoundaryPatchMode::FreeC0Plate);
            *thickness_mm = 3.5;
        }
        let id_before_flip =
            bp_cmd.compute_preview_request_identity(&bp_ctrl.doc, &[], None, None, None);
        let t0 = Instant::now();
        assert!(!bp_cmd.update_preview_if_needed_at(&bp_ctrl.doc, &[], None, None, t0));
        assert!(
            bp_cmd.preview_error.is_none(),
            "FreeC0Plate preview error: {:?}",
            bp_cmd.preview_error
        );
        assert!(bp_cmd.is_preview_current());
        let rep = bp_cmd
            .current_preview_surface_continuity_if_fresh()
            .expect("FreeC0Plate must populate fresh SurfaceSeamContinuityReport");
        assert_eq!(rep.requested_continuity, SeamContinuityLevel::G0Position);
        assert_eq!(rep.achieved_continuity, SeamContinuityLevel::G0Position);
        assert!(rep.meets_requested);
        assert!(rep.max_curvature_diff_inv_mm.is_none());

        // Flip orientation -> PreviewRequestIdentity MUST change and mark_dirty MUST clear continuity!
        if let FeatureKind::BoundaryPatchG2 {
            boundary_ref: Some(ref mut pref),
            ..
        } = bp_cmd.kind
        {
            *pref.flip_orientation_mut() = true;
        }
        let id_after_flip =
            bp_cmd.compute_preview_request_identity(&bp_ctrl.doc, &[], None, None, None);
        assert_ne!(
            id_before_flip.feature_kind_sha256, id_after_flip.feature_kind_sha256,
            "flip_orientation mutation must change PreviewRequestIdentity"
        );
        bp_cmd.mark_dirty();
        assert!(bp_cmd.preview_surface_continuity.is_none());
        assert!(bp_cmd
            .current_preview_surface_continuity_if_fresh()
            .is_none());

        // Async preview also harvests SurfaceSeamContinuityReport cleanly
        run_async_preview_to_completion_deterministic(
            &mut bp_cmd,
            &bp_ctrl.doc,
            &bp_ctrl.resolved_planes,
            None,
            None,
            None,
            t0 + Duration::from_millis(120),
        );
        assert!(bp_cmd.is_preview_current());
        let async_gen = bp_cmd.mesh_generation();
        let async_id = bp_cmd
            .mesh_identity()
            .expect("async BoundaryPatchG2 identity")
            .clone();
        let async_rep = bp_cmd
            .current_preview_surface_continuity_if_fresh()
            .expect("async BoundaryPatchG2 preview must harvest SurfaceSeamContinuityReport")
            .clone();
        assert_eq!(
            async_rep.requested_continuity,
            SeamContinuityLevel::G0Position
        );
        assert_eq!(
            async_rep.achieved_continuity,
            SeamContinuityLevel::G0Position
        );

        // cancel_preview clears continuity report immediately and rejects late stale report fail-closed
        bp_cmd.cancel_preview();
        assert!(bp_cmd.preview_surface_continuity.is_none());
        assert!(bp_cmd
            .current_preview_surface_continuity_if_fresh()
            .is_none());
        bp_cmd
            .ensure_async_worker_for_test()
            .inject_completed_result_for_test(crate::commands::preview_worker::PreviewJobResult {
                generation: async_gen,
                identity: async_id,
                mesh: Some(Arc::new(RenderMesh::default())),
                mass_props: None,
                brep_sha256: None,
                tnp_registry: None,
                error: None,
                warning: None,
                failure_report: None,
                heal_report: None,
                surface_continuity: Some(async_rep),
                elapsed_ms: 1.0,
            });
        let _ = bp_cmd.poll_or_dispatch_async_preview_at(
            &bp_ctrl.doc,
            &[],
            None,
            None,
            t0 + Duration::from_millis(140),
        );
        assert!(
            bp_cmd.preview_surface_continuity.is_none(),
            "late cancelled SurfaceSeamContinuityReport must NEVER resurface"
        );
        assert!(bp_cmd
            .current_preview_surface_continuity_if_fresh()
            .is_none());
    }

    #[test]
    fn c19_edit_recognized_hole_cmd_validation_and_ok_gating_fail_closed() {
        let blk = BrepSolid::make_box([40.0, 21.0, 40.0], [-20.0, 0.0, -20.0]).expect("blk");
        let c1 =
            BrepSolid::make_cylinder(5.0, 11.0, [0.0, -1.0, 0.0], [0.0, 1.0, 0.0]).expect("c1");
        let c2 =
            BrepSolid::make_cylinder(5.0, 11.0, [0.0, 11.0, 0.0], [0.0, 1.0, 0.0]).expect("c2");
        let solid = blk.cut(&c1).expect("c1").cut(&c2).expect("c2");
        let mesh = solid.tessellate(0.2, 0.25);
        let rep = hainbuch_core::recognize_brep_features(&solid, &mesh, &[]);
        assert_eq!(rep.holes.len(), 2);
        let h1 = &rep.holes[0];

        // Unsupported classification & multi-solid rejected at construction
        let mut unsupported = h1.clone();
        unsupported.classification = HoleClassification::BlindRoundedSphere;
        unsupported.editable = false;
        assert!(
            PendingFeatureCmd::try_start_edit_recognized_hole(&unsupported, Some(&mesh)).is_err()
        );

        let mut multi = h1.clone();
        multi.solid_count = 2;
        assert!(PendingFeatureCmd::try_start_edit_recognized_hole(&multi, Some(&mesh)).is_err());

        // Valid BlindFlat construction starts as No-op with OK blocked
        let mut cmd =
            PendingFeatureCmd::try_start_edit_recognized_hole(h1, Some(&mesh)).expect("start");
        assert!(cmd.validate_before_commit().is_err());
        assert!(cmd.edit_recognized_hole_ok_block_reason().is_some());

        // Invalid values (NaN, 0.0, 0.05) fail closed immediately
        for bad in [f64::NAN, 0.0, 0.05, -2.0] {
            if let FeatureKind::EditRecognizedHole {
                target_depth_mm, ..
            } = &mut cmd.kind
            {
                *target_depth_mm = Some(bad);
            }
            cmd.mark_dirty();
            assert!(
                cmd.validate_before_commit().is_err(),
                "depth={bad} must fail closed"
            );
            assert!(cmd.edit_recognized_hole_ok_block_reason().is_some());
        }

        // Valid change sets edit_kind = DepthOnly, still blocks OK until preview is fresh!
        if let FeatureKind::EditRecognizedHole {
            target_depth_mm, ..
        } = &mut cmd.kind
        {
            *target_depth_mm = Some(9.0);
        }
        cmd.mark_dirty();
        assert!(cmd.validate_before_commit().is_ok());
        assert!(
            cmd.edit_recognized_hole_ok_block_reason().is_some(),
            "OK must stay blocked until a fresh preview is available"
        );
        match &cmd.kind {
            FeatureKind::EditRecognizedHole { edit_kind, .. } => {
                assert_eq!(*edit_kind, RecognizedHoleEditKind::DepthOnly);
            }
            other => panic!("unexpected {other:?}"),
        }
    }

    #[test]
    fn c19c9_bug4_sheet_metal_all_variants_fail_closed_and_clear_preview_mesh() {
        use hainbuch_core::sheet_metal::{
            BendDirection, EdgeFlangeSpec, FlangeEdge, SheetMetalParams,
        };

        // 1. Invalid SheetBaseFlange (thickness=0, k_factor=1.5, width<=0) -> preview_error, mesh=None, commit Err
        let mut empty_ctrl = DocumentController::new(PartDocument::empty("SheetBaseValidation"));
        for bad_params in [
            (
                0.0,
                60.0,
                SheetMetalParams {
                    thickness_mm: 2.0,
                    bend_radius_mm: 2.0,
                    k_factor: 0.4,
                    ..SheetMetalParams::default()
                },
            ),
            (
                100.0,
                60.0,
                SheetMetalParams {
                    thickness_mm: 0.0,
                    bend_radius_mm: 2.0,
                    k_factor: 0.4,
                    ..SheetMetalParams::default()
                },
            ),
            (
                100.0,
                60.0,
                SheetMetalParams {
                    thickness_mm: 2.0,
                    bend_radius_mm: 2.0,
                    k_factor: 1.5,
                    ..SheetMetalParams::default()
                },
            ),
        ] {
            let mut cmd = PendingFeatureCmd::start(PendingFeatureType::SheetMetal, None, &[], &[]);
            cmd.name = "UngueltigerBasisflansch".into();
            cmd.kind = FeatureKind::SheetBaseFlange {
                base_width_mm: bad_params.0,
                base_depth_mm: bad_params.1,
                params: bad_params.2,
            };
            cmd.mark_dirty();
            let _ = cmd.update_preview_if_needed(
                &empty_ctrl.doc,
                &empty_ctrl.resolved_planes,
                None,
                None,
            );
            assert!(
                cmd.preview_error.is_some(),
                "Invalid SheetBaseFlange must set preview_error"
            );
            assert!(
                cmd.current_preview_mesh_if_fresh().is_none(),
                "Invalid SheetBaseFlange must clear preview_mesh"
            );
            assert!(
                cmd.commit(&mut empty_ctrl).is_err(),
                "Invalid SheetBaseFlange commit must return Err"
            );
        }

        // 2. SheetEdgeFlange & SheetUnfold on solid flange (no prior sheet metal) -> preview_error, mesh=None, commit Err
        let mut solid_ctrl = DocumentController::new(PartDocument::sample_hainbuch_flange());
        let solid_feat_count = solid_ctrl.doc.features.len();
        for invalid_kind in [
            FeatureKind::SheetEdgeFlange {
                flange: EdgeFlangeSpec {
                    edge: FlangeEdge::PosX,
                    length_mm: 25.0,
                    angle_deg: 90.0,
                    direction: BendDirection::Up,
                    bend_radius_mm: None,
                    relief_width_mm: None,
                    relief_depth_mm: None,
                },
            },
            FeatureKind::SheetUnfold { unfolded: true },
        ] {
            let mut cmd = PendingFeatureCmd::start(PendingFeatureType::SheetMetal, None, &[], &[]);
            cmd.name = "UngueltigesFolgeblech".into();
            cmd.kind = invalid_kind;
            cmd.mark_dirty();
            let _ = cmd.update_preview_if_needed(
                &solid_ctrl.doc,
                &solid_ctrl.resolved_planes,
                solid_ctrl.solid.as_ref(),
                Some(&solid_ctrl.mesh),
            );
            assert!(cmd.preview_error.is_some());
            assert!(cmd.current_preview_mesh_if_fresh().is_none());
            assert!(cmd.commit(&mut solid_ctrl).is_err());
            assert_eq!(solid_ctrl.doc.features.len(), solid_feat_count);
        }

        // 3. Valid SheetBaseFlange -> SheetEdgeFlange (valid OK, duplicate edge fails closed!) -> SheetUnfold (OK)
        let mut sm_ctrl = DocumentController::new(PartDocument::empty("SheetMetalChain"));
        let mut base_cmd = PendingFeatureCmd::start(PendingFeatureType::SheetMetal, None, &[], &[]);
        base_cmd.name = "Basisflansch".into();
        base_cmd.kind = FeatureKind::SheetBaseFlange {
            base_width_mm: 100.0,
            base_depth_mm: 60.0,
            params: SheetMetalParams::default(),
        };
        base_cmd.mark_dirty();
        let _ =
            base_cmd.update_preview_if_needed(&sm_ctrl.doc, &sm_ctrl.resolved_planes, None, None);
        assert!(
            base_cmd.preview_error.is_none(),
            "Valid SheetBaseFlange preview_error: {:?}",
            base_cmd.preview_error
        );
        assert!(base_cmd.current_preview_mesh_if_fresh().is_some());
        let _ = base_cmd
            .commit(&mut sm_ctrl)
            .expect("valid SheetBaseFlange commit");

        let mut fl1_cmd = PendingFeatureCmd::start(PendingFeatureType::SheetMetal, None, &[], &[]);
        fl1_cmd.name = "LaschePosX".into();
        fl1_cmd.kind = FeatureKind::SheetEdgeFlange {
            flange: EdgeFlangeSpec {
                edge: FlangeEdge::PosX,
                length_mm: 25.0,
                angle_deg: 90.0,
                direction: BendDirection::Up,
                bend_radius_mm: None,
                relief_width_mm: None,
                relief_depth_mm: None,
            },
        };
        fl1_cmd.mark_dirty();
        let _ = fl1_cmd.update_preview_if_needed(
            &sm_ctrl.doc,
            &sm_ctrl.resolved_planes,
            sm_ctrl.solid.as_ref(),
            Some(&sm_ctrl.mesh),
        );
        assert!(
            fl1_cmd.preview_error.is_none(),
            "Valid SheetEdgeFlange preview_error: {:?}",
            fl1_cmd.preview_error
        );
        assert!(fl1_cmd.current_preview_mesh_if_fresh().is_some());
        let _ = fl1_cmd
            .commit(&mut sm_ctrl)
            .expect("valid SheetEdgeFlange commit");

        // Duplicate PosX edge flange must fail rebuild -> preview_error Some, preview_mesh None, commit Err!
        let mut dup_cmd = PendingFeatureCmd::start(PendingFeatureType::SheetMetal, None, &[], &[]);
        dup_cmd.name = "DoppelteLaschePosX".into();
        dup_cmd.kind = FeatureKind::SheetEdgeFlange {
            flange: EdgeFlangeSpec {
                edge: FlangeEdge::PosX,
                length_mm: 25.0,
                angle_deg: 90.0,
                direction: BendDirection::Up,
                bend_radius_mm: None,
                relief_width_mm: None,
                relief_depth_mm: None,
            },
        };
        dup_cmd.mark_dirty();
        let _ = dup_cmd.update_preview_if_needed(
            &sm_ctrl.doc,
            &sm_ctrl.resolved_planes,
            sm_ctrl.solid.as_ref(),
            Some(&sm_ctrl.mesh),
        );
        assert!(
            dup_cmd.preview_error.is_some(),
            "Duplicate PosX SheetEdgeFlange must emit preview_error"
        );
        assert!(
            dup_cmd.current_preview_mesh_if_fresh().is_none(),
            "Duplicate PosX SheetEdgeFlange must clear preview_mesh (never keep old solid as valid!)"
        );
        assert!(dup_cmd.commit(&mut sm_ctrl).is_err());

        // Valid SheetUnfold on existing SheetBaseFlange + SheetEdgeFlange must succeed!
        let mut uf_cmd = PendingFeatureCmd::start(PendingFeatureType::SheetMetal, None, &[], &[]);
        uf_cmd.name = "Abwicklung".into();
        uf_cmd.kind = FeatureKind::SheetUnfold { unfolded: true };
        uf_cmd.mark_dirty();
        let _ = uf_cmd.update_preview_if_needed(
            &sm_ctrl.doc,
            &sm_ctrl.resolved_planes,
            sm_ctrl.solid.as_ref(),
            Some(&sm_ctrl.mesh),
        );
        assert!(
            uf_cmd.preview_error.is_none(),
            "Valid SheetUnfold preview_error: {:?}",
            uf_cmd.preview_error
        );
        assert!(uf_cmd.current_preview_mesh_if_fresh().is_some());
        let _ = uf_cmd
            .commit(&mut sm_ctrl)
            .expect("valid SheetUnfold commit");
    }
}
