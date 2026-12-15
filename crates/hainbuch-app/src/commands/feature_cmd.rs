//! Interactive PropertyManager Feature Command with Live 3D Ghost Preview & Atomic OK/Cancel.
//! Eliminates silent hardcoded default creation: every 3D modeling feature opens in the
//! PropertyManager first, renders a live translucent preview, and only commits 1 Undo step on OK.

use hainbuch_core::threads::{
    cylinder_face_axial_interval, match_external_nominal_diameter, match_internal_core_diameter,
};
use hainbuch_core::{
    BasePlane, BooleanOp, FaceSignature, FeatureId, FeatureKind, KnurlPattern, PartDocument,
    PlaneRef, RebuildCache, RefPlaneDef, ResolvedRefPlane,
};
use hainbuch_kernel::{BrepSolid, PlaneFrame, RenderMesh};
use std::sync::Arc;
use std::time::{Duration, Instant};

const PREVIEW_DEBOUNCE: Duration = Duration::from_millis(60);

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PendingFeatureType {
    ExtrudeBoss,
    ExtrudeCut,
    RevolveBoss,
    RevolveCut,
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
    RefPlane,
    RefAxis,
    RefPoint,
}

impl PendingFeatureType {
    pub fn title_de(self) -> &'static str {
        match self {
            PendingFeatureType::ExtrudeBoss => "LINEAR AUSTRAGEN (BOSS)",
            PendingFeatureType::ExtrudeCut => "LINEAR AUSGESCHNITTEN (CUT)",
            PendingFeatureType::RevolveBoss => "ROTATION (REVOLVE)",
            PendingFeatureType::RevolveCut => "ROTATIONSSCHNITT (REVOLVE CUT)",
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
            PendingFeatureType::RefPlane => "REFERENZEBENE",
            PendingFeatureType::RefAxis => "REFERENZACHSE",
            PendingFeatureType::RefPoint => "REFERENZPUNKT",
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
        )
    }
}

pub struct PendingFeatureCmd {
    pub cmd_type: PendingFeatureType,
    pub name: String,
    pub kind: FeatureKind,
    pub preview_enabled: bool,
    pub preview_dirty: bool,
    pub preview_mesh: Option<Arc<RenderMesh>>,
    pub preview_plane_frame: Option<PlaneFrame>,
    pub preview_revision: u64,
    pub preview_error: Option<String>,
    dirty_since: Option<Instant>,
    has_initial_preview: bool,
    rebuild_cache: RebuildCache,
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

    pub fn start_with_mesh(
        cmd_type: PendingFeatureType,
        sketch_id: Option<FeatureId>,
        selected_edges: &[u32],
        selected_faces: &[u32],
        mesh: Option<&RenderMesh>,
    ) -> Self {
        let sk_id = sketch_id.unwrap_or(1);
        let (name, kind) = match cmd_type {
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
            PendingFeatureType::SweepProfile => (
                "Profil-Sweep".into(),
                FeatureKind::SweepProfile {
                    sketch_id: sk_id,
                    spine_points: vec![[0.0, 0.0, 0.0], [0.0, 35.0, 0.0], [25.0, 65.0, 0.0]],
                    cut: false,
                },
            ),
            PendingFeatureType::HoleWizard => (
                "ISO-Bohrung M10".into(),
                FeatureKind::HoleWizard {
                    plane: PlaneRef::new(BasePlane::Top, 0.0),
                    x_mm: 0.0,
                    y_mm: 0.0,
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
            ),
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
                    if let Some(f) = selected_faces
                        .iter()
                        .rev()
                        .find_map(|&fid| m.faces.iter().find(|fi| fi.id == fid && fi.is_cylindrical))
                    {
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
                    if let Some(f) = selected_faces
                        .iter()
                        .rev()
                        .find_map(|&fid| m.faces.iter().find(|fi| fi.id == fid && fi.is_cylindrical))
                    {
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
                    if let Some(f) = selected_faces
                        .iter()
                        .rev()
                        .find_map(|&fid| m.faces.iter().find(|fi| fi.id == fid && fi.is_cylindrical))
                    {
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
        };

        Self {
            cmd_type,
            name,
            kind,
            preview_enabled: true,
            preview_dirty: true,
            preview_mesh: None,
            preview_plane_frame: None,
            preview_revision: 500_000,
            preview_error: None,
            dirty_since: None,
            has_initial_preview: false,
            rebuild_cache: RebuildCache::default(),
        }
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
            preview_revision: 500_000,
            preview_error: None,
            dirty_since: None,
            has_initial_preview: false,
            rebuild_cache: RebuildCache::default(),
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
        if self.cmd_type.is_subtractive() {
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
                        if let Some(fm) = mesh.faces.iter().find(|f| f.id == fid && f.is_cylindrical)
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
                        if let Some(fm) = mesh.faces.iter().find(|f| f.id == fid && f.is_cylindrical)
                        {
                            *face_id = fid;
                            *face_signature = Some(FaceSignature::from(fm));
                            *is_internal = fm.is_internal;
                            let dia = fm.radius_mm * 2.0;
                            if let Some((_, _, t_min, t_max)) = cylinder_face_axial_interval(fm, mesh) {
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
                        if let Some(fm) = mesh.faces.iter().find(|f| f.id == fid && f.is_cylindrical)
                        {
                            *face_id = fid;
                            *face_signature = Some(FaceSignature::from(fm));
                            if let Some((_, _, t_min, t_max)) = cylinder_face_axial_interval(fm, mesh) {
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
                        if let Some(fm) = mesh.faces.iter().find(|f| f.id == fid && f.is_cylindrical)
                        {
                            *face_id = fid;
                            *face_signature = Some(FaceSignature::from(fm));
                            *is_internal = fm.is_internal;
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

        self.preview_plane_frame = None;
        let mut scratch = doc.clone();
        scratch.rollback_count = None;
        let fid = scratch.push_feature(self.name.clone(), self.kind.clone());
        let out = scratch.rebuild_incremental(&mut self.rebuild_cache, 0.28);
        if let Some(diag) = out.diagnostics.iter().find(|d| d.feature_id == fid) {
            self.preview_error = Some(diag.message.clone());
            self.preview_mesh = None;
        } else if !out.mesh.positions.is_empty() {
            self.preview_mesh = Some(Arc::new(out.mesh));
            self.preview_revision = self.preview_revision.wrapping_add(1);
        } else {
            self.preview_mesh = None;
        }
        false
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
        assert_eq!(doc.features.len(), orig_len, "preview must never mutate real document");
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
}
