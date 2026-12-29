use crate::MaterialKind;
use hainbuch_kernel::{BrepSolid, MassProperties, MeshProvenanceTrust, RenderMesh};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, HashMap, HashSet, VecDeque};
use std::fmt::Write as _;
use std::io::Read;
use std::path::{Path, PathBuf};
use std::process::{Command, Output, Stdio};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};

static GMSH_COUNTER: AtomicU64 = AtomicU64::new(1);
const DEFAULT_GMSH_TIMEOUT_SECS: u64 = 120;
const MAX_GMSH_PIPE_BYTES: u64 = 4 * 1024 * 1024;

/// Minimum supported FEM mesh grid resolution for strict CLI/MCP/Batch/Desktop validation.
pub const FEM_GRID_RESOLUTION_MIN: usize = 4;

/// Maximum supported FEM mesh grid resolution for strict CLI/MCP/Batch/Desktop validation.
pub const FEM_GRID_RESOLUTION_MAX: usize = 24;

/// Documented default grid resolution when omitted by CLI/MCP/Batch callers.
pub const FEM_CLI_DEFAULT_GRID_RESOLUTION: usize = 4;

/// Minimum supported modal eigenmode count.
pub const MODAL_NUM_MODES_MIN: usize = 1;

/// Maximum supported modal eigenmode count.
pub const MODAL_NUM_MODES_MAX: usize = 6;

/// Documented default modal eigenmode count when omitted.
pub const MODAL_NUM_MODES_DEFAULT: usize = 4;

/// Engineering screening threshold for infinitesimal linear-elastic small-deformation theory:
/// `max_displacement_mm / characteristic_length_mm > 0.05` (`5%`) flags geometric nonlinearity
/// where small-strain linear FEM is physically invalid (nonlinear `nlgeom` required).
/// Note: this is a documented engineering screening criterion, NOT a universal physical law
/// (thin shells/membranes can enter geometric nonlinearity below 5%).
pub const LINEAR_SMALL_DEFORMATION_RATIO_LIMIT: f64 = 0.05;

pub use crate::rotordynamics::{validate_campbell_rpm_inputs, ValidatedCampbellRpmInputs};

/// Strictly validates an explicitly supplied FEM `grid_resolution` without silent clamping.
pub fn validate_fem_grid_resolution(res: usize) -> Result<usize, String> {
    if (FEM_GRID_RESOLUTION_MIN..=FEM_GRID_RESOLUTION_MAX).contains(&res) {
        Ok(res)
    } else {
        Err(format!(
            "Invalid FEM grid_resolution={res}: must be in [{FEM_GRID_RESOLUTION_MIN}, {FEM_GRID_RESOLUTION_MAX}] (silent clamping is prohibited)."
        ))
    }
}

/// Validates an optional FEM `grid_resolution`: omitted (`None`) uses the documented default (`4`),
/// while any explicitly supplied out-of-range value fails closed.
pub fn validate_opt_fem_grid_resolution(raw: Option<usize>) -> Result<usize, String> {
    match raw {
        None => Ok(FEM_CLI_DEFAULT_GRID_RESOLUTION),
        Some(res) => validate_fem_grid_resolution(res),
    }
}

/// Strictly validates an explicitly supplied modal `num_modes` without silent clamping.
pub fn validate_modal_num_modes(n: usize) -> Result<usize, String> {
    if (MODAL_NUM_MODES_MIN..=MODAL_NUM_MODES_MAX).contains(&n) {
        Ok(n)
    } else {
        Err(format!(
            "Invalid modal num_modes={n}: must be in [{MODAL_NUM_MODES_MIN}, {MODAL_NUM_MODES_MAX}] (silent clamping is prohibited)."
        ))
    }
}

/// Validates an optional modal `num_modes`: omitted (`None`) uses the documented default (`4`),
/// while any explicitly supplied out-of-range value fails closed.
pub fn validate_opt_modal_num_modes(raw: Option<usize>) -> Result<usize, String> {
    match raw {
        None => Ok(MODAL_NUM_MODES_DEFAULT),
        Some(n) => validate_modal_num_modes(n),
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum BoundarySide {
    #[serde(alias = "bottom", alias = "bottom_y", alias = "Bottom")]
    BottomY,
    #[serde(alias = "top", alias = "top_y", alias = "Top")]
    TopY,
    #[serde(alias = "left", alias = "left_x", alias = "Left")]
    LeftX,
    #[serde(alias = "right", alias = "right_x", alias = "Right")]
    RightX,
    #[serde(alias = "back", alias = "back_z", alias = "Back")]
    BackZ,
    #[serde(alias = "front", alias = "front_z", alias = "Front")]
    FrontZ,
}

impl BoundarySide {
    /// Strictly parses a boundary-side identifier without silent fallback.
    /// Rejects empty strings, typos (`"botom"`, `"tp"`), and unknown tokens with an exact error.
    pub fn parse_strict(raw: &str) -> Result<Self, String> {
        let trimmed = raw.trim();
        if trimmed.is_empty() {
            return Err(
                "Invalid BoundarySide '': empty value (expected bottom|bottom_y|-y, top|top_y|+y, left|left_x|-x, right|right_x|+x, back|back_z|-z, front|front_z|+z)."
                    .into(),
            );
        }
        match trimmed.to_ascii_lowercase().as_str() {
            "bottom" | "bottom_y" | "bottomy" | "-y" | "y_min" | "ymin" => Ok(Self::BottomY),
            "top" | "top_y" | "topy" | "+y" | "y_max" | "ymax" => Ok(Self::TopY),
            "left" | "left_x" | "leftx" | "-x" | "x_min" | "xmin" => Ok(Self::LeftX),
            "right" | "right_x" | "rightx" | "+x" | "x_max" | "xmax" => Ok(Self::RightX),
            "back" | "back_z" | "backz" | "-z" | "z_min" | "zmin" => Ok(Self::BackZ),
            "front" | "front_z" | "frontz" | "+z" | "z_max" | "zmax" => Ok(Self::FrontZ),
            _ => Err(format!(
                "Invalid BoundarySide '{raw}': expected one of bottom|bottom_y|-y, top|top_y|+y, left|left_x|-x, right|right_x|+x, back|back_z|-z, front|front_z|+z."
            )),
        }
    }

    /// Parses an optional boundary side: omitted (`None`) uses `default`, while any explicitly
    /// supplied invalid string fails closed via [`Self::parse_strict`].
    pub fn parse_optional_strict(raw: Option<&str>, default: Self) -> Result<Self, String> {
        match raw {
            None => Ok(default),
            Some(s) => Self::parse_strict(s),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum FemMesherKind {
    /// Prefers conformal 3D tetrahedral meshing via Gmsh when available; falls back to Voxel Hex8 with warning.
    #[default]
    AutoConformalTet4,
    /// Requires conformal 3D linear tetrahedral meshing via Gmsh (fails safely if Gmsh is unavailable).
    ConformalTet4Gmsh,
    /// Requires conformal 3D quadratic 10-node tetrahedral meshing via Gmsh (`-order 2`, eliminates shear locking).
    ConformalTet10Gmsh,
    /// Built-in axis-aligned Hex8 voxel discretization (fast approximation).
    VoxelHex8,
}

impl FemMesherKind {
    /// Strictly parses a mesher identifier without silent fallback.
    pub fn parse_strict(raw: &str) -> Result<Self, String> {
        let trimmed = raw.trim();
        if trimmed.is_empty() {
            return Err(
                "Invalid FemMesherKind '': expected auto|tet4|conformal_tet4|tet10|conformal_tet10|hex8|voxel."
                    .into(),
            );
        }
        match trimmed.to_ascii_lowercase().as_str() {
            "auto" | "auto_conformal_tet4" => Ok(Self::AutoConformalTet4),
            "tet4" | "gmsh" | "conformal" | "conformal_tet4" => Ok(Self::ConformalTet4Gmsh),
            "tet10" | "quadratic" | "conformal_tet10" => Ok(Self::ConformalTet10Gmsh),
            "hex8" | "voxel" | "voxel_hex8" => Ok(Self::VoxelHex8),
            _ => Err(format!(
                "Invalid FemMesherKind '{raw}': expected one of auto, tet4/conformal_tet4, tet10/conformal_tet10, hex8/voxel."
            )),
        }
    }

    /// Parses an optional mesher identifier: omitted (`None`) uses `default`, while any explicitly
    /// supplied invalid token fails closed.
    pub fn parse_optional_strict(raw: Option<&str>, default: Self) -> Result<Self, String> {
        match raw {
            None => Ok(default),
            Some(s) => Self::parse_strict(s),
        }
    }

    pub fn label(self) -> &'static str {
        match self {
            FemMesherKind::AutoConformalTet4 => "Auto (Konformes Tet4 via Gmsh / Fallback Hex8)",
            FemMesherKind::ConformalTet4Gmsh => "Konformes Tetraedernetz (Tet4 via Gmsh)",
            FemMesherKind::ConformalTet10Gmsh => "Konformes Quadratisches Netz (Tet10 via Gmsh)",
            FemMesherKind::VoxelHex8 => "Voxel-Hexaeder (Hex8 Schnell-Naeherung)",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum FemStatus {
    Valid,
    InvalidZeroForce,
    InvalidEmptyMesh,
    InvalidNoFixedNodes,
    InvalidInsufficientSupports,
    InvalidNoLoadNodes,
    InvalidBoundaryReference,
    NotConverged,
    MeshingFailed,
    Cancelled,
    /// Post-mesh actual DOF count or estimated sparse-matrix/LDLT memory exceeded the active budget.
    ResourceBudgetExceeded,
}

fn default_surface_kind_other() -> hainbuch_kernel::SurfaceKind {
    hainbuch_kernel::SurfaceKind::Other
}

/// Persistent topological boundary reference that survives parametric geometry edits.
/// Resolves via OCCT `BRepTools_History` [`crate::tnp::TnpFaceKey`] FIRST (honoring
/// `resolution_policy` and verifying `expected_surface`), falling back to geometric
/// [`crate::FaceSignature`] ONLY when no TNP registry exists (e.g. imported STEP).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct BoundaryReference {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub topology_key: Option<crate::tnp::TnpFaceKey>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub face_signature: Option<crate::FaceSignature>,
    #[serde(default = "default_surface_kind_other")]
    pub expected_surface: hainbuch_kernel::SurfaceKind,
    #[serde(default)]
    pub resolution_policy: crate::tnp::TnpResolutionPolicy,
    #[serde(default)]
    pub label: String,
}

impl BoundaryReference {
    /// Captures a persistent TNP + geometric signature boundary reference for `face_id` on `mesh`.
    pub fn capture_from_mesh(
        face_id: u32,
        mesh: &RenderMesh,
        registry: Option<&crate::tnp::TnpRegistry>,
    ) -> Option<Self> {
        let fi = mesh.faces.iter().find(|f| f.id == face_id)?;
        let topology_key = registry.and_then(|r| r.face_id_to_key.get(&face_id).cloned());
        Some(Self {
            topology_key,
            face_signature: Some(crate::FaceSignature::from(fi)),
            expected_surface: fi.surface_type,
            resolution_policy: crate::tnp::TnpResolutionPolicy::ExactOne,
            label: format!("Face #{face_id} ({:?})", fi.surface_type),
        })
    }
}

/// Resolves persistent [`BoundaryReference`] lists in `config` against `mesh` and `registry`,
/// returning a cloned [`FemConfig`] with populated `fixed_face_ids` / `load_face_ids` or blocking
/// the simulation with an explicit diagnostic error if any reference is missing, ambiguously split,
/// or changed surface type.
pub fn resolve_fem_boundaries(
    config: &FemConfig,
    mesh: &RenderMesh,
    registry: Option<&crate::tnp::TnpRegistry>,
) -> Result<FemConfig, String> {
    if config.fixed_refs.is_empty() && config.load_refs.is_empty() {
        return Ok(config.clone());
    }
    let resolve_list = |refs: &[BoundaryReference], kind_lbl: &str| -> Result<Vec<u32>, String> {
        let mut out_ids: Vec<u32> = Vec::new();
        for (idx, bref) in refs.iter().enumerate() {
            let lbl = if bref.label.is_empty() {
                format!("{kind_lbl}[{idx}]")
            } else {
                bref.label.clone()
            };
            let resolved: Vec<u32> = if let (Some(reg), Some(key)) = (registry, &bref.topology_key)
            {
                match reg.resolve_face_with_policy(key, bref.resolution_policy) {
                    crate::tnp::TnpResolutionOutcome::Resolved(ids) => ids,
                    crate::tnp::TnpResolutionOutcome::AmbiguousSplit(ids) => {
                        return Err(format!(
                            "FEM-{kind_lbl} '{lbl}' mehrdeutig aufgespalten ({:?}) nach Geometrieaenderung — bitte Flaeche neu waehlen (TNP AmbiguousSplit).",
                            ids
                        ));
                    }
                    crate::tnp::TnpResolutionOutcome::Missing => {
                        return Err(format!(
                            "FEM-{kind_lbl} '{lbl}' nach Geometrieaenderung nicht mehr vorhanden (TNP Missing)."
                        ));
                    }
                }
            } else if let Some(sig) = &bref.face_signature {
                let r = crate::naming::resolve_faces(mesh, &[], std::slice::from_ref(sig));
                if !r.ambiguous.is_empty()
                    && matches!(
                        bref.resolution_policy,
                        crate::tnp::TnpResolutionPolicy::ExactOne
                            | crate::tnp::TnpResolutionPolicy::RequireUserSelection
                    )
                {
                    return Err(format!(
                        "FEM-{kind_lbl} '{lbl}' per Geometriesignatur mehrdeutig — bitte Flaeche neu waehlen."
                    ));
                }
                if !r.missing.is_empty() || r.ids.is_empty() {
                    return Err(format!(
                        "FEM-{kind_lbl} '{lbl}' per Geometriesignatur nicht mehr gefunden."
                    ));
                }
                r.ids
            } else {
                return Err(format!(
                    "FEM-{kind_lbl} '{lbl}' enthaelt weder TnpFaceKey noch FaceSignature."
                ));
            };

            for fid in resolved {
                let Some(fi) = mesh.faces.iter().find(|f| f.id == fid) else {
                    return Err(format!(
                        "FEM-{kind_lbl} '{lbl}' verwies auf nicht existierende Flaeche #{fid}."
                    ));
                };
                if bref.expected_surface != hainbuch_kernel::SurfaceKind::Other
                    && fi.surface_type != bref.expected_surface
                {
                    return Err(format!(
                        "FEM-{kind_lbl} '{lbl}' Flaechentyp geaendert (erwartet {:?}, gefunden {:?} auf #{fid}) — Simulation blockiert.",
                        bref.expected_surface, fi.surface_type
                    ));
                }
                if !out_ids.contains(&fid) {
                    out_ids.push(fid);
                }
            }
        }
        Ok(out_ids)
    };

    let mut out = config.clone();
    if !config.fixed_refs.is_empty() {
        out.fixed_face_ids = resolve_list(&config.fixed_refs, "Einspannung")?;
    }
    if !config.load_refs.is_empty() {
        out.load_face_ids = resolve_list(&config.load_refs, "Lastflaeche")?;
    }
    Ok(out)
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct FemConfig {
    #[serde(default = "default_fem_res")]
    pub grid_resolution: usize,
    #[serde(default = "default_fixed_side")]
    pub fixed_side: BoundarySide,
    #[serde(default = "default_load_side")]
    pub load_side: BoundarySide,
    /// Optional explicit B-Rep face IDs (1-based) for fixed Dirichlet supports; falls back to `fixed_side` when empty.
    #[serde(default)]
    pub fixed_face_ids: Vec<u32>,
    /// Optional explicit B-Rep face IDs (1-based) for surface traction loads; falls back to `load_side` when empty.
    #[serde(default)]
    pub load_face_ids: Vec<u32>,
    /// Persistent TNP-bound Dirichlet support references (survive parametric rebuilds & renumbering).
    #[serde(default)]
    pub fixed_refs: Vec<BoundaryReference>,
    /// Persistent TNP-bound surface load references (survive parametric rebuilds & renumbering).
    #[serde(default)]
    pub load_refs: Vec<BoundaryReference>,
    #[serde(default = "default_force")]
    pub force_n: [f64; 3],
    #[serde(default = "default_material")]
    pub material: MaterialKind,
    #[serde(default)]
    pub mesher: FemMesherKind,
}

fn default_fem_res() -> usize {
    12
}
fn default_fixed_side() -> BoundarySide {
    BoundarySide::BottomY
}
fn default_load_side() -> BoundarySide {
    BoundarySide::TopY
}
fn default_force() -> [f64; 3] {
    [0.0, -5000.0, 0.0]
}
fn default_material() -> MaterialKind {
    MaterialKind::AlloySteel42CrMo4
}

impl Default for FemConfig {
    fn default() -> Self {
        Self {
            grid_resolution: default_fem_res(),
            fixed_side: default_fixed_side(),
            load_side: default_load_side(),
            fixed_face_ids: Vec::new(),
            load_face_ids: Vec::new(),
            fixed_refs: Vec::new(),
            load_refs: Vec::new(),
            force_n: default_force(),
            material: default_material(),
            mesher: FemMesherKind::AutoConformalTet4,
        }
    }
}

/// Current cryptographic certificate schema version for [`FemIntegrityCertificate`].
///
/// - Schema `0`/`1` (legacy): hashed only scalar mass properties and vertex/index counts without
///   actual vertex coordinates, triangle indices, face/edge topology, material properties, TNP
///   registry, or pre-solve document revision binding -> rejected fail-closed.
/// - Schema `2` (superseded): bound `RenderMesh`, `MassProperties`, material, TNP, and BC config,
///   but did not bind the actual solved OCCT `BrepSolid`, discretized 3D volume mesh, or resolved
///   discrete fixed-DOF / load vectors -> rejected fail-closed by Schema v3.
/// - Schema `3`: binds EVERY Schema v2 datum PLUS deterministic OCCT B-Rep solid fingerprint
///   (`brep_solid_sha256`), actual discretized 3D volume mesh coordinates & connectivity
///   (`volume_mesh_sha256`), and actual resolved discrete fixed-DOF mask & assembled load vector
///   (`discrete_bc_sha256`), coupled pre-solve via immutable [`FemSolveSnapshot`].
pub const FEM_INTEGRITY_SCHEMA_VERSION: u32 = 3;

#[inline]
fn is_hex64(s: &str) -> bool {
    s.len() == 64 && s.bytes().all(|b| b.is_ascii_hexdigit())
}

#[inline]
fn push_f64_canonical(buf: &mut Vec<u8>, v: f64, label: &str) -> Result<(), String> {
    if !v.is_finite() {
        return Err(format!(
            "Nicht-endlicher f64-Wert in FEM-Fingerprint ({label})."
        ));
    }
    let norm = if v == 0.0 { 0.0_f64 } else { v };
    buf.extend_from_slice(&norm.to_bits().to_le_bytes());
    Ok(())
}

#[inline]
fn push_f32_canonical(buf: &mut Vec<u8>, v: f32, label: &str) -> Result<(), String> {
    if !v.is_finite() {
        return Err(format!(
            "Nicht-endlicher f32-Wert in FEM-Fingerprint ({label})."
        ));
    }
    let norm = if v == 0.0 { 0.0_f32 } else { v };
    buf.extend_from_slice(&norm.to_bits().to_le_bytes());
    Ok(())
}

#[inline]
fn push_len_prefixed_bytes(buf: &mut Vec<u8>, data: &[u8]) {
    buf.extend_from_slice(&(data.len() as u64).to_le_bytes());
    buf.extend_from_slice(data);
}

#[inline]
fn surface_kind_tag(kind: hainbuch_kernel::SurfaceKind) -> u8 {
    match kind {
        hainbuch_kernel::SurfaceKind::Plane => 1,
        hainbuch_kernel::SurfaceKind::Cylinder => 2,
        hainbuch_kernel::SurfaceKind::Cone => 3,
        hainbuch_kernel::SurfaceKind::Sphere => 4,
        hainbuch_kernel::SurfaceKind::Torus => 5,
        hainbuch_kernel::SurfaceKind::BSpline => 6,
        hainbuch_kernel::SurfaceKind::Other => 0,
    }
}

#[inline]
fn curve_kind_tag(kind: hainbuch_kernel::CurveKind) -> u8 {
    match kind {
        hainbuch_kernel::CurveKind::Line => 1,
        hainbuch_kernel::CurveKind::Circle => 2,
        hainbuch_kernel::CurveKind::Ellipse => 3,
        hainbuch_kernel::CurveKind::BSpline => 4,
        hainbuch_kernel::CurveKind::Other => 0,
    }
}

/// Computes a deterministic, versioned (v2) cryptographic SHA-256 fingerprint of the complete
/// B-Rep surface mesh, floating-origin `f64` vertex coordinates, triangle connectivity/winding,
/// vertex-to-face assignments, canonical B-Rep face & edge topology, and mass properties.
///
/// Fails closed (`Err`) if any coordinate, bounding box, area, or mass property is non-finite.
pub fn compute_fem_geometry_fingerprint_v2(
    mesh: &RenderMesh,
    mass_props: &MassProperties,
) -> Result<String, String> {
    let est_cap = 256
        + mesh.positions.len().saturating_mul(36)
        + mesh.indices.len().saturating_mul(4)
        + mesh.vert_face_ids.len().saturating_mul(4)
        + mesh.faces.len().saturating_mul(160)
        + mesh.edges.len().saturating_mul(120);
    let mut buf = Vec::with_capacity(est_cap.min(8 * 1024 * 1024));
    buf.extend_from_slice(b"hainbuch-fem-geometry-v2\0");

    // 1. Mass & B-Rep volume/surface invariants
    push_f64_canonical(&mut buf, mass_props.volume_mm3, "mass_props.volume_mm3")?;
    push_f64_canonical(
        &mut buf,
        mass_props.surface_area_mm2,
        "mass_props.surface_area_mm2",
    )?;
    for (k, &c) in mass_props.center_of_mass.iter().enumerate() {
        push_f64_canonical(&mut buf, c, &format!("mass_props.center_of_mass[{k}]"))?;
    }
    for (k, &c) in mass_props.bbox_min.iter().enumerate() {
        push_f64_canonical(&mut buf, c, &format!("mass_props.bbox_min[{k}]"))?;
    }
    for (k, &c) in mass_props.bbox_max.iter().enumerate() {
        push_f64_canonical(&mut buf, c, &format!("mass_props.bbox_max[{k}]"))?;
    }
    buf.extend_from_slice(&mass_props.num_faces.to_le_bytes());
    buf.extend_from_slice(&mass_props.num_edges.to_le_bytes());
    buf.extend_from_slice(&mass_props.num_solids.to_le_bytes());

    // 2. Floating-origin anchor + every vertex in exact f64 world space (and local f32 when present)
    for (k, &o) in mesh.origin_offset_mm.iter().enumerate() {
        push_f64_canonical(&mut buf, o, &format!("mesh.origin_offset_mm[{k}]"))?;
    }
    let has_local = mesh.has_floating_origin_local();
    buf.push(u8::from(has_local));
    buf.extend_from_slice(&(mesh.positions.len() as u64).to_le_bytes());
    for i in 0..mesh.positions.len() {
        let Some(wp) = mesh.world_position_f64(i) else {
            return Err(format!("Fehlende Vertex-Koordinate bei Index {i}."));
        };
        push_f64_canonical(&mut buf, wp[0], "mesh.world_position_f64.x")?;
        push_f64_canonical(&mut buf, wp[1], "mesh.world_position_f64.y")?;
        push_f64_canonical(&mut buf, wp[2], "mesh.world_position_f64.z")?;
        if has_local {
            let lp = mesh.local_positions[i];
            push_f32_canonical(&mut buf, lp[0], "mesh.local_positions.x")?;
            push_f32_canonical(&mut buf, lp[1], "mesh.local_positions.y")?;
            push_f32_canonical(&mut buf, lp[2], "mesh.local_positions.z")?;
        }
    }

    // 3. Full triangle connectivity & winding order
    buf.extend_from_slice(&(mesh.indices.len() as u64).to_le_bytes());
    for &idx in &mesh.indices {
        buf.extend_from_slice(&idx.to_le_bytes());
    }

    // 4. Vertex-to-face topological assignment
    buf.extend_from_slice(&(mesh.vert_face_ids.len() as u64).to_le_bytes());
    for &fid in &mesh.vert_face_ids {
        buf.extend_from_slice(&fid.to_le_bytes());
    }

    // 5. Canonical sorted B-Rep face topology (immune to input face vector ordering)
    let mut face_order: Vec<usize> = (0..mesh.faces.len()).collect();
    face_order.sort_unstable_by_key(|&i| mesh.faces[i].id);
    buf.extend_from_slice(&(face_order.len() as u64).to_le_bytes());
    for fi in face_order {
        let f = &mesh.faces[fi];
        buf.extend_from_slice(&f.id.to_le_bytes());
        buf.push(surface_kind_tag(f.surface_type));
        buf.push(u8::from(f.is_planar));
        buf.push(u8::from(f.is_cylindrical));
        buf.push(u8::from(f.is_internal));
        buf.push(u8::from(f.has_closed_circular_edge));
        buf.extend_from_slice(&f.adjacency_hash.to_le_bytes());
        push_f64_canonical(&mut buf, f.area_mm2, "face.area_mm2")?;
        push_f64_canonical(&mut buf, f.radius_mm, "face.radius_mm")?;
        push_f64_canonical(&mut buf, f.cyl_u_span_rad, "face.cyl_u_span_rad")?;
        push_f64_canonical(&mut buf, f.cyl_v_span_mm, "face.cyl_v_span_mm")?;
        let cw = f.centroid_world_f64();
        for c in cw {
            push_f64_canonical(&mut buf, c, "face.centroid_world_f64")?;
        }
        for n in f.normal {
            push_f32_canonical(&mut buf, n, "face.normal")?;
        }
        let ax = f.axis_origin_world_f64();
        for a in ax {
            push_f64_canonical(&mut buf, a, "face.axis_origin_world_f64")?;
        }
        let bmin = f.bbox_min_world_f64();
        let bmax = f.bbox_max_world_f64();
        for c in bmin {
            push_f64_canonical(&mut buf, c, "face.bbox_min_world_f64")?;
        }
        for c in bmax {
            push_f64_canonical(&mut buf, c, "face.bbox_max_world_f64")?;
        }
    }

    // 6. Canonical sorted B-Rep edge topology
    let mut edge_order: Vec<usize> = (0..mesh.edges.len()).collect();
    edge_order.sort_unstable_by_key(|&i| mesh.edges[i].id);
    buf.extend_from_slice(&(edge_order.len() as u64).to_le_bytes());
    for ei in edge_order {
        let e = &mesh.edges[ei];
        buf.extend_from_slice(&e.id.to_le_bytes());
        buf.push(curve_kind_tag(e.curve_type));
        buf.push(u8::from(e.is_circular));
        push_f64_canonical(&mut buf, e.length_mm, "edge.length_mm")?;
        push_f64_canonical(&mut buf, e.radius_mm, "edge.radius_mm")?;
        let mw = e.midpoint_world_f64();
        for c in mw {
            push_f64_canonical(&mut buf, c, "edge.midpoint_world_f64")?;
        }
        let mut adj_fids = e.face_ids.clone();
        adj_fids.sort_unstable();
        adj_fids.dedup();
        buf.extend_from_slice(&(adj_fids.len() as u64).to_le_bytes());
        for fid in adj_fids {
            buf.extend_from_slice(&fid.to_le_bytes());
        }
    }

    Ok(crate::drawing::sha256_hex(&buf))
}

/// Computes a deterministic v2 cryptographic SHA-256 fingerprint of a material identity and its
/// exact elastic, strength, density, and thermal constants.
pub fn compute_fem_material_fingerprint_v2(material: MaterialKind) -> Result<String, String> {
    let e_mpa = material.youngs_modulus_mpa();
    let nu = material.poissons_ratio();
    let sy_mpa = material.yield_strength_mpa();
    let rho = material.density_g_cm3();
    let alpha = material.thermal_expansion_per_k();
    let k_th = material.thermal_conductivity_w_mk();
    if !e_mpa.is_finite()
        || e_mpa <= 0.0
        || !nu.is_finite()
        || nu <= -1.0
        || nu >= 0.5
        || !sy_mpa.is_finite()
        || sy_mpa <= 0.0
        || !rho.is_finite()
        || rho <= 0.0
    {
        return Err(format!(
            "Ungueltige Werkstoffkennwerte fuer {:?} (E={e_mpa}, nu={nu}, Re={sy_mpa}, rho={rho}).",
            material
        ));
    }
    let mut buf = Vec::with_capacity(128);
    buf.extend_from_slice(b"hainbuch-fem-material-v2\0");
    let mat_json = serde_json::to_string(&material)
        .map_err(|e| format!("Werkstoff-Serialisierung fehlgeschlagen: {e}"))?;
    push_len_prefixed_bytes(&mut buf, mat_json.as_bytes());
    push_f64_canonical(&mut buf, e_mpa, "material.youngs_modulus_mpa")?;
    push_f64_canonical(&mut buf, nu, "material.poissons_ratio")?;
    push_f64_canonical(&mut buf, sy_mpa, "material.yield_strength_mpa")?;
    push_f64_canonical(&mut buf, rho, "material.density_g_cm3")?;
    push_f64_canonical(&mut buf, alpha, "material.thermal_expansion_per_k")?;
    push_f64_canonical(&mut buf, k_th, "material.thermal_conductivity_w_mk")?;
    Ok(crate::drawing::sha256_hex(&buf))
}

/// Computes a deterministic v2 cryptographic SHA-256 fingerprint of an optional [`crate::tnp::TnpRegistry`],
/// sorting all `HashMap` entries canonically so iteration order never perturbs the digest.
pub fn compute_fem_tnp_registry_fingerprint_v2(
    registry: Option<&crate::tnp::TnpRegistry>,
) -> Result<String, String> {
    let mut buf = Vec::with_capacity(256);
    buf.extend_from_slice(b"hainbuch-fem-tnp-v2\0");
    let Some(reg) = registry else {
        buf.push(0);
        return Ok(crate::drawing::sha256_hex(&buf));
    };
    buf.push(1);
    push_f64_canonical(
        &mut buf,
        reg.characteristic_length_mm,
        "tnp.characteristic_length_mm",
    )?;

    let mut face_entries: Vec<(u32, &crate::tnp::TnpFaceKey)> = reg
        .face_id_to_key
        .iter()
        .map(|(&fid, k)| (fid, k))
        .collect();
    face_entries.sort_unstable_by(|a, b| a.0.cmp(&b.0).then_with(|| a.1.cmp(b.1)));
    buf.extend_from_slice(&(face_entries.len() as u64).to_le_bytes());
    for (fid, key) in face_entries {
        buf.extend_from_slice(&fid.to_le_bytes());
        buf.extend_from_slice(&key.feature_id.to_le_bytes());
        buf.extend_from_slice(&(key.role as u8).to_le_bytes());
        buf.extend_from_slice(&key.local_index.to_le_bytes());
        buf.extend_from_slice(&key.split_index.to_le_bytes());
    }

    let mut edge_entries: Vec<(u32, &crate::tnp::TnpEdgeKey)> = reg
        .edge_id_to_key
        .iter()
        .map(|(&eid, k)| (eid, k))
        .collect();
    edge_entries.sort_unstable_by(|a, b| a.0.cmp(&b.0).then_with(|| a.1.cmp(b.1)));
    buf.extend_from_slice(&(edge_entries.len() as u64).to_le_bytes());
    for (eid, key) in edge_entries {
        buf.extend_from_slice(&eid.to_le_bytes());
        for fk in [&key.face_a, &key.face_b] {
            buf.extend_from_slice(&fk.feature_id.to_le_bytes());
            buf.extend_from_slice(&(fk.role as u8).to_le_bytes());
            buf.extend_from_slice(&fk.local_index.to_le_bytes());
            buf.extend_from_slice(&fk.split_index.to_le_bytes());
        }
        buf.extend_from_slice(&key.intersection_index.to_le_bytes());
    }

    let mut split_links: Vec<(&crate::tnp::TnpFaceKey, Vec<&crate::tnp::TnpFaceKey>)> = reg
        .split_ancestry
        .iter()
        .map(|link| {
            let mut ch: Vec<&crate::tnp::TnpFaceKey> = link.children.iter().collect();
            ch.sort_unstable();
            (&link.parent, ch)
        })
        .collect();
    split_links.sort_unstable_by(|a, b| a.0.cmp(b.0).then_with(|| a.1.cmp(&b.1)));
    buf.extend_from_slice(&(split_links.len() as u64).to_le_bytes());
    for (parent, children) in split_links {
        buf.extend_from_slice(&parent.feature_id.to_le_bytes());
        buf.extend_from_slice(&(parent.role as u8).to_le_bytes());
        buf.extend_from_slice(&parent.local_index.to_le_bytes());
        buf.extend_from_slice(&parent.split_index.to_le_bytes());
        buf.extend_from_slice(&(children.len() as u64).to_le_bytes());
        for c in children {
            buf.extend_from_slice(&c.feature_id.to_le_bytes());
            buf.extend_from_slice(&(c.role as u8).to_le_bytes());
            buf.extend_from_slice(&c.local_index.to_le_bytes());
            buf.extend_from_slice(&c.split_index.to_le_bytes());
        }
    }

    Ok(crate::drawing::sha256_hex(&buf))
}

/// Computes a deterministic v2 cryptographic SHA-256 fingerprint of FEM boundary conditions,
/// solver/mesher configuration, material, TNP references, effective resolved face IDs, and
/// active TNP registry state.
pub fn compute_fem_bc_provenance_fingerprint_v2(
    config: &FemConfig,
    mesh: &RenderMesh,
    registry: Option<&crate::tnp::TnpRegistry>,
) -> Result<String, String> {
    for (k, &f) in config.force_n.iter().enumerate() {
        if !f.is_finite() {
            return Err(format!(
                "Nicht-endlicher Kraftvektor in FEM-Konfiguration (force_n[{k}]={f})."
            ));
        }
    }
    let mat_hash = compute_fem_material_fingerprint_v2(config.material)?;
    let tnp_hash = compute_fem_tnp_registry_fingerprint_v2(registry)?;

    let mut fixed_ids = config.fixed_face_ids.clone();
    fixed_ids.sort_unstable();
    fixed_ids.dedup();
    let mut load_ids = config.load_face_ids.clone();
    load_ids.sort_unstable();
    load_ids.dedup();

    let resolved_state: Result<(Vec<u32>, Vec<u32>), String> =
        resolve_fem_boundaries(config, mesh, registry).map(|rc| {
            let mut rf = rc.fixed_face_ids;
            rf.sort_unstable();
            rf.dedup();
            let mut rl = rc.load_face_ids;
            rl.sort_unstable();
            rl.dedup();
            (rf, rl)
        });

    let norm_force = [
        if config.force_n[0] == 0.0 {
            0.0
        } else {
            config.force_n[0]
        },
        if config.force_n[1] == 0.0 {
            0.0
        } else {
            config.force_n[1]
        },
        if config.force_n[2] == 0.0 {
            0.0
        } else {
            config.force_n[2]
        },
    ];

    #[derive(Serialize)]
    struct CanonicalBcPayload<'a> {
        schema: &'static str,
        material: MaterialKind,
        material_sha256: &'a str,
        mesher: FemMesherKind,
        grid_resolution: usize,
        fixed_side: BoundarySide,
        load_side: BoundarySide,
        force_n: [f64; 3],
        fixed_face_ids: &'a [u32],
        load_face_ids: &'a [u32],
        fixed_refs: &'a [BoundaryReference],
        load_refs: &'a [BoundaryReference],
        tnp_registry_sha256: &'a str,
        resolved_ok: bool,
        resolved_fixed_face_ids: &'a [u32],
        resolved_load_face_ids: &'a [u32],
        resolved_err: Option<&'a str>,
    }

    let (resolved_ok, resolved_fixed, resolved_load, resolved_err) = match &resolved_state {
        Ok((rf, rl)) => (true, rf.as_slice(), rl.as_slice(), None),
        Err(msg) => (false, &[][..], &[][..], Some(msg.as_str())),
    };

    let payload = CanonicalBcPayload {
        schema: "hainbuch-fem-bc-v2",
        material: config.material,
        material_sha256: &mat_hash,
        mesher: config.mesher,
        grid_resolution: config.grid_resolution,
        fixed_side: config.fixed_side,
        load_side: config.load_side,
        force_n: norm_force,
        fixed_face_ids: &fixed_ids,
        load_face_ids: &load_ids,
        fixed_refs: &config.fixed_refs,
        load_refs: &config.load_refs,
        tnp_registry_sha256: &tnp_hash,
        resolved_ok,
        resolved_fixed_face_ids: resolved_fixed,
        resolved_load_face_ids: resolved_load,
        resolved_err,
    };

    let mut out = String::with_capacity(512);
    let canon = crate::cache::canonical_serde::to_canonical_value(&payload)
        .map_err(|e| format!("Kanonische BC-Serialisierung fehlgeschlagen: {e}"))?;
    crate::cache::write_canonical_json(&canon, &mut out);
    Ok(crate::drawing::sha256_hex(out.as_bytes()))
}

fn compute_brep_solid_fingerprint_v3_with_mp(
    solid: &BrepSolid,
    mp: &MassProperties,
) -> Result<String, String> {
    let brep_text = solid
        .brep_ascii()
        .map_err(|e| format!("OCCT B-Rep-Export fuer Solid-Fingerprint fehlgeschlagen: {e}"))?;
    if brep_text.trim().is_empty() {
        return Err(
            "OCCT B-Rep-Export ist leer — kein gueltiger Solid-Fingerprint moeglich.".into(),
        );
    }
    let mut buf = Vec::with_capacity(brep_text.len() + 192);
    buf.extend_from_slice(b"hainbuch-fem-brep-solid-v3\0");
    push_len_prefixed_bytes(&mut buf, brep_text.as_bytes());
    push_f64_canonical(&mut buf, mp.volume_mm3, "solid.mass_props.volume_mm3")?;
    push_f64_canonical(
        &mut buf,
        mp.surface_area_mm2,
        "solid.mass_props.surface_area_mm2",
    )?;
    for (k, &c) in mp.center_of_mass.iter().enumerate() {
        push_f64_canonical(
            &mut buf,
            c,
            &format!("solid.mass_props.center_of_mass[{k}]"),
        )?;
    }
    for (k, &c) in mp.bbox_min.iter().enumerate() {
        push_f64_canonical(&mut buf, c, &format!("solid.mass_props.bbox_min[{k}]"))?;
    }
    for (k, &c) in mp.bbox_max.iter().enumerate() {
        push_f64_canonical(&mut buf, c, &format!("solid.mass_props.bbox_max[{k}]"))?;
    }
    buf.extend_from_slice(&mp.num_faces.to_le_bytes());
    buf.extend_from_slice(&mp.num_edges.to_le_bytes());
    buf.extend_from_slice(&mp.num_solids.to_le_bytes());
    Ok(crate::drawing::sha256_hex(&buf))
}

/// Computes a deterministic Schema v3 cryptographic SHA-256 fingerprint of the actual OCCT
/// [`BrepSolid`] geometry and topology via canonical triangulation-stripped ASCII B-Rep export
/// (`BrepSolid::brep_ascii`) combined with exact OCCT mass/topological invariants.
///
/// Fails closed if serialization fails, the B-Rep payload is empty, or any mass invariant is
/// non-finite. Immune to display-mesh tessellation settings and identical across `deep_copy()`.
pub fn compute_brep_solid_fingerprint_v3(solid: &BrepSolid) -> Result<String, String> {
    let mp = solid.mass_properties();
    compute_brep_solid_fingerprint_v3_with_mp(solid, &mp)
}

/// Verifies pre-solve that the actual [`BrepSolid`] passed to the mesher/solver is physically and
/// topologically consistent with the companion [`MassProperties`]. Fails closed immediately when
/// a foreign solid is paired with mismatched metadata (even in unbound exploratory runs).
/// Returns the freshly evaluated OCCT [`MassProperties`] so callers avoid a second OCCT pass.
fn verify_solid_matches_mass_props(
    solid: &BrepSolid,
    mass_props: &MassProperties,
) -> Result<MassProperties, String> {
    let actual = solid.mass_properties();
    let all_finite = actual.volume_mm3.is_finite()
        && actual.surface_area_mm2.is_finite()
        && actual.center_of_mass.iter().all(|v| v.is_finite())
        && actual.bbox_min.iter().all(|v| v.is_finite())
        && actual.bbox_max.iter().all(|v| v.is_finite())
        && mass_props.volume_mm3.is_finite()
        && mass_props.surface_area_mm2.is_finite()
        && mass_props.center_of_mass.iter().all(|v| v.is_finite())
        && mass_props.bbox_min.iter().all(|v| v.is_finite())
        && mass_props.bbox_max.iter().all(|v| v.is_finite());
    if !all_finite {
        return Err(
            "Pre-Solve-Konsistenzfehler: Nicht-endliche Masseneigenschaften bei B-Rep-Solid oder MassProperties."
                .into(),
        );
    }
    if actual.num_faces != mass_props.num_faces
        || actual.num_edges != mass_props.num_edges
        || actual.num_solids != mass_props.num_solids
    {
        return Err(format!(
            "Pre-Solve-Konsistenzfehler: Uebergebener BrepSolid ({} Faces/{} Edges/{} Solids) stimmt nicht mit MassProperties ({} Faces/{} Edges/{} Solids) ueberein.",
            actual.num_faces,
            actual.num_edges,
            actual.num_solids,
            mass_props.num_faces,
            mass_props.num_edges,
            mass_props.num_solids
        ));
    }
    let vol_scale = actual
        .volume_mm3
        .abs()
        .max(mass_props.volume_mm3.abs())
        .max(1e-6);
    let vol_rel = (actual.volume_mm3 - mass_props.volume_mm3).abs() / vol_scale;
    if vol_rel > 1e-4 {
        return Err(format!(
            "Pre-Solve-Konsistenzfehler: BrepSolid-Volumen ({:.3} mm^3) weicht von MassProperties ({:.3} mm^3) ab.",
            actual.volume_mm3, mass_props.volume_mm3
        ));
    }
    let area_scale = actual
        .surface_area_mm2
        .abs()
        .max(mass_props.surface_area_mm2.abs())
        .max(1e-6);
    let area_rel = (actual.surface_area_mm2 - mass_props.surface_area_mm2).abs() / area_scale;
    if area_rel > 1e-4 {
        return Err(format!(
            "Pre-Solve-Konsistenzfehler: BrepSolid-Oberflaeche ({:.3} mm^2) weicht von MassProperties ({:.3} mm^2) ab.",
            actual.surface_area_mm2, mass_props.surface_area_mm2
        ));
    }
    let diag = ((actual.bbox_max[0] - actual.bbox_min[0]).powi(2)
        + (actual.bbox_max[1] - actual.bbox_min[1]).powi(2)
        + (actual.bbox_max[2] - actual.bbox_min[2]).powi(2))
    .sqrt()
    .max(1.0);
    let coord_tol = 1e-3 * diag;
    for k in 0..3 {
        if (actual.center_of_mass[k] - mass_props.center_of_mass[k]).abs() > coord_tol
            || (actual.bbox_min[k] - mass_props.bbox_min[k]).abs() > coord_tol
            || (actual.bbox_max[k] - mass_props.bbox_max[k]).abs() > coord_tol
        {
            return Err(format!(
                "Pre-Solve-Konsistenzfehler: BrepSolid-Schwerpunkt/BoundingBox (Achse {k}) stimmt nicht mit MassProperties ueberein."
            ));
        }
    }
    Ok(actual)
}

/// Verifies pre-solve that BOTH `mass_props` AND `mesh: &RenderMesh` geometrically and
/// topologically correspond to the actual OCCT [`BrepSolid`] with ZERO face cap and ZERO skip.
///
/// Primary path: verifies an unforgeable kernel-minted authoritative tessellation provenance
/// binding `(canonical_brep_sha256, complete_mesh_geometry_sha256)` covering EVERY vertex in `f64`,
/// EVERY normal, EVERY `vert_face_ids`, EVERY triangle index, and EVERY `FaceInfo`.
///
/// Fallback path (external, legacy, deserialized, or mutated meshes without a valid provenance
/// binding): runs 100% exhaustive, ZERO-cap, ZERO-skip C++ OCCT B-Rep verification over ALL faces
/// (`1..=num_faces`), ALL vertices, ALL triangles, ALL 3 `vert_face_ids` per triangle, and per-face
/// triangle area coverage.
fn verify_solid_matches_mesh_and_mass_props_with_trust(
    solid: &BrepSolid,
    mesh: &RenderMesh,
    mass_props: &MassProperties,
    explicit_provenance: Option<&hainbuch_kernel::TessellationProvenance>,
) -> Result<(MassProperties, MeshProvenanceTrust), String> {
    let actual = verify_solid_matches_mass_props(solid, mass_props)?;
    let trust = solid
        .verify_mesh_provenance_trust(mesh, explicit_provenance)
        .map_err(|e| e.to_string())?;
    Ok((actual, trust))
}

fn verify_solid_matches_mesh_and_mass_props(
    solid: &BrepSolid,
    mesh: &RenderMesh,
    mass_props: &MassProperties,
) -> Result<MassProperties, String> {
    verify_solid_matches_mesh_and_mass_props_with_trust(solid, mesh, mass_props, None)
        .map(|(actual, _)| actual)
}

/// Runs 100% exhaustive, ZERO-cap, ZERO-skip verification of `(solid, mesh, mass_props)` directly
/// against OCCT analytical B-Rep faces WITHOUT using the authoritative provenance fast-path.
pub fn verify_solid_mesh_exhaustive(
    solid: &BrepSolid,
    mesh: &RenderMesh,
    mass_props: &MassProperties,
) -> Result<hainbuch_kernel::MeshBrepVerificationReport, String> {
    let actual = verify_solid_matches_mass_props(solid, mass_props)?;
    solid.verify_mesh_exhaustive(mesh, &actual)
}

/// Computes a deterministic Schema v3 SHA-256 fingerprint of the actual discretized 3D volume
/// mesh (element kind tag, exact `f64` node coordinates, and exact element connectivity indices)
/// right before stiffness assembly and linear solve.
pub fn compute_volume_mesh_fingerprint_v3<const N: usize>(
    elem_tag: &str,
    node_coords: &[[f64; 3]],
    elements: &[[usize; N]],
) -> Result<String, String> {
    let est_cap = 64
        + elem_tag.len()
        + node_coords.len().saturating_mul(24)
        + elements.len().saturating_mul(N * 8);
    let mut buf = Vec::with_capacity(est_cap.min(16 * 1024 * 1024));
    buf.extend_from_slice(b"hainbuch-fem-volume-mesh-v3\0");
    push_len_prefixed_bytes(&mut buf, elem_tag.as_bytes());
    buf.extend_from_slice(&(N as u64).to_le_bytes());
    buf.extend_from_slice(&(node_coords.len() as u64).to_le_bytes());
    for p in node_coords {
        push_f64_canonical(&mut buf, p[0], "volume_mesh.node.x")?;
        push_f64_canonical(&mut buf, p[1], "volume_mesh.node.y")?;
        push_f64_canonical(&mut buf, p[2], "volume_mesh.node.z")?;
    }
    buf.extend_from_slice(&(elements.len() as u64).to_le_bytes());
    for el in elements {
        for &nid in el {
            buf.extend_from_slice(&(nid as u64).to_le_bytes());
        }
    }
    Ok(crate::drawing::sha256_hex(&buf))
}

/// Computes a deterministic Schema v3 SHA-256 fingerprint of the actual resolved discrete
/// boundary conditions right before stiffness assembly/solve: the complete `fixed_dof` Dirichlet
/// mask and the complete assembled nodal load vector `rhs` in Newtons.
pub fn compute_discrete_bc_fingerprint_v3(
    fixed_dof: &[bool],
    rhs: &[f64],
) -> Result<String, String> {
    if fixed_dof.len() != rhs.len() {
        return Err(format!(
            "Inkonsistente diskrete BC-Laenge: fixed_dof={} vs rhs={}.",
            fixed_dof.len(),
            rhs.len()
        ));
    }
    let mut buf = Vec::with_capacity((64 + fixed_dof.len() * 9).min(16 * 1024 * 1024));
    buf.extend_from_slice(b"hainbuch-fem-discrete-bc-v3\0");
    buf.extend_from_slice(&(fixed_dof.len() as u64).to_le_bytes());
    for &is_fix in fixed_dof {
        buf.push(u8::from(is_fix));
    }
    for &f in rhs {
        push_f64_canonical(&mut buf, f, "discrete_bc.rhs")?;
    }
    Ok(crate::drawing::sha256_hex(&buf))
}

/// Immutable pre-solve cryptographic model binding snapshot captured directly from an authoritative
/// [`crate::document::PartDocument`] and [`crate::eval::RebuildOutput`] BEFORE running FEM.
///
/// All fields are module-private and `Deserialize` is intentionally NOT derived so external code
/// cannot construct, mutate, or forge a binding context with an arbitrary `model_hash` or
/// `brep_solid_sha256`. Use [`capture_fem_model_binding`] or [`FemSolveSnapshot::capture`].
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct FemModelBindingContext {
    part_name: String,
    /// Authoritative document/model revision hash matching [`crate::evidence::EngineeringEvidenceGraph::model_hash`].
    model_hash: String,
    /// Deterministic v3 canonical OCCT B-Rep solid SHA-256.
    brep_solid_sha256: String,
    /// Deterministic v2 full mesh coordinates/indices/topology SHA-256.
    geometry_sha256: String,
    /// Deterministic v2 material specification SHA-256.
    material_sha256: String,
    /// Deterministic v2 TNP registry SHA-256.
    tnp_registry_sha256: String,
    /// Verified B-Rep-to-mesh provenance trust tier (`AuthoritativeCoupled` vs `ColdExternalHeuristic`).
    provenance_trust: MeshProvenanceTrust,
}

impl FemModelBindingContext {
    pub fn part_name(&self) -> &str {
        &self.part_name
    }

    pub fn model_hash(&self) -> &str {
        &self.model_hash
    }

    pub fn brep_solid_sha256(&self) -> &str {
        &self.brep_solid_sha256
    }

    pub fn geometry_sha256(&self) -> &str {
        &self.geometry_sha256
    }

    pub fn material_sha256(&self) -> &str {
        &self.material_sha256
    }

    pub fn tnp_registry_sha256(&self) -> &str {
        &self.tnp_registry_sha256
    }

    pub fn provenance_trust(&self) -> MeshProvenanceTrust {
        self.provenance_trust
    }
}

/// Captures an authoritative immutable pre-solve [`FemModelBindingContext`] from `(doc, rebuild)`.
///
/// Fails closed if `rebuild.geometry_stale` is true, if no 3D B-Rep solid exists, if `solid`
/// disagrees with `mass_props`, or if any geometry/material/TNP datum is non-finite.
pub fn capture_fem_model_binding(
    doc: &crate::document::PartDocument,
    rebuild: &crate::eval::RebuildOutput,
) -> Result<FemModelBindingContext, String> {
    let Some(ref solid) = rebuild.solid else {
        return Err(
            "Kein gueltiger 3D-B-Rep-Solid im RebuildOutput vorhanden — keine FEM-Modellbindung moeglich."
                .into(),
        );
    };
    capture_fem_model_binding_from_parts(
        doc,
        rebuild.geometry_stale,
        &rebuild.blocked_feature_ids,
        solid,
        &rebuild.mesh,
        &rebuild.mass_props,
        &rebuild.tnp_registry,
    )
}

/// Captures an authoritative immutable pre-solve [`FemModelBindingContext`] directly from unpacked
/// live document/rebuild state (e.g. Desktop UI `DocumentController`).
///
/// Requires the actual [`BrepSolid`] so `brep_solid_sha256` and `model_hash` cryptographically bind
/// the true B-Rep kernel geometry and verify consistency with `mass_props`.
pub fn capture_fem_model_binding_from_parts(
    doc: &crate::document::PartDocument,
    geometry_stale: bool,
    blocked_feature_ids: &[crate::FeatureId],
    solid: &BrepSolid,
    mesh: &RenderMesh,
    mass_props: &MassProperties,
    tnp_registry: &crate::tnp::TnpRegistry,
) -> Result<FemModelBindingContext, String> {
    capture_fem_model_binding_from_parts_with_provenance(
        doc,
        geometry_stale,
        blocked_feature_ids,
        solid,
        mesh,
        mass_props,
        tnp_registry,
        None,
    )
}

#[allow(clippy::too_many_arguments)]
fn capture_fem_model_binding_from_parts_with_provenance(
    doc: &crate::document::PartDocument,
    geometry_stale: bool,
    blocked_feature_ids: &[crate::FeatureId],
    solid: &BrepSolid,
    mesh: &RenderMesh,
    mass_props: &MassProperties,
    tnp_registry: &crate::tnp::TnpRegistry,
    explicit_provenance: Option<&hainbuch_kernel::TessellationProvenance>,
) -> Result<FemModelBindingContext, String> {
    if geometry_stale {
        return Err(
            "Parametrische Geometrie ist veraltet (geometry_stale=true) — keine gueltige FEM-Modellbindung moeglich."
                .into(),
        );
    }
    let (actual_mp, provenance_trust) = verify_solid_matches_mesh_and_mass_props_with_trust(
        solid,
        mesh,
        mass_props,
        explicit_provenance,
    )?;
    let brep_solid_sha256 = compute_brep_solid_fingerprint_v3_with_mp(solid, &actual_mp)?;
    let geometry_sha256 = compute_fem_geometry_fingerprint_v2(mesh, mass_props)?;
    let material_sha256 = compute_fem_material_fingerprint_v2(doc.material)?;
    let tnp_registry_sha256 = compute_fem_tnp_registry_fingerprint_v2(Some(tnp_registry))?;
    let model_hash = crate::evidence::try_compute_document_model_hash_from_parts(
        doc,
        geometry_stale,
        blocked_feature_ids,
        Some(solid),
        mesh,
        mass_props,
        tnp_registry,
    )?
    .0;
    Ok(FemModelBindingContext {
        part_name: doc.name.clone(),
        model_hash,
        brep_solid_sha256,
        geometry_sha256,
        material_sha256,
        tnp_registry_sha256,
        provenance_trust,
    })
}

/// Coupled immutable pre-solve FEM snapshot owning a deep-copied [`BrepSolid`], [`RenderMesh`],
/// [`MassProperties`], [`crate::tnp::TnpRegistry`], [`MaterialKind`], and their verified
/// [`FemModelBindingContext`].
///
/// Guarantees by construction (Rust module privacy + deep copy + B-Rep/mesh/TNP cross-checks) that
/// background/async workers and API callers CANNOT pair a foreign `BrepSolid` with another document's
/// `RenderMesh`, `MassProperties`, `TnpRegistry`, or `FemModelBindingContext`.
pub struct FemSolveSnapshot {
    solid: BrepSolid,
    mesh: Arc<RenderMesh>,
    mass_props: MassProperties,
    tnp_registry: crate::tnp::TnpRegistry,
    material: MaterialKind,
    binding: FemModelBindingContext,
    tessellation_provenance: Option<Box<hainbuch_kernel::TessellationProvenance>>,
}

fn ensure_verified_document_material(
    doc: &crate::document::PartDocument,
    analysis_kind: &str,
) -> Result<(), String> {
    if !doc.has_verified_material() {
        return Err(format!(
            "{analysis_kind} abgelehnt (fail-closed): PartDocument.material_status ist UnassignedUnknown — kein verifizierter Werkstoff vorhanden (bitte Werkstoff explizit zuweisen; kein stillschweigender Stahl-Fallback)."
        ));
    }
    Ok(())
}

impl FemSolveSnapshot {
    /// Captures an immutable coupled snapshot directly from `(doc, rebuild)` BEFORE solving.
    pub fn capture(
        doc: &crate::document::PartDocument,
        rebuild: &crate::eval::RebuildOutput,
    ) -> Result<Self, String> {
        ensure_verified_document_material(doc, "FEM-Snapshot")?;
        let Some(ref solid) = rebuild.solid else {
            return Err(
                "Kein gueltiger 3D-B-Rep-Solid im RebuildOutput vorhanden — kein FEM-Snapshot moeglich."
                    .into(),
            );
        };
        Self::capture_from_parts(
            doc,
            rebuild.geometry_stale,
            &rebuild.blocked_feature_ids,
            solid,
            Arc::new(rebuild.mesh.clone()),
            rebuild.mass_props,
            rebuild.tnp_registry.clone(),
        )
    }

    /// Captures an immutable coupled snapshot from unpacked controller state (Desktop UI / Web CAD).
    pub fn capture_from_parts(
        doc: &crate::document::PartDocument,
        geometry_stale: bool,
        blocked_feature_ids: &[crate::FeatureId],
        solid: &BrepSolid,
        mesh: Arc<RenderMesh>,
        mass_props: MassProperties,
        tnp_registry: crate::tnp::TnpRegistry,
    ) -> Result<Self, String> {
        ensure_verified_document_material(doc, "FEM-Snapshot")?;
        let binding = capture_fem_model_binding_from_parts(
            doc,
            geometry_stale,
            blocked_feature_ids,
            solid,
            &mesh,
            &mass_props,
            &tnp_registry,
        )?;
        let tessellation_provenance = solid
            .lookup_authoritative_tessellation_provenance(&mesh)
            .map(Box::new);
        let solid_copy = solid
            .deep_copy()
            .map_err(|e| format!("B-Rep-Snapshot Deep-Copy fehlgeschlagen: {e}"))?;
        let copy_hash = compute_brep_solid_fingerprint_v3(&solid_copy)?;
        if copy_hash != binding.brep_solid_sha256 {
            return Err(
                "B-Rep-Snapshot Integritaetsfehler: Deep-Copy B-Rep-Fingerprint weicht vom Original ab."
                    .into(),
            );
        }
        if let Some(ref prov) = tessellation_provenance {
            prov.verify_against(&solid_copy, &mesh)?;
        }
        Ok(Self {
            solid: solid_copy,
            mesh,
            mass_props,
            tnp_registry,
            material: doc.material,
            binding,
            tessellation_provenance,
        })
    }

    /// Captures an immutable coupled snapshot strictly bound to an unforgeable
    /// [`hainbuch_kernel::AuthoritativeTessellation`] minted directly from `solid`.
    ///
    /// Fails closed immediately if the authoritative provenance digests
    /// `(canonical_brep_sha256, complete_mesh_geometry_sha256)` disagree with `(solid, authoritative)`.
    pub fn capture_authoritative(
        doc: &crate::document::PartDocument,
        geometry_stale: bool,
        blocked_feature_ids: &[crate::FeatureId],
        solid: &BrepSolid,
        authoritative: &hainbuch_kernel::AuthoritativeTessellation,
        mass_props: MassProperties,
        tnp_registry: crate::tnp::TnpRegistry,
    ) -> Result<Self, String> {
        Self::capture_with_provenance(
            doc,
            geometry_stale,
            blocked_feature_ids,
            solid,
            Arc::new(authoritative.mesh().clone()),
            authoritative.provenance(),
            mass_props,
            tnp_registry,
        )
    }

    /// Captures an immutable coupled snapshot verifying an explicit unforgeable
    /// [`hainbuch_kernel::TessellationProvenance`] against `(solid, mesh)` BEFORE deep-copy and solve.
    ///
    /// Any single mutated vertex, flipped `vert_face_ids`, swapped triangle index, or foreign solid
    /// IMMEDIATELY fails closed with a provenance error.
    #[allow(clippy::too_many_arguments)]
    pub fn capture_with_provenance(
        doc: &crate::document::PartDocument,
        geometry_stale: bool,
        blocked_feature_ids: &[crate::FeatureId],
        solid: &BrepSolid,
        mesh: Arc<RenderMesh>,
        provenance: &hainbuch_kernel::TessellationProvenance,
        mass_props: MassProperties,
        tnp_registry: crate::tnp::TnpRegistry,
    ) -> Result<Self, String> {
        provenance.verify_against(solid, &mesh)?;
        let binding = capture_fem_model_binding_from_parts_with_provenance(
            doc,
            geometry_stale,
            blocked_feature_ids,
            solid,
            &mesh,
            &mass_props,
            &tnp_registry,
            Some(provenance),
        )?;
        let solid_copy = solid
            .deep_copy()
            .map_err(|e| format!("B-Rep-Snapshot Deep-Copy fehlgeschlagen: {e}"))?;
        let copy_hash = compute_brep_solid_fingerprint_v3(&solid_copy)?;
        if copy_hash != binding.brep_solid_sha256 {
            return Err(
                "B-Rep-Snapshot Integritaetsfehler: Deep-Copy B-Rep-Fingerprint weicht vom Original ab."
                    .into(),
            );
        }
        provenance.verify_against(&solid_copy, &mesh)?;
        Ok(Self {
            solid: solid_copy,
            mesh,
            mass_props,
            tnp_registry,
            material: doc.material,
            binding,
            tessellation_provenance: Some(Box::new(provenance.clone())),
        })
    }

    /// Tessellates `solid` authoritatively via [`BrepSolid::tessellate_authoritative`] and captures
    /// an immutable coupled [`FemSolveSnapshot`] in one tamper-evident operation.
    pub fn capture_from_solid_authoritative(
        doc: &crate::document::PartDocument,
        geometry_stale: bool,
        blocked_feature_ids: &[crate::FeatureId],
        solid: &BrepSolid,
        linear_deflection: f64,
        angular_deflection: f64,
        tnp_registry: crate::tnp::TnpRegistry,
    ) -> Result<Self, String> {
        let auth = solid
            .tessellate_authoritative(linear_deflection, angular_deflection)
            .map_err(|e| format!("Autoritative B-Rep-Tessellierung fehlgeschlagen: {e}"))?;
        let mass_props = solid.mass_properties();
        Self::capture_authoritative(
            doc,
            geometry_stale,
            blocked_feature_ids,
            solid,
            &auth,
            mass_props,
            tnp_registry,
        )
    }

    pub fn binding(&self) -> &FemModelBindingContext {
        &self.binding
    }

    pub fn material(&self) -> MaterialKind {
        self.material
    }

    pub fn tessellation_provenance(&self) -> Option<&hainbuch_kernel::TessellationProvenance> {
        self.tessellation_provenance.as_deref()
    }
}

/// Internal pre-solve proof captured exclusively inside `fem.rs` BEFORE invoking any solver,
/// ensuring certificates cannot be relabeled or forged post-hoc via public APIs.
struct PreSolveFemProof {
    model_revision_sha256: Option<String>,
    brep_solid_sha256: String,
    input_geometry_sha256: String,
    material_sha256: String,
    tnp_registry_sha256: String,
    bc_provenance_sha256: String,
    provenance_trust: MeshProvenanceTrust,
}

/// Internal discretized volume-mesh & discrete-BC digests captured immediately before stiffness
/// assembly and linear solve (bound directly into Schema v3 [`FemIntegrityCertificate`]).
struct DiscreteSolveProof {
    volume_mesh_sha256: String,
    discrete_bc_sha256: String,
    tet10_jacobian_cert: Option<Tet10MeshCertificationSummary>,
}

fn capture_presolve_fem_proof(
    solid: &BrepSolid,
    mesh: &RenderMesh,
    mass_props: &MassProperties,
    config: &FemConfig,
    registry: Option<&crate::tnp::TnpRegistry>,
    binding: Option<&FemModelBindingContext>,
    explicit_provenance: Option<&hainbuch_kernel::TessellationProvenance>,
) -> Result<PreSolveFemProof, String> {
    let (actual_mp, provenance_trust) = verify_solid_matches_mesh_and_mass_props_with_trust(
        solid,
        mesh,
        mass_props,
        explicit_provenance,
    )?;
    let brep_solid_sha256 = compute_brep_solid_fingerprint_v3_with_mp(solid, &actual_mp)?;
    let input_geometry_sha256 = compute_fem_geometry_fingerprint_v2(mesh, mass_props)?;
    let material_sha256 = compute_fem_material_fingerprint_v2(config.material)?;
    let tnp_registry_sha256 = compute_fem_tnp_registry_fingerprint_v2(registry)?;
    let bc_provenance_sha256 = compute_fem_bc_provenance_fingerprint_v2(config, mesh, registry)?;

    let model_revision_sha256 = if let Some(b) = binding {
        if !is_hex64(&b.model_hash) {
            return Err(
                "FemModelBindingContext enthaelt keinen gueltigen 64-Hex model_hash.".into(),
            );
        }
        if b.brep_solid_sha256 != brep_solid_sha256 {
            return Err(
                "Pre-Solve-Bindungsfehler: FemModelBindingContext.brep_solid_sha256 stimmt nicht mit dem tatsaechlich uebergebenen BrepSolid ueberein."
                    .into(),
            );
        }
        if b.geometry_sha256 != input_geometry_sha256 {
            return Err(
                "Pre-Solve-Bindungsfehler: FemModelBindingContext.geometry_sha256 stimmt nicht mit dem uebergebenen Mesh/MassProperties ueberein."
                    .into(),
            );
        }
        if b.material_sha256 != material_sha256 {
            return Err(
                "Pre-Solve-Bindungsfehler: FemModelBindingContext.material_sha256 stimmt nicht mit FemConfig.material ueberein."
                    .into(),
            );
        }
        if b.tnp_registry_sha256 != tnp_registry_sha256 {
            return Err(
                "Pre-Solve-Bindungsfehler: FemModelBindingContext.tnp_registry_sha256 stimmt nicht mit dem uebergebenen TnpRegistry ueberein."
                    .into(),
            );
        }
        if b.provenance_trust != provenance_trust {
            return Err(format!(
                "Pre-Solve-Bindungsfehler: Provenienz-Vertrauensstufe weicht ab (binding={:?}, live={:?}).",
                b.provenance_trust, provenance_trust
            ));
        }
        Some(b.model_hash.clone())
    } else {
        None
    };

    Ok(PreSolveFemProof {
        model_revision_sha256,
        brep_solid_sha256,
        input_geometry_sha256,
        material_sha256,
        tnp_registry_sha256,
        bc_provenance_sha256,
        provenance_trust,
    })
}

/// Cryptographic provenance & result-integrity certificate sealing a [`FemResult`] against
/// post-hoc tampering, foreign-solid/foreign-model substitution, untracked engine/OCCT upgrades,
/// or unverified volume mesh / discrete DOF / load / material / TNP conditions (Schema v3).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FemIntegrityCertificate {
    /// Certificate schema version (`0`/`1`/`2` legacy certificates are rejected fail-closed; requires `>= 3`).
    #[serde(default)]
    pub schema_version: u32,
    pub engine_version: String,
    pub occt_version: String,
    pub mesher_used: String,
    /// Pre-solve authoritative `PartDocument` + `RebuildOutput` revision hash (`None` for standalone
    /// exploratory solid-only runs; mandatory `Some(...)` for Evidence Graph attachment & release gates).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub model_revision_sha256: Option<String>,
    /// Deterministic v3 SHA-256 of the actual solved OCCT `BrepSolid` (canonical ASCII B-Rep + mass invariants).
    #[serde(default)]
    pub brep_solid_sha256: String,
    /// Deterministic v2 SHA-256 of full `f64` floating-origin vertex coordinates, triangle indices,
    /// vertex-face IDs, B-Rep face/edge topology, and mass properties.
    pub input_geometry_sha256: String,
    /// Deterministic v2 SHA-256 of material identity and exact elastic/strength/thermal constants.
    #[serde(default)]
    pub material_sha256: String,
    /// Deterministic v2 SHA-256 of the active TNP registry state.
    #[serde(default)]
    pub tnp_registry_sha256: String,
    /// Deterministic v2 SHA-256 of boundary conditions (material, mesher, force, fixed/load faces, TNP refs).
    pub bc_provenance_sha256: String,
    /// Deterministic v3 SHA-256 of the actual solved 3D volume mesh node coordinates & connectivity
    /// captured right before stiffness assembly (`Some(...)` mandatory for `FemStatus::Valid`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub volume_mesh_sha256: Option<String>,
    /// Deterministic v3 SHA-256 of the actual resolved discrete `fixed_dof` mask and assembled nodal
    /// load vector `rhs` captured right before stiffness assembly (`Some(...)` mandatory for `FemStatus::Valid`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub discrete_bc_sha256: Option<String>,
    /// Deterministic SHA-256 of the full nodal displacement & von Mises stress output fields.
    pub field_payload_sha256: String,
    /// Verified B-Rep-to-mesh provenance trust tier (`AuthoritativeCoupled` required for
    /// release-grade certification; `ColdExternalHeuristic` or `None` is exploratory only).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub provenance_trust: Option<MeshProvenanceTrust>,
    /// Whole-element cubic Bernstein + adaptive 8-child Bey subdivision Jacobian positivity
    /// certificate for quadratic Tet10 meshes (`Some(...)` with `all_certified_positive() == true`
    /// mandatory for `FemStatus::Valid` Tet10 solves; `None` for Tet4 / Hex8).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tet10_jacobian_cert: Option<Tet10MeshCertificationSummary>,
    /// Canonical SHA-256 sealing every schema v3 provenance hash, discrete mesh/BC digest, scalar
    /// metric, 6-DOF equilibrium residual, mesh quality report, solver/OCCT version, and nodal field hash.
    pub certificate_sha256: String,
}

/// Pillar 1 report: cryptographic provenance seal, schema version, and finite field integrity.
/// Strictly separate from Pillar 2 (numerical equilibrium/GCI) and Pillar 3 (external physical validation).
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct FemIntegrityReport {
    pub valid: bool,
    pub schema_version: u32,
    pub document_bound: bool,
    pub model_revision_sha256: Option<String>,
    pub errors: Vec<String>,
}

/// Pillar 2 report: internal numerical verification (6-DOF static force/moment equilibrium,
/// solver convergence, non-negative strain energy, and optional Richardson/GCI discretization status).
/// Strictly separate from Pillar 1 (integrity/binding) and Pillar 3 (external physical validation).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FemNumericalVerification {
    pub valid: bool,
    pub status_valid: bool,
    pub converged: bool,
    pub force_equilibrium_ok: bool,
    pub moment_equilibrium_ok: bool,
    pub strain_energy_ok: bool,
    pub force_equilibrium_error_rel: f64,
    pub moment_equilibrium_error_rel: f64,
    pub gci_verified: Option<bool>,
    pub errors: Vec<String>,
}

/// Explicit three-pillar verification summary separating:
/// 1) Cryptographic integrity & model binding,
/// 2) Internal numerical verification (6-DOF equilibrium & optional GCI),
/// 3) External physical validation (test-rig/strain-gauge/CMM — ALWAYS `false` from solver alone).
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct FemVerificationPillars {
    pub integrity_verified: bool,
    pub model_binding_verified: bool,
    pub numerical_equilibrium_verified: bool,
    pub discretization_gci_verified: Option<bool>,
    /// Always `false` for pure software solver runs; can only become `true` via a calibrated
    /// external physical test record in [`crate::evidence::EngineeringEvidenceGraph`].
    pub externally_physically_validated: bool,
    pub diagnostics: Vec<String>,
}

/// Current Schema version for [`MultiPhysicsIntegrityCertificate`] (matches [`FEM_INTEGRITY_SCHEMA_VERSION`]).
pub const MULTIPHYSICS_INTEGRITY_SCHEMA_VERSION: u32 = 3;

/// Explicit policy / attach rejection code for exploratory-only multi-physics solvers that are
/// NOT eligible for release-grade approval.
pub const MULTIPHYSICS_SOLVER_NOT_RELEASE_BOUND_CODE: &str =
    "MULTIPHYSICS_SOLVER_NOT_RELEASE_BOUND";

/// Explicit policy rejection code when a FEM or multi-physics certificate lacks cryptographically
/// coupled authoritative tessellation provenance (`ColdExternalHeuristic` or `None`) under any
/// release-grade validation policy.
pub const FEM_COLD_EXTERNAL_PROVENANCE_NOT_RELEASE_GRADE_CODE: &str =
    "FEM_COLD_EXTERNAL_PROVENANCE_NOT_RELEASE_GRADE";

/// Enumerates every user-reachable multi-physics FEM solver family in Hainbuch CAD.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum MultiPhysicsSolverKind {
    Thermal,
    ThermoMechanical,
    Modal,
    Buckling,
    Elastoplastic,
    Nlgeom,
    MultibodyContact,
    /// Explicit non-release-grade exploratory screening tag (NEVER release-bindable).
    ExploratoryScreening,
}

/// Explicit release-governance eligibility tier for multi-physics FEM solvers.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum MultiPhysicsReleaseClassification {
    /// Fully hardened pre-solve Schema v3 snapshot, discrete volume/BC, and result-payload binding.
    ReleaseBindable,
    /// Exploratory engineering screening only — NEVER eligible for release approval.
    ExploratoryNotReleaseBound,
}

impl MultiPhysicsSolverKind {
    /// Returns `true` ONLY for hardened, snapshot-bound, same-mesh live-CalculiX-verified,
    /// evidence-gated solvers (`Thermal`, `ThermoMechanical`, `Modal`, `Buckling`, `Elastoplastic`,
    /// `Nlgeom`, `MultibodyContact`). Explicitly `false` for `ExploratoryScreening`.
    pub const fn release_binding_supported(self) -> bool {
        matches!(
            self,
            Self::Thermal
                | Self::ThermoMechanical
                | Self::Modal
                | Self::Buckling
                | Self::Elastoplastic
                | Self::Nlgeom
                | Self::MultibodyContact
        )
    }

    pub const fn release_classification(self) -> MultiPhysicsReleaseClassification {
        if self.release_binding_supported() {
            MultiPhysicsReleaseClassification::ReleaseBindable
        } else {
            MultiPhysicsReleaseClassification::ExploratoryNotReleaseBound
        }
    }

    pub const fn label(self) -> &'static str {
        match self {
            Self::Thermal => "Thermal",
            Self::ThermoMechanical => "ThermoMechanical",
            Self::Modal => "Modal",
            Self::Buckling => "Buckling",
            Self::Elastoplastic => "Elastoplastic",
            Self::Nlgeom => "Nlgeom",
            Self::MultibodyContact => "MultibodyContact",
            Self::ExploratoryScreening => "ExploratoryScreening",
        }
    }
}

/// Typed configuration for snapshot-bound 3D steady-state thermal conduction FEM.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ThermalFemConfig {
    pub base: FemConfig,
    pub hot_temp_c: f64,
    pub cold_temp_c: f64,
    pub conductivity_w_mk: f64,
    #[serde(default)]
    pub internal_heat_w_m3: f64,
}

impl ThermalFemConfig {
    pub fn from_fem_config(
        base: FemConfig,
        hot_temp_c: f64,
        cold_temp_c: f64,
        conductivity_w_mk: f64,
    ) -> Self {
        Self {
            base,
            hot_temp_c,
            cold_temp_c,
            conductivity_w_mk,
            internal_heat_w_m3: 0.0,
        }
    }
}

/// Typed configuration for snapshot-bound coupled 3D thermo-mechanical FEM.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ThermoMechanicalFemConfig {
    pub base: FemConfig,
    pub hot_temp_c: f64,
    pub cold_temp_c: f64,
    pub ref_temp_c: f64,
    pub conductivity_w_mk: f64,
    pub alpha_per_k: f64,
    #[serde(default)]
    pub internal_heat_w_m3: f64,
}

impl ThermoMechanicalFemConfig {
    pub fn from_fem_config(
        base: FemConfig,
        hot_temp_c: f64,
        cold_temp_c: f64,
        ref_temp_c: f64,
        conductivity_w_mk: f64,
        alpha_per_k: f64,
    ) -> Self {
        Self {
            base,
            hot_temp_c,
            cold_temp_c,
            ref_temp_c,
            conductivity_w_mk,
            alpha_per_k,
            internal_heat_w_m3: 0.0,
        }
    }
}

/// Typed configuration for snapshot-bound 3D linear modal / natural frequency FEM.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ModalFemConfig {
    pub base: FemConfig,
    pub num_modes: usize,
}

impl ModalFemConfig {
    pub fn from_fem_config(base: FemConfig, num_modes: usize) -> Self {
        Self { base, num_modes }
    }
}

/// Typed configuration for snapshot-bound 3D linear eigenvalue buckling FEM.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct BucklingFemConfig {
    pub base: FemConfig,
    pub num_modes: usize,
}

impl BucklingFemConfig {
    pub fn from_fem_config(base: FemConfig, num_modes: usize) -> Self {
        Self { base, num_modes }
    }
}

fn default_nonlinear_rel_tol() -> f64 {
    1e-7
}

fn default_contact_loaded_body_index() -> usize {
    1
}

fn default_contact_penalty_scale() -> f64 {
    200.0
}

/// Typed configuration for snapshot-bound 3D J2 von Mises bilinear isotropic hardening
/// elastoplastic FEM (`NODE_ELASTOPLASTIC_FEM`).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ElastoplasticFemConfig {
    pub base: FemConfig,
    /// Post-yield bilinear tangent modulus `E_t` in MPa (`0 <= E_t < 0.99 * E`).
    pub tangent_modulus_mpa: f64,
    /// Optional explicit initial yield stress `sigma_y0` in MPa (defaults to `base.material.yield_strength_mpa()`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub yield_stress_override_mpa: Option<f64>,
    /// Number of uniform incremental load steps (`1..=20`) when `load_factor_schedule` is empty.
    pub num_load_steps: usize,
    /// Newton-Raphson relative equilibrium tolerance (default `1e-7`).
    #[serde(default = "default_nonlinear_rel_tol")]
    pub convergence_rel_tol: f64,
    /// Optional explicit load-factor schedule (e.g. `[0.5, 1.0, 0.5, 0.0]` for loading + elastic unloading).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub load_factor_schedule: Vec<f64>,
}

impl ElastoplasticFemConfig {
    pub fn from_fem_config(
        base: FemConfig,
        tangent_modulus_mpa: f64,
        num_load_steps: usize,
    ) -> Self {
        Self {
            base,
            tangent_modulus_mpa,
            yield_stress_override_mpa: None,
            num_load_steps,
            convergence_rel_tol: default_nonlinear_rel_tol(),
            load_factor_schedule: Vec::new(),
        }
    }

    pub fn effective_yield_stress_mpa(&self) -> f64 {
        self.yield_stress_override_mpa
            .unwrap_or_else(|| self.base.material.yield_strength_mpa())
    }

    /// Isotropic linear hardening modulus `H = E_t * E / (E - E_t)` in MPa.
    pub fn hardening_modulus_mpa(&self) -> f64 {
        let e = self.base.material.youngs_modulus_mpa();
        let et = if self.tangent_modulus_mpa == 0.0 {
            1e-4 * e
        } else {
            self.tangent_modulus_mpa
        };
        (et * e) / (e - et)
    }

    pub fn effective_load_schedule(&self) -> Vec<f64> {
        if !self.load_factor_schedule.is_empty() {
            return self.load_factor_schedule.clone();
        }
        let n = self.num_load_steps.clamp(1, 20);
        (1..=n).map(|s| (s as f64) / (n as f64)).collect()
    }
}

/// Typed configuration for snapshot-bound 3D Total-Lagrangian large-deformation (`NLGEOM`) FEM.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct NlgeomFemConfig {
    pub base: FemConfig,
    /// Number of incremental load steps (`1..=24`).
    pub num_load_steps: usize,
    /// Newton-Raphson relative equilibrium tolerance (default `1e-7`).
    #[serde(default = "default_nonlinear_rel_tol")]
    pub convergence_rel_tol: f64,
}

impl NlgeomFemConfig {
    pub fn from_fem_config(base: FemConfig, num_load_steps: usize) -> Self {
        Self {
            base,
            num_load_steps,
            convergence_rel_tol: default_nonlinear_rel_tol(),
        }
    }
}

/// Typed configuration for snapshot-bound 2-body and N-body frictional contact + bolt-preload FEM.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MultiBodyContactFemConfig {
    pub base: FemConfig,
    pub contact_mode: crate::fem_physics::ContactMode,
    /// Unit contact normal pointing from Body A into Body B (used for 2-body solves).
    pub contact_normal_a_to_b: [f64; 3],
    pub contact_tolerance_mm: f64,
    /// Optional contact interface area (mm^2) for 2-body mean pressure (`<= 0` = auto-estimate).
    #[serde(default)]
    pub contact_area_mm2: f64,
    /// Global axial bolt pretension force (N).
    #[serde(default)]
    pub bolt_pretension_n: f64,
    /// Optional explicit per-interface bolt pretensions for N-body contact solves.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub interface_pretensions: Vec<crate::fem_physics::InterfaceBoltPretension>,
    /// Grounded/clamped body index (default `0`).
    #[serde(default)]
    pub fixed_body_index: usize,
    /// Externally loaded body index (default `1`).
    #[serde(default = "default_contact_loaded_body_index")]
    pub loaded_body_index: usize,
    /// Dimensionless contact penalty stiffness scale relative to max elastic diagonal (`default 200.0`).
    #[serde(default = "default_contact_penalty_scale")]
    pub penalty_scale: f64,
}

impl MultiBodyContactFemConfig {
    pub fn from_fem_config(
        base: FemConfig,
        contact_mode: crate::fem_physics::ContactMode,
        contact_normal_a_to_b: [f64; 3],
        contact_tolerance_mm: f64,
        bolt_pretension_n: f64,
    ) -> Self {
        Self {
            base,
            contact_mode,
            contact_normal_a_to_b,
            contact_tolerance_mm,
            contact_area_mm2: 0.0,
            bolt_pretension_n,
            interface_pretensions: Vec::new(),
            fixed_body_index: 0,
            loaded_body_index: 1,
            penalty_scale: default_contact_penalty_scale(),
        }
    }
}

/// Returns the exact 4x4 row-major `f64` identity transform.
pub const fn identity_transform_4x4() -> [[f64; 4]; 4] {
    [
        [1.0, 0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]
}

/// Returns a pure 3D `f64` translation transform `[[1,0,0,tx],[0,1,0,ty],[0,0,1,tz],[0,0,0,1]]`.
pub const fn translation_transform_4x4(t_mm: [f64; 3]) -> [[f64; 4]; 4] {
    [
        [1.0, 0.0, 0.0, t_mm[0]],
        [0.0, 1.0, 0.0, t_mm[1]],
        [0.0, 0.0, 1.0, t_mm[2]],
        [0.0, 0.0, 0.0, 1.0],
    ]
}

fn validate_transform_4x4(tf: &[[f64; 4]; 4], label: &str) -> Result<(), String> {
    for row in tf {
        for &v in row {
            if !v.is_finite() {
                return Err(format!("Non-finite entry in 4x4 transform for '{label}'."));
            }
        }
    }
    if (tf[3][0]).abs() > 1e-12
        || (tf[3][1]).abs() > 1e-12
        || (tf[3][2]).abs() > 1e-12
        || (tf[3][3] - 1.0).abs() > 1e-12
    {
        return Err(format!(
            "Bottom row of affine 4x4 transform for '{label}' must be [0, 0, 0, 1]."
        ));
    }
    let det = tf[0][0] * (tf[1][1] * tf[2][2] - tf[1][2] * tf[2][1])
        - tf[0][1] * (tf[1][0] * tf[2][2] - tf[1][2] * tf[2][0])
        + tf[0][2] * (tf[1][0] * tf[2][1] - tf[1][1] * tf[2][0]);
    if !det.is_finite() || det <= 1e-6 {
        return Err(format!(
            "Transform for '{label}' must be orientation-preserving with det(3x3) > 1e-6 (got {det:.6e})."
        ));
    }
    Ok(())
}

fn is_identity_transform_4x4(tf: &[[f64; 4]; 4]) -> bool {
    let id = identity_transform_4x4();
    for r in 0..4 {
        for c in 0..4 {
            if (tf[r][c] - id[r][c]).abs() > 1e-14 {
                return false;
            }
        }
    }
    true
}

fn apply_transform_4x4_to_point(p: [f64; 3], tf: &[[f64; 4]; 4]) -> [f64; 3] {
    [
        tf[0][0] * p[0] + tf[0][1] * p[1] + tf[0][2] * p[2] + tf[0][3],
        tf[1][0] * p[0] + tf[1][1] * p[1] + tf[1][2] * p[2] + tf[1][3],
        tf[2][0] * p[0] + tf[2][1] * p[1] + tf[2][2] * p[2] + tf[2][3],
    ]
}

/// Borrowed input descriptor for capturing one participating CAD body into a
/// [`MultiBodyContactSnapshot`].
pub struct ContactBodyInput<'a> {
    pub name: &'a str,
    pub solid: &'a BrepSolid,
    pub mesh: &'a RenderMesh,
    pub mass_props: &'a MassProperties,
    pub material: MaterialKind,
    pub world_transform_4x4: [[f64; 4]; 4],
    pub explicit_provenance: Option<&'a hainbuch_kernel::TessellationProvenance>,
}

/// Immutable cryptographic binding summary for one participating body in a
/// [`MultiBodyContactSnapshot`].
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ContactBodyBindingSummary {
    pub name: String,
    pub world_transform_4x4: [[f64; 4]; 4],
    pub material: MaterialKind,
    pub brep_solid_sha256: String,
    pub geometry_mesh_sha256: String,
    pub material_sha256: String,
    pub provenance_trust: MeshProvenanceTrust,
}

struct ContactBodySnapshotEntry {
    solid: BrepSolid,
    mesh: Arc<RenderMesh>,
    mass_props: MassProperties,
    summary: ContactBodyBindingSummary,
    tessellation_provenance: Option<Box<hainbuch_kernel::TessellationProvenance>>,
}

/// Coupled immutable pre-solve multi-body contact snapshot owning deep-copied [`BrepSolid`]s,
/// exact `f64` world poses/transforms, verified [`RenderMesh`]es, [`MassProperties`], materials,
/// and per-body [`MeshProvenanceTrust`] for ALL `N >= 2` participating bodies.
///
/// Release-grade trust (`AuthoritativeCoupled`) is granted ONLY when EVERY participating body
/// holds a kernel-verified authoritative coupled tessellation seal.
pub struct MultiBodyContactSnapshot {
    snapshot_name: String,
    anchor_binding: Option<FemModelBindingContext>,
    anchor_tnp_registry: Option<crate::tnp::TnpRegistry>,
    bodies: Vec<ContactBodySnapshotEntry>,
    composite_model_hash: String,
    composite_brep_sha256: String,
    composite_geometry_sha256: String,
    composite_material_sha256: String,
    composite_tnp_sha256: String,
    aggregate_provenance_trust: MeshProvenanceTrust,
}

impl MultiBodyContactSnapshot {
    fn finalize(
        snapshot_name: impl Into<String>,
        anchor_binding: Option<FemModelBindingContext>,
        anchor_tnp_registry: Option<crate::tnp::TnpRegistry>,
        entries: Vec<ContactBodySnapshotEntry>,
    ) -> Result<Self, String> {
        if entries.len() < 2 {
            return Err("MultiBodyContactSnapshot erfordert mindestens 2 Koerper.".into());
        }
        let snapshot_name = snapshot_name.into();
        let mut brep_buf = Vec::with_capacity(entries.len() * 256);
        brep_buf.extend_from_slice(b"hainbuch-multibody-brep-pose-v3\0");
        let mut geom_buf = Vec::with_capacity(entries.len() * 128);
        geom_buf.extend_from_slice(b"hainbuch-multibody-geom-v3\0");
        let mut mat_buf = Vec::with_capacity(entries.len() * 128);
        mat_buf.extend_from_slice(b"hainbuch-multibody-mat-v3\0");
        let mut model_buf = Vec::with_capacity(entries.len() * 320);
        model_buf.extend_from_slice(b"hainbuch-multibody-model-v3\0");
        push_len_prefixed_bytes(&mut model_buf, snapshot_name.as_bytes());
        if let Some(ref ab) = anchor_binding {
            model_buf.push(1);
            push_len_prefixed_bytes(&mut model_buf, ab.model_hash().as_bytes());
        } else {
            model_buf.push(0);
        }

        let mut all_authoritative = true;
        for (idx, entry) in entries.iter().enumerate() {
            let s = &entry.summary;
            if s.provenance_trust != MeshProvenanceTrust::AuthoritativeCoupled {
                all_authoritative = false;
            }
            brep_buf.extend_from_slice(&(idx as u64).to_le_bytes());
            push_len_prefixed_bytes(&mut brep_buf, s.name.as_bytes());
            push_len_prefixed_bytes(&mut brep_buf, s.brep_solid_sha256.as_bytes());
            for row in &s.world_transform_4x4 {
                for &v in row {
                    push_f64_canonical(&mut brep_buf, v, "contact.world_transform_4x4")?;
                }
            }
            geom_buf.extend_from_slice(&(idx as u64).to_le_bytes());
            push_len_prefixed_bytes(&mut geom_buf, s.geometry_mesh_sha256.as_bytes());
            mat_buf.extend_from_slice(&(idx as u64).to_le_bytes());
            push_len_prefixed_bytes(&mut mat_buf, s.material_sha256.as_bytes());

            model_buf.extend_from_slice(&(idx as u64).to_le_bytes());
            push_len_prefixed_bytes(&mut model_buf, s.name.as_bytes());
            push_len_prefixed_bytes(&mut model_buf, s.brep_solid_sha256.as_bytes());
            push_len_prefixed_bytes(&mut model_buf, s.geometry_mesh_sha256.as_bytes());
            push_len_prefixed_bytes(&mut model_buf, s.material_sha256.as_bytes());
            for row in &s.world_transform_4x4 {
                for &v in row {
                    push_f64_canonical(&mut model_buf, v, "contact.model.world_transform_4x4")?;
                }
            }
            model_buf.push(match s.provenance_trust {
                MeshProvenanceTrust::AuthoritativeCoupled => 1,
                MeshProvenanceTrust::ColdExternalHeuristic => 2,
            });
        }

        let composite_brep_sha256 = crate::drawing::sha256_hex(&brep_buf);
        let composite_geometry_sha256 = crate::drawing::sha256_hex(&geom_buf);
        let composite_material_sha256 = crate::drawing::sha256_hex(&mat_buf);
        let composite_model_hash = crate::drawing::sha256_hex(&model_buf);
        let composite_tnp_sha256 = match &anchor_binding {
            Some(ab) => ab.tnp_registry_sha256().to_string(),
            None => compute_fem_tnp_registry_fingerprint_v2(None)?,
        };
        let aggregate_provenance_trust = if all_authoritative {
            MeshProvenanceTrust::AuthoritativeCoupled
        } else {
            MeshProvenanceTrust::ColdExternalHeuristic
        };
        Ok(Self {
            snapshot_name,
            anchor_binding,
            anchor_tnp_registry,
            bodies: entries,
            composite_model_hash,
            composite_brep_sha256,
            composite_geometry_sha256,
            composite_material_sha256,
            composite_tnp_sha256,
            aggregate_provenance_trust,
        })
    }

    fn capture_single_body(
        input: &ContactBodyInput<'_>,
    ) -> Result<ContactBodySnapshotEntry, String> {
        validate_transform_4x4(&input.world_transform_4x4, input.name)?;
        let (actual_mp, provenance_trust) = verify_solid_matches_mesh_and_mass_props_with_trust(
            input.solid,
            input.mesh,
            input.mass_props,
            input.explicit_provenance,
        )?;
        let brep_solid_sha256 = compute_brep_solid_fingerprint_v3_with_mp(input.solid, &actual_mp)?;
        let geometry_mesh_sha256 =
            compute_fem_geometry_fingerprint_v2(input.mesh, input.mass_props)?;
        let material_sha256 = compute_fem_material_fingerprint_v2(input.material)?;
        let tessellation_provenance = input
            .explicit_provenance
            .cloned()
            .or_else(|| {
                input
                    .solid
                    .lookup_authoritative_tessellation_provenance(input.mesh)
            })
            .map(Box::new);
        let solid_copy = input.solid.deep_copy().map_err(|e| {
            format!(
                "Contact-Snapshot Deep-Copy fuer '{}' fehlgeschlagen: {e}",
                input.name
            )
        })?;
        let copy_hash = compute_brep_solid_fingerprint_v3(&solid_copy)?;
        if copy_hash != brep_solid_sha256 {
            return Err(format!(
                "Contact-Snapshot Integritaetsfehler fuer '{}': Deep-Copy B-Rep-Fingerprint weicht ab.",
                input.name
            ));
        }
        if let Some(ref prov) = tessellation_provenance {
            prov.verify_against(&solid_copy, input.mesh)?;
        }
        Ok(ContactBodySnapshotEntry {
            solid: solid_copy,
            mesh: Arc::new(input.mesh.clone()),
            mass_props: *input.mass_props,
            summary: ContactBodyBindingSummary {
                name: input.name.to_string(),
                world_transform_4x4: input.world_transform_4x4,
                material: input.material,
                brep_solid_sha256,
                geometry_mesh_sha256,
                material_sha256,
                provenance_trust,
            },
            tessellation_provenance,
        })
    }

    /// Captures a standalone immutable multi-body contact snapshot across `N >= 2` CAD bodies.
    pub fn capture(
        snapshot_name: impl Into<String>,
        bodies: &[ContactBodyInput<'_>],
    ) -> Result<Self, String> {
        if bodies.len() < 2 {
            return Err("MultiBodyContactSnapshot::capture erfordert mindestens 2 Koerper.".into());
        }
        let mut entries = Vec::with_capacity(bodies.len());
        for b in bodies {
            entries.push(Self::capture_single_body(b)?);
        }
        Self::finalize(snapshot_name, None, None, entries)
    }

    /// Captures an immutable multi-body contact snapshot anchored to primary `(doc, rebuild)` as
    /// Body 0 (bound to `doc`'s `EngineeringEvidenceGraph`) plus one or more mating CAD bodies.
    pub fn capture_for_document_and_mates(
        doc: &crate::document::PartDocument,
        rebuild: &crate::eval::RebuildOutput,
        anchor_world_transform_4x4: [[f64; 4]; 4],
        mates: &[ContactBodyInput<'_>],
    ) -> Result<Self, String> {
        if mates.is_empty() {
            return Err(
                "MultiBodyContactSnapshot::capture_for_document_and_mates erfordert mindestens 1 Gegenkoerper."
                    .into(),
            );
        }
        let anchor_binding = capture_fem_model_binding(doc, rebuild)?;
        let Some(ref anchor_solid) = rebuild.solid else {
            return Err("Kein gueltiger 3D-B-Rep-Solid im Anker-RebuildOutput vorhanden.".into());
        };
        let mut entries = Vec::with_capacity(1 + mates.len());
        entries.push(Self::capture_single_body(&ContactBodyInput {
            name: &doc.name,
            solid: anchor_solid,
            mesh: &rebuild.mesh,
            mass_props: &rebuild.mass_props,
            material: doc.material,
            world_transform_4x4: anchor_world_transform_4x4,
            explicit_provenance: None,
        })?);
        for m in mates {
            entries.push(Self::capture_single_body(m)?);
        }
        Self::finalize(
            doc.name.clone(),
            Some(anchor_binding),
            Some(rebuild.tnp_registry.clone()),
            entries,
        )
    }

    /// Captures an immutable multi-body contact snapshot directly from a solved
    /// [`crate::assembly::AssemblyBuildOutput`], authoritatively tessellating every built world
    /// solid so all valid assembly bodies receive `MeshProvenanceTrust::AuthoritativeCoupled`.
    pub fn capture_from_assembly(
        assembly_name: impl Into<String>,
        assembly_out: &crate::assembly::AssemblyBuildOutput,
        materials: &[MaterialKind],
    ) -> Result<Self, String> {
        if assembly_out.has_blocking_errors() {
            return Err(
                "AssemblyBuildOutput hat blockierende Fehler (missing_components oder Inconsistent) — kein Contact-Snapshot moeglich."
                    .into(),
            );
        }
        if assembly_out.component_parts.len() < 2 {
            return Err(
                "MultiBodyContactSnapshot::capture_from_assembly erfordert mindestens 2 gebaute Baugruppen-Koerper."
                    .into(),
            );
        }
        let mut entries = Vec::with_capacity(assembly_out.component_parts.len());
        for (idx, part) in assembly_out.component_parts.iter().enumerate() {
            let mp = part.solid.mass_properties();
            let auth = part
                .solid
                .tessellate_authoritative(0.5, 0.35)
                .map_err(|e| {
                    format!(
                        "Autoritative Tessellierung fuer '{}' fehlgeschlagen: {e}",
                        part.name
                    )
                })?;
            let mat = materials
                .get(idx)
                .copied()
                .unwrap_or(MaterialKind::AlloySteel42CrMo4);
            entries.push(Self::capture_single_body(&ContactBodyInput {
                name: &part.name,
                solid: &part.solid,
                mesh: auth.mesh(),
                mass_props: &mp,
                material: mat,
                world_transform_4x4: identity_transform_4x4(),
                explicit_provenance: Some(auth.provenance()),
            })?);
        }
        Self::finalize(assembly_name, None, None, entries)
    }

    pub fn snapshot_name(&self) -> &str {
        &self.snapshot_name
    }

    pub fn anchor_binding(&self) -> Option<&FemModelBindingContext> {
        self.anchor_binding.as_ref()
    }

    pub fn anchor_tnp_registry(&self) -> Option<&crate::tnp::TnpRegistry> {
        self.anchor_tnp_registry.as_ref()
    }

    pub fn body_count(&self) -> usize {
        self.bodies.len()
    }

    pub fn body_bindings(&self) -> Vec<ContactBodyBindingSummary> {
        self.bodies.iter().map(|b| b.summary.clone()).collect()
    }

    pub fn composite_model_hash(&self) -> &str {
        &self.composite_model_hash
    }

    pub fn composite_brep_sha256(&self) -> &str {
        &self.composite_brep_sha256
    }

    pub fn composite_geometry_sha256(&self) -> &str {
        &self.composite_geometry_sha256
    }

    pub fn composite_material_sha256(&self) -> &str {
        &self.composite_material_sha256
    }

    pub fn composite_tnp_sha256(&self) -> &str {
        &self.composite_tnp_sha256
    }

    pub fn aggregate_provenance_trust(&self) -> MeshProvenanceTrust {
        self.aggregate_provenance_trust
    }
}

/// Shared, versioned, fail-closed Schema v3 cryptographic integrity & provenance certificate for
/// multi-physics FEM solves (`Thermal`, `ThermoMechanical`, `Modal`, `Buckling`, and explicit
/// non-release-grade exploratory tagging for `Elastoplastic`, `Nlgeom`, `MultibodyContact`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MultiPhysicsIntegrityCertificate {
    /// Certificate schema version (`< 3` rejected fail-closed).
    #[serde(default)]
    pub schema_version: u32,
    pub solver_kind: MultiPhysicsSolverKind,
    /// `true` ONLY for release-bindable solvers (`Thermal`, `ThermoMechanical`, `Modal`, `Buckling`).
    /// Explicitly `false` for exploratory-only solvers (`Elastoplastic`, `Nlgeom`, `MultibodyContact`).
    pub release_binding_supported: bool,
    pub release_classification: MultiPhysicsReleaseClassification,
    pub engine_version: String,
    pub occt_version: String,
    pub mesher_used: String,
    /// Pre-solve authoritative `PartDocument` + `RebuildOutput` revision hash (`None` for unbound
    /// exploratory runs; mandatory `Some(...)` for Evidence Graph attachment & release gates).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub model_hash: Option<String>,
    /// Deterministic v3 canonical OCCT B-Rep solid SHA-256.
    #[serde(default)]
    pub brep_solid_sha256: String,
    /// Deterministic v2 full `f64` surface mesh coordinates/indices/topology + mass properties SHA-256.
    #[serde(default)]
    pub geometry_mesh_sha256: String,
    /// Deterministic v2 material constants SHA-256 (`E`, `nu`, `Sy`, `rho`, `alpha`, `k`).
    #[serde(default)]
    pub material_fingerprint_sha256: String,
    /// Deterministic v2 TNP registry SHA-256.
    #[serde(default)]
    pub tnp_registry_sha256: String,
    /// Deterministic v3 SHA-256 binding ALL solver/BC/load/thermal/mode parameters
    /// (`t_hot_c`, `t_cold_c`, `k_w_mk`, `t_ref_c`, `alpha_per_k`, `num_modes`, `force_n`,
    /// `fixed_side`/`load_side`, resolved face IDs, `mesh_resolution_mm`, `mesher`).
    #[serde(default)]
    pub physics_config_sha256: String,
    /// Deterministic v3 SHA-256 of the actual solved 3D volume mesh nodes & connectivity.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub discrete_volume_mesh_sha256: Option<String>,
    /// Deterministic v3 SHA-256 of the actual resolved discrete BCs (fixed DOFs/temps, loads, fluxes).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub discrete_bc_sha256: Option<String>,
    /// Cryptographic SHA-256 digest over the actual solved scalar, modal, and field outputs so ANY
    /// post-solve tampering with temperatures, stresses, frequencies, or buckling load factors invalidates the seal.
    #[serde(default)]
    pub result_payload_sha256: String,
    /// Strictly capped at software numerical level (`ValidationLevel::NumericalSimulation`);
    /// NEVER self-promoted to `PhysicallyValidated` without calibrated Pillar-3 lab sign-off.
    pub validation_level: crate::evidence::ValidationLevel,
    /// Verified B-Rep-to-mesh provenance trust tier (`AuthoritativeCoupled` required for
    /// release-grade certification; `ColdExternalHeuristic` or `None` is exploratory only).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub provenance_trust: Option<MeshProvenanceTrust>,
    /// Canonical SHA-256 sealing EVERY field of this certificate.
    #[serde(default)]
    pub certificate_sha256: String,
}

/// Detailed Pillar 1 integrity verification report for a multi-physics FEM result.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct MultiPhysicsIntegrityReport {
    pub valid: bool,
    pub schema_version: u32,
    pub solver_kind: Option<MultiPhysicsSolverKind>,
    pub release_binding_supported: bool,
    pub release_classification: MultiPhysicsReleaseClassification,
    pub document_bound: bool,
    pub model_hash: Option<String>,
    pub validation_level: Option<crate::evidence::ValidationLevel>,
    pub errors: Vec<String>,
}

/// Explicit non-release-grade exploratory wrapper for `Elastoplastic`, `Nlgeom`, and
/// `MultibodyContact` / N-body contact results, disclosing `release_grade = false` and
/// [`MultiPhysicsReleaseClassification::ExploratoryNotReleaseBound`] without altering legacy
/// solver return types.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ExploratoryMultiPhysicsResult<T> {
    pub result: T,
    pub certificate: MultiPhysicsIntegrityCertificate,
    pub release_grade: bool,
    pub release_classification: MultiPhysicsReleaseClassification,
    pub release_block_reason_code: String,
    pub externally_physically_validated: bool,
    pub diagnostics: Vec<String>,
}

#[derive(Debug, Clone)]
struct PreSolveMultiPhysicsProof {
    model_hash: Option<String>,
    brep_solid_sha256: String,
    geometry_mesh_sha256: String,
    material_fingerprint_sha256: String,
    tnp_registry_sha256: String,
    physics_config_sha256: String,
    provenance_trust: Option<MeshProvenanceTrust>,
}

fn norm_f64_zero(v: f64) -> f64 {
    if v == 0.0 {
        0.0
    } else {
        v
    }
}

/// Computes a deterministic Schema v3 SHA-256 digest binding all thermal solver & boundary
/// parameters (`hot_temp_c`, `cold_temp_c`, `conductivity_w_mk`, `internal_heat_w_m3`, sides,
/// resolved face IDs, TNP refs, `grid_resolution`, `mesh_resolution_mm`, `mesher`, `material`).
pub fn compute_thermal_physics_config_fingerprint_v3(
    config: &ThermalFemConfig,
    mesh: &RenderMesh,
    mass_props: &MassProperties,
    registry: Option<&crate::tnp::TnpRegistry>,
) -> Result<String, String> {
    if !config.hot_temp_c.is_finite()
        || !config.cold_temp_c.is_finite()
        || !config.conductivity_w_mk.is_finite()
        || config.conductivity_w_mk <= 0.0
        || !config.internal_heat_w_m3.is_finite()
    {
        return Err(
            "Ungueltige oder nicht-endliche ThermalFemConfig-Parameter (T_hot, T_cold, k, q_dot)."
                .into(),
        );
    }
    let bc_sha = compute_fem_bc_provenance_fingerprint_v2(&config.base, mesh, registry)?;
    let mesh_res_mm = compute_gmsh_clmax(
        mass_props.bbox_min,
        mass_props.bbox_max,
        config.base.grid_resolution,
    );
    if !mesh_res_mm.is_finite() {
        return Err("Nicht-endliche mesh_resolution_mm in ThermalFemConfig.".into());
    }
    #[derive(Serialize)]
    struct Payload<'a> {
        schema: &'static str,
        solver_kind: MultiPhysicsSolverKind,
        base_bc_sha256: &'a str,
        hot_temp_c: f64,
        cold_temp_c: f64,
        conductivity_w_mk: f64,
        internal_heat_w_m3: f64,
        mesh_resolution_mm: f64,
        grid_resolution: usize,
        mesher: FemMesherKind,
    }
    let payload = Payload {
        schema: "hainbuch-multiphysics-config-v3",
        solver_kind: MultiPhysicsSolverKind::Thermal,
        base_bc_sha256: &bc_sha,
        hot_temp_c: norm_f64_zero(config.hot_temp_c),
        cold_temp_c: norm_f64_zero(config.cold_temp_c),
        conductivity_w_mk: norm_f64_zero(config.conductivity_w_mk),
        internal_heat_w_m3: norm_f64_zero(config.internal_heat_w_m3),
        mesh_resolution_mm: norm_f64_zero(mesh_res_mm),
        grid_resolution: config.base.grid_resolution,
        mesher: config.base.mesher,
    };
    let mut out = String::with_capacity(384);
    let canon = crate::cache::canonical_serde::to_canonical_value(&payload)
        .map_err(|e| format!("Thermal-Config-Serialisierung fehlgeschlagen: {e}"))?;
    crate::cache::write_canonical_json(&canon, &mut out);
    Ok(crate::drawing::sha256_hex(out.as_bytes()))
}

/// Computes a deterministic Schema v3 SHA-256 digest binding all coupled thermo-mechanical solver,
/// thermal, expansion, material, load, and boundary parameters.
pub fn compute_thermomechanical_physics_config_fingerprint_v3(
    config: &ThermoMechanicalFemConfig,
    mesh: &RenderMesh,
    mass_props: &MassProperties,
    registry: Option<&crate::tnp::TnpRegistry>,
) -> Result<String, String> {
    if !config.hot_temp_c.is_finite()
        || !config.cold_temp_c.is_finite()
        || !config.ref_temp_c.is_finite()
        || !config.conductivity_w_mk.is_finite()
        || config.conductivity_w_mk <= 0.0
        || !config.alpha_per_k.is_finite()
        || config.alpha_per_k < 0.0
        || !config.internal_heat_w_m3.is_finite()
    {
        return Err(
            "Ungueltige oder nicht-endliche ThermoMechanicalFemConfig-Parameter (T_hot, T_cold, T_ref, k, alpha, q_dot)."
                .into(),
        );
    }
    let bc_sha = compute_fem_bc_provenance_fingerprint_v2(&config.base, mesh, registry)?;
    let mesh_res_mm = compute_gmsh_clmax(
        mass_props.bbox_min,
        mass_props.bbox_max,
        config.base.grid_resolution,
    );
    if !mesh_res_mm.is_finite() {
        return Err("Nicht-endliche mesh_resolution_mm in ThermoMechanicalFemConfig.".into());
    }
    #[derive(Serialize)]
    struct Payload<'a> {
        schema: &'static str,
        solver_kind: MultiPhysicsSolverKind,
        base_bc_sha256: &'a str,
        hot_temp_c: f64,
        cold_temp_c: f64,
        ref_temp_c: f64,
        conductivity_w_mk: f64,
        alpha_per_k: f64,
        internal_heat_w_m3: f64,
        mesh_resolution_mm: f64,
        grid_resolution: usize,
        mesher: FemMesherKind,
    }
    let payload = Payload {
        schema: "hainbuch-multiphysics-config-v3",
        solver_kind: MultiPhysicsSolverKind::ThermoMechanical,
        base_bc_sha256: &bc_sha,
        hot_temp_c: norm_f64_zero(config.hot_temp_c),
        cold_temp_c: norm_f64_zero(config.cold_temp_c),
        ref_temp_c: norm_f64_zero(config.ref_temp_c),
        conductivity_w_mk: norm_f64_zero(config.conductivity_w_mk),
        alpha_per_k: norm_f64_zero(config.alpha_per_k),
        internal_heat_w_m3: norm_f64_zero(config.internal_heat_w_m3),
        mesh_resolution_mm: norm_f64_zero(mesh_res_mm),
        grid_resolution: config.base.grid_resolution,
        mesher: config.base.mesher,
    };
    let mut out = String::with_capacity(448);
    let canon = crate::cache::canonical_serde::to_canonical_value(&payload)
        .map_err(|e| format!("ThermoMechanical-Config-Serialisierung fehlgeschlagen: {e}"))?;
    crate::cache::write_canonical_json(&canon, &mut out);
    Ok(crate::drawing::sha256_hex(out.as_bytes()))
}

/// Computes a deterministic Schema v3 SHA-256 digest binding all modal solver parameters
/// (`num_modes`, `material` incl. `E`, `nu`, `density`, `fixed_side`, resolved fixed face IDs,
/// TNP refs, `grid_resolution`, `mesh_resolution_mm`, `mesher`).
pub fn compute_modal_physics_config_fingerprint_v3(
    config: &ModalFemConfig,
    mesh: &RenderMesh,
    mass_props: &MassProperties,
    registry: Option<&crate::tnp::TnpRegistry>,
) -> Result<String, String> {
    if config.num_modes == 0 {
        return Err("ModalFemConfig.num_modes muss >= 1 sein.".into());
    }
    let bc_sha = compute_fem_bc_provenance_fingerprint_v2(&config.base, mesh, registry)?;
    let mesh_res_mm = compute_gmsh_clmax(
        mass_props.bbox_min,
        mass_props.bbox_max,
        config.base.grid_resolution,
    );
    if !mesh_res_mm.is_finite() {
        return Err("Nicht-endliche mesh_resolution_mm in ModalFemConfig.".into());
    }
    #[derive(Serialize)]
    struct Payload<'a> {
        schema: &'static str,
        solver_kind: MultiPhysicsSolverKind,
        base_bc_sha256: &'a str,
        num_modes: usize,
        effective_num_modes: usize,
        mesh_resolution_mm: f64,
        grid_resolution: usize,
        mesher: FemMesherKind,
    }
    let payload = Payload {
        schema: "hainbuch-multiphysics-config-v3",
        solver_kind: MultiPhysicsSolverKind::Modal,
        base_bc_sha256: &bc_sha,
        num_modes: config.num_modes,
        effective_num_modes: config.num_modes.clamp(1, 6),
        mesh_resolution_mm: norm_f64_zero(mesh_res_mm),
        grid_resolution: config.base.grid_resolution,
        mesher: config.base.mesher,
    };
    let mut out = String::with_capacity(320);
    let canon = crate::cache::canonical_serde::to_canonical_value(&payload)
        .map_err(|e| format!("Modal-Config-Serialisierung fehlgeschlagen: {e}"))?;
    crate::cache::write_canonical_json(&canon, &mut out);
    Ok(crate::drawing::sha256_hex(out.as_bytes()))
}

/// Computes a deterministic Schema v3 SHA-256 digest binding all linear eigenvalue buckling
/// parameters (`num_modes`, `force_n`, `material` incl. `E`/`nu`, `fixed_side`/`load_side`,
/// resolved face IDs, TNP refs, `grid_resolution`, `mesh_resolution_mm`, `mesher`).
pub fn compute_buckling_physics_config_fingerprint_v3(
    config: &BucklingFemConfig,
    mesh: &RenderMesh,
    mass_props: &MassProperties,
    registry: Option<&crate::tnp::TnpRegistry>,
) -> Result<String, String> {
    if config.num_modes == 0 {
        return Err("BucklingFemConfig.num_modes muss >= 1 sein.".into());
    }
    let bc_sha = compute_fem_bc_provenance_fingerprint_v2(&config.base, mesh, registry)?;
    let mesh_res_mm = compute_gmsh_clmax(
        mass_props.bbox_min,
        mass_props.bbox_max,
        config.base.grid_resolution,
    );
    if !mesh_res_mm.is_finite() {
        return Err("Nicht-endliche mesh_resolution_mm in BucklingFemConfig.".into());
    }
    #[derive(Serialize)]
    struct Payload<'a> {
        schema: &'static str,
        solver_kind: MultiPhysicsSolverKind,
        base_bc_sha256: &'a str,
        num_modes: usize,
        effective_num_modes: usize,
        mesh_resolution_mm: f64,
        grid_resolution: usize,
        mesher: FemMesherKind,
    }
    let payload = Payload {
        schema: "hainbuch-multiphysics-config-v3",
        solver_kind: MultiPhysicsSolverKind::Buckling,
        base_bc_sha256: &bc_sha,
        num_modes: config.num_modes,
        effective_num_modes: config.num_modes.clamp(1, 6),
        mesh_resolution_mm: norm_f64_zero(mesh_res_mm),
        grid_resolution: config.base.grid_resolution,
        mesher: config.base.mesher,
    };
    let mut out = String::with_capacity(320);
    let canon = crate::cache::canonical_serde::to_canonical_value(&payload)
        .map_err(|e| format!("Buckling-Config-Serialisierung fehlgeschlagen: {e}"))?;
    crate::cache::write_canonical_json(&canon, &mut out);
    Ok(crate::drawing::sha256_hex(out.as_bytes()))
}

/// Deterministic Schema v3 SHA-256 fingerprint of discrete thermal BCs right before assembly/solve.
pub fn compute_thermal_discrete_bc_fingerprint_v3(
    dirichlet_bcs: &[crate::fem_physics::ThermalDirichletBc],
    convection_bcs: &[crate::fem_physics::ThermalConvectionBc],
    heat_flux_bcs: &[crate::fem_physics::ThermalHeatFluxBc],
    conductivity_w_mk: f64,
    internal_heat_w_m3: f64,
) -> Result<String, String> {
    let mut buf = Vec::with_capacity(512);
    buf.extend_from_slice(b"hainbuch-thermal-discrete-bc-v3\0");
    push_f64_canonical(&mut buf, conductivity_w_mk, "thermal.conductivity_w_mk")?;
    push_f64_canonical(&mut buf, internal_heat_w_m3, "thermal.internal_heat_w_m3")?;
    buf.extend_from_slice(&(dirichlet_bcs.len() as u64).to_le_bytes());
    for bc in dirichlet_bcs {
        push_f64_canonical(
            &mut buf,
            bc.temperature_c,
            "thermal.dirichlet.temperature_c",
        )?;
        let mut sorted = bc.node_indices.clone();
        sorted.sort_unstable();
        sorted.dedup();
        buf.extend_from_slice(&(sorted.len() as u64).to_le_bytes());
        for nid in sorted {
            buf.extend_from_slice(&(nid as u64).to_le_bytes());
        }
    }
    buf.extend_from_slice(&(convection_bcs.len() as u64).to_le_bytes());
    for cb in convection_bcs {
        push_f64_canonical(&mut buf, cb.h_w_m2k, "thermal.conv.h_w_m2k")?;
        push_f64_canonical(&mut buf, cb.t_ambient_c, "thermal.conv.t_ambient_c")?;
        buf.extend_from_slice(&(cb.surface_tris.len() as u64).to_le_bytes());
        for tri in &cb.surface_tris {
            for &nid in tri {
                buf.extend_from_slice(&(nid as u64).to_le_bytes());
            }
        }
    }
    buf.extend_from_slice(&(heat_flux_bcs.len() as u64).to_le_bytes());
    for hb in heat_flux_bcs {
        push_f64_canonical(&mut buf, hb.flux_w_m2, "thermal.flux.flux_w_m2")?;
        buf.extend_from_slice(&(hb.surface_tris.len() as u64).to_le_bytes());
        for tri in &hb.surface_tris {
            for &nid in tri {
                buf.extend_from_slice(&(nid as u64).to_le_bytes());
            }
        }
    }
    Ok(crate::drawing::sha256_hex(&buf))
}

/// Deterministic Schema v3 SHA-256 fingerprint of discrete coupled thermo-mechanical BCs.
#[allow(clippy::too_many_arguments)]
pub fn compute_thermomechanical_discrete_bc_fingerprint_v3(
    thermal_bc_sha256: &str,
    n_dof: usize,
    fixed_nodes: &[usize],
    fixed_dofs: &[(usize, usize)],
    nodal_forces_n: &[(usize, [f64; 3])],
    ref_temp_c: f64,
    alpha_per_k: f64,
    youngs_modulus_mpa: f64,
    poissons_ratio: f64,
    yield_strength_mpa: f64,
) -> Result<String, String> {
    let mut fixed_mask = vec![false; n_dof];
    for &nid in fixed_nodes {
        if 3 * nid + 2 < n_dof {
            fixed_mask[3 * nid] = true;
            fixed_mask[3 * nid + 1] = true;
            fixed_mask[3 * nid + 2] = true;
        }
    }
    for &(nid, axis) in fixed_dofs {
        if axis < 3 && 3 * nid + axis < n_dof {
            fixed_mask[3 * nid + axis] = true;
        }
    }
    let mut rhs = vec![0.0_f64; n_dof];
    for &(nid, f) in nodal_forces_n {
        for (c, &fc) in f.iter().enumerate() {
            if !fc.is_finite() {
                return Err("Nicht-endliche thermo-mechanische Knotenkraft.".into());
            }
            if 3 * nid + c < n_dof && !fixed_mask[3 * nid + c] {
                rhs[3 * nid + c] += fc;
            }
        }
    }
    let mech_bc_sha = compute_discrete_bc_fingerprint_v3(&fixed_mask, &rhs)?;
    let mut buf = Vec::with_capacity(256);
    buf.extend_from_slice(b"hainbuch-thermomechanical-discrete-bc-v3\0");
    push_len_prefixed_bytes(&mut buf, thermal_bc_sha256.as_bytes());
    push_len_prefixed_bytes(&mut buf, mech_bc_sha.as_bytes());
    push_f64_canonical(&mut buf, ref_temp_c, "tm.ref_temp_c")?;
    push_f64_canonical(&mut buf, alpha_per_k, "tm.alpha_per_k")?;
    push_f64_canonical(&mut buf, youngs_modulus_mpa, "tm.youngs_modulus_mpa")?;
    push_f64_canonical(&mut buf, poissons_ratio, "tm.poissons_ratio")?;
    push_f64_canonical(&mut buf, yield_strength_mpa, "tm.yield_strength_mpa")?;
    Ok(crate::drawing::sha256_hex(&buf))
}

/// Deterministic Schema v3 SHA-256 fingerprint of discrete modal BCs (fixed DOFs, lumped masses,
/// elastic constants, density, and mode count).
pub fn compute_modal_discrete_bc_fingerprint_v3(
    fixed_dof: &[bool],
    mass_diag: &[f64],
    e_mpa: f64,
    nu: f64,
    rho_tonne_per_mm3: f64,
    num_modes: usize,
) -> Result<String, String> {
    if fixed_dof.len() != mass_diag.len() {
        return Err(format!(
            "Inkonsistente Modal-BC-Laenge: fixed_dof={} vs mass_diag={}.",
            fixed_dof.len(),
            mass_diag.len()
        ));
    }
    let mut buf = Vec::with_capacity((128 + fixed_dof.len() * 9).min(16 * 1024 * 1024));
    buf.extend_from_slice(b"hainbuch-modal-discrete-bc-v3\0");
    push_f64_canonical(&mut buf, e_mpa, "modal.e_mpa")?;
    push_f64_canonical(&mut buf, nu, "modal.nu")?;
    push_f64_canonical(&mut buf, rho_tonne_per_mm3, "modal.rho_tonne_per_mm3")?;
    buf.extend_from_slice(&(num_modes as u64).to_le_bytes());
    buf.extend_from_slice(&(fixed_dof.len() as u64).to_le_bytes());
    for &is_fix in fixed_dof {
        buf.push(u8::from(is_fix));
    }
    for &m in mass_diag {
        push_f64_canonical(&mut buf, m, "modal.mass_diag")?;
    }
    Ok(crate::drawing::sha256_hex(&buf))
}

/// Deterministic Schema v3 SHA-256 fingerprint of discrete linear buckling BCs (fixed DOFs,
/// nodal load vector, elastic constants, and mode count).
pub fn compute_buckling_discrete_bc_fingerprint_v3(
    n_dof: usize,
    fixed_nodes: &[usize],
    nodal_forces_n: &[(usize, [f64; 3])],
    e_mpa: f64,
    nu: f64,
    num_modes: usize,
) -> Result<String, String> {
    let mut fixed_mask = vec![false; n_dof];
    for &nid in fixed_nodes {
        if 3 * nid + 2 < n_dof {
            fixed_mask[3 * nid] = true;
            fixed_mask[3 * nid + 1] = true;
            fixed_mask[3 * nid + 2] = true;
        }
    }
    let mut rhs = vec![0.0_f64; n_dof];
    for &(nid, f) in nodal_forces_n {
        for (c, &fc) in f.iter().enumerate() {
            if !fc.is_finite() {
                return Err("Nicht-endliche Beul-Knotenkraft.".into());
            }
            if 3 * nid + c < n_dof && !fixed_mask[3 * nid + c] {
                rhs[3 * nid + c] += fc;
            }
        }
    }
    let mech_bc_sha = compute_discrete_bc_fingerprint_v3(&fixed_mask, &rhs)?;
    let mut buf = Vec::with_capacity(160);
    buf.extend_from_slice(b"hainbuch-buckling-discrete-bc-v3\0");
    push_len_prefixed_bytes(&mut buf, mech_bc_sha.as_bytes());
    push_f64_canonical(&mut buf, e_mpa, "buckling.e_mpa")?;
    push_f64_canonical(&mut buf, nu, "buckling.nu")?;
    buf.extend_from_slice(&(num_modes as u64).to_le_bytes());
    Ok(crate::drawing::sha256_hex(&buf))
}

/// Computes the tamper-evident SHA-256 payload digest over ALL solved outputs of a
/// [`crate::fem_physics::ThermalAnalysisResult`].
pub fn compute_thermal_result_payload_sha256(
    res: &crate::fem_physics::ThermalAnalysisResult,
) -> Result<String, String> {
    let mut buf = Vec::with_capacity(
        (256 + res.temperatures_c.len() * 8 + res.element_flux_w_m2.len() * 24)
            .min(16 * 1024 * 1024),
    );
    buf.extend_from_slice(b"hainbuch-thermal-result-payload-v3\0");
    buf.extend_from_slice(&(res.dof_count as u64).to_le_bytes());
    push_f64_canonical(&mut buf, res.min_temp_c, "thermal.min_temp_c")?;
    push_f64_canonical(&mut buf, res.max_temp_c, "thermal.max_temp_c")?;
    push_f64_canonical(
        &mut buf,
        res.max_heat_flux_w_m2,
        "thermal.max_heat_flux_w_m2",
    )?;
    push_f64_canonical(&mut buf, res.relative_residual, "thermal.relative_residual")?;
    buf.extend_from_slice(&(res.applied_dirichlet_nodes as u64).to_le_bytes());
    buf.extend_from_slice(&(res.applied_convection_tris as u64).to_le_bytes());
    buf.extend_from_slice(&(res.applied_heat_flux_tris as u64).to_le_bytes());
    push_f64_canonical(
        &mut buf,
        res.heat_balance_error_rel,
        "thermal.heat_balance_error_rel",
    )?;
    buf.push(match res.balance_status {
        crate::fem_physics::ThermalBalanceStatus::Balanced => 1,
        crate::fem_physics::ThermalBalanceStatus::Warning => 2,
        crate::fem_physics::ThermalBalanceStatus::Imbalanced => 3,
    });
    buf.push(u8::from(res.energy_balance_passed));
    buf.extend_from_slice(&(res.temperatures_c.len() as u64).to_le_bytes());
    for &t in &res.temperatures_c {
        push_f64_canonical(&mut buf, t, "thermal.temperatures_c")?;
    }
    buf.extend_from_slice(&(res.element_flux_w_m2.len() as u64).to_le_bytes());
    for q in &res.element_flux_w_m2 {
        for &c in q {
            push_f64_canonical(&mut buf, c, "thermal.element_flux_w_m2")?;
        }
    }
    if let Some(ref q) = res.quality {
        buf.push(1);
        let q_json = serde_json::to_vec(q)
            .map_err(|e| format!("Thermal-Quality-Serialisierung fehlgeschlagen: {e}"))?;
        push_len_prefixed_bytes(&mut buf, &q_json);
    } else {
        buf.push(0);
    }
    Ok(crate::drawing::sha256_hex(&buf))
}

/// Computes the tamper-evident SHA-256 payload digest over ALL solved outputs of a
/// [`crate::fem_physics::ThermoMechanicalResult`].
pub fn compute_thermomechanical_result_payload_sha256(
    res: &crate::fem_physics::ThermoMechanicalResult,
) -> Result<String, String> {
    let thermal_payload_sha = compute_thermal_result_payload_sha256(&res.thermal)?;
    let mut buf = Vec::with_capacity(
        (256 + res.displacements_mm.len() * 24 + res.element_stress_voigt_mpa.len() * 56)
            .min(16 * 1024 * 1024),
    );
    buf.extend_from_slice(b"hainbuch-thermomechanical-result-payload-v3\0");
    push_len_prefixed_bytes(&mut buf, thermal_payload_sha.as_bytes());
    buf.extend_from_slice(&(res.dof_count as u64).to_le_bytes());
    push_f64_canonical(&mut buf, res.max_displacement_mm, "tm.max_displacement_mm")?;
    push_f64_canonical(&mut buf, res.max_von_mises_mpa, "tm.max_von_mises_mpa")?;
    push_f64_canonical(&mut buf, res.min_safety_factor, "tm.min_safety_factor")?;
    push_f64_canonical(&mut buf, res.relative_residual, "tm.relative_residual")?;
    push_f64_canonical(&mut buf, res.ref_temp_c, "tm.ref_temp_c")?;
    push_f64_canonical(&mut buf, res.alpha_per_k, "tm.alpha_per_k")?;
    buf.extend_from_slice(&(res.displacements_mm.len() as u64).to_le_bytes());
    for u in &res.displacements_mm {
        for &c in u {
            push_f64_canonical(&mut buf, c, "tm.displacements_mm")?;
        }
    }
    buf.extend_from_slice(&(res.element_stress_voigt_mpa.len() as u64).to_le_bytes());
    for sig in &res.element_stress_voigt_mpa {
        for &c in sig {
            push_f64_canonical(&mut buf, c, "tm.element_stress_voigt_mpa")?;
        }
    }
    buf.extend_from_slice(&(res.element_von_mises_mpa.len() as u64).to_le_bytes());
    for &vm in &res.element_von_mises_mpa {
        push_f64_canonical(&mut buf, vm, "tm.element_von_mises_mpa")?;
    }
    if let Some(ref q) = res.quality {
        buf.push(1);
        let q_json = serde_json::to_vec(q)
            .map_err(|e| format!("ThermoMechanical-Quality-Serialisierung fehlgeschlagen: {e}"))?;
        push_len_prefixed_bytes(&mut buf, &q_json);
    } else {
        buf.push(0);
    }
    Ok(crate::drawing::sha256_hex(&buf))
}

/// Computes the tamper-evident SHA-256 payload digest over ALL solved outputs of a
/// [`ModalAnalysisResult`].
pub fn compute_modal_result_payload_sha256(res: &ModalAnalysisResult) -> Result<String, String> {
    let mut buf = Vec::with_capacity(512);
    buf.extend_from_slice(b"hainbuch-modal-result-payload-v3\0");
    let status_json = serde_json::to_vec(&res.status)
        .map_err(|e| format!("Modal-Status-Serialisierung fehlgeschlagen: {e}"))?;
    push_len_prefixed_bytes(&mut buf, &status_json);
    push_len_prefixed_bytes(&mut buf, res.mesher_used.as_bytes());
    buf.extend_from_slice(&(res.num_elements as u64).to_le_bytes());
    buf.extend_from_slice(&(res.num_nodes as u64).to_le_bytes());
    buf.extend_from_slice(&(res.modes.len() as u64).to_le_bytes());
    for m in &res.modes {
        buf.extend_from_slice(&(m.mode_index as u64).to_le_bytes());
        push_f64_canonical(&mut buf, m.frequency_hz, "modal.mode.frequency_hz")?;
        push_f64_canonical(&mut buf, m.omega_rad_s, "modal.mode.omega_rad_s")?;
        buf.extend_from_slice(&(m.vertex_amplitudes.len() as u64).to_le_bytes());
        for &amp in &m.vertex_amplitudes {
            push_f32_canonical(&mut buf, amp, "modal.mode.vertex_amplitudes")?;
        }
    }
    if let Some(ref vf) = res.mode_shape_fields {
        buf.push(1);
        for &v in &vf.bbox_min {
            push_f64_canonical(&mut buf, v, "modal.mode_shape_fields.bbox_min")?;
        }
        for &v in &vf.bbox_max {
            push_f64_canonical(&mut buf, v, "modal.mode_shape_fields.bbox_max")?;
        }
        for &d in &vf.grid_dims {
            buf.extend_from_slice(&(d as u64).to_le_bytes());
        }
        buf.extend_from_slice(&(vf.sample_valid.len() as u64).to_le_bytes());
        for &ok in &vf.sample_valid {
            buf.push(u8::from(ok));
        }
        buf.extend_from_slice(&(vf.mode_vectors.len() as u64).to_le_bytes());
        for mv in &vf.mode_vectors {
            buf.extend_from_slice(&(mv.len() as u64).to_le_bytes());
            for vec3 in mv {
                for &c in vec3 {
                    push_f32_canonical(&mut buf, c, "modal.mode_shape_fields.mode_vectors")?;
                }
            }
        }
        buf.extend_from_slice(&(vf.boundary_degenerate_companions.len() as u64).to_le_bytes());
        for (freq_hz, mv) in &vf.boundary_degenerate_companions {
            push_f64_canonical(
                &mut buf,
                *freq_hz,
                "modal.mode_shape_fields.boundary_companion.freq_hz",
            )?;
            buf.extend_from_slice(&(mv.len() as u64).to_le_bytes());
            for vec3 in mv {
                for &c in vec3 {
                    push_f32_canonical(
                        &mut buf,
                        c,
                        "modal.mode_shape_fields.boundary_companion.vec",
                    )?;
                }
            }
        }
    } else {
        buf.push(0);
    }
    Ok(crate::drawing::sha256_hex(&buf))
}

/// Computes the tamper-evident SHA-256 payload digest over ALL solved outputs of a
/// [`crate::fem_physics::BucklingAnalysisResult`].
pub fn compute_buckling_result_payload_sha256(
    res: &crate::fem_physics::BucklingAnalysisResult,
) -> Result<String, String> {
    let mut buf = Vec::with_capacity(512);
    buf.extend_from_slice(b"hainbuch-buckling-result-payload-v3\0");
    buf.extend_from_slice(&(res.dof_count as u64).to_le_bytes());
    push_f64_canonical(
        &mut buf,
        res.critical_load_factor,
        "buckling.critical_load_factor",
    )?;
    buf.push(u8::from(res.buckling_safe));
    push_f64_canonical(
        &mut buf,
        res.pre_buckling_max_disp_mm,
        "buckling.pre_buckling_max_disp_mm",
    )?;
    push_f64_canonical(
        &mut buf,
        res.max_eigen_residual,
        "buckling.max_eigen_residual",
    )?;
    buf.extend_from_slice(&(res.modes.len() as u64).to_le_bytes());
    for m in &res.modes {
        push_f64_canonical(&mut buf, m.load_factor, "buckling.mode.load_factor")?;
        buf.extend_from_slice(&(m.mode_shape.len() as u64).to_le_bytes());
        for &v in &m.mode_shape {
            push_f64_canonical(&mut buf, v, "buckling.mode.mode_shape")?;
        }
    }
    Ok(crate::drawing::sha256_hex(&buf))
}

/// Computes a deterministic Schema v3 SHA-256 digest binding ALL J2 elastoplastic solver
/// parameters (`E`, `nu`, `sigma_y0`, `E_t`, `H`, `num_load_steps`, `convergence_rel_tol`,
/// `load_factor_schedule`, BCs, `force_n`, `grid_resolution`, `mesh_resolution_mm`, `mesher`).
pub fn compute_elastoplastic_physics_config_fingerprint_v3(
    config: &ElastoplasticFemConfig,
    mesh: &RenderMesh,
    mass_props: &MassProperties,
    registry: Option<&crate::tnp::TnpRegistry>,
) -> Result<String, String> {
    let e_mpa = config.base.material.youngs_modulus_mpa();
    let sy0 = config.effective_yield_stress_mpa();
    if !sy0.is_finite()
        || sy0 <= 0.0
        || !config.tangent_modulus_mpa.is_finite()
        || config.tangent_modulus_mpa < 0.0
        || config.tangent_modulus_mpa >= 0.99 * e_mpa
        || !config.convergence_rel_tol.is_finite()
        || config.convergence_rel_tol <= 0.0
        || config.convergence_rel_tol > 1e-2
    {
        return Err(
            "Ungueltige ElastoplasticFemConfig-Parameter (sigma_y0, tangent_modulus_mpa, convergence_rel_tol)."
                .into(),
        );
    }
    if config.num_load_steps == 0 && config.load_factor_schedule.is_empty() {
        return Err("ElastoplasticFemConfig.num_load_steps muss >= 1 sein.".into());
    }
    let schedule = config.effective_load_schedule();
    if schedule.is_empty() || schedule.len() > 64 || schedule.iter().any(|&l| !l.is_finite()) {
        return Err("Ungueltiger ElastoplasticFemConfig.load_factor_schedule.".into());
    }
    let bc_sha = compute_fem_bc_provenance_fingerprint_v2(&config.base, mesh, registry)?;
    let mesh_res_mm = compute_gmsh_clmax(
        mass_props.bbox_min,
        mass_props.bbox_max,
        config.base.grid_resolution,
    );
    if !mesh_res_mm.is_finite() {
        return Err("Nicht-endliche mesh_resolution_mm in ElastoplasticFemConfig.".into());
    }
    #[derive(Serialize)]
    struct Payload<'a> {
        schema: &'static str,
        solver_kind: MultiPhysicsSolverKind,
        base_bc_sha256: &'a str,
        youngs_modulus_mpa: f64,
        poissons_ratio: f64,
        yield_stress_mpa: f64,
        tangent_modulus_mpa: f64,
        hardening_modulus_mpa: f64,
        num_load_steps: usize,
        convergence_rel_tol: f64,
        load_factor_schedule: Vec<f64>,
        mesh_resolution_mm: f64,
        grid_resolution: usize,
        mesher: FemMesherKind,
    }
    let payload = Payload {
        schema: "hainbuch-multiphysics-config-v3",
        solver_kind: MultiPhysicsSolverKind::Elastoplastic,
        base_bc_sha256: &bc_sha,
        youngs_modulus_mpa: norm_f64_zero(e_mpa),
        poissons_ratio: norm_f64_zero(config.base.material.poissons_ratio()),
        yield_stress_mpa: norm_f64_zero(sy0),
        tangent_modulus_mpa: norm_f64_zero(config.tangent_modulus_mpa),
        hardening_modulus_mpa: norm_f64_zero(config.hardening_modulus_mpa()),
        num_load_steps: config.num_load_steps,
        convergence_rel_tol: norm_f64_zero(config.convergence_rel_tol),
        load_factor_schedule: schedule.into_iter().map(norm_f64_zero).collect(),
        mesh_resolution_mm: norm_f64_zero(mesh_res_mm),
        grid_resolution: config.base.grid_resolution,
        mesher: config.base.mesher,
    };
    let mut out = String::with_capacity(512);
    let canon = crate::cache::canonical_serde::to_canonical_value(&payload)
        .map_err(|e| format!("Elastoplastic-Config-Serialisierung fehlgeschlagen: {e}"))?;
    crate::cache::write_canonical_json(&canon, &mut out);
    Ok(crate::drawing::sha256_hex(out.as_bytes()))
}

/// Computes a deterministic Schema v3 SHA-256 digest binding ALL `NLGEOM` solver parameters
/// (`num_load_steps`, `convergence_rel_tol`, BCs, `force_n`, `grid_resolution`, `mesh_resolution_mm`).
pub fn compute_nlgeom_physics_config_fingerprint_v3(
    config: &NlgeomFemConfig,
    mesh: &RenderMesh,
    mass_props: &MassProperties,
    registry: Option<&crate::tnp::TnpRegistry>,
) -> Result<String, String> {
    if config.num_load_steps == 0
        || !config.convergence_rel_tol.is_finite()
        || config.convergence_rel_tol <= 0.0
        || config.convergence_rel_tol > 1e-2
    {
        return Err(
            "Ungueltige NlgeomFemConfig-Parameter (num_load_steps >= 1, convergence_rel_tol in (0, 1e-2])."
                .into(),
        );
    }
    let bc_sha = compute_fem_bc_provenance_fingerprint_v2(&config.base, mesh, registry)?;
    let mesh_res_mm = compute_gmsh_clmax(
        mass_props.bbox_min,
        mass_props.bbox_max,
        config.base.grid_resolution,
    );
    if !mesh_res_mm.is_finite() {
        return Err("Nicht-endliche mesh_resolution_mm in NlgeomFemConfig.".into());
    }
    #[derive(Serialize)]
    struct Payload<'a> {
        schema: &'static str,
        solver_kind: MultiPhysicsSolverKind,
        base_bc_sha256: &'a str,
        num_load_steps: usize,
        effective_load_steps: usize,
        convergence_rel_tol: f64,
        mesh_resolution_mm: f64,
        grid_resolution: usize,
        mesher: FemMesherKind,
    }
    let payload = Payload {
        schema: "hainbuch-multiphysics-config-v3",
        solver_kind: MultiPhysicsSolverKind::Nlgeom,
        base_bc_sha256: &bc_sha,
        num_load_steps: config.num_load_steps,
        effective_load_steps: config.num_load_steps.clamp(1, 24),
        convergence_rel_tol: norm_f64_zero(config.convergence_rel_tol),
        mesh_resolution_mm: norm_f64_zero(mesh_res_mm),
        grid_resolution: config.base.grid_resolution,
        mesher: config.base.mesher,
    };
    let mut out = String::with_capacity(384);
    let canon = crate::cache::canonical_serde::to_canonical_value(&payload)
        .map_err(|e| format!("NLGEOM-Config-Serialisierung fehlgeschlagen: {e}"))?;
    crate::cache::write_canonical_json(&canon, &mut out);
    Ok(crate::drawing::sha256_hex(out.as_bytes()))
}

/// Computes a deterministic Schema v3 SHA-256 digest binding ALL multi-body contact parameters
/// (`contact_mode` incl. `friction_mu`, `contact_normal_a_to_b`, `contact_tolerance_mm`,
/// `contact_area_mm2`, `bolt_pretension_n`, `interface_pretensions`, `penalty_scale`, `force_n`,
/// `fixed_body_index`, `loaded_body_index`, BCs) AND every participating body's `(B-Rep, mesh,
/// material, world_transform_4x4, provenance_trust)` from `snapshot`.
pub fn compute_contact_physics_config_fingerprint_v3(
    config: &MultiBodyContactFemConfig,
    snapshot: &MultiBodyContactSnapshot,
) -> Result<String, String> {
    if !config.contact_tolerance_mm.is_finite() || config.contact_tolerance_mm <= 0.0 {
        return Err(
            "MultiBodyContactFemConfig.contact_tolerance_mm muss endlich und > 0 sein.".into(),
        );
    }
    if !config.contact_area_mm2.is_finite() || config.contact_area_mm2 < 0.0 {
        return Err(
            "MultiBodyContactFemConfig.contact_area_mm2 muss endlich und >= 0 sein.".into(),
        );
    }
    if !config.bolt_pretension_n.is_finite() || config.bolt_pretension_n < 0.0 {
        return Err(
            "MultiBodyContactFemConfig.bolt_pretension_n muss endlich und >= 0 sein.".into(),
        );
    }
    if !config.penalty_scale.is_finite() || !(10.0..=1e6).contains(&config.penalty_scale) {
        return Err("MultiBodyContactFemConfig.penalty_scale muss in [10, 1e6] liegen.".into());
    }
    if !config.contact_normal_a_to_b.iter().all(|v| v.is_finite()) {
        return Err(
            "MultiBodyContactFemConfig.contact_normal_a_to_b enthaelt nicht-endliche Werte.".into(),
        );
    }
    if let crate::fem_physics::ContactMode::FrictionalCompressionOnly { friction_mu } =
        config.contact_mode
    {
        if !friction_mu.is_finite() || friction_mu < 0.0 {
            return Err("MultiBodyContactFemConfig friction_mu muss endlich und >= 0 sein.".into());
        }
    }
    if !config.base.force_n.iter().all(|v| v.is_finite()) {
        return Err("MultiBodyContactFemConfig.base.force_n enthaelt nicht-endliche Werte.".into());
    }
    if config.fixed_body_index >= snapshot.body_count()
        || config.loaded_body_index >= snapshot.body_count()
    {
        return Err("MultiBodyContactFemConfig fixed/loaded body index out of bounds.".into());
    }
    #[derive(Serialize)]
    struct Payload<'a> {
        schema: &'static str,
        solver_kind: MultiPhysicsSolverKind,
        composite_model_hash: &'a str,
        composite_brep_sha256: &'a str,
        composite_geometry_sha256: &'a str,
        composite_material_sha256: &'a str,
        aggregate_provenance_trust: MeshProvenanceTrust,
        bodies: Vec<ContactBodyBindingSummary>,
        fixed_side: BoundarySide,
        load_side: BoundarySide,
        fixed_face_ids: &'a [u32],
        load_face_ids: &'a [u32],
        force_n: [f64; 3],
        grid_resolution: usize,
        mesher: FemMesherKind,
        contact_mode: crate::fem_physics::ContactMode,
        contact_normal_a_to_b: [f64; 3],
        contact_tolerance_mm: f64,
        contact_area_mm2: f64,
        bolt_pretension_n: f64,
        interface_pretensions: &'a [crate::fem_physics::InterfaceBoltPretension],
        fixed_body_index: usize,
        loaded_body_index: usize,
        penalty_scale: f64,
    }
    let payload = Payload {
        schema: "hainbuch-multiphysics-contact-config-v3",
        solver_kind: MultiPhysicsSolverKind::MultibodyContact,
        composite_model_hash: snapshot.composite_model_hash(),
        composite_brep_sha256: snapshot.composite_brep_sha256(),
        composite_geometry_sha256: snapshot.composite_geometry_sha256(),
        composite_material_sha256: snapshot.composite_material_sha256(),
        aggregate_provenance_trust: snapshot.aggregate_provenance_trust(),
        bodies: snapshot.body_bindings(),
        fixed_side: config.base.fixed_side,
        load_side: config.base.load_side,
        fixed_face_ids: &config.base.fixed_face_ids,
        load_face_ids: &config.base.load_face_ids,
        force_n: config.base.force_n.map(norm_f64_zero),
        grid_resolution: config.base.grid_resolution,
        mesher: config.base.mesher,
        contact_mode: config.contact_mode,
        contact_normal_a_to_b: config.contact_normal_a_to_b.map(norm_f64_zero),
        contact_tolerance_mm: norm_f64_zero(config.contact_tolerance_mm),
        contact_area_mm2: norm_f64_zero(config.contact_area_mm2),
        bolt_pretension_n: norm_f64_zero(config.bolt_pretension_n),
        interface_pretensions: &config.interface_pretensions,
        fixed_body_index: config.fixed_body_index,
        loaded_body_index: config.loaded_body_index,
        penalty_scale: norm_f64_zero(config.penalty_scale),
    };
    let mut out = String::with_capacity(1024);
    let canon = crate::cache::canonical_serde::to_canonical_value(&payload)
        .map_err(|e| format!("Contact-Config-Serialisierung fehlgeschlagen: {e}"))?;
    crate::cache::write_canonical_json(&canon, &mut out);
    Ok(crate::drawing::sha256_hex(out.as_bytes()))
}

/// Deterministic Schema v3 SHA-256 fingerprint of discrete J2 elastoplastic BCs, hardening curve,
/// load schedule, and tolerances right before assembly/solve.
#[allow(clippy::too_many_arguments)]
pub fn compute_elastoplastic_discrete_bc_fingerprint_v3(
    n_dof: usize,
    fixed_nodes: &[usize],
    fixed_dofs: &[(usize, usize)],
    nodal_forces_n: &[(usize, [f64; 3])],
    e_mpa: f64,
    nu: f64,
    yield_stress_mpa: f64,
    tangent_modulus_mpa: f64,
    load_schedule: &[f64],
    rel_tol: f64,
) -> Result<String, String> {
    let mut fixed_mask = vec![false; n_dof];
    for &nid in fixed_nodes {
        if 3 * nid + 2 < n_dof {
            fixed_mask[3 * nid] = true;
            fixed_mask[3 * nid + 1] = true;
            fixed_mask[3 * nid + 2] = true;
        }
    }
    for &(nid, axis) in fixed_dofs {
        if axis < 3 && 3 * nid + axis < n_dof {
            fixed_mask[3 * nid + axis] = true;
        }
    }
    let mut rhs = vec![0.0_f64; n_dof];
    for &(nid, f) in nodal_forces_n {
        for (c, &fc) in f.iter().enumerate() {
            if !fc.is_finite() {
                return Err("Nicht-endliche Elastoplastic-Knotenkraft.".into());
            }
            if 3 * nid + c < n_dof && !fixed_mask[3 * nid + c] {
                rhs[3 * nid + c] += fc;
            }
        }
    }
    let mech_bc_sha = compute_discrete_bc_fingerprint_v3(&fixed_mask, &rhs)?;
    let mut buf = Vec::with_capacity(256 + load_schedule.len() * 8);
    buf.extend_from_slice(b"hainbuch-elastoplastic-discrete-bc-v3\0");
    push_len_prefixed_bytes(&mut buf, mech_bc_sha.as_bytes());
    push_f64_canonical(&mut buf, e_mpa, "ep.e_mpa")?;
    push_f64_canonical(&mut buf, nu, "ep.nu")?;
    push_f64_canonical(&mut buf, yield_stress_mpa, "ep.yield_stress_mpa")?;
    push_f64_canonical(&mut buf, tangent_modulus_mpa, "ep.tangent_modulus_mpa")?;
    push_f64_canonical(&mut buf, rel_tol, "ep.rel_tol")?;
    buf.extend_from_slice(&(load_schedule.len() as u64).to_le_bytes());
    for &lam in load_schedule {
        push_f64_canonical(&mut buf, lam, "ep.load_schedule")?;
    }
    Ok(crate::drawing::sha256_hex(&buf))
}

/// Deterministic Schema v3 SHA-256 fingerprint of discrete `NLGEOM` BCs, elastic constants, and load steps.
#[allow(clippy::too_many_arguments)]
pub fn compute_nlgeom_discrete_bc_fingerprint_v3(
    n_dof: usize,
    fixed_nodes: &[usize],
    fixed_dofs: &[(usize, usize)],
    nodal_forces_n: &[(usize, [f64; 3])],
    e_mpa: f64,
    nu: f64,
    num_load_steps: usize,
    rel_tol: f64,
) -> Result<String, String> {
    let mut fixed_mask = vec![false; n_dof];
    for &nid in fixed_nodes {
        if 3 * nid + 2 < n_dof {
            fixed_mask[3 * nid] = true;
            fixed_mask[3 * nid + 1] = true;
            fixed_mask[3 * nid + 2] = true;
        }
    }
    for &(nid, axis) in fixed_dofs {
        if axis < 3 && 3 * nid + axis < n_dof {
            fixed_mask[3 * nid + axis] = true;
        }
    }
    let mut rhs = vec![0.0_f64; n_dof];
    for &(nid, f) in nodal_forces_n {
        for (c, &fc) in f.iter().enumerate() {
            if !fc.is_finite() {
                return Err("Nicht-endliche NLGEOM-Knotenkraft.".into());
            }
            if 3 * nid + c < n_dof && !fixed_mask[3 * nid + c] {
                rhs[3 * nid + c] += fc;
            }
        }
    }
    let mech_bc_sha = compute_discrete_bc_fingerprint_v3(&fixed_mask, &rhs)?;
    let mut buf = Vec::with_capacity(192);
    buf.extend_from_slice(b"hainbuch-nlgeom-discrete-bc-v3\0");
    push_len_prefixed_bytes(&mut buf, mech_bc_sha.as_bytes());
    push_f64_canonical(&mut buf, e_mpa, "nlgeom.e_mpa")?;
    push_f64_canonical(&mut buf, nu, "nlgeom.nu")?;
    buf.extend_from_slice(&(num_load_steps as u64).to_le_bytes());
    push_f64_canonical(&mut buf, rel_tol, "nlgeom.rel_tol")?;
    Ok(crate::drawing::sha256_hex(&buf))
}

/// Deterministic Schema v3 SHA-256 fingerprint across ALL bodies' discrete Tet4 volume meshes.
pub fn compute_multibody_volume_mesh_fingerprint_v3(
    tag: &str,
    bodies: &[crate::fem_physics::ContactBodyMesh],
) -> Result<String, String> {
    let mut buf = Vec::with_capacity(bodies.len() * 128);
    buf.extend_from_slice(b"hainbuch-multibody-volume-mesh-v3\0");
    push_len_prefixed_bytes(&mut buf, tag.as_bytes());
    buf.extend_from_slice(&(bodies.len() as u64).to_le_bytes());
    for (idx, body) in bodies.iter().enumerate() {
        let body_sha = compute_volume_mesh_fingerprint_v3(
            &format!("{tag}-body-{idx}-{}", body.name),
            &body.nodes_mm,
            &body.tets,
        )?;
        push_len_prefixed_bytes(&mut buf, body.name.as_bytes());
        push_len_prefixed_bytes(&mut buf, body_sha.as_bytes());
        push_f64_canonical(&mut buf, body.youngs_modulus_mpa, "contact.body.e_mpa")?;
        push_f64_canonical(&mut buf, body.poissons_ratio, "contact.body.nu")?;
        push_f64_canonical(&mut buf, body.yield_strength_mpa, "contact.body.sy_mpa")?;
    }
    Ok(crate::drawing::sha256_hex(&buf))
}

/// Deterministic Schema v3 SHA-256 fingerprint of discrete multi-body contact BCs, loads, friction,
/// tolerance, bolt pretensions, and penalty stiffness scale.
#[allow(clippy::too_many_arguments)]
pub fn compute_multibody_contact_discrete_bc_fingerprint_v3(
    contact_mode: crate::fem_physics::ContactMode,
    contact_normal_a_to_b: [f64; 3],
    contact_tolerance_mm: f64,
    contact_area_mm2: f64,
    bolt_pretension_n: f64,
    interface_pretensions: &[crate::fem_physics::InterfaceBoltPretension],
    penalty_scale: f64,
    fixed_body_index: usize,
    loaded_body_index: usize,
    fixed_nodes: &[usize],
    nodal_forces_n: &[(usize, [f64; 3])],
) -> Result<String, String> {
    let mut buf = Vec::with_capacity(512 + fixed_nodes.len() * 8 + nodal_forces_n.len() * 32);
    buf.extend_from_slice(b"hainbuch-multibody-contact-discrete-bc-v3\0");
    match contact_mode {
        crate::fem_physics::ContactMode::Bonded => buf.push(1),
        crate::fem_physics::ContactMode::FrictionlessCompressionOnly => buf.push(2),
        crate::fem_physics::ContactMode::FrictionalCompressionOnly { friction_mu } => {
            buf.push(3);
            push_f64_canonical(&mut buf, friction_mu, "contact.friction_mu")?;
        }
    }
    for &c in &contact_normal_a_to_b {
        push_f64_canonical(&mut buf, c, "contact.normal")?;
    }
    push_f64_canonical(&mut buf, contact_tolerance_mm, "contact.tolerance_mm")?;
    push_f64_canonical(&mut buf, contact_area_mm2, "contact.area_mm2")?;
    push_f64_canonical(&mut buf, bolt_pretension_n, "contact.bolt_pretension_n")?;
    push_f64_canonical(&mut buf, penalty_scale, "contact.penalty_scale")?;
    buf.extend_from_slice(&(interface_pretensions.len() as u64).to_le_bytes());
    for ip in interface_pretensions {
        buf.extend_from_slice(&(ip.body_a_index as u64).to_le_bytes());
        buf.extend_from_slice(&(ip.body_b_index as u64).to_le_bytes());
        push_f64_canonical(&mut buf, ip.pretension_n, "contact.iface_pretension_n")?;
    }
    buf.extend_from_slice(&(fixed_body_index as u64).to_le_bytes());
    buf.extend_from_slice(&(loaded_body_index as u64).to_le_bytes());
    let mut fix_sorted = fixed_nodes.to_vec();
    fix_sorted.sort_unstable();
    fix_sorted.dedup();
    buf.extend_from_slice(&(fix_sorted.len() as u64).to_le_bytes());
    for nid in fix_sorted {
        buf.extend_from_slice(&(nid as u64).to_le_bytes());
    }
    buf.extend_from_slice(&(nodal_forces_n.len() as u64).to_le_bytes());
    for &(nid, f) in nodal_forces_n {
        buf.extend_from_slice(&(nid as u64).to_le_bytes());
        for &fc in &f {
            push_f64_canonical(&mut buf, fc, "contact.nodal_force")?;
        }
    }
    Ok(crate::drawing::sha256_hex(&buf))
}

/// Computes the tamper-evident SHA-256 payload digest over ALL solved outputs of an
/// [`crate::fem_physics::ElastoplasticResult`].
pub fn compute_elastoplastic_result_payload_sha256(
    res: &crate::fem_physics::ElastoplasticResult,
) -> Result<String, String> {
    let mut buf = Vec::with_capacity(
        (256 + res.displacements_mm.len() * 24 + res.element_von_mises_mpa.len() * 16)
            .min(16 * 1024 * 1024),
    );
    buf.extend_from_slice(b"hainbuch-elastoplastic-result-payload-v3\0");
    buf.extend_from_slice(&(res.dof_count as u64).to_le_bytes());
    buf.push(u8::from(res.converged));
    buf.extend_from_slice(&(res.total_newton_iterations as u64).to_le_bytes());
    buf.extend_from_slice(&(res.yielded_element_count as u64).to_le_bytes());
    buf.extend_from_slice(&(res.total_element_count as u64).to_le_bytes());
    push_f64_canonical(&mut buf, res.max_displacement_mm, "ep.max_displacement_mm")?;
    push_f64_canonical(&mut buf, res.max_von_mises_mpa, "ep.max_von_mises_mpa")?;
    push_f64_canonical(
        &mut buf,
        res.max_equiv_plastic_strain,
        "ep.max_equiv_plastic_strain",
    )?;
    push_f64_canonical(
        &mut buf,
        res.equilibrium_error_rel,
        "ep.equilibrium_error_rel",
    )?;
    push_f64_canonical(
        &mut buf,
        res.elastic_strain_energy_mj,
        "ep.elastic_strain_energy_mj",
    )?;
    push_f64_canonical(
        &mut buf,
        res.plastic_dissipation_mj,
        "ep.plastic_dissipation_mj",
    )?;
    push_f64_canonical(&mut buf, res.incremental_work_mj, "ep.incremental_work_mj")?;
    buf.extend_from_slice(&(res.load_disp_curve.len() as u64).to_le_bytes());
    for &(lam, d) in &res.load_disp_curve {
        push_f64_canonical(&mut buf, lam, "ep.curve.lam")?;
        push_f64_canonical(&mut buf, d, "ep.curve.disp")?;
    }
    buf.extend_from_slice(&(res.max_residual_history.len() as u64).to_le_bytes());
    for &r in &res.max_residual_history {
        push_f64_canonical(&mut buf, r, "ep.res_hist")?;
    }
    buf.extend_from_slice(&(res.displacements_mm.len() as u64).to_le_bytes());
    for u in &res.displacements_mm {
        for &c in u {
            push_f64_canonical(&mut buf, c, "ep.displacements_mm")?;
        }
    }
    buf.extend_from_slice(&(res.element_von_mises_mpa.len() as u64).to_le_bytes());
    for &vm in &res.element_von_mises_mpa {
        push_f64_canonical(&mut buf, vm, "ep.element_von_mises_mpa")?;
    }
    buf.extend_from_slice(&(res.element_equiv_plastic_strain.len() as u64).to_le_bytes());
    for &ep in &res.element_equiv_plastic_strain {
        push_f64_canonical(&mut buf, ep, "ep.element_equiv_plastic_strain")?;
    }
    Ok(crate::drawing::sha256_hex(&buf))
}

/// Computes the tamper-evident SHA-256 payload digest over ALL solved outputs of a
/// [`crate::fem_physics::MultiBodyContactResult`].
pub fn compute_multibody_contact_result_payload_sha256(
    res: &crate::fem_physics::MultiBodyContactResult,
) -> Result<String, String> {
    let mut buf = Vec::with_capacity(256);
    buf.extend_from_slice(b"hainbuch-contact2-result-payload-v3\0");
    buf.extend_from_slice(&(res.dof_count as u64).to_le_bytes());
    buf.extend_from_slice(&(res.total_candidate_pairs as u64).to_le_bytes());
    buf.extend_from_slice(&(res.active_contact_pairs as u64).to_le_bytes());
    buf.extend_from_slice(&(res.open_contact_pairs as u64).to_le_bytes());
    buf.extend_from_slice(&(res.sliding_contact_pairs as u64).to_le_bytes());
    buf.extend_from_slice(&(res.active_set_iterations as u64).to_le_bytes());
    buf.push(u8::from(res.converged));
    push_f64_canonical(
        &mut buf,
        res.transmitted_normal_force_n,
        "contact.transmitted_normal_force_n",
    )?;
    push_f64_canonical(
        &mut buf,
        res.transmitted_tangential_force_n,
        "contact.transmitted_tangential_force_n",
    )?;
    push_f64_canonical(
        &mut buf,
        res.mean_contact_pressure_mpa,
        "contact.mean_contact_pressure_mpa",
    )?;
    push_f64_canonical(
        &mut buf,
        res.max_contact_pressure_mpa,
        "contact.max_contact_pressure_mpa",
    )?;
    push_f64_canonical(
        &mut buf,
        res.max_displacement_mm,
        "contact.max_displacement_mm",
    )?;
    push_f64_canonical(&mut buf, res.max_von_mises_mpa, "contact.max_von_mises_mpa")?;
    push_f64_canonical(
        &mut buf,
        res.equilibrium_error_rel,
        "contact.equilibrium_error_rel",
    )?;
    push_f64_canonical(
        &mut buf,
        res.solver_residual_rel,
        "contact.solver_residual_rel",
    )?;
    push_f64_canonical(
        &mut buf,
        res.max_coulomb_violation_n,
        "contact.max_coulomb_violation_n",
    )?;
    push_f64_canonical(
        &mut buf,
        res.max_tension_contact_force_n,
        "contact.max_tension_contact_force_n",
    )?;
    push_f64_canonical(&mut buf, res.strain_energy_mj, "contact.strain_energy_mj")?;
    push_len_prefixed_bytes(&mut buf, res.contact_history_model.as_bytes());
    buf.push(u8::from(res.path_history_supported));
    buf.extend_from_slice(&(res.contact_model_caveats.len() as u64).to_le_bytes());
    for caveat in &res.contact_model_caveats {
        push_len_prefixed_bytes(&mut buf, caveat.id.as_bytes());
        push_len_prefixed_bytes(&mut buf, caveat.summary.as_bytes());
    }
    Ok(crate::drawing::sha256_hex(&buf))
}

/// Computes the tamper-evident SHA-256 payload digest over ALL solved outputs of an
/// [`crate::fem_physics::NBodyContactResult`].
pub fn compute_nbody_contact_result_payload_sha256(
    res: &crate::fem_physics::NBodyContactResult,
) -> Result<String, String> {
    let mut buf = Vec::with_capacity(384 + res.interfaces.len() * 128);
    buf.extend_from_slice(b"hainbuch-contactn-result-payload-v3\0");
    buf.extend_from_slice(&(res.body_count as u64).to_le_bytes());
    buf.extend_from_slice(&(res.interface_count as u64).to_le_bytes());
    buf.extend_from_slice(&(res.dof_count as u64).to_le_bytes());
    buf.extend_from_slice(&(res.total_candidate_pairs as u64).to_le_bytes());
    buf.extend_from_slice(&(res.total_active_pairs as u64).to_le_bytes());
    buf.extend_from_slice(&(res.total_open_pairs as u64).to_le_bytes());
    buf.extend_from_slice(&(res.total_sliding_pairs as u64).to_le_bytes());
    buf.extend_from_slice(&(res.active_set_iterations as u64).to_le_bytes());
    buf.push(u8::from(res.converged));
    push_f64_canonical(
        &mut buf,
        res.total_transmitted_normal_force_n,
        "ncontact.total_fn",
    )?;
    push_f64_canonical(
        &mut buf,
        res.total_transmitted_tangential_force_n,
        "ncontact.total_ft",
    )?;
    push_f64_canonical(&mut buf, res.max_contact_pressure_mpa, "ncontact.max_p")?;
    push_f64_canonical(&mut buf, res.max_displacement_mm, "ncontact.max_u")?;
    push_f64_canonical(&mut buf, res.max_von_mises_mpa, "ncontact.max_vm")?;
    push_f64_canonical(&mut buf, res.equilibrium_error_rel, "ncontact.eq_err")?;
    push_f64_canonical(&mut buf, res.solver_residual_rel, "ncontact.sol_res")?;
    push_f64_canonical(&mut buf, res.max_coulomb_violation_n, "ncontact.coulomb_v")?;
    push_f64_canonical(
        &mut buf,
        res.max_tension_contact_force_n,
        "ncontact.tension_v",
    )?;
    push_f64_canonical(&mut buf, res.strain_energy_mj, "ncontact.strain_e")?;
    buf.extend_from_slice(&(res.interfaces.len() as u64).to_le_bytes());
    for iface in &res.interfaces {
        buf.extend_from_slice(&(iface.body_a_index as u64).to_le_bytes());
        buf.extend_from_slice(&(iface.body_b_index as u64).to_le_bytes());
        push_len_prefixed_bytes(&mut buf, iface.body_a_name.as_bytes());
        push_len_prefixed_bytes(&mut buf, iface.body_b_name.as_bytes());
        for &c in &iface.normal_a_to_b {
            push_f64_canonical(&mut buf, c, "ncontact.iface.normal")?;
        }
        buf.extend_from_slice(&(iface.candidate_pairs as u64).to_le_bytes());
        buf.extend_from_slice(&(iface.active_pairs as u64).to_le_bytes());
        buf.extend_from_slice(&(iface.sliding_pairs as u64).to_le_bytes());
        push_f64_canonical(&mut buf, iface.normal_force_n, "ncontact.iface.fn")?;
        push_f64_canonical(&mut buf, iface.tangential_force_n, "ncontact.iface.ft")?;
    }
    push_len_prefixed_bytes(&mut buf, res.contact_history_model.as_bytes());
    buf.push(u8::from(res.path_history_supported));
    buf.extend_from_slice(&(res.contact_model_caveats.len() as u64).to_le_bytes());
    for caveat in &res.contact_model_caveats {
        push_len_prefixed_bytes(&mut buf, caveat.id.as_bytes());
        push_len_prefixed_bytes(&mut buf, caveat.summary.as_bytes());
    }
    Ok(crate::drawing::sha256_hex(&buf))
}

/// Computes the tamper-evident SHA-256 payload digest over ALL solved outputs of an
/// [`crate::fem_physics::NlgeomResult`].
pub fn compute_nlgeom_result_payload_sha256(
    res: &crate::fem_physics::NlgeomResult,
) -> Result<String, String> {
    let mut buf = Vec::with_capacity(
        (256 + res.displacements_mm.len() * 24 + res.element_cauchy_von_mises_mpa.len() * 8)
            .min(16 * 1024 * 1024),
    );
    buf.extend_from_slice(b"hainbuch-nlgeom-result-payload-v3\0");
    buf.extend_from_slice(&(res.dof_count as u64).to_le_bytes());
    buf.push(u8::from(res.converged));
    buf.extend_from_slice(&(res.total_newton_iterations as u64).to_le_bytes());
    push_f64_canonical(&mut buf, res.max_displacement_mm, "nlgeom.max_u")?;
    push_f64_canonical(&mut buf, res.linear_max_displacement_mm, "nlgeom.lin_max_u")?;
    if res.geometric_stiffening_ratio.is_nan() {
        buf.push(0);
    } else {
        buf.push(1);
        push_f64_canonical(&mut buf, res.geometric_stiffening_ratio, "nlgeom.stiff")?;
    }
    push_f64_canonical(&mut buf, res.max_cauchy_von_mises_mpa, "nlgeom.max_vm")?;
    push_f64_canonical(&mut buf, res.equilibrium_error_rel, "nlgeom.eq_err")?;
    push_f64_canonical(&mut buf, res.strain_energy_mj, "nlgeom.strain_e")?;
    push_f64_canonical(&mut buf, res.min_det_f, "nlgeom.min_det_f")?;
    push_f64_canonical(&mut buf, res.max_green_lagrange_strain, "nlgeom.max_gl")?;
    buf.extend_from_slice(&(res.load_disp_curve.len() as u64).to_le_bytes());
    for &(lam, d) in &res.load_disp_curve {
        push_f64_canonical(&mut buf, lam, "nlgeom.curve.lam")?;
        push_f64_canonical(&mut buf, d, "nlgeom.curve.disp")?;
    }
    buf.extend_from_slice(&(res.displacements_mm.len() as u64).to_le_bytes());
    for u in &res.displacements_mm {
        for &c in u {
            push_f64_canonical(&mut buf, c, "nlgeom.displacements_mm")?;
        }
    }
    buf.extend_from_slice(&(res.element_cauchy_von_mises_mpa.len() as u64).to_le_bytes());
    for &vm in &res.element_cauchy_von_mises_mpa {
        push_f64_canonical(&mut buf, vm, "nlgeom.element_cauchy_vm")?;
    }
    Ok(crate::drawing::sha256_hex(&buf))
}

/// Computes a deterministic SHA-256 payload digest over an exploratory solver output.
pub fn compute_exploratory_result_payload_sha256<T: Serialize>(
    solver_kind: MultiPhysicsSolverKind,
    result: &T,
) -> Result<String, String> {
    #[derive(Serialize)]
    struct Payload<'a, T: Serialize> {
        schema: &'static str,
        solver_kind: MultiPhysicsSolverKind,
        result: &'a T,
    }
    let p = Payload {
        schema: "hainbuch-exploratory-multiphysics-payload-v3",
        solver_kind,
        result,
    };
    let mut out = String::with_capacity(512);
    let canon = crate::cache::canonical_serde::to_canonical_value(&p)
        .map_err(|e| format!("Exploratory-Payload-Serialisierung fehlgeschlagen: {e}"))?;
    crate::cache::write_canonical_json(&canon, &mut out);
    Ok(crate::drawing::sha256_hex(out.as_bytes()))
}

#[allow(clippy::too_many_arguments)]
fn compute_multiphysics_certificate_digest_v3(
    schema_version: u32,
    solver_kind: MultiPhysicsSolverKind,
    release_binding_supported: bool,
    release_classification: MultiPhysicsReleaseClassification,
    engine_version: &str,
    occt_version: &str,
    mesher_used: &str,
    model_hash: Option<&str>,
    brep_solid_sha256: &str,
    geometry_mesh_sha256: &str,
    material_fingerprint_sha256: &str,
    tnp_registry_sha256: &str,
    physics_config_sha256: &str,
    discrete_volume_mesh_sha256: Option<&str>,
    discrete_bc_sha256: Option<&str>,
    result_payload_sha256: &str,
    validation_level: crate::evidence::ValidationLevel,
    provenance_trust: Option<MeshProvenanceTrust>,
) -> Result<String, String> {
    #[derive(Serialize)]
    struct CanonicalMpCert<'a> {
        schema_version: u32,
        solver_kind: MultiPhysicsSolverKind,
        release_binding_supported: bool,
        release_classification: MultiPhysicsReleaseClassification,
        engine_version: &'a str,
        occt_version: &'a str,
        mesher_used: &'a str,
        model_hash: Option<&'a str>,
        brep_solid_sha256: &'a str,
        geometry_mesh_sha256: &'a str,
        material_fingerprint_sha256: &'a str,
        tnp_registry_sha256: &'a str,
        physics_config_sha256: &'a str,
        discrete_volume_mesh_sha256: Option<&'a str>,
        discrete_bc_sha256: Option<&'a str>,
        result_payload_sha256: &'a str,
        validation_level: crate::evidence::ValidationLevel,
        provenance_trust: Option<MeshProvenanceTrust>,
    }
    let payload = CanonicalMpCert {
        schema_version,
        solver_kind,
        release_binding_supported,
        release_classification,
        engine_version,
        occt_version,
        mesher_used,
        model_hash,
        brep_solid_sha256,
        geometry_mesh_sha256,
        material_fingerprint_sha256,
        tnp_registry_sha256,
        physics_config_sha256,
        discrete_volume_mesh_sha256,
        discrete_bc_sha256,
        result_payload_sha256,
        validation_level,
        provenance_trust,
    };
    let mut out = String::with_capacity(896);
    let canon = crate::cache::canonical_serde::to_canonical_value(&payload)
        .map_err(|e| format!("MultiPhysics-Zertifikats-Serialisierung fehlgeschlagen: {e}"))?;
    crate::cache::write_canonical_json(&canon, &mut out);
    Ok(crate::drawing::sha256_hex(out.as_bytes()))
}

#[allow(clippy::too_many_arguments)]
fn capture_presolve_multiphysics_proof(
    solid: &BrepSolid,
    mesh: &RenderMesh,
    mass_props: &MassProperties,
    material: MaterialKind,
    registry: Option<&crate::tnp::TnpRegistry>,
    physics_config_sha256: String,
    binding: Option<&FemModelBindingContext>,
    explicit_provenance: Option<&hainbuch_kernel::TessellationProvenance>,
) -> Result<PreSolveMultiPhysicsProof, String> {
    let (actual_mp, provenance_trust) = verify_solid_matches_mesh_and_mass_props_with_trust(
        solid,
        mesh,
        mass_props,
        explicit_provenance,
    )?;
    let brep_solid_sha256 = compute_brep_solid_fingerprint_v3_with_mp(solid, &actual_mp)?;
    let geometry_mesh_sha256 = compute_fem_geometry_fingerprint_v2(mesh, mass_props)?;
    let material_fingerprint_sha256 = compute_fem_material_fingerprint_v2(material)?;
    let tnp_registry_sha256 = compute_fem_tnp_registry_fingerprint_v2(registry)?;

    let model_hash = if let Some(b) = binding {
        if !is_hex64(&b.model_hash) {
            return Err(
                "FemModelBindingContext enthaelt keinen gueltigen 64-Hex model_hash.".into(),
            );
        }
        if b.brep_solid_sha256 != brep_solid_sha256 {
            return Err(
                "Pre-Solve-Bindungsfehler: FemModelBindingContext.brep_solid_sha256 stimmt nicht mit dem uebergebenen BrepSolid ueberein."
                    .into(),
            );
        }
        if b.geometry_sha256 != geometry_mesh_sha256 {
            return Err(
                "Pre-Solve-Bindungsfehler: FemModelBindingContext.geometry_sha256 stimmt nicht mit Mesh/MassProperties ueberein."
                    .into(),
            );
        }
        if b.material_sha256 != material_fingerprint_sha256 {
            return Err(
                "Pre-Solve-Bindungsfehler: FemModelBindingContext.material_sha256 stimmt nicht mit dem Werkstoff ueberein."
                    .into(),
            );
        }
        if b.tnp_registry_sha256 != tnp_registry_sha256 {
            return Err(
                "Pre-Solve-Bindungsfehler: FemModelBindingContext.tnp_registry_sha256 stimmt nicht mit dem TnpRegistry ueberein."
                    .into(),
            );
        }
        if b.provenance_trust != provenance_trust {
            return Err(format!(
                "Pre-Solve-Bindungsfehler: MultiPhysics-Provenienz-Vertrauensstufe weicht ab (binding={:?}, live={:?}).",
                b.provenance_trust, provenance_trust
            ));
        }
        Some(b.model_hash.clone())
    } else {
        None
    };

    Ok(PreSolveMultiPhysicsProof {
        model_hash,
        brep_solid_sha256,
        geometry_mesh_sha256,
        material_fingerprint_sha256,
        tnp_registry_sha256,
        physics_config_sha256,
        provenance_trust: Some(provenance_trust),
    })
}

fn seal_multiphysics_certificate(
    solver_kind: MultiPhysicsSolverKind,
    mesher_used: impl Into<String>,
    proof: PreSolveMultiPhysicsProof,
    discrete: Option<DiscreteSolveProof>,
    result_payload_sha256: String,
) -> Result<MultiPhysicsIntegrityCertificate, String> {
    let release_binding_supported = solver_kind.release_binding_supported();
    let release_classification = solver_kind.release_classification();
    let validation_level = crate::evidence::ValidationLevel::NumericalSimulation;
    let engine_version = env!("CARGO_PKG_VERSION").to_string();
    let occt_version = hainbuch_kernel::occt_version().to_string();
    let mesher_used = mesher_used.into();
    let (discrete_volume_mesh_sha256, discrete_bc_sha256) = match discrete {
        Some(d) => (Some(d.volume_mesh_sha256), Some(d.discrete_bc_sha256)),
        None => (None, None),
    };
    let certificate_sha256 = compute_multiphysics_certificate_digest_v3(
        MULTIPHYSICS_INTEGRITY_SCHEMA_VERSION,
        solver_kind,
        release_binding_supported,
        release_classification,
        &engine_version,
        &occt_version,
        &mesher_used,
        proof.model_hash.as_deref(),
        &proof.brep_solid_sha256,
        &proof.geometry_mesh_sha256,
        &proof.material_fingerprint_sha256,
        &proof.tnp_registry_sha256,
        &proof.physics_config_sha256,
        discrete_volume_mesh_sha256.as_deref(),
        discrete_bc_sha256.as_deref(),
        &result_payload_sha256,
        validation_level,
        proof.provenance_trust,
    )?;
    Ok(MultiPhysicsIntegrityCertificate {
        schema_version: MULTIPHYSICS_INTEGRITY_SCHEMA_VERSION,
        solver_kind,
        release_binding_supported,
        release_classification,
        engine_version,
        occt_version,
        mesher_used,
        model_hash: proof.model_hash,
        brep_solid_sha256: proof.brep_solid_sha256,
        geometry_mesh_sha256: proof.geometry_mesh_sha256,
        material_fingerprint_sha256: proof.material_fingerprint_sha256,
        tnp_registry_sha256: proof.tnp_registry_sha256,
        physics_config_sha256: proof.physics_config_sha256,
        discrete_volume_mesh_sha256,
        discrete_bc_sha256,
        result_payload_sha256,
        validation_level,
        provenance_trust: proof.provenance_trust,
        certificate_sha256,
    })
}

/// Core fail-closed Pillar 1 verifier shared across all multi-physics result types and
/// `EngineeringEvidenceGraph`.
pub fn verify_multiphysics_certificate_core(
    cert_opt: Option<&MultiPhysicsIntegrityCertificate>,
    expected_solver_kind: MultiPhysicsSolverKind,
    live_payload_sha: Result<String, String>,
    require_discrete_digests: bool,
) -> MultiPhysicsIntegrityReport {
    let mut errors = Vec::new();
    let Some(cert) = cert_opt else {
        return MultiPhysicsIntegrityReport {
            valid: false,
            schema_version: 0,
            solver_kind: None,
            release_binding_supported: false,
            release_classification: MultiPhysicsReleaseClassification::ExploratoryNotReleaseBound,
            document_bound: false,
            model_hash: None,
            validation_level: None,
            errors: vec!["MultiPhysicsIntegrityCertificate fehlt.".into()],
        };
    };

    if cert.schema_version < MULTIPHYSICS_INTEGRITY_SCHEMA_VERSION {
        errors.push(format!(
            "Veraltetes MultiPhysicsIntegrityCertificate Schema v{} abgelehnt (erforderlich >= v{}).",
            cert.schema_version, MULTIPHYSICS_INTEGRITY_SCHEMA_VERSION
        ));
    }
    if cert.solver_kind != expected_solver_kind {
        errors.push(format!(
            "MultiPhysics-Solver-Typ-Mismatch: Zertifikat={:?}, erwartet={:?} (Cross-Kind-Swap blockiert).",
            cert.solver_kind, expected_solver_kind
        ));
    }
    if cert.release_binding_supported != cert.solver_kind.release_binding_supported() {
        errors.push(format!(
            "Manipuliertes release_binding_supported={} fuer Solver {:?} (erwartet {}).",
            cert.release_binding_supported,
            cert.solver_kind,
            cert.solver_kind.release_binding_supported()
        ));
    }
    if cert.release_classification != cert.solver_kind.release_classification() {
        errors.push(format!(
            "Manipulierte release_classification={:?} fuer Solver {:?} (erwartet {:?}).",
            cert.release_classification,
            cert.solver_kind,
            cert.solver_kind.release_classification()
        ));
    }
    if cert.validation_level > crate::evidence::ValidationLevel::NumericalSimulation {
        errors.push(format!(
            "Unzulaessige Selbst-Promotion von validation_level={:?} im Software-FEM-Zertifikat (maximal NumericalSimulation ohne Pillar-3 Laborzertifikat).",
            cert.validation_level
        ));
    }
    if cert.engine_version.trim().is_empty() {
        errors.push("MultiPhysicsIntegrityCertificate.engine_version ist leer.".into());
    }
    if cert.occt_version.trim().is_empty() {
        errors.push("MultiPhysicsIntegrityCertificate.occt_version ist leer.".into());
    }
    if cert.mesher_used.trim().is_empty() {
        errors.push("MultiPhysicsIntegrityCertificate.mesher_used ist leer.".into());
    }
    if let Some(ref mh) = cert.model_hash {
        if !is_hex64(mh) {
            errors.push("Ungueltiger model_hash (erwartet 64 Hex-Zeichen).".into());
        }
    }
    if !is_hex64(&cert.brep_solid_sha256) {
        errors.push("Ungueltiger brep_solid_sha256 (erwartet 64 Hex-Zeichen).".into());
    }
    if !is_hex64(&cert.geometry_mesh_sha256) {
        errors.push("Ungueltiger geometry_mesh_sha256 (erwartet 64 Hex-Zeichen).".into());
    }
    if !is_hex64(&cert.material_fingerprint_sha256) {
        errors.push("Ungueltiger material_fingerprint_sha256 (erwartet 64 Hex-Zeichen).".into());
    }
    if !is_hex64(&cert.tnp_registry_sha256) {
        errors.push("Ungueltiger tnp_registry_sha256 (erwartet 64 Hex-Zeichen).".into());
    }
    if !is_hex64(&cert.physics_config_sha256) {
        errors.push("Ungueltiger physics_config_sha256 (erwartet 64 Hex-Zeichen).".into());
    }
    if let Some(ref vmh) = cert.discrete_volume_mesh_sha256 {
        if !is_hex64(vmh) {
            errors
                .push("Ungueltiger discrete_volume_mesh_sha256 (erwartet 64 Hex-Zeichen).".into());
        }
    } else if require_discrete_digests {
        errors
            .push("Fehlender discrete_volume_mesh_sha256 bei gueltigem MultiPhysics-Solve.".into());
    }
    if let Some(ref dbh) = cert.discrete_bc_sha256 {
        if !is_hex64(dbh) {
            errors.push("Ungueltiger discrete_bc_sha256 (erwartet 64 Hex-Zeichen).".into());
        }
    } else if require_discrete_digests {
        errors.push("Fehlender discrete_bc_sha256 bei gueltigem MultiPhysics-Solve.".into());
    }
    if !is_hex64(&cert.result_payload_sha256) {
        errors.push("Ungueltiger result_payload_sha256 (erwartet 64 Hex-Zeichen).".into());
    }
    if !is_hex64(&cert.certificate_sha256) {
        errors.push("Ungueltiger certificate_sha256 (erwartet 64 Hex-Zeichen).".into());
    }

    match live_payload_sha {
        Ok(live) => {
            if live != cert.result_payload_sha256 {
                errors.push(
                    "Ergebnis-Payload-Hash (result_payload_sha256) stimmt nicht ueberein (Manipulation von Temperaturen, Spannungen, Frequenzen oder Beullastfaktoren erkannt)."
                        .into(),
                );
            }
        }
        Err(e) => errors.push(e),
    }

    if cert.schema_version >= MULTIPHYSICS_INTEGRITY_SCHEMA_VERSION {
        match compute_multiphysics_certificate_digest_v3(
            cert.schema_version,
            cert.solver_kind,
            cert.release_binding_supported,
            cert.release_classification,
            &cert.engine_version,
            &cert.occt_version,
            &cert.mesher_used,
            cert.model_hash.as_deref(),
            &cert.brep_solid_sha256,
            &cert.geometry_mesh_sha256,
            &cert.material_fingerprint_sha256,
            &cert.tnp_registry_sha256,
            &cert.physics_config_sha256,
            cert.discrete_volume_mesh_sha256.as_deref(),
            cert.discrete_bc_sha256.as_deref(),
            &cert.result_payload_sha256,
            cert.validation_level,
            cert.provenance_trust,
        ) {
            Ok(expected_cert) => {
                if expected_cert != cert.certificate_sha256 {
                    errors.push(
                        "Kryptografischer MultiPhysics-Zertifikatshash (certificate_sha256) stimmt nicht ueberein (Manipulation erkannt)."
                            .into(),
                    );
                }
            }
            Err(e) => errors.push(e),
        }
    }

    MultiPhysicsIntegrityReport {
        valid: errors.is_empty(),
        schema_version: cert.schema_version,
        solver_kind: Some(cert.solver_kind),
        release_binding_supported: cert.release_binding_supported
            && cert.solver_kind.release_binding_supported(),
        release_classification: cert.solver_kind.release_classification(),
        document_bound: cert.model_hash.is_some(),
        model_hash: cert.model_hash.clone(),
        validation_level: Some(cert.validation_level),
        errors,
    }
}

/// Verifies a [`MultiPhysicsIntegrityCertificate`] against a live [`FemModelBindingContext`] and
/// expected `physics_config_sha256`. Fails closed on exploratory-only solvers, missing/legacy
/// certificates, cross-kind swaps, unbound solves, foreign/stale models, material drift, TNP
/// drift, or physics/BC config mismatch.
pub fn verify_multiphysics_certificate_against_binding(
    cert_opt: Option<&MultiPhysicsIntegrityCertificate>,
    expected_solver_kind: MultiPhysicsSolverKind,
    live_payload_sha: Result<String, String>,
    require_discrete_digests: bool,
    expected_binding: &FemModelBindingContext,
    expected_physics_config_sha256: Result<String, String>,
) -> Result<(), Vec<String>> {
    let mut errs = Vec::new();
    let report = verify_multiphysics_certificate_core(
        cert_opt,
        expected_solver_kind,
        live_payload_sha,
        require_discrete_digests,
    );
    if !report.valid {
        errs.extend(report.errors);
    }
    let Some(cert) = cert_opt else {
        return Err(errs);
    };
    if !expected_solver_kind.release_binding_supported()
        || !cert.release_binding_supported
        || !cert.solver_kind.release_binding_supported()
    {
        errs.push(format!(
            "{MULTIPHYSICS_SOLVER_NOT_RELEASE_BOUND_CODE}: Solver {:?} ist als ExploratoryNotReleaseBound eingestuft und darf nicht als freigabefaehige Evidenz gebunden werden.",
            cert.solver_kind
        ));
    }
    match cert.model_hash.as_deref() {
        None => errs.push(
            "MultiPhysics-Ergebnis wurde ohne Pre-Solve-Dokumentbindung erzeugt (model_hash fehlt) — Evidence-Bindung blockiert."
                .into(),
        ),
        Some(actual_rev) if actual_rev != expected_binding.model_hash => errs.push(format!(
            "Modellrevisions-Mismatch: MultiPhysics-Ergebnis gehoert zu Revision '{}', aktives Modell hat Revision '{}'.",
            &actual_rev[..actual_rev.len().min(16)],
            &expected_binding.model_hash[..expected_binding.model_hash.len().min(16)]
        )),
        Some(_) => {}
    }
    if cert.brep_solid_sha256 != expected_binding.brep_solid_sha256 {
        errs.push(
            "B-Rep-Solid-Bindungs-Mismatch: Geloester OCCT-BrepSolid stimmt nicht mit dem aktuellen Modell-Solid ueberein."
                .into(),
        );
    }
    if cert.geometry_mesh_sha256 != expected_binding.geometry_sha256 {
        errs.push(
            "Geometrie-/Mesh-Bindungs-Mismatch: Geloester Oberflaechen-Mesh/MassProperties-Hash stimmt nicht mit dem aktuellen Modell ueberein."
                .into(),
        );
    }
    if cert.material_fingerprint_sha256 != expected_binding.material_sha256 {
        errs.push(
            "Werkstoff-Bindungs-Mismatch: Werkstoff-Fingerprint (E, nu, Sy, rho, alpha, k) stimmt nicht mit dem aktuellen PartDocument ueberein."
                .into(),
        );
    }
    if cert.tnp_registry_sha256 != expected_binding.tnp_registry_sha256 {
        errs.push(
            "TNP-Provenienz-Mismatch: TNP-Registry-Hash stimmt nicht mit dem aktuellen Rebuild ueberein."
                .into(),
        );
    }
    if cert.provenance_trust != Some(expected_binding.provenance_trust) {
        errs.push(format!(
            "MultiPhysics-Provenienz-Vertrauensstufe-Mismatch: Zertifikat={:?}, erwartetes Modell={:?}.",
            cert.provenance_trust, expected_binding.provenance_trust
        ));
    }
    match expected_physics_config_sha256 {
        Ok(exp_cfg) => {
            if cert.physics_config_sha256 != exp_cfg {
                errs.push(
                    "Physik-/Randbedingungs-Konfigurations-Mismatch: physics_config_sha256 stimmt nicht mit den erwarteten Solver-/BC-/Last-/Thermik-/Moden-Parametern ueberein."
                        .into(),
                );
            }
        }
        Err(e) => errs.push(format!(
            "Erwartete MultiPhysics-Konfiguration konnte nicht gehasht werden: {e}"
        )),
    }
    if errs.is_empty() {
        Ok(())
    } else {
        Err(errs)
    }
}

pub fn verify_thermal_result_integrity_detailed(
    res: &crate::fem_physics::ThermalAnalysisResult,
) -> MultiPhysicsIntegrityReport {
    verify_multiphysics_certificate_core(
        res.integrity.as_ref(),
        MultiPhysicsSolverKind::Thermal,
        compute_thermal_result_payload_sha256(res),
        true,
    )
}

pub fn verify_thermal_result_model_binding(
    res: &crate::fem_physics::ThermalAnalysisResult,
    expected_binding: &FemModelBindingContext,
    expected_config: &ThermalFemConfig,
    expected_mesh: &RenderMesh,
    expected_mass_props: &MassProperties,
    expected_registry: Option<&crate::tnp::TnpRegistry>,
) -> Result<(), Vec<String>> {
    verify_multiphysics_certificate_against_binding(
        res.integrity.as_ref(),
        MultiPhysicsSolverKind::Thermal,
        compute_thermal_result_payload_sha256(res),
        true,
        expected_binding,
        compute_thermal_physics_config_fingerprint_v3(
            expected_config,
            expected_mesh,
            expected_mass_props,
            expected_registry,
        ),
    )
}

pub fn verify_thermomechanical_result_integrity_detailed(
    res: &crate::fem_physics::ThermoMechanicalResult,
) -> MultiPhysicsIntegrityReport {
    verify_multiphysics_certificate_core(
        res.integrity.as_ref(),
        MultiPhysicsSolverKind::ThermoMechanical,
        compute_thermomechanical_result_payload_sha256(res),
        true,
    )
}

pub fn verify_thermomechanical_result_model_binding(
    res: &crate::fem_physics::ThermoMechanicalResult,
    expected_binding: &FemModelBindingContext,
    expected_config: &ThermoMechanicalFemConfig,
    expected_mesh: &RenderMesh,
    expected_mass_props: &MassProperties,
    expected_registry: Option<&crate::tnp::TnpRegistry>,
) -> Result<(), Vec<String>> {
    verify_multiphysics_certificate_against_binding(
        res.integrity.as_ref(),
        MultiPhysicsSolverKind::ThermoMechanical,
        compute_thermomechanical_result_payload_sha256(res),
        true,
        expected_binding,
        compute_thermomechanical_physics_config_fingerprint_v3(
            expected_config,
            expected_mesh,
            expected_mass_props,
            expected_registry,
        ),
    )
}

pub fn verify_buckling_result_integrity_detailed(
    res: &crate::fem_physics::BucklingAnalysisResult,
) -> MultiPhysicsIntegrityReport {
    verify_multiphysics_certificate_core(
        res.integrity.as_ref(),
        MultiPhysicsSolverKind::Buckling,
        compute_buckling_result_payload_sha256(res),
        true,
    )
}

pub fn verify_buckling_result_model_binding(
    res: &crate::fem_physics::BucklingAnalysisResult,
    expected_binding: &FemModelBindingContext,
    expected_config: &BucklingFemConfig,
    expected_mesh: &RenderMesh,
    expected_mass_props: &MassProperties,
    expected_registry: Option<&crate::tnp::TnpRegistry>,
) -> Result<(), Vec<String>> {
    verify_multiphysics_certificate_against_binding(
        res.integrity.as_ref(),
        MultiPhysicsSolverKind::Buckling,
        compute_buckling_result_payload_sha256(res),
        true,
        expected_binding,
        compute_buckling_physics_config_fingerprint_v3(
            expected_config,
            expected_mesh,
            expected_mass_props,
            expected_registry,
        ),
    )
}

pub fn verify_elastoplastic_result_integrity_detailed(
    res: &crate::fem_physics::ElastoplasticResult,
) -> MultiPhysicsIntegrityReport {
    verify_multiphysics_certificate_core(
        res.integrity.as_deref(),
        MultiPhysicsSolverKind::Elastoplastic,
        compute_elastoplastic_result_payload_sha256(res),
        true,
    )
}

pub fn verify_elastoplastic_result_model_binding(
    res: &crate::fem_physics::ElastoplasticResult,
    expected_binding: &FemModelBindingContext,
    expected_config: &ElastoplasticFemConfig,
    expected_mesh: &RenderMesh,
    expected_mass_props: &MassProperties,
    expected_registry: Option<&crate::tnp::TnpRegistry>,
) -> Result<(), Vec<String>> {
    verify_multiphysics_certificate_against_binding(
        res.integrity.as_deref(),
        MultiPhysicsSolverKind::Elastoplastic,
        compute_elastoplastic_result_payload_sha256(res),
        true,
        expected_binding,
        compute_elastoplastic_physics_config_fingerprint_v3(
            expected_config,
            expected_mesh,
            expected_mass_props,
            expected_registry,
        ),
    )
}

pub fn verify_nlgeom_result_integrity_detailed(
    res: &crate::fem_physics::NlgeomResult,
) -> MultiPhysicsIntegrityReport {
    verify_multiphysics_certificate_core(
        res.integrity.as_deref(),
        MultiPhysicsSolverKind::Nlgeom,
        compute_nlgeom_result_payload_sha256(res),
        true,
    )
}

pub fn verify_nlgeom_result_model_binding(
    res: &crate::fem_physics::NlgeomResult,
    expected_binding: &FemModelBindingContext,
    expected_config: &NlgeomFemConfig,
    expected_mesh: &RenderMesh,
    expected_mass_props: &MassProperties,
    expected_registry: Option<&crate::tnp::TnpRegistry>,
) -> Result<(), Vec<String>> {
    verify_multiphysics_certificate_against_binding(
        res.integrity.as_deref(),
        MultiPhysicsSolverKind::Nlgeom,
        compute_nlgeom_result_payload_sha256(res),
        true,
        expected_binding,
        compute_nlgeom_physics_config_fingerprint_v3(
            expected_config,
            expected_mesh,
            expected_mass_props,
            expected_registry,
        ),
    )
}

fn verify_contact_cert_against_snapshot(
    cert_opt: Option<&MultiPhysicsIntegrityCertificate>,
    live_payload_sha: Result<String, String>,
    expected_snapshot: &MultiBodyContactSnapshot,
    expected_config: &MultiBodyContactFemConfig,
) -> Result<(), Vec<String>> {
    let mut errs = Vec::new();
    let report = verify_multiphysics_certificate_core(
        cert_opt,
        MultiPhysicsSolverKind::MultibodyContact,
        live_payload_sha,
        true,
    );
    if !report.valid {
        errs.extend(report.errors);
    }
    let Some(cert) = cert_opt else {
        return Err(errs);
    };
    let (exp_model, exp_brep, exp_geom, exp_mat, exp_tnp) =
        if let Some(ab) = expected_snapshot.anchor_binding() {
            (
                ab.model_hash(),
                ab.brep_solid_sha256(),
                ab.geometry_sha256(),
                ab.material_sha256(),
                ab.tnp_registry_sha256(),
            )
        } else {
            (
                expected_snapshot.composite_model_hash(),
                expected_snapshot.composite_brep_sha256(),
                expected_snapshot.composite_geometry_sha256(),
                expected_snapshot.composite_material_sha256(),
                expected_snapshot.composite_tnp_sha256(),
            )
        };
    if cert.model_hash.as_deref() != Some(exp_model) {
        errs.push(
            "Contact-Modellbindung verletzt: model_hash stimmt nicht mit dem MultiBodyContactSnapshot ueberein."
                .into(),
        );
    }
    if cert.brep_solid_sha256 != exp_brep {
        errs.push(
            "Contact-B-Rep-Bindung verletzt: brep_solid_sha256 stimmt nicht ueberein.".into(),
        );
    }
    if cert.geometry_mesh_sha256 != exp_geom {
        errs.push(
            "Contact-Geometrie-Bindung verletzt: geometry_mesh_sha256 stimmt nicht ueberein."
                .into(),
        );
    }
    if cert.material_fingerprint_sha256 != exp_mat {
        errs.push(
            "Contact-Werkstoff-Bindung verletzt: material_fingerprint_sha256 stimmt nicht ueberein."
                .into(),
        );
    }
    if cert.tnp_registry_sha256 != exp_tnp {
        errs.push(
            "Contact-TNP-Bindung verletzt: tnp_registry_sha256 stimmt nicht ueberein.".into(),
        );
    }
    if cert.provenance_trust != Some(expected_snapshot.aggregate_provenance_trust()) {
        errs.push(format!(
            "Contact-Provenienz-Vertrauensstufe-Mismatch: Zertifikat={:?}, Snapshot={:?}.",
            cert.provenance_trust,
            expected_snapshot.aggregate_provenance_trust()
        ));
    }
    match compute_contact_physics_config_fingerprint_v3(expected_config, expected_snapshot) {
        Ok(exp_cfg) => {
            if cert.physics_config_sha256 != exp_cfg {
                errs.push(
                    "Contact-Konfigurations-/Mehrkoerper-Pose-Bindung verletzt: physics_config_sha256 stimmt nicht mit Snapshot (alle B-Reps/Transforms/Materialien) & Contact-Konfiguration ueberein."
                        .into(),
                );
            }
        }
        Err(e) => errs.push(format!(
            "Erwartete MultiBodyContactFemConfig konnte nicht gehasht werden: {e}"
        )),
    }
    if errs.is_empty() {
        Ok(())
    } else {
        Err(errs)
    }
}

pub fn verify_multibody_contact_result_integrity_detailed(
    res: &crate::fem_physics::MultiBodyContactResult,
) -> MultiPhysicsIntegrityReport {
    verify_multiphysics_certificate_core(
        res.integrity.as_deref(),
        MultiPhysicsSolverKind::MultibodyContact,
        compute_multibody_contact_result_payload_sha256(res),
        true,
    )
}

pub fn verify_multibody_contact_result_model_binding(
    res: &crate::fem_physics::MultiBodyContactResult,
    expected_snapshot: &MultiBodyContactSnapshot,
    expected_config: &MultiBodyContactFemConfig,
) -> Result<(), Vec<String>> {
    verify_contact_cert_against_snapshot(
        res.integrity.as_deref(),
        compute_multibody_contact_result_payload_sha256(res),
        expected_snapshot,
        expected_config,
    )
}

pub fn verify_nbody_contact_result_integrity_detailed(
    res: &crate::fem_physics::NBodyContactResult,
) -> MultiPhysicsIntegrityReport {
    verify_multiphysics_certificate_core(
        res.integrity.as_deref(),
        MultiPhysicsSolverKind::MultibodyContact,
        compute_nbody_contact_result_payload_sha256(res),
        true,
    )
}

pub fn verify_nbody_contact_result_model_binding(
    res: &crate::fem_physics::NBodyContactResult,
    expected_snapshot: &MultiBodyContactSnapshot,
    expected_config: &MultiBodyContactFemConfig,
) -> Result<(), Vec<String>> {
    verify_contact_cert_against_snapshot(
        res.integrity.as_deref(),
        compute_nbody_contact_result_payload_sha256(res),
        expected_snapshot,
        expected_config,
    )
}

/// Engineering physical-usability verdict for linear-static FEM, strictly separated from
/// numerical solver convergence (`numerical_solve_converged`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "SCREAMING_SNAKE_CASE")]
pub enum FemPhysicalValidityVerdict {
    ValidSmallStrainWithinYield,
    FailYieldExceeded,
    FailLargeDeformationInvalidatesLinearTheory,
    NotVerifiedCoarseOrUnconvergedMesh,
    #[default]
    NotVerifiedMissingAssumptions,
    NumericalFailure,
}

/// Transparent physical-usability diagnostics computed for every [`FemResult`].
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct FemPhysicalValidityAssessment {
    pub verdict: FemPhysicalValidityVerdict,
    pub yield_exceeded: bool,
    pub large_deformation_invalidates_linear_theory: bool,
    pub mesh_quality_unverified: bool,
    pub missing_or_invalid_assumptions: bool,
    pub characteristic_length_mm: f64,
    pub min_bbox_span_mm: f64,
    pub max_displacement_to_char_len_ratio: f64,
    pub max_displacement_to_min_span_ratio: f64,
    pub small_deformation_ratio_limit: f64,
    #[serde(default)]
    pub reasons: Vec<String>,
}

impl Default for FemPhysicalValidityAssessment {
    fn default() -> Self {
        Self {
            verdict: FemPhysicalValidityVerdict::NotVerifiedMissingAssumptions,
            yield_exceeded: false,
            large_deformation_invalidates_linear_theory: false,
            mesh_quality_unverified: true,
            missing_or_invalid_assumptions: true,
            characteristic_length_mm: 0.0,
            min_bbox_span_mm: 0.0,
            max_displacement_to_char_len_ratio: 0.0,
            max_displacement_to_min_span_ratio: 0.0,
            small_deformation_ratio_limit: LINEAR_SMALL_DEFORMATION_RATIO_LIMIT,
            reasons: vec!["Physical usability not yet evaluated.".into()],
        }
    }
}

impl FemPhysicalValidityAssessment {
    fn from_solver_failure(
        status: FemStatus,
        detail: &str,
    ) -> (Self, crate::verify::OverallEngineeringVerdict) {
        let missing = matches!(
            status,
            FemStatus::InvalidZeroForce
                | FemStatus::InvalidBoundaryReference
                | FemStatus::InvalidNoFixedNodes
                | FemStatus::InvalidInsufficientSupports
                | FemStatus::InvalidNoLoadNodes
                | FemStatus::Cancelled
                | FemStatus::ResourceBudgetExceeded
        );
        let verdict = if missing {
            FemPhysicalValidityVerdict::NotVerifiedMissingAssumptions
        } else {
            FemPhysicalValidityVerdict::NumericalFailure
        };
        let overall = if status == FemStatus::Cancelled || missing {
            crate::verify::OverallEngineeringVerdict::NotVerified
        } else {
            crate::verify::OverallEngineeringVerdict::Fail
        };
        let reason = if detail.trim().is_empty() {
            format!("FEM solve did not complete validly (status={status:?}).")
        } else {
            detail.to_string()
        };
        (
            Self {
                verdict,
                yield_exceeded: false,
                large_deformation_invalidates_linear_theory: false,
                mesh_quality_unverified: true,
                missing_or_invalid_assumptions: missing,
                characteristic_length_mm: 0.0,
                min_bbox_span_mm: 0.0,
                max_displacement_to_char_len_ratio: 0.0,
                max_displacement_to_min_span_ratio: 0.0,
                small_deformation_ratio_limit: LINEAR_SMALL_DEFORMATION_RATIO_LIMIT,
                reasons: vec![reason],
            },
            overall,
        )
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct FemResult {
    pub status: FemStatus,
    pub mesher_used: String,
    pub num_elements: usize,
    pub num_nodes: usize,
    pub num_dofs: usize,
    pub cg_iterations: usize,
    pub converged: bool,
    /// Strictly indicates numerical solver completion & 6-DOF equilibrium convergence,
    /// deliberately separated from engineering physical usability (`physical_validity`).
    #[serde(default)]
    pub numerical_solve_converged: bool,
    pub youngs_modulus_mpa: f64,
    pub poissons_ratio: f64,
    pub yield_strength_mpa: f64,
    pub max_displacement_mm: f64,
    pub max_von_mises_mpa: f64,
    pub min_safety_factor: f64,
    /// Global elastic strain energy `U = 0.5 * f^T * u` in `mJ` (`N*mm`, Clapeyron's theorem).
    #[serde(default)]
    pub strain_energy_mj: f64,
    #[serde(default)]
    pub reaction_force_n: [f64; 3],
    #[serde(default)]
    pub equilibrium_error_rel: f64,
    /// Global static support reaction moment `M_react = sum((r_i - r_0) x R_i)` in `N*mm` about
    /// the mesh centroid `r_0` (completes full 6-DOF translational + rotational equilibrium audit).
    #[serde(default)]
    pub reaction_moment_n_mm: [f64; 3],
    /// Relative 3D rotational moment equilibrium residual `||M_react + M_ext|| / max(||M_ext||, ||F|| * L_char)`.
    #[serde(default)]
    pub moment_equilibrium_error_rel: f64,
    pub fallback_vertex_count: usize,
    pub vertex_von_mises_mpa: Vec<f32>,
    pub vertex_displacements: Vec<[f32; 3]>,
    pub elapsed_ms: f64,
    /// Wall-clock meshing & volume-mesh parsing duration in milliseconds (separate from `solve_ms`).
    #[serde(default)]
    pub meshing_ms: f64,
    /// Wall-clock stiffness assembly, linear solver, and stress/reaction recovery duration in milliseconds.
    #[serde(default)]
    pub solve_ms: f64,
    pub errors: Vec<String>,
    pub warnings: Vec<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub quality: Option<crate::fem_direct::FemQualityReport>,
    /// Cryptographic provenance & tamper-detection seal computed automatically from pre-solve
    /// inputs upon solve completion (Schema v3).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub integrity: Option<FemIntegrityCertificate>,
    /// Transparent engineering physical usability evaluation (small-deformation validity,
    /// yield exceedance, mesh quality verification, and assumption checks).
    #[serde(default)]
    pub physical_validity: FemPhysicalValidityAssessment,
    /// Authoritative typed overall engineering verdict (`PASS` | `FAIL` | `NOT_VERIFIED`).
    #[serde(default)]
    pub overall_verdict: crate::verify::OverallEngineeringVerdict,
    /// Explicit release gate (`false` unless small-strain within yield, certified conformal Tet10,
    /// and pre-solve document-bound Schema v3 evidence all pass).
    #[serde(default)]
    pub safety_release_allowed: bool,
}

impl FemResult {
    fn compute_field_payload_sha256_checked(&self) -> Result<String, String> {
        if self.vertex_von_mises_mpa.len() != self.vertex_displacements.len() {
            return Err(format!(
                "Inkonsistente Knotendatenlaenge: vertex_von_mises_mpa={} vs vertex_displacements={}.",
                self.vertex_von_mises_mpa.len(),
                self.vertex_displacements.len()
            ));
        }
        let mut bytes = Vec::with_capacity(
            32 + self.vertex_von_mises_mpa.len() * 4 + self.vertex_displacements.len() * 12,
        );
        bytes.extend_from_slice(b"hainbuch-fem-fields-v2\0");
        bytes.extend_from_slice(&(self.vertex_von_mises_mpa.len() as u64).to_le_bytes());
        for (i, &vm) in self.vertex_von_mises_mpa.iter().enumerate() {
            if !vm.is_finite() {
                return Err(format!(
                    "Nicht-endlicher Knotenspannungswert (vertex_von_mises_mpa[{i}]={vm})."
                ));
            }
            if self.status == FemStatus::Valid && vm < 0.0 {
                return Err(format!(
                    "Negative Von-Mises-Knotenspannung bei gueltigem Solve (vertex_von_mises_mpa[{i}]={vm})."
                ));
            }
            let norm = if vm == 0.0 { 0.0_f32 } else { vm };
            bytes.extend_from_slice(&norm.to_bits().to_le_bytes());
        }
        bytes.extend_from_slice(&(self.vertex_displacements.len() as u64).to_le_bytes());
        for (i, d) in self.vertex_displacements.iter().enumerate() {
            for (k, &c) in d.iter().enumerate() {
                if !c.is_finite() {
                    return Err(format!(
                        "Nicht-endlicher Knotenverschiebungswert (vertex_displacements[{i}][{k}]={c})."
                    ));
                }
                let norm = if c == 0.0 { 0.0_f32 } else { c };
                bytes.extend_from_slice(&norm.to_bits().to_le_bytes());
            }
        }
        Ok(crate::drawing::sha256_hex(&bytes))
    }

    #[allow(clippy::too_many_arguments)]
    fn compute_certificate_digest_v3(
        &self,
        schema_version: u32,
        engine_version: &str,
        occt_version: &str,
        model_revision_sha256: Option<&str>,
        brep_solid_sha256: &str,
        input_geometry_sha256: &str,
        material_sha256: &str,
        tnp_registry_sha256: &str,
        bc_provenance_sha256: &str,
        volume_mesh_sha256: Option<&str>,
        discrete_bc_sha256: Option<&str>,
        field_payload_sha256: &str,
        provenance_trust: Option<MeshProvenanceTrust>,
        tet10_jacobian_cert: Option<&Tet10MeshCertificationSummary>,
    ) -> Result<String, String> {
        #[derive(Serialize)]
        struct CanonicalFemSealV3<'a> {
            schema_version: u32,
            engine_version: &'a str,
            occt_version: &'a str,
            model_revision_sha256: Option<&'a str>,
            brep_solid_sha256: &'a str,
            input_geometry_sha256: &'a str,
            material_sha256: &'a str,
            tnp_registry_sha256: &'a str,
            bc_provenance_sha256: &'a str,
            volume_mesh_sha256: Option<&'a str>,
            discrete_bc_sha256: Option<&'a str>,
            field_payload_sha256: &'a str,
            provenance_trust: Option<MeshProvenanceTrust>,
            #[serde(skip_serializing_if = "Option::is_none")]
            tet10_jacobian_cert: Option<&'a Tet10MeshCertificationSummary>,
            status: FemStatus,
            mesher_used: &'a str,
            num_elements: usize,
            num_nodes: usize,
            num_dofs: usize,
            cg_iterations: usize,
            converged: bool,
            numerical_solve_converged: bool,
            youngs_modulus_mpa: f64,
            poissons_ratio: f64,
            yield_strength_mpa: f64,
            max_displacement_mm: f64,
            max_von_mises_mpa: f64,
            min_safety_factor: f64,
            strain_energy_mj: f64,
            reaction_force_n: [f64; 3],
            equilibrium_error_rel: f64,
            reaction_moment_n_mm: [f64; 3],
            moment_equilibrium_error_rel: f64,
            fallback_vertex_count: usize,
            errors: &'a [String],
            quality: &'a Option<crate::fem_direct::FemQualityReport>,
            physical_validity: &'a FemPhysicalValidityAssessment,
            overall_verdict: crate::verify::OverallEngineeringVerdict,
            safety_release_allowed: bool,
        }
        let payload = CanonicalFemSealV3 {
            schema_version,
            engine_version,
            occt_version,
            model_revision_sha256,
            brep_solid_sha256,
            input_geometry_sha256,
            material_sha256,
            tnp_registry_sha256,
            bc_provenance_sha256,
            volume_mesh_sha256,
            discrete_bc_sha256,
            field_payload_sha256,
            provenance_trust,
            tet10_jacobian_cert,
            status: self.status,
            mesher_used: &self.mesher_used,
            num_elements: self.num_elements,
            num_nodes: self.num_nodes,
            num_dofs: self.num_dofs,
            cg_iterations: self.cg_iterations,
            converged: self.converged,
            numerical_solve_converged: self.numerical_solve_converged,
            youngs_modulus_mpa: self.youngs_modulus_mpa,
            poissons_ratio: self.poissons_ratio,
            yield_strength_mpa: self.yield_strength_mpa,
            max_displacement_mm: self.max_displacement_mm,
            max_von_mises_mpa: self.max_von_mises_mpa,
            min_safety_factor: self.min_safety_factor,
            strain_energy_mj: self.strain_energy_mj,
            reaction_force_n: self.reaction_force_n,
            equilibrium_error_rel: self.equilibrium_error_rel,
            reaction_moment_n_mm: self.reaction_moment_n_mm,
            moment_equilibrium_error_rel: self.moment_equilibrium_error_rel,
            fallback_vertex_count: self.fallback_vertex_count,
            errors: &self.errors,
            quality: &self.quality,
            physical_validity: &self.physical_validity,
            overall_verdict: self.overall_verdict,
            safety_release_allowed: self.safety_release_allowed,
        };
        let mut out = String::with_capacity(896);
        let canon = crate::cache::canonical_serde::to_canonical_value(&payload)
            .map_err(|e| format!("FEM-Zertifikats-Serialisierung fehlgeschlagen: {e}"))?;
        crate::cache::write_canonical_json(&canon, &mut out);
        Ok(crate::drawing::sha256_hex(out.as_bytes()))
    }

    /// Module-private pre-solve sealing helper. Prevents external post-hoc relabeling or
    /// re-sealing of a [`FemResult`] onto a different solid, mesh, material, or document revision.
    fn seal_integrity_from_presolve(
        &mut self,
        proof: PreSolveFemProof,
        discrete: Option<DiscreteSolveProof>,
    ) {
        let field_payload_sha256 = match self.compute_field_payload_sha256_checked() {
            Ok(h) => h,
            Err(err) => {
                self.integrity = None;
                self.errors
                    .push(format!("FEM-Integritaetsversiegelung abgelehnt: {err}"));
                return;
            }
        };
        let (volume_mesh_sha256, discrete_bc_sha256, tet10_jacobian_cert) = match discrete {
            Some(d) => (
                Some(d.volume_mesh_sha256),
                Some(d.discrete_bc_sha256),
                d.tet10_jacobian_cert,
            ),
            None => (None, None, None),
        };
        let engine_version = env!("CARGO_PKG_VERSION").to_string();
        let occt_version = hainbuch_kernel::occt_version().to_string();
        let certificate_sha256 = match self.compute_certificate_digest_v3(
            FEM_INTEGRITY_SCHEMA_VERSION,
            &engine_version,
            &occt_version,
            proof.model_revision_sha256.as_deref(),
            &proof.brep_solid_sha256,
            &proof.input_geometry_sha256,
            &proof.material_sha256,
            &proof.tnp_registry_sha256,
            &proof.bc_provenance_sha256,
            volume_mesh_sha256.as_deref(),
            discrete_bc_sha256.as_deref(),
            &field_payload_sha256,
            Some(proof.provenance_trust),
            tet10_jacobian_cert.as_ref(),
        ) {
            Ok(h) => h,
            Err(err) => {
                self.integrity = None;
                self.errors
                    .push(format!("FEM-Zertifikatshash fehlgeschlagen: {err}"));
                return;
            }
        };
        self.integrity = Some(FemIntegrityCertificate {
            schema_version: FEM_INTEGRITY_SCHEMA_VERSION,
            engine_version,
            occt_version,
            mesher_used: self.mesher_used.clone(),
            model_revision_sha256: proof.model_revision_sha256,
            brep_solid_sha256: proof.brep_solid_sha256,
            input_geometry_sha256: proof.input_geometry_sha256,
            material_sha256: proof.material_sha256,
            tnp_registry_sha256: proof.tnp_registry_sha256,
            bc_provenance_sha256: proof.bc_provenance_sha256,
            volume_mesh_sha256,
            discrete_bc_sha256,
            field_payload_sha256,
            provenance_trust: Some(proof.provenance_trust),
            tet10_jacobian_cert,
            certificate_sha256,
        });
    }

    /// Pillar 1 verification: checks schema version (`>= 3`, fail-closed on legacy v0/v1/v2),
    /// canonical cryptographic hashes (including `brep_solid_sha256`, `volume_mesh_sha256`, and
    /// `discrete_bc_sha256`), absence of `NaN`/infinite/corrupted scalar & nodal fields, and
    /// tamper-proof seal consistency.
    ///
    /// Does NOT conflate cryptographic integrity with 6-DOF equilibrium or external physical
    /// validation — call [`Self::verify_numerical_invariants`] for Pillar 2 and check calibrated
    /// physical test records on [`crate::evidence::EngineeringEvidenceGraph`] for Pillar 3.
    pub fn verify_integrity_detailed(&self) -> FemIntegrityReport {
        let mut errors = Vec::new();
        let Some(ref cert) = self.integrity else {
            return FemIntegrityReport {
                valid: false,
                schema_version: 0,
                document_bound: false,
                model_revision_sha256: None,
                errors: vec!["FemIntegrityCertificate fehlt.".into()],
            };
        };

        if cert.schema_version < FEM_INTEGRITY_SCHEMA_VERSION {
            errors.push(format!(
                "Veraltetes/unzureichend gebundenes FemIntegrityCertificate Schema v{} (erforderlich >= v{}).",
                cert.schema_version, FEM_INTEGRITY_SCHEMA_VERSION
            ));
        }
        if cert.engine_version.trim().is_empty() {
            errors.push("FemIntegrityCertificate.engine_version ist leer.".into());
        }
        if cert.occt_version.trim().is_empty() {
            errors.push("FemIntegrityCertificate.occt_version ist leer.".into());
        }
        if cert.mesher_used != self.mesher_used {
            errors.push("FemIntegrityCertificate.mesher_used stimmt nicht mit FemResult.mesher_used ueberein.".into());
        }
        if !is_hex64(&cert.brep_solid_sha256) {
            errors.push("Ungueltiger brep_solid_sha256 (erwartet 64 Hex-Zeichen).".into());
        }
        if !is_hex64(&cert.input_geometry_sha256) {
            errors.push("Ungueltiger input_geometry_sha256 (erwartet 64 Hex-Zeichen).".into());
        }
        if !is_hex64(&cert.material_sha256) {
            errors.push("Ungueltiger material_sha256 (erwartet 64 Hex-Zeichen).".into());
        }
        if !is_hex64(&cert.tnp_registry_sha256) {
            errors.push("Ungueltiger tnp_registry_sha256 (erwartet 64 Hex-Zeichen).".into());
        }
        if !is_hex64(&cert.bc_provenance_sha256) {
            errors.push("Ungueltiger bc_provenance_sha256 (erwartet 64 Hex-Zeichen).".into());
        }
        if let Some(ref vmh) = cert.volume_mesh_sha256 {
            if !is_hex64(vmh) {
                errors.push("Ungueltiger volume_mesh_sha256 (erwartet 64 Hex-Zeichen).".into());
            }
        } else if self.status == FemStatus::Valid {
            errors.push(
                "Fehlender volume_mesh_sha256 bei gueltigem FEM-Solve (Schema v3 erfordert Volumennetz-Bindung)."
                    .into(),
            );
        }
        if let Some(ref dbch) = cert.discrete_bc_sha256 {
            if !is_hex64(dbch) {
                errors.push("Ungueltiger discrete_bc_sha256 (erwartet 64 Hex-Zeichen).".into());
            }
        } else if self.status == FemStatus::Valid {
            errors.push(
                "Fehlender discrete_bc_sha256 bei gueltigem FEM-Solve (Schema v3 erfordert diskrete DOF-/Last-Bindung)."
                    .into(),
            );
        }
        if !is_hex64(&cert.field_payload_sha256) {
            errors.push("Ungueltiger field_payload_sha256 (erwartet 64 Hex-Zeichen).".into());
        }
        if !is_hex64(&cert.certificate_sha256) {
            errors.push("Ungueltiger certificate_sha256 (erwartet 64 Hex-Zeichen).".into());
        }
        if let Some(ref mr) = cert.model_revision_sha256 {
            if !is_hex64(mr) {
                errors.push("Ungueltiger model_revision_sha256 (erwartet 64 Hex-Zeichen).".into());
            }
        }

        // Scalar finiteness & basic physical domain integrity (fail-closed on NaN/Inf/corrupted fields)
        if !self.youngs_modulus_mpa.is_finite() || self.youngs_modulus_mpa <= 0.0 {
            errors.push(format!(
                "Ungueltiger E-Modul (youngs_modulus_mpa={}).",
                self.youngs_modulus_mpa
            ));
        }
        if !self.poissons_ratio.is_finite()
            || self.poissons_ratio <= -1.0
            || self.poissons_ratio >= 0.5
        {
            errors.push(format!(
                "Ungueltige Querkontraktionszahl (poissons_ratio={}).",
                self.poissons_ratio
            ));
        }
        if !self.yield_strength_mpa.is_finite() || self.yield_strength_mpa <= 0.0 {
            errors.push(format!(
                "Ungueltige Streckgrenze (yield_strength_mpa={}).",
                self.yield_strength_mpa
            ));
        }
        if !self.max_displacement_mm.is_finite() || self.max_displacement_mm < 0.0 {
            errors.push(format!(
                "Ungueltige maximale Verschiebung (max_displacement_mm={}).",
                self.max_displacement_mm
            ));
        }
        if !self.max_von_mises_mpa.is_finite() || self.max_von_mises_mpa < 0.0 {
            errors.push(format!(
                "Ungueltige maximale Von-Mises-Spannung (max_von_mises_mpa={}).",
                self.max_von_mises_mpa
            ));
        }
        if !self.min_safety_factor.is_finite() || self.min_safety_factor < 0.0 {
            errors.push(format!(
                "Ungueltiger Sicherheitsfaktor (min_safety_factor={}).",
                self.min_safety_factor
            ));
        }
        if !self.strain_energy_mj.is_finite() || self.strain_energy_mj < 0.0 {
            errors.push(format!(
                "Ungueltige Verzerrungsenergie (strain_energy_mj={}).",
                self.strain_energy_mj
            ));
        }
        if !self.reaction_force_n.iter().all(|v| v.is_finite()) {
            errors.push("Nicht-endliche Lagerreaktionskraft (reaction_force_n).".into());
        }
        if !self.reaction_moment_n_mm.iter().all(|v| v.is_finite()) {
            errors.push("Nicht-endliches Lagerreaktionsmoment (reaction_moment_n_mm).".into());
        }
        if !self.equilibrium_error_rel.is_finite() || self.equilibrium_error_rel < 0.0 {
            errors.push(format!(
                "Ungueltiger Kraftgleichgewichtsfehler (equilibrium_error_rel={}).",
                self.equilibrium_error_rel
            ));
        }
        if !self.moment_equilibrium_error_rel.is_finite() || self.moment_equilibrium_error_rel < 0.0
        {
            errors.push(format!(
                "Ungueltiger Momentengleichgewichtsfehler (moment_equilibrium_error_rel={}).",
                self.moment_equilibrium_error_rel
            ));
        }
        if !self.elapsed_ms.is_finite()
            || self.elapsed_ms < 0.0
            || !self.meshing_ms.is_finite()
            || self.meshing_ms < 0.0
            || !self.solve_ms.is_finite()
            || self.solve_ms < 0.0
        {
            errors.push("Ungueltige Zeitmesswerte (elapsed_ms/meshing_ms/solve_ms).".into());
        }
        if self.status == FemStatus::Valid
            && (!self.converged
                || self.num_elements == 0
                || self.num_nodes == 0
                || self.num_dofs == 0
                || !self.errors.is_empty())
        {
            errors.push(
                "Inkonsistenter FemStatus::Valid bei fehlender Konvergenz, leerem Netz oder vorhandenen Fehlern."
                    .into(),
            );
        }

        // Nodal payload check (rejects NaN/Inf/negative von Mises AND detects single-vertex tampering)
        match self.compute_field_payload_sha256_checked() {
            Ok(live_field_hash) => {
                if live_field_hash != cert.field_payload_sha256 {
                    errors.push(
                        "Knotenfeld-Hash (field_payload_sha256) stimmt nicht ueberein (Verschiebungs- oder Spannungsfeld manipuliert)."
                            .into(),
                    );
                }
            }
            Err(err) => errors.push(err),
        }

        if let Some(ref t10_cert) = cert.tet10_jacobian_cert {
            if !t10_cert.min_bernstein_lb.is_finite() || !t10_cert.min_sample_det.is_finite() {
                errors.push(
                    "TET10_JACOBIAN_CERT_FAILED: Nicht-endliche Bernstein-/Stichproben-Jacobian-Schranke im Zertifikat."
                        .into(),
                );
            }
            if t10_cert.certified_inverted_elements > 0
                || t10_cert.inconclusive_elements > 0
                || t10_cert.certified_positive_elements != t10_cert.total_elements
                || (self.status == FemStatus::Valid && !t10_cert.all_certified_positive())
            {
                errors.push(format!(
                    "TET10_JACOBIAN_CERT_FAILED: Ganzelement-Tet10-Jacobian-Zertifizierung nicht bestanden (certified_positive={}/{}, certified_inverted={}, inconclusive={}, min_bernstein_lb={:.3e}).",
                    t10_cert.certified_positive_elements,
                    t10_cert.total_elements,
                    t10_cert.certified_inverted_elements,
                    t10_cert.inconclusive_elements,
                    t10_cert.min_bernstein_lb
                ));
            }
            if self.status == FemStatus::Valid && t10_cert.total_elements != self.num_elements {
                errors.push(format!(
                    "TET10_JACOBIAN_CERT_FAILED: Elementanzahl im Zertifikat ({}) weicht von FemResult.num_elements ({}) ab.",
                    t10_cert.total_elements, self.num_elements
                ));
            }
        } else if self.status == FemStatus::Valid && self.mesher_used.contains("Tet10") {
            errors.push(
                "TET10_JACOBIAN_CERT_MISSING: Fehlendes Ganzelement-Bernstein-Jacobian-Zertifikat bei gueltigem Tet10-Solve."
                    .into(),
            );
        }

        // Canonical v3 seal digest check (catches tampering of any sealed metadata, scalar, or hash)
        if cert.schema_version >= FEM_INTEGRITY_SCHEMA_VERSION {
            match self.compute_certificate_digest_v3(
                cert.schema_version,
                &cert.engine_version,
                &cert.occt_version,
                cert.model_revision_sha256.as_deref(),
                &cert.brep_solid_sha256,
                &cert.input_geometry_sha256,
                &cert.material_sha256,
                &cert.tnp_registry_sha256,
                &cert.bc_provenance_sha256,
                cert.volume_mesh_sha256.as_deref(),
                cert.discrete_bc_sha256.as_deref(),
                &cert.field_payload_sha256,
                cert.provenance_trust,
                cert.tet10_jacobian_cert.as_ref(),
            ) {
                Ok(expected_cert) => {
                    if expected_cert != cert.certificate_sha256 {
                        errors.push(
                            "Kryptografischer Zertifikatshash (certificate_sha256) stimmt nicht ueberein (Manipulation erkannt)."
                                .into(),
                        );
                    }
                }
                Err(err) => errors.push(err),
            }
        }

        FemIntegrityReport {
            valid: errors.is_empty(),
            schema_version: cert.schema_version,
            document_bound: cert.model_revision_sha256.is_some(),
            model_revision_sha256: cert.model_revision_sha256.clone(),
            errors,
        }
    }

    /// Convenience boolean wrapper for Pillar 1 cryptographic & data integrity verification.
    pub fn verify_integrity(&self) -> bool {
        self.verify_integrity_detailed().valid
    }

    /// Pillar 2 verification: evaluates internal numerical verification invariants (convergence,
    /// 6-DOF static force and moment equilibrium `<= 5%`, finite non-negative strain energy).
    ///
    /// Note: Passing numerical verification confirms self-consistency of the discrete FE solution
    /// ONLY — it does NOT constitute external physical validation or accreditation.
    pub fn verify_numerical_invariants(&self) -> FemNumericalVerification {
        let mut errors = Vec::new();
        let status_valid = self.status == FemStatus::Valid;
        if !status_valid {
            errors.push(format!(
                "FEM-Status ist {:?} (erforderlich Valid).",
                self.status
            ));
        }
        if !self.converged {
            errors.push("Linearer FEM-Solver ist nicht konvergiert.".into());
        }
        let force_equilibrium_ok = self.equilibrium_error_rel.is_finite()
            && self.equilibrium_error_rel >= 0.0
            && self.equilibrium_error_rel <= 0.05;
        if !force_equilibrium_ok {
            errors.push(format!(
                "3D-Kraftgleichgewicht verletzt (rel. Fehler {:.4e} > 5.00e-2).",
                self.equilibrium_error_rel
            ));
        }
        let moment_equilibrium_ok = self.moment_equilibrium_error_rel.is_finite()
            && self.moment_equilibrium_error_rel >= 0.0
            && self.moment_equilibrium_error_rel <= 0.05;
        if !moment_equilibrium_ok {
            errors.push(format!(
                "3D-Momentengleichgewicht verletzt (rel. Fehler {:.4e} > 5.00e-2).",
                self.moment_equilibrium_error_rel
            ));
        }
        let strain_energy_ok = self.strain_energy_mj.is_finite() && self.strain_energy_mj > 0.0;
        if !strain_energy_ok {
            errors.push(format!(
                "Ungueltige oder nicht-positive Verzerrungsenergie (strain_energy_mj={}).",
                self.strain_energy_mj
            ));
        }
        FemNumericalVerification {
            valid: errors.is_empty(),
            status_valid,
            converged: self.converged,
            force_equilibrium_ok,
            moment_equilibrium_ok,
            strain_energy_ok,
            force_equilibrium_error_rel: self.equilibrium_error_rel,
            moment_equilibrium_error_rel: self.moment_equilibrium_error_rel,
            gci_verified: None,
            errors,
        }
    }

    /// Strictly verifies that `self` is integrity-intact (Schema v3) AND was solved pre-solve
    /// against the exact `expected_binding` (`model_hash`, `brep_solid_sha256`, full mesh/topology
    /// `geometry_sha256`, `material_sha256`, `tnp_registry_sha256`) AND the mandatory
    /// `expected_config` boundary/load specification.
    ///
    /// Fails closed on any mismatch, legacy v0/v1/v2 certificate, unbound solve
    /// (`model_revision_sha256 == None`), missing volume-mesh / discrete-BC digests on `Valid`,
    /// foreign solid/model, stale revision, or BC/material drift.
    pub fn verify_model_binding(
        &self,
        expected_binding: &FemModelBindingContext,
        expected_config: &FemConfig,
        expected_mesh: &RenderMesh,
        expected_registry: Option<&crate::tnp::TnpRegistry>,
    ) -> Result<(), Vec<String>> {
        let mut errs = Vec::new();
        let integrity = self.verify_integrity_detailed();
        if !integrity.valid {
            errs.extend(integrity.errors);
        }
        let Some(ref cert) = self.integrity else {
            return Err(errs);
        };
        if cert.schema_version < FEM_INTEGRITY_SCHEMA_VERSION {
            let msg = format!(
                "FEM-Zertifikat Schema v{} ist nicht ausreichend modellgebunden (erforderlich >= v{}).",
                cert.schema_version, FEM_INTEGRITY_SCHEMA_VERSION
            );
            if !errs.contains(&msg) {
                errs.push(msg);
            }
        }
        match cert.model_revision_sha256.as_deref() {
            None => errs.push(
                "FEM-Ergebnis wurde ohne Pre-Solve-Dokumentbindung erzeugt (model_revision_sha256 fehlt) — Anhaengen an Evidence Graph blockiert."
                    .into(),
            ),
            Some(actual_rev) if actual_rev != expected_binding.model_hash => errs.push(format!(
                "Modellrevisions-Mismatch: FEM-Ergebnis gehoert zu Revision '{}', aktives Modell hat Revision '{}'.",
                &actual_rev[..actual_rev.len().min(16)],
                &expected_binding.model_hash[..expected_binding.model_hash.len().min(16)]
            )),
            Some(_) => {}
        }
        if cert.brep_solid_sha256 != expected_binding.brep_solid_sha256 {
            errs.push(
                "B-Rep-Solid-Bindungs-Mismatch: Tatsaechlich geloester OCCT-BrepSolid stimmt nicht mit dem aktuellen Modell-Solid ueberein."
                    .into(),
            );
        }
        if cert.input_geometry_sha256 != expected_binding.geometry_sha256 {
            errs.push(
                "Geometrie-/Mesh-Bindungs-Mismatch: Geloeste Vertex-Koordinaten, Indizes oder Topologie stimmen nicht mit dem aktuellen Modell ueberein."
                    .into(),
            );
        }
        if cert.material_sha256 != expected_binding.material_sha256 {
            errs.push(
                "Werkstoff-Bindungs-Mismatch: Geloester FEM-Werkstoff stimmt nicht mit dem aktuellen PartDocument-Werkstoff ueberein."
                    .into(),
            );
        }
        if cert.tnp_registry_sha256 != expected_binding.tnp_registry_sha256 {
            errs.push(
                "TNP-Provenienz-Mismatch: Topologische Referenz-Registry beim Solve stimmt nicht mit dem aktuellen Rebuild ueberein."
                    .into(),
            );
        }
        if cert.provenance_trust != Some(expected_binding.provenance_trust) {
            errs.push(format!(
                "Provenienz-Vertrauensstufe-Mismatch: Zertifikat={:?}, erwartetes Modell={:?}.",
                cert.provenance_trust, expected_binding.provenance_trust
            ));
        }
        match compute_fem_bc_provenance_fingerprint_v2(
            expected_config,
            expected_mesh,
            expected_registry,
        ) {
            Ok(expected_bc) => {
                if cert.bc_provenance_sha256 != expected_bc {
                    errs.push(
                        "Randbedingungs-/Lastfall-Mismatch: bc_provenance_sha256 stimmt nicht mit dem erwarteten Lastfall (FemConfig) ueberein."
                            .into(),
                    );
                }
            }
            Err(e) => errs.push(format!(
                "Erwartete FemConfig konnte nicht gehasht werden: {e}"
            )),
        }
        if self.status == FemStatus::Valid
            && (cert.volume_mesh_sha256.is_none() || cert.discrete_bc_sha256.is_none())
        {
            let msg = "Fehlende diskrete Volumennetz-/DOF-Bindung (volume_mesh_sha256 oder discrete_bc_sha256 fehlt)."
                .to_string();
            if !errs.contains(&msg) {
                errs.push(msg);
            }
        }
        if errs.is_empty() {
            Ok(())
        } else {
            Err(errs)
        }
    }

    /// Produces an explicit three-pillar verification summary separating cryptographic integrity &
    /// model binding, internal numerical verification (6-DOF equilibrium & optional Richardson GCI),
    /// and external physical validation (always `false` from software solver output alone).
    pub fn verification_pillars(
        &self,
        expected_binding: Option<(
            &FemModelBindingContext,
            &FemConfig,
            &RenderMesh,
            Option<&crate::tnp::TnpRegistry>,
        )>,
        gci: Option<&DiscretizationEstimate>,
    ) -> FemVerificationPillars {
        let mut diagnostics = Vec::new();
        let integ = self.verify_integrity_detailed();
        let integrity_verified = integ.valid;
        diagnostics.extend(integ.errors);

        let model_binding_verified = match expected_binding {
            Some((b, cfg, mesh, reg)) => match self.verify_model_binding(b, cfg, mesh, reg) {
                Ok(()) => true,
                Err(errs) => {
                    for e in errs {
                        if !diagnostics.contains(&e) {
                            diagnostics.push(e);
                        }
                    }
                    false
                }
            },
            None => false,
        };

        let num = self.verify_numerical_invariants();
        let numerical_equilibrium_verified = num.valid;
        diagnostics.extend(num.errors);

        const MAX_VERIFIED_GCI_PCT: f64 = 15.0;
        const MAX_VERIFIED_PROBE_GCI_PCT: f64 = 25.0;
        let discretization_gci_verified = gci.map(|est| {
            let ratios_ok =
                est.r12.is_finite() && est.r23.is_finite() && est.r12 > 1.02 && est.r23 > 1.02;
            let orders_finite =
                est.observed_order_disp.is_finite() && est.observed_order_energy.is_finite();
            let disp_gci_ok = est.gci_disp_fine_pct.is_finite()
                && est.gci_disp_fine_pct >= 0.0
                && est.gci_disp_fine_pct <= MAX_VERIFIED_GCI_PCT;
            let energy_gci_ok = est.gci_energy_fine_pct.is_finite()
                && est.gci_energy_fine_pct >= 0.0
                && est.gci_energy_fine_pct <= MAX_VERIFIED_GCI_PCT;
            let probe_gci_ok = est.gci_probe_stress_fine_pct.is_none_or(|p| {
                p.is_finite() && (0.0..=MAX_VERIFIED_PROBE_GCI_PCT).contains(&p)
            });
            let ok = est.monotonic_convergence
                && ratios_ok
                && orders_finite
                && disp_gci_ok
                && energy_gci_ok
                && probe_gci_ok
                && matches!(
                    est.disp_status,
                    GciConvergenceStatus::AsymptoticMonotonic
                        | GciConvergenceStatus::NonAsymptoticMonotonic
                )
                && matches!(
                    est.energy_status,
                    GciConvergenceStatus::AsymptoticMonotonic
                        | GciConvergenceStatus::NonAsymptoticMonotonic
                )
                && est.fourth_grid_verified != Some(false);
            if !ok {
                diagnostics.push(format!(
                    "Richardson/GCI-Diskretisierungspruefung nicht bestanden (disp={:?}, energy={:?}, gci_disp={:.2}%, gci_energy={:.2}%).",
                    est.disp_status, est.energy_status, est.gci_disp_fine_pct, est.gci_energy_fine_pct
                ));
            }
            ok
        });

        FemVerificationPillars {
            integrity_verified,
            model_binding_verified,
            numerical_equilibrium_verified,
            discretization_gci_verified,
            externally_physically_validated: false,
            diagnostics,
        }
    }

    /// Computes physical-usability diagnostics and fail-closed engineering verdict strictly
    /// separated from numerical solver completion (`numerical_solve_converged`).
    pub fn evaluate_physical_validity(
        &self,
        char_len_mm: f64,
        min_bbox_span_mm: f64,
        document_bound: bool,
        tet10_cert: Option<&Tet10MeshCertificationSummary>,
    ) -> (
        bool,
        FemPhysicalValidityAssessment,
        crate::verify::OverallEngineeringVerdict,
        bool,
    ) {
        let num_inv = self.verify_numerical_invariants();
        let numerical_solve_converged = num_inv.valid;
        if !numerical_solve_converged {
            let detail = if !self.errors.is_empty() {
                self.errors.join("; ")
            } else {
                num_inv.errors.join("; ")
            };
            let (pv, ov) = FemPhysicalValidityAssessment::from_solver_failure(self.status, &detail);
            return (false, pv, ov, false);
        }

        let mut reasons: Vec<String> = Vec::new();
        let missing_or_invalid_assumptions = !self.youngs_modulus_mpa.is_finite()
            || self.youngs_modulus_mpa <= 0.0
            || !self.poissons_ratio.is_finite()
            || self.poissons_ratio <= -1.0
            || self.poissons_ratio >= 0.5
            || !self.yield_strength_mpa.is_finite()
            || self.yield_strength_mpa <= 0.0
            || !self.max_displacement_mm.is_finite()
            || self.max_displacement_mm < 0.0
            || !self.max_von_mises_mpa.is_finite()
            || self.max_von_mises_mpa < 0.0
            || !self.min_safety_factor.is_finite()
            || self.min_safety_factor < 0.0
            || !char_len_mm.is_finite()
            || char_len_mm <= 1e-6;
        if missing_or_invalid_assumptions {
            reasons.push(format!(
                "Missing or invalid linear-elastic material/geometry assumptions (E={}, nu={}, Re={}, L_char={}).",
                self.youngs_modulus_mpa, self.poissons_ratio, self.yield_strength_mpa, char_len_mm
            ));
        }

        let safe_char_len = if char_len_mm.is_finite() && char_len_mm > 1e-6 {
            char_len_mm
        } else {
            1.0
        };
        let safe_min_span = if min_bbox_span_mm.is_finite() && min_bbox_span_mm > 1e-6 {
            min_bbox_span_mm
        } else {
            safe_char_len
        };
        let ratio_char = self.max_displacement_mm / safe_char_len;
        let ratio_min_span = self.max_displacement_mm / safe_min_span;

        let large_deformation_invalidates_linear_theory =
            !ratio_char.is_finite() || ratio_char > LINEAR_SMALL_DEFORMATION_RATIO_LIMIT;
        if large_deformation_invalidates_linear_theory {
            reasons.push(format!(
                "Infinitesimal linear-elastic small-deformation validity exceeded: max_disp={:.4} mm / L_char={:.2} mm = {:.4} ({:.2}x min_span {:.2} mm) > {:.2} screening limit — nonlinear geometry (nlgeom) required.",
                self.max_displacement_mm,
                safe_char_len,
                ratio_char,
                ratio_min_span,
                safe_min_span,
                LINEAR_SMALL_DEFORMATION_RATIO_LIMIT
            ));
        }

        let yield_exceeded =
            self.min_safety_factor < 1.0 || self.max_von_mises_mpa > self.yield_strength_mpa;
        if yield_exceeded {
            reasons.push(format!(
                "Material yield strength exceeded: max_von_mises={:.2} MPa > yield={:.2} MPa (SF={:.6} < 1.0).",
                self.max_von_mises_mpa, self.yield_strength_mpa, self.min_safety_factor
            ));
        }

        let is_voxel_hex8 = self.mesher_used.contains("Voxel") || self.mesher_used.contains("Hex8");
        let is_tet10 = self.mesher_used.contains("Tet10");
        let is_tet4 = self.mesher_used.contains("Tet4");
        let mut mesh_quality_unverified = false;
        if is_voxel_hex8 {
            mesh_quality_unverified = true;
            reasons.push(format!(
                "Non-conformal Voxel Hex8 discretization ({}, {} elems) is exploratory only and not release-verified.",
                self.mesher_used, self.num_elements
            ));
        } else if !is_tet10 && !is_tet4 {
            mesh_quality_unverified = true;
            reasons.push(format!(
                "Unrecognized FEM mesher '{}' cannot be release-verified.",
                self.mesher_used
            ));
        }
        let tet10_certified_ok =
            tet10_cert.is_some_and(Tet10MeshCertificationSummary::all_certified_positive);
        if let Some(q) = self.quality.as_ref() {
            let deg_frac = (q.degenerate_elements as f64) / (q.num_elements.max(1) as f64);
            if q.inverted_elements > 0 {
                mesh_quality_unverified = true;
                reasons.push(format!(
                    "Inverted FEM elements detected (inverted={}, degenerate={}).",
                    q.inverted_elements, q.degenerate_elements
                ));
            } else if q.degenerate_elements > 0 && (!tet10_certified_ok || deg_frac > 0.15) {
                mesh_quality_unverified = true;
                reasons.push(format!(
                    "Excessive poorly-shaped/degenerate FEM elements (degenerate={}/{} = {:.1}%, tet10_bernstein_certified={}).",
                    q.degenerate_elements,
                    q.num_elements,
                    deg_frac * 100.0,
                    tet10_certified_ok
                ));
            }
        } else if !is_voxel_hex8 {
            mesh_quality_unverified = true;
            reasons.push("Missing FemQualityReport for conformal mesh.".into());
        }
        if self.num_elements < 20 {
            mesh_quality_unverified = true;
            reasons.push(format!(
                "Coarse mesh ({} elements < 20) is unverified for engineering release.",
                self.num_elements
            ));
        }
        if is_tet10 && !tet10_certified_ok {
            mesh_quality_unverified = true;
            reasons.push(
                "Conformal Tet10 solve lacks whole-element certified positive Bernstein Jacobian certificate."
                    .into(),
            );
        }

        let verdict = if missing_or_invalid_assumptions {
            FemPhysicalValidityVerdict::NotVerifiedMissingAssumptions
        } else if large_deformation_invalidates_linear_theory {
            FemPhysicalValidityVerdict::FailLargeDeformationInvalidatesLinearTheory
        } else if yield_exceeded {
            FemPhysicalValidityVerdict::FailYieldExceeded
        } else if mesh_quality_unverified {
            FemPhysicalValidityVerdict::NotVerifiedCoarseOrUnconvergedMesh
        } else {
            FemPhysicalValidityVerdict::ValidSmallStrainWithinYield
        };

        let overall_verdict = match verdict {
            FemPhysicalValidityVerdict::ValidSmallStrainWithinYield => {
                crate::verify::OverallEngineeringVerdict::Pass
            }
            FemPhysicalValidityVerdict::FailYieldExceeded
            | FemPhysicalValidityVerdict::FailLargeDeformationInvalidatesLinearTheory
            | FemPhysicalValidityVerdict::NumericalFailure => {
                crate::verify::OverallEngineeringVerdict::Fail
            }
            FemPhysicalValidityVerdict::NotVerifiedCoarseOrUnconvergedMesh
            | FemPhysicalValidityVerdict::NotVerifiedMissingAssumptions => {
                crate::verify::OverallEngineeringVerdict::NotVerified
            }
        };

        let safety_release_allowed = numerical_solve_converged
            && verdict == FemPhysicalValidityVerdict::ValidSmallStrainWithinYield
            && !yield_exceeded
            && !large_deformation_invalidates_linear_theory
            && !mesh_quality_unverified
            && is_tet10
            && tet10_certified_ok
            && document_bound;

        let assessment = FemPhysicalValidityAssessment {
            verdict,
            yield_exceeded,
            large_deformation_invalidates_linear_theory,
            mesh_quality_unverified,
            missing_or_invalid_assumptions,
            characteristic_length_mm: safe_char_len,
            min_bbox_span_mm: safe_min_span,
            max_displacement_to_char_len_ratio: if ratio_char.is_finite() {
                ratio_char
            } else {
                f64::MAX
            },
            max_displacement_to_min_span_ratio: if ratio_min_span.is_finite() {
                ratio_min_span
            } else {
                f64::MAX
            },
            small_deformation_ratio_limit: LINEAR_SMALL_DEFORMATION_RATIO_LIMIT,
            reasons,
        };
        (
            numerical_solve_converged,
            assessment,
            overall_verdict,
            safety_release_allowed,
        )
    }

    fn finalize_physical_validity_from_spans(
        &mut self,
        char_len_mm: f64,
        min_bbox_span_mm: f64,
        document_bound: bool,
        tet10_cert: Option<&Tet10MeshCertificationSummary>,
    ) {
        let (num_ok, pv, ov, release_ok) = self.evaluate_physical_validity(
            char_len_mm,
            min_bbox_span_mm,
            document_bound,
            tet10_cert,
        );
        if matches!(
            pv.verdict,
            FemPhysicalValidityVerdict::FailLargeDeformationInvalidatesLinearTheory
                | FemPhysicalValidityVerdict::FailYieldExceeded
        ) {
            for r in &pv.reasons {
                let w = format!("PHYSIKALISCHE NUTZBARKEIT [FAIL]: {r}");
                if !self.warnings.contains(&w) {
                    self.warnings.push(w);
                }
            }
        }
        self.numerical_solve_converged = num_ok;
        self.physical_validity = pv;
        self.overall_verdict = ov;
        self.safety_release_allowed = release_ok;
    }

    fn finalize_physical_validity(
        &mut self,
        mass_props: &MassProperties,
        document_bound: bool,
        tet10_cert: Option<&Tet10MeshCertificationSummary>,
    ) {
        let dx = (mass_props.bbox_max[0] - mass_props.bbox_min[0]).abs();
        let dy = (mass_props.bbox_max[1] - mass_props.bbox_min[1]).abs();
        let dz = (mass_props.bbox_max[2] - mass_props.bbox_min[2]).abs();
        let char_len_mm = dx.max(dy).max(dz);
        let min_span_mm = [dx, dy, dz]
            .into_iter()
            .filter(|v| v.is_finite() && *v > 1e-6)
            .fold(f64::INFINITY, f64::min);
        let min_bbox_span_mm = if min_span_mm.is_finite() {
            min_span_mm
        } else {
            char_len_mm
        };
        self.finalize_physical_validity_from_spans(
            char_len_mm,
            min_bbox_span_mm,
            document_bound,
            tet10_cert,
        );
    }

    /// Generates an honest static linear-elastic $R_{p0,2}$ Nachweis report gated on this
    /// result's live numerical invariants and mesh quality (blocking `"BESTANDEN"` if invariants
    /// failed or `inverted_elements > 0`).
    pub fn generate_nachweis_report(
        &self,
        part_name: &str,
        material_name: &str,
    ) -> (String, Vec<u8>) {
        let invariants_ok = self.verify_numerical_invariants().valid
            && !self
                .physical_validity
                .large_deformation_invalidates_linear_theory;
        crate::fem_direct::generate_fem_nachweis_report_verified(
            part_name,
            material_name,
            self.yield_strength_mpa,
            self.max_von_mises_mpa,
            self.max_displacement_mm,
            &self.mesher_used,
            invariants_ok,
            self.quality.as_ref(),
        )
    }
}

/// Physical formulation class of a 3D continuum modal analysis.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum ModalModelKind {
    #[serde(rename = "3DContinuumFea")]
    #[default]
    Continuum3DFea,
}

/// Finite-element discretization family used by a modal solve.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum ModalElementType {
    Hex8,
    Tet4,
    Tet10,
    #[default]
    Unknown,
}

impl ModalElementType {
    pub fn from_mesher_label(mesher_used: &str) -> Self {
        if mesher_used.contains("Tet10") {
            Self::Tet10
        } else if mesher_used.contains("Tet4") {
            Self::Tet4
        } else if mesher_used.contains("Hex8") || mesher_used.contains("Voxel") {
            Self::Hex8
        } else {
            Self::Unknown
        }
    }
}

/// Explicit provenance & physical-assumption record for [`ModalAnalysisResult`].
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ModalModelProvenance {
    pub model_kind: ModalModelKind,
    pub element_type: ModalElementType,
    pub mesher_used: String,
    pub num_elements: usize,
    pub num_nodes: usize,
    pub grid_resolution: usize,
    pub boundary_condition: String,
    pub material_name: String,
    pub youngs_modulus_mpa: f64,
    pub poissons_ratio: f64,
    pub density_g_cm3: f64,
    pub mass_source: String,
    /// Always `true`: 3D continuum rigidly-clamped eigenmodes are NOT equivalent to reduced 1D
    /// lumped shaft-bearing Campbell critical speeds.
    pub not_equivalent_to_1d_campbell: bool,
    /// Always `false`: software eigenvalue solves alone do not replace experimental modal testing.
    pub externally_physically_validated: bool,
}

impl Default for ModalModelProvenance {
    fn default() -> Self {
        Self {
            model_kind: ModalModelKind::Continuum3DFea,
            element_type: ModalElementType::Unknown,
            mesher_used: String::new(),
            num_elements: 0,
            num_nodes: 0,
            grid_resolution: 0,
            boundary_condition: "Unspecified".into(),
            material_name: String::new(),
            youngs_modulus_mpa: 0.0,
            poissons_ratio: 0.0,
            density_g_cm3: 0.0,
            mass_source: "Unspecified".into(),
            not_equivalent_to_1d_campbell: true,
            externally_physically_validated: false,
        }
    }
}

/// Explicit mesh-convergence verification state for [`ModalAnalysisResult`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "SCREAMING_SNAKE_CASE")]
pub enum ModalConvergenceStatus {
    /// Only a single mesh level was solved; numerical eigenvalues solved, but mesh convergence is NOT verified.
    #[default]
    SingleMeshUnverified,
    /// Multi-mesh comparison detected unacceptable frequency drift, poor mode-shape correlation, or invalid refinement.
    MultiMeshUnconverged,
    /// Multi-mesh refinement converged within tolerance with verified mode-shape tracking (MAC).
    MultiMeshConvergedWithModeTracking,
}

/// Single coarse-to-fine tracked mode pair in [`ModalConvergenceEvidence`].
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ModalModeTrackingPair {
    pub fine_mode_index: usize,
    pub matched_coarse_mode_index: usize,
    pub coarse_frequency_hz: f64,
    pub fine_frequency_hz: f64,
    pub relative_frequency_change_pct: f64,
    pub mode_shape_correlation_mac: f64,
    pub frequency_within_tolerance: bool,
    pub mode_shape_matched: bool,
}

/// Typed mesh-convergence & mode-tracking evidence for [`ModalAnalysisResult`].
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ModalConvergenceEvidence {
    pub status: ModalConvergenceStatus,
    /// Strictly `true` ONLY when `status == ModalConvergenceStatus::MultiMeshConvergedWithModeTracking`.
    /// A single-mesh solve MUST NEVER report `converged == true`.
    pub converged: bool,
    pub mesh_levels_evaluated: usize,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub coarse_num_elements: Option<usize>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub fine_num_elements: Option<usize>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_frequency_change_pct: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub min_mode_shape_correlation_mac: Option<f64>,
    pub max_allowed_frequency_change_pct: f64,
    pub min_required_mac: f64,
    #[serde(default)]
    pub tracked_modes: Vec<ModalModeTrackingPair>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub analytical_reference_hz: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub analytical_relative_error_pct: Option<f64>,
    pub summary: String,
}

impl Default for ModalConvergenceEvidence {
    fn default() -> Self {
        Self::single_mesh_unverified(0, ModalElementType::Unknown)
    }
}

impl ModalConvergenceEvidence {
    pub fn single_mesh_unverified(num_elements: usize, elem_type: ModalElementType) -> Self {
        Self {
            status: ModalConvergenceStatus::SingleMeshUnverified,
            converged: false,
            mesh_levels_evaluated: usize::from(num_elements > 0),
            coarse_num_elements: None,
            fine_num_elements: (num_elements > 0).then_some(num_elements),
            max_frequency_change_pct: None,
            min_mode_shape_correlation_mac: None,
            max_allowed_frequency_change_pct: 5.0,
            min_required_mac: 0.80,
            tracked_modes: Vec::new(),
            analytical_reference_hz: None,
            analytical_relative_error_pct: None,
            summary: format!(
                "Single-mesh modal solve ({elem_type:?}, {num_elements} elements): eigenvalues numerically solved, but mesh convergence is NOT verified (release_bindable=false)."
            ),
        }
    }
}

/// Canonical signed 3D vector mode-shape fields sampled onto a shared physical bounding-box
/// reference grid for cross-mesh directional and degenerate-subspace MAC mode tracking.
///
/// Unlike unsigned scalar surface amplitudes (`|u|`), these signed `[ux, uy, uz]` vectors
/// preserve both 3D vibration direction (bending-Y vs bending-Z vs axial vs torsion) and
/// interior nodal sign reversals across higher harmonics (1st vs 2nd/3rd bending).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ModalVectorFieldSet {
    /// Physical geometry bounding box minimum `[x_min, y_min, z_min]` in mm.
    pub bbox_min: [f64; 3],
    /// Physical geometry bounding box maximum `[x_max, y_max, z_max]` in mm.
    pub bbox_max: [f64; 3],
    /// Structured physical reference grid dimensions `[nx, ny, nz]` spanning `[bbox_min, bbox_max]`.
    pub grid_dims: [usize; 3],
    /// Material-support mask of length `nx * ny * nz`: `true` at physical sample points supported
    /// by the solved 3D FEM mesh, `false` in exterior/cavity regions.
    pub sample_valid: Vec<bool>,
    /// Per-mode signed 3D displacement vectors `[ux, uy, uz]` of length `nx * ny * nz`,
    /// indexed identically to [`ModalAnalysisResult::modes`].
    pub mode_vectors: Vec<Vec<[f32; 3]>>,
    /// Optional converged companion eigenvectors `(frequency_hz, signed_3d_vectors)` that belong
    /// to the same frequency-degenerate multiplet as the final requested mode `modes.last()` when
    /// `num_modes` truncates through the middle of a degenerate cluster (e.g., requesting `3` modes
    /// on a square cantilever where Modes 3 & 4 form the 2nd-bending doublet).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub boundary_degenerate_companions: Vec<(f64, Vec<[f32; 3]>)>,
}

/// Single natural vibration mode returned by [`run_modal_analysis`].
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ModalMode {
    pub mode_index: usize,
    pub frequency_hz: f64,
    pub omega_rad_s: f64,
    pub vertex_amplitudes: Vec<f32>,
}

/// Result of a 3D linear elastic modal / natural frequency analysis (`K u = omega^2 M u`).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ModalAnalysisResult {
    pub status: FemStatus,
    pub mesher_used: String,
    pub num_elements: usize,
    pub num_nodes: usize,
    pub modes: Vec<ModalMode>,
    pub elapsed_ms: f64,
    pub warnings: Vec<String>,
    /// Optional Schema v3 cryptographic pre-solve & result-payload integrity certificate.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub integrity: Option<MultiPhysicsIntegrityCertificate>,
    /// Strictly tracks numerical subspace eigensolver convergence (separate from mesh convergence!).
    #[serde(default)]
    pub numerical_eigen_converged: bool,
    /// Explicit 3D continuum FEA provenance (element family, BC, material, mass matrix source).
    #[serde(default)]
    pub model_provenance: ModalModelProvenance,
    /// Multi-mesh convergence & mode-tracking evidence (`SingleMeshUnverified` by default).
    #[serde(default)]
    pub convergence: ModalConvergenceEvidence,
    /// Strictly `false` for ANY single-mesh solve, coarse Voxel Hex8, or unconverged multi-mesh solve.
    #[serde(default)]
    pub release_bindable: bool,
    /// Authoritative typed overall engineering verdict (`PASS` | `FAIL` | `NOT_VERIFIED`).
    #[serde(default)]
    pub overall_verdict: crate::verify::OverallEngineeringVerdict,
    /// Signed 3D vector mode-shape fields sampled on a shared physical bounding-box reference grid.
    /// Required for multi-mesh directional & degenerate-subspace mode tracking; when absent (`None`),
    /// multi-mesh convergence fails closed as unverified/unconverged rather than trusting unsigned `|u|`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mode_shape_fields: Option<ModalVectorFieldSet>,
}

impl Default for ModalAnalysisResult {
    fn default() -> Self {
        Self {
            status: FemStatus::InvalidEmptyMesh,
            mesher_used: String::new(),
            num_elements: 0,
            num_nodes: 0,
            modes: Vec::new(),
            elapsed_ms: 0.0,
            warnings: Vec::new(),
            integrity: None,
            numerical_eigen_converged: false,
            model_provenance: ModalModelProvenance::default(),
            convergence: ModalConvergenceEvidence::default(),
            release_bindable: false,
            overall_verdict: crate::verify::OverallEngineeringVerdict::NotVerified,
            mode_shape_fields: None,
        }
    }
}

impl ModalAnalysisResult {
    /// Pillar 1 verification: checks Schema v3 cryptographic seal, solver kind (`Modal`),
    /// non-forged validation level, discrete volume/BC digests, and live result-payload SHA-256.
    pub fn verify_integrity_detailed(&self) -> MultiPhysicsIntegrityReport {
        verify_multiphysics_certificate_core(
            self.integrity.as_ref(),
            MultiPhysicsSolverKind::Modal,
            compute_modal_result_payload_sha256(self),
            self.status == FemStatus::Valid,
        )
    }

    pub fn verify_integrity(&self) -> bool {
        self.verify_integrity_detailed().valid
    }

    /// Pillar 1b verification: verifies cryptographic integrity AND exact pre-solve binding
    /// against `(expected_binding, expected_config, expected_mesh, expected_mass_props, expected_registry)`.
    pub fn verify_model_binding(
        &self,
        expected_binding: &FemModelBindingContext,
        expected_config: &ModalFemConfig,
        expected_mesh: &RenderMesh,
        expected_mass_props: &MassProperties,
        expected_registry: Option<&crate::tnp::TnpRegistry>,
    ) -> Result<(), Vec<String>> {
        verify_multiphysics_certificate_against_binding(
            self.integrity.as_ref(),
            MultiPhysicsSolverKind::Modal,
            compute_modal_result_payload_sha256(self),
            self.status == FemStatus::Valid,
            expected_binding,
            compute_modal_physics_config_fingerprint_v3(
                expected_config,
                expected_mesh,
                expected_mass_props,
                expected_registry,
            ),
        )
    }

    /// Pillar 2 verification: internal numerical self-consistency (`FemStatus::Valid`, non-empty
    /// mesh, positive finite monotonically ordered natural frequencies matching `omega = 2*pi*f`).
    pub fn verify_numerical_invariants(&self) -> Result<(), Vec<String>> {
        let mut errs = Vec::new();
        if self.status != FemStatus::Valid {
            errs.push(format!(
                "Modalanalyse-Status ist {:?} (erforderlich Valid).",
                self.status
            ));
        }
        if self.num_elements == 0 || self.num_nodes == 0 {
            errs.push(format!(
                "Ungueltiges Modalnetz (num_elements={}, num_nodes={}).",
                self.num_elements, self.num_nodes
            ));
        }
        if self.modes.is_empty() {
            errs.push("Keine Eigenmoden in ModalAnalysisResult vorhanden.".into());
        }
        for (idx, m) in self.modes.iter().enumerate() {
            if !m.frequency_hz.is_finite() || m.frequency_hz <= 0.0 {
                errs.push(format!(
                    "Mode #{} hat ungueltige Eigenfrequenz ({} Hz).",
                    idx + 1,
                    m.frequency_hz
                ));
            }
            let expected_omega = m.frequency_hz * std::f64::consts::TAU;
            if !m.omega_rad_s.is_finite()
                || (m.omega_rad_s - expected_omega).abs() > 1e-4 * expected_omega.abs().max(1.0)
            {
                errs.push(format!(
                    "Mode #{} Kreisfrequenz omega={} stimmt nicht mit 2*pi*f={} ueberein.",
                    idx + 1,
                    m.omega_rad_s,
                    expected_omega
                ));
            }
            if m.vertex_amplitudes
                .iter()
                .any(|a| !a.is_finite() || *a < 0.0)
            {
                errs.push(format!(
                    "Mode #{} enthaelt nicht-endliche oder negative Eigenform-Amplituden.",
                    idx + 1
                ));
            }
            if idx > 0 && m.frequency_hz + 1e-6 < self.modes[idx - 1].frequency_hz {
                errs.push(format!(
                    "Eigenfrequenzen sind nicht monoton aufsteigend sortiert (Mode {} < Mode {}).",
                    idx + 1,
                    idx
                ));
            }
        }
        if let Some(ref vf) = self.mode_shape_fields {
            let expected_samples = vf
                .grid_dims
                .iter()
                .try_fold(1usize, |acc, &d| acc.checked_mul(d));
            if vf.bbox_min.iter().any(|v| !v.is_finite())
                || vf.bbox_max.iter().any(|v| !v.is_finite())
                || (0..3).any(|a| vf.bbox_max[a] < vf.bbox_min[a])
            {
                errs.push("Ungueltige Bounding-Box in ModalVectorFieldSet.".into());
            }
            if expected_samples != Some(vf.sample_valid.len()) || vf.sample_valid.is_empty() {
                errs.push(
                    "Inkonsistente Gitterdimensionen/Sample-Maske in ModalVectorFieldSet.".into(),
                );
            }
            if vf.mode_vectors.len() != self.modes.len() {
                errs.push(format!(
                    "Anzahl der 3D-Vektor-Eigenformen ({}) stimmt nicht mit modes.len() ({}) ueberein.",
                    vf.mode_vectors.len(),
                    self.modes.len()
                ));
            }
            for (idx, mv) in vf.mode_vectors.iter().enumerate() {
                if mv.len() != vf.sample_valid.len()
                    || mv
                        .iter()
                        .any(|v| !v[0].is_finite() || !v[1].is_finite() || !v[2].is_finite())
                {
                    errs.push(format!(
                        "Mode #{} enthaelt ungueltige oder nicht-endliche 3D-Eigenformvektoren.",
                        idx + 1
                    ));
                }
            }
            for (idx, (cfreq, mv)) in vf.boundary_degenerate_companions.iter().enumerate() {
                if !cfreq.is_finite()
                    || *cfreq <= 0.0
                    || mv.len() != vf.sample_valid.len()
                    || mv
                        .iter()
                        .any(|v| !v[0].is_finite() || !v[1].is_finite() || !v[2].is_finite())
                {
                    errs.push(format!(
                        "Boundary-Degenerate Companion #{} enthaelt ungueltige Frequenz oder nicht-endliche 3D-Vektoren.",
                        idx + 1
                    ));
                }
            }
        }
        if errs.is_empty() {
            Ok(())
        } else {
            Err(errs)
        }
    }

    /// Attaches multi-mesh convergence evidence to this [`ModalAnalysisResult`], updating
    /// `release_bindable` and `overall_verdict` strictly fail-closed.
    ///
    /// A single-mesh solve, a non-conformal `Hex8` voxel solve, an unbound solve (`model_hash == None`),
    /// or an unconverged multi-mesh solve can NEVER become `release_bindable = true`.
    pub fn apply_convergence_evidence(&mut self, evidence: ModalConvergenceEvidence) {
        let num_ok = self.status == FemStatus::Valid
            && self.numerical_eigen_converged
            && self.verify_numerical_invariants().is_ok();
        let conformal_ok = matches!(
            self.model_provenance.element_type,
            ModalElementType::Tet10 | ModalElementType::Tet4
        );
        let mesh_converged = evidence.status
            == ModalConvergenceStatus::MultiMeshConvergedWithModeTracking
            && evidence.converged;
        let doc_bound = self
            .integrity
            .as_ref()
            .is_some_and(|c| c.model_hash.is_some() && c.release_binding_supported);

        self.convergence = evidence;
        self.release_bindable = num_ok && conformal_ok && mesh_converged && doc_bound;
        self.overall_verdict = if !num_ok {
            if self.status == FemStatus::Cancelled {
                crate::verify::OverallEngineeringVerdict::NotVerified
            } else {
                crate::verify::OverallEngineeringVerdict::Fail
            }
        } else if mesh_converged && conformal_ok {
            crate::verify::OverallEngineeringVerdict::Pass
        } else {
            crate::verify::OverallEngineeringVerdict::NotVerified
        };
    }
}

/// Computes legacy unsigned scalar Modal Assurance Criterion (MAC, squared cosine similarity in
/// `[0.0, 1.0]`) between two scalar vertex-amplitude arrays.
///
/// NOTE: Unsigned scalar amplitudes (`|u|`) collapse 3D displacement direction and interior nodal
/// sign reversals, so authoritative multi-mesh mode tracking uses [`compute_modal_vector_mac`] and
/// [`compute_modal_subspace_mac`] over signed 3D [`ModalVectorFieldSet`] fields instead.
pub fn compute_modal_amplitude_mac(a: &[f32], b: &[f32]) -> Option<f64> {
    if a.is_empty() || a.len() != b.len() {
        return None;
    }
    let mut dot = 0.0_f64;
    let mut na = 0.0_f64;
    let mut nb = 0.0_f64;
    for (&va, &vb) in a.iter().zip(b.iter()) {
        let fa = f64::from(va);
        let fb = f64::from(vb);
        if !fa.is_finite() || !fb.is_finite() {
            return None;
        }
        dot += fa * fb;
        na += fa * fa;
        nb += fb * fb;
    }
    let denom = na * nb;
    if !denom.is_finite() || denom <= 1e-30 {
        return None;
    }
    let mac = (dot * dot) / denom;
    if mac.is_finite() {
        Some(mac.clamp(0.0, 1.0))
    } else {
        None
    }
}

/// Computes the signed 3D vector Modal Assurance Criterion (`MAC ∈ [0.0, 1.0]`) between two
/// directional 3D mode-shape fields sampled on a shared physical spatial reference.
///
/// Preserves both 3D vibration direction (`[ux, uy, uz]`) and opposite-sign nodal lobe reversals
/// while remaining invariant to global eigenvector sign (`u` vs `-u`) and positive scaling.
/// Returns `None` on empty, mismatched-length, non-finite, or zero-norm vector fields.
pub fn compute_modal_vector_mac(
    a: &[[f32; 3]],
    b: &[[f32; 3]],
    sample_mask: Option<&[bool]>,
) -> Option<f64> {
    if a.is_empty() || a.len() != b.len() {
        return None;
    }
    if let Some(mask) = sample_mask {
        if mask.len() != a.len() {
            return None;
        }
    }
    let mut dot = 0.0_f64;
    let mut na = 0.0_f64;
    let mut nb = 0.0_f64;
    let mut active = 0usize;
    for (idx, (va, vb)) in a.iter().zip(b.iter()).enumerate() {
        if sample_mask.is_some_and(|m| !m[idx]) {
            continue;
        }
        active += 1;
        for c in 0..3 {
            let fa = f64::from(va[c]);
            let fb = f64::from(vb[c]);
            if !fa.is_finite() || !fb.is_finite() {
                return None;
            }
            dot += fa * fb;
            na += fa * fa;
            nb += fb * fb;
        }
    }
    let denom = na * nb;
    if active == 0 || !denom.is_finite() || denom <= 1e-30 {
        return None;
    }
    let mac = (dot * dot) / denom;
    if mac.is_finite() {
        Some(mac.clamp(0.0, 1.0))
    } else {
        None
    }
}

/// Computes the invariant canonical subspace MAC (`min_j cos^2(theta_j) ∈ [0.0, 1.0]`, the minimum
/// squared cosine of principal angles between two `m`-dimensional signed 3D vector eigenspaces).
///
/// For `m = 1`, reduces identically to [`compute_modal_vector_mac`].
/// For `m >= 2` (e.g., frequency-degenerate bending doublets on square or axisymmetric parts whose
/// eigenvectors rotate arbitrarily within their 2D eigenspace between meshes), orthonormalizes
/// both subspaces (`Q_c`, `Q_f`) via two-pass Modified Gram-Schmidt and computes the minimum
/// eigenvalue of `B^T B` where `B = Q_c^T Q_f`.
///
/// Fails closed (`None`) on mismatched dimensions, non-finite values, or rank-deficient
/// (linearly dependent) mode sets so duplicated eigenvectors cannot fake a valid subspace.
pub fn compute_modal_subspace_mac(
    coarse_vecs: &[&[[f32; 3]]],
    fine_vecs: &[&[[f32; 3]]],
    sample_mask: Option<&[bool]>,
) -> Option<f64> {
    let m = coarse_vecs.len();
    if m == 0 || fine_vecs.len() != m {
        return None;
    }
    if m == 1 {
        return compute_modal_vector_mac(coarse_vecs[0], fine_vecs[0], sample_mask);
    }
    let n_pts = coarse_vecs[0].len();
    if n_pts == 0
        || coarse_vecs.iter().any(|v| v.len() != n_pts)
        || fine_vecs.iter().any(|v| v.len() != n_pts)
    {
        return None;
    }
    if let Some(mask) = sample_mask {
        if mask.len() != n_pts {
            return None;
        }
    }

    let active_indices: Vec<usize> = match sample_mask {
        Some(mask) => mask
            .iter()
            .enumerate()
            .filter_map(|(i, &ok)| ok.then_some(i))
            .collect(),
        None => (0..n_pts).collect(),
    };
    let dim = active_indices.len().checked_mul(3)?;
    if dim < m {
        return None;
    }

    let orthonormalize = |vecs: &[&[[f32; 3]]]| -> Option<Vec<Vec<f64>>> {
        let mut basis: Vec<Vec<f64>> = Vec::with_capacity(m);
        for &src in vecs {
            let mut v = Vec::with_capacity(dim);
            let mut raw_norm_sq = 0.0_f64;
            for &idx in &active_indices {
                let p = src[idx];
                for &comp in &p {
                    let fc = f64::from(comp);
                    if !fc.is_finite() {
                        return None;
                    }
                    raw_norm_sq += fc * fc;
                    v.push(fc);
                }
            }
            let raw_norm = raw_norm_sq.sqrt();
            if !raw_norm.is_finite() || raw_norm <= 1e-15 {
                return None;
            }
            // Two-pass Modified Gram-Schmidt for high numerical orthogonality
            for _pass in 0..2 {
                for b in &basis {
                    let proj: f64 = v.iter().zip(b.iter()).map(|(x, y)| x * y).sum();
                    if !proj.is_finite() {
                        return None;
                    }
                    for (x, &y) in v.iter_mut().zip(b.iter()) {
                        *x -= proj * y;
                    }
                }
            }
            let res_norm = v.iter().map(|x| x * x).sum::<f64>().sqrt();
            // Reject rank-deficient / linearly dependent duplicate mode shapes
            if !res_norm.is_finite() || res_norm <= 1e-4 * raw_norm {
                return None;
            }
            let inv = 1.0 / res_norm;
            for x in &mut v {
                *x *= inv;
            }
            basis.push(v);
        }
        Some(basis)
    };

    let q_c = orthonormalize(coarse_vecs)?;
    let q_f = orthonormalize(fine_vecs)?;

    // Cross-projection B[i][j] = q_c[i] · q_f[j]
    let mut b_mat = vec![vec![0.0_f64; m]; m];
    for (i, qc) in q_c.iter().enumerate() {
        for (j, qf) in q_f.iter().enumerate() {
            let dot: f64 = qc.iter().zip(qf.iter()).map(|(x, y)| x * y).sum();
            if !dot.is_finite() {
                return None;
            }
            b_mat[i][j] = dot;
        }
    }

    // Symmetric PSD Gram matrix G = B^T B; eigenvalues are squared cosines of canonical principal angles
    let mut gram = vec![vec![0.0_f64; m]; m];
    for a in 0..m {
        for b in a..m {
            let mut s = 0.0_f64;
            for row in &b_mat {
                s += row[a] * row[b];
            }
            gram[a][b] = s;
            gram[b][a] = s;
        }
    }

    let (eigvals, _) = jacobi_symmetric_eigen(gram);
    let min_cos2 = *eigvals.first()?;
    if min_cos2.is_finite() {
        Some(min_cos2.clamp(0.0, 1.0))
    } else {
        None
    }
}

/// Deterministic aspect-aware physical reference grid dimensions `[nx, ny, nz]` spanning
/// `[bbox_min, bbox_max]` (64..=512 sample points, resolving both slender beam higher harmonics
/// and 3D cross-sectional twisting/torsion).
pub fn modal_spatial_grid_dims(bbox_min: [f64; 3], bbox_max: [f64; 3]) -> [usize; 3] {
    let spans = [
        (bbox_max[0] - bbox_min[0]).abs().max(1e-6),
        (bbox_max[1] - bbox_min[1]).abs().max(1e-6),
        (bbox_max[2] - bbox_min[2]).abs().max(1e-6),
    ];
    let geo_mean = (spans[0] * spans[1] * spans[2]).cbrt().max(1e-6);
    let mut dims = [8usize; 3];
    for a in 0..3 {
        let ratio = (spans[a] / geo_mean).clamp(0.05, 25.0);
        let d = (8.0 * ratio.sqrt()).round().clamp(4.0, 16.0) as usize;
        dims[a] = d;
    }
    // Keep total sample count bounded <= 512 deterministically
    while dims[0] * dims[1] * dims[2] > 512 {
        let max_axis = if dims[0] >= dims[1] && dims[0] >= dims[2] {
            0
        } else if dims[1] >= dims[2] {
            1
        } else {
            2
        };
        if dims[max_axis] <= 4 {
            break;
        }
        dims[max_axis] -= 1;
    }
    dims
}

/// Samples solved 3D FEM modal eigenvectors (`u_mode` at `node_coords`) onto a common physical
/// reference grid spanning `[bbox_min, bbox_max]` using smooth k-nearest inverse-distance weighting.
fn sample_modal_vector_field_set(
    node_coords: &[[f64; 3]],
    mode_dofs: &[&[f64]],
    boundary_companions: &[(f64, &[f64])],
    bbox_min: [f64; 3],
    bbox_max: [f64; 3],
    search_radius: f64,
) -> Option<ModalVectorFieldSet> {
    if node_coords.is_empty()
        || mode_dofs.is_empty()
        || bbox_min.iter().any(|v| !v.is_finite())
        || bbox_max.iter().any(|v| !v.is_finite())
        || (0..3).any(|a| bbox_max[a] < bbox_min[a])
    {
        return None;
    }
    let ndof = node_coords.len().checked_mul(3)?;
    if mode_dofs.iter().any(|u| u.len() < ndof)
        || boundary_companions
            .iter()
            .any(|(f, u)| !f.is_finite() || *f <= 0.0 || u.len() < ndof)
    {
        return None;
    }

    let grid_dims = modal_spatial_grid_dims(bbox_min, bbox_max);
    let [nx, ny, nz] = grid_dims;
    let total_samples = nx.checked_mul(ny)?.checked_mul(nz)?;
    let step = [
        (bbox_max[0] - bbox_min[0]).abs() / (nx as f64),
        (bbox_max[1] - bbox_min[1]).abs() / (ny as f64),
        (bbox_max[2] - bbox_min[2]).abs() / (nz as f64),
    ];
    let cell_diag_half = 0.5 * (step[0] * step[0] + step[1] * step[1] + step[2] * step[2]).sqrt();
    let base_search = if search_radius.is_finite() && search_radius > 1e-4 {
        search_radius
    } else {
        cell_diag_half.max(1e-3)
    };
    let support_radius = (1.5 * base_search).max(1.25 * cell_diag_half).max(1e-3);
    let support_r2 = support_radius * support_radius;
    let eps_d2 = (0.05 * support_radius).powi(2).max(1e-12);

    let to_cell = |coord: f64| -> i64 {
        let q = (coord / support_radius).floor();
        if !q.is_finite() {
            0
        } else {
            q.clamp(-1.0e12, 1.0e12) as i64
        }
    };
    let mut spatial_hash: HashMap<(i64, i64, i64), Vec<usize>> = HashMap::new();
    for (nid, &nc) in node_coords.iter().enumerate() {
        if !nc[0].is_finite() || !nc[1].is_finite() || !nc[2].is_finite() {
            return None;
        }
        spatial_hash
            .entry((to_cell(nc[0]), to_cell(nc[1]), to_cell(nc[2])))
            .or_default()
            .push(nid);
    }

    let mut sample_valid = vec![false; total_samples];
    // Per-sample IDW interpolation stencil (up to 4 nearest FEM nodes within support_radius)
    let mut stencils: Vec<Vec<(usize, f64)>> = vec![Vec::new(); total_samples];

    for iz in 0..nz {
        let pz = bbox_min[2] + (iz as f64 + 0.5) * step[2];
        let gz = to_cell(pz);
        for iy in 0..ny {
            let py = bbox_min[1] + (iy as f64 + 0.5) * step[1];
            let gy = to_cell(py);
            for ix in 0..nx {
                let px = bbox_min[0] + (ix as f64 + 0.5) * step[0];
                let gx = to_cell(px);
                let sidx = ix + nx * (iy + ny * iz);

                // Keep up to 4 closest nodes within support_radius
                let mut nearest: [(usize, f64); 4] = [(0, f64::INFINITY); 4];
                let mut count = 0usize;
                for dx in -1i64..=1 {
                    for dy in -1i64..=1 {
                        for dz in -1i64..=1 {
                            if let Some(bucket) = spatial_hash.get(&(gx + dx, gy + dy, gz + dz)) {
                                for &nid in bucket {
                                    let nc = node_coords[nid];
                                    let d2 = (nc[0] - px).powi(2)
                                        + (nc[1] - py).powi(2)
                                        + (nc[2] - pz).powi(2);
                                    if d2 > support_r2 {
                                        continue;
                                    }
                                    if count < 4 {
                                        nearest[count] = (nid, d2);
                                        count += 1;
                                        let mut pos = count - 1;
                                        while pos > 0 && nearest[pos].1 < nearest[pos - 1].1 {
                                            nearest.swap(pos, pos - 1);
                                            pos -= 1;
                                        }
                                    } else if d2 < nearest[3].1 {
                                        nearest[3] = (nid, d2);
                                        let mut pos = 3usize;
                                        while pos > 0 && nearest[pos].1 < nearest[pos - 1].1 {
                                            nearest.swap(pos, pos - 1);
                                            pos -= 1;
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
                if count == 0 {
                    continue;
                }
                sample_valid[sidx] = true;
                if nearest[0].1 <= 1e-18 {
                    stencils[sidx].push((nearest[0].0, 1.0));
                } else {
                    let mut w_sum = 0.0_f64;
                    let mut raw_w = [(0usize, 0.0_f64); 4];
                    for k in 0..count {
                        let w = 1.0 / (nearest[k].1 + eps_d2);
                        raw_w[k] = (nearest[k].0, w);
                        w_sum += w;
                    }
                    if w_sum > 0.0 && w_sum.is_finite() {
                        let inv_w = 1.0 / w_sum;
                        for &(nid, w) in raw_w.iter().take(count) {
                            stencils[sidx].push((nid, w * inv_w));
                        }
                    }
                }
            }
        }
    }

    let project_mode = |u_mode: &[f64]| -> Vec<[f32; 3]> {
        let mut raw_vecs = vec![[0.0_f64; 3]; total_samples];
        let mut max_norm = 0.0_f64;
        for sidx in 0..total_samples {
            if !sample_valid[sidx] {
                continue;
            }
            let mut acc = [0.0_f64; 3];
            for &(nid, w) in &stencils[sidx] {
                let base = 3 * nid;
                acc[0] += w * u_mode[base];
                acc[1] += w * u_mode[base + 1];
                acc[2] += w * u_mode[base + 2];
            }
            let nrm = (acc[0] * acc[0] + acc[1] * acc[1] + acc[2] * acc[2]).sqrt();
            if nrm.is_finite() && nrm > max_norm {
                max_norm = nrm;
            }
            raw_vecs[sidx] = acc;
        }
        let inv_scale = if max_norm.is_finite() && max_norm > 1e-15 {
            1.0 / max_norm
        } else {
            1.0
        };
        raw_vecs
            .into_iter()
            .map(|v| {
                [
                    (v[0] * inv_scale) as f32,
                    (v[1] * inv_scale) as f32,
                    (v[2] * inv_scale) as f32,
                ]
            })
            .collect()
    };

    let mode_vectors: Vec<Vec<[f32; 3]>> = mode_dofs.iter().map(|u| project_mode(u)).collect();
    let sampled_companions: Vec<(f64, Vec<[f32; 3]>)> = boundary_companions
        .iter()
        .map(|&(freq_hz, u)| (freq_hz, project_mode(u)))
        .collect();

    Some(ModalVectorFieldSet {
        bbox_min,
        bbox_max,
        grid_dims,
        sample_valid,
        mode_vectors,
        boundary_degenerate_companions: sampled_companions,
    })
}

/// Tight relative spacing threshold (`2.0%`) for grouping genuinely degenerate eigenmode clusters
/// (such as bending doublets on square or axisymmetric cross-sections).
const DEGENERATE_CLUSTER_MAX_REL_GAP: f64 = 0.02;
/// Maximum total relative frequency span (`2.5%`) across a single degenerate cluster to prevent
/// chaining distinct adjacent modes into one oversized subspace.
const DEGENERATE_CLUSTER_MAX_REL_SPAN: f64 = 0.025;
/// Minimum number of shared physical 3D sample points required for directional mode tracking.
const MIN_MODAL_COMMON_SPATIAL_SAMPLES: usize = 8;

/// Groups sorted modal frequencies into degenerate eigenspace clusters (`<= 2.0%` adjacent gap,
/// `<= 2.5%` total cluster span). Returns `(clusters, cluster_of_mode)`.
fn detect_degenerate_mode_clusters(modes: &[ModalMode], n: usize) -> (Vec<Vec<usize>>, Vec<usize>) {
    let mut order: Vec<usize> = (0..n).collect();
    order.sort_by(|&a, &b| {
        let fa = modes.get(a).map_or(f64::INFINITY, |m| m.frequency_hz);
        let fb = modes.get(b).map_or(f64::INFINITY, |m| m.frequency_hz);
        fa.total_cmp(&fb).then_with(|| a.cmp(&b))
    });

    let mut clusters: Vec<Vec<usize>> = Vec::new();
    let mut cluster_of = vec![0usize; n];
    for &idx in &order {
        let f_cur = modes.get(idx).map_or(f64::NAN, |m| m.frequency_hz);
        let attach = if let Some(last_cluster) = clusters.last() {
            let first_idx = last_cluster.first().copied().unwrap_or(idx);
            let prev_idx = last_cluster.last().copied().unwrap_or(idx);
            let f_start = modes.get(first_idx).map_or(f64::NAN, |m| m.frequency_hz);
            let f_prev = modes.get(prev_idx).map_or(f64::NAN, |m| m.frequency_hz);
            if f_cur.is_finite()
                && f_prev.is_finite()
                && f_start.is_finite()
                && f_cur > 1e-12
                && f_prev > 1e-12
                && f_start > 1e-12
            {
                let adj_gap = (f_cur - f_prev).abs() / f_cur.max(f_prev);
                let total_span = (f_cur - f_start).abs() / f_cur.max(f_start);
                adj_gap <= DEGENERATE_CLUSTER_MAX_REL_GAP
                    && total_span <= DEGENERATE_CLUSTER_MAX_REL_SPAN
            } else {
                false
            }
        } else {
            false
        };
        if attach {
            let cid = clusters.len() - 1;
            if let Some(c) = clusters.last_mut() {
                c.push(idx);
            }
            cluster_of[idx] = cid;
        } else {
            let cid = clusters.len();
            clusters.push(vec![idx]);
            cluster_of[idx] = cid;
        }
    }
    (clusters, cluster_of)
}

/// Exact `O(n^3)` Kuhn-Munkres (Hungarian) minimum-cost bipartite assignment solver.
/// Returns a bijection `perm` where row `i` is matched to column `perm[i]`.
fn solve_min_cost_assignment_hungarian(cost: &[Vec<f64>]) -> Vec<usize> {
    let n = cost.len();
    if n == 0 {
        return Vec::new();
    }
    let mut u = vec![0.0_f64; n + 1];
    let mut v = vec![0.0_f64; n + 1];
    let mut p = vec![0usize; n + 1];
    let mut way = vec![0usize; n + 1];

    for i in 1..=n {
        p[0] = i;
        let mut j0 = 0usize;
        let mut minv = vec![f64::INFINITY; n + 1];
        let mut used = vec![false; n + 1];

        for _step in 0..=n {
            used[j0] = true;
            let i0 = p[j0];
            if i0 == 0 || i0 > n {
                break;
            }
            let mut delta = f64::INFINITY;
            let mut j1 = 0usize;
            for j in 1..=n {
                if used[j] {
                    continue;
                }
                let raw_c = cost
                    .get(i0 - 1)
                    .and_then(|row| row.get(j - 1))
                    .copied()
                    .unwrap_or(1.0e6);
                let safe_c = if raw_c.is_finite() {
                    raw_c.clamp(-1.0e6, 1.0e6)
                } else {
                    1.0e6
                };
                let cur = safe_c - u[i0] - v[j];
                if cur < minv[j] {
                    minv[j] = cur;
                    way[j] = j0;
                }
                if j1 == 0 || minv[j] < delta {
                    delta = minv[j];
                    j1 = j;
                }
            }
            if j1 == 0 || !delta.is_finite() {
                break;
            }
            for j in 0..=n {
                if used[j] {
                    u[p[j]] += delta;
                    v[j] -= delta;
                } else {
                    minv[j] -= delta;
                }
            }
            j0 = j1;
            if p[j0] == 0 {
                break;
            }
        }

        for _aug in 0..=n {
            let j1 = way[j0];
            p[j0] = p[j1];
            j0 = j1;
            if j0 == 0 {
                break;
            }
        }
    }

    let mut perm = vec![0usize; n];
    let mut seen_row = vec![false; n];
    let mut seen_col = vec![false; n];
    for (j, &row_1based) in p.iter().enumerate().skip(1) {
        if row_1based >= 1 && row_1based <= n && j >= 1 && j <= n {
            perm[row_1based - 1] = j - 1;
            seen_row[row_1based - 1] = true;
            seen_col[j - 1] = true;
        }
    }
    if seen_row.iter().all(|&b| b) && seen_col.iter().all(|&b| b) {
        perm
    } else {
        (0..n).collect()
    }
}

/// Finds the globally optimal 1-to-1 coarse-to-fine mode pairing minimizing joint directional
/// mode-shape mismatch and frequency/mode-group plausibility cost (exact Hungarian assignment
/// for any `n`, never greedy and never allowing cross-group frequency jumps like `834 Hz <-> 5001 Hz`
/// to steal a pairing on tiny MAC noise).
fn find_best_mode_permutation(
    shape_mac_mat: &[Vec<f64>],
    raw_mac_mat: &[Vec<f64>],
    rel_df_mat: &[Vec<f64>],
    log_df_mat: &[Vec<f64>],
    freq_tol_pct: f64,
    min_required_mac: f64,
) -> Vec<usize> {
    let n = shape_mac_mat.len();
    if n == 0 {
        return Vec::new();
    }
    // Maximum plausible single-mode frequency ratio across coarse-to-fine refinement (allows
    // genuine unconverged shifts up to ~2x while blocking cross-harmonic jumps like 6x).
    let max_plausible_log_df = (1.0 + (freq_tol_pct / 100.0).max(0.50)).max(2.0).ln();

    let mut cost = vec![vec![0.0_f64; n]; n];
    for (fi, cost_row) in cost.iter_mut().enumerate().take(n) {
        for (ci, slot) in cost_row.iter_mut().enumerate().take(n) {
            let shape_mac = shape_mac_mat
                .get(fi)
                .and_then(|r| r.get(ci))
                .copied()
                .unwrap_or(0.0)
                .clamp(0.0, 1.0);
            let raw_mac = raw_mac_mat
                .get(fi)
                .and_then(|r| r.get(ci))
                .copied()
                .unwrap_or(0.0)
                .clamp(0.0, 1.0);
            let rel_df = rel_df_mat
                .get(fi)
                .and_then(|r| r.get(ci))
                .copied()
                .unwrap_or(f64::INFINITY);
            let log_df = log_df_mat
                .get(fi)
                .and_then(|r| r.get(ci))
                .copied()
                .unwrap_or(f64::INFINITY);

            let safe_log_df = if log_df.is_finite() {
                log_df.clamp(0.0, 20.0)
            } else {
                20.0
            };

            // 1. Directional/subspace shape cost (primary physical identity gate)
            let shape_cost = (1.0 - shape_mac) + 0.02 * (1.0 - raw_mac);
            let mac_gate_penalty = if shape_mac >= min_required_mac {
                0.0
            } else {
                2.0 + 4.0 * (min_required_mac - shape_mac)
            };

            // 2. Frequency/mode-group plausibility cost (blocks cross-group swaps such as
            //    834 Hz <-> 5001 Hz while preserving genuine nearby mode-crossing tracking)
            let freq_smooth_cost = 1.5 * safe_log_df;
            let cross_group_penalty = if safe_log_df > max_plausible_log_df {
                10.0 * (safe_log_df - max_plausible_log_df) + 6.0
            } else {
                0.0
            };
            let freq_tol_penalty = if rel_df.is_finite() && rel_df > freq_tol_pct {
                (0.25 * ((rel_df - freq_tol_pct) / freq_tol_pct.max(1.0))).min(1.5)
            } else if !rel_df.is_finite() {
                5.0
            } else {
                0.0
            };

            // 3. Deterministic identity tie-breaker for exact ties inside symmetric doublets
            let tie_break = 1e-6 * ((fi as f64) - (ci as f64)).abs();

            *slot = shape_cost
                + mac_gate_penalty
                + freq_smooth_cost
                + cross_group_penalty
                + freq_tol_penalty
                + tie_break;
        }
    }

    solve_min_cost_assignment_hungarian(&cost)
}

/// Verifies that coarse and fine [`ModalAnalysisResult`] solves represent the exact same physical
/// model, material, boundary conditions, and (when certified) cryptographic model binding.
fn verify_modal_convergence_provenance(
    coarse: &ModalAnalysisResult,
    fine: &ModalAnalysisResult,
    fail_reasons: &mut Vec<String>,
) {
    let cp = &coarse.model_provenance;
    let fp = &fine.model_provenance;

    if cp.model_kind != fp.model_kind {
        fail_reasons.push(format!(
            "Model provenance mismatch: model_kind {:?} != {:?}.",
            cp.model_kind, fp.model_kind
        ));
    }
    let bc_invalid = |bc: &str| {
        let t = bc.trim();
        t.is_empty() || t == "Unspecified" || t == "FailedBeforeSolve"
    };
    if bc_invalid(&cp.boundary_condition) || bc_invalid(&fp.boundary_condition) {
        fail_reasons.push(format!(
            "Missing boundary-condition provenance (coarse='{}', fine='{}').",
            cp.boundary_condition, fp.boundary_condition
        ));
    } else if cp.boundary_condition != fp.boundary_condition {
        fail_reasons.push(format!(
            "Boundary-condition provenance mismatch: coarse '{}' != fine '{}'.",
            cp.boundary_condition, fp.boundary_condition
        ));
    }

    if cp.material_name.trim().is_empty() || fp.material_name.trim().is_empty() {
        fail_reasons.push(format!(
            "Missing material provenance (coarse='{}', fine='{}').",
            cp.material_name, fp.material_name
        ));
    } else if cp.material_name != fp.material_name {
        fail_reasons.push(format!(
            "Material provenance mismatch: coarse '{}' != fine '{}'.",
            cp.material_name, fp.material_name
        ));
    }

    let valid_mat = |p: &ModalModelProvenance| {
        p.youngs_modulus_mpa.is_finite()
            && p.youngs_modulus_mpa > 0.0
            && p.poissons_ratio.is_finite()
            && (0.0..0.5).contains(&p.poissons_ratio)
            && p.density_g_cm3.is_finite()
            && p.density_g_cm3 > 0.0
    };
    if !valid_mat(cp) || !valid_mat(fp) {
        fail_reasons.push(
            "Invalid or missing material elastic/density provenance constants in coarse/fine modal results."
                .into(),
        );
    } else {
        let e_rel = (cp.youngs_modulus_mpa - fp.youngs_modulus_mpa).abs()
            / cp.youngs_modulus_mpa.max(fp.youngs_modulus_mpa);
        let nu_abs = (cp.poissons_ratio - fp.poissons_ratio).abs();
        let rho_rel =
            (cp.density_g_cm3 - fp.density_g_cm3).abs() / cp.density_g_cm3.max(fp.density_g_cm3);
        if e_rel > 1e-6 || nu_abs > 1e-6 || rho_rel > 1e-6 {
            fail_reasons.push(format!(
                "Material property provenance mismatch: coarse (E={:.1}, nu={:.4}, rho={:.4}) != fine (E={:.1}, nu={:.4}, rho={:.4}).",
                cp.youngs_modulus_mpa,
                cp.poissons_ratio,
                cp.density_g_cm3,
                fp.youngs_modulus_mpa,
                fp.poissons_ratio,
                fp.density_g_cm3
            ));
        }
    }

    match (&coarse.integrity, &fine.integrity) {
        (Some(cc), Some(fc)) => {
            if !coarse.verify_integrity() {
                fail_reasons
                    .push("Coarse modal Schema v3 integrity certificate is invalid.".into());
            }
            if !fine.verify_integrity() {
                fail_reasons.push("Fine modal Schema v3 integrity certificate is invalid.".into());
            }
            if cc.model_hash != fc.model_hash {
                fail_reasons.push(
                    "Model binding provenance mismatch: coarse and fine modal solves have different document model_hash."
                        .into(),
                );
            }
            if !cc.brep_solid_sha256.is_empty()
                && !fc.brep_solid_sha256.is_empty()
                && cc.brep_solid_sha256 != fc.brep_solid_sha256
            {
                fail_reasons.push(
                    "Geometry provenance mismatch: coarse and fine modal solves have different B-Rep solid SHA-256."
                        .into(),
                );
            }
            if !cc.material_fingerprint_sha256.is_empty()
                && !fc.material_fingerprint_sha256.is_empty()
                && cc.material_fingerprint_sha256 != fc.material_fingerprint_sha256
            {
                fail_reasons.push(
                    "Material fingerprint SHA-256 mismatch between coarse and fine modal solves."
                        .into(),
                );
            }
            if !cc.tnp_registry_sha256.is_empty()
                && !fc.tnp_registry_sha256.is_empty()
                && cc.tnp_registry_sha256 != fc.tnp_registry_sha256
            {
                fail_reasons.push(
                    "TNP topology registry SHA-256 mismatch between coarse and fine modal solves."
                        .into(),
                );
            }
        }
        (Some(_), None) | (None, Some(_)) => {
            fail_reasons.push(
                "Provenance mismatch: cannot mix certified and uncertified modal solves in convergence verification."
                    .into(),
            );
        }
        (None, None) => {}
    }
}

/// Evaluates real multi-mesh modal convergence and signed 3D vector / degenerate-subspace
/// mode-shape tracking (`MAC`) between a coarse and a strictly refined fine
/// [`ModalAnalysisResult`], with optional analytical reference check.
///
/// Fails closed to [`ModalConvergenceStatus::MultiMeshUnconverged`] if:
/// - either solve failed numerical invariants or is not `FemStatus::Valid`,
/// - `fine.num_elements <= coarse.num_elements`,
/// - model, material, boundary-condition, or cryptographic binding provenance mismatches,
/// - directional 3D vector mode-shape evidence ([`ModalVectorFieldSet`]) is missing, mismatched,
///   or has insufficient shared spatial support (never falls back to unsigned scalar `|u|`),
/// - any tracked mode shifts by more than `max_freq_change_pct`,
/// - any tracked mode's directional or degenerate-subspace MAC drops below `min_required_mac`,
/// - or `analytical_f1_hz` deviates by more than `max_freq_change_pct.max(5.0)%`.
pub fn assess_modal_mesh_convergence(
    coarse: &ModalAnalysisResult,
    fine: &ModalAnalysisResult,
    max_freq_change_pct: f64,
    min_required_mac: f64,
    analytical_f1_hz: Option<f64>,
) -> ModalConvergenceEvidence {
    let freq_tol = if max_freq_change_pct.is_finite() && max_freq_change_pct > 0.0 {
        max_freq_change_pct
    } else {
        5.0
    };
    let mac_tol = if min_required_mac.is_finite() && (0.0..=1.0).contains(&min_required_mac) {
        min_required_mac
    } else {
        0.80
    };

    let make_unconverged =
        |reasons: &[String],
         max_df: Option<f64>,
         min_mac: Option<f64>,
         tracked: Vec<ModalModeTrackingPair>,
         anal_err: Option<f64>| ModalConvergenceEvidence {
            status: ModalConvergenceStatus::MultiMeshUnconverged,
            converged: false,
            mesh_levels_evaluated: 2,
            coarse_num_elements: Some(coarse.num_elements),
            fine_num_elements: Some(fine.num_elements),
            max_frequency_change_pct: max_df,
            min_mode_shape_correlation_mac: min_mac,
            max_allowed_frequency_change_pct: freq_tol,
            min_required_mac: mac_tol,
            tracked_modes: tracked,
            analytical_reference_hz: analytical_f1_hz,
            analytical_relative_error_pct: anal_err,
            summary: format!(
                "MultiMeshUnconverged ({} -> {} elements): {}",
                coarse.num_elements,
                fine.num_elements,
                reasons.join(" | ")
            ),
        };

    let mut fail_reasons: Vec<String> = Vec::new();
    if coarse.status != FemStatus::Valid || coarse.verify_numerical_invariants().is_err() {
        fail_reasons.push(format!(
            "Coarse modal solve is invalid or failed numerical invariants (status={:?}).",
            coarse.status
        ));
    }
    if fine.status != FemStatus::Valid || fine.verify_numerical_invariants().is_err() {
        fail_reasons.push(format!(
            "Fine modal solve is invalid or failed numerical invariants (status={:?}).",
            fine.status
        ));
    }
    if fine.num_elements <= coarse.num_elements {
        fail_reasons.push(format!(
            "Fine mesh ({} elements) is not strictly refined over coarse mesh ({} elements).",
            fine.num_elements, coarse.num_elements
        ));
    }
    verify_modal_convergence_provenance(coarse, fine, &mut fail_reasons);

    let n = coarse.modes.len().min(fine.modes.len());
    if n == 0 {
        fail_reasons.push("No overlapping modes available for convergence comparison.".into());
        return make_unconverged(&fail_reasons, None, None, Vec::new(), None);
    }

    // Require genuine signed 3D vector mode-shape evidence on a compatible physical reference grid.
    let (Some(coarse_vf), Some(fine_vf)) = (
        coarse.mode_shape_fields.as_ref(),
        fine.mode_shape_fields.as_ref(),
    ) else {
        fail_reasons.push(
            "Missing directional 3D vector mode-shape evidence (unsigned scalar amplitudes alone cannot verify modal identity)."
                .into(),
        );
        return make_unconverged(&fail_reasons, None, None, Vec::new(), None);
    };

    let mut field_ok = true;
    let c_diag = ((coarse_vf.bbox_max[0] - coarse_vf.bbox_min[0]).powi(2)
        + (coarse_vf.bbox_max[1] - coarse_vf.bbox_min[1]).powi(2)
        + (coarse_vf.bbox_max[2] - coarse_vf.bbox_min[2]).powi(2))
    .sqrt();
    let f_diag = ((fine_vf.bbox_max[0] - fine_vf.bbox_min[0]).powi(2)
        + (fine_vf.bbox_max[1] - fine_vf.bbox_min[1]).powi(2)
        + (fine_vf.bbox_max[2] - fine_vf.bbox_min[2]).powi(2))
    .sqrt();
    let ref_diag = c_diag.max(f_diag);
    if !ref_diag.is_finite() || ref_diag <= 1e-9 {
        fail_reasons
            .push("Degenerate or non-finite spatial bounding box in mode_shape_fields.".into());
        field_ok = false;
    } else if (0..3).any(|a| {
        (coarse_vf.bbox_min[a] - fine_vf.bbox_min[a]).abs() > 0.01 * ref_diag
            || (coarse_vf.bbox_max[a] - fine_vf.bbox_max[a]).abs() > 0.01 * ref_diag
    }) {
        fail_reasons.push(
            "Physical bounding-box mismatch between coarse and fine directional mode-shape fields."
                .into(),
        );
        field_ok = false;
    }

    let n_grid = coarse_vf
        .grid_dims
        .iter()
        .try_fold(1usize, |acc, &d| acc.checked_mul(d))
        .unwrap_or(0);
    if coarse_vf.grid_dims != fine_vf.grid_dims
        || n_grid == 0
        || coarse_vf.sample_valid.len() != n_grid
        || fine_vf.sample_valid.len() != n_grid
        || coarse_vf.mode_vectors.len() < n
        || fine_vf.mode_vectors.len() < n
        || coarse_vf
            .mode_vectors
            .iter()
            .take(n)
            .any(|v| v.len() != n_grid)
        || fine_vf
            .mode_vectors
            .iter()
            .take(n)
            .any(|v| v.len() != n_grid)
    {
        fail_reasons.push(
            "Incompatible directional 3D vector mode-shape grid dimensions or vector counts between coarse and fine solves."
                .into(),
        );
        field_ok = false;
    }

    let common_mask: Vec<bool> = if field_ok {
        coarse_vf
            .sample_valid
            .iter()
            .zip(fine_vf.sample_valid.iter())
            .map(|(&c, &f)| c && f)
            .collect()
    } else {
        Vec::new()
    };
    let coarse_valid_count = coarse_vf.sample_valid.iter().filter(|&&b| b).count();
    let fine_valid_count = fine_vf.sample_valid.iter().filter(|&&b| b).count();
    let common_valid_count = common_mask.iter().filter(|&&b| b).count();
    let min_side_valid = coarse_valid_count.min(fine_valid_count);

    if field_ok
        && (common_valid_count < MIN_MODAL_COMMON_SPATIAL_SAMPLES
            || common_valid_count * 100 < 50 * min_side_valid)
    {
        fail_reasons.push(format!(
            "Insufficient shared 3D spatial support for directional mode tracking (common={common_valid_count}, coarse={coarse_valid_count}, fine={fine_valid_count})."
        ));
        field_ok = false;
    }

    if !field_ok {
        return make_unconverged(&fail_reasons, None, None, Vec::new(), None);
    }

    let mut raw_mac_mat = vec![vec![0.0_f64; n]; n];
    let mut rel_df_mat = vec![vec![f64::INFINITY; n]; n];
    let mut log_df_mat = vec![vec![f64::INFINITY; n]; n];
    let mut mac_missing = false;
    for fi in 0..n {
        for ci in 0..n {
            let f_fine = fine.modes[fi].frequency_hz;
            let f_coarse = coarse.modes[ci].frequency_hz;
            if f_fine.is_finite() && f_coarse.is_finite() && f_fine > 1e-12 && f_coarse > 1e-12 {
                rel_df_mat[fi][ci] = ((f_fine - f_coarse).abs() / f_fine) * 100.0;
                log_df_mat[fi][ci] = (f_fine / f_coarse).ln().abs();
            }
            match compute_modal_vector_mac(
                &fine_vf.mode_vectors[fi],
                &coarse_vf.mode_vectors[ci],
                Some(&common_mask),
            ) {
                Some(m) => raw_mac_mat[fi][ci] = m,
                None => {
                    raw_mac_mat[fi][ci] = 0.0;
                    mac_missing = true;
                }
            }
        }
    }
    if mac_missing {
        fail_reasons.push(
            "Directional 3D vector MAC could not be evaluated (zero-norm or non-finite mode shape)."
                .into(),
        );
    }

    // Detect genuine frequency-degenerate mode clusters (e.g. square-beam Y/Z bending doublets)
    // and evaluate invariant canonical principal-angle subspace MAC across equal-size clusters,
    // including boundary-truncated degenerate companions when `n` slices through a multiplet.
    let (fine_clusters, fine_cluster_of) = detect_degenerate_mode_clusters(&fine.modes, n);
    let (coarse_clusters, coarse_cluster_of) = detect_degenerate_mode_clusters(&coarse.modes, n);

    fn build_modal_cluster_basis<'a>(
        modes: &[ModalMode],
        vf: &'a ModalVectorFieldSet,
        members: &[usize],
        n: usize,
        n_grid: usize,
    ) -> Vec<&'a [[f32; 3]]> {
        let mut basis: Vec<&'a [[f32; 3]]> = members
            .iter()
            .map(|&idx| vf.mode_vectors[idx].as_slice())
            .collect();
        // Complete a boundary-truncated degenerate multiplet ONLY for the cluster containing mode `n - 1`
        if members.contains(&(n - 1)) {
            let mut f_start = f64::INFINITY;
            let mut f_prev = 0.0_f64;
            for &idx in members {
                let f = modes[idx].frequency_hz;
                if f.is_finite() && f > 1e-12 {
                    f_start = f_start.min(f);
                    f_prev = f_prev.max(f);
                }
            }
            if f_start.is_finite() && f_prev > 1e-12 {
                let mut added = 0usize;
                for extra_idx in n..modes.len().min(vf.mode_vectors.len()) {
                    let f_cand = modes[extra_idx].frequency_hz;
                    let vec_slice = vf.mode_vectors[extra_idx].as_slice();
                    if added >= 3
                        || vec_slice.len() != n_grid
                        || !f_cand.is_finite()
                        || f_cand <= 1e-12
                    {
                        break;
                    }
                    let adj_gap = (f_cand - f_prev).abs() / f_cand.max(f_prev);
                    let total_span = (f_cand - f_start).abs() / f_cand.max(f_start);
                    if f_cand + 1e-6 >= f_prev
                        && adj_gap <= DEGENERATE_CLUSTER_MAX_REL_GAP
                        && total_span <= DEGENERATE_CLUSTER_MAX_REL_SPAN
                    {
                        basis.push(vec_slice);
                        f_prev = f_cand;
                        added += 1;
                    } else {
                        break;
                    }
                }
                if modes.len() == n {
                    for (cfreq, cvec) in &vf.boundary_degenerate_companions {
                        let f_cand = *cfreq;
                        let vec_slice = cvec.as_slice();
                        if added >= 3
                            || vec_slice.len() != n_grid
                            || !f_cand.is_finite()
                            || f_cand <= 1e-12
                        {
                            break;
                        }
                        let adj_gap = (f_cand - f_prev).abs() / f_cand.max(f_prev);
                        let total_span = (f_cand - f_start).abs() / f_cand.max(f_start);
                        if f_cand + 1e-6 >= f_prev
                            && adj_gap <= DEGENERATE_CLUSTER_MAX_REL_GAP
                            && total_span <= DEGENERATE_CLUSTER_MAX_REL_SPAN
                        {
                            basis.push(vec_slice);
                            f_prev = f_cand;
                            added += 1;
                        } else {
                            break;
                        }
                    }
                }
            }
        }
        basis
    }

    let fine_cluster_bases: Vec<Vec<&[[f32; 3]]>> = fine_clusters
        .iter()
        .map(|members| build_modal_cluster_basis(&fine.modes, fine_vf, members, n, n_grid))
        .collect();
    let coarse_cluster_bases: Vec<Vec<&[[f32; 3]]>> = coarse_clusters
        .iter()
        .map(|members| build_modal_cluster_basis(&coarse.modes, coarse_vf, members, n, n_grid))
        .collect();

    let mut subspace_mac_mat: Vec<Vec<Option<f64>>> =
        vec![vec![None; coarse_clusters.len()]; fine_clusters.len()];
    for (fk, f_members) in fine_clusters.iter().enumerate() {
        let f_basis = &fine_cluster_bases[fk];
        if f_basis.len() < 2 {
            continue;
        }
        for (cl, c_members) in coarse_clusters.iter().enumerate() {
            let c_basis = &coarse_cluster_bases[cl];
            if c_members.len() != f_members.len() || c_basis.len() != f_basis.len() {
                continue;
            }
            subspace_mac_mat[fk][cl] =
                compute_modal_subspace_mac(c_basis, f_basis, Some(&common_mask));
        }
    }

    let mut assignment_mac_mat = raw_mac_mat.clone();
    for fi in 0..n {
        let fk = fine_cluster_of[fi];
        if fine_cluster_bases[fk].len() < 2 {
            continue;
        }
        for ci in 0..n {
            let cl = coarse_cluster_of[ci];
            if coarse_clusters[cl].len() == fine_clusters[fk].len()
                && coarse_cluster_bases[cl].len() == fine_cluster_bases[fk].len()
            {
                assignment_mac_mat[fi][ci] = subspace_mac_mat[fk][cl].unwrap_or(0.0);
            }
        }
    }

    let perm = find_best_mode_permutation(
        &assignment_mac_mat,
        &raw_mac_mat,
        &rel_df_mat,
        &log_df_mat,
        freq_tol,
        mac_tol,
    );

    // Only credit invariant subspace MAC when the chosen bijection maps an entire fine degenerate
    // cluster 1-to-1 onto a single equal-size coarse degenerate cluster with matching completed
    // subspace dimension (>= 2).
    let mut matched_subspace_mac_for_fine_cluster: Vec<Option<f64>> =
        vec![None; fine_clusters.len()];
    let mut subspace_clusters_matched = 0usize;
    for (fk, f_members) in fine_clusters.iter().enumerate() {
        if fine_cluster_bases[fk].len() < 2 {
            continue;
        }
        let Some(&first_fi) = f_members.first() else {
            continue;
        };
        let target_cl = coarse_cluster_of[perm[first_fi]];
        if coarse_clusters[target_cl].len() == f_members.len()
            && coarse_cluster_bases[target_cl].len() == fine_cluster_bases[fk].len()
            && f_members
                .iter()
                .all(|&fi| coarse_cluster_of[perm[fi]] == target_cl)
        {
            // Even if subspace_mac_mat is None (rank-deficient degenerate basis!), record Some(0.0)
            // so rank-deficient clusters fail closed instead of falling back to individual MAC.
            let sm = subspace_mac_mat[fk][target_cl].unwrap_or(0.0);
            matched_subspace_mac_for_fine_cluster[fk] = Some(sm);
            if sm >= mac_tol {
                subspace_clusters_matched += 1;
            }
        }
    }

    let mut tracked = Vec::with_capacity(n);
    let mut max_change = 0.0_f64;
    let mut min_mac = 1.0_f64;
    let mut all_freq_ok = true;
    let mut all_mac_ok = true;

    for (fi, &ci) in perm.iter().enumerate() {
        let fm = &fine.modes[fi];
        let cm = &coarse.modes[ci];
        let rel_df = rel_df_mat[fi][ci];
        let fk = fine_cluster_of[fi];
        let mac = matched_subspace_mac_for_fine_cluster[fk].unwrap_or(raw_mac_mat[fi][ci]);
        let freq_ok = rel_df.is_finite() && rel_df <= freq_tol;
        let mac_ok = !mac_missing && mac.is_finite() && mac >= mac_tol;
        if !freq_ok {
            all_freq_ok = false;
        }
        if !mac_ok {
            all_mac_ok = false;
        }
        if rel_df.is_finite() {
            max_change = max_change.max(rel_df);
        } else {
            max_change = f64::INFINITY;
        }
        min_mac = min_mac.min(mac);
        tracked.push(ModalModeTrackingPair {
            fine_mode_index: fm.mode_index,
            matched_coarse_mode_index: cm.mode_index,
            coarse_frequency_hz: cm.frequency_hz,
            fine_frequency_hz: fm.frequency_hz,
            relative_frequency_change_pct: rel_df,
            mode_shape_correlation_mac: mac,
            frequency_within_tolerance: freq_ok,
            mode_shape_matched: mac_ok,
        });
    }

    if !all_freq_ok {
        fail_reasons.push(format!(
            "Modal frequency drift max={max_change:.2}% exceeds tolerance {freq_tol:.2}% across {} tracked mode(s).",
            tracked.len()
        ));
    }
    if !all_mac_ok {
        fail_reasons.push(format!(
            "Directional 3D vector/subspace mode-shape correlation min MAC={min_mac:.3} below threshold {mac_tol:.2}."
        ));
    }

    let mut analytical_err_pct: Option<f64> = None;
    if let Some(f_ref) = analytical_f1_hz {
        if !f_ref.is_finite() || f_ref <= 0.0 {
            fail_reasons.push(format!(
                "Invalid analytical reference frequency {f_ref} Hz."
            ));
        } else if let Some(m1) = fine.modes.first() {
            let err_pct = ((m1.frequency_hz - f_ref).abs() / f_ref) * 100.0;
            analytical_err_pct = Some(err_pct);
            let anal_tol = freq_tol.max(5.0);
            if !err_pct.is_finite() || err_pct > anal_tol {
                fail_reasons.push(format!(
                    "Fine Mode 1 ({:.2} Hz) deviates {err_pct:.2}% from analytical reference ({f_ref:.2} Hz) > {anal_tol:.2}%.",
                    m1.frequency_hz
                ));
            }
        }
    }

    let converged = fail_reasons.is_empty();
    let status = if converged {
        ModalConvergenceStatus::MultiMeshConvergedWithModeTracking
    } else {
        ModalConvergenceStatus::MultiMeshUnconverged
    };
    let subspace_note = if subspace_clusters_matched > 0 {
        format!(", degenerate_subspaces={subspace_clusters_matched}")
    } else {
        String::new()
    };
    let summary = if converged {
        format!(
            "MultiMeshConvergedWithModeTracking: {} -> {} elements, max_df={max_change:.2}% <= {freq_tol:.2}%, min_vector_MAC={min_mac:.3} >= {mac_tol:.2}{subspace_note}{}.",
            coarse.num_elements,
            fine.num_elements,
            analytical_err_pct
                .map(|e| format!(", analytical_err={e:.2}%"))
                .unwrap_or_default()
        )
    } else {
        format!(
            "MultiMeshUnconverged ({} -> {} elements): {}",
            coarse.num_elements,
            fine.num_elements,
            fail_reasons.join(" | ")
        )
    };

    ModalConvergenceEvidence {
        status,
        converged,
        mesh_levels_evaluated: 2,
        coarse_num_elements: Some(coarse.num_elements),
        fine_num_elements: Some(fine.num_elements),
        max_frequency_change_pct: max_change.is_finite().then_some(max_change),
        min_mode_shape_correlation_mac: Some(min_mac),
        max_allowed_frequency_change_pct: freq_tol,
        min_required_mac: mac_tol,
        tracked_modes: tracked,
        analytical_reference_hz: analytical_f1_hz,
        analytical_relative_error_pct: analytical_err_pct,
        summary,
    }
}

/// Evaluates modal mesh convergence across an ordered series of `>= 2` mesh levels (coarsest -> finest).
/// Returns `SingleMeshUnverified` if fewer than 2 levels are provided.
pub fn assess_modal_mesh_convergence_series(
    levels: &[&ModalAnalysisResult],
    max_freq_change_pct: f64,
    min_required_mac: f64,
    analytical_f1_hz: Option<f64>,
) -> ModalConvergenceEvidence {
    if levels.is_empty() {
        return ModalConvergenceEvidence::single_mesh_unverified(0, ModalElementType::Unknown);
    }
    if levels.len() == 1 {
        let single = levels[0];
        return ModalConvergenceEvidence::single_mesh_unverified(
            single.num_elements,
            single.model_provenance.element_type,
        );
    }
    let n_levels = levels.len();
    let prev = levels[n_levels - 2];
    let finest = levels[n_levels - 1];
    let mut ev = assess_modal_mesh_convergence(
        prev,
        finest,
        max_freq_change_pct,
        min_required_mac,
        analytical_f1_hz,
    );
    ev.mesh_levels_evaluated = n_levels;

    // Verify monotonic mesh refinement and provenance consistency across all earlier levels as well
    for win in levels.windows(2) {
        if win[1].num_elements <= win[0].num_elements {
            ev.status = ModalConvergenceStatus::MultiMeshUnconverged;
            ev.converged = false;
            ev.summary = format!(
                "{} | Non-monotonic element count in refinement series ({} -> {}).",
                ev.summary, win[0].num_elements, win[1].num_elements
            );
            break;
        }
        let mut prov_errs = Vec::new();
        verify_modal_convergence_provenance(win[0], win[1], &mut prov_errs);
        if !prov_errs.is_empty() {
            ev.status = ModalConvergenceStatus::MultiMeshUnconverged;
            ev.converged = false;
            ev.summary = format!(
                "{} | Series provenance mismatch: {}",
                ev.summary,
                prov_errs.join(" | ")
            );
            break;
        }
    }
    ev
}

/// Explicit frequency-discrepancy diagnostic comparing a 3D continuum elastic modal analysis
/// against a reduced 1D shaft-bearing Campbell rotordynamics model (explicitly NOT equivalent).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ModalCampbellFrequencyDiscrepancy {
    pub modal_3d_first_mode_hz: f64,
    pub campbell_1d_static_mode1_hz: f64,
    pub campbell_1d_operating_mode1_fwd_hz: f64,
    pub frequency_ratio_modal_over_campbell: f64,
    /// Always `true`: warns explicitly that the two frequencies come from different physical models.
    pub models_are_not_equivalent: bool,
    pub diagnostic_warning: String,
}

/// Strict fail-closed aggregated verdict combining 3D continuum Modal FEM and optional 1D reduced
/// Campbell rotordynamics analysis, carrying full model provenance and discrepancy warnings.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CombinedModalCampbellVerdict {
    pub overall_verdict: crate::verify::OverallEngineeringVerdict,
    pub overall_passed: bool,
    pub operational_release_allowed: bool,
    pub modal_verdict: crate::verify::OverallEngineeringVerdict,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub campbell_verdict: Option<crate::verify::OverallEngineeringVerdict>,
    pub modal_release_bindable: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub campbell_operational_release_allowed: Option<bool>,
    #[serde(default)]
    pub blocking_reasons: Vec<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub frequency_discrepancy: Option<ModalCampbellFrequencyDiscrepancy>,
    pub modal_provenance: ModalModelProvenance,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub campbell_provenance: Option<crate::rotordynamics::RotorModelProvenance>,
    pub summary: String,
}

/// Aggregates [`ModalAnalysisResult`] and optional [`crate::rotordynamics::CampbellReport`]
/// strictly fail-closed: if Modal fails/is unverified OR Campbell fails/is out of physical validity,
/// `overall_verdict` is `Fail` or `NotVerified` (NEVER `Pass`) and `operational_release_allowed` is `false`.
pub fn evaluate_combined_modal_campbell_verdict(
    modal: &ModalAnalysisResult,
    campbell: Option<&crate::rotordynamics::CampbellReport>,
) -> CombinedModalCampbellVerdict {
    use crate::rotordynamics::{CampbellPhysicalValidityVerdict, CampbellStatus};
    use crate::verify::OverallEngineeringVerdict;

    let mut blocking_reasons: Vec<String> = Vec::new();
    let modal_num_ok = modal.status == FemStatus::Valid
        && modal.numerical_eigen_converged
        && modal.verify_numerical_invariants().is_ok();
    let modal_verdict = if !modal_num_ok {
        blocking_reasons.push(format!(
            "3D Modal FEM failed or did not converge numerically (status={:?}).",
            modal.status
        ));
        if modal.status == FemStatus::Cancelled {
            OverallEngineeringVerdict::NotVerified
        } else {
            OverallEngineeringVerdict::Fail
        }
    } else if modal.convergence.status == ModalConvergenceStatus::MultiMeshConvergedWithModeTracking
        && modal.convergence.converged
        && modal.model_provenance.element_type != ModalElementType::Hex8
    {
        modal.overall_verdict
    } else {
        blocking_reasons.push(format!(
            "3D Modal FEM is not mesh-convergence verified ({:?}, release_bindable={}): {}",
            modal.convergence.status, modal.release_bindable, modal.convergence.summary
        ));
        OverallEngineeringVerdict::NotVerified
    };

    let (campbell_verdict, campbell_release, campbell_prov) = match campbell {
        None => (None, None, None),
        Some(cb) => {
            let cv = if cb.physical_validity.verdict
                == CampbellPhysicalValidityVerdict::OutOfPhysicalValidity
            {
                let reason = cb
                    .physical_validity
                    .validity_limit_reason
                    .clone()
                    .unwrap_or_else(|| {
                        "Campbell operating point outside physical validity envelope.".into()
                    });
                blocking_reasons.push(format!(
                    "Campbell rotordynamics OUT_OF_PHYSICAL_VALIDITY: {reason}"
                ));
                OverallEngineeringVerdict::Fail
            } else if cb.status == CampbellStatus::Fail
                || !cb.passed && cb.status != CampbellStatus::NotVerified
            {
                blocking_reasons.push(format!("Campbell rotordynamics FAILED: {}", cb.summary_de));
                OverallEngineeringVerdict::Fail
            } else if cb.status == CampbellStatus::NotVerified || !cb.resonance_search_complete {
                blocking_reasons.push(format!(
                    "Campbell rotordynamics NOT_VERIFIED: {}",
                    cb.summary_de
                ));
                OverallEngineeringVerdict::NotVerified
            } else if !cb.operational_release_allowed {
                blocking_reasons.push("Campbell operational_release_allowed is false.".into());
                OverallEngineeringVerdict::ReleaseBlocked
            } else {
                OverallEngineeringVerdict::Pass
            };
            (
                Some(cv),
                Some(cb.operational_release_allowed),
                Some(cb.model_provenance.clone()),
            )
        }
    };

    let overall_verdict = if modal_verdict == OverallEngineeringVerdict::Fail
        || campbell_verdict == Some(OverallEngineeringVerdict::Fail)
    {
        OverallEngineeringVerdict::Fail
    } else if modal_verdict == OverallEngineeringVerdict::NotVerified
        || campbell_verdict == Some(OverallEngineeringVerdict::NotVerified)
    {
        OverallEngineeringVerdict::NotVerified
    } else if modal_verdict == OverallEngineeringVerdict::ReleaseBlocked
        || campbell_verdict == Some(OverallEngineeringVerdict::ReleaseBlocked)
    {
        OverallEngineeringVerdict::ReleaseBlocked
    } else {
        OverallEngineeringVerdict::Pass
    };

    let overall_passed = overall_verdict.is_pass();
    let operational_release_allowed = overall_passed
        && modal.release_bindable
        && campbell.is_none_or(|c| c.operational_release_allowed);

    let frequency_discrepancy = match (modal.modes.first(), campbell) {
        (Some(m1), Some(cb))
            if m1.frequency_hz.is_finite()
                && m1.frequency_hz > 0.0
                && cb.static_mode1_hz.is_finite()
                && cb.static_mode1_hz > 0.0 =>
        {
            let ratio = m1.frequency_hz / cb.static_mode1_hz;
            let diag = format!(
                "Model-provenance discrepancy: 3D continuum elastic modal f1={:.2} Hz ({:?}, {}, {}) vs reduced 1D shaft-bearing Campbell f1(0)={:.2} Hz (op_fwd={:.2} Hz, k_r={:.0} N/mm, span={:.1} mm, overhang={:.1} mm) [ratio={:.2}x]. These represent DIFFERENT physical models and boundary conditions and are NOT equivalent.",
                m1.frequency_hz,
                modal.model_provenance.element_type,
                modal.model_provenance.boundary_condition,
                modal.mesher_used,
                cb.static_mode1_hz,
                cb.operating_point.mode1_forward_hz,
                cb.model_provenance.bearing_stiffness_n_mm,
                cb.model_provenance.bearing_span_mm,
                cb.model_provenance.overhang_mm,
                ratio
            );
            Some(ModalCampbellFrequencyDiscrepancy {
                modal_3d_first_mode_hz: m1.frequency_hz,
                campbell_1d_static_mode1_hz: cb.static_mode1_hz,
                campbell_1d_operating_mode1_fwd_hz: cb.operating_point.mode1_forward_hz,
                frequency_ratio_modal_over_campbell: ratio,
                models_are_not_equivalent: true,
                diagnostic_warning: diag,
            })
        }
        _ => None,
    };

    let summary = format!(
        "Combined Modal+Campbell Verdict: {} (modal={}, campbell={}, operational_release_allowed={}).{}",
        overall_verdict.as_str(),
        modal_verdict.as_str(),
        campbell_verdict.map_or("NONE", OverallEngineeringVerdict::as_str),
        operational_release_allowed,
        if blocking_reasons.is_empty() {
            String::new()
        } else {
            format!(" Reasons: {}", blocking_reasons.join(" | "))
        }
    );

    CombinedModalCampbellVerdict {
        overall_verdict,
        overall_passed,
        operational_release_allowed,
        modal_verdict,
        campbell_verdict,
        modal_release_bindable: modal.release_bindable,
        campbell_operational_release_allowed: campbell_release,
        blocking_reasons,
        frequency_discrepancy,
        modal_provenance: modal.model_provenance.clone(),
        campbell_provenance: campbell_prov,
        summary,
    }
}

const HEX_CORNERS: [[f64; 3]; 8] = [
    [-1.0, -1.0, -1.0],
    [1.0, -1.0, -1.0],
    [1.0, 1.0, -1.0],
    [-1.0, 1.0, -1.0],
    [-1.0, -1.0, 1.0],
    [1.0, -1.0, 1.0],
    [1.0, 1.0, 1.0],
    [-1.0, 1.0, 1.0],
];

const HEX_OFFSETS: [[usize; 3]; 8] = [
    [0, 0, 0],
    [1, 0, 0],
    [1, 1, 0],
    [0, 1, 0],
    [0, 0, 1],
    [1, 0, 1],
    [1, 1, 1],
    [0, 1, 1],
];

fn elasticity_matrix(e_mpa: f64, nu: f64) -> [[f64; 6]; 6] {
    let c = e_mpa / ((1.0 + nu) * (1.0 - 2.0 * nu));
    let d1 = c * (1.0 - nu);
    let d2 = c * nu;
    let g = e_mpa / (2.0 * (1.0 + nu));
    [
        [d1, d2, d2, 0.0, 0.0, 0.0],
        [d2, d1, d2, 0.0, 0.0, 0.0],
        [d2, d2, d1, 0.0, 0.0, 0.0],
        [0.0, 0.0, 0.0, g, 0.0, 0.0],
        [0.0, 0.0, 0.0, 0.0, g, 0.0],
        [0.0, 0.0, 0.0, 0.0, 0.0, g],
    ]
}

fn b_matrix_hex8(xi: f64, eta: f64, zeta: f64, hx: f64, hy: f64, hz: f64) -> [[f64; 24]; 6] {
    let mut b = [[0.0; 24]; 6];
    let inv_hx = 2.0 / hx;
    let inv_hy = 2.0 / hy;
    let inv_hz = 2.0 / hz;
    for (a, &[sx, sy, sz]) in HEX_CORNERS.iter().enumerate() {
        let dndx = 0.125 * sx * (1.0 + sy * eta) * (1.0 + sz * zeta) * inv_hx;
        let dndy = 0.125 * sy * (1.0 + sx * xi) * (1.0 + sz * zeta) * inv_hy;
        let dndz = 0.125 * sz * (1.0 + sx * xi) * (1.0 + sy * eta) * inv_hz;
        let col = 3 * a;
        b[0][col] = dndx;
        b[1][col + 1] = dndy;
        b[2][col + 2] = dndz;
        b[3][col] = dndy;
        b[3][col + 1] = dndx;
        b[4][col + 1] = dndz;
        b[4][col + 2] = dndy;
        b[5][col] = dndz;
        b[5][col + 2] = dndx;
    }
    b
}

fn hex8_stiffness(hx: f64, hy: f64, hz: f64, dmat: &[[f64; 6]; 6]) -> [[f64; 24]; 24] {
    let mut ke = [[0.0; 24]; 24];
    let gp = 1.0 / 3.0_f64.sqrt();
    let det_j = (hx * hy * hz) * 0.125;
    for &xi in &[-gp, gp] {
        for &eta in &[-gp, gp] {
            for &zeta in &[-gp, gp] {
                let b = b_matrix_hex8(xi, eta, zeta, hx, hy, hz);
                // db = D * B (6 x 24)
                let mut db = [[0.0; 24]; 6];
                for r in 0..6 {
                    for c in 0..24 {
                        let mut sum = 0.0;
                        for k in 0..6 {
                            sum += dmat[r][k] * b[k][c];
                        }
                        db[r][c] = sum;
                    }
                }
                for i in 0..24 {
                    for j in i..24 {
                        let mut sum = 0.0;
                        for k in 0..6 {
                            sum += b[k][i] * db[k][j];
                        }
                        let v = sum * det_j;
                        ke[i][j] += v;
                        if i != j {
                            ke[j][i] += v;
                        }
                    }
                }
            }
        }
    }
    ke
}

fn side_matches(
    side: BoundarySide,
    p: [f64; 3],
    bmin: [f64; 3],
    bmax: [f64; 3],
    tol: [f64; 3],
) -> bool {
    match side {
        BoundarySide::BottomY => p[1] <= bmin[1] + tol[1],
        BoundarySide::TopY => p[1] >= bmax[1] - tol[1],
        BoundarySide::LeftX => p[0] <= bmin[0] + tol[0],
        BoundarySide::RightX => p[0] >= bmax[0] - tol[0],
        BoundarySide::BackZ => p[2] <= bmin[2] + tol[2],
        BoundarySide::FrontZ => p[2] >= bmax[2] - tol[2],
    }
}

/// Von-Mises equivalent stress from a 6-component Cauchy stress tensor `[sxx, syy, szz, txy, tyz, txz]`.
#[inline]
fn von_mises_from_tensor(sig: &[f64; 6]) -> f64 {
    (0.5 * ((sig[0] - sig[1]).powi(2)
        + (sig[1] - sig[2]).powi(2)
        + (sig[2] - sig[0]).powi(2)
        + 6.0 * (sig[3].powi(2) + sig[4].powi(2) + sig[5].powi(2))))
    .sqrt()
}

/// Exact squared distance from 3D point `p` to triangle `(a, b, c)` (Ericson, Real-Time Collision Detection).
fn point_triangle_dist_sq(p: [f64; 3], a: [f64; 3], b: [f64; 3], c: [f64; 3]) -> f64 {
    let sub = |u: [f64; 3], v: [f64; 3]| [u[0] - v[0], u[1] - v[1], u[2] - v[2]];
    let dot = |u: [f64; 3], v: [f64; 3]| u[0] * v[0] + u[1] * v[1] + u[2] * v[2];
    let ab = sub(b, a);
    let ac = sub(c, a);
    let ap = sub(p, a);
    let d1 = dot(ab, ap);
    let d2 = dot(ac, ap);
    if d1 <= 0.0 && d2 <= 0.0 {
        return dot(ap, ap);
    }
    let bp = sub(p, b);
    let d3 = dot(ab, bp);
    let d4 = dot(ac, bp);
    if d3 >= 0.0 && d4 <= d3 {
        return dot(bp, bp);
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        let denom_ab = d1 - d3;
        let v = if denom_ab.abs() > 1e-30 {
            (d1 / denom_ab).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let q = [a[0] + v * ab[0], a[1] + v * ab[1], a[2] + v * ab[2]];
        let pq = sub(p, q);
        return dot(pq, pq);
    }
    let cp = sub(p, c);
    let d5 = dot(ab, cp);
    let d6 = dot(ac, cp);
    if d6 >= 0.0 && d5 <= d6 {
        return dot(cp, cp);
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        let denom_ac = d2 - d6;
        let w = if denom_ac.abs() > 1e-30 {
            (d2 / denom_ac).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let q = [a[0] + w * ac[0], a[1] + w * ac[1], a[2] + w * ac[2]];
        let pq = sub(p, q);
        return dot(pq, pq);
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        let denom_bc = (d4 - d3) + (d5 - d6);
        let w = if denom_bc.abs() > 1e-30 {
            ((d4 - d3) / denom_bc).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let bc = sub(c, b);
        let q = [b[0] + w * bc[0], b[1] + w * bc[1], b[2] + w * bc[2]];
        let pq = sub(p, q);
        return dot(pq, pq);
    }
    let sum_bary = va + vb + vc;
    if !sum_bary.is_finite() || sum_bary.abs() <= 1e-30 {
        return dot(ap, ap).min(dot(bp, bp)).min(dot(cp, cp));
    }
    let denom = 1.0 / sum_bary;
    let v = vb * denom;
    let w = vc * denom;
    let q = [
        a[0] + ab[0] * v + ac[0] * w,
        a[1] + ab[1] * v + ac[1] * w,
        a[2] + ab[2] * v + ac[2] * w,
    ];
    let pq = sub(p, q);
    dot(pq, pq)
}

/// Selects FEM nodes lying within `tol_mm` of any B-Rep face in `face_ids` (using `RenderMesh` face triangles).
fn select_nodes_on_brep_faces(
    node_coords: &[[f64; 3]],
    mesh: &RenderMesh,
    face_ids: &[u32],
    tol_mm: f64,
) -> Vec<bool> {
    let mut selected = vec![false; node_coords.len()];
    if face_ids.is_empty()
        || mesh.indices.is_empty()
        || mesh.vert_face_ids.len() != mesh.positions.len()
        || !tol_mm.is_finite()
        || tol_mm < 0.0
    {
        return selected;
    }
    let tol2 = tol_mm * tol_mm;
    let n_pos = mesh.positions.len();
    type FaceTriBounds = ([f64; 3], [f64; 3], [f64; 3], [f64; 3], [f64; 3]);
    let mut tris: Vec<FaceTriBounds> = Vec::new();
    let mut g_min = [f64::INFINITY; 3];
    let mut g_max = [f64::NEG_INFINITY; 3];
    for tri in mesh.indices.as_chunks::<3>().0 {
        let i0 = tri[0] as usize;
        let i1 = tri[1] as usize;
        let i2 = tri[2] as usize;
        if i0 >= n_pos || i1 >= n_pos || i2 >= n_pos {
            continue;
        }
        let fid = mesh.vert_face_ids[i0];
        if !face_ids.contains(&fid) {
            continue;
        }
        let (Some(pa), Some(pb), Some(pc)) = (
            mesh.world_position_f64(i0),
            mesh.world_position_f64(i1),
            mesh.world_position_f64(i2),
        ) else {
            continue;
        };
        let tmin = [
            pa[0].min(pb[0]).min(pc[0]) - tol_mm,
            pa[1].min(pb[1]).min(pc[1]) - tol_mm,
            pa[2].min(pb[2]).min(pc[2]) - tol_mm,
        ];
        let tmax = [
            pa[0].max(pb[0]).max(pc[0]) + tol_mm,
            pa[1].max(pb[1]).max(pc[1]) + tol_mm,
            pa[2].max(pb[2]).max(pc[2]) + tol_mm,
        ];
        for k in 0..3 {
            g_min[k] = g_min[k].min(tmin[k]);
            g_max[k] = g_max[k].max(tmax[k]);
        }
        tris.push((pa, pb, pc, tmin, tmax));
    }
    if tris.is_empty() {
        return selected;
    }
    for (nid, &p) in node_coords.iter().enumerate() {
        if p[0] < g_min[0]
            || p[0] > g_max[0]
            || p[1] < g_min[1]
            || p[1] > g_max[1]
            || p[2] < g_min[2]
            || p[2] > g_max[2]
        {
            continue;
        }
        for &(a, b, c, tmin, tmax) in &tris {
            if p[0] < tmin[0]
                || p[0] > tmax[0]
                || p[1] < tmin[1]
                || p[1] > tmax[1]
                || p[2] < tmin[2]
                || p[2] > tmax[2]
            {
                continue;
            }
            if point_triangle_dist_sq(p, a, b, c) <= tol2 {
                selected[nid] = true;
                break;
            }
        }
    }
    selected
}

/// Extracts ONLY true exterior boundary triangular faces (incidence count == 1) from a Tet4 mesh.
/// Shared interior faces between two adjacent tetrahedra have count == 2 and are strictly excluded.
fn extract_exterior_tet4_faces(tets: &[[usize; 4]]) -> Vec<[usize; 3]> {
    const TET_FACES: [[usize; 3]; 4] = [[0, 1, 2], [0, 1, 3], [1, 2, 3], [0, 2, 3]];
    let mut face_counts: HashMap<[usize; 3], (usize, [usize; 3])> =
        HashMap::with_capacity(tets.len() * 2);
    for tet in tets {
        for f in TET_FACES {
            let tri = [tet[f[0]], tet[f[1]], tet[f[2]]];
            let mut key = tri;
            key.sort_unstable();
            face_counts
                .entry(key)
                .and_modify(|(cnt, _)| *cnt += 1)
                .or_insert((1, tri));
        }
    }
    face_counts
        .into_values()
        .filter_map(|(cnt, tri)| if cnt == 1 { Some(tri) } else { None })
        .collect()
}

/// Checks that a slice of 3D support points contains at least 3 non-collinear points
/// (preventing unconstrained rigid-body rotation modes about a support axis).
fn points_are_non_collinear(pts: &[[f64; 3]], bbox_diag: f64) -> bool {
    if pts.len() < 3 {
        return false;
    }
    let inv = 1.0 / pts.len() as f64;
    let mut sum = [0.0_f64; 3];
    for p in pts {
        sum[0] += p[0];
        sum[1] += p[1];
        sum[2] += p[2];
    }
    let centroid = [sum[0] * inv, sum[1] * inv, sum[2] * inv];

    let mut p0 = centroid;
    let mut best_d2 = -1.0_f64;
    for &p in pts {
        let d2 = (p[0] - centroid[0]).powi(2)
            + (p[1] - centroid[1]).powi(2)
            + (p[2] - centroid[2]).powi(2);
        if d2 > best_d2 {
            best_d2 = d2;
            p0 = p;
        }
    }
    if best_d2 <= 1e-24 {
        return false;
    }

    let mut p1 = p0;
    let mut axis_d2 = -1.0_f64;
    for &p in pts {
        let d2 = (p[0] - p0[0]).powi(2) + (p[1] - p0[1]).powi(2) + (p[2] - p0[2]).powi(2);
        if d2 > axis_d2 {
            axis_d2 = d2;
            p1 = p;
        }
    }
    let axis_len = axis_d2.sqrt();
    if axis_len <= 1e-12 {
        return false;
    }
    let dir = [
        (p1[0] - p0[0]) / axis_len,
        (p1[1] - p0[1]) / axis_len,
        (p1[2] - p0[2]) / axis_len,
    ];

    let tol = (bbox_diag * 1e-4).max(1e-5);
    let tol2 = tol * tol;
    for &p in pts {
        let v = [p[0] - p0[0], p[1] - p0[1], p[2] - p0[2]];
        let cx = v[1] * dir[2] - v[2] * dir[1];
        let cy = v[2] * dir[0] - v[0] * dir[2];
        let cz = v[0] * dir[1] - v[1] * dir[0];
        if cx * cx + cy * cy + cz * cz > tol2 {
            return true;
        }
    }
    false
}

/// Checks that fixed Dirichlet nodes are not collinear (which would leave an unconstrained
/// rigid-body rotation mode about the support axis, causing a singular stiffness matrix).
fn fixed_nodes_are_non_collinear(
    node_coords: &[[f64; 3]],
    fixed_dof: &[bool],
    bbox_diag: f64,
) -> bool {
    let fixed_pts: Vec<[f64; 3]> = node_coords
        .iter()
        .enumerate()
        .filter(|(nid, _)| 3 * nid < fixed_dof.len() && fixed_dof[3 * nid])
        .map(|(_, &p)| p)
        .collect();
    points_are_non_collinear(&fixed_pts, bbox_diag)
}

struct ComponentFilterReport {
    anchored_nodes: Vec<bool>,
    unanchored_components: usize,
    underconstrained_components: usize,
}

/// Partitions the mesh node graph into connected components and retains ONLY components
/// that have at least 3 non-collinear fixed support nodes (preventing singular rigid-body
/// translation or rotation modes in multi-component assemblies).
fn filter_well_constrained_components(
    num_nodes: usize,
    node_coords: &[[f64; 3]],
    node_adj: &[Vec<usize>],
    fixed_dof: &[bool],
    bbox_diag: f64,
) -> ComponentFilterReport {
    let mut seen = vec![false; num_nodes];
    let mut anchored_nodes = vec![false; num_nodes];
    let mut unanchored_components = 0usize;
    let mut underconstrained_components = 0usize;
    let mut queue = VecDeque::new();

    for start in 0..num_nodes {
        if seen[start] || node_adj[start].is_empty() {
            continue;
        }
        let mut comp = Vec::new();
        seen[start] = true;
        queue.push_back(start);
        while let Some(cur) = queue.pop_front() {
            comp.push(cur);
            for &nb in &node_adj[cur] {
                if !seen[nb] {
                    seen[nb] = true;
                    queue.push_back(nb);
                }
            }
        }
        let fixed_pts: Vec<[f64; 3]> = comp
            .iter()
            .filter(|&&nid| 3 * nid < fixed_dof.len() && fixed_dof[3 * nid])
            .map(|&nid| node_coords[nid])
            .collect();
        if fixed_pts.is_empty() {
            unanchored_components += 1;
        } else if !points_are_non_collinear(&fixed_pts, bbox_diag) {
            underconstrained_components += 1;
        } else {
            for nid in comp {
                anchored_nodes[nid] = true;
            }
        }
    }

    ComponentFilterReport {
        anchored_nodes,
        unanchored_components,
        underconstrained_components,
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum PcgError {
    NotConverged(usize),
    Cancelled(crate::job::JobError),
}

/// Scale-invariant Jacobi-preconditioned Conjugate Gradient solver for SPD `K * u = rhs`.
/// Normalizes `rhs` to unit norm before iteration and guards every iterate against `NaN`/`Inf`
/// and relative curvature breakdown so tiny loads (e.g. `1e-3 N`) converge cleanly while
/// non-finite iterates can never silently report convergence.
#[cfg(test)]
fn solve_pcg_linear(
    csr_cols: &[Vec<(usize, f64)>],
    inv_diag: &[f64],
    rhs: &[f64],
    rel_tol: f64,
    max_iters: usize,
) -> Result<(Vec<f64>, usize), usize> {
    solve_pcg_linear_ctx(
        csr_cols,
        inv_diag,
        rhs,
        rel_tol,
        max_iters,
        &crate::job::JobContext::new(),
    )
    .map_err(|e| match e {
        PcgError::NotConverged(it) => it,
        PcgError::Cancelled(_) => 0,
    })
}

/// Maximum DOF count eligible for in-core Supernodal Sparse Cholesky (`LL^T`) before falling back
/// to preconditioned Flat-CSR PCG (`IC(0)` / `SSOR`). Symbolic fill-in memory is additionally gated
/// by `DEFAULT_SUPERNODAL_DIRECT_MAX_BYTES` (256 MiB) and `ctx.memory_budget_bytes` before allocation.
const MAX_SUPERNODAL_DIRECT_DOFS: usize = 60_000;

#[inline]
fn effective_direct_factor_budget_bytes(ctx: &crate::job::JobContext) -> usize {
    let default_cap = crate::fem_direct::DEFAULT_SUPERNODAL_DIRECT_MAX_BYTES;
    match ctx.memory_budget_bytes {
        Some(limit) => (limit / 2).min(default_cap),
        None => default_cap,
    }
}

/// Solves a symmetric positive-definite sparse system `K * u = rhs` given directly as upper-triangular
/// [`crate::fem_direct::SparseSymCsc`]:
/// 1. Primary path (`ndof <= MAX_SUPERNODAL_DIRECT_DOFS` and symbolic `factor_bytes <= budget`):
///    Supervariable-AMD ordered Supernodal Sparse Cholesky (`LL^T`) + 106-bit compensated iterative
///    refinement (`rel_res <= 1e-10`). Rejects singular / indefinite matrices fail-closed.
/// 2. Budget-exceeded fallback (`ndof > MAX_SUPERNODAL_DIRECT_DOFS` or symbolic fill > budget):
///    Contiguous `FlatSymCsr` + zero-fill `IC(0)`-PCG (adaptive shift + guaranteed-SPD SSOR fallback)
///    with 106-bit compensated true-residual convergence verification.
fn solve_sparse_spd_csc_with_telemetry(
    k_csc: &crate::fem_direct::SparseSymCsc,
    rhs: &[f64],
    rel_tol: f64,
    max_iters: usize,
    ctx: &crate::job::JobContext,
) -> Result<(Vec<f64>, LinearSolverStats), PcgError> {
    ctx.check().map_err(PcgError::Cancelled)?;
    let ndof = rhs.len();
    if ndof == 0 || k_csc.n != ndof || rhs.iter().any(|v| !v.is_finite()) {
        return Err(PcgError::NotConverged(0));
    }
    let rhs_norm = rhs.iter().map(|v| v * v).sum::<f64>().sqrt();
    if !rhs_norm.is_finite() || rhs_norm == 0.0 {
        return Err(PcgError::NotConverged(0));
    }

    let t_lin = Instant::now();
    let direct_budget = effective_direct_factor_budget_bytes(ctx);
    let direct_tol = rel_tol.min(1e-10);

    if ndof <= MAX_SUPERNODAL_DIRECT_DOFS && direct_budget > 0 {
        ctx.consume_fuel(1).map_err(PcgError::Cancelled)?;
        let mut cancel_err: Option<crate::job::JobError> = None;
        let mut cancel_cb = || -> bool {
            match ctx.consume_fuel(1) {
                Ok(()) => false,
                Err(je) => {
                    cancel_err = Some(je);
                    true
                }
            }
        };
        match crate::fem_direct::solve_sparse_cholesky_supernodal_spd(
            k_csc,
            rhs,
            direct_budget,
            direct_tol,
            Some(&mut cancel_cb),
        ) {
            Ok(out) => {
                let linear_solve_ms = t_lin.elapsed().as_secs_f64() * 1000.0;
                return Ok((
                    out.solution,
                    LinearSolverStats {
                        solver_name: format!("Supernodal-Cholesky-LLT ({})", out.ordering_label),
                        threads: 1,
                        iterations: 1,
                        relative_residual: out.rel_residual,
                        nnz_l: out.nnz_l,
                        factor_memory_bytes: out.factor_bytes,
                        assembly_ms: 0.0,
                        linear_solve_ms,
                        post_ms: 0.0,
                    },
                ));
            }
            Err(crate::fem_direct::SupernodalFactorError::Cancelled) => {
                return Err(PcgError::Cancelled(
                    cancel_err.unwrap_or(crate::job::JobError::Cancelled),
                ));
            }
            Err(crate::fem_direct::SupernodalFactorError::NotSpd(_)) => {
                return Err(PcgError::NotConverged(0));
            }
            Err(crate::fem_direct::SupernodalFactorError::BudgetExceeded { .. })
            | Err(crate::fem_direct::SupernodalFactorError::InvalidInput(_)) => {
                // Cleanly fall through to low-memory preconditioned Flat-CSR PCG
            }
        }
    }

    let flat_csr = crate::fem_direct::FlatSymCsr::from_upper_csc(k_csc)
        .map_err(|_| PcgError::NotConverged(0))?;
    let mut cancel_err: Option<crate::job::JobError> = None;
    let mut cancel_cb = || -> bool {
        match ctx.consume_fuel(1) {
            Ok(()) => false,
            Err(je) => {
                cancel_err = Some(je);
                true
            }
        }
    };
    match crate::fem_direct::solve_flat_pcg_with_preconditioner(
        &flat_csr,
        rhs,
        rel_tol,
        max_iters,
        crate::fem_direct::PcgPreconditionerKind::IncompleteCholesky0,
        Some(&mut cancel_cb),
    ) {
        Ok(out) => {
            let linear_solve_ms = t_lin.elapsed().as_secs_f64() * 1000.0;
            Ok((
                out.solution,
                LinearSolverStats {
                    solver_name: out.preconditioner_label.to_string(),
                    threads: 1,
                    iterations: out.iterations,
                    relative_residual: out.rel_residual,
                    nnz_l: 0,
                    factor_memory_bytes: out.memory_bytes,
                    assembly_ms: 0.0,
                    linear_solve_ms,
                    post_ms: 0.0,
                },
            ))
        }
        Err(crate::fem_direct::FlatPcgError::Cancelled) => Err(PcgError::Cancelled(
            cancel_err.unwrap_or(crate::job::JobError::Cancelled),
        )),
        Err(crate::fem_direct::FlatPcgError::NotConverged(it)) => Err(PcgError::NotConverged(it)),
    }
}

/// Cooperative-cancellation-aware hybrid SPD linear solver:
/// dispatches to AMD-ordered Supernodal Sparse Cholesky (`LL^T` + 106-bit compensated refinement)
/// up to `MAX_SUPERNODAL_DIRECT_DOFS` / memory budget cap, and seamlessly falls back to
/// `FlatCSR-IC0/SSOR-PCG` beyond the direct factorization budget.
pub(crate) fn solve_pcg_linear_ctx(
    csr_cols: &[Vec<(usize, f64)>],
    inv_diag: &[f64],
    rhs: &[f64],
    rel_tol: f64,
    max_iters: usize,
    ctx: &crate::job::JobContext,
) -> Result<(Vec<f64>, usize), PcgError> {
    ctx.check().map_err(PcgError::Cancelled)?;
    let ndof = rhs.len();
    if ndof == 0
        || csr_cols.len() != ndof
        || inv_diag.len() != ndof
        || rhs.iter().any(|v| !v.is_finite())
        || inv_diag.iter().any(|v| !v.is_finite() || *v < 0.0)
    {
        return Err(PcgError::NotConverged(0));
    }
    let rhs_norm_sq: f64 = rhs.iter().map(|v| v * v).sum();
    let rhs_norm = rhs_norm_sq.sqrt();
    if !rhs_norm.is_finite() || rhs_norm == 0.0 {
        return Err(PcgError::NotConverged(0));
    }

    // Validate CSR structure & finiteness for ALL matrix sizes
    let k_csc = crate::fem_direct::SparseSymCsc::from_sorted_sym_csr(csr_cols)
        .map_err(|_| PcgError::NotConverged(0))?;
    let (u, stats) = solve_sparse_spd_csc_with_telemetry(&k_csc, rhs, rel_tol, max_iters, ctx)?;
    Ok((u, stats.iterations))
}

/// Computes consistent area-weighted nodal load weights over ONLY exterior boundary triangles
/// whose vertices are all marked as free load nodes.
#[cfg(test)]
fn compute_tet4_exterior_load_weights(
    tets: &[[usize; 4]],
    node_coords: &[[f64; 3]],
    is_load_node: &[bool],
) -> (Vec<f64>, f64) {
    let mut load_weight = vec![0.0_f64; node_coords.len()];
    let mut total_weight = 0.0_f64;
    for [a, b, c] in extract_exterior_tet4_faces(tets) {
        if is_load_node[a] && is_load_node[b] && is_load_node[c] {
            let pa = node_coords[a];
            let pb = node_coords[b];
            let pc = node_coords[c];
            let ab = [pb[0] - pa[0], pb[1] - pa[1], pb[2] - pa[2]];
            let ac = [pc[0] - pa[0], pc[1] - pa[1], pc[2] - pa[2]];
            let cx = ab[1] * ac[2] - ab[2] * ac[1];
            let cy = ab[2] * ac[0] - ab[0] * ac[2];
            let cz = ab[0] * ac[1] - ab[1] * ac[0];
            let tri_area = 0.5 * (cx * cx + cy * cy + cz * cz).sqrt();
            if tri_area > 1e-12 {
                let w = tri_area / 3.0;
                load_weight[a] += w;
                load_weight[b] += w;
                load_weight[c] += w;
                total_weight += tri_area;
            }
        }
    }
    (load_weight, total_weight)
}

/// Computes consistent area-weighted nodal load weights over exterior Tet4 triangles on `raw_load_mask`,
/// including triangles bordering fixed Dirichlet edges so boundary traction is not dropped on adjacent faces.
fn compute_tet4_exterior_load_weights_with_border(
    tets: &[[usize; 4]],
    node_coords: &[[f64; 3]],
    raw_load_mask: &[bool],
    anchored_node: &[bool],
    fixed_dof: &[bool],
) -> (Vec<f64>, f64) {
    let mut load_weight = vec![0.0_f64; node_coords.len()];
    let mut total_weight = 0.0_f64;
    for [a, b, c] in extract_exterior_tet4_faces(tets) {
        if raw_load_mask[a]
            && raw_load_mask[b]
            && raw_load_mask[c]
            && anchored_node[a]
            && anchored_node[b]
            && anchored_node[c]
        {
            let pa = node_coords[a];
            let pb = node_coords[b];
            let pc = node_coords[c];
            let ab = [pb[0] - pa[0], pb[1] - pa[1], pb[2] - pa[2]];
            let ac = [pc[0] - pa[0], pc[1] - pa[1], pc[2] - pa[2]];
            let cx = ab[1] * ac[2] - ab[2] * ac[1];
            let cy = ab[2] * ac[0] - ab[0] * ac[2];
            let cz = ab[0] * ac[1] - ab[1] * ac[0];
            let tri_area = 0.5 * (cx * cx + cy * cy + cz * cz).sqrt();
            if tri_area > 1e-12 {
                let w = tri_area / 3.0;
                for nid in [a, b, c] {
                    if !fixed_dof[3 * nid] {
                        load_weight[nid] += w;
                        total_weight += w;
                    }
                }
            }
        }
    }
    (load_weight, total_weight)
}

/// Scales B-Rep face-matching tolerance down proportionally on thin-walled or micro parts
/// (`<= 0.2 * min_span`) so opposite faces of a thin sheet never bleed into each other.
fn compute_scaled_face_tol(raw_tol: f64, amin: [f64; 3], amax: [f64; 3]) -> f64 {
    let sx = (amax[0] - amin[0]).abs();
    let sy = (amax[1] - amin[1]).abs();
    let sz = (amax[2] - amin[2]).abs();
    let min_span = sx.min(sy).min(sz);
    if min_span.is_finite() && min_span > 1e-6 {
        raw_tol.min(min_span * 0.2).max(1e-5)
    } else {
        raw_tol.max(1e-5)
    }
}

/// Selects boundary nodes on a conformal Gmsh B-Rep mesh for a `BoundarySide` using tight
/// plane precision (`1e-4 * span`, capped at `0.05 mm`) FIRST so quadratic Tet10 mid-edge or
/// interior nodes near a planar face are never accidentally clamped/loaded as the mesh refines.
/// Falls back to wider bands ONLY when a curved tangent extremity has fewer than 3 (optionally
/// non-collinear) nodes on the exact plane.
fn select_conformal_side_nodes(
    node_coords: &[[f64; 3]],
    side: BoundarySide,
    amin: [f64; 3],
    amax: [f64; 3],
    allowed_mask: Option<&[bool]>,
    require_non_collinear: bool,
) -> Vec<bool> {
    let span = [
        (amax[0] - amin[0]).abs(),
        (amax[1] - amin[1]).abs(),
        (amax[2] - amin[2]).abs(),
    ];
    let bbox_diag = (span[0] * span[0] + span[1] * span[1] + span[2] * span[2]).sqrt();
    let tiers: [(f64, f64); 3] = [(1e-4, 0.05), (5e-3, 1.0), (0.02, f64::INFINITY)];
    let mut best = vec![false; node_coords.len()];
    for (frac, cap) in tiers {
        let tol = [
            (span[0] * frac).min(cap).max(1e-5),
            (span[1] * frac).min(cap).max(1e-5),
            (span[2] * frac).min(cap).max(1e-5),
        ];
        let mask: Vec<bool> = node_coords
            .iter()
            .enumerate()
            .map(|(nid, &p)| {
                let allowed = allowed_mask
                    .and_then(|m| m.get(nid).copied())
                    .unwrap_or(true);
                allowed && side_matches(side, p, amin, amax, tol)
            })
            .collect();
        let count = mask.iter().filter(|&&b| b).count();
        if count >= 3 {
            if !require_non_collinear {
                return mask;
            }
            let mut tmp_fixed = vec![false; node_coords.len() * 3];
            for (nid, &is_f) in mask.iter().enumerate() {
                if is_f {
                    tmp_fixed[3 * nid] = true;
                    tmp_fixed[3 * nid + 1] = true;
                    tmp_fixed[3 * nid + 2] = true;
                }
            }
            if fixed_nodes_are_non_collinear(node_coords, &tmp_fixed, bbox_diag) {
                return mask;
            }
        }
        best = mask;
    }
    best
}

fn recompute_anchored_bounds(
    node_coords: &[[f64; 3]],
    anchored_node: &[bool],
) -> ([f64; 3], [f64; 3]) {
    let mut amin = [f64::INFINITY; 3];
    let mut amax = [f64::NEG_INFINITY; 3];
    for (nid, &p) in node_coords.iter().enumerate() {
        if anchored_node.get(nid).copied().unwrap_or(false) {
            for k in 0..3 {
                amin[k] = amin[k].min(p[k]);
                amax[k] = amax[k].max(p[k]);
            }
        }
    }
    (amin, amax)
}

/// Maps nodal Von-Mises stresses and displacements onto CAD `RenderMesh` vertices using a
/// spatial hash with an exact global nearest-node fallback (never blindly falls back to node 0,
/// and uses clamped `i64` grid coordinates so extreme coordinates never overflow `i32`).
fn map_nodes_to_render_mesh(
    node_coords: &[[f64; 3]],
    node_vm: &[f64],
    u: &[f64],
    mesh: &RenderMesh,
    cell_size: f64,
) -> (Vec<f32>, Vec<[f32; 3]>, usize) {
    if node_coords.is_empty() {
        let nv = mesh.positions.len();
        return (vec![0.0; nv], vec![[0.0; 3]; nv], nv);
    }
    let cell = if cell_size.is_finite() && cell_size > 1e-3 {
        cell_size
    } else {
        1e-3
    };
    let to_grid = |coord: f64| -> i64 {
        let q = (coord / cell).floor();
        if !q.is_finite() {
            0
        } else {
            q.clamp(-1.0e12, 1.0e12) as i64
        }
    };
    let mut grid: HashMap<(i64, i64, i64), Vec<usize>> = HashMap::new();
    for (nid, &nc) in node_coords.iter().enumerate() {
        let key = (to_grid(nc[0]), to_grid(nc[1]), to_grid(nc[2]));
        grid.entry(key).or_default().push(nid);
    }

    let mut vertex_von_mises_mpa = Vec::with_capacity(mesh.positions.len());
    let mut vertex_displacements = Vec::with_capacity(mesh.positions.len());
    let mut fallback_vertex_count = 0usize;
    for vi in 0..mesh.positions.len() {
        let [vx, vy, vz] = mesh.world_position_f64(vi).unwrap_or([
            f64::from(mesh.positions[vi][0]),
            f64::from(mesh.positions[vi][1]),
            f64::from(mesh.positions[vi][2]),
        ]);
        let gx = to_grid(vx);
        let gy = to_grid(vy);
        let gz = to_grid(vz);
        let mut best_nid = None;
        let mut best_d2 = f64::INFINITY;
        for dx in -1i64..=1 {
            for dy in -1i64..=1 {
                for dz in -1i64..=1 {
                    if let Some(bucket) = grid.get(&(gx + dx, gy + dy, gz + dz)) {
                        for &nid in bucket {
                            let nc = node_coords[nid];
                            let d2 =
                                (nc[0] - vx).powi(2) + (nc[1] - vy).powi(2) + (nc[2] - vz).powi(2);
                            if d2 < best_d2 {
                                best_d2 = d2;
                                best_nid = Some(nid);
                            }
                        }
                    }
                }
            }
        }
        let chosen = match best_nid {
            Some(id) => id,
            None => {
                fallback_vertex_count += 1;
                let mut exact_best = 0usize;
                let mut exact_d2 = f64::INFINITY;
                for (nid, &nc) in node_coords.iter().enumerate() {
                    let d2 = (nc[0] - vx).powi(2) + (nc[1] - vy).powi(2) + (nc[2] - vz).powi(2);
                    if d2 < exact_d2 {
                        exact_d2 = d2;
                        exact_best = nid;
                    }
                }
                exact_best
            }
        };
        let vm = node_vm.get(chosen).copied().unwrap_or(0.0);
        let disp = if 3 * chosen + 2 < u.len() {
            [
                u[3 * chosen] as f32,
                u[3 * chosen + 1] as f32,
                u[3 * chosen + 2] as f32,
            ]
        } else {
            [0.0; 3]
        };
        vertex_von_mises_mpa.push(vm as f32);
        vertex_displacements.push(disp);
    }
    (
        vertex_von_mises_mpa,
        vertex_displacements,
        fallback_vertex_count,
    )
}

#[allow(clippy::too_many_arguments)]
fn fail_fem(
    status: FemStatus,
    mesher_used: impl Into<String>,
    e_mpa: f64,
    nu: f64,
    sy_mpa: f64,
    n_verts: usize,
    t0: Instant,
    error_msg: impl Into<String>,
    warnings: Vec<String>,
) -> FemResult {
    let err_str = error_msg.into();
    let (physical_validity, overall_verdict) =
        FemPhysicalValidityAssessment::from_solver_failure(status, &err_str);
    FemResult {
        status,
        mesher_used: mesher_used.into(),
        num_elements: 0,
        num_nodes: 0,
        num_dofs: 0,
        cg_iterations: 0,
        converged: false,
        numerical_solve_converged: false,
        youngs_modulus_mpa: e_mpa,
        poissons_ratio: nu,
        yield_strength_mpa: sy_mpa,
        max_displacement_mm: 0.0,
        max_von_mises_mpa: 0.0,
        min_safety_factor: 0.0,
        strain_energy_mj: 0.0,
        reaction_force_n: [0.0; 3],
        equilibrium_error_rel: 1.0,
        reaction_moment_n_mm: [0.0; 3],
        moment_equilibrium_error_rel: 1.0,
        fallback_vertex_count: 0,
        vertex_von_mises_mpa: vec![0.0; n_verts],
        vertex_displacements: vec![[0.0; 3]; n_verts],
        elapsed_ms: t0.elapsed().as_secs_f64() * 1000.0,
        meshing_ms: 0.0,
        solve_ms: 0.0,
        errors: vec![err_str],
        warnings,
        quality: None,
        integrity: None,
        physical_validity,
        overall_verdict,
        safety_release_allowed: false,
    }
}

/// Minimum supported Gmsh version (`4.8`) required for Netgen-free OpenCASCADE healing & OptHom.
pub const MIN_SUPPORTED_GMSH_VERSION: (u32, u32) = (4, 8);

/// Default bounded subprocess timeout (seconds) for solver capability/version probes.
pub const DEFAULT_SOLVER_PROBE_TIMEOUT_SECS: u64 = 5;

/// Deterministic filesystem & environment fingerprint of a probed external solver binary.
/// Any change to canonical path, file size, mtime, or override env var invalidates cached probes.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct SolverBinaryFingerprint {
    pub canonical_path: String,
    pub file_len: u64,
    pub mtime_ns: u128,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub env_override: Option<String>,
}

/// Honest, multi-stage capability classification for an external solver binary (`gmsh` or `ccx`).
///
/// Strictly separates file existence from actual runnability, version compatibility, and
/// verified end-to-end minimal execution.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum SolverProbeStatus {
    /// No candidate file located in env override, bundled sibling dirs, `PATH`, or standard dirs.
    NotFound,
    /// A file was located on disk, but it is NOT runnable or failed version/signature/exec checks
    /// (e.g. missing exec bit, wrong arch/ABI, timeout, stub/impostor script, incompatible version).
    LocatedNotRunnable { path: PathBuf, reason: String },
    /// Binary executed within bounded timeout and returned a genuine compatible solver version.
    RunnableVersionCompatible {
        path: PathBuf,
        version_string: String,
        version_major: u32,
        version_minor: u32,
        fingerprint: SolverBinaryFingerprint,
        diagnostic: String,
    },
    /// Binary passed version probe AND completed a real minimal mesh/solve verification job.
    VerifiedMinimalExecution {
        path: PathBuf,
        version_string: String,
        fingerprint: SolverBinaryFingerprint,
        minimal_check_ms: u64,
        diagnostic: String,
    },
}

impl SolverProbeStatus {
    /// Returns `true` ONLY when the solver binary was genuinely executed and verified runnable.
    pub fn is_runnable(&self) -> bool {
        matches!(
            self,
            Self::RunnableVersionCompatible { .. } | Self::VerifiedMinimalExecution { .. }
        )
    }

    /// Returns `true` ONLY when the solver binary passed full minimal mesh/solve execution.
    pub fn is_verified_execution(&self) -> bool {
        matches!(self, Self::VerifiedMinimalExecution { .. })
    }

    /// Returns the verified executable path ONLY for runnable/verified states (NEVER for
    /// `LocatedNotRunnable` or `NotFound`).
    pub fn executable_path(&self) -> Option<&Path> {
        match self {
            Self::RunnableVersionCompatible { path, .. }
            | Self::VerifiedMinimalExecution { path, .. } => Some(path.as_path()),
            Self::NotFound | Self::LocatedNotRunnable { .. } => None,
        }
    }

    /// Returns the parsed solver version string when available.
    pub fn version_string(&self) -> Option<&str> {
        match self {
            Self::RunnableVersionCompatible { version_string, .. }
            | Self::VerifiedMinimalExecution { version_string, .. } => {
                Some(version_string.as_str())
            }
            Self::NotFound | Self::LocatedNotRunnable { .. } => None,
        }
    }

    /// Concise German UI status label distinguishing each honest capability tier.
    pub fn label_de(&self) -> &'static str {
        match self {
            Self::NotFound => "Nicht gefunden",
            Self::LocatedNotRunnable { .. } => "Gefunden, aber nicht ausfuehrbar / inkompatibel",
            Self::RunnableVersionCompatible { .. } => "Ausfuehrbar & Version kompatibel",
            Self::VerifiedMinimalExecution { .. } => "Verifiziert (Minimal-Testlauf bestanden)",
        }
    }
}

/// Complete audit report produced by [`probe_gmsh_solver`] / [`crate::tolerance_scan::probe_calculix_solver`].
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct SolverProbeReport {
    pub solver_name: String,
    pub status: SolverProbeStatus,
    #[serde(default)]
    pub candidate_paths_checked: Vec<PathBuf>,
    #[serde(default)]
    pub diagnostics: Vec<String>,
}

impl SolverProbeReport {
    pub fn is_runnable(&self) -> bool {
        self.status.is_runnable()
    }

    pub fn executable_path(&self) -> Option<&Path> {
        self.status.executable_path()
    }
}

/// Computes a deterministic filesystem + env fingerprint for `path` so cached solver probes
/// auto-invalidate whenever the binary, permissions/mtime, or environment override changes.
pub(crate) fn compute_solver_binary_fingerprint(
    path: &Path,
    env_override: Option<String>,
) -> Option<SolverBinaryFingerprint> {
    let meta = std::fs::metadata(path).ok()?;
    if !meta.is_file() {
        return None;
    }
    let canonical_path = std::fs::canonicalize(path)
        .unwrap_or_else(|_| path.to_path_buf())
        .to_string_lossy()
        .to_string();
    let mtime_ns = meta
        .modified()
        .ok()
        .and_then(|t| t.duration_since(std::time::UNIX_EPOCH).ok())
        .map(|d| d.as_nanos())
        .unwrap_or(0);
    Some(SolverBinaryFingerprint {
        canonical_path,
        file_len: meta.len(),
        mtime_ns,
        env_override,
    })
}

/// Verifies that `path` is a regular file with executable permissions (Unix `0o111` or Windows exec ext).
pub(crate) fn check_solver_file_executable(path: &Path) -> Result<(), String> {
    if !path.is_file() {
        return Err(format!(
            "Pfad '{}' existiert nicht oder ist keine regulaere Datei",
            path.display()
        ));
    }
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        let meta = std::fs::metadata(path)
            .map_err(|e| format!("Dateimetadaten fuer '{}' nicht lesbar: {e}", path.display()))?;
        let mode = meta.permissions().mode();
        if (mode & 0o111) == 0 {
            return Err(format!(
                "Datei '{}' besitzt kein Ausfuehrungsrecht (mode={mode:o}, chmod +x erforderlich)",
                path.display()
            ));
        }
    }
    #[cfg(windows)]
    {
        let valid_ext = path.extension().and_then(|e| e.to_str()).is_some_and(|e| {
            e.eq_ignore_ascii_case("exe")
                || e.eq_ignore_ascii_case("cmd")
                || e.eq_ignore_ascii_case("bat")
        });
        if !valid_ext {
            return Err(format!(
                "Windows-Datei '{}' hat keine ausfuehrbare Endung (.exe/.cmd/.bat)",
                path.display()
            ));
        }
    }
    Ok(())
}

/// Strictly parses Gmsh `--version` output (`X.Y`, `X.Y.Z`, `X.Y.Z-git`, optionally prefixed with
/// `"Gmsh "`) and checks compatibility against [`MIN_SUPPORTED_GMSH_VERSION`].
/// Rejects empty output, impostor/stub banners, and non-Gmsh version strings.
pub fn parse_gmsh_version_output(stdout: &str, stderr: &str) -> Result<(String, u32, u32), String> {
    let parse_ver_token = |raw_tok: &str| -> Option<(String, u32, u32)> {
        let tok = raw_tok.trim();
        if tok.is_empty() || tok.len() > 64 {
            return None;
        }
        // Must start with ASCII digits and contain only strict version characters.
        if !tok.bytes().next().is_some_and(|b| b.is_ascii_digit()) {
            return None;
        }
        if !tok
            .bytes()
            .all(|b| b.is_ascii_alphanumeric() || matches!(b, b'.' | b'-' | b'+' | b'_'))
        {
            return None;
        }
        let core = tok.split(['-', '+']).next().unwrap_or("");
        let mut parts = core.split('.');
        let maj_str = parts.next()?;
        let min_str = parts.next()?;
        if maj_str.is_empty()
            || min_str.is_empty()
            || !maj_str.bytes().all(|b| b.is_ascii_digit())
            || !min_str.bytes().all(|b| b.is_ascii_digit())
        {
            return None;
        }
        // Optional patch / fourth numeric component must be pure ASCII digits if present.
        for extra in parts {
            if extra.is_empty() || !extra.bytes().all(|b| b.is_ascii_digit()) {
                return None;
            }
        }
        let major: u32 = maj_str.parse().ok()?;
        let minor: u32 = min_str.parse().ok()?;
        if major == 0 || major > 99 || minor > 999 {
            return None;
        }
        Some((tok.to_string(), major, minor))
    };

    let mut non_empty_lines: Vec<&str> = Vec::new();
    for line in stdout.lines().chain(stderr.lines()) {
        let t = line.trim();
        if !t.is_empty() {
            non_empty_lines.push(t);
        }
    }
    if non_empty_lines.is_empty() {
        return Err("Leere Ausgabe von `gmsh --version` (Stub oder defektes Binary)".into());
    }

    for &line in &non_empty_lines {
        // Authentic Gmsh `--version` outputs either bare `<ver>` (e.g. `4.15.2-git`, `4.13.1`)
        // or `Gmsh <ver>` (with no extraneous impostor prefix words).
        let candidate_tok = if line.split_whitespace().count() == 1 {
            Some(line)
        } else {
            let mut ws = line.split_whitespace();
            let first = ws.next().unwrap_or("");
            let second = ws.next().unwrap_or("");
            if first.eq_ignore_ascii_case("gmsh") && ws.next().is_none() {
                Some(second)
            } else {
                None
            }
        };
        if let Some(tok) = candidate_tok {
            if let Some((ver_str, major, minor)) = parse_ver_token(tok) {
                if (major, minor) < MIN_SUPPORTED_GMSH_VERSION {
                    return Err(format!(
                        "Gmsh-Version '{ver_str}' ({major}.{minor}) ist veraltet (mindestens {}.{} erforderlich)",
                        MIN_SUPPORTED_GMSH_VERSION.0, MIN_SUPPORTED_GMSH_VERSION.1
                    ));
                }
                return Ok((ver_str, major, minor));
            }
        }
    }

    let sample = non_empty_lines
        .iter()
        .take(3)
        .copied()
        .collect::<Vec<_>>()
        .join(" | ");
    Err(format!(
        "Ungueltige oder nicht authentische Gmsh-Versionsausgabe: '{sample}'"
    ))
}

/// Probes a specific Gmsh executable path via bounded `path --version` execution.
/// Distinguishes `NotFound`, `LocatedNotRunnable`, and `RunnableVersionCompatible` fail-closed.
pub fn probe_gmsh_binary_at(path: &Path, timeout: Duration) -> SolverProbeStatus {
    probe_gmsh_binary_at_with_env(path, timeout, None)
}

fn probe_gmsh_binary_at_with_env(
    path: &Path,
    timeout: Duration,
    env_override: Option<String>,
) -> SolverProbeStatus {
    if !path.exists() {
        return SolverProbeStatus::NotFound;
    }
    if let Err(reason) = check_solver_file_executable(path) {
        return SolverProbeStatus::LocatedNotRunnable {
            path: path.to_path_buf(),
            reason,
        };
    }
    let Some(fp) = compute_solver_binary_fingerprint(path, env_override) else {
        return SolverProbeStatus::LocatedNotRunnable {
            path: path.to_path_buf(),
            reason: "Dateimetadaten fuer Fingerprint konnten nicht gelesen werden".into(),
        };
    };

    let mut cmd = Command::new(path);
    cmd.arg("--version");
    let bounded_timeout = timeout.max(Duration::from_millis(100));
    let output = match run_command_with_timeout(cmd, bounded_timeout) {
        Ok(out) => out,
        Err(reason) => {
            return SolverProbeStatus::LocatedNotRunnable {
                path: path.to_path_buf(),
                reason,
            };
        }
    };
    if !output.status.success() {
        let diag = extract_gmsh_diagnostic_snippet(&output.stdout, &output.stderr);
        let code_str = output
            .status
            .code()
            .map(|c| c.to_string())
            .unwrap_or_else(|| "signal".to_string());
        return SolverProbeStatus::LocatedNotRunnable {
            path: path.to_path_buf(),
            reason: format!(
                "`gmsh --version` fehlgeschlagen (exit={code_str}): {}",
                if diag.is_empty() {
                    "keine Ausgabe"
                } else {
                    &diag
                }
            ),
        };
    }

    let stdout_s = String::from_utf8_lossy(&output.stdout);
    let stderr_s = String::from_utf8_lossy(&output.stderr);
    match parse_gmsh_version_output(&stdout_s, &stderr_s) {
        Ok((version_string, version_major, version_minor)) => {
            SolverProbeStatus::RunnableVersionCompatible {
                path: path.to_path_buf(),
                diagnostic: format!(
                    "Gmsh {version_string} ({}) ausfuehrbar und kompatibel (>= {}.{})",
                    fp.canonical_path, MIN_SUPPORTED_GMSH_VERSION.0, MIN_SUPPORTED_GMSH_VERSION.1
                ),
                version_string,
                version_major,
                version_minor,
                fingerprint: fp,
            }
        }
        Err(reason) => SolverProbeStatus::LocatedNotRunnable {
            path: path.to_path_buf(),
            reason,
        },
    }
}

/// Runs a real minimal 3D OpenCASCADE box tetrahedral mesh verification on `path`, promoting a
/// `RunnableVersionCompatible` Gmsh binary to [`SolverProbeStatus::VerifiedMinimalExecution`] ONLY
/// when genuine 3D Tet4 volume elements are generated within `timeout`.
pub fn verify_gmsh_minimal_mesh(path: &Path, timeout: Duration) -> SolverProbeStatus {
    let base = probe_gmsh_binary_at(path, timeout);
    let (version_string, fingerprint) = match base {
        SolverProbeStatus::RunnableVersionCompatible {
            version_string,
            fingerprint,
            ..
        } => (version_string, fingerprint),
        other => return other,
    };

    let tmp_dir = match PrivateTempDir::new("hainbuch_gmsh_mincheck") {
        Ok(d) => d,
        Err(reason) => {
            return SolverProbeStatus::LocatedNotRunnable {
                path: path.to_path_buf(),
                reason: format!("Minimal-Mesh-Pruefung Temp-Verzeichnis fehlgeschlagen: {reason}"),
            };
        }
    };
    let geo_path = tmp_dir.path.join("probe_box.geo");
    let msh_path = tmp_dir.path.join("probe_box.msh");
    let geo_src = "SetFactory(\"OpenCASCADE\");\n\
                   General.NumThreads = 1;\n\
                   Mesh.RandomSeed = 1;\n\
                   Box(1) = {0, 0, 0, 10, 10, 10};\n\
                   Mesh.MeshSizeMin = 2.0;\n\
                   Mesh.MeshSizeMax = 5.0;\n";
    if let Err(e) = std::fs::write(&geo_path, geo_src) {
        return SolverProbeStatus::LocatedNotRunnable {
            path: path.to_path_buf(),
            reason: format!("Minimal-Mesh .geo Schreibfehler: {e}"),
        };
    }

    let t0 = Instant::now();
    let mut cmd = Command::new(path);
    cmd.arg(&geo_path)
        .arg("-3")
        .arg("-format")
        .arg("msh2")
        .arg("-v")
        .arg("1")
        .arg("-o")
        .arg(&msh_path);
    let output = match run_command_with_timeout(cmd, timeout.max(Duration::from_secs(2))) {
        Ok(out) => out,
        Err(reason) => {
            return SolverProbeStatus::LocatedNotRunnable {
                path: path.to_path_buf(),
                reason: format!("Gmsh Minimal-Mesh-Pruefung fehlgeschlagen: {reason}"),
            };
        }
    };
    let elapsed_ms = t0.elapsed().as_millis() as u64;
    if !output.status.success() || !msh_path.exists() {
        let diag = extract_gmsh_diagnostic_snippet(&output.stdout, &output.stderr);
        return SolverProbeStatus::LocatedNotRunnable {
            path: path.to_path_buf(),
            reason: format!(
                "Gmsh Minimal-Mesh fehlgeschlagen (exit={:?}, dt={}ms): {diag}",
                output.status.code(),
                elapsed_ms
            ),
        };
    }
    let msh_txt = match std::fs::read_to_string(&msh_path) {
        Ok(s) => s,
        Err(e) => {
            return SolverProbeStatus::LocatedNotRunnable {
                path: path.to_path_buf(),
                reason: format!("Gmsh Minimal-Mesh .msh Lesefehler: {e}"),
            };
        }
    };
    let tet4_count = msh2_count_volume_elements(&msh_txt, 4);
    if tet4_count == 0 {
        let diag = extract_gmsh_diagnostic_snippet(&output.stdout, &output.stderr);
        return SolverProbeStatus::LocatedNotRunnable {
            path: path.to_path_buf(),
            reason: format!(
                "Gmsh Minimal-Mesh erzeugte 0 Tet4-Volumenelemente (dt={}ms): {diag}",
                elapsed_ms
            ),
        };
    }

    SolverProbeStatus::VerifiedMinimalExecution {
        path: path.to_path_buf(),
        diagnostic: format!(
            "Gmsh {version_string} Minimal-Box-Mesh bestanden ({tet4_count} Tet4-Elemente in {elapsed_ms} ms)"
        ),
        version_string,
        fingerprint,
        minimal_check_ms: elapsed_ms,
    }
}

struct CachedGmshProbe {
    env_override: Option<String>,
    candidate_fingerprints: Vec<(PathBuf, Option<SolverBinaryFingerprint>)>,
    report: SolverProbeReport,
}

fn gmsh_probe_cache() -> &'static std::sync::Mutex<Option<CachedGmshProbe>> {
    static CACHE: std::sync::OnceLock<std::sync::Mutex<Option<CachedGmshProbe>>> =
        std::sync::OnceLock::new();
    CACHE.get_or_init(|| std::sync::Mutex::new(None))
}

fn collect_gmsh_candidates() -> (Option<String>, Vec<PathBuf>) {
    if let Some(env_bin) = std::env::var_os("GMSH_BIN") {
        let trimmed = env_bin.to_string_lossy().trim().to_string();
        if !trimmed.is_empty() {
            return (Some(trimmed.clone()), vec![PathBuf::from(trimmed)]);
        }
    }

    let mut out: Vec<PathBuf> = Vec::new();
    let mut seen: HashSet<PathBuf> = HashSet::new();
    let mut push_unique = |p: PathBuf| {
        if !p.as_os_str().is_empty() && seen.insert(p.clone()) {
            out.push(p);
        }
    };

    #[cfg(windows)]
    const NAMES: [&str; 2] = ["gmsh.exe", "gmsh"];
    #[cfg(not(windows))]
    const NAMES: [&str; 2] = ["gmsh", "gmsh.exe"];

    if let Ok(exe) = std::env::current_exe() {
        if let Some(dir) = exe.parent() {
            for rel in [
                dir.to_path_buf(),
                dir.join("bin"),
                dir.join("..").join("bin"),
            ] {
                for name in NAMES {
                    let cand = rel.join(name);
                    if cand.exists() {
                        push_unique(cand);
                    }
                }
            }
        }
    }

    if let Some(path_var) = std::env::var_os("PATH") {
        for dir in std::env::split_paths(&path_var) {
            for name in NAMES {
                let cand = dir.join(name);
                if cand.exists() {
                    push_unique(cand);
                }
            }
        }
    }

    for std_path in [
        "/opt/homebrew/bin/gmsh",
        "/usr/local/bin/gmsh",
        "/usr/bin/gmsh",
    ] {
        let pb = PathBuf::from(std_path);
        if pb.exists() {
            push_unique(pb);
        }
    }

    (None, out)
}

fn probe_gmsh_solver_uncached() -> (CachedGmshProbe, SolverProbeReport) {
    let (env_override, candidates) = collect_gmsh_candidates();
    let timeout = Duration::from_secs(DEFAULT_SOLVER_PROBE_TIMEOUT_SECS);
    let mut checked: Vec<PathBuf> = Vec::new();
    let mut diagnostics: Vec<String> = Vec::new();
    let mut fingerprints: Vec<(PathBuf, Option<SolverBinaryFingerprint>)> = Vec::new();
    let mut first_located_err: Option<(PathBuf, String)> = None;

    for cand in &candidates {
        checked.push(cand.clone());
        let fp = compute_solver_binary_fingerprint(cand, env_override.clone());
        fingerprints.push((cand.clone(), fp));
        let status = probe_gmsh_binary_at_with_env(cand, timeout, env_override.clone());
        match status {
            SolverProbeStatus::RunnableVersionCompatible { ref diagnostic, .. }
            | SolverProbeStatus::VerifiedMinimalExecution { ref diagnostic, .. } => {
                diagnostics.push(diagnostic.clone());
                let report = SolverProbeReport {
                    solver_name: "gmsh".into(),
                    status,
                    candidate_paths_checked: checked,
                    diagnostics,
                };
                let cache_entry = CachedGmshProbe {
                    env_override,
                    candidate_fingerprints: fingerprints,
                    report: report.clone(),
                };
                return (cache_entry, report);
            }
            SolverProbeStatus::LocatedNotRunnable { path, reason } => {
                diagnostics.push(format!("{}: {reason}", path.display()));
                if first_located_err.is_none() {
                    first_located_err = Some((path, reason));
                }
            }
            SolverProbeStatus::NotFound => {
                diagnostics.push(format!("{}: Datei nicht gefunden", cand.display()));
            }
        }
    }

    let status = match first_located_err {
        Some((path, reason)) => SolverProbeStatus::LocatedNotRunnable { path, reason },
        None => {
            if let Some(ref ov) = env_override {
                diagnostics.push(format!(
                    "GMSH_BIN='{ov}' existiert nicht (Fail-Closed: kein stilles Ausweichen auf PATH)"
                ));
            }
            SolverProbeStatus::NotFound
        }
    };
    let report = SolverProbeReport {
        solver_name: "gmsh".into(),
        status,
        candidate_paths_checked: checked,
        diagnostics,
    };
    let cache_entry = CachedGmshProbe {
        env_override,
        candidate_fingerprints: fingerprints,
        report: report.clone(),
    };
    (cache_entry, report)
}

/// Probes the active Gmsh solver binary with automatic fingerprint-based cache invalidation
/// (`GMSH_BIN`, canonical path, file length, mtime).
/// Never treats a bare existing file (`is_file()`) as runnable without verifying execution & version.
pub fn probe_gmsh_solver() -> SolverProbeReport {
    let (env_override, candidates) = collect_gmsh_candidates();
    let live_fps: Vec<(PathBuf, Option<SolverBinaryFingerprint>)> = candidates
        .iter()
        .map(|c| {
            (
                c.clone(),
                compute_solver_binary_fingerprint(c, env_override.clone()),
            )
        })
        .collect();

    if let Ok(guard) = gmsh_probe_cache().lock() {
        if let Some(ref cached) = *guard {
            if cached.env_override == env_override {
                let prefix_matches = cached.candidate_fingerprints.len() <= live_fps.len()
                    && cached
                        .candidate_fingerprints
                        .iter()
                        .zip(live_fps.iter())
                        .all(|(a, b)| a == b)
                    && (cached.report.is_runnable()
                        || cached.candidate_fingerprints.len() == live_fps.len());
                if prefix_matches {
                    return cached.report.clone();
                }
            }
        }
    }

    let (cache_entry, report) = probe_gmsh_solver_uncached();
    if let Ok(mut guard) = gmsh_probe_cache().lock() {
        *guard = Some(cache_entry);
    }
    report
}

/// Explicitly clears the Gmsh probe cache and performs a fresh bounded subprocess probe.
pub fn refresh_gmsh_probe() -> SolverProbeReport {
    if let Ok(mut guard) = gmsh_probe_cache().lock() {
        *guard = None;
    }
    let (cache_entry, report) = probe_gmsh_solver_uncached();
    if let Ok(mut guard) = gmsh_probe_cache().lock() {
        *guard = Some(cache_entry);
    }
    report
}

/// Discovers a genuinely runnable, version-compatible (`>= 4.8`) `gmsh` executable via
/// [`probe_gmsh_solver`] with automatic fingerprint-based cache invalidation.
/// Fails closed (`None`) for non-executable files, stubs, impostors, corrupt binaries, or timeouts.
pub fn find_gmsh_binary() -> Option<PathBuf> {
    probe_gmsh_solver()
        .status
        .executable_path()
        .map(Path::to_path_buf)
}

fn gmsh_unavailable_diagnostic(mesh_label: &str) -> String {
    match probe_gmsh_solver().status {
        SolverProbeStatus::LocatedNotRunnable { path, reason } => format!(
            "Gmsh gefunden unter '{}', aber nicht ausfuehrbar/kompatibel ({reason}) — {mesh_label} nicht verfuegbar.",
            path.display()
        ),
        _ => format!(
            "Gmsh nicht gefunden (GMSH_BIN oder PATH pruefen) — {mesh_label} nicht verfuegbar."
        ),
    }
}

/// Returns the configured Gmsh subprocess timeout (`HAINBUCH_GMSH_TIMEOUT_SECS`, default 120s).
fn gmsh_timeout() -> Duration {
    let secs = std::env::var("HAINBUCH_GMSH_TIMEOUT_SECS")
        .ok()
        .and_then(|v| v.trim().parse::<u64>().ok())
        .filter(|&s| s > 0)
        .unwrap_or(DEFAULT_GMSH_TIMEOUT_SECS);
    Duration::from_secs(secs)
}

/// Escapes a filesystem path for safe embedding inside a double-quoted Gmsh `.geo` string literal.
fn escape_gmsh_geo_path(path: &Path) -> String {
    let raw = path.to_string_lossy();
    let mut out = String::with_capacity(raw.len());
    for ch in raw.chars() {
        match ch {
            '\\' => out.push('/'),
            '"' => out.push_str("\\\""),
            '\r' | '\n' | '\0' => {}
            _ => out.push(ch),
        }
    }
    out
}

/// RAII private temporary directory (`0o700` on Unix) that cleans itself up on drop.
struct PrivateTempDir {
    path: PathBuf,
}

impl PrivateTempDir {
    fn new(prefix: &str) -> Result<Self, String> {
        let pid = std::process::id();
        let base = std::env::temp_dir();
        for _ in 0..16 {
            let seq = GMSH_COUNTER.fetch_add(1, Ordering::Relaxed);
            let dir = base.join(format!("{prefix}_{pid}_{seq}"));
            #[cfg(unix)]
            let builder = {
                use std::os::unix::fs::DirBuilderExt;
                let mut b = std::fs::DirBuilder::new();
                b.mode(0o700);
                b
            };
            #[cfg(not(unix))]
            let builder = std::fs::DirBuilder::new();
            match builder.create(&dir) {
                Ok(()) => {
                    #[cfg(unix)]
                    {
                        use std::os::unix::fs::PermissionsExt;
                        let perms = std::fs::Permissions::from_mode(0o700);
                        std::fs::set_permissions(&dir, perms).map_err(|e| {
                            let _ = std::fs::remove_dir_all(&dir);
                            format!("Temp-Verzeichnis-Berechtigungen (0700) fehlgeschlagen: {e}")
                        })?;
                    }
                    return Ok(Self { path: dir });
                }
                Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => continue,
                Err(e) => {
                    return Err(format!(
                        "Privates Temp-Verzeichnis '{}' konnte nicht erstellt werden: {e}",
                        dir.display()
                    ));
                }
            }
        }
        Err("Konnte nach 16 Versuchen kein eindeutiges privates Temp-Verzeichnis erstellen".into())
    }
}

impl Drop for PrivateTempDir {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.path);
    }
}

/// Runs a subprocess with non-blocking stdout/stderr drain threads and a hard timeout.
fn run_command_with_timeout(cmd: Command, timeout: Duration) -> Result<Output, String> {
    run_command_with_timeout_ctx(cmd, timeout, &crate::job::JobContext::new())
}

/// Runs a subprocess in its own process group with cooperative [`crate::job::JobContext`]
/// cancellation, non-blocking stdout/stderr drain threads, and hard timeout.
/// Terminates the entire child process tree on cancellation or timeout so zero zombie Gmsh
/// processes survive.
fn run_command_with_timeout_ctx(
    mut cmd: Command,
    timeout: Duration,
    ctx: &crate::job::JobContext,
) -> Result<Output, String> {
    if let Err(je) = ctx.check() {
        return Err(format!("CANCELLED: {je}"));
    }
    cmd.stdin(Stdio::null())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped());
    #[cfg(unix)]
    {
        use std::os::unix::process::CommandExt;
        cmd.process_group(0);
    }
    let mut child = cmd
        .spawn()
        .map_err(|e| format!("Gmsh-Subprozess konnte nicht gestartet werden: {e}"))?;
    let child_pid = child.id();

    let stdout_handle = child.stdout.take().map(|mut pipe| {
        std::thread::spawn(move || {
            let mut buf = Vec::new();
            let _ = pipe
                .by_ref()
                .take(MAX_GMSH_PIPE_BYTES)
                .read_to_end(&mut buf);
            // Drain any remaining bytes so the child never blocks on a full pipe
            let mut sink = [0u8; 4096];
            while let Ok(n) = pipe.read(&mut sink) {
                if n == 0 {
                    break;
                }
            }
            buf
        })
    });
    let stderr_handle = child.stderr.take().map(|mut pipe| {
        std::thread::spawn(move || {
            let mut buf = Vec::new();
            let _ = pipe
                .by_ref()
                .take(MAX_GMSH_PIPE_BYTES)
                .read_to_end(&mut buf);
            let mut sink = [0u8; 4096];
            while let Ok(n) = pipe.read(&mut sink) {
                if n == 0 {
                    break;
                }
            }
            buf
        })
    });

    let deadline = Instant::now() + timeout;
    let status = loop {
        match child.try_wait() {
            Ok(Some(st)) => break st,
            Ok(None) => {
                if let Err(je) = ctx.check() {
                    crate::job::terminate_child_process_tree(&mut child, child_pid);
                    if let Some(h) = stdout_handle {
                        let _ = h.join();
                    }
                    if let Some(h) = stderr_handle {
                        let _ = h.join();
                    }
                    return Err(format!("CANCELLED: {je}"));
                }
                let now = Instant::now();
                if now >= deadline {
                    crate::job::terminate_child_process_tree(&mut child, child_pid);
                    if let Some(h) = stdout_handle {
                        let _ = h.join();
                    }
                    if let Some(h) = stderr_handle {
                        let _ = h.join();
                    }
                    return Err(format!(
                        "Gmsh-Timeout nach {}s: Subprozess wurde abgebrochen",
                        timeout.as_secs()
                    ));
                }
                let remaining = deadline.saturating_duration_since(now);
                std::thread::sleep(remaining.min(Duration::from_millis(15)));
            }
            Err(e) => {
                crate::job::terminate_child_process_tree(&mut child, child_pid);
                if let Some(h) = stdout_handle {
                    let _ = h.join();
                }
                if let Some(h) = stderr_handle {
                    let _ = h.join();
                }
                return Err(format!("Fehler beim Warten auf Gmsh-Subprozess: {e}"));
            }
        }
    };

    let stdout = stdout_handle
        .and_then(|h| h.join().ok())
        .unwrap_or_default();
    let stderr = stderr_handle
        .and_then(|h| h.join().ok())
        .unwrap_or_default();

    Ok(Output {
        status,
        stdout,
        stderr,
    })
}

type Tet4StiffnessData = ([[f64; 12]; 12], [[f64; 12]; 6], f64);

/// Computes exact 12x12 constant-strain linear tetrahedral (C3D4 / Tet4) stiffness matrix `Ke = V * B^T * D * B`
/// and returns `(Ke, B_matrix, volume)`.
fn tet4_stiffness_and_b(pts: &[[f64; 3]; 4], dmat: &[[f64; 6]; 6]) -> Option<Tet4StiffnessData> {
    // Edge vectors from node 0
    let a = [
        pts[1][0] - pts[0][0],
        pts[1][1] - pts[0][1],
        pts[1][2] - pts[0][2],
    ];
    let b = [
        pts[2][0] - pts[0][0],
        pts[2][1] - pts[0][1],
        pts[2][2] - pts[0][2],
    ];
    let c = [
        pts[3][0] - pts[0][0],
        pts[3][1] - pts[0][1],
        pts[3][2] - pts[0][2],
    ];
    let det6 = a[0] * (b[1] * c[2] - b[2] * c[1]) - a[1] * (b[0] * c[2] - b[2] * c[0])
        + a[2] * (b[0] * c[1] - b[1] * c[0]);
    let norm2 = |v: [f64; 3]| v[0] * v[0] + v[1] * v[1] + v[2] * v[2];
    let e12 = [
        pts[2][0] - pts[1][0],
        pts[2][1] - pts[1][1],
        pts[2][2] - pts[1][2],
    ];
    let e13 = [
        pts[3][0] - pts[1][0],
        pts[3][1] - pts[1][1],
        pts[3][2] - pts[1][2],
    ];
    let e23 = [
        pts[3][0] - pts[2][0],
        pts[3][1] - pts[2][1],
        pts[3][2] - pts[2][2],
    ];
    let l_rms =
        ((norm2(a) + norm2(b) + norm2(c) + norm2(e12) + norm2(e13) + norm2(e23)) / 6.0).sqrt();
    let scale_floor = (1e-10 * l_rms * l_rms * l_rms).max(1e-300);
    let vol = det6.abs() / 6.0;
    if !l_rms.is_finite() || l_rms <= 0.0 || !det6.is_finite() || det6.abs() <= scale_floor {
        return None;
    }

    // Shape function gradients grad(N_i) = (opposite face normal area vector) / (6 * signed_vol)
    let cross = |u: [f64; 3], v: [f64; 3]| -> [f64; 3] {
        [
            u[1] * v[2] - u[2] * v[1],
            u[2] * v[0] - u[0] * v[2],
            u[0] * v[1] - u[1] * v[0],
        ]
    };
    let sub = |p: [f64; 3], q: [f64; 3]| -> [f64; 3] { [p[0] - q[0], p[1] - q[1], p[2] - q[2]] };

    // Oriented face opposite each node i:
    let opp = [
        cross(sub(pts[2], pts[1]), sub(pts[3], pts[1])), // opp node 0
        cross(sub(pts[3], pts[0]), sub(pts[2], pts[0])), // opp node 1
        cross(sub(pts[1], pts[0]), sub(pts[3], pts[0])), // opp node 2
        cross(sub(pts[2], pts[0]), sub(pts[1], pts[0])), // opp node 3
    ];
    let mut grad = [[0.0_f64; 3]; 4];
    for i in 0..4 {
        let mut g = [opp[i][0] / det6, opp[i][1] / det6, opp[i][2] / det6];
        // Ensure grad(N_i) . (p_i - p_j) = +1
        let j = (i + 1) % 4;
        let diff = sub(pts[i], pts[j]);
        let dot = g[0] * diff[0] + g[1] * diff[1] + g[2] * diff[2];
        if dot < 0.0 {
            g = [-g[0], -g[1], -g[2]];
        }
        grad[i] = g;
    }

    let mut bmat = [[0.0_f64; 12]; 6];
    for (i, &[bx, by, bz]) in grad.iter().enumerate() {
        let col = 3 * i;
        bmat[0][col] = bx;
        bmat[1][col + 1] = by;
        bmat[2][col + 2] = bz;
        bmat[3][col] = by;
        bmat[3][col + 1] = bx;
        bmat[4][col + 1] = bz;
        bmat[4][col + 2] = by;
        bmat[5][col] = bz;
        bmat[5][col + 2] = bx;
    }

    let mut db = [[0.0_f64; 12]; 6];
    for r in 0..6 {
        for c_i in 0..12 {
            let mut s = 0.0;
            for k in 0..6 {
                s += dmat[r][k] * bmat[k][c_i];
            }
            db[r][c_i] = s;
        }
    }
    let mut ke = [[0.0_f64; 12]; 12];
    for i in 0..12 {
        for j in 0..12 {
            let mut s = 0.0;
            for k in 0..6 {
                s += bmat[k][i] * db[k][j];
            }
            ke[i][j] = s * vol;
        }
    }
    Some((ke, bmat, vol))
}

/// Computes a scale-invariant Gmsh characteristic element length (`-clmax`) that safely handles
/// micro-components (< 1 mm) through large industrial housings (> 1000 mm) without clamping panics.
pub fn compute_gmsh_clmax(bmin: [f64; 3], bmax: [f64; 3], grid_resolution: usize) -> f64 {
    let max_span = (bmax[0] - bmin[0])
        .abs()
        .max((bmax[1] - bmin[1]).abs())
        .max((bmax[2] - bmin[2]).abs());
    if !max_span.is_finite() || max_span <= 1e-6 {
        return 1.0;
    }
    let res = grid_resolution.clamp(4, 18) as f64;
    let lo = (max_span * 0.02).max(1e-4);
    let hi = (max_span * 0.30).max(lo);
    (max_span / (res * 1.15)).clamp(lo, hi)
}

/// Gmsh conformal 3D tetrahedral meshing strategies attempted in order before falling back to Voxel Hex8.
/// All stages are strictly Netgen-free (Delaunay / HXT 3D only) so Debian/Ubuntu apt `gmsh` builds
/// work identically to macOS Homebrew and Windows releases.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GmshStrategy {
    /// Stage 1: Frontal-Delaunay 2D + Delaunay 3D with non-destructive OCC auto-healing
    /// (`OCCSewFaces = 0` so multi-volume compounds preserve all distinct solids).
    Stage1DelaunayOccAutoFix,
    /// Stage 2: MeshAdapt 2D + HXT 3D with OCC face sewing (`OCCSewFaces = 1`) and relaxed
    /// geometry/edge tolerances to heal unsewn or dirty third-party STEP shells.
    Stage2HxtMeshAdapt,
    /// Stage 3: Netgen-free MeshAdapt 2D + Delaunay 3D recovery with finer sizing (`0.6x`),
    /// `MeshSizeFactor = 0.65`, curvature refinement, and optimization (`OCCSewFaces = 0`).
    Stage3DelaunayFine,
    /// Stage 4: Ultra-fine Netgen-free MeshAdapt 2D + Delaunay 3D recovery (`0.35x`, native STEP
    /// solids untouched) for thin-walled parts and disconnected multi-body compounds across wide gaps.
    Stage4FineDelaunayRecovery,
}

impl GmshStrategy {
    pub fn label(self) -> &'static str {
        match self {
            GmshStrategy::Stage1DelaunayOccAutoFix => "Stage 1 Delaunay+OCC",
            GmshStrategy::Stage2HxtMeshAdapt => "Stage 2 HXT+MeshAdapt+Sew",
            GmshStrategy::Stage3DelaunayFine => "Stage 3 MeshAdapt+Delaunay Fine",
            GmshStrategy::Stage4FineDelaunayRecovery => "Stage 4 Ultra-Fine Delaunay",
        }
    }

    pub fn clmax_scale(self) -> f64 {
        match self {
            GmshStrategy::Stage1DelaunayOccAutoFix => 1.0,
            GmshStrategy::Stage2HxtMeshAdapt => 1.25,
            GmshStrategy::Stage3DelaunayFine => 0.6,
            GmshStrategy::Stage4FineDelaunayRecovery => 0.35,
        }
    }
}

/// High-order Gmsh curved-element optimization profile used for quadratic (`order = 2`) Tet10 meshes.
/// Strictly Netgen-free (uses Gmsh's built-in OptHom elastic + barrier untangler) so Debian/Ubuntu
/// apt `gmsh` builds behave identically to macOS Homebrew and Windows builds.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum GmshHighOrderProfile {
    /// Linear (`order = 1`) meshing: no high-order curving directives emitted.
    None,
    /// Fast bounded elastic + barrier high-order Jacobian optimization (`HighOrderOptimize = 2`).
    StandardElasticOpt,
    /// Deeper bounded elastic + barrier high-order untangling retry when standard optimization
    /// leaves residual curved inversions on tight small-radius fillets.
    DeepElasticOpt,
}

impl GmshHighOrderProfile {
    fn label(self) -> &'static str {
        match self {
            Self::None => "Linear",
            Self::StandardElasticOpt => "HO-ElasticOpt(L1/P5/I25)",
            Self::DeepElasticOpt => "HO-DeepElasticOpt(L2/P10/I50)",
        }
    }

    fn geo_directives(self, strategy_already_sets_optimize: bool) -> &'static str {
        match self {
            Self::None => "",
            Self::StandardElasticOpt => {
                if strategy_already_sets_optimize {
                    "Mesh.HighOrderOptimize = 2;\n\
                     Mesh.HighOrderNumLayers = 1;\n\
                     Mesh.HighOrderPassMax = 5;\n\
                     Mesh.HighOrderIterMax = 25;\n"
                } else {
                    "Mesh.Optimize = 1;\n\
                     Mesh.HighOrderOptimize = 2;\n\
                     Mesh.HighOrderNumLayers = 1;\n\
                     Mesh.HighOrderPassMax = 5;\n\
                     Mesh.HighOrderIterMax = 25;\n"
                }
            }
            Self::DeepElasticOpt => {
                if strategy_already_sets_optimize {
                    "Mesh.OptimizeThreshold = 0.5;\n\
                     Mesh.HighOrderOptimize = 2;\n\
                     Mesh.HighOrderNumLayers = 2;\n\
                     Mesh.HighOrderPassMax = 10;\n\
                     Mesh.HighOrderIterMax = 50;\n\
                     Mesh.HighOrderThresholdMin = 0.15;\n"
                } else {
                    "Mesh.Optimize = 1;\n\
                     Mesh.OptimizeThreshold = 0.5;\n\
                     Mesh.HighOrderOptimize = 2;\n\
                     Mesh.HighOrderNumLayers = 2;\n\
                     Mesh.HighOrderPassMax = 10;\n\
                     Mesh.HighOrderIterMax = 50;\n\
                     Mesh.HighOrderThresholdMin = 0.15;\n"
                }
            }
        }
    }
}

/// Builds a Gmsh `.geo` script enabling OpenCASCADE geometry healing (`OCCFixDegenerated`,
/// `OCCFixSmallEdges`, `OCCFixSmallFaces`, `OCCAutoFix`, `OCCMakeSolids`, plus `OCCSewFaces`
/// selectively in Stage 2) and curvature-adaptive sizing before merging the STEP solid, with
/// automatic closed-shell volume recovery.
///
/// Never emits Netgen-dependent `Mesh.Algorithm3D = 4` (Frontal 3D), which fails on Debian/Ubuntu
/// system `gmsh` packages.
pub fn build_gmsh_healing_geo(
    step_path: &std::path::Path,
    base_clmax: f64,
    strategy: GmshStrategy,
) -> String {
    build_gmsh_healing_geo_with_high_order(
        step_path,
        base_clmax,
        strategy,
        GmshHighOrderProfile::None,
    )
}

fn build_gmsh_healing_geo_with_high_order(
    step_path: &std::path::Path,
    base_clmax: f64,
    strategy: GmshStrategy,
    ho_profile: GmshHighOrderProfile,
) -> String {
    let eff_clmax = (base_clmax * strategy.clmax_scale()).max(1e-4);
    let min_ratio = match strategy {
        GmshStrategy::Stage1DelaunayOccAutoFix | GmshStrategy::Stage2HxtMeshAdapt => 0.25,
        GmshStrategy::Stage3DelaunayFine => 0.125,
        GmshStrategy::Stage4FineDelaunayRecovery => 0.10,
    };
    let min_size = (eff_clmax * min_ratio).max(1e-4);
    let escaped_step = escape_gmsh_geo_path(step_path);
    let (occ_sew_faces, occ_make_solids, curvature_pts, sets_optimize, strategy_opts) =
        match strategy {
            GmshStrategy::Stage1DelaunayOccAutoFix => (
                0,
                1,
                10,
                false,
                format!(
                    "Mesh.Algorithm = 6;\n\
                 Mesh.Algorithm3D = 1;\n\
                 Mesh.MeshSizeMin = {min_size:.6};\n\
                 Mesh.MeshSizeMax = {eff_clmax:.6};\n"
                ),
            ),
            GmshStrategy::Stage2HxtMeshAdapt => (
                1,
                1,
                10,
                false,
                format!(
                    "Geometry.Tolerance = 1e-4;\n\
                 Mesh.ToleranceEdgeLength = 0.05;\n\
                 Mesh.Algorithm = 1;\n\
                 Mesh.Algorithm3D = 10;\n\
                 Mesh.MeshSizeMin = {min_size:.6};\n\
                 Mesh.MeshSizeMax = {eff_clmax:.6};\n"
                ),
            ),
            GmshStrategy::Stage3DelaunayFine => (
                0,
                1,
                12,
                true,
                format!(
                    "Geometry.Tolerance = 1e-4;\n\
                 Mesh.MeshSizeFactor = 0.65;\n\
                 Mesh.Optimize = 1;\n\
                 Mesh.Algorithm = 1;\n\
                 Mesh.Algorithm3D = 1;\n\
                 Mesh.MeshSizeMin = {min_size:.6};\n\
                 Mesh.MeshSizeMax = {eff_clmax:.6};\n"
                ),
            ),
            GmshStrategy::Stage4FineDelaunayRecovery => (
                0,
                0,
                15,
                true,
                format!(
                    "Mesh.Optimize = 1;\n\
                 Mesh.Algorithm = 1;\n\
                 Mesh.Algorithm3D = 1;\n\
                 Mesh.MeshSizeMin = {min_size:.6};\n\
                 Mesh.MeshSizeMax = {eff_clmax:.6};\n"
                ),
            ),
        };
    let ho_opts = ho_profile.geo_directives(sets_optimize);
    format!(
        "SetFactory(\"OpenCASCADE\");\n\
         General.NumThreads = 1;\n\
         Mesh.RandomSeed = 1;\n\
         Geometry.OCCFixDegenerated = 1;\n\
         Geometry.OCCFixSmallEdges = 1;\n\
         Geometry.OCCFixSmallFaces = 1;\n\
         Geometry.OCCSewFaces = {occ_sew_faces};\n\
         Geometry.OCCAutoFix = 1;\n\
         Geometry.OCCMakeSolids = {occ_make_solids};\n\
         Mesh.MeshSizeFromCurvature = {curvature_pts};\n\
         {strategy_opts}\
         {ho_opts}\
         Merge \"{escaped_step}\";\n\
         v() = Volume{{:}};\n\
         If (#v() == 0)\n\
           s() = Surface{{:}};\n\
           Surface Loop(1) = s();\n\
           Volume(1) = {{1}};\n\
         EndIf\n"
    )
}

/// Extracts bounded diagnostic error/warning/Jacobian lines from BOTH `stdout` and `stderr`
/// of a Gmsh subprocess (Gmsh 4.13/4.15 writes diagnostics across both streams depending on build).
fn extract_gmsh_diagnostic_snippet(stdout: &[u8], stderr: &[u8]) -> String {
    let stdout_s = String::from_utf8_lossy(stdout);
    let stderr_s = String::from_utf8_lossy(stderr);
    let mut picked: Vec<String> = Vec::new();
    let mut fallback: Vec<String> = Vec::new();

    for line in stderr_s.lines().chain(stdout_s.lines()) {
        let t = line.trim();
        if t.is_empty() {
            continue;
        }
        let low = t.to_ascii_lowercase();
        let interesting = low.contains("error")
            || low.contains("warning")
            || low.contains("failed")
            || low.contains("jacobian")
            || low.contains("scaledjac")
            || low.contains("distortion")
            || low.contains("opthom")
            || low.contains("critical value")
            || low.contains("cannot");
        if interesting {
            if !picked.iter().any(|p| p == t) && picked.len() < 12 {
                picked.push(t.to_string());
            }
        } else if !fallback.iter().any(|p| p == t) && fallback.len() < 4 {
            fallback.push(t.to_string());
        }
    }

    let joined = if !picked.is_empty() {
        picked.join(" | ")
    } else {
        fallback.join(" | ")
    };
    const MAX_CHARS: usize = 1200;
    if joined.chars().count() > MAX_CHARS {
        let mut s: String = joined.chars().take(MAX_CHARS).collect();
        s.push_str("...");
        s
    } else {
        joined
    }
}

fn gmsh_version_tag_for_diag(gmsh_bin: &Path) -> String {
    let rep = probe_gmsh_solver();
    if rep.status.executable_path().is_some_and(|p| p == gmsh_bin) {
        if let Some(v) = rep.status.version_string() {
            return v.to_string();
        }
    }
    match probe_gmsh_binary_at(gmsh_bin, Duration::from_secs(2)) {
        SolverProbeStatus::RunnableVersionCompatible { version_string, .. }
        | SolverProbeStatus::VerifiedMinimalExecution { version_string, .. } => version_string,
        _ => "unknown".to_string(),
    }
}

#[allow(clippy::too_many_arguments)]
fn run_gmsh_single_stage(
    gmsh_bin: &Path,
    step_path: &Path,
    tmp_dir: &Path,
    attempt_stem: &str,
    base_clmax: f64,
    strategy: GmshStrategy,
    order: u8,
    ho_profile: GmshHighOrderProfile,
    timeout: Duration,
    ctx: &crate::job::JobContext,
) -> Result<(String, f64, Option<String>), String> {
    if let Err(je) = ctx.check() {
        return Err(format!("CANCELLED: {je}"));
    }
    let expected_etype = if order == 2 { 11 } else { 4 };
    let gmsh_ver = gmsh_version_tag_for_diag(gmsh_bin);
    let geo_path = tmp_dir.join(format!("{attempt_stem}.geo"));
    let msh_path = tmp_dir.join(format!("{attempt_stem}.msh"));
    let geo_src =
        build_gmsh_healing_geo_with_high_order(step_path, base_clmax, strategy, ho_profile);
    std::fs::write(&geo_path, geo_src).map_err(|e| {
        format!(
            "{} [gmsh={gmsh_ver}]: .geo write failed ({e})",
            strategy.label()
        )
    })?;

    let t_attempt = Instant::now();
    let mut cmd = Command::new(gmsh_bin);
    cmd.arg(&geo_path).arg("-3");
    if order == 2 {
        cmd.arg("-order").arg("2");
    }
    cmd.arg("-format")
        .arg("msh2")
        .arg("-v")
        .arg("1")
        .arg("-o")
        .arg(&msh_path);

    let output = run_command_with_timeout_ctx(cmd, timeout, ctx);
    let elapsed_ms = t_attempt.elapsed().as_millis();
    let _ = std::fs::remove_file(&geo_path);

    match output {
        Ok(out) if out.status.success() && msh_path.exists() => {
            match std::fs::read_to_string(&msh_path) {
                Ok(msh_txt) => {
                    let _ = std::fs::remove_file(&msh_path);
                    if msh2_has_volume_elements(&msh_txt, expected_etype) {
                        let eff_clmax = (base_clmax * strategy.clmax_scale()).max(1e-4);
                        Ok((msh_txt, eff_clmax, None))
                    } else {
                        let diag = extract_gmsh_diagnostic_snippet(&out.stdout, &out.stderr);
                        let reason = if diag.is_empty() {
                            "0 Volumenelemente erzeugt".to_string()
                        } else {
                            format!("0 Volumenelemente ({diag})")
                        };
                        Err(format!(
                            "{} [{} | gmsh={gmsh_ver} | exit={:?} | dt={}ms]: {reason}",
                            strategy.label(),
                            ho_profile.label(),
                            out.status.code(),
                            elapsed_ms
                        ))
                    }
                }
                Err(e) => {
                    let _ = std::fs::remove_file(&msh_path);
                    Err(format!(
                        "{} [{} | gmsh={gmsh_ver} | dt={}ms]: MSH-Lesefehler ({e})",
                        strategy.label(),
                        ho_profile.label(),
                        elapsed_ms
                    ))
                }
            }
        }
        Ok(out) => {
            let diag = extract_gmsh_diagnostic_snippet(&out.stdout, &out.stderr);
            let low_diag = diag.to_ascii_lowercase();
            // Gmsh's HighOrderOptimize=2 (OptHom) exits with code 1 whenever an element remains
            // below Gmsh's heuristic ScaledJac target (e.g. 0.10/0.15 on tight fillets) even when
            // it STILL writes a complete MSH2 mesh. Hand such an emitted mesh to our independent,
            // 100%-strict Rust linear+Gauss+corner+Bernstein Jacobian gate — zero gate loosening!
            let is_opthom_threshold_exit = order == 2
                && ho_profile != GmshHighOrderProfile::None
                && out.status.code() == Some(1)
                && msh_path.exists()
                && (low_diag.contains("failed to reach critical value")
                    || low_diag.contains("some measures below critical value"));
            if is_opthom_threshold_exit {
                if let Ok(msh_txt) = std::fs::read_to_string(&msh_path) {
                    let _ = std::fs::remove_file(&msh_path);
                    let elem_count = msh2_count_volume_elements(&msh_txt, expected_etype);
                    if elem_count > 0 {
                        let eff_clmax = (base_clmax * strategy.clmax_scale()).max(1e-4);
                        let note = format!(
                            "{} [{} | gmsh={gmsh_ver} | exit=1 | dt={}ms]: OptHom-Zielwert nicht erreicht, aber {} Tet10-Elemente ausgegeben — strenge Rust-Bernstein-Jacobian-Pruefung folgt ({diag})",
                            strategy.label(),
                            ho_profile.label(),
                            elapsed_ms,
                            elem_count
                        );
                        return Ok((msh_txt, eff_clmax, Some(note)));
                    }
                }
            }
            let _ = std::fs::remove_file(&msh_path);
            Err(format!(
                "{} [{} | gmsh={gmsh_ver} | exit={:?} | dt={}ms]: {}",
                strategy.label(),
                ho_profile.label(),
                out.status.code(),
                elapsed_ms,
                if diag.is_empty() {
                    "keine Gmsh-Diagnoseausgabe"
                } else {
                    &diag
                }
            ))
        }
        Err(e) => {
            let _ = std::fs::remove_file(&msh_path);
            Err(format!(
                "{} [{} | gmsh={gmsh_ver} | dt={}ms]: Gmsh-Aufruf fehlgeschlagen: {e}",
                strategy.label(),
                ho_profile.label(),
                elapsed_ms
            ))
        }
    }
}

/// Counts 3D tetrahedral volume elements of the expected MSH2 element type (`4` for Tet4, `11` for Tet10).
fn msh2_count_volume_elements(msh_txt: &str, expected_etype: usize) -> usize {
    let mut in_elems = false;
    let mut skip_count = false;
    let mut count = 0usize;
    for line in msh_txt.lines() {
        let t = line.trim();
        if t == "$Elements" {
            in_elems = true;
            skip_count = true;
            continue;
        } else if t == "$EndElements" {
            break;
        }
        if !in_elems {
            continue;
        }
        if skip_count {
            skip_count = false;
            continue;
        }
        let mut it = t.split_whitespace();
        let _id = it.next();
        if let Some(et) = it.next() {
            if et.parse::<usize>().ok() == Some(expected_etype) {
                count += 1;
            }
        }
    }
    count
}

/// Checks whether a Gmsh MSH2 text payload contains at least one 3D tetrahedral volume element
/// of the expected MSH2 element type (`4` for Tet4, `11` for Tet10).
fn msh2_has_volume_elements(msh_txt: &str, expected_etype: usize) -> bool {
    msh2_count_volume_elements(msh_txt, expected_etype) > 0
}

/// Executes Gmsh with a 4-stage Netgen-free OCC-healing conformal retry pipeline
/// (`Stage1 -> Stage2 -> Stage3 -> Stage4`).
/// Returns `(msh2_text, winning_strategy, effective_clmax, diagnostic_warnings)`.
fn run_gmsh_with_retry(
    gmsh_bin: &Path,
    solid: &BrepSolid,
    base_clmax: f64,
    order: u8,
    tag: &str,
    ctx: &crate::job::JobContext,
) -> Result<(String, GmshStrategy, f64, Vec<String>), String> {
    if let Err(je) = ctx.check() {
        return Err(format!("CANCELLED: {je}"));
    }
    let tmp_dir = PrivateTempDir::new(&format!("hainbuch_{tag}"))?;
    let step_path = tmp_dir.path.join("model.step");
    solid
        .export_step(&step_path)
        .map_err(|e| format!("STEP-Export für Gmsh fehlgeschlagen: {e}"))?;

    let expected_etype = if order == 2 { 11 } else { 4 };
    let stages = [
        GmshStrategy::Stage1DelaunayOccAutoFix,
        GmshStrategy::Stage2HxtMeshAdapt,
        GmshStrategy::Stage3DelaunayFine,
        GmshStrategy::Stage4FineDelaunayRecovery,
    ];
    let timeout = gmsh_timeout();
    let gmsh_ver = gmsh_version_tag_for_diag(gmsh_bin);
    let mut stage_failures: Vec<String> = Vec::new();
    let mut warnings: Vec<String> = Vec::new();

    for (idx, &stage) in stages.iter().enumerate() {
        if let Err(je) = ctx.check() {
            return Err(format!("CANCELLED: {je}"));
        }
        let geo_path = tmp_dir.path.join(format!("stage_{idx}.geo"));
        let msh_path = tmp_dir.path.join(format!("stage_{idx}.msh"));
        let geo_src = build_gmsh_healing_geo(&step_path, base_clmax, stage);
        if let Err(e) = std::fs::write(&geo_path, geo_src) {
            stage_failures.push(format!(
                "{} [gmsh={gmsh_ver}]: .geo write failed ({e})",
                stage.label()
            ));
            continue;
        }

        let t_stage = Instant::now();
        let mut cmd = Command::new(gmsh_bin);
        cmd.arg(&geo_path).arg("-3");
        if order == 2 {
            cmd.arg("-order").arg("2");
        }
        cmd.arg("-format")
            .arg("msh2")
            .arg("-v")
            .arg("1")
            .arg("-o")
            .arg(&msh_path);

        let output = run_command_with_timeout_ctx(cmd, timeout, ctx);
        let elapsed_ms = t_stage.elapsed().as_millis();
        let _ = std::fs::remove_file(&geo_path);

        match output {
            Ok(out) if out.status.success() && msh_path.exists() => {
                match std::fs::read_to_string(&msh_path) {
                    Ok(msh_txt) => {
                        let _ = std::fs::remove_file(&msh_path);
                        if msh2_has_volume_elements(&msh_txt, expected_etype) {
                            let eff_clmax = (base_clmax * stage.clmax_scale()).max(1e-4);
                            if idx > 0 {
                                warnings.push(format!(
                                    "Gmsh konforme Vernetzung erfolgreich via {} [gmsh={gmsh_ver}, dt={}ms] nach vorherigem Retry ({}).",
                                    stage.label(),
                                    elapsed_ms,
                                    stage_failures.join(" | ")
                                ));
                            }
                            return Ok((msh_txt, stage, eff_clmax, warnings));
                        }
                        let diag = extract_gmsh_diagnostic_snippet(&out.stdout, &out.stderr);
                        let reason = if diag.is_empty() {
                            "0 Volumenelemente erzeugt".to_string()
                        } else {
                            format!("0 Volumenelemente ({diag})")
                        };
                        stage_failures.push(format!(
                            "{} [gmsh={gmsh_ver} | exit={:?} | dt={}ms]: {reason}",
                            stage.label(),
                            out.status.code(),
                            elapsed_ms
                        ));
                    }
                    Err(e) => {
                        let _ = std::fs::remove_file(&msh_path);
                        stage_failures.push(format!(
                            "{} [gmsh={gmsh_ver} | dt={}ms]: MSH-Lesefehler ({e})",
                            stage.label(),
                            elapsed_ms
                        ));
                    }
                }
            }
            Ok(out) => {
                let _ = std::fs::remove_file(&msh_path);
                let diag = extract_gmsh_diagnostic_snippet(&out.stdout, &out.stderr);
                stage_failures.push(format!(
                    "{} [gmsh={gmsh_ver} | exit={:?} | dt={}ms]: {}",
                    stage.label(),
                    out.status.code(),
                    elapsed_ms,
                    if diag.is_empty() {
                        "keine Gmsh-Diagnoseausgabe"
                    } else {
                        &diag
                    }
                ));
            }
            Err(e) => {
                let _ = std::fs::remove_file(&msh_path);
                return Err(format!(
                    "Gmsh-Aufruf fehlgeschlagen ({} | gmsh={gmsh_ver} | dt={}ms): {e}",
                    stage.label(),
                    elapsed_ms
                ));
            }
        }
    }

    Err(format!(
        "Alle {} Gmsh-OCC-Heilungsstufen fehlgeschlagen (gmsh={gmsh_ver}): {}",
        stages.len(),
        stage_failures.join(" | ")
    ))
}

/// Computes aspect-ratio-aware Voxel Hex8 grid counts `[nx, ny, nz]`.
/// On slender/thin parts (such as connecting rods or beams), enforces at least 5 voxels
/// across the thinnest bounding-box axis while scaling proportionally up to safe per-axis (`<= 42`)
/// and total-cell (`<= 12_000`) caps so PCG solving stays fast (< 3 s) and monotonic with `grid_resolution`.
pub fn compute_adaptive_hex8_grid(span: [f64; 3], grid_resolution: usize) -> [usize; 3] {
    const MIN_THIN_CELLS: usize = 5;
    const MAX_AXIS_CELLS: usize = 42;
    const MAX_TOTAL_CELLS: usize = 12_000;

    let safe_span = [
        span[0].abs().max(1e-3),
        span[1].abs().max(1e-3),
        span[2].abs().max(1e-3),
    ];
    let max_span = safe_span[0].max(safe_span[1]).max(safe_span[2]);
    let min_span = safe_span[0].min(safe_span[1]).min(safe_span[2]);
    let res = grid_resolution.clamp(4, 18);
    let res_f = res as f64;
    let is_slender = (max_span / min_span) > 1.25;

    let axis_cap = (12 + 2 * res).min(MAX_AXIS_CELLS);
    let axis_floor = if is_slender { MIN_THIN_CELLS } else { 3 };

    let h_iso = max_span / res_f;
    let h_target = if is_slender {
        let thin_target = (MIN_THIN_CELLS as f64) + 0.25 * (res_f - 4.0);
        h_iso
            .min(min_span / thin_target)
            .max(max_span / axis_cap as f64)
    } else {
        h_iso
    };

    let mut dims = [0usize; 3];
    for k in 0..3 {
        dims[k] = ((safe_span[k] / h_target).round() as usize).clamp(axis_floor, axis_cap);
    }

    while dims[0].saturating_mul(dims[1]).saturating_mul(dims[2]) > MAX_TOTAL_CELLS {
        let mut best_axis = None;
        let mut best_val = axis_floor;
        for (k, &dim) in dims.iter().enumerate() {
            if dim > best_val {
                best_val = dim;
                best_axis = Some(k);
            }
        }
        match best_axis {
            Some(k) => dims[k] -= 1,
            None => break,
        }
    }
    dims
}

/// Optional 3D volume stress probe evaluation request evaluated directly in `f64` on the solved
/// 3D FEM volume mesh (Tet4/Tet10 barycentric shape functions or Hex8 trilinear interpolation)
/// without ever mutating `RenderMesh`.
struct VolumeProbeEval<'a> {
    probes: &'a [Option<[f64; 3]>],
    surface_tol_mm: f64,
    out_vm_mpa: &'a mut Vec<Option<f64>>,
}

/// Computes signed Clapeyron strain energy `U = 0.5 * f^T u` (mJ when `f` in N, `u` in mm).
/// Never masks negative work behind `.abs()` so indefinite/corrupted stiffness trips SPD invariants.
#[inline]
fn compute_signed_strain_energy_mj(rhs: &[f64], u: &[f64]) -> f64 {
    0.5 * rhs.iter().zip(u).map(|(f, d)| f * d).sum::<f64>()
}

/// Solves a 3x3 linear system `M * x = b` in `f64` using scale-aware determinant guarding.
fn solve_3x3_f64(m: [[f64; 3]; 3], b: [f64; 3]) -> Option<[f64; 3]> {
    let c00 = m[1][1] * m[2][2] - m[1][2] * m[2][1];
    let c01 = m[1][2] * m[2][0] - m[1][0] * m[2][2];
    let c02 = m[1][0] * m[2][1] - m[1][1] * m[2][0];
    let det = m[0][0] * c00 + m[0][1] * c01 + m[0][2] * c02;
    let frob2 = m[0][0] * m[0][0]
        + m[0][1] * m[0][1]
        + m[0][2] * m[0][2]
        + m[1][0] * m[1][0]
        + m[1][1] * m[1][1]
        + m[1][2] * m[1][2]
        + m[2][0] * m[2][0]
        + m[2][1] * m[2][1]
        + m[2][2] * m[2][2];
    let scale = (frob2 / 3.0).sqrt().powi(3);
    if !det.is_finite()
        || !scale.is_finite()
        || scale <= 0.0
        || det.abs() <= (1e-12 * scale).max(1e-300)
    {
        return None;
    }
    let inv_det = 1.0 / det;
    let c10 = m[0][2] * m[2][1] - m[0][1] * m[2][2];
    let c11 = m[0][0] * m[2][2] - m[0][2] * m[2][0];
    let c12 = m[0][1] * m[2][0] - m[0][0] * m[2][1];
    let c20 = m[0][1] * m[1][2] - m[0][2] * m[1][1];
    let c21 = m[0][2] * m[1][0] - m[0][0] * m[1][2];
    let c22 = m[0][0] * m[1][1] - m[0][1] * m[1][0];
    let x0 = (c00 * b[0] + c10 * b[1] + c20 * b[2]) * inv_det;
    let x1 = (c01 * b[0] + c11 * b[1] + c21 * b[2]) * inv_det;
    let x2 = (c02 * b[0] + c12 * b[1] + c22 * b[2]) * inv_det;
    if x0.is_finite() && x1.is_finite() && x2.is_finite() {
        Some([x0, x1, x2])
    } else {
        None
    }
}

/// Computes exact `f64` tetrahedral barycentric coordinates `[L0, L1, L2, L3]` for point `p`
/// in linear tetrahedron `(x0, x1, x2, x3)`.
fn tet4_barycentric(
    p: [f64; 3],
    x0: [f64; 3],
    x1: [f64; 3],
    x2: [f64; 3],
    x3: [f64; 3],
) -> Option<[f64; 4]> {
    let m = [
        [x1[0] - x0[0], x2[0] - x0[0], x3[0] - x0[0]],
        [x1[1] - x0[1], x2[1] - x0[1], x3[1] - x0[1]],
        [x1[2] - x0[2], x2[2] - x0[2], x3[2] - x0[2]],
    ];
    let rhs = [p[0] - x0[0], p[1] - x0[1], p[2] - x0[2]];
    let [l1, l2, l3] = solve_3x3_f64(m, rhs)?;
    let l0 = 1.0 - l1 - l2 - l3;
    if l0.is_finite() {
        Some([l0, l1, l2, l3])
    } else {
        None
    }
}

/// Evaluates 3D probe points directly on a solved Conformal Tet4 volume mesh in `f64` via
/// linear tetrahedral barycentric shape-function interpolation of nodal Cauchy stress tensors,
/// with a strictly bounded face-projection fallback for curved-boundary surface probes.
fn eval_probes_on_tet4_volume(
    probes: &[Option<[f64; 3]>],
    node_coords: &[[f64; 3]],
    tets: &[[usize; 4]],
    node_sig: &[[f64; 6]],
    clmax: f64,
    surface_tol_mm: f64,
) -> Vec<Option<f64>> {
    const TET4_FACES: [[usize; 3]; 4] = [[0, 1, 2], [0, 1, 3], [1, 2, 3], [0, 2, 3]];
    let bounded_tol = surface_tol_mm.min((clmax.abs()).max(1.0)).max(1e-3);
    let bounded_tol2 = bounded_tol * bounded_tol;

    probes
        .iter()
        .map(|opt_pt| {
            let pt = (*opt_pt)?;
            if !pt.iter().all(|v| v.is_finite()) {
                return None;
            }
            let mut best_inside: Option<(f64, usize, [f64; 4])> = None;
            let mut best_surf: Option<(f64, usize, [usize; 3], [f64; 3])> = None;

            for (ti, tet) in tets.iter().enumerate() {
                if tet
                    .iter()
                    .any(|&nid| nid >= node_coords.len() || nid >= node_sig.len())
                {
                    continue;
                }
                let p0 = node_coords[tet[0]];
                let p1 = node_coords[tet[1]];
                let p2 = node_coords[tet[2]];
                let p3 = node_coords[tet[3]];
                let mut tmin = [f64::INFINITY; 3];
                let mut tmax = [f64::NEG_INFINITY; 3];
                for p in [p0, p1, p2, p3] {
                    for k in 0..3 {
                        tmin[k] = tmin[k].min(p[k]);
                        tmax[k] = tmax[k].max(p[k]);
                    }
                }
                let pad = bounded_tol + 1e-4;
                if pt[0] < tmin[0] - pad
                    || pt[0] > tmax[0] + pad
                    || pt[1] < tmin[1] - pad
                    || pt[1] > tmax[1] + pad
                    || pt[2] < tmin[2] - pad
                    || pt[2] > tmax[2] + pad
                {
                    continue;
                }
                if let Some(l) = tet4_barycentric(pt, p0, p1, p2, p3) {
                    let min_l = l[0].min(l[1]).min(l[2]).min(l[3]);
                    if min_l >= -1e-6 && best_inside.is_none_or(|(cur, _, _)| min_l > cur) {
                        best_inside = Some((min_l, ti, l));
                    }
                }
                if best_inside.is_none() {
                    let pts = [p0, p1, p2, p3];
                    for f in TET4_FACES {
                        let (d2, bary) =
                            closest_point_on_triangle_bary(pt, pts[f[0]], pts[f[1]], pts[f[2]]);
                        if d2 <= bounded_tol2 && best_surf.is_none_or(|(cur, _, _, _)| d2 < cur) {
                            best_surf = Some((d2, ti, f, bary));
                        }
                    }
                }
            }

            if let Some((_, ti, l_raw)) = best_inside {
                let mut l = [
                    l_raw[0].clamp(0.0, 1.0),
                    l_raw[1].clamp(0.0, 1.0),
                    l_raw[2].clamp(0.0, 1.0),
                    l_raw[3].clamp(0.0, 1.0),
                ];
                let sum = l[0] + l[1] + l[2] + l[3];
                if !sum.is_finite() || sum <= 1e-12 {
                    return None;
                }
                let inv = 1.0 / sum;
                for v in &mut l {
                    *v *= inv;
                }
                let tet = tets[ti];
                let mut sig = [0.0_f64; 6];
                for a in 0..4 {
                    let ns = &node_sig[tet[a]];
                    for k in 0..6 {
                        sig[k] += l[a] * ns[k];
                    }
                }
                let vm = von_mises_from_tensor(&sig);
                vm.is_finite().then_some(vm)
            } else if let Some((_, ti, f, bary)) = best_surf {
                let tet = tets[ti];
                let mut sig = [0.0_f64; 6];
                for a in 0..3 {
                    let ns = &node_sig[tet[f[a]]];
                    for k in 0..6 {
                        sig[k] += bary[a] * ns[k];
                    }
                }
                let vm = von_mises_from_tensor(&sig);
                vm.is_finite().then_some(vm)
            } else {
                None
            }
        })
        .collect()
}

/// Evaluates quadratic Tet10 shape functions `N[0..10]` at barycentric coordinates `[L0, L1, L2, L3]`.
#[inline]
fn tet10_shape_functions(l: [f64; 4]) -> [f64; 10] {
    let mut n = [0.0_f64; 10];
    for i in 0..4 {
        n[i] = l[i] * (2.0 * l[i] - 1.0);
    }
    for (e_idx, &(a, b)) in TET10_EDGE_PAIRS.iter().enumerate() {
        n[4 + e_idx] = 4.0 * l[a] * l[b];
    }
    n
}

/// Evaluates 3D probe points directly on a solved Conformal Tet10 volume mesh in `f64` via
/// isoparametric Newton-Raphson inversion and exact quadratic Tet10 shape-function interpolation
/// of nodal Cauchy stress tensors, with a bounded Tri6 sub-triangle boundary fallback.
fn eval_probes_on_tet10_volume(
    probes: &[Option<[f64; 3]>],
    node_coords: &[[f64; 3]],
    tets: &[[usize; 10]],
    node_sig: &[[f64; 6]],
    clmax: f64,
    surface_tol_mm: f64,
) -> Vec<Option<f64>> {
    const DL: [[f64; 3]; 4] = [
        [-1.0, -1.0, -1.0],
        [1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
        [0.0, 0.0, 1.0],
    ];
    const TET10_REF_L: [[f64; 4]; 10] = [
        [1.0, 0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
        [0.5, 0.5, 0.0, 0.0],
        [0.0, 0.5, 0.5, 0.0],
        [0.5, 0.0, 0.5, 0.0],
        [0.5, 0.0, 0.0, 0.5],
        [0.0, 0.0, 0.5, 0.5],
        [0.0, 0.5, 0.0, 0.5],
    ];
    const TET10_FACE_SUBTRIS: [[usize; 3]; 16] = [
        [0, 4, 6],
        [4, 1, 5],
        [6, 5, 2],
        [4, 5, 6],
        [0, 4, 7],
        [4, 1, 9],
        [7, 9, 3],
        [4, 9, 7],
        [1, 5, 9],
        [5, 2, 8],
        [9, 8, 3],
        [5, 8, 9],
        [0, 6, 7],
        [6, 2, 8],
        [7, 8, 3],
        [6, 8, 7],
    ];

    let bounded_tol = surface_tol_mm.min((clmax.abs()).max(1.0)).max(1e-3);
    let bounded_tol2 = bounded_tol * bounded_tol;

    probes
        .iter()
        .map(|opt_pt| {
            let pt = (*opt_pt)?;
            if !pt.iter().all(|v| v.is_finite()) {
                return None;
            }
            let mut best_inside: Option<(f64, usize, [f64; 4])> = None;
            let mut best_surf: Option<(f64, usize, [f64; 4])> = None;

            for (ti, tet) in tets.iter().enumerate() {
                if tet
                    .iter()
                    .any(|&nid| nid >= node_coords.len() || nid >= node_sig.len())
                {
                    continue;
                }
                let mut pts = [[0.0_f64; 3]; 10];
                let mut tmin = [f64::INFINITY; 3];
                let mut tmax = [f64::NEG_INFINITY; 3];
                for a in 0..10 {
                    let p = node_coords[tet[a]];
                    pts[a] = p;
                    for k in 0..3 {
                        tmin[k] = tmin[k].min(p[k]);
                        tmax[k] = tmax[k].max(p[k]);
                    }
                }
                let pad = bounded_tol + 1e-4;
                if pt[0] < tmin[0] - pad
                    || pt[0] > tmax[0] + pad
                    || pt[1] < tmin[1] - pad
                    || pt[1] > tmax[1] + pad
                    || pt[2] < tmin[2] - pad
                    || pt[2] > tmax[2] + pad
                {
                    continue;
                }
                let elem_scale = ((tmax[0] - tmin[0]).powi(2)
                    + (tmax[1] - tmin[1]).powi(2)
                    + (tmax[2] - tmin[2]).powi(2))
                .sqrt()
                .max(1e-6);

                if let Some(l_lin) = tet4_barycentric(pt, pts[0], pts[1], pts[2], pts[3]) {
                    let min_lin = l_lin[0].min(l_lin[1]).min(l_lin[2]).min(l_lin[3]);
                    let max_lin = l_lin[0].max(l_lin[1]).max(l_lin[2]).max(l_lin[3]);
                    if min_lin >= -0.35 && max_lin <= 1.35 {
                        let mut r = l_lin[1];
                        let mut s = l_lin[2];
                        let mut t = l_lin[3];
                        let mut converged = false;
                        for _iter in 0..8 {
                            let l = [1.0 - r - s - t, r, s, t];
                            let n = tet10_shape_functions(l);
                            let mut x = [0.0_f64; 3];
                            for i in 0..10 {
                                x[0] += n[i] * pts[i][0];
                                x[1] += n[i] * pts[i][1];
                                x[2] += n[i] * pts[i][2];
                            }
                            let res = [x[0] - pt[0], x[1] - pt[1], x[2] - pt[2]];
                            let res_norm =
                                (res[0] * res[0] + res[1] * res[1] + res[2] * res[2]).sqrt();
                            if res_norm <= 1e-10 * elem_scale {
                                converged = true;
                                break;
                            }
                            let mut jmat = [[0.0_f64; 3]; 3];
                            for i in 0..4 {
                                let f = 4.0 * l[i] - 1.0;
                                for c in 0..3 {
                                    let dn = f * DL[i][c];
                                    jmat[0][c] += dn * pts[i][0];
                                    jmat[1][c] += dn * pts[i][1];
                                    jmat[2][c] += dn * pts[i][2];
                                }
                            }
                            for (e_idx, &(a, b)) in TET10_EDGE_PAIRS.iter().enumerate() {
                                let k = 4 + e_idx;
                                for c in 0..3 {
                                    let dn = 4.0 * (l[b] * DL[a][c] + l[a] * DL[b][c]);
                                    jmat[0][c] += dn * pts[k][0];
                                    jmat[1][c] += dn * pts[k][1];
                                    jmat[2][c] += dn * pts[k][2];
                                }
                            }
                            let Some(delta) = solve_3x3_f64(jmat, [-res[0], -res[1], -res[2]])
                            else {
                                break;
                            };
                            r += delta[0];
                            s += delta[1];
                            t += delta[2];
                            if !r.is_finite()
                                || !s.is_finite()
                                || !t.is_finite()
                                || r.abs() > 2.0
                                || s.abs() > 2.0
                                || t.abs() > 2.0
                            {
                                break;
                            }
                        }
                        if converged {
                            let l = [1.0 - r - s - t, r, s, t];
                            let min_l = l[0].min(l[1]).min(l[2]).min(l[3]);
                            if min_l >= -1e-6 && best_inside.is_none_or(|(cur, _, _)| min_l > cur) {
                                best_inside = Some((min_l, ti, l));
                            }
                        }
                    }
                }

                if best_inside.is_none() {
                    for sub in TET10_FACE_SUBTRIS {
                        let (d2, bary) = closest_point_on_triangle_bary(
                            pt,
                            pts[sub[0]],
                            pts[sub[1]],
                            pts[sub[2]],
                        );
                        if d2 <= bounded_tol2 && best_surf.is_none_or(|(cur, _, _)| d2 < cur) {
                            let mut l = [0.0_f64; 4];
                            for k in 0..4 {
                                l[k] = bary[0] * TET10_REF_L[sub[0]][k]
                                    + bary[1] * TET10_REF_L[sub[1]][k]
                                    + bary[2] * TET10_REF_L[sub[2]][k];
                            }
                            best_surf = Some((d2, ti, l));
                        }
                    }
                }
            }

            let chosen = if let Some((_, ti, l_raw)) = best_inside {
                let mut l = [
                    l_raw[0].clamp(0.0, 1.0),
                    l_raw[1].clamp(0.0, 1.0),
                    l_raw[2].clamp(0.0, 1.0),
                    l_raw[3].clamp(0.0, 1.0),
                ];
                let sum = l[0] + l[1] + l[2] + l[3];
                if !sum.is_finite() || sum <= 1e-12 {
                    return None;
                }
                let inv = 1.0 / sum;
                for v in &mut l {
                    *v *= inv;
                }
                Some((ti, l))
            } else {
                best_surf.map(|(_, ti, l)| (ti, l))
            };

            let (ti, l) = chosen?;
            let tet = tets[ti];
            let n = tet10_shape_functions(l);
            let mut sig = [0.0_f64; 6];
            for a in 0..10 {
                let ns = &node_sig[tet[a]];
                for k in 0..6 {
                    sig[k] += n[a] * ns[k];
                }
            }
            let vm = von_mises_from_tensor(&sig);
            vm.is_finite().then_some(vm)
        })
        .collect()
}

/// Evaluates 3D probe points directly on a solved Voxel Hex8 volume mesh in `f64` via
/// trilinear Cauchy stress tensor interpolation with a strictly bounded active-cell fallback.
#[allow(clippy::too_many_arguments)]
fn eval_probes_on_hex8_volume(
    probes: &[Option<[f64; 3]>],
    node_map: &HashMap<(usize, usize, usize), usize>,
    node_coords: &[[f64; 3]],
    anchored_node: &[bool],
    node_sig: &[[f64; 6]],
    bmin: [f64; 3],
    hx: f64,
    hy: f64,
    hz: f64,
    nx: usize,
    ny: usize,
    nz: usize,
    surface_tol_mm: f64,
) -> Vec<Option<f64>> {
    let h_max = hx.max(hy).max(hz);
    let bounded_tol = surface_tol_mm.min((h_max * 1.15).max(1e-3)).max(1e-3);
    let bounded_tol2 = bounded_tol * bounded_tol;

    probes
        .iter()
        .map(|opt_pt| {
            let pt = (*opt_pt)?;
            if nx == 0 || ny == 0 || nz == 0 || !pt.iter().all(|v| v.is_finite()) {
                return None;
            }
            let fx = (pt[0] - bmin[0]) / hx;
            let fy = (pt[1] - bmin[1]) / hy;
            let fz = (pt[2] - bmin[2]) / hz;
            if !fx.is_finite() || !fy.is_finite() || !fz.is_finite() {
                return None;
            }
            let tol_x = bounded_tol / hx.max(1e-9);
            let tol_y = bounded_tol / hy.max(1e-9);
            let tol_z = bounded_tol / hz.max(1e-9);
            if fx < -tol_x
                || fx > nx as f64 + tol_x
                || fy < -tol_y
                || fy > ny as f64 + tol_y
                || fz < -tol_z
                || fz > nz as f64 + tol_z
            {
                return None;
            }
            let ix = (fx.floor() as isize).clamp(0, (nx - 1) as isize) as usize;
            let iy = (fy.floor() as isize).clamp(0, (ny - 1) as isize) as usize;
            let iz = (fz.floor() as isize).clamp(0, (nz - 1) as isize) as usize;
            let tx = (fx - ix as f64).clamp(0.0, 1.0);
            let ty = (fy - iy as f64).clamp(0.0, 1.0);
            let tz = (fz - iz as f64).clamp(0.0, 1.0);
            let mut corners = [0usize; 8];
            let mut all_present = true;
            'corners: for dz in 0..=1usize {
                for dy in 0..=1usize {
                    for dx in 0..=1usize {
                        if let Some(&nid) = node_map.get(&(ix + dx, iy + dy, iz + dz)) {
                            if nid < node_sig.len() {
                                corners[(dz << 2) | (dy << 1) | dx] = nid;
                            } else {
                                all_present = false;
                                break 'corners;
                            }
                        } else {
                            all_present = false;
                            break 'corners;
                        }
                    }
                }
            }
            if all_present {
                let wx = [1.0 - tx, tx];
                let wy = [1.0 - ty, ty];
                let wz = [1.0 - tz, tz];
                let mut sig = [0.0_f64; 6];
                for dz in 0..=1usize {
                    for dy in 0..=1usize {
                        for dx in 0..=1usize {
                            let w = wx[dx] * wy[dy] * wz[dz];
                            let ns = &node_sig[corners[(dz << 2) | (dy << 1) | dx]];
                            for k in 0..6 {
                                sig[k] += w * ns[k];
                            }
                        }
                    }
                }
                let vm = von_mises_from_tensor(&sig);
                return vm.is_finite().then_some(vm);
            }

            let mut best: Option<(f64, usize)> = None;
            for (nid, &nc) in node_coords.iter().enumerate() {
                if !anchored_node.get(nid).copied().unwrap_or(false) || nid >= node_sig.len() {
                    continue;
                }
                let d2 =
                    (nc[0] - pt[0]).powi(2) + (nc[1] - pt[1]).powi(2) + (nc[2] - pt[2]).powi(2);
                if d2 <= bounded_tol2 && best.is_none_or(|(cur, _)| d2 < cur) {
                    best = Some((d2, nid));
                }
            }
            let (_, nid) = best?;
            let vm = von_mises_from_tensor(&node_sig[nid]);
            vm.is_finite().then_some(vm)
        })
        .collect()
}

#[allow(clippy::too_many_arguments)]
fn run_conformal_tet4_gmsh(
    gmsh_bin: &Path,
    solid: &BrepSolid,
    mesh: &RenderMesh,
    mass_props: &MassProperties,
    config: &FemConfig,
    t0: Instant,
    ctx: &crate::job::JobContext,
    discrete_out: &mut Option<DiscreteSolveProof>,
    probe_eval: Option<VolumeProbeEval<'_>>,
) -> Result<FemResult, String> {
    let e_mpa = config.material.youngs_modulus_mpa();
    let nu = config.material.poissons_ratio();
    let sy_mpa = config.material.yield_strength_mpa();

    let bmin = mass_props.bbox_min;
    let bmax = mass_props.bbox_max;
    let base_clmax = compute_gmsh_clmax(bmin, bmax, config.grid_resolution);

    ctx.set_progress(0.1);
    let t_mesh = Instant::now();
    let (msh_txt, strategy_used, clmax, mut warnings) =
        run_gmsh_with_retry(gmsh_bin, solid, base_clmax, 1, "fem4", ctx)?;
    ctx.set_progress(0.45);

    // Parse MSH2 $Nodes and $Elements (type 4 = 4-node tetrahedron)
    let mut id_to_idx: HashMap<usize, usize> = HashMap::new();
    let mut node_coords: Vec<[f64; 3]> = Vec::new();
    let mut tets: Vec<[usize; 4]> = Vec::new();
    let mut section = "";
    let mut skip_count_line = false;
    for line in msh_txt.lines() {
        let t = line.trim();
        if t == "$Nodes" {
            section = "nodes";
            skip_count_line = true;
            continue;
        } else if t == "$EndNodes" || t == "$EndElements" {
            section = "";
            continue;
        } else if t == "$Elements" {
            section = "elems";
            skip_count_line = true;
            continue;
        }
        if skip_count_line {
            skip_count_line = false;
            continue;
        }
        if section == "nodes" {
            let parts: Vec<&str> = t.split_whitespace().collect();
            if parts.len() >= 4 {
                if let (Ok(id), Ok(x), Ok(y), Ok(z)) = (
                    parts[0].parse::<usize>(),
                    parts[1].parse::<f64>(),
                    parts[2].parse::<f64>(),
                    parts[3].parse::<f64>(),
                ) {
                    if x.is_finite() && y.is_finite() && z.is_finite() {
                        let idx = node_coords.len();
                        id_to_idx.insert(id, idx);
                        node_coords.push([x, y, z]);
                    }
                }
            }
        } else if section == "elems" {
            let parts: Vec<&str> = t.split_whitespace().collect();
            if parts.len() >= 7 {
                if let (Ok(etype), Ok(ntags)) =
                    (parts[1].parse::<usize>(), parts[2].parse::<usize>())
                {
                    if etype == 4 && parts.len() >= 3 + ntags + 4 {
                        let base = 3 + ntags;
                        if let (Ok(a), Ok(b), Ok(c), Ok(d)) = (
                            parts[base].parse::<usize>(),
                            parts[base + 1].parse::<usize>(),
                            parts[base + 2].parse::<usize>(),
                            parts[base + 3].parse::<usize>(),
                        ) {
                            if let (Some(&ia), Some(&ib), Some(&ic), Some(&id_)) = (
                                id_to_idx.get(&a),
                                id_to_idx.get(&b),
                                id_to_idx.get(&c),
                                id_to_idx.get(&d),
                            ) {
                                tets.push([ia, ib, ic, id_]);
                            }
                        }
                    }
                }
            }
        }
    }

    if tets.is_empty() || node_coords.len() < 4 {
        return Ok(fail_fem(
            FemStatus::InvalidEmptyMesh,
            "Conformal Tet4 (Gmsh)",
            e_mpa,
            nu,
            sy_mpa,
            mesh.positions.len(),
            t0,
            "Gmsh erzeugte kein gültiges 3D-Tetraedernetz.",
            warnings,
        ));
    }
    let meshing_ms = t_mesh.elapsed().as_secs_f64() * 1000.0;

    let num_nodes = node_coords.len();
    let ndof = num_nodes * 3;
    let actual_bytes = estimate_actual_fem_solver_bytes(ndof, tets.len(), 4);
    if let Err(msg) = ctx.check_mesh_budget(ndof, actual_bytes) {
        return Ok(fail_fem(
            FemStatus::ResourceBudgetExceeded,
            "Conformal Tet4 (Gmsh)",
            e_mpa,
            nu,
            sy_mpa,
            mesh.positions.len(),
            t0,
            msg,
            warnings,
        ));
    }
    let mut amin = [f64::INFINITY; 3];
    let mut amax = [f64::NEG_INFINITY; 3];
    for p in &node_coords {
        for k in 0..3 {
            amin[k] = amin[k].min(p[k]);
            amax[k] = amax[k].max(p[k]);
        }
    }
    let mut face_tol = compute_scaled_face_tol((clmax * 0.14).clamp(0.15, 1.5), amin, amax);
    let fixed_mask = if !config.fixed_face_ids.is_empty() {
        select_nodes_on_brep_faces(&node_coords, mesh, &config.fixed_face_ids, face_tol)
    } else {
        select_conformal_side_nodes(&node_coords, config.fixed_side, amin, amax, None, true)
    };

    let mut fixed_dof = vec![false; ndof];
    let mut fixed_node_count = 0usize;
    for (nid, &is_fix) in fixed_mask.iter().enumerate() {
        if is_fix {
            fixed_dof[3 * nid] = true;
            fixed_dof[3 * nid + 1] = true;
            fixed_dof[3 * nid + 2] = true;
            fixed_node_count += 1;
        }
    }
    if fixed_node_count == 0 {
        return Ok(fail_fem(
            FemStatus::InvalidNoFixedNodes,
            "Conformal Tet4 (Gmsh)",
            e_mpa,
            nu,
            sy_mpa,
            mesh.positions.len(),
            t0,
            "Abbruch: Keine Lagerknoten auf gewählter Fixierfläche gefunden.",
            warnings,
        ));
    }
    let bbox_diag =
        ((amax[0] - amin[0]).powi(2) + (amax[1] - amin[1]).powi(2) + (amax[2] - amin[2]).powi(2))
            .sqrt();
    if fixed_node_count < 3 || !fixed_nodes_are_non_collinear(&node_coords, &fixed_dof, bbox_diag) {
        let msg = if fixed_node_count < 3 {
            format!("Abbruch: Unzureichende Lagerung ({fixed_node_count} Knoten < 3 für statische Bestimmtheit).")
        } else {
            "Abbruch: Kollineare Lagerknoten — Rotation um die Lagerachse nicht gesperrt (Starrkörpermodus).".to_string()
        };
        return Ok(fail_fem(
            FemStatus::InvalidInsufficientSupports,
            "Conformal Tet4 (Gmsh)",
            e_mpa,
            nu,
            sy_mpa,
            mesh.positions.len(),
            t0,
            msg,
            warnings,
        ));
    }

    // Filter out any disconnected Tet4 components not anchored to fixed nodes (prevents singular rigid-body modes!)
    let mut node_adj: Vec<Vec<usize>> = vec![Vec::new(); num_nodes];
    for tet in &tets {
        for a in 0..4 {
            for b in (a + 1)..4 {
                node_adj[tet[a]].push(tet[b]);
                node_adj[tet[b]].push(tet[a]);
            }
        }
    }
    let comp_report = filter_well_constrained_components(
        num_nodes,
        &node_coords,
        &node_adj,
        &fixed_dof,
        bbox_diag,
    );
    let anchored_node = comp_report.anchored_nodes;
    let orig_tet_count = tets.len();
    tets.retain(|tet| tet.iter().all(|&nid| anchored_node[nid]));
    if tets.len() < orig_tet_count {
        if comp_report.underconstrained_components > 0 {
            warnings.push(format!(
                "{} Tet4-Elemente aus {} unzureichend gelagerten/unverbundenen Komponenten entfernt (Starrkörpermodus verhindert).",
                orig_tet_count - tets.len(),
                comp_report.unanchored_components + comp_report.underconstrained_components
            ));
        } else {
            warnings.push(format!(
                "{} unverbundene Tet4-Elemente ohne Lagerkontakt entfernt (Starrkörpermodus verhindert).",
                orig_tet_count - tets.len()
            ));
        }
    }
    if tets.is_empty() {
        let status = if comp_report.underconstrained_components > 0 {
            FemStatus::InvalidInsufficientSupports
        } else {
            FemStatus::InvalidNoFixedNodes
        };
        return Ok(fail_fem(
            status,
            "Conformal Tet4 (Gmsh)",
            e_mpa,
            nu,
            sy_mpa,
            mesh.positions.len(),
            t0,
            "Abbruch: Kein zusammenhängendes Tet4-Netz mit Lagerkontakt.",
            warnings,
        ));
    }

    if tets.len() < orig_tet_count {
        let (nmin, nmax) = recompute_anchored_bounds(&node_coords, &anchored_node);
        amin = nmin;
        amax = nmax;
        face_tol = compute_scaled_face_tol((clmax * 0.14).clamp(0.15, 1.5), amin, amax);
    }

    // Consistent area-weighted nodal load distribution over ONLY exterior Tet4 boundary triangles (count == 1)
    let raw_load_mask = if !config.load_face_ids.is_empty() {
        select_nodes_on_brep_faces(&node_coords, mesh, &config.load_face_ids, face_tol)
    } else {
        select_conformal_side_nodes(
            &node_coords,
            config.load_side,
            amin,
            amax,
            Some(&anchored_node),
            true,
        )
    };
    let is_load_node: Vec<bool> = (0..num_nodes)
        .map(|nid| anchored_node[nid] && !fixed_dof[3 * nid] && raw_load_mask[nid])
        .collect();
    let (mut load_weight, mut total_weight) = compute_tet4_exterior_load_weights_with_border(
        &tets,
        &node_coords,
        &raw_load_mask,
        &anchored_node,
        &fixed_dof,
    );
    if total_weight <= 1e-12 {
        for (nid, &ok) in is_load_node.iter().enumerate() {
            if ok {
                load_weight[nid] = 1.0;
                total_weight += 1.0;
            }
        }
        if total_weight > 1e-12 {
            warnings.push(
                "Hinweis: Keine zusammenhängenden Tet4-Außenflächendreiecke auf der Lastfläche — gleichmäßige Knotenlast (Fallback) verwendet."
                    .into(),
            );
        }
    }
    if total_weight <= 1e-12 {
        return Ok(fail_fem(
            FemStatus::InvalidNoLoadNodes,
            "Conformal Tet4 (Gmsh)",
            e_mpa,
            nu,
            sy_mpa,
            mesh.positions.len(),
            t0,
            "Abbruch: Keine freien Lastknoten auf der gewählten Lastfläche (Fixier- und Lastseite identisch?).",
            warnings,
        ));
    }

    let mut rhs = vec![0.0_f64; ndof];
    let inv_w = 1.0 / total_weight;
    for (nid, &w) in load_weight.iter().enumerate() {
        if w > 0.0 {
            let s = w * inv_w;
            rhs[3 * nid] += config.force_n[0] * s;
            rhs[3 * nid + 1] += config.force_n[1] * s;
            rhs[3 * nid + 2] += config.force_n[2] * s;
        }
    }
    for i in 0..ndof {
        if fixed_dof[i] {
            rhs[i] = 0.0;
        }
    }
    let volume_mesh_sha256 = compute_volume_mesh_fingerprint_v3("tet4", &node_coords, &tets)?;
    let discrete_bc_sha256 = compute_discrete_bc_fingerprint_v3(&fixed_dof, &rhs)?;
    *discrete_out = Some(DiscreteSolveProof {
        volume_mesh_sha256,
        discrete_bc_sha256,
        tet10_jacobian_cert: None,
    });

    let t_solve = Instant::now();
    let dmat = elasticity_matrix(e_mpa, nu);
    let mut rows: Vec<HashMap<usize, f64>> = vec![HashMap::new(); ndof];
    let mut elem_b: Vec<Option<([[f64; 12]; 6], f64)>> = Vec::with_capacity(tets.len());
    let mut valid_tets = 0usize;

    for tet in &tets {
        let pts = [
            node_coords[tet[0]],
            node_coords[tet[1]],
            node_coords[tet[2]],
            node_coords[tet[3]],
        ];
        if let Some((ke, bmat, vol)) = tet4_stiffness_and_b(&pts, &dmat) {
            valid_tets += 1;
            elem_b.push(Some((bmat, vol)));
            let mut dofs = [0usize; 12];
            for a in 0..4 {
                dofs[3 * a] = 3 * tet[a];
                dofs[3 * a + 1] = 3 * tet[a] + 1;
                dofs[3 * a + 2] = 3 * tet[a] + 2;
            }
            for i in 0..12 {
                let ri = dofs[i];
                if fixed_dof[ri] {
                    continue;
                }
                for j in 0..12 {
                    let cj = dofs[j];
                    if fixed_dof[cj] {
                        continue;
                    }
                    let v = ke[i][j];
                    if v.abs() > 1e-14 {
                        *rows[ri].entry(cj).or_insert(0.0) += v;
                    }
                }
            }
        } else {
            elem_b.push(None);
        }
    }

    if valid_tets < tets.len() {
        return Ok(fail_fem(
            FemStatus::NotConverged,
            "Conformal Tet4 (Gmsh)",
            e_mpa,
            nu,
            sy_mpa,
            mesh.positions.len(),
            t0,
            format!(
                "Abbruch: {} von {} Tet4-Elementen sind invertiert oder degeneriert.",
                tets.len() - valid_tets,
                tets.len()
            ),
            warnings,
        ));
    }

    let mut csr_cols: Vec<Vec<(usize, f64)>> = Vec::with_capacity(ndof);
    let mut inv_diag = vec![1.0_f64; ndof];
    for i in 0..ndof {
        if fixed_dof[i] || rows[i].is_empty() {
            csr_cols.push(vec![(i, 1.0)]);
            rhs[i] = 0.0;
            inv_diag[i] = 1.0;
        } else {
            let diag = rows[i].get(&i).copied().unwrap_or(0.0);
            if !diag.is_finite() || diag <= 0.0 {
                return Ok(fail_fem(
                    FemStatus::NotConverged,
                    "Conformal Tet4 (Gmsh)",
                    e_mpa,
                    nu,
                    sy_mpa,
                    mesh.positions.len(),
                    t0,
                    format!(
                        "Ungültige Steifigkeitsdiagonale (diag={diag:.3e}) an Freiheitsgrad {i}."
                    ),
                    warnings,
                ));
            }
            inv_diag[i] = 1.0 / diag;
            let mut entries: Vec<(usize, f64)> = rows[i].drain().collect();
            entries.sort_unstable_by_key(|&(c, _)| c);
            csr_cols.push(entries);
        }
    }

    let rhs_norm = rhs.iter().map(|v| v * v).sum::<f64>().sqrt();
    if !rhs_norm.is_finite() || rhs_norm < 1e-12 {
        return Ok(fail_fem(
            FemStatus::InvalidZeroForce,
            "Conformal Tet4 (Gmsh)",
            e_mpa,
            nu,
            sy_mpa,
            mesh.positions.len(),
            t0,
            "Abbruch: Effektiver Lastvektor ist Null.",
            warnings,
        ));
    }

    let max_iters = ndof.clamp(3000, 12000);
    let (u, iters) = match solve_pcg_linear_ctx(&csr_cols, &inv_diag, &rhs, 1e-6, max_iters, ctx) {
        Ok(sol) => sol,
        Err(PcgError::Cancelled(je)) => {
            return Ok(fail_fem(
                FemStatus::Cancelled,
                "Conformal Tet4 (Gmsh)",
                e_mpa,
                nu,
                sy_mpa,
                mesh.positions.len(),
                t0,
                je.to_string(),
                warnings,
            ));
        }
        Err(PcgError::NotConverged(iters)) => {
            return Ok(fail_fem(
                FemStatus::NotConverged,
                "Conformal Tet4 (Gmsh)",
                e_mpa,
                nu,
                sy_mpa,
                mesh.positions.len(),
                t0,
                format!("PCG-Solver nach {iters} Iterationen nicht konvergiert."),
                warnings,
            ));
        }
    };
    let strain_energy_mj: f64 = compute_signed_strain_energy_mj(&rhs, &u);
    if !strain_energy_mj.is_finite() || strain_energy_mj <= 0.0 {
        return Ok(fail_fem(
            FemStatus::NotConverged,
            "Conformal Tet4 (Gmsh)",
            e_mpa,
            nu,
            sy_mpa,
            mesh.positions.len(),
            t0,
            format!(
                "Abbruch: Nicht-positive oder nicht-endliche Verzerrungsenergie (Tet4: U={strain_energy_mj:.4e} mJ <= 0)."
            ),
            warnings,
        ));
    }
    ctx.set_progress(0.85);

    // Volume-weighted 6-component stress-tensor averaging at nodes before computing Von-Mises
    let mut node_sig_sum = vec![[0.0_f64; 6]; num_nodes];
    let mut node_sig_w = vec![0.0_f64; num_nodes];
    let mut elem_vm_vec = Vec::with_capacity(tets.len());
    let mut max_elem_vm = 0.0_f64;
    let mut reaction_force_n = [0.0_f64; 3];
    let mut reaction_moment_n_mm = [0.0_f64; 3];
    let (pivot_r0, l_char_mm) = compute_mesh_pivot_and_lchar(&node_coords);
    for (ti, tet) in tets.iter().enumerate() {
        let Some((bmat, vol)) = elem_b[ti] else {
            elem_vm_vec.push(0.0);
            continue;
        };
        let mut ue = [0.0_f64; 12];
        for a in 0..4 {
            ue[3 * a] = u[3 * tet[a]];
            ue[3 * a + 1] = u[3 * tet[a] + 1];
            ue[3 * a + 2] = u[3 * tet[a] + 2];
        }
        let mut eps = [0.0_f64; 6];
        for r_i in 0..6 {
            let mut s = 0.0;
            for c_i in 0..12 {
                s += bmat[r_i][c_i] * ue[c_i];
            }
            eps[r_i] = s;
        }
        let mut sig = [0.0_f64; 6];
        for r_i in 0..6 {
            let mut s = 0.0;
            for k in 0..6 {
                s += dmat[r_i][k] * eps[k];
            }
            sig[r_i] = s;
        }
        // Global 6-DOF static equilibrium: integrate internal nodal reaction forces AND moments
        // about mesh centroid r_0 at fixed supports.
        for (a, &nid) in tet.iter().enumerate() {
            if fixed_dof[3 * nid] {
                let mut fnod = [0.0_f64; 3];
                for (d, fd) in fnod.iter_mut().enumerate() {
                    let col = 3 * a + d;
                    let mut fi = 0.0;
                    for r_i in 0..6 {
                        fi += bmat[r_i][col] * sig[r_i];
                    }
                    *fd = fi * vol;
                    reaction_force_n[d] += *fd;
                }
                let arm = [
                    node_coords[nid][0] - pivot_r0[0],
                    node_coords[nid][1] - pivot_r0[1],
                    node_coords[nid][2] - pivot_r0[2],
                ];
                let dm = cross3_fem(arm, fnod);
                reaction_moment_n_mm[0] += dm[0];
                reaction_moment_n_mm[1] += dm[1];
                reaction_moment_n_mm[2] += dm[2];
            }
        }
        let vm = von_mises_from_tensor(&sig);
        elem_vm_vec.push(vm);
        if vm > max_elem_vm {
            max_elem_vm = vm;
        }
        for &nid in tet {
            for k in 0..6 {
                node_sig_sum[nid][k] += sig[k] * vol;
            }
            node_sig_w[nid] += vol;
        }
    }
    let f_app_norm =
        (config.force_n[0].powi(2) + config.force_n[1].powi(2) + config.force_n[2].powi(2))
            .sqrt()
            .max(1e-12);
    let eq_err_abs = ((reaction_force_n[0] + config.force_n[0]).powi(2)
        + (reaction_force_n[1] + config.force_n[1]).powi(2)
        + (reaction_force_n[2] + config.force_n[2]).powi(2))
    .sqrt();
    let equilibrium_error_rel = eq_err_abs / f_app_norm;
    let moment_equilibrium_error_rel = compute_moment_equilibrium_error_rel(
        &node_coords,
        &rhs,
        pivot_r0,
        l_char_mm,
        f_app_norm,
        reaction_moment_n_mm,
    );
    let node_sig: Vec<[f64; 6]> = (0..num_nodes)
        .map(|i| {
            if node_sig_w[i] > 1e-14 {
                let inv_w = 1.0 / node_sig_w[i];
                [
                    node_sig_sum[i][0] * inv_w,
                    node_sig_sum[i][1] * inv_w,
                    node_sig_sum[i][2] * inv_w,
                    node_sig_sum[i][3] * inv_w,
                    node_sig_sum[i][4] * inv_w,
                    node_sig_sum[i][5] * inv_w,
                ]
            } else {
                [0.0; 6]
            }
        })
        .collect();
    let node_vm: Vec<f64> = node_sig.iter().map(von_mises_from_tensor).collect();
    let max_node_vm = node_vm.iter().copied().fold(0.0_f64, f64::max);
    let max_vm = if max_node_vm > 1e-9 {
        max_node_vm
    } else {
        max_elem_vm
    };

    if let Some(pe) = probe_eval {
        *pe.out_vm_mpa = eval_probes_on_tet4_volume(
            pe.probes,
            &node_coords,
            &tets,
            &node_sig,
            clmax,
            pe.surface_tol_mm,
        );
    }

    let mut max_disp = 0.0_f64;
    for nid in 0..num_nodes {
        let d = (u[3 * nid].powi(2) + u[3 * nid + 1].powi(2) + u[3 * nid + 2].powi(2)).sqrt();
        if d > max_disp {
            max_disp = d;
        }
    }

    // Spatial-hash mapping of Tet4 nodes to RenderMesh vertices with exact nearest-node fallback
    let (vertex_von_mises_mpa, vertex_displacements, fallback_vertex_count) =
        map_nodes_to_render_mesh(&node_coords, &node_vm, &u, mesh, clmax);

    if fallback_vertex_count > 0 {
        warnings.push(format!(
            "{fallback_vertex_count} CAD-Vertices außerhalb der Tet4-Zellsuche zugeordnet."
        ));
    }

    if !equilibrium_error_rel.is_finite()
        || equilibrium_error_rel > 0.05
        || !moment_equilibrium_error_rel.is_finite()
        || moment_equilibrium_error_rel > 0.05
    {
        return Ok(fail_fem(
            FemStatus::NotConverged,
            "Conformal Tet4 (Gmsh)",
            e_mpa,
            nu,
            sy_mpa,
            mesh.positions.len(),
            t0,
            format!(
                "Abbruch: 6-DOF statisches Gleichgewicht (Tet4) verletzt (Kraft {:.2}%, Moment {:.2}% > 5%).",
                equilibrium_error_rel * 100.0,
                moment_equilibrium_error_rel * 100.0
            ),
            warnings,
        ));
    }
    let quality =
        crate::fem_direct::compute_tet4_quality_and_zz_error(&node_coords, &tets, &elem_vm_vec);
    warnings.extend(quality.warnings.iter().cloned());

    let min_safety_factor =
        if max_vm.is_finite() && max_vm > 0.0 && sy_mpa.is_finite() && sy_mpa > 0.0 {
            (sy_mpa / max_vm).min(999.0)
        } else {
            0.0
        };

    let solve_ms = t_solve.elapsed().as_secs_f64() * 1000.0;
    let mut res = FemResult {
        status: FemStatus::Valid,
        mesher_used: format!(
            "Conformal Tet4 (Gmsh {}, clmax={clmax:.1} mm)",
            strategy_used.label()
        ),
        num_elements: valid_tets,
        num_nodes,
        num_dofs: ndof,
        cg_iterations: iters,
        converged: true,
        numerical_solve_converged: true,
        youngs_modulus_mpa: e_mpa,
        poissons_ratio: nu,
        yield_strength_mpa: sy_mpa,
        max_displacement_mm: max_disp,
        max_von_mises_mpa: max_vm,
        min_safety_factor,
        strain_energy_mj,
        reaction_force_n,
        equilibrium_error_rel,
        reaction_moment_n_mm,
        moment_equilibrium_error_rel,
        fallback_vertex_count,
        vertex_von_mises_mpa,
        vertex_displacements,
        elapsed_ms: t0.elapsed().as_secs_f64() * 1000.0,
        meshing_ms,
        solve_ms,
        errors: Vec::new(),
        warnings,
        quality: Some(quality),
        integrity: None,
        physical_validity: FemPhysicalValidityAssessment::default(),
        overall_verdict: crate::verify::OverallEngineeringVerdict::NotVerified,
        safety_release_allowed: false,
    };
    res.finalize_physical_validity(mass_props, false, None);
    Ok(res)
}

/// Computes mesh centroid pivot `r_0` and characteristic span `L_char` for 6-DOF moment checks.
fn compute_mesh_pivot_and_lchar(node_coords: &[[f64; 3]]) -> ([f64; 3], f64) {
    if node_coords.is_empty() {
        return ([0.0; 3], 1.0);
    }
    let mut bmin = [f64::INFINITY; 3];
    let mut bmax = [f64::NEG_INFINITY; 3];
    for p in node_coords {
        for k in 0..3 {
            bmin[k] = bmin[k].min(p[k]);
            bmax[k] = bmax[k].max(p[k]);
        }
    }
    let pivot = [
        0.5 * (bmin[0] + bmax[0]),
        0.5 * (bmin[1] + bmax[1]),
        0.5 * (bmin[2] + bmax[2]),
    ];
    let diag =
        ((bmax[0] - bmin[0]).powi(2) + (bmax[1] - bmin[1]).powi(2) + (bmax[2] - bmin[2]).powi(2))
            .sqrt()
            .max(1.0);
    (pivot, diag)
}

#[inline]
fn cross3_fem(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn compute_moment_equilibrium_error_rel(
    node_coords: &[[f64; 3]],
    rhs: &[f64],
    pivot_r0: [f64; 3],
    l_char_mm: f64,
    f_app_norm: f64,
    reaction_moment_n_mm: [f64; 3],
) -> f64 {
    let mut m_ext = [0.0_f64; 3];
    for (nid, p) in node_coords.iter().enumerate() {
        let fx = rhs[3 * nid];
        let fy = rhs[3 * nid + 1];
        let fz = rhs[3 * nid + 2];
        if fx == 0.0 && fy == 0.0 && fz == 0.0 {
            continue;
        }
        let arm = [p[0] - pivot_r0[0], p[1] - pivot_r0[1], p[2] - pivot_r0[2]];
        let dm = cross3_fem(arm, [fx, fy, fz]);
        m_ext[0] += dm[0];
        m_ext[1] += dm[1];
        m_ext[2] += dm[2];
    }
    let m_ext_norm = (m_ext[0].powi(2) + m_ext[1].powi(2) + m_ext[2].powi(2)).sqrt();
    let m_err_abs = ((reaction_moment_n_mm[0] + m_ext[0]).powi(2)
        + (reaction_moment_n_mm[1] + m_ext[1]).powi(2)
        + (reaction_moment_n_mm[2] + m_ext[2]).powi(2))
    .sqrt();
    let denom = m_ext_norm.max(f_app_norm * l_char_mm).max(1e-9);
    m_err_abs / denom
}

/// Gmsh MSH2 type-11 quadratic 10-node tetrahedron mid-edge pairs `(corner_a, corner_b)` for nodes 4..10.
/// Verified directly against `gmsh -3 -order 2 -format msh2`:
/// node 4=(0,1), 5=(1,2), 6=(0,2), 7=(0,3), 8=(2,3), 9=(1,3).
const TET10_EDGE_PAIRS: [(usize, usize); 6] = [(0, 1), (1, 2), (0, 2), (0, 3), (2, 3), (1, 3)];

const TET10_CORNER_BARY: [[f64; 4]; 4] = [
    [1.0, 0.0, 0.0, 0.0],
    [0.0, 1.0, 0.0, 0.0],
    [0.0, 0.0, 1.0, 0.0],
    [0.0, 0.0, 0.0, 1.0],
];

const TET10_DL: [[f64; 3]; 4] = [
    [-1.0, -1.0, -1.0],
    [1.0, 0.0, 0.0],
    [0.0, 1.0, 0.0],
    [0.0, 0.0, 1.0],
];

/// Conservative scale-relative floating-point rounding safety constant `C` in
/// `eps_round = C * f64::EPSILON * (||DF||_max)^3`.
///
/// Rigorous worst-case error analysis over shifted coordinates `q_i = P_i - P_0`:
/// - Corner Jacobian vectors `V[a][m]` (<= 4 terms, magnitude <= 4*M): <= 24 u M
/// - 3x3 determinant `u . (v x w)`: <= 135 u M^3
/// - Convex average of 1/3/6 determinants for `b_alpha`: <= 142 u M^3 = 71 * eps_mach * M^3
/// - Up to 6 levels of exact dyadic-rational Bey 8-child subdivision (depth-3 balanced sum + exact
///   `* 0.125` exponent shift): <= 48 u M^3 = 24 * eps_mach * M^3
/// - Total rigorous bound: <= 95 * eps_mach * M^3; choosing `C = 512.0` provides > 5x safety margin.
const TET10_BERNSTEIN_ROUND_C: f64 = 512.0;

/// Maximum recursive 8-child tetrahedral Bey subdivision depth for cubic Bernstein certification.
const TET10_CERT_MAX_DEPTH: u32 = 6;

/// Maximum total child sub-tetrahedra budget per element during adaptive subdivision.
const TET10_CERT_MAX_SUBTETS: usize = 512;

/// Canonical ordering of the 20 degree-3 tetrahedral multi-indices `(i, j, k, l)` (`i+j+k+l = 3`):
/// - `0..4`: corners `(3,0,0,0)`, `(0,3,0,0)`, `(0,0,3,0)`, `(0,0,0,3)`
/// - `4..16`: 12 edge-interior coefficients matching `TET10_EDGE_PAIRS`
/// - `16..20`: 4 face centers `(1,1,1,0)`, `(1,1,0,1)`, `(1,0,1,1)`, `(0,1,1,1)`
const BERNSTEIN3_ALPHA: [[u8; 4]; 20] = [
    [3, 0, 0, 0],
    [0, 3, 0, 0],
    [0, 0, 3, 0],
    [0, 0, 0, 3],
    [2, 1, 0, 0],
    [1, 2, 0, 0],
    [0, 2, 1, 0],
    [0, 1, 2, 0],
    [2, 0, 1, 0],
    [1, 0, 2, 0],
    [2, 0, 0, 1],
    [1, 0, 0, 2],
    [0, 0, 2, 1],
    [0, 0, 1, 2],
    [0, 2, 0, 1],
    [0, 1, 0, 2],
    [1, 1, 1, 0],
    [1, 1, 0, 1],
    [1, 0, 1, 1],
    [0, 1, 1, 1],
];

const BERNSTEIN3_INV_MULT: [f64; 20] = [
    1.0,
    1.0,
    1.0,
    1.0,
    1.0 / 3.0,
    1.0 / 3.0,
    1.0 / 3.0,
    1.0 / 3.0,
    1.0 / 3.0,
    1.0 / 3.0,
    1.0 / 3.0,
    1.0 / 3.0,
    1.0 / 3.0,
    1.0 / 3.0,
    1.0 / 3.0,
    1.0 / 3.0,
    1.0 / 6.0,
    1.0 / 6.0,
    1.0 / 6.0,
    1.0 / 6.0,
];

/// Exact 8-child Bey tetrahedral red refinement: 4 corner sub-tets + 4 octahedral interior sub-tets
/// sharing diagonal `(m01, m23)`. Every child has exact determinant `+1/8`, zero gaps, zero overlaps.
/// Each vertex `(a, b)` denotes `0.5 * (v_a + v_b)` of the parent sub-tetrahedron.
const BEY_CHILDREN_PAIRS: [[(usize, usize); 4]; 8] = [
    [(0, 0), (0, 1), (0, 2), (0, 3)],
    [(0, 1), (1, 1), (1, 2), (1, 3)],
    [(0, 2), (1, 2), (2, 2), (2, 3)],
    [(0, 3), (1, 3), (2, 3), (3, 3)],
    [(0, 1), (2, 3), (1, 2), (0, 2)],
    [(0, 1), (2, 3), (1, 3), (1, 2)],
    [(0, 1), (2, 3), (0, 3), (1, 3)],
    [(0, 1), (2, 3), (0, 2), (0, 3)],
];

const fn bernstein3_alpha_index(a: [u8; 4]) -> u8 {
    let mut idx = 0usize;
    while idx < 20 {
        let cand = BERNSTEIN3_ALPHA[idx];
        if cand[0] == a[0] && cand[1] == a[1] && cand[2] == a[2] && cand[3] == a[3] {
            return idx as u8;
        }
        idx += 1;
    }
    0
}

const fn build_triple_to_alpha() -> [[[u8; 4]; 4]; 4] {
    let mut tbl = [[[0u8; 4]; 4]; 4];
    let mut m0 = 0usize;
    while m0 < 4 {
        let mut m1 = 0usize;
        while m1 < 4 {
            let mut m2 = 0usize;
            while m2 < 4 {
                let mut cnt = [0u8; 4];
                cnt[m0] += 1;
                cnt[m1] += 1;
                cnt[m2] += 1;
                tbl[m0][m1][m2] = bernstein3_alpha_index(cnt);
                m2 += 1;
            }
            m1 += 1;
        }
        m0 += 1;
    }
    tbl
}

const fn build_bey_subdiv_idx() -> [[[u8; 8]; 20]; 8] {
    let mut tbl = [[[0u8; 8]; 20]; 8];
    let mut c = 0usize;
    while c < 8 {
        let pairs = BEY_CHILDREN_PAIRS[c];
        let mut r = 0usize;
        while r < 20 {
            let alpha = BERNSTEIN3_ALPHA[r];
            let mut args = [(0usize, 0usize); 3];
            let mut pos = 0usize;
            let mut q = 0usize;
            while q < 4 {
                let mut rep = 0u8;
                while rep < alpha[q] {
                    args[pos] = pairs[q];
                    pos += 1;
                    rep += 1;
                }
                q += 1;
            }
            let mut bits = 0usize;
            while bits < 8 {
                let i0 = if (bits & 1) == 0 {
                    args[0].0
                } else {
                    args[0].1
                };
                let i1 = if (bits & 2) == 0 {
                    args[1].0
                } else {
                    args[1].1
                };
                let i2 = if (bits & 4) == 0 {
                    args[2].0
                } else {
                    args[2].1
                };
                let mut cnt = [0u8; 4];
                cnt[i0] += 1;
                cnt[i1] += 1;
                cnt[i2] += 1;
                tbl[c][r][bits] = bernstein3_alpha_index(cnt);
                bits += 1;
            }
            r += 1;
        }
        c += 1;
    }
    tbl
}

const TRIPLE_TO_ALPHA: [[[u8; 4]; 4]; 4] = build_triple_to_alpha();
const BEY_SUBDIV_IDX: [[[u8; 8]; 20]; 8] = build_bey_subdiv_idx();

/// Certified whole-element positivity status of the exact cubic polynomial `det(DF(r,s,t))`
/// over the closed reference tetrahedron `T_hat = {r,s,t >= 0, r+s+t <= 1}`.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub enum Tet10JacobianCert {
    /// Mathematically proven `det(DF(r,s,t)) >= min_bernstein_lb > eps_round > 0` at EVERY point
    /// `(r,s,t) in T_hat` (either via exact/perturbation-bounded affine path or full cubic
    /// Bernstein positivity across a complete Bey partition of `T_hat`).
    CertifiedPositive {
        min_bernstein_lb: f64,
        subdivisions: u32,
    },
    /// Concrete witness point `witness_rst = [r, s, t] in T_hat` where direct shifted Jacobian
    /// evaluation yields `det < -eps_round` (or exact degenerate zero `det == 0.0`).
    CertifiedInverted {
        witness_rst: [f64; 3],
        det_at_witness: f64,
        subdivisions: u32,
    },
    /// Bounded adaptive 8-child Bey subdivision could not prove `det > +eps_round` everywhere nor
    /// exhibit a witness `< -eps_round` (e.g. near-singular element with `0 < det_min <= eps_round`
    /// or unresolved high curvature within depth/sub-tet budget). MUST FAIL CLOSED everywhere!
    Inconclusive {
        min_bernstein_lb: f64,
        min_sample_det: f64,
        subdivisions: u32,
    },
}

impl Tet10JacobianCert {
    #[inline]
    pub const fn is_certified_positive(&self) -> bool {
        matches!(self, Self::CertifiedPositive { .. })
    }

    #[inline]
    pub const fn is_inverted(&self) -> bool {
        matches!(self, Self::CertifiedInverted { .. })
    }

    #[inline]
    pub const fn is_inconclusive(&self) -> bool {
        matches!(self, Self::Inconclusive { .. })
    }

    #[inline]
    pub const fn subdivisions(&self) -> u32 {
        match *self {
            Self::CertifiedPositive { subdivisions, .. }
            | Self::CertifiedInverted { subdivisions, .. }
            | Self::Inconclusive { subdivisions, .. } => subdivisions,
        }
    }
}

/// Whole-element cubic Bernstein Jacobian certification summary over a Tet10 volume mesh.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Tet10MeshCertificationSummary {
    pub total_elements: usize,
    pub certified_positive_elements: usize,
    pub certified_inverted_elements: usize,
    pub inconclusive_elements: usize,
    pub fast_affine_elements: usize,
    pub subdivided_elements: usize,
    pub max_subdivisions: u32,
    pub min_bernstein_lb: f64,
    pub min_sample_det: f64,
}

impl Tet10MeshCertificationSummary {
    /// Returns `true` ONLY when the mesh is non-empty, every single element is strictly
    /// `CertifiedPositive` (`certified_inverted_elements == 0` AND `inconclusive_elements == 0`),
    /// and the global certified lower bound `min_bernstein_lb` is finite and strictly positive.
    #[inline]
    pub fn all_certified_positive(&self) -> bool {
        self.total_elements > 0
            && self.certified_positive_elements == self.total_elements
            && self.certified_inverted_elements == 0
            && self.inconclusive_elements == 0
            && self.min_bernstein_lb.is_finite()
            && self.min_bernstein_lb > 0.0
    }
}

#[inline]
fn det3_fem(u: [f64; 3], v: [f64; 3], w: [f64; 3]) -> f64 {
    u[0] * (v[1] * w[2] - v[2] * w[1]) - u[1] * (v[0] * w[2] - v[2] * w[0])
        + u[2] * (v[0] * w[1] - v[1] * w[0])
}

#[inline]
fn norm3_fem(u: [f64; 3]) -> f64 {
    (u[0] * u[0] + u[1] * u[1] + u[2] * u[2]).sqrt()
}

#[inline]
fn tet10_jacobian_det_shifted(q: &[[f64; 3]; 10], rst: [f64; 3]) -> f64 {
    let l = [1.0 - rst[0] - rst[1] - rst[2], rst[0], rst[1], rst[2]];
    let mut jac = [[0.0_f64; 3]; 3];
    for i in 1..4 {
        let f = 4.0 * l[i] - 1.0;
        for a in 0..3 {
            let d_ia = f * TET10_DL[i][a];
            jac[a][0] += d_ia * q[i][0];
            jac[a][1] += d_ia * q[i][1];
            jac[a][2] += d_ia * q[i][2];
        }
    }
    for (e_idx, &(ea, eb)) in TET10_EDGE_PAIRS.iter().enumerate() {
        let k = 4 + e_idx;
        for a in 0..3 {
            let d_ka = 4.0 * (l[eb] * TET10_DL[ea][a] + l[ea] * TET10_DL[eb][a]);
            jac[a][0] += d_ka * q[k][0];
            jac[a][1] += d_ka * q[k][1];
            jac[a][2] += d_ka * q[k][2];
        }
    }
    det3_fem(jac[0], jac[1], jac[2])
}

#[inline]
fn subdivide_bey_child(b: &[f64; 20], child_idx: usize) -> [f64; 20] {
    let rows = &BEY_SUBDIV_IDX[child_idx];
    let mut out = [0.0_f64; 20];
    for r in 0..20 {
        let idx = &rows[r];
        let s0 =
            (b[idx[0] as usize] + b[idx[1] as usize]) + (b[idx[2] as usize] + b[idx[3] as usize]);
        let s1 =
            (b[idx[4] as usize] + b[idx[5] as usize]) + (b[idx[6] as usize] + b[idx[7] as usize]);
        out[r] = 0.125 * (s0 + s1);
    }
    out
}

#[inline]
fn rst_is_strictly_interior(rst: [f64; 3]) -> bool {
    let l0 = 1.0 - rst[0] - rst[1] - rst[2];
    l0 > 1e-12 && rst[0] > 1e-12 && rst[1] > 1e-12 && rst[2] > 1e-12
}

/// Computes the exact 20 degree-3 tetrahedral Bernstein-Bézier coefficients of `det(DF(r,s,t))`
/// over the reference tetrahedron `T_hat` (in canonical `BERNSTEIN3_ALPHA` order) together with
/// the conservative scale-relative floating-point rounding bound `eps_round = C * eps_mach * M^3`.
///
/// Uses translation-invariant shifted coordinates `q_i = pts[i] - pts[0]` and exact multilinear
/// expansion of the 3 affine Jacobian rows `v_a(L) = sum_m L_m V[a][m]` (zero matrix inversion).
pub fn tet10_cubic_bernstein_coeffs(pts: &[[f64; 3]; 10]) -> ([f64; 20], f64) {
    let p0 = pts[0];
    let mut q = [[0.0_f64; 3]; 10];
    let mut max_q_norm = 0.0_f64;
    for i in 1..10 {
        q[i] = [pts[i][0] - p0[0], pts[i][1] - p0[1], pts[i][2] - p0[2]];
        let n = norm3_fem(q[i]);
        if n > max_q_norm {
            max_q_norm = n;
        }
    }
    tet10_cubic_bernstein_coeffs_shifted(&q, max_q_norm)
}

fn tet10_cubic_bernstein_coeffs_shifted(q: &[[f64; 3]; 10], max_q_norm: f64) -> ([f64; 20], f64) {
    // V[a][m] = dF/d(xi_a) evaluated at corner m (L = e_m), using shifted coordinates q[0] = 0
    let mut v = [[[0.0_f64; 3]; 4]; 3];
    for (m, &l) in TET10_CORNER_BARY.iter().enumerate() {
        for i in 1..4 {
            let f = 4.0 * l[i] - 1.0;
            for a in 0..3 {
                let d_ia = f * TET10_DL[i][a];
                v[a][m][0] += d_ia * q[i][0];
                v[a][m][1] += d_ia * q[i][1];
                v[a][m][2] += d_ia * q[i][2];
            }
        }
        for (e_idx, &(ea, eb)) in TET10_EDGE_PAIRS.iter().enumerate() {
            let k = 4 + e_idx;
            for a in 0..3 {
                let d_ka = 4.0 * (l[eb] * TET10_DL[ea][a] + l[ea] * TET10_DL[eb][a]);
                v[a][m][0] += d_ka * q[k][0];
                v[a][m][1] += d_ka * q[k][1];
                v[a][m][2] += d_ka * q[k][2];
            }
        }
    }

    let mut m_max = max_q_norm;
    for row in &v {
        for vec_m in row {
            let n = norm3_fem(*vec_m);
            if n > m_max {
                m_max = n;
            }
        }
    }
    let eps_round = TET10_BERNSTEIN_ROUND_C * f64::EPSILON * m_max * m_max * m_max;

    // Precompute the 16 cross products V[1][m1] x V[2][m2]
    let mut cross12 = [[[0.0_f64; 3]; 4]; 4];
    for m1 in 0..4 {
        for m2 in 0..4 {
            cross12[m1][m2] = cross3_fem(v[1][m1], v[2][m2]);
        }
    }

    let mut sums = [0.0_f64; 20];
    for m0 in 0..4 {
        let v0 = v[0][m0];
        for m1 in 0..4 {
            for m2 in 0..4 {
                let c12 = cross12[m1][m2];
                let det = v0[0] * c12[0] + v0[1] * c12[1] + v0[2] * c12[2];
                let idx = TRIPLE_TO_ALPHA[m0][m1][m2] as usize;
                sums[idx] += det;
            }
        }
    }
    let mut b = [0.0_f64; 20];
    for k in 0..20 {
        b[k] = sums[k] * BERNSTEIN3_INV_MULT[k];
    }
    (b, eps_round)
}

/// Evaluates a degree-3 tetrahedral Bernstein polynomial `b` at barycentric coordinates `l`.
#[cfg(test)]
fn eval_cubic_bernstein(b: &[f64; 20], l: [f64; 4]) -> f64 {
    let mut total = 0.0_f64;
    for (idx, &a) in BERNSTEIN3_ALPHA.iter().enumerate() {
        let mult = 1.0 / BERNSTEIN3_INV_MULT[idx];
        let term = b[idx]
            * mult
            * l[0].powi(i32::from(a[0]))
            * l[1].powi(i32::from(a[1]))
            * l[2].powi(i32::from(a[2]))
            * l[3].powi(i32::from(a[3]));
        total += term;
    }
    total
}

/// Certifies whole-element positivity of `det(DF(r,s,t))` over the entire closed reference
/// tetrahedron `T_hat` using:
/// 1. Exact/perturbation-bounded fast affine path when all 6 mid-edge nodes lie within
///    `1e-12 * max_edge_len` of exact corner midpoints,
/// 2. Exact 20 degree-3 tetrahedral Bernstein-Bézier coefficients with conservative rounding bound
///    `eps_round = 512 * eps_mach * (||DF||_max)^3`, and
/// 3. Best-first adaptive 8-child Bey tetrahedral Bézier subdivision (depth <= 6, sub-tets <= 512).
///
/// Returns `(cert, used_fast_affine, min_sample_det)`.
fn certify_tet10_jacobian_detailed(pts: &[[f64; 3]; 10]) -> (Tet10JacobianCert, bool, f64) {
    for p in pts {
        if !p[0].is_finite() || !p[1].is_finite() || !p[2].is_finite() {
            return (
                Tet10JacobianCert::Inconclusive {
                    min_bernstein_lb: f64::NAN,
                    min_sample_det: f64::NAN,
                    subdivisions: 0,
                },
                false,
                f64::NAN,
            );
        }
    }

    let p0 = pts[0];
    let mut q = [[0.0_f64; 3]; 10];
    let mut max_q_norm = 0.0_f64;
    for i in 1..10 {
        q[i] = [pts[i][0] - p0[0], pts[i][1] - p0[1], pts[i][2] - p0[2]];
        let n = norm3_fem(q[i]);
        if !n.is_finite() {
            return (
                Tet10JacobianCert::Inconclusive {
                    min_bernstein_lb: f64::NAN,
                    min_sample_det: f64::NAN,
                    subdivisions: 0,
                },
                false,
                f64::NAN,
            );
        }
        if n > max_q_norm {
            max_q_norm = n;
        }
    }

    // 1. Fast affine / near-affine path (zero Bernstein overhead on straight-sided elements)
    let e01 = q[1];
    let e02 = q[2];
    let e03 = q[3];
    let det_lin = det3_fem(e01, e02, e03);
    let m_lin = norm3_fem(e01)
        .max(norm3_fem(e02))
        .max(norm3_fem(e03))
        .max(max_q_norm);

    let mut max_edge_len = 0.0_f64;
    let mut max_mid_dev = 0.0_f64;
    for (e_idx, &(ea, eb)) in TET10_EDGE_PAIRS.iter().enumerate() {
        let edge_vec = [
            q[eb][0] - q[ea][0],
            q[eb][1] - q[ea][1],
            q[eb][2] - q[ea][2],
        ];
        let elen = norm3_fem(edge_vec);
        if elen > max_edge_len {
            max_edge_len = elen;
        }
        let mid = [
            0.5 * (q[ea][0] + q[eb][0]),
            0.5 * (q[ea][1] + q[eb][1]),
            0.5 * (q[ea][2] + q[eb][2]),
        ];
        let dev = norm3_fem([
            q[4 + e_idx][0] - mid[0],
            q[4 + e_idx][1] - mid[1],
            q[4 + e_idx][2] - mid[2],
        ]);
        if dev > max_mid_dev {
            max_mid_dev = dev;
        }
    }

    if max_mid_dev == 0.0 {
        let eps_round = TET10_BERNSTEIN_ROUND_C * f64::EPSILON * m_lin * m_lin * m_lin;
        if !det_lin.is_finite() || !eps_round.is_finite() {
            return (
                Tet10JacobianCert::Inconclusive {
                    min_bernstein_lb: f64::NAN,
                    min_sample_det: f64::NAN,
                    subdivisions: 0,
                },
                true,
                f64::NAN,
            );
        }
        if det_lin > eps_round {
            return (
                Tet10JacobianCert::CertifiedPositive {
                    min_bernstein_lb: det_lin,
                    subdivisions: 0,
                },
                true,
                det_lin,
            );
        }
        if det_lin < -eps_round || det_lin == 0.0 {
            return (
                Tet10JacobianCert::CertifiedInverted {
                    witness_rst: [0.25, 0.25, 0.25],
                    det_at_witness: det_lin,
                    subdivisions: 0,
                },
                true,
                det_lin,
            );
        }
        return (
            Tet10JacobianCert::Inconclusive {
                min_bernstein_lb: det_lin,
                min_sample_det: det_lin,
                subdivisions: 0,
            },
            true,
            det_lin,
        );
    } else if max_edge_len > 0.0 && max_mid_dev <= 1e-12 * max_edge_len {
        // Provable Hadamard perturbation bound: ||Delta v_d(L)||_2 <= 8 * max_mid_dev
        // => |det(DF(L)) - det_lin| <= (m_lin + eta)^3 - m_lin^3.
        let eta = 8.0 * max_mid_dev;
        let m_bound = m_lin + eta;
        let delta_det_max = (m_bound * m_bound * m_bound) - (m_lin * m_lin * m_lin);
        let eps_round = TET10_BERNSTEIN_ROUND_C * f64::EPSILON * m_bound * m_bound * m_bound;
        let lb = det_lin - delta_det_max;
        if lb.is_finite() && eps_round.is_finite() && lb > eps_round {
            return (
                Tet10JacobianCert::CertifiedPositive {
                    min_bernstein_lb: lb,
                    subdivisions: 0,
                },
                true,
                det_lin,
            );
        }
    }

    // 2. Curved path: exact 20 degree-3 Bernstein coefficients
    let (b0, eps_round) = tet10_cubic_bernstein_coeffs_shifted(&q, max_q_norm);
    if !eps_round.is_finite() || b0.iter().any(|v| !v.is_finite()) {
        return (
            Tet10JacobianCert::Inconclusive {
                min_bernstein_lb: f64::NAN,
                min_sample_det: f64::NAN,
                subdivisions: 0,
            },
            false,
            f64::NAN,
        );
    }
    if max_q_norm == 0.0 {
        return (
            Tet10JacobianCert::CertifiedInverted {
                witness_rst: [0.25, 0.25, 0.25],
                det_at_witness: 0.0,
                subdivisions: 0,
            },
            false,
            0.0,
        );
    }

    let min_b0 = b0.iter().copied().fold(f64::INFINITY, f64::min);
    let mut min_sample_det = b0[0].min(b0[1]).min(b0[2]).min(b0[3]);
    if min_b0 > eps_round {
        return (
            Tet10JacobianCert::CertifiedPositive {
                min_bernstein_lb: min_b0,
                subdivisions: 0,
            },
            false,
            min_sample_det,
        );
    }

    let update_witness =
        |pt: [f64; 3], d: f64, min_s: &mut f64, best_w: &mut Option<([f64; 3], f64)>| {
            if d < *min_s {
                *min_s = d;
            }
            if d < -eps_round || d == 0.0 {
                match *best_w {
                    None => *best_w = Some((pt, d)),
                    Some((bpt, bd)) => {
                        let strictly_deeper = d < bd - 1e-14;
                        let tie_prefer_interior = (d - bd).abs() <= 1e-14
                            && rst_is_strictly_interior(pt)
                            && !rst_is_strictly_interior(bpt);
                        if strictly_deeper || tie_prefer_interior {
                            *best_w = Some((pt, d));
                        }
                    }
                }
            }
        };

    let sample_subtet =
        |verts: &[[f64; 3]; 4], min_s: &mut f64, best_w: &mut Option<([f64; 3], f64)>| {
            let mut found_here = false;
            let check_pt = |pt: [f64; 3],
                            min_s: &mut f64,
                            best_w: &mut Option<([f64; 3], f64)>,
                            found: &mut bool| {
                let d = tet10_jacobian_det_shifted(&q, pt);
                if d < -eps_round || d == 0.0 {
                    *found = true;
                }
                update_witness(pt, d, min_s, best_w);
            };
            // 4 corners
            for &v in verts {
                check_pt(v, min_s, best_w, &mut found_here);
            }
            // 4 face centroids
            for skip in 0..4 {
                let mut fc = [0.0_f64; 3];
                for (idx, v) in verts.iter().enumerate() {
                    if idx != skip {
                        fc[0] += v[0];
                        fc[1] += v[1];
                        fc[2] += v[2];
                    }
                }
                fc[0] /= 3.0;
                fc[1] /= 3.0;
                fc[2] /= 3.0;
                check_pt(fc, min_s, best_w, &mut found_here);
            }
            // 1 volume centroid
            let vc = [
                0.25 * (verts[0][0] + verts[1][0] + verts[2][0] + verts[3][0]),
                0.25 * (verts[0][1] + verts[1][1] + verts[2][1] + verts[3][1]),
                0.25 * (verts[0][2] + verts[1][2] + verts[2][2] + verts[3][2]),
            ];
            check_pt(vc, min_s, best_w, &mut found_here);

            // Once this sub-tet is already proven inverted/degenerate, also probe its 6 edge midpoints
            // and 4 interior mid-corner centroids `(3*v_k + sum_{j!=k} v_j)/6` to report the deepest
            // strictly interior witness point.
            if found_here {
                for &(ea, eb) in &TET10_EDGE_PAIRS {
                    let em = [
                        0.5 * (verts[ea][0] + verts[eb][0]),
                        0.5 * (verts[ea][1] + verts[eb][1]),
                        0.5 * (verts[ea][2] + verts[eb][2]),
                    ];
                    check_pt(em, min_s, best_w, &mut found_here);
                }
                let sum_v = [
                    verts[0][0] + verts[1][0] + verts[2][0] + verts[3][0],
                    verts[0][1] + verts[1][1] + verts[2][1] + verts[3][1],
                    verts[0][2] + verts[1][2] + verts[2][2] + verts[3][2],
                ];
                for v in verts {
                    let ic = [
                        (sum_v[0] + 2.0 * v[0]) / 6.0,
                        (sum_v[1] + 2.0 * v[1]) / 6.0,
                        (sum_v[2] + 2.0 * v[2]) / 6.0,
                    ];
                    check_pt(ic, min_s, best_w, &mut found_here);
                }
            }
        };

    let root_verts: [[f64; 3]; 4] = [
        [0.0, 0.0, 0.0],
        [1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
        [0.0, 0.0, 1.0],
    ];
    let mut best_witness: Option<([f64; 3], f64)> = None;
    sample_subtet(&root_verts, &mut min_sample_det, &mut best_witness);
    if let Some((witness_rst, det_at_witness)) = best_witness {
        return (
            Tet10JacobianCert::CertifiedInverted {
                witness_rst,
                det_at_witness,
                subdivisions: 0,
            },
            false,
            min_sample_det,
        );
    }

    // 3. Best-first adaptive 8-child Bey tetrahedral Bézier subdivision
    struct ActiveSubTet {
        b: [f64; 20],
        verts_rst: [[f64; 3]; 4],
        min_b: f64,
        depth: u32,
    }
    let mut active: Vec<ActiveSubTet> = Vec::with_capacity(64);
    active.push(ActiveSubTet {
        b: b0,
        verts_rst: root_verts,
        min_b: min_b0,
        depth: 0,
    });
    let mut certified_leaf_min_lb = f64::INFINITY;
    let mut subdivisions = 0u32;
    let mut subtets_generated = 1usize;

    while !active.is_empty() {
        let mut worst_idx = 0usize;
        for i in 1..active.len() {
            if active[i].min_b < active[worst_idx].min_b {
                worst_idx = i;
            }
        }
        let node = active.swap_remove(worst_idx);
        if node.depth >= TET10_CERT_MAX_DEPTH || subtets_generated + 8 > TET10_CERT_MAX_SUBTETS {
            let mut worst_lb = certified_leaf_min_lb.min(node.min_b);
            for rem in &active {
                worst_lb = worst_lb.min(rem.min_b);
            }
            return (
                Tet10JacobianCert::Inconclusive {
                    min_bernstein_lb: worst_lb,
                    min_sample_det,
                    subdivisions,
                },
                false,
                min_sample_det,
            );
        }

        subdivisions += 1;
        subtets_generated += 8;
        let mut split_witness: Option<([f64; 3], f64)> = None;

        for (c_idx, pairs) in BEY_CHILDREN_PAIRS.iter().enumerate() {
            let b_child = subdivide_bey_child(&node.b, c_idx);
            let min_bc = b_child.iter().copied().fold(f64::INFINITY, f64::min);
            if min_bc > eps_round {
                certified_leaf_min_lb = certified_leaf_min_lb.min(min_bc);
                continue;
            }
            let mut verts_child = [[0.0_f64; 3]; 4];
            for (q_idx, &(pa, pb)) in pairs.iter().enumerate() {
                verts_child[q_idx] = [
                    0.5 * (node.verts_rst[pa][0] + node.verts_rst[pb][0]),
                    0.5 * (node.verts_rst[pa][1] + node.verts_rst[pb][1]),
                    0.5 * (node.verts_rst[pa][2] + node.verts_rst[pb][2]),
                ];
            }
            sample_subtet(&verts_child, &mut min_sample_det, &mut split_witness);
            active.push(ActiveSubTet {
                b: b_child,
                verts_rst: verts_child,
                min_b: min_bc,
                depth: node.depth + 1,
            });
        }

        if let Some((witness_rst, det_at_witness)) = split_witness {
            return (
                Tet10JacobianCert::CertifiedInverted {
                    witness_rst,
                    det_at_witness,
                    subdivisions,
                },
                false,
                min_sample_det,
            );
        }
    }

    (
        Tet10JacobianCert::CertifiedPositive {
            min_bernstein_lb: certified_leaf_min_lb,
            subdivisions,
        },
        false,
        min_sample_det,
    )
}

/// Public whole-element cubic Bernstein + adaptive 8-child Bey subdivision Jacobian positivity
/// certifier for a single quadratic 10-node tetrahedron (`Gmsh MSH2 type-11` node ordering).
pub fn certify_tet10_jacobian(pts: &[[f64; 3]; 10]) -> Tet10JacobianCert {
    certify_tet10_jacobian_detailed(pts).0
}

/// Certifies every element of a Tet10 volume mesh using exact cubic Bernstein polynomial bounds
/// and adaptive 8-child Bey tetrahedral subdivision.
pub fn certify_tet10_mesh(
    node_coords: &[[f64; 3]],
    tets: &[[usize; 10]],
) -> Tet10MeshCertificationSummary {
    let mut certified_positive = 0usize;
    let mut certified_inverted = 0usize;
    let mut inconclusive = 0usize;
    let mut fast_affine = 0usize;
    let mut subdivided = 0usize;
    let mut max_subdivisions = 0u32;
    let mut min_bernstein_lb = f64::INFINITY;
    let mut min_sample_det = f64::INFINITY;

    for tet in tets {
        if tet.iter().any(|&nid| nid >= node_coords.len()) {
            inconclusive += 1;
            min_bernstein_lb = min_bernstein_lb.min(f64::NAN);
            min_sample_det = min_sample_det.min(f64::NAN);
            continue;
        }
        let mut pts = [[0.0_f64; 3]; 10];
        for a in 0..10 {
            pts[a] = node_coords[tet[a]];
        }
        let (cert, used_fast, elem_min_sample) = certify_tet10_jacobian_detailed(&pts);
        if used_fast {
            fast_affine += 1;
        }
        let subs = cert.subdivisions();
        if subs > 0 {
            subdivided += 1;
            if subs > max_subdivisions {
                max_subdivisions = subs;
            }
        }
        min_sample_det = min_sample_det.min(elem_min_sample);
        match cert {
            Tet10JacobianCert::CertifiedPositive {
                min_bernstein_lb: lb,
                ..
            } => {
                certified_positive += 1;
                min_bernstein_lb = min_bernstein_lb.min(lb);
            }
            Tet10JacobianCert::CertifiedInverted { det_at_witness, .. } => {
                certified_inverted += 1;
                min_bernstein_lb = min_bernstein_lb.min(det_at_witness);
            }
            Tet10JacobianCert::Inconclusive {
                min_bernstein_lb: lb,
                ..
            } => {
                inconclusive += 1;
                min_bernstein_lb = min_bernstein_lb.min(lb);
            }
        }
    }

    Tet10MeshCertificationSummary {
        total_elements: tets.len(),
        certified_positive_elements: certified_positive,
        certified_inverted_elements: certified_inverted,
        inconclusive_elements: inconclusive,
        fast_affine_elements: fast_affine,
        subdivided_elements: subdivided,
        max_subdivisions,
        min_bernstein_lb: if tets.is_empty() {
            0.0
        } else {
            min_bernstein_lb
        },
        min_sample_det: if tets.is_empty() { 0.0 } else { min_sample_det },
    }
}

/// Evaluates the quadratic Tet10 Jacobian determinant `det(J(L))` and Frobenius volume scale
/// `(||J(L)||_F / sqrt(3))^3` at barycentric coordinates `l = [L0, L1, L2, L3]`.
#[inline]
fn tet10_jacobian_det_and_scale(pts: &[[f64; 3]; 10], l: [f64; 4]) -> (f64, f64) {
    let p0 = pts[0];
    let mut jac = [[0.0_f64; 3]; 3];
    for i in 1..4 {
        let f = 4.0 * l[i] - 1.0;
        let qi = [pts[i][0] - p0[0], pts[i][1] - p0[1], pts[i][2] - p0[2]];
        for a in 0..3 {
            let d_ia = f * TET10_DL[i][a];
            jac[a][0] += d_ia * qi[0];
            jac[a][1] += d_ia * qi[1];
            jac[a][2] += d_ia * qi[2];
        }
    }
    for (e_idx, &(ea, eb)) in TET10_EDGE_PAIRS.iter().enumerate() {
        let k = 4 + e_idx;
        let qk = [pts[k][0] - p0[0], pts[k][1] - p0[1], pts[k][2] - p0[2]];
        for a in 0..3 {
            let d_ka = 4.0 * (l[eb] * TET10_DL[ea][a] + l[ea] * TET10_DL[eb][a]);
            jac[a][0] += d_ka * qk[0];
            jac[a][1] += d_ka * qk[1];
            jac[a][2] += d_ka * qk[2];
        }
    }
    let det = det3_fem(jac[0], jac[1], jac[2]);
    let j_frob = (jac[0][0] * jac[0][0]
        + jac[0][1] * jac[0][1]
        + jac[0][2] * jac[0][2]
        + jac[1][0] * jac[1][0]
        + jac[1][1] * jac[1][1]
        + jac[1][2] * jac[1][2]
        + jac[2][0] * jac[2][0]
        + jac[2][1] * jac[2][1]
        + jac[2][2] * jac[2][2])
        .sqrt();
    let j_scale = (j_frob / 3.0_f64.sqrt()).powi(3);
    (det, j_scale)
}

/// Summary of strict per-element linear + quadratic (4 Gauss points AND 4 corners) + certified
/// whole-element cubic Bernstein positivity audit over a 3D Tet10 mesh.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Tet10JacobianAuditSummary {
    pub total_elements: usize,
    pub inverted_linear_elements: usize,
    pub inverted_gauss_elements: usize,
    pub inverted_corner_elements: usize,
    pub certified_positive_elements: usize,
    pub certified_inverted_elements: usize,
    pub inconclusive_elements: usize,
    pub fast_affine_elements: usize,
    pub subdivided_elements: usize,
    pub max_subdivisions: u32,
    pub total_invalid_elements: usize,
    pub min_linear_scaled_jacobian: f64,
    pub min_quadratic_scaled_jacobian: f64,
    pub min_bernstein_lb: f64,
    pub min_sample_det: f64,
    pub volume_mm3: f64,
}

impl Tet10JacobianAuditSummary {
    pub fn certification_summary(&self) -> Tet10MeshCertificationSummary {
        Tet10MeshCertificationSummary {
            total_elements: self.total_elements,
            certified_positive_elements: self.certified_positive_elements,
            certified_inverted_elements: self.certified_inverted_elements,
            inconclusive_elements: self.inconclusive_elements,
            fast_affine_elements: self.fast_affine_elements,
            subdivided_elements: self.subdivided_elements,
            max_subdivisions: self.max_subdivisions,
            min_bernstein_lb: self.min_bernstein_lb,
            min_sample_det: self.min_sample_det,
        }
    }
}

#[derive(Debug, Clone, Copy)]
struct Tet10ElemAudit {
    linear_ok: bool,
    gauss_ok: bool,
    corner_ok: bool,
    cert: Tet10JacobianCert,
    used_fast_affine: bool,
    lin_sj: f64,
    min_quad_sj: f64,
    min_sample_det: f64,
    elem_vol: f64,
}

impl Tet10ElemAudit {
    #[inline]
    fn is_valid(self) -> bool {
        self.linear_ok && self.gauss_ok && self.corner_ok && self.cert.is_certified_positive()
    }
}

fn audit_single_tet10(pts: &[[f64; 3]; 10]) -> Tet10ElemAudit {
    let sqrt5 = 5.0_f64.sqrt();
    let alpha = (5.0 + 3.0 * sqrt5) / 20.0;
    let beta = (5.0 - sqrt5) / 20.0;
    let gp_l: [[f64; 4]; 4] = [
        [alpha, beta, beta, beta],
        [beta, alpha, beta, beta],
        [beta, beta, alpha, beta],
        [beta, beta, beta, alpha],
    ];

    let (lin_sj, _ar, _dih, lin_inv) =
        crate::fem_direct::tet4_element_quality([pts[0], pts[1], pts[2], pts[3]]);
    let e01 = [
        pts[1][0] - pts[0][0],
        pts[1][1] - pts[0][1],
        pts[1][2] - pts[0][2],
    ];
    let e02 = [
        pts[2][0] - pts[0][0],
        pts[2][1] - pts[0][1],
        pts[2][2] - pts[0][2],
    ];
    let e03 = [
        pts[3][0] - pts[0][0],
        pts[3][1] - pts[0][1],
        pts[3][2] - pts[0][2],
    ];
    let det_lin = det3_fem(e01, e02, e03);
    let linear_ok =
        !lin_inv && lin_sj.is_finite() && lin_sj > 0.0 && det_lin.is_finite() && det_lin > 0.0;
    let ref_sign = if det_lin.is_finite() && det_lin != 0.0 {
        det_lin.signum()
    } else {
        1.0
    };

    let (cert, used_fast_affine, mut min_sample_det) = certify_tet10_jacobian_detailed(pts);

    let mut gauss_ok = true;
    let mut corner_ok = true;
    let mut first_gp_sign = 0.0_f64;
    let mut min_quad_sj = 1.0_f64;
    let mut elem_vol = 0.0_f64;

    for (g_idx, &l) in gp_l.iter().enumerate() {
        let (det, j_scale) = tet10_jacobian_det_and_scale(pts, l);
        if det.is_finite() {
            min_sample_det = min_sample_det.min(det);
        }
        let det_floor = (1e-11 * j_scale).max(1e-300);
        if !det.is_finite() || !j_scale.is_finite() || j_scale <= 0.0 || det.abs() <= det_floor {
            gauss_ok = false;
            min_quad_sj = min_quad_sj.min(-1.0);
        } else {
            let signed_q = (det * ref_sign) / j_scale;
            min_quad_sj = min_quad_sj.min(signed_q);
            elem_vol += det.abs() / 24.0;
            if g_idx == 0 {
                first_gp_sign = det.signum();
            } else if det * first_gp_sign <= 0.0 {
                gauss_ok = false;
            }
            if linear_ok && det * ref_sign <= 0.0 {
                gauss_ok = false;
            }
        }
    }

    let expected_sign = if first_gp_sign != 0.0 {
        first_gp_sign
    } else {
        ref_sign
    };
    for &l in &TET10_CORNER_BARY {
        let (det, j_scale) = tet10_jacobian_det_and_scale(pts, l);
        if det.is_finite() {
            min_sample_det = min_sample_det.min(det);
        }
        let det_floor = (1e-11 * j_scale).max(1e-300);
        if !det.is_finite() || !j_scale.is_finite() || j_scale <= 0.0 || det.abs() <= det_floor {
            corner_ok = false;
            min_quad_sj = min_quad_sj.min(-1.0);
        } else {
            let signed_q = (det * ref_sign) / j_scale;
            min_quad_sj = min_quad_sj.min(signed_q);
            if det * expected_sign <= 0.0 || (linear_ok && det * ref_sign <= 0.0) {
                corner_ok = false;
            }
        }
    }

    if !cert.is_certified_positive() {
        min_quad_sj = min_quad_sj.min(-1.0);
    }

    Tet10ElemAudit {
        linear_ok,
        gauss_ok,
        corner_ok,
        cert,
        used_fast_affine,
        lin_sj,
        min_quad_sj,
        min_sample_det,
        elem_vol,
    }
}

fn audit_tet10_mesh(
    node_coords: &[[f64; 3]],
    tets: &[[usize; 10]],
) -> (Tet10JacobianAuditSummary, Vec<usize>) {
    let mut inverted_linear = 0usize;
    let mut inverted_gauss = 0usize;
    let mut inverted_corner = 0usize;
    let mut certified_positive = 0usize;
    let mut certified_inverted = 0usize;
    let mut inconclusive = 0usize;
    let mut fast_affine = 0usize;
    let mut subdivided = 0usize;
    let mut max_subdivisions = 0u32;
    let mut min_lin_sj = 1.0_f64;
    let mut min_quad_sj = 1.0_f64;
    let mut min_bernstein_lb = f64::INFINITY;
    let mut min_sample_det = f64::INFINITY;
    let mut volume_mm3 = 0.0_f64;
    let mut invalid_indices = Vec::new();

    for (ei, tet) in tets.iter().enumerate() {
        if tet.iter().any(|&nid| nid >= node_coords.len()) {
            inverted_linear += 1;
            inverted_gauss += 1;
            inverted_corner += 1;
            inconclusive += 1;
            min_lin_sj = min_lin_sj.min(-1.0);
            min_quad_sj = min_quad_sj.min(-1.0);
            min_bernstein_lb = min_bernstein_lb.min(-1.0);
            min_sample_det = min_sample_det.min(-1.0);
            invalid_indices.push(ei);
            continue;
        }
        let mut pts = [[0.0_f64; 3]; 10];
        for a in 0..10 {
            pts[a] = node_coords[tet[a]];
        }
        let ea = audit_single_tet10(&pts);
        if !ea.linear_ok {
            inverted_linear += 1;
        }
        if !ea.gauss_ok {
            inverted_gauss += 1;
        }
        if !ea.corner_ok {
            inverted_corner += 1;
        }
        if ea.used_fast_affine {
            fast_affine += 1;
        }
        let subs = ea.cert.subdivisions();
        if subs > 0 {
            subdivided += 1;
            if subs > max_subdivisions {
                max_subdivisions = subs;
            }
        }
        match ea.cert {
            Tet10JacobianCert::CertifiedPositive {
                min_bernstein_lb: lb,
                ..
            } => {
                certified_positive += 1;
                min_bernstein_lb = min_bernstein_lb.min(lb);
            }
            Tet10JacobianCert::CertifiedInverted { det_at_witness, .. } => {
                certified_inverted += 1;
                min_bernstein_lb = min_bernstein_lb.min(det_at_witness);
            }
            Tet10JacobianCert::Inconclusive {
                min_bernstein_lb: lb,
                ..
            } => {
                inconclusive += 1;
                min_bernstein_lb = min_bernstein_lb.min(lb);
            }
        }
        if !ea.is_valid() {
            invalid_indices.push(ei);
        }
        min_lin_sj = min_lin_sj.min(ea.lin_sj);
        min_quad_sj = min_quad_sj.min(ea.min_quad_sj);
        min_sample_det = min_sample_det.min(ea.min_sample_det);
        volume_mm3 += ea.elem_vol;
    }

    let summary = Tet10JacobianAuditSummary {
        total_elements: tets.len(),
        inverted_linear_elements: inverted_linear,
        inverted_gauss_elements: inverted_gauss,
        inverted_corner_elements: inverted_corner,
        certified_positive_elements: certified_positive,
        certified_inverted_elements: certified_inverted,
        inconclusive_elements: inconclusive,
        fast_affine_elements: fast_affine,
        subdivided_elements: subdivided,
        max_subdivisions,
        total_invalid_elements: invalid_indices.len(),
        min_linear_scaled_jacobian: if tets.is_empty() { 0.0 } else { min_lin_sj },
        min_quadratic_scaled_jacobian: if tets.is_empty() { 0.0 } else { min_quad_sj },
        min_bernstein_lb: if tets.is_empty() {
            0.0
        } else {
            min_bernstein_lb
        },
        min_sample_det: if tets.is_empty() { 0.0 } else { min_sample_det },
        volume_mm3,
    };
    (summary, invalid_indices)
}

fn parse_msh2_tet10(msh_txt: &str) -> (Vec<[f64; 3]>, Vec<[usize; 10]>) {
    let mut id_to_idx: HashMap<usize, usize> = HashMap::new();
    let mut node_coords: Vec<[f64; 3]> = Vec::new();
    let mut tets: Vec<[usize; 10]> = Vec::new();
    let mut section = "";
    let mut skip_count_line = false;
    for line in msh_txt.lines() {
        let t = line.trim();
        if t == "$Nodes" {
            section = "nodes";
            skip_count_line = true;
            continue;
        } else if t == "$EndNodes" || t == "$EndElements" {
            section = "";
            continue;
        } else if t == "$Elements" {
            section = "elems";
            skip_count_line = true;
            continue;
        }
        if skip_count_line {
            skip_count_line = false;
            continue;
        }
        if section == "nodes" {
            let parts: Vec<&str> = t.split_whitespace().collect();
            if parts.len() >= 4 {
                if let (Ok(id), Ok(x), Ok(y), Ok(z)) = (
                    parts[0].parse::<usize>(),
                    parts[1].parse::<f64>(),
                    parts[2].parse::<f64>(),
                    parts[3].parse::<f64>(),
                ) {
                    if x.is_finite() && y.is_finite() && z.is_finite() {
                        let idx = node_coords.len();
                        id_to_idx.insert(id, idx);
                        node_coords.push([x, y, z]);
                    }
                }
            }
        } else if section == "elems" {
            let parts: Vec<&str> = t.split_whitespace().collect();
            if parts.len() >= 13 {
                if let (Ok(etype), Ok(ntags)) =
                    (parts[1].parse::<usize>(), parts[2].parse::<usize>())
                {
                    if etype == 11 && parts.len() >= 3 + ntags + 10 {
                        let base = 3 + ntags;
                        let mut conn = [0usize; 10];
                        let mut ok = true;
                        for (k, slot) in conn.iter_mut().enumerate() {
                            if let Ok(raw_id) = parts[base + k].parse::<usize>() {
                                if let Some(&idx) = id_to_idx.get(&raw_id) {
                                    *slot = idx;
                                } else {
                                    ok = false;
                                    break;
                                }
                            } else {
                                ok = false;
                                break;
                            }
                        }
                        if ok {
                            tets.push(conn);
                        }
                    }
                }
            }
        }
    }
    (node_coords, tets)
}

/// Bounded local mid-edge relaxation untangler invoked ONLY if all Gmsh high-order optimization
/// passes still leave residual curved-only inversions on strictly valid linear tetrahedra
/// (`inverted_linear_elements == 0`). Never modifies corner nodes, never removes geometry features,
/// and enforces strict volumetric accuracy (`<= 1.0%` vs B-Rep and `<= 0.25%` delta vs pre-untangle).
fn try_untangle_curved_tet10_midnodes(
    node_coords: &mut [[f64; 3]],
    tets: &[[usize; 10]],
    target_brep_vol_mm3: f64,
) -> Option<(usize, Tet10JacobianAuditSummary)> {
    let (before_audit, mut invalid_elems) = audit_tet10_mesh(node_coords, tets);
    if before_audit.inverted_linear_elements > 0 || invalid_elems.is_empty() {
        return None;
    }

    // Build incident element adjacency for mid-edge nodes
    let mut mid_incident: HashMap<usize, Vec<usize>> = HashMap::new();
    for (ei, tet) in tets.iter().enumerate() {
        for &mid_nid in &tet[4..10] {
            mid_incident.entry(mid_nid).or_default().push(ei);
        }
    }

    let mut cand = node_coords.to_vec();
    let mut relaxed_midnodes: HashSet<usize> = HashSet::new();

    for _pass in 0..4 {
        if invalid_elems.is_empty() {
            break;
        }
        let mut mid_edges: BTreeMap<usize, (usize, usize)> = BTreeMap::new();
        for &ei in &invalid_elems {
            let tet = tets[ei];
            for (e_idx, &(ea, eb)) in TET10_EDGE_PAIRS.iter().enumerate() {
                mid_edges
                    .entry(tet[4 + e_idx])
                    .or_insert((tet[ea], tet[eb]));
            }
        }
        let mut any_changed = false;
        for (mid_nid, (na, nb)) in mid_edges {
            let orig_p = cand[mid_nid];
            let pa = cand[na];
            let pb = cand[nb];
            let straight_p = [
                0.5 * (pa[0] + pb[0]),
                0.5 * (pa[1] + pb[1]),
                0.5 * (pa[2] + pb[2]),
            ];
            let Some(inc) = mid_incident.get(&mid_nid) else {
                continue;
            };
            let eval_incident = |coords: &[[f64; 3]]| -> (usize, f64) {
                let mut inv_cnt = 0usize;
                let mut worst_q = 1.0_f64;
                for &ti in inc {
                    let tet = tets[ti];
                    let mut pts = [[0.0_f64; 3]; 10];
                    for a in 0..10 {
                        pts[a] = coords[tet[a]];
                    }
                    let ea = audit_single_tet10(&pts);
                    if !ea.is_valid() {
                        inv_cnt += 1;
                    }
                    worst_q = worst_q.min(ea.min_quad_sj);
                }
                (inv_cnt, worst_q)
            };

            let (base_inv, base_q) = eval_incident(&cand);
            if base_inv == 0 {
                continue;
            }
            let mut best_p = orig_p;
            let mut best_inv = base_inv;
            let mut best_q = base_q;
            for &t in &[0.5_f64, 0.75_f64, 1.0_f64] {
                cand[mid_nid] = [
                    orig_p[0] + t * (straight_p[0] - orig_p[0]),
                    orig_p[1] + t * (straight_p[1] - orig_p[1]),
                    orig_p[2] + t * (straight_p[2] - orig_p[2]),
                ];
                let (c_inv, c_q) = eval_incident(&cand);
                if c_inv < best_inv || (c_inv == best_inv && c_q > best_q + 1e-6) {
                    best_inv = c_inv;
                    best_q = c_q;
                    best_p = cand[mid_nid];
                    if best_inv == 0 {
                        break;
                    }
                }
            }
            cand[mid_nid] = best_p;
            if best_inv < base_inv || best_q > base_q + 1e-6 {
                relaxed_midnodes.insert(mid_nid);
                any_changed = true;
            }
        }
        let (_, next_inv) = audit_tet10_mesh(&cand, tets);
        invalid_elems = next_inv;
        if !any_changed {
            break;
        }
    }

    let (after_audit, remaining) = audit_tet10_mesh(&cand, tets);
    if !remaining.is_empty()
        || after_audit.total_invalid_elements > 0
        || after_audit.certified_inverted_elements > 0
        || after_audit.inconclusive_elements > 0
        || after_audit.certified_positive_elements != after_audit.total_elements
        || !after_audit.min_linear_scaled_jacobian.is_finite()
        || after_audit.min_linear_scaled_jacobian <= 0.0
        || !after_audit.min_quadratic_scaled_jacobian.is_finite()
        || after_audit.min_quadratic_scaled_jacobian <= 0.0
        || !after_audit.min_bernstein_lb.is_finite()
        || after_audit.min_bernstein_lb <= 0.0
    {
        return None;
    }
    if target_brep_vol_mm3.is_finite() && target_brep_vol_mm3 > 1e-9 {
        let rel_brep_err =
            (after_audit.volume_mm3 - target_brep_vol_mm3).abs() / target_brep_vol_mm3;
        let rel_delta =
            (after_audit.volume_mm3 - before_audit.volume_mm3).abs() / target_brep_vol_mm3;
        if rel_brep_err > 0.01 || rel_delta > 0.0025 {
            return None;
        }
    }

    node_coords.copy_from_slice(&cand);
    Some((relaxed_midnodes.len(), after_audit))
}

struct ValidatedTet10Mesh {
    node_coords: Vec<[f64; 3]>,
    tets: Vec<[usize; 10]>,
    strategy_used: GmshStrategy,
    effective_clmax_mm: f64,
    warnings: Vec<String>,
}

/// Runs bounded, deterministic, Netgen-free Gmsh Tet10 meshing & high-order Jacobian optimization
/// directly on the ORIGINAL un-defeatured `BrepSolid`, validating EVERY element at ALL 4 Gauss
/// points AND ALL 4 corners before returning. Fails closed with an explicit structured diagnostic
/// error if any inverted or degenerate element remains across all bounded attempts.
fn generate_validated_tet10_mesh(
    gmsh_bin: &Path,
    solid: &BrepSolid,
    mass_props: &MassProperties,
    base_clmax: f64,
    tag: &str,
    ctx: &crate::job::JobContext,
) -> Result<ValidatedTet10Mesh, String> {
    if let Err(je) = ctx.check() {
        return Err(format!("CANCELLED: {je}"));
    }
    let tmp_dir = PrivateTempDir::new(&format!("hainbuch_{tag}"))?;
    let step_path = tmp_dir.path.join("model.step");
    solid
        .export_step(&step_path)
        .map_err(|e| format!("STEP-Export für Gmsh fehlgeschlagen: {e}"))?;

    let attempts: [(GmshStrategy, GmshHighOrderProfile); 5] = [
        (
            GmshStrategy::Stage1DelaunayOccAutoFix,
            GmshHighOrderProfile::StandardElasticOpt,
        ),
        (
            GmshStrategy::Stage1DelaunayOccAutoFix,
            GmshHighOrderProfile::DeepElasticOpt,
        ),
        (
            GmshStrategy::Stage2HxtMeshAdapt,
            GmshHighOrderProfile::StandardElasticOpt,
        ),
        (
            GmshStrategy::Stage3DelaunayFine,
            GmshHighOrderProfile::StandardElasticOpt,
        ),
        (
            GmshStrategy::Stage4FineDelaunayRecovery,
            GmshHighOrderProfile::StandardElasticOpt,
        ),
    ];

    let timeout = gmsh_timeout();
    let mut attempt_logs: Vec<String> = Vec::new();
    let mut warnings: Vec<String> = Vec::new();
    struct Tet10LinearValidCandidate {
        node_coords: Vec<[f64; 3]>,
        tets: Vec<[usize; 10]>,
        strategy: GmshStrategy,
        eff_clmax: f64,
        audit: Tet10JacobianAuditSummary,
    }
    let mut best_linear_valid: Option<Tet10LinearValidCandidate> = None;
    let mut last_audit: Option<Tet10JacobianAuditSummary> = None;

    for (idx, &(strategy, ho_profile)) in attempts.iter().enumerate() {
        if let Err(je) = ctx.check() {
            return Err(format!("CANCELLED: {je}"));
        }
        let stem = format!("tet10_attempt_{idx}");
        let (msh_txt, eff_clmax, stage_note) = match run_gmsh_single_stage(
            gmsh_bin,
            &step_path,
            &tmp_dir.path,
            &stem,
            base_clmax,
            strategy,
            2,
            ho_profile,
            timeout,
            ctx,
        ) {
            Ok(ok) => ok,
            Err(e) if e.starts_with("CANCELLED:") => return Err(e),
            Err(e) => {
                attempt_logs.push(format!("Versuch {}: {e}", idx + 1));
                continue;
            }
        };

        let (node_coords, tets) = parse_msh2_tet10(&msh_txt);
        if tets.is_empty() || node_coords.len() < 10 {
            attempt_logs.push(format!(
                "Versuch {} ({} / {}): 0 gueltige Tet10-Elemente geparst",
                idx + 1,
                strategy.label(),
                ho_profile.label()
            ));
            continue;
        }
        let (audit, _) = audit_tet10_mesh(&node_coords, &tets);
        last_audit = Some(audit);
        if audit.total_invalid_elements == 0
            && audit.certified_inverted_elements == 0
            && audit.inconclusive_elements == 0
            && audit.certified_positive_elements == audit.total_elements
        {
            if let Some(note) = stage_note {
                warnings.push(note);
            }
            if idx > 0 {
                warnings.push(format!(
                    "Kontrollierter Tet10-Retry erfolgreich via {} [{}] (0/{} invertiert, certified_pos={}/{}, min_lin_sj={:.4}, min_quad_sj={:.4}, min_bernstein_lb={:.3e}) nach: {}",
                    strategy.label(),
                    ho_profile.label(),
                    audit.total_elements,
                    audit.certified_positive_elements,
                    audit.total_elements,
                    audit.min_linear_scaled_jacobian,
                    audit.min_quadratic_scaled_jacobian,
                    audit.min_bernstein_lb,
                    attempt_logs.join(" | ")
                ));
            }
            return Ok(ValidatedTet10Mesh {
                node_coords,
                tets,
                strategy_used: strategy,
                effective_clmax_mm: eff_clmax,
                warnings,
            });
        }

        let opthom_suffix = stage_note
            .as_deref()
            .map(|n| format!(" | {n}"))
            .unwrap_or_default();
        attempt_logs.push(format!(
            "Versuch {} ({} / {}): {}/{} ungueltige Tet10-Elemente (lin={}, gp={}, corner={}, cert_pos={}, cert_inv={}, inconclusive={}, min_lin_sj={:.4}, min_quad_sj={:.4}, min_bernstein_lb={:.3e}){opthom_suffix}",
            idx + 1,
            strategy.label(),
            ho_profile.label(),
            audit.total_invalid_elements,
            audit.total_elements,
            audit.inverted_linear_elements,
            audit.inverted_gauss_elements,
            audit.inverted_corner_elements,
            audit.certified_positive_elements,
            audit.certified_inverted_elements,
            audit.inconclusive_elements,
            audit.min_linear_scaled_jacobian,
            audit.min_quadratic_scaled_jacobian,
            audit.min_bernstein_lb,
        ));

        if audit.inverted_linear_elements == 0 {
            let better = match &best_linear_valid {
                None => true,
                Some(prev) => {
                    audit.total_invalid_elements < prev.audit.total_invalid_elements
                        || (audit.total_invalid_elements == prev.audit.total_invalid_elements
                            && audit.min_quadratic_scaled_jacobian
                                > prev.audit.min_quadratic_scaled_jacobian)
                }
            };
            if better {
                best_linear_valid = Some(Tet10LinearValidCandidate {
                    node_coords,
                    tets,
                    strategy,
                    eff_clmax,
                    audit,
                });
            }
        }
    }

    // Bounded local mid-edge relaxation ONLY on strictly valid linear tets with residual curved inversions
    if let Some(Tet10LinearValidCandidate {
        node_coords: mut coords,
        tets,
        strategy,
        eff_clmax,
        audit: before_audit,
    }) = best_linear_valid
    {
        if let Some((relaxed_edges, clean_audit)) =
            try_untangle_curved_tet10_midnodes(&mut coords, &tets, mass_props.volume_mm3)
        {
            let vol_err_pct = if mass_props.volume_mm3 > 1e-9 {
                (clean_audit.volume_mm3 - mass_props.volume_mm3) / mass_props.volume_mm3 * 100.0
            } else {
                0.0
            };
            warnings.push(format!(
                "Kontrollierte lokale Tet10-Kantenmitten-Entwirrung erfolgreich auf {} ({relaxed_edges} Kantenmitten entspannt; {} -> 0/{} invertierte Elemente, min_lin_sj={:.4}, min_quad_sj={:.4}, V_err={vol_err_pct:+.4}%).",
                strategy.label(),
                before_audit.total_invalid_elements,
                clean_audit.total_elements,
                clean_audit.min_linear_scaled_jacobian,
                clean_audit.min_quadratic_scaled_jacobian,
            ));
            return Ok(ValidatedTet10Mesh {
                node_coords: coords,
                tets,
                strategy_used: strategy,
                effective_clmax_mm: eff_clmax,
                warnings,
            });
        }
    }

    let diag = match last_audit {
        Some(a) => format!(
            "TET10_INVERTED_ELEMENTS_REJECTED: Kontrollierte Tet10-Vernetzung nach {} Versuchen abgebrochen — {}/{} ungueltige Tet10-Elemente (linear={}, gauss={}, corner={}, certified_pos={}, certified_inv={}, inconclusive={}, min_lin_sj={:.4}, min_quad_sj={:.4}, min_bernstein_lb={:.3e}); kein stilles Defeaturing erlaubt. Diagnose: {}",
            attempts.len(),
            a.total_invalid_elements,
            a.total_elements,
            a.inverted_linear_elements,
            a.inverted_gauss_elements,
            a.inverted_corner_elements,
            a.certified_positive_elements,
            a.certified_inverted_elements,
            a.inconclusive_elements,
            a.min_linear_scaled_jacobian,
            a.min_quadratic_scaled_jacobian,
            a.min_bernstein_lb,
            attempt_logs.join(" | ")
        ),
        None => format!(
            "TET10_INVERTED_ELEMENTS_REJECTED: Alle {} kontrollierten Gmsh-Tet10-Versuche fehlgeschlagen: {}",
            attempts.len(),
            attempt_logs.join(" | ")
        ),
    };
    Err(diag)
}

type Tet10GaussPoints = [([[f64; 30]; 6], f64); 4];
type Tet10StiffnessData = ([[f64; 30]; 30], Tet10GaussPoints);

/// Computes the 30x30 quadratic 10-node tetrahedral (C3D10 / Tet10) stiffness matrix `Ke` via
/// 4-point Gauss quadrature (exact for quadratic elements, eliminating Tet4 shear locking)
/// and returns `(cert, used_fast_affine, min_sample_det, Option<(Ke, gp_b_and_w)>)`.
///
/// Strictly rejects (fail-closed -> `None`) ANY element that is NOT `CertifiedPositive` under
/// whole-element cubic Bernstein positivity + adaptive Bey subdivision (blocking BOTH
/// `CertifiedInverted` AND `Inconclusive`), in addition to rejecting degenerate/sign-flipping
/// Gauss-point or corner Jacobians.
fn tet10_stiffness_and_gp_certified(
    pts: &[[f64; 3]; 10],
    dmat: &[[f64; 6]; 6],
) -> (Tet10JacobianCert, bool, f64, Option<Tet10StiffnessData>) {
    let (cert, used_fast_affine, min_sample_det) = certify_tet10_jacobian_detailed(pts);
    if !cert.is_certified_positive() {
        return (cert, used_fast_affine, min_sample_det, None);
    }
    let stiffness = tet10_stiffness_and_gp_inner(pts, dmat);
    (cert, used_fast_affine, min_sample_det, stiffness)
}

/// Computes the 30x30 quadratic 10-node tetrahedral (C3D10 / Tet10) stiffness matrix `Ke` via
/// 4-point Gauss quadrature (exact for quadratic elements, eliminating Tet4 shear locking)
/// and returns `(Ke, gp_b_and_w)` where each of the 4 Gauss points carries `(B_6x30, weight_vol)`.
///
/// Strictly enforces whole-element cubic Bernstein positivity (`CertifiedPositive` only; rejects
/// BOTH `CertifiedInverted` AND `Inconclusive` fail-closed) plus all 4 Gauss-point and 4 corner
/// Jacobian checks.
#[cfg(test)]
fn tet10_stiffness_and_gp(
    pts: &[[f64; 3]; 10],
    dmat: &[[f64; 6]; 6],
) -> Option<Tet10StiffnessData> {
    tet10_stiffness_and_gp_certified(pts, dmat).3
}

fn tet10_stiffness_and_gp_inner(
    pts: &[[f64; 3]; 10],
    dmat: &[[f64; 6]; 6],
) -> Option<Tet10StiffnessData> {
    let sqrt5 = 5.0_f64.sqrt();
    let alpha = (5.0 + 3.0 * sqrt5) / 20.0;
    let beta = (5.0 - sqrt5) / 20.0;
    // Barycentric coordinates (L0, L1, L2, L3) at the 4 Gauss points
    let gp_l: [[f64; 4]; 4] = [
        [alpha, beta, beta, beta],
        [beta, alpha, beta, beta],
        [beta, beta, alpha, beta],
        [beta, beta, beta, alpha],
    ];
    // dL_i / d(r, s, t) where L0 = 1-r-s-t, L1 = r, L2 = s, L3 = t
    const DL: [[f64; 3]; 4] = TET10_DL;
    const W_GP: f64 = 1.0 / 24.0;

    let mut ke = [[0.0_f64; 30]; 30];
    let mut gp_out = [([[0.0_f64; 30]; 6], 0.0_f64); 4];
    let mut first_det_sign = 0.0_f64;

    for (g_idx, &l) in gp_l.iter().enumerate() {
        let mut dn_nat = [[0.0_f64; 3]; 10];
        for i in 0..4 {
            let f = 4.0 * l[i] - 1.0;
            dn_nat[i] = [f * DL[i][0], f * DL[i][1], f * DL[i][2]];
        }
        for (e_idx, &(a, b)) in TET10_EDGE_PAIRS.iter().enumerate() {
            let k = 4 + e_idx;
            for d in 0..3 {
                dn_nat[k][d] = 4.0 * (l[b] * DL[a][d] + l[a] * DL[b][d]);
            }
        }

        // Jacobian J[a][b] = d(x_b) / d(xi_a)
        let mut jac = [[0.0_f64; 3]; 3];
        for i in 0..10 {
            for a in 0..3 {
                let d_ia = dn_nat[i][a];
                jac[a][0] += d_ia * pts[i][0];
                jac[a][1] += d_ia * pts[i][1];
                jac[a][2] += d_ia * pts[i][2];
            }
        }

        let det = jac[0][0] * (jac[1][1] * jac[2][2] - jac[1][2] * jac[2][1])
            - jac[0][1] * (jac[1][0] * jac[2][2] - jac[1][2] * jac[2][0])
            + jac[0][2] * (jac[1][0] * jac[2][1] - jac[1][1] * jac[2][0]);
        let j_frob = (jac[0][0] * jac[0][0]
            + jac[0][1] * jac[0][1]
            + jac[0][2] * jac[0][2]
            + jac[1][0] * jac[1][0]
            + jac[1][1] * jac[1][1]
            + jac[1][2] * jac[1][2]
            + jac[2][0] * jac[2][0]
            + jac[2][1] * jac[2][1]
            + jac[2][2] * jac[2][2])
            .sqrt();
        let j_scale = (j_frob / 3.0_f64.sqrt()).powi(3);
        let det_floor = (1e-11 * j_scale).max(1e-300);
        if !det.is_finite() || !j_scale.is_finite() || j_scale <= 0.0 || det.abs() <= det_floor {
            return None;
        }
        if g_idx == 0 {
            first_det_sign = det.signum();
        } else if det * first_det_sign <= 0.0 {
            // Locally inverted quadratic element: Jacobian changes sign across Gauss points
            return None;
        }
        let inv_det = 1.0 / det;
        let j_inv = [
            [
                (jac[1][1] * jac[2][2] - jac[1][2] * jac[2][1]) * inv_det,
                (jac[0][2] * jac[2][1] - jac[0][1] * jac[2][2]) * inv_det,
                (jac[0][1] * jac[1][2] - jac[0][2] * jac[1][1]) * inv_det,
            ],
            [
                (jac[1][2] * jac[2][0] - jac[1][0] * jac[2][2]) * inv_det,
                (jac[0][0] * jac[2][2] - jac[0][2] * jac[2][0]) * inv_det,
                (jac[0][2] * jac[1][0] - jac[0][0] * jac[1][2]) * inv_det,
            ],
            [
                (jac[1][0] * jac[2][1] - jac[1][1] * jac[2][0]) * inv_det,
                (jac[0][1] * jac[2][0] - jac[0][0] * jac[2][1]) * inv_det,
                (jac[0][0] * jac[1][1] - jac[0][1] * jac[1][0]) * inv_det,
            ],
        ];

        // Physical shape function gradients: grad_x(N_i) = J^{-1} * grad_xi(N_i)
        let mut bmat = [[0.0_f64; 30]; 6];
        for (i, dn) in dn_nat.iter().enumerate() {
            let bx = j_inv[0][0] * dn[0] + j_inv[0][1] * dn[1] + j_inv[0][2] * dn[2];
            let by = j_inv[1][0] * dn[0] + j_inv[1][1] * dn[1] + j_inv[1][2] * dn[2];
            let bz = j_inv[2][0] * dn[0] + j_inv[2][1] * dn[1] + j_inv[2][2] * dn[2];
            let col = 3 * i;
            bmat[0][col] = bx;
            bmat[1][col + 1] = by;
            bmat[2][col + 2] = bz;
            bmat[3][col] = by;
            bmat[3][col + 1] = bx;
            bmat[4][col + 1] = bz;
            bmat[4][col + 2] = by;
            bmat[5][col] = bz;
            bmat[5][col + 2] = bx;
        }

        let w_vol = det.abs() * W_GP;
        gp_out[g_idx] = (bmat, w_vol);

        let mut db = [[0.0_f64; 30]; 6];
        for r in 0..6 {
            for c_i in 0..30 {
                let mut s = 0.0;
                for k in 0..6 {
                    s += dmat[r][k] * bmat[k][c_i];
                }
                db[r][c_i] = s;
            }
        }
        for i in 0..30 {
            for j in i..30 {
                let mut s = 0.0;
                for k in 0..6 {
                    s += bmat[k][i] * db[k][j];
                }
                let v = s * w_vol;
                ke[i][j] += v;
                if i != j {
                    ke[j][i] += v;
                }
            }
        }
    }

    // Also reject any element whose curved quadratic Jacobian inverts or degenerates at ANY corner
    for &cl in &TET10_CORNER_BARY {
        let (det_c, j_scale_c) = tet10_jacobian_det_and_scale(pts, cl);
        let det_floor_c = (1e-11 * j_scale_c).max(1e-300);
        if !det_c.is_finite()
            || !j_scale_c.is_finite()
            || j_scale_c <= 0.0
            || det_c.abs() <= det_floor_c
            || det_c * first_det_sign <= 0.0
        {
            return None;
        }
    }

    Some((ke, gp_out))
}

/// Single-pass discretized quadratic 10-node tetrahedral (Tet10) problem ready for BOTH the
/// built-in Hainbuch Tet10 solver AND exact same-mesh export to external solvers (e.g. CalculiX `C3D10`).
///
/// Guarantees apples-to-apples solver comparisons over the EXACT same volume nodes, element
/// connectivity, Dirichlet `fixed_dof` mask, and assembled consistent nodal load vector `rhs`
/// without invoking Gmsh twice.
#[derive(Debug, Clone)]
pub struct DiscreteTet10Problem {
    pub node_coords: Vec<[f64; 3]>,
    /// Gmsh MSH2 type-11 connectivity: corners `[0..4]`, mid-edges `[4=(0,1), 5=(1,2), 6=(0,2), 7=(0,3), 8=(2,3), 9=(1,3)]`.
    pub tets: Vec<[usize; 10]>,
    /// Length `node_coords.len() * 3`.
    pub fixed_dof: Vec<bool>,
    /// Length `node_coords.len() * 3`, zeroed at fixed DOFs, consistent quadratic Tri6 nodal loads in Newtons.
    pub rhs: Vec<f64>,
    pub youngs_modulus_mpa: f64,
    pub poissons_ratio: f64,
    pub yield_strength_mpa: f64,
    pub applied_force_n: [f64; 3],
    pub effective_clmax_mm: f64,
    pub strategy_label: String,
    pub meshing_ms: f64,
    pub warnings: Vec<String>,
    pub volume_mesh_sha256: String,
    pub discrete_bc_sha256: String,
    source_mesh_geometry_sha256: String,
}

impl DiscreteTet10Problem {
    /// Audits ALL Tet10 elements at linear corners, all 4 Gauss points, all 4 quadratic corners,
    /// AND whole-element cubic Bernstein positivity + adaptive 8-child Bey subdivision.
    pub fn audit_jacobians(&self) -> Tet10JacobianAuditSummary {
        audit_tet10_mesh(&self.node_coords, &self.tets).0
    }

    /// Runs pure whole-element cubic Bernstein + adaptive 8-child Bey subdivision Jacobian
    /// certification across ALL elements in this discrete Tet10 mesh.
    pub fn certify_jacobians(&self) -> Tet10MeshCertificationSummary {
        certify_tet10_mesh(&self.node_coords, &self.tets)
    }
}

/// Linear-system solver telemetry captured during FEM solves (`K * u = rhs`).
#[derive(Debug, Clone, Default)]
pub struct LinearSolverStats {
    pub solver_name: String,
    pub threads: usize,
    pub iterations: usize,
    pub relative_residual: f64,
    pub nnz_l: usize,
    pub factor_memory_bytes: usize,
    pub assembly_ms: f64,
    pub linear_solve_ms: f64,
    pub post_ms: f64,
}

/// Solution returned by [`solve_discrete_tet10_problem`], exposing both the full [`FemResult`],
/// raw 3D volume nodal displacements `[ux, uy, uz]` in mm, and linear-solver telemetry.
#[derive(Debug, Clone)]
pub struct DiscreteTet10Solution {
    pub result: FemResult,
    pub nodal_displacements_mm: Vec<[f64; 3]>,
    pub volume_mesh_sha256: String,
    pub discrete_bc_sha256: String,
    pub solver_stats: LinearSolverStats,
}

struct Tet10AssembledCsc {
    k_csc: crate::fem_direct::SparseSymCsc,
    rhs: Vec<f64>,
    elem_gp: Vec<Option<Tet10GaussPoints>>,
    valid_tets: usize,
    jacobian_cert: Tet10MeshCertificationSummary,
}

/// Zero-HashMap direct nodal-pattern assembly of the upper-triangular global Tet10 stiffness
/// matrix (`SparseSymCsc`) and constrained RHS vector.
fn assemble_tet10_upper_csc(
    problem: &DiscreteTet10Problem,
    dmat: &[[f64; 6]; 6],
) -> Result<Tet10AssembledCsc, String> {
    let num_nodes = problem.node_coords.len();
    let ndof = num_nodes * 3;
    let mut node_upper_nbrs: Vec<Vec<usize>> = vec![Vec::new(); num_nodes];
    let mut node_touched = vec![false; num_nodes];
    for tet in &problem.tets {
        for a in 0..10 {
            let na = tet[a];
            node_touched[na] = true;
            for &nb in &tet[a..10] {
                if na <= nb {
                    node_upper_nbrs[nb].push(na);
                } else {
                    node_upper_nbrs[na].push(nb);
                }
            }
        }
    }
    for nbrs in &mut node_upper_nbrs {
        nbrs.sort_unstable();
        nbrs.dedup();
    }

    // Build exact upper-triangular DOF-level CSC structure (`row <= col`, sorted ascending)
    let mut col_ptr = Vec::with_capacity(ndof + 1);
    col_ptr.push(0);
    let mut row_idx = Vec::with_capacity(
        node_upper_nbrs
            .iter()
            .map(|v| v.len())
            .sum::<usize>()
            .saturating_mul(9),
    );
    let mut free_dof_active = vec![false; ndof];
    for nc in 0..num_nodes {
        for dc in 0..3 {
            let col = 3 * nc + dc;
            if problem.fixed_dof[col] || !node_touched[nc] {
                row_idx.push(col);
            } else {
                free_dof_active[col] = true;
                for &nr in &node_upper_nbrs[nc] {
                    if nr < nc {
                        for dr in 0..3 {
                            let r = 3 * nr + dr;
                            if !problem.fixed_dof[r] {
                                row_idx.push(r);
                            }
                        }
                    } else {
                        for dr in 0..=dc {
                            let r = 3 * nc + dr;
                            if !problem.fixed_dof[r] {
                                row_idx.push(r);
                            }
                        }
                    }
                }
            }
            col_ptr.push(row_idx.len());
        }
    }
    let mut values = vec![0.0_f64; row_idx.len()];
    for col in 0..ndof {
        if !free_dof_active[col] {
            values[col_ptr[col]] = 1.0;
        }
    }

    // Assemble element stiffness matrices directly into CSC upper triangle (zero HashMap!)
    let mut elem_gp: Vec<Option<Tet10GaussPoints>> = Vec::with_capacity(problem.tets.len());
    let mut valid_tets = 0usize;
    let mut certified_positive = 0usize;
    let mut certified_inverted = 0usize;
    let mut inconclusive = 0usize;
    let mut fast_affine = 0usize;
    let mut subdivided = 0usize;
    let mut max_subdivisions = 0u32;
    let mut min_bernstein_lb = f64::INFINITY;
    let mut min_sample_det = f64::INFINITY;

    for tet in &problem.tets {
        let mut pts = [[0.0_f64; 3]; 10];
        for a in 0..10 {
            pts[a] = problem.node_coords[tet[a]];
        }
        let (cert, used_fast, elem_min_sample, stiffness_opt) =
            tet10_stiffness_and_gp_certified(&pts, dmat);
        if used_fast {
            fast_affine += 1;
        }
        let subs = cert.subdivisions();
        if subs > 0 {
            subdivided += 1;
            if subs > max_subdivisions {
                max_subdivisions = subs;
            }
        }
        min_sample_det = min_sample_det.min(elem_min_sample);
        match cert {
            Tet10JacobianCert::CertifiedPositive {
                min_bernstein_lb: lb,
                ..
            } => {
                certified_positive += 1;
                min_bernstein_lb = min_bernstein_lb.min(lb);
            }
            Tet10JacobianCert::CertifiedInverted { det_at_witness, .. } => {
                certified_inverted += 1;
                min_bernstein_lb = min_bernstein_lb.min(det_at_witness);
            }
            Tet10JacobianCert::Inconclusive {
                min_bernstein_lb: lb,
                ..
            } => {
                inconclusive += 1;
                min_bernstein_lb = min_bernstein_lb.min(lb);
            }
        }
        let Some((ke, gp_data)) = stiffness_opt else {
            elem_gp.push(None);
            continue;
        };
        valid_tets += 1;
        elem_gp.push(Some(gp_data));

        for (a, &na) in tet.iter().enumerate() {
            for (b, &nb) in tet.iter().enumerate().skip(a) {
                let (la, lb, nr, nc) = if na <= nb {
                    (a, b, na, nb)
                } else {
                    (b, a, nb, na)
                };
                if nr == nc {
                    // Same node: upper 3x3 diagonal block
                    for dc in 0..3 {
                        let col = 3 * nc + dc;
                        if !free_dof_active[col] {
                            continue;
                        }
                        let col_slice = &row_idx[col_ptr[col]..col_ptr[col + 1]];
                        let base = col_ptr[col];
                        for dr in 0..=dc {
                            let r = 3 * nr + dr;
                            if !free_dof_active[r] {
                                continue;
                            }
                            let v = ke[3 * la + dr][3 * lb + dc];
                            if let Ok(off) = col_slice.binary_search(&r) {
                                values[base + off] += v;
                            }
                        }
                    }
                } else {
                    // Distinct nodes nr < nc: 3x3 off-diagonal block
                    let r0 = 3 * nr;
                    let all_r_free =
                        free_dof_active[r0] && free_dof_active[r0 + 1] && free_dof_active[r0 + 2];
                    for dc in 0..3 {
                        let col = 3 * nc + dc;
                        if !free_dof_active[col] {
                            continue;
                        }
                        let base = col_ptr[col];
                        let col_slice = &row_idx[base..col_ptr[col + 1]];
                        let ke_col = 3 * lb + dc;
                        if all_r_free {
                            if let Ok(off) = col_slice.binary_search(&r0) {
                                values[base + off] += ke[3 * la][ke_col];
                                values[base + off + 1] += ke[3 * la + 1][ke_col];
                                values[base + off + 2] += ke[3 * la + 2][ke_col];
                            }
                        } else {
                            for dr in 0..3 {
                                let r = r0 + dr;
                                if !free_dof_active[r] {
                                    continue;
                                }
                                if let Ok(off) = col_slice.binary_search(&r) {
                                    values[base + off] += ke[3 * la + dr][ke_col];
                                }
                            }
                        }
                    }
                }
            }
        }
    }

    let jacobian_cert = Tet10MeshCertificationSummary {
        total_elements: problem.tets.len(),
        certified_positive_elements: certified_positive,
        certified_inverted_elements: certified_inverted,
        inconclusive_elements: inconclusive,
        fast_affine_elements: fast_affine,
        subdivided_elements: subdivided,
        max_subdivisions,
        min_bernstein_lb: if problem.tets.is_empty() {
            0.0
        } else {
            min_bernstein_lb
        },
        min_sample_det: if problem.tets.is_empty() {
            0.0
        } else {
            min_sample_det
        },
    };

    let mut rhs = problem.rhs.clone();
    for i in 0..ndof {
        if !free_dof_active[i] {
            rhs[i] = 0.0;
        } else if valid_tets == problem.tets.len() && jacobian_cert.all_certified_positive() {
            // Diagonal entry is always the final row index in upper-triangular column `i`
            let diag = values[col_ptr[i + 1] - 1];
            if !diag.is_finite() || diag <= 0.0 {
                return Err(format!(
                    "Ungültige Tet10-Steifigkeitsdiagonale (diag={diag:.3e}) an Freiheitsgrad {i}."
                ));
            }
        }
    }

    let k_csc = crate::fem_direct::SparseSymCsc {
        n: ndof,
        col_ptr,
        row_idx,
        values,
    };
    Ok(Tet10AssembledCsc {
        k_csc,
        rhs,
        elem_gp,
        valid_tets,
        jacobian_cert,
    })
}

/// Assembles the stiffness matrix (`SparseSymCsc` + `FlatSymCsr`) and constrained RHS of a
/// [`DiscreteTet10Problem`] for direct solver benchmarking and numerical verification.
/// Returns `(k_csc, k_flat_csr, rhs, assembly_ms)`.
pub fn assemble_discrete_tet10_linear_system(
    problem: &DiscreteTet10Problem,
) -> Result<
    (
        crate::fem_direct::SparseSymCsc,
        crate::fem_direct::FlatSymCsr,
        Vec<f64>,
        f64,
    ),
    String,
> {
    let t0 = Instant::now();
    let dmat = elasticity_matrix(problem.youngs_modulus_mpa, problem.poissons_ratio);
    let assembled = assemble_tet10_upper_csc(problem, &dmat)?;
    if assembled.valid_tets < problem.tets.len()
        || !assembled.jacobian_cert.all_certified_positive()
    {
        return Err(format!(
            "TET10_JACOBIAN_CERT_FAILED: Degeneriertes, invertiertes oder ungeklaertes Tet10-Element bei Assemblierung (certified_pos={}/{}, certified_inv={}, inconclusive={}).",
            assembled.jacobian_cert.certified_positive_elements,
            assembled.jacobian_cert.total_elements,
            assembled.jacobian_cert.certified_inverted_elements,
            assembled.jacobian_cert.inconclusive_elements,
        ));
    }
    let k_csr = crate::fem_direct::FlatSymCsr::from_upper_csc(&assembled.k_csc)?;
    let assembly_ms = t0.elapsed().as_secs_f64() * 1000.0;
    Ok((assembled.k_csc, k_csr, assembled.rhs, assembly_ms))
}

enum Tet10BuildOutcome {
    Ready(Box<DiscreteTet10Problem>),
    FailedResult(Box<FemResult>),
}

#[allow(clippy::too_many_arguments)]
fn build_discrete_tet10_problem_internal(
    gmsh_bin: &Path,
    solid: &BrepSolid,
    mesh: &RenderMesh,
    mass_props: &MassProperties,
    config: &FemConfig,
    clmax_override_mm: Option<f64>,
    t0: Instant,
    ctx: &crate::job::JobContext,
) -> Result<Tet10BuildOutcome, String> {
    let e_mpa = config.material.youngs_modulus_mpa();
    let nu = config.material.poissons_ratio();
    let sy_mpa = config.material.yield_strength_mpa();

    let bmin = mass_props.bbox_min;
    let bmax = mass_props.bbox_max;
    let base_clmax = match clmax_override_mm {
        Some(c) if c.is_finite() && c > 0.0 => c,
        _ => compute_gmsh_clmax(bmin, bmax, config.grid_resolution),
    };

    ctx.set_progress(0.1);
    let t_mesh = Instant::now();
    let ValidatedTet10Mesh {
        node_coords,
        mut tets,
        strategy_used,
        effective_clmax_mm: clmax,
        mut warnings,
    } = generate_validated_tet10_mesh(gmsh_bin, solid, mass_props, base_clmax, "fem10", ctx)?;
    ctx.set_progress(0.45);

    if tets.is_empty() || node_coords.len() < 10 {
        return Ok(Tet10BuildOutcome::FailedResult(Box::new(fail_fem(
            FemStatus::InvalidEmptyMesh,
            "Conformal Tet10 (Gmsh)",
            e_mpa,
            nu,
            sy_mpa,
            mesh.positions.len(),
            t0,
            "Gmsh erzeugte kein gueltiges 3D-Tet10-Netz.",
            warnings,
        ))));
    }
    let meshing_ms = t_mesh.elapsed().as_secs_f64() * 1000.0;

    let num_nodes = node_coords.len();
    let ndof = num_nodes * 3;
    let actual_bytes = estimate_actual_fem_solver_bytes(ndof, tets.len(), 10);
    if let Err(msg) = ctx.check_mesh_budget(ndof, actual_bytes) {
        return Ok(Tet10BuildOutcome::FailedResult(Box::new(fail_fem(
            FemStatus::ResourceBudgetExceeded,
            "Conformal Tet10 (Gmsh)",
            e_mpa,
            nu,
            sy_mpa,
            mesh.positions.len(),
            t0,
            msg,
            warnings,
        ))));
    }
    let mut amin = [f64::INFINITY; 3];
    let mut amax = [f64::NEG_INFINITY; 3];
    for p in &node_coords {
        for k in 0..3 {
            amin[k] = amin[k].min(p[k]);
            amax[k] = amax[k].max(p[k]);
        }
    }
    let mut face_tol = compute_scaled_face_tol((clmax * 0.14).clamp(0.15, 1.5), amin, amax);

    let fixed_mask = if !config.fixed_face_ids.is_empty() {
        select_nodes_on_brep_faces(&node_coords, mesh, &config.fixed_face_ids, face_tol)
    } else {
        select_conformal_side_nodes(&node_coords, config.fixed_side, amin, amax, None, true)
    };

    let mut fixed_dof = vec![false; ndof];
    let mut fixed_node_count = 0usize;
    for (nid, &is_fix) in fixed_mask.iter().enumerate() {
        if is_fix {
            fixed_dof[3 * nid] = true;
            fixed_dof[3 * nid + 1] = true;
            fixed_dof[3 * nid + 2] = true;
            fixed_node_count += 1;
        }
    }
    if fixed_node_count == 0 {
        return Ok(Tet10BuildOutcome::FailedResult(Box::new(fail_fem(
            FemStatus::InvalidNoFixedNodes,
            "Conformal Tet10 (Gmsh)",
            e_mpa,
            nu,
            sy_mpa,
            mesh.positions.len(),
            t0,
            "Abbruch: Keine Lagerknoten auf gewaehlter Fixierflaeche gefunden.",
            warnings,
        ))));
    }
    let bbox_diag =
        ((amax[0] - amin[0]).powi(2) + (amax[1] - amin[1]).powi(2) + (amax[2] - amin[2]).powi(2))
            .sqrt();
    if fixed_node_count < 3 || !fixed_nodes_are_non_collinear(&node_coords, &fixed_dof, bbox_diag) {
        let msg = if fixed_node_count < 3 {
            format!("Abbruch: Unzureichende Lagerung ({fixed_node_count} Knoten < 3).")
        } else {
            "Abbruch: Kollineare Lagerknoten — Rotation um die Lagerachse nicht gesperrt (Starrkoerpermodus).".to_string()
        };
        return Ok(Tet10BuildOutcome::FailedResult(Box::new(fail_fem(
            FemStatus::InvalidInsufficientSupports,
            "Conformal Tet10 (Gmsh)",
            e_mpa,
            nu,
            sy_mpa,
            mesh.positions.len(),
            t0,
            msg,
            warnings,
        ))));
    }

    // BFS filter: retain only Tet10 components anchored to fixed supports
    let mut node_adj: Vec<Vec<usize>> = vec![Vec::new(); num_nodes];
    for tet in &tets {
        for a in 0..4 {
            for b in (a + 1)..4 {
                node_adj[tet[a]].push(tet[b]);
                node_adj[tet[b]].push(tet[a]);
            }
        }
        for (e_idx, &(a, b)) in TET10_EDGE_PAIRS.iter().enumerate() {
            let m = tet[4 + e_idx];
            node_adj[tet[a]].push(m);
            node_adj[m].push(tet[a]);
            node_adj[tet[b]].push(m);
            node_adj[m].push(tet[b]);
        }
    }
    let comp_report = filter_well_constrained_components(
        num_nodes,
        &node_coords,
        &node_adj,
        &fixed_dof,
        bbox_diag,
    );
    let anchored_node = comp_report.anchored_nodes;
    let orig_tet_count = tets.len();
    tets.retain(|tet| tet.iter().all(|&nid| anchored_node[nid]));
    if tets.len() < orig_tet_count {
        if comp_report.underconstrained_components > 0 {
            warnings.push(format!(
                "{} Tet10-Elemente aus {} unzureichend gelagerten/unverbundenen Komponenten entfernt (Starrkörpermodus verhindert).",
                orig_tet_count - tets.len(),
                comp_report.unanchored_components + comp_report.underconstrained_components
            ));
        } else {
            warnings.push(format!(
                "{} unverbundene Tet10-Elemente ohne Lagerkontakt entfernt.",
                orig_tet_count - tets.len()
            ));
        }
    }
    if tets.is_empty() {
        let status = if comp_report.underconstrained_components > 0 {
            FemStatus::InvalidInsufficientSupports
        } else {
            FemStatus::InvalidNoFixedNodes
        };
        return Ok(Tet10BuildOutcome::FailedResult(Box::new(fail_fem(
            status,
            "Conformal Tet10 (Gmsh)",
            e_mpa,
            nu,
            sy_mpa,
            mesh.positions.len(),
            t0,
            "Abbruch: Kein zusammenhaengendes Tet10-Netz mit Lagerkontakt.",
            warnings,
        ))));
    }

    if tets.len() < orig_tet_count {
        let (nmin, nmax) = recompute_anchored_bounds(&node_coords, &anchored_node);
        amin = nmin;
        amax = nmax;
        face_tol = compute_scaled_face_tol((clmax * 0.14).clamp(0.15, 1.5), amin, amax);
    }

    // Consistent quadratic Tri6 surface load on ONLY exterior Tet10 boundary faces (count == 1):
    // For quadratic 6-node triangles, uniform traction integrates to 0 at corners and A/3 at each mid-edge node!
    let raw_load_mask = if !config.load_face_ids.is_empty() {
        select_nodes_on_brep_faces(&node_coords, mesh, &config.load_face_ids, face_tol)
    } else {
        select_conformal_side_nodes(
            &node_coords,
            config.load_side,
            amin,
            amax,
            Some(&anchored_node),
            true,
        )
    };
    let is_load_node: Vec<bool> = (0..num_nodes)
        .map(|nid| anchored_node[nid] && !fixed_dof[3 * nid] && raw_load_mask[nid])
        .collect();

    // Gmsh Tet10 faces: [c0, c1, c2, m01, m12, m20]
    const TET10_FACES: [[usize; 6]; 4] = [
        [0, 1, 2, 4, 5, 6],
        [0, 1, 3, 4, 9, 7],
        [1, 2, 3, 5, 8, 9],
        [0, 2, 3, 6, 8, 7],
    ];
    let mut face_counts: HashMap<[usize; 3], (usize, [usize; 6])> =
        HashMap::with_capacity(tets.len() * 2);
    for tet in &tets {
        for f in TET10_FACES {
            let tri6 = [
                tet[f[0]], tet[f[1]], tet[f[2]], tet[f[3]], tet[f[4]], tet[f[5]],
            ];
            let mut key = [tri6[0], tri6[1], tri6[2]];
            key.sort_unstable();
            face_counts
                .entry(key)
                .and_modify(|(cnt, _)| *cnt += 1)
                .or_insert((1, tri6));
        }
    }

    let mut load_weight = vec![0.0_f64; num_nodes];
    let mut total_weight = 0.0_f64;
    for (cnt, tri6) in face_counts.into_values() {
        if cnt != 1 {
            continue;
        }
        let [c0, c1, c2, m0, m1, m2] = tri6;
        if raw_load_mask[c0]
            && raw_load_mask[c1]
            && raw_load_mask[c2]
            && anchored_node[c0]
            && anchored_node[c1]
            && anchored_node[c2]
        {
            let pa = node_coords[c0];
            let pb = node_coords[c1];
            let pc = node_coords[c2];
            let ab = [pb[0] - pa[0], pb[1] - pa[1], pb[2] - pa[2]];
            let ac = [pc[0] - pa[0], pc[1] - pa[1], pc[2] - pa[2]];
            let cx = ab[1] * ac[2] - ab[2] * ac[1];
            let cy = ab[2] * ac[0] - ab[0] * ac[2];
            let cz = ab[0] * ac[1] - ab[1] * ac[0];
            let tri_area = 0.5 * (cx * cx + cy * cy + cz * cz).sqrt();
            if tri_area > 1e-12 {
                // Exact consistent quadratic Tri6 nodal load: A/3 on each free mid-edge node, 0 on corners
                let w = tri_area / 3.0;
                for m in [m0, m1, m2] {
                    if !fixed_dof[3 * m] && anchored_node[m] {
                        load_weight[m] += w;
                        total_weight += w;
                    }
                }
            }
        }
    }
    if total_weight <= 1e-12 {
        for (nid, &ok) in is_load_node.iter().enumerate() {
            if ok {
                load_weight[nid] = 1.0;
                total_weight += 1.0;
            }
        }
        if total_weight > 1e-12 {
            warnings.push(
                "Hinweis: Keine zusammenhaengenden Tet10-Aussenflaechendreiecke auf der Lastflaeche — gleichmaessige Knotenlast (Fallback) verwendet."
                    .into(),
            );
        }
    }
    if total_weight <= 1e-12 {
        return Ok(Tet10BuildOutcome::FailedResult(Box::new(fail_fem(
            FemStatus::InvalidNoLoadNodes,
            "Conformal Tet10 (Gmsh)",
            e_mpa,
            nu,
            sy_mpa,
            mesh.positions.len(),
            t0,
            "Abbruch: Keine freien Lastknoten auf der gewaehlten Lastflaeche.",
            warnings,
        ))));
    }

    let mut rhs = vec![0.0_f64; ndof];
    let inv_w = 1.0 / total_weight;
    for (nid, &w) in load_weight.iter().enumerate() {
        if w > 0.0 {
            let s = w * inv_w;
            rhs[3 * nid] += config.force_n[0] * s;
            rhs[3 * nid + 1] += config.force_n[1] * s;
            rhs[3 * nid + 2] += config.force_n[2] * s;
        }
    }
    for i in 0..ndof {
        if fixed_dof[i] {
            rhs[i] = 0.0;
        }
    }
    let rhs_norm = rhs.iter().map(|v| v * v).sum::<f64>().sqrt();
    if !rhs_norm.is_finite() || rhs_norm < 1e-12 {
        return Ok(Tet10BuildOutcome::FailedResult(Box::new(fail_fem(
            FemStatus::InvalidZeroForce,
            "Conformal Tet10 (Gmsh)",
            e_mpa,
            nu,
            sy_mpa,
            mesh.positions.len(),
            t0,
            "Abbruch: Effektiver Lastvektor ist Null.",
            warnings,
        ))));
    }

    let volume_mesh_sha256 = compute_volume_mesh_fingerprint_v3("tet10", &node_coords, &tets)?;
    let discrete_bc_sha256 = compute_discrete_bc_fingerprint_v3(&fixed_dof, &rhs)?;
    let source_mesh_geometry_sha256 = mesh.complete_geometry_sha256()?;
    Ok(Tet10BuildOutcome::Ready(Box::new(DiscreteTet10Problem {
        node_coords,
        tets,
        fixed_dof,
        rhs,
        youngs_modulus_mpa: e_mpa,
        poissons_ratio: nu,
        yield_strength_mpa: sy_mpa,
        applied_force_n: config.force_n,
        effective_clmax_mm: clmax,
        strategy_label: strategy_used.label().to_string(),
        meshing_ms,
        warnings,
        volume_mesh_sha256,
        discrete_bc_sha256,
        source_mesh_geometry_sha256,
    })))
}

fn solve_discrete_tet10_problem_internal(
    problem: &DiscreteTet10Problem,
    mesh: &RenderMesh,
    t0: Instant,
    ctx: &crate::job::JobContext,
    probe_eval: Option<VolumeProbeEval<'_>>,
) -> (
    FemResult,
    Vec<[f64; 3]>,
    LinearSolverStats,
    Option<Tet10MeshCertificationSummary>,
) {
    let e_mpa = problem.youngs_modulus_mpa;
    let nu = problem.poissons_ratio;
    let sy_mpa = problem.yield_strength_mpa;
    let clmax = problem.effective_clmax_mm;
    let mut warnings = problem.warnings.clone();
    let num_nodes = problem.node_coords.len();
    let ndof = num_nodes * 3;

    let t_solve = Instant::now();
    let dmat = elasticity_matrix(e_mpa, nu);
    let Tet10AssembledCsc {
        k_csc,
        rhs,
        elem_gp,
        valid_tets,
        jacobian_cert,
    } = match assemble_tet10_upper_csc(problem, &dmat) {
        Ok(assembled) => assembled,
        Err(msg) => {
            return (
                fail_fem(
                    FemStatus::NotConverged,
                    "Conformal Tet10 (Gmsh)",
                    e_mpa,
                    nu,
                    sy_mpa,
                    mesh.positions.len(),
                    t0,
                    msg,
                    warnings,
                ),
                Vec::new(),
                LinearSolverStats::default(),
                None,
            );
        }
    };

    if valid_tets < problem.tets.len() || !jacobian_cert.all_certified_positive() {
        return (
            fail_fem(
                FemStatus::NotConverged,
                "Conformal Tet10 (Gmsh)",
                e_mpa,
                nu,
                sy_mpa,
                mesh.positions.len(),
                t0,
                format!(
                    "TET10_JACOBIAN_CERT_FAILED: Abbruch — {} von {} Tet10-Elementen nicht ganzheitlich positiv zertifiziert (certified_positive={}, certified_inverted={}, inconclusive={}, min_bernstein_lb={:.3e}).",
                    problem.tets.len() - valid_tets,
                    problem.tets.len(),
                    jacobian_cert.certified_positive_elements,
                    jacobian_cert.certified_inverted_elements,
                    jacobian_cert.inconclusive_elements,
                    jacobian_cert.min_bernstein_lb,
                ),
                warnings,
            ),
            Vec::new(),
            LinearSolverStats::default(),
            Some(jacobian_cert),
        );
    }
    let assembly_ms = t_solve.elapsed().as_secs_f64() * 1000.0;

    let rhs_norm = rhs.iter().map(|v| v * v).sum::<f64>().sqrt();
    if !rhs_norm.is_finite() || rhs_norm < 1e-12 {
        return (
            fail_fem(
                FemStatus::InvalidZeroForce,
                "Conformal Tet10 (Gmsh)",
                e_mpa,
                nu,
                sy_mpa,
                mesh.positions.len(),
                t0,
                "Abbruch: Effektiver Lastvektor ist Null.",
                warnings,
            ),
            Vec::new(),
            LinearSolverStats::default(),
            Some(jacobian_cert),
        );
    }

    let max_iters = ndof.clamp(4000, 16000);
    let (u, mut solver_stats) =
        match solve_sparse_spd_csc_with_telemetry(&k_csc, &rhs, 1e-10, max_iters, ctx) {
            Ok(sol) => sol,
            Err(PcgError::Cancelled(je)) => {
                return (
                    fail_fem(
                        FemStatus::Cancelled,
                        "Conformal Tet10 (Gmsh)",
                        e_mpa,
                        nu,
                        sy_mpa,
                        mesh.positions.len(),
                        t0,
                        je.to_string(),
                        warnings,
                    ),
                    Vec::new(),
                    LinearSolverStats::default(),
                    Some(jacobian_cert),
                );
            }
            Err(PcgError::NotConverged(iters)) => {
                return (
                    fail_fem(
                        FemStatus::NotConverged,
                        "Conformal Tet10 (Gmsh)",
                        e_mpa,
                        nu,
                        sy_mpa,
                        mesh.positions.len(),
                        t0,
                        format!("Tet10-Solver nach {iters} Iterationen nicht konvergiert."),
                        warnings,
                    ),
                    Vec::new(),
                    LinearSolverStats::default(),
                    Some(jacobian_cert),
                );
            }
        };
    let iters = solver_stats.iterations;
    solver_stats.assembly_ms = assembly_ms;
    let t_post = Instant::now();
    let strain_energy_mj: f64 = compute_signed_strain_energy_mj(&rhs, &u);
    if !strain_energy_mj.is_finite() || strain_energy_mj <= 0.0 {
        return (
            fail_fem(
                FemStatus::NotConverged,
                "Conformal Tet10 (Gmsh)",
                e_mpa,
                nu,
                sy_mpa,
                mesh.positions.len(),
                t0,
                format!(
                    "Abbruch: Nicht-positive oder nicht-endliche Verzerrungsenergie (Tet10: U={strain_energy_mj:.4e} mJ <= 0)."
                ),
                warnings,
            ),
            Vec::new(),
            solver_stats,
            Some(jacobian_cert),
        );
    }
    ctx.set_progress(0.85);

    // Recover nodal stress tensors via exact linear Gauss-point extrapolation + volume-weighted
    // tensor averaging across adjacent elements, and integrate global support reactions.
    let sqrt5 = 5.0_f64.sqrt();
    let alpha_gp = (5.0 + 3.0 * sqrt5) / 20.0;
    let beta_gp = (5.0 - sqrt5) / 20.0;
    let inv_ab = 1.0 / (alpha_gp - beta_gp);

    let mut node_sig_sum = vec![[0.0_f64; 6]; num_nodes];
    let mut node_sig_w = vec![0.0_f64; num_nodes];
    let mut elem_gp_sig_and_w: Vec<Option<crate::fem_direct::Tet10GaussStressSample>> =
        Vec::with_capacity(problem.tets.len());
    let mut reaction_force_n = [0.0_f64; 3];
    let mut reaction_moment_n_mm = [0.0_f64; 3];
    let (pivot_r0, l_char_mm) = compute_mesh_pivot_and_lchar(&problem.node_coords);

    for (ti, tet) in problem.tets.iter().enumerate() {
        let Some(ref gp_data) = elem_gp[ti] else {
            elem_gp_sig_and_w.push(None);
            continue;
        };
        let mut ue = [0.0_f64; 30];
        for a in 0..10 {
            ue[3 * a] = u[3 * tet[a]];
            ue[3 * a + 1] = u[3 * tet[a] + 1];
            ue[3 * a + 2] = u[3 * tet[a] + 2];
        }

        let mut gp_sig = [[0.0_f64; 6]; 4];
        let mut gp_w = [0.0_f64; 4];
        let mut elem_vol = 0.0_f64;
        for (g_idx, (bmat, w_vol)) in gp_data.iter().enumerate() {
            elem_vol += *w_vol;
            gp_w[g_idx] = *w_vol;
            let mut eps = [0.0_f64; 6];
            for r_i in 0..6 {
                let mut s = 0.0;
                for c_i in 0..30 {
                    s += bmat[r_i][c_i] * ue[c_i];
                }
                eps[r_i] = s;
            }
            let mut sig = [0.0_f64; 6];
            for r_i in 0..6 {
                let mut s = 0.0;
                for k in 0..6 {
                    s += dmat[r_i][k] * eps[k];
                }
                sig[r_i] = s;
            }
            gp_sig[g_idx] = sig;

            // Internal nodal reactions + moments at fixed DOFs: f_int = sum_gp (w_vol * B^T * sigma)
            for (a, &nid) in tet.iter().enumerate() {
                if problem.fixed_dof[3 * nid] {
                    let mut fnod = [0.0_f64; 3];
                    for (d, fd) in fnod.iter_mut().enumerate() {
                        let col = 3 * a + d;
                        let mut fi = 0.0;
                        for r_i in 0..6 {
                            fi += bmat[r_i][col] * sig[r_i];
                        }
                        *fd = fi * (*w_vol);
                        reaction_force_n[d] += *fd;
                    }
                    let arm = [
                        problem.node_coords[nid][0] - pivot_r0[0],
                        problem.node_coords[nid][1] - pivot_r0[1],
                        problem.node_coords[nid][2] - pivot_r0[2],
                    ];
                    let dm = cross3_fem(arm, fnod);
                    reaction_moment_n_mm[0] += dm[0];
                    reaction_moment_n_mm[1] += dm[1];
                    reaction_moment_n_mm[2] += dm[2];
                }
            }
        }

        // Exact linear extrapolation from 4 Gauss points to the 4 corner nodes & 6 mid-edge nodes
        let mut sig_sum_gp = [0.0_f64; 6];
        for gp in &gp_sig {
            for k in 0..6 {
                sig_sum_gp[k] += gp[k];
            }
        }
        let mut corner_sig = [[0.0_f64; 6]; 4];
        for c_idx in 0..4 {
            let nid = tet[c_idx];
            for k in 0..6 {
                let val = (gp_sig[c_idx][k] - beta_gp * sig_sum_gp[k]) * inv_ab;
                corner_sig[c_idx][k] = val;
                node_sig_sum[nid][k] += val * elem_vol;
            }
            node_sig_w[nid] += elem_vol;
        }
        for (e_idx, &(a, b)) in TET10_EDGE_PAIRS.iter().enumerate() {
            let nid = tet[4 + e_idx];
            for k in 0..6 {
                let val = 0.5 * (corner_sig[a][k] + corner_sig[b][k]);
                node_sig_sum[nid][k] += val * elem_vol;
            }
            node_sig_w[nid] += elem_vol;
        }
        elem_gp_sig_and_w.push(Some((gp_sig, gp_w)));
    }

    let f_app_norm = (problem.applied_force_n[0].powi(2)
        + problem.applied_force_n[1].powi(2)
        + problem.applied_force_n[2].powi(2))
    .sqrt()
    .max(1e-12);
    let eq_err_abs = ((reaction_force_n[0] + problem.applied_force_n[0]).powi(2)
        + (reaction_force_n[1] + problem.applied_force_n[1]).powi(2)
        + (reaction_force_n[2] + problem.applied_force_n[2]).powi(2))
    .sqrt();
    let equilibrium_error_rel = eq_err_abs / f_app_norm;
    let moment_equilibrium_error_rel = compute_moment_equilibrium_error_rel(
        &problem.node_coords,
        &rhs,
        pivot_r0,
        l_char_mm,
        f_app_norm,
        reaction_moment_n_mm,
    );

    let node_sig: Vec<[f64; 6]> = (0..num_nodes)
        .map(|i| {
            if node_sig_w[i] > 1e-14 {
                let inv_w = 1.0 / node_sig_w[i];
                [
                    node_sig_sum[i][0] * inv_w,
                    node_sig_sum[i][1] * inv_w,
                    node_sig_sum[i][2] * inv_w,
                    node_sig_sum[i][3] * inv_w,
                    node_sig_sum[i][4] * inv_w,
                    node_sig_sum[i][5] * inv_w,
                ]
            } else {
                [0.0; 6]
            }
        })
        .collect();
    let node_vm: Vec<f64> = node_sig.iter().map(von_mises_from_tensor).collect();
    let max_vm = node_vm.iter().copied().fold(0.0_f64, f64::max);

    if let Some(pe) = probe_eval {
        *pe.out_vm_mpa = eval_probes_on_tet10_volume(
            pe.probes,
            &problem.node_coords,
            &problem.tets,
            &node_sig,
            clmax,
            pe.surface_tol_mm,
        );
    }

    let mut max_disp = 0.0_f64;
    let mut nodal_displacements_mm = Vec::with_capacity(num_nodes);
    for nid in 0..num_nodes {
        let disp = [u[3 * nid], u[3 * nid + 1], u[3 * nid + 2]];
        nodal_displacements_mm.push(disp);
        let d = (disp[0].powi(2) + disp[1].powi(2) + disp[2].powi(2)).sqrt();
        if d > max_disp {
            max_disp = d;
        }
    }

    let (vertex_von_mises_mpa, vertex_displacements, fallback_vertex_count) =
        map_nodes_to_render_mesh(&problem.node_coords, &node_vm, &u, mesh, clmax * 0.6);
    if fallback_vertex_count > 0 {
        warnings.push(format!(
            "{fallback_vertex_count} CAD-Vertices per globaler Nearest-Node-Suche zugeordnet."
        ));
    }

    let min_safety_factor =
        if max_vm.is_finite() && max_vm > 0.0 && sy_mpa.is_finite() && sy_mpa > 0.0 {
            (sy_mpa / max_vm).min(999.0)
        } else {
            0.0
        };

    let quality = crate::fem_direct::compute_tet10_quality_and_zz_error(
        &problem.node_coords,
        &problem.tets,
        &elem_gp_sig_and_w,
        &node_sig,
        nu,
    );
    warnings.extend(quality.warnings.iter().cloned());
    if !equilibrium_error_rel.is_finite()
        || equilibrium_error_rel > 0.05
        || !moment_equilibrium_error_rel.is_finite()
        || moment_equilibrium_error_rel > 0.05
    {
        return (
            fail_fem(
                FemStatus::NotConverged,
                "Conformal Tet10 (Gmsh)",
                e_mpa,
                nu,
                sy_mpa,
                mesh.positions.len(),
                t0,
                format!(
                    "Abbruch: 6-DOF statisches Gleichgewicht (Tet10) verletzt (Kraft {:.2}%, Moment {:.2}% > 5%).",
                    equilibrium_error_rel * 100.0,
                    moment_equilibrium_error_rel * 100.0
                ),
                warnings,
            ),
            Vec::new(),
            solver_stats,
            Some(jacobian_cert),
        );
    }

    solver_stats.post_ms = t_post.elapsed().as_secs_f64() * 1000.0;
    let solve_ms = t_solve.elapsed().as_secs_f64() * 1000.0;
    let mut res = FemResult {
        status: FemStatus::Valid,
        mesher_used: format!(
            "Conformal Tet10 (Gmsh {} order=2, clmax={clmax:.1} mm)",
            problem.strategy_label
        ),
        num_elements: valid_tets,
        num_nodes,
        num_dofs: ndof,
        cg_iterations: iters,
        converged: true,
        numerical_solve_converged: true,
        youngs_modulus_mpa: e_mpa,
        poissons_ratio: nu,
        yield_strength_mpa: sy_mpa,
        max_displacement_mm: max_disp,
        max_von_mises_mpa: max_vm,
        min_safety_factor,
        strain_energy_mj,
        reaction_force_n,
        equilibrium_error_rel,
        reaction_moment_n_mm,
        moment_equilibrium_error_rel,
        fallback_vertex_count,
        vertex_von_mises_mpa,
        vertex_displacements,
        elapsed_ms: t0.elapsed().as_secs_f64() * 1000.0,
        meshing_ms: problem.meshing_ms,
        solve_ms,
        errors: Vec::new(),
        warnings,
        quality: Some(quality),
        integrity: None,
        physical_validity: FemPhysicalValidityAssessment::default(),
        overall_verdict: crate::verify::OverallEngineeringVerdict::NotVerified,
        safety_release_allowed: false,
    };
    let (mut nbmin, mut nbmax) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
    for p in &problem.node_coords {
        for k in 0..3 {
            nbmin[k] = nbmin[k].min(p[k]);
            nbmax[k] = nbmax[k].max(p[k]);
        }
    }
    let ndx = (nbmax[0] - nbmin[0]).abs();
    let ndy = (nbmax[1] - nbmin[1]).abs();
    let ndz = (nbmax[2] - nbmin[2]).abs();
    let n_char = ndx.max(ndy).max(ndz);
    let n_min = [ndx, ndy, ndz]
        .into_iter()
        .filter(|v| v.is_finite() && *v > 1e-6)
        .fold(f64::INFINITY, f64::min);
    res.finalize_physical_validity_from_spans(
        n_char,
        if n_min.is_finite() { n_min } else { n_char },
        false,
        Some(&jacobian_cert),
    );
    (
        res,
        nodal_displacements_mm,
        solver_stats,
        Some(jacobian_cert),
    )
}

/// Builds a single-pass [`DiscreteTet10Problem`] by running Gmsh ONCE on `solid` and assembling
/// the exact Tet10 volume nodes, connectivity, fixed DOFs, consistent quadratic Tri6 load vector
/// `rhs`, and their SHA-256 digests (`volume_mesh_sha256`, `discrete_bc_sha256`).
pub fn build_discrete_tet10_problem(
    solid: &BrepSolid,
    mesh: &RenderMesh,
    mass_props: &MassProperties,
    config: &FemConfig,
    registry: Option<&crate::tnp::TnpRegistry>,
    clmax_override_mm: Option<f64>,
    ctx: &crate::job::JobContext,
) -> Result<DiscreteTet10Problem, String> {
    verify_solid_matches_mesh_and_mass_props(solid, mesh, mass_props)?;
    let resolved_cfg = resolve_fem_boundaries(config, mesh, registry)?;
    let gmsh_bin = find_gmsh_binary().ok_or_else(|| {
        "Gmsh nicht gefunden (GMSH_BIN oder PATH pruefen) — Tet10-Netz nicht verfuegbar."
            .to_string()
    })?;
    let t0 = Instant::now();
    match build_discrete_tet10_problem_internal(
        &gmsh_bin,
        solid,
        mesh,
        mass_props,
        &resolved_cfg,
        clmax_override_mm,
        t0,
        ctx,
    )? {
        Tet10BuildOutcome::Ready(prob) => Ok(*prob),
        Tet10BuildOutcome::FailedResult(fr) => Err(format!(
            "Tet10-Diskretisierung fehlgeschlagen ({:?}): {}",
            fr.status,
            fr.errors.join(" | ")
        )),
    }
}

/// Solves a pre-built [`DiscreteTet10Problem`] with Hainbuch's built-in Tet10 PCG solver without
/// re-invoking Gmsh, returning both the [`FemResult`] and raw 3D volume nodal displacements.
pub fn solve_discrete_tet10_problem(
    problem: &DiscreteTet10Problem,
    mesh: &RenderMesh,
    ctx: &crate::job::JobContext,
) -> Result<DiscreteTet10Solution, String> {
    let live_mesh_sha256 = mesh.complete_geometry_sha256()?;
    if live_mesh_sha256 != problem.source_mesh_geometry_sha256 {
        return Err(
            "Pre-Solve-Konsistenzfehler: Uebergebenes RenderMesh stimmt nicht mit dem beim Aufbau des DiscreteTet10Problem verifizierten Mesh ueberein."
                .into(),
        );
    }
    let t0 = Instant::now();
    let (result, nodal_displacements_mm, solver_stats, _tet10_cert) =
        solve_discrete_tet10_problem_internal(problem, mesh, t0, ctx, None);
    if result.status != FemStatus::Valid {
        return Err(format!(
            "Tet10-Solve fehlgeschlagen ({:?}): {}",
            result.status,
            result.errors.join(" | ")
        ));
    }
    Ok(DiscreteTet10Solution {
        result,
        nodal_displacements_mm,
        volume_mesh_sha256: problem.volume_mesh_sha256.clone(),
        discrete_bc_sha256: problem.discrete_bc_sha256.clone(),
        solver_stats,
    })
}

/// Exports a [`DiscreteTet10Problem`] directly to a CalculiX `C3D10` `.inp` deck representing the
/// same discrete problem (volume nodes, element connectivity mapped from Gmsh MSH2 type-11 to
/// positively oriented CalculiX `C3D10`, per-DOF `*BOUNDARY` constraints from `problem.fixed_dof`,
/// per-DOF `*CLOAD` forces from `problem.rhs`, and `*NODE FILE` / `*NODE PRINT` (`U`, `RF`)).
///
/// Coordinates and nodal loads are serialized at `{:.11e}` precision to stay within CalculiX's
/// 20-character Fortran field width (numerically equivalent to ~11–12 significant digits rather
/// than IEEE-754 bit-identical). Header SHA-256 comments record Hainbuch export provenance and
/// are not independently recomputed by CalculiX.
pub fn export_discrete_tet10_to_calculix_inp(
    problem: &DiscreteTet10Problem,
) -> Result<String, String> {
    let num_nodes = problem.node_coords.len();
    let ndof = num_nodes * 3;
    if problem.fixed_dof.len() != ndof || problem.rhs.len() != ndof {
        return Err("Inkonsistente DiscreteTet10Problem-Vektorlaengen.".into());
    }
    if problem.tets.is_empty() || num_nodes < 10 {
        return Err(
            "Leeres DiscreteTet10Problem kann nicht nach CalculiX exportiert werden.".into(),
        );
    }

    let mut out = String::with_capacity(num_nodes * 56 + problem.tets.len() * 72 + 1024);
    let _ = writeln!(out, "** HAINBUCH CAD exact same-mesh C3D10 export");
    let _ = writeln!(
        out,
        "** volume_mesh_sha256 = {}",
        problem.volume_mesh_sha256
    );
    let _ = writeln!(
        out,
        "** discrete_bc_sha256 = {}",
        problem.discrete_bc_sha256
    );
    let _ = writeln!(out, "*NODE, NSET=NALL");
    for (idx, p) in problem.node_coords.iter().enumerate() {
        let _ = writeln!(
            out,
            "{}, {:.11e}, {:.11e}, {:.11e}",
            idx + 1,
            p[0],
            p[1],
            p[2]
        );
    }

    let _ = writeln!(out, "*ELEMENT, TYPE=C3D10, ELSET=EALL");
    for (ei, tet) in problem.tets.iter().enumerate() {
        let p0 = problem.node_coords[tet[0]];
        let p1 = problem.node_coords[tet[1]];
        let p2 = problem.node_coords[tet[2]];
        let p3 = problem.node_coords[tet[3]];
        let e1 = [p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]];
        let e2 = [p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2]];
        let e3 = [p3[0] - p0[0], p3[1] - p0[1], p3[2] - p0[2]];
        let det = e1[0] * (e2[1] * e3[2] - e2[2] * e3[1]) - e1[1] * (e2[0] * e3[2] - e2[2] * e3[0])
            + e1[2] * (e2[0] * e3[1] - e2[1] * e3[0]);
        // Gmsh MSH2 type-11 mid-edges: 4=(0,1), 5=(1,2), 6=(0,2), 7=(0,3), 8=(2,3), 9=(1,3).
        // CalculiX C3D10 requires positive volume and mid-edges: 5=(1,2), 6=(2,3), 7=(1,3), 8=(1,4), 9=(2,4), 10=(3,4).
        let ccx = if det >= 0.0 {
            [
                tet[0] + 1,
                tet[1] + 1,
                tet[2] + 1,
                tet[3] + 1,
                tet[4] + 1,
                tet[5] + 1,
                tet[6] + 1,
                tet[7] + 1,
                tet[9] + 1,
                tet[8] + 1,
            ]
        } else {
            // Swap corners 1 <-> 2 to flip orientation to positive Jacobian
            [
                tet[0] + 1,
                tet[2] + 1,
                tet[1] + 1,
                tet[3] + 1,
                tet[6] + 1,
                tet[5] + 1,
                tet[4] + 1,
                tet[7] + 1,
                tet[8] + 1,
                tet[9] + 1,
            ]
        };
        let _ = writeln!(
            out,
            "{}, {}, {}, {}, {}, {}, {}, {}, {},\n {}, {}",
            ei + 1,
            ccx[0],
            ccx[1],
            ccx[2],
            ccx[3],
            ccx[4],
            ccx[5],
            ccx[6],
            ccx[7],
            ccx[8],
            ccx[9]
        );
    }

    let _ = writeln!(out, "*MATERIAL, NAME=MAT1");
    let _ = writeln!(out, "*ELASTIC");
    let _ = writeln!(
        out,
        "{:.11e}, {:.11e}",
        problem.youngs_modulus_mpa, problem.poissons_ratio
    );
    let _ = writeln!(out, "*SOLID SECTION, ELSET=EALL, MATERIAL=MAT1");

    let mut fixed_nodes: Vec<usize> = Vec::new();
    for nid in 0..num_nodes {
        if problem.fixed_dof[3 * nid]
            || problem.fixed_dof[3 * nid + 1]
            || problem.fixed_dof[3 * nid + 2]
        {
            fixed_nodes.push(nid + 1);
        }
    }
    let _ = writeln!(out, "*NSET, NSET=N_FIX");
    for chunk in fixed_nodes.chunks(12) {
        let line: Vec<String> = chunk.iter().map(ToString::to_string).collect();
        let _ = writeln!(out, "{}", line.join(", "));
    }

    let _ = writeln!(out, "*BOUNDARY");
    for nid in 0..num_nodes {
        for d in 0..3 {
            if problem.fixed_dof[3 * nid + d] {
                let _ = writeln!(out, "{}, {}, {}, 0.0", nid + 1, d + 1, d + 1);
            }
        }
    }

    let _ = writeln!(out, "*STEP");
    let _ = writeln!(out, "*STATIC");
    let _ = writeln!(out, "*CLOAD");
    for nid in 0..num_nodes {
        for d in 0..3 {
            let f = problem.rhs[3 * nid + d];
            if f != 0.0 {
                let _ = writeln!(out, "{}, {}, {:.11e}", nid + 1, d + 1, f);
            }
        }
    }
    let _ = writeln!(out, "*NODE FILE, NSET=NALL");
    let _ = writeln!(out, "U");
    let _ = writeln!(out, "*EL FILE");
    let _ = writeln!(out, "S");
    let _ = writeln!(out, "*NODE PRINT, NSET=N_FIX, TOTALS=ONLY");
    let _ = writeln!(out, "RF");
    let _ = writeln!(out, "*END STEP");
    Ok(out)
}

/// Exports the exact nodes and quadratic Tet10 connectivity of a [`DiscreteTet10Problem`]
/// (or post-repair Tet10 volume mesh) to Gmsh MSH 2.2 ASCII format (element type `11`) at full
/// IEEE-754 `f64` round-trip precision (`{:.17e}`) for independent verification via live `gmsh`
/// (`Plugin(AnalyseMeshQuality)` / `minDetJac`).
pub fn export_discrete_tet10_to_gmsh_msh2(
    problem: &DiscreteTet10Problem,
) -> Result<String, String> {
    export_tet10_mesh_to_gmsh_msh2(&problem.node_coords, &problem.tets)
}

/// Exports raw Tet10 node coordinates and Gmsh MSH2 type-11 connectivity to Gmsh MSH 2.2 ASCII
/// format at full `{:.17e}` precision.
pub fn export_tet10_mesh_to_gmsh_msh2(
    node_coords: &[[f64; 3]],
    tets: &[[usize; 10]],
) -> Result<String, String> {
    if tets.is_empty() || node_coords.len() < 10 {
        return Err("Leeres Tet10-Netz kann nicht als Gmsh MSH2 exportiert werden.".into());
    }
    let mut out = String::with_capacity(node_coords.len() * 72 + tets.len() * 84 + 128);
    let _ = writeln!(out, "$MeshFormat");
    let _ = writeln!(out, "2.2 0 8");
    let _ = writeln!(out, "$EndMeshFormat");
    let _ = writeln!(out, "$Nodes");
    let _ = writeln!(out, "{}", node_coords.len());
    for (idx, p) in node_coords.iter().enumerate() {
        if !p[0].is_finite() || !p[1].is_finite() || !p[2].is_finite() {
            return Err(format!(
                "Nicht-endliche Knoten-Koordinate bei Index {idx} beim MSH2-Export."
            ));
        }
        let _ = writeln!(out, "{} {:.17e} {:.17e} {:.17e}", idx + 1, p[0], p[1], p[2]);
    }
    let _ = writeln!(out, "$EndNodes");
    let _ = writeln!(out, "$Elements");
    let _ = writeln!(out, "{}", tets.len());
    for (ei, tet) in tets.iter().enumerate() {
        if tet.iter().any(|&nid| nid >= node_coords.len()) {
            return Err(format!(
                "Ungueltiger Knotenindex in Tet10-Element {ei} beim MSH2-Export."
            ));
        }
        let _ = writeln!(
            out,
            "{} 11 2 1 1 {} {} {} {} {} {} {} {} {} {}",
            ei + 1,
            tet[0] + 1,
            tet[1] + 1,
            tet[2] + 1,
            tet[3] + 1,
            tet[4] + 1,
            tet[5] + 1,
            tet[6] + 1,
            tet[7] + 1,
            tet[8] + 1,
            tet[9] + 1
        );
    }
    let _ = writeln!(out, "$EndElements");
    Ok(out)
}

#[allow(clippy::too_many_arguments)]
fn run_conformal_tet10_gmsh(
    gmsh_bin: &Path,
    solid: &BrepSolid,
    mesh: &RenderMesh,
    mass_props: &MassProperties,
    config: &FemConfig,
    t0: Instant,
    ctx: &crate::job::JobContext,
    discrete_out: &mut Option<DiscreteSolveProof>,
    probe_eval: Option<VolumeProbeEval<'_>>,
) -> Result<FemResult, String> {
    let problem = match build_discrete_tet10_problem_internal(
        gmsh_bin, solid, mesh, mass_props, config, None, t0, ctx,
    )? {
        Tet10BuildOutcome::Ready(p) => *p,
        Tet10BuildOutcome::FailedResult(fr) => return Ok(*fr),
    };
    let (res, _nodal_disp, _stats, tet10_cert) =
        solve_discrete_tet10_problem_internal(&problem, mesh, t0, ctx, probe_eval);
    *discrete_out = Some(DiscreteSolveProof {
        volume_mesh_sha256: problem.volume_mesh_sha256.clone(),
        discrete_bc_sha256: problem.discrete_bc_sha256.clone(),
        tet10_jacobian_cert: tet10_cert,
    });
    Ok(res)
}

/// Runs a fail-safe standalone exploratory 3D linear-elastic FEM simulation (Conformal Tet4/Tet10
/// via Gmsh or Voxel Hex8). Produces a Schema v3 integrity-sealed result (`model_revision_sha256 = None`)
/// that is strictly exploratory and NEVER eligible for Evidence Graph attachment or release.
///
/// For release-eligible document-bound FEM, use [`run_fem_analysis_for_document`] or
/// [`run_fem_analysis_on_snapshot`].
pub fn run_fem_analysis(
    solid: &BrepSolid,
    mesh: &RenderMesh,
    mass_props: &MassProperties,
    config: &FemConfig,
) -> FemResult {
    run_fem_analysis_internal_bound(
        solid,
        mesh,
        mass_props,
        config,
        None,
        None,
        None,
        &crate::job::JobContext::new(),
    )
}

/// Runs standalone exploratory 3D linear-elastic FEM resolving persistent TNP [`BoundaryReference`]
/// entries via `registry` and honoring [`crate::job::JobContext`].
///
/// Produces a Schema v3 integrity-sealed exploratory result (`model_revision_sha256 = None`) that
/// verifies `solid` against `mass_props` pre-solve and binds `brep_solid_sha256`, `volume_mesh_sha256`,
/// and `discrete_bc_sha256`, but is NEVER release-eligible in `EngineeringEvidenceGraph`.
pub fn run_fem_analysis_with_tnp(
    solid: &BrepSolid,
    mesh: &RenderMesh,
    mass_props: &MassProperties,
    config: &FemConfig,
    registry: Option<&crate::tnp::TnpRegistry>,
    ctx: &crate::job::JobContext,
) -> FemResult {
    run_fem_analysis_internal_bound(solid, mesh, mass_props, config, registry, None, None, ctx)
}

/// Module-private bound solver implementation. External callers MUST pass a coupled immutable
/// [`FemSolveSnapshot`] via [`run_fem_analysis_on_snapshot`] or `(doc, rebuild)` via
/// [`run_fem_analysis_for_document`] so a foreign `BrepSolid` can never be paired with another
/// document's `FemModelBindingContext`.
#[allow(clippy::too_many_arguments)]
fn run_fem_analysis_internal_bound(
    solid: &BrepSolid,
    mesh: &RenderMesh,
    mass_props: &MassProperties,
    config: &FemConfig,
    registry: Option<&crate::tnp::TnpRegistry>,
    binding: Option<&FemModelBindingContext>,
    explicit_provenance: Option<&hainbuch_kernel::TessellationProvenance>,
    ctx: &crate::job::JobContext,
) -> FemResult {
    let t0 = Instant::now();
    if let Err(je) = ctx.check() {
        return fail_fem(
            FemStatus::Cancelled,
            "Pre-Check",
            config.material.youngs_modulus_mpa(),
            config.material.poissons_ratio(),
            config.material.yield_strength_mpa(),
            mesh.positions.len(),
            t0,
            je.to_string(),
            Vec::new(),
        );
    }
    let presolve_proof = match capture_presolve_fem_proof(
        solid,
        mesh,
        mass_props,
        config,
        registry,
        binding,
        explicit_provenance,
    ) {
        Ok(p) => p,
        Err(msg) => {
            return fail_fem(
                FemStatus::InvalidBoundaryReference,
                "Pre-Solve Binding Check",
                config.material.youngs_modulus_mpa(),
                config.material.poissons_ratio(),
                config.material.yield_strength_mpa(),
                mesh.positions.len(),
                t0,
                msg,
                Vec::new(),
            );
        }
    };
    let mut discrete_proof = None;
    let mut res = run_fem_analysis_with_tnp_inner(
        solid,
        mesh,
        mass_props,
        config,
        registry,
        ctx,
        &mut discrete_proof,
        None,
    );
    res.finalize_physical_validity(
        mass_props,
        binding.is_some(),
        discrete_proof
            .as_ref()
            .and_then(|d| d.tet10_jacobian_cert.as_ref()),
    );
    res.seal_integrity_from_presolve(presolve_proof, discrete_proof);
    res
}

/// Authoritative snapshot-bound FEM entry point for background workers, Web CAD, and MCP sessions:
/// solves ONLY the coupled deep-copied `BrepSolid`, `RenderMesh`, `MassProperties`, and
/// `TnpRegistry` frozen inside `snapshot`, enforcing `config.material == snapshot.material()`.
pub fn run_fem_analysis_on_snapshot(
    snapshot: &FemSolveSnapshot,
    config: &FemConfig,
    ctx: &crate::job::JobContext,
) -> Result<FemResult, String> {
    if config.material != snapshot.material {
        return Err(format!(
            "Werkstoff-Mismatch vor FEM-Solve: FemConfig.material={:?} stimmt nicht mit Snapshot.material={:?} ueberein.",
            config.material, snapshot.material
        ));
    }
    if let Some(ref prov) = snapshot.tessellation_provenance {
        prov.verify_against(&snapshot.solid, &snapshot.mesh)?;
    }
    Ok(run_fem_analysis_internal_bound(
        &snapshot.solid,
        &snapshot.mesh,
        &snapshot.mass_props,
        config,
        Some(&snapshot.tnp_registry),
        Some(&snapshot.binding),
        snapshot.tessellation_provenance.as_deref(),
        ctx,
    ))
}

/// Authoritative document-bound FEM entry point: captures an immutable [`FemSolveSnapshot`]
/// directly from `(doc, rebuild)` BEFORE solving, enforces `config.material == doc.material` and
/// `!rebuild.geometry_stale`, runs the solver on the coupled snapshot, and seals the Schema v3
/// [`FemIntegrityCertificate`] required for Evidence Graph attachment and release gates.
pub fn run_fem_analysis_for_document(
    doc: &crate::document::PartDocument,
    rebuild: &crate::eval::RebuildOutput,
    config: &FemConfig,
    ctx: &crate::job::JobContext,
) -> Result<FemResult, String> {
    ensure_verified_document_material(doc, "Static-FEM")?;
    if config.material != doc.material {
        return Err(format!(
            "Werkstoff-Mismatch vor FEM-Solve: FemConfig.material={:?} stimmt nicht mit PartDocument.material={:?} ueberein.",
            config.material, doc.material
        ));
    }
    let snapshot = FemSolveSnapshot::capture(doc, rebuild)?;
    run_fem_analysis_on_snapshot(&snapshot, config, ctx)
}

#[allow(clippy::too_many_arguments)]
fn run_fem_analysis_with_tnp_inner(
    solid: &BrepSolid,
    mesh: &RenderMesh,
    mass_props: &MassProperties,
    config: &FemConfig,
    registry: Option<&crate::tnp::TnpRegistry>,
    ctx: &crate::job::JobContext,
    discrete_out: &mut Option<DiscreteSolveProof>,
    probe_eval: Option<VolumeProbeEval<'_>>,
) -> FemResult {
    let t0 = Instant::now();
    let e_mpa = config.material.youngs_modulus_mpa();
    let nu = config.material.poissons_ratio();
    let sy_mpa = config.material.yield_strength_mpa();
    let mut warnings = Vec::new();

    if let Err(je) = ctx.check() {
        return fail_fem(
            FemStatus::Cancelled,
            "Pre-Check",
            e_mpa,
            nu,
            sy_mpa,
            mesh.positions.len(),
            t0,
            je.to_string(),
            warnings,
        );
    }

    let resolved_cfg = match resolve_fem_boundaries(config, mesh, registry) {
        Ok(c) => c,
        Err(msg) => {
            return fail_fem(
                FemStatus::InvalidBoundaryReference,
                "TNP Boundary Check",
                e_mpa,
                nu,
                sy_mpa,
                mesh.positions.len(),
                t0,
                msg,
                warnings,
            );
        }
    };
    let config = &resolved_cfg;

    // Fail-safe pre-check: force magnitude must be strictly non-zero
    let f_mag =
        (config.force_n[0].powi(2) + config.force_n[1].powi(2) + config.force_n[2].powi(2)).sqrt();
    if !f_mag.is_finite() || f_mag < 1e-6 {
        return fail_fem(
            FemStatus::InvalidZeroForce,
            "Pre-Check",
            e_mpa,
            nu,
            sy_mpa,
            mesh.positions.len(),
            t0,
            "Abbruch: Kraftvektor ist Null (||F|| < 1e-6 N) — bitte gültige Last eingeben.",
            warnings,
        );
    }
    let using_face_bcs = !config.fixed_face_ids.is_empty() || !config.load_face_ids.is_empty();
    if !using_face_bcs && config.fixed_side == config.load_side {
        return fail_fem(
            FemStatus::InvalidNoLoadNodes,
            "Pre-Check",
            e_mpa,
            nu,
            sy_mpa,
            mesh.positions.len(),
            t0,
            "Abbruch: Lager- und Lastfläche sind identisch — keine freien Lastknoten möglich.",
            warnings,
        );
    }

    // Try conformal 3D tetrahedral meshing via Gmsh when configured
    let mut probe_eval = probe_eval;
    match config.mesher {
        FemMesherKind::ConformalTet10Gmsh => match find_gmsh_binary() {
            Some(bin) => {
                match run_conformal_tet10_gmsh(
                    &bin,
                    solid,
                    mesh,
                    mass_props,
                    config,
                    t0,
                    ctx,
                    discrete_out,
                    probe_eval.take(),
                ) {
                    Ok(res) => {
                        ctx.set_progress(1.0);
                        return res;
                    }
                    Err(e) if e.starts_with("CANCELLED:") || ctx.is_cancelled() => {
                        return fail_fem(
                            FemStatus::Cancelled,
                            "Conformal Tet10 (Gmsh)",
                            e_mpa,
                            nu,
                            sy_mpa,
                            mesh.positions.len(),
                            t0,
                            e,
                            warnings,
                        );
                    }
                    Err(e) => {
                        return fail_fem(
                            FemStatus::MeshingFailed,
                            "Conformal Tet10 (Gmsh)",
                            e_mpa,
                            nu,
                            sy_mpa,
                            mesh.positions.len(),
                            t0,
                            e,
                            warnings,
                        );
                    }
                }
            }
            None => {
                return fail_fem(
                    FemStatus::MeshingFailed,
                    "Conformal Tet10 (Gmsh)",
                    e_mpa,
                    nu,
                    sy_mpa,
                    mesh.positions.len(),
                    t0,
                    gmsh_unavailable_diagnostic("Tet10-Netz"),
                    warnings,
                );
            }
        },
        FemMesherKind::ConformalTet4Gmsh => match find_gmsh_binary() {
            Some(bin) => {
                match run_conformal_tet4_gmsh(
                    &bin,
                    solid,
                    mesh,
                    mass_props,
                    config,
                    t0,
                    ctx,
                    discrete_out,
                    probe_eval.take(),
                ) {
                    Ok(res) => {
                        ctx.set_progress(1.0);
                        return res;
                    }
                    Err(e) if e.starts_with("CANCELLED:") || ctx.is_cancelled() => {
                        return fail_fem(
                            FemStatus::Cancelled,
                            "Conformal Tet4 (Gmsh)",
                            e_mpa,
                            nu,
                            sy_mpa,
                            mesh.positions.len(),
                            t0,
                            e,
                            warnings,
                        );
                    }
                    Err(e) => {
                        return fail_fem(
                            FemStatus::MeshingFailed,
                            "Conformal Tet4 (Gmsh)",
                            e_mpa,
                            nu,
                            sy_mpa,
                            mesh.positions.len(),
                            t0,
                            e,
                            warnings,
                        );
                    }
                }
            }
            None => {
                return fail_fem(
                    FemStatus::MeshingFailed,
                    "Conformal Tet4 (Gmsh)",
                    e_mpa,
                    nu,
                    sy_mpa,
                    mesh.positions.len(),
                    t0,
                    gmsh_unavailable_diagnostic("konformes Tetraedernetz"),
                    warnings,
                );
            }
        },
        FemMesherKind::AutoConformalTet4 => {
            if let Some(bin) = find_gmsh_binary() {
                let mut auto_probe_out = Vec::new();
                let auto_pe = probe_eval.as_ref().map(|pe| VolumeProbeEval {
                    probes: pe.probes,
                    surface_tol_mm: pe.surface_tol_mm,
                    out_vm_mpa: &mut auto_probe_out,
                });
                match run_conformal_tet4_gmsh(
                    &bin,
                    solid,
                    mesh,
                    mass_props,
                    config,
                    t0,
                    ctx,
                    discrete_out,
                    auto_pe,
                ) {
                    Ok(res) => {
                        if let Some(pe) = probe_eval.take() {
                            *pe.out_vm_mpa = auto_probe_out;
                        }
                        ctx.set_progress(1.0);
                        return res;
                    }
                    Err(e) if e.starts_with("CANCELLED:") || ctx.is_cancelled() => {
                        return fail_fem(
                            FemStatus::Cancelled,
                            "Conformal Tet4 (Gmsh)",
                            e_mpa,
                            nu,
                            sy_mpa,
                            mesh.positions.len(),
                            t0,
                            e,
                            warnings,
                        );
                    }
                    Err(e) => {
                        warnings.push(format!(
                            "Gmsh Tet4 fehlgeschlagen ({e}) — Fallback auf Voxel-Hex8."
                        ));
                    }
                }
            } else {
                warnings.push("Hinweis: Gmsh nicht installiert — es wird die Voxel-Hex8-Näherung genutzt (nicht konturkonform an Rundungen).".into());
            }
        }
        FemMesherKind::VoxelHex8 => {
            warnings.push("Hinweis: Voxel-Hex8-Näherung aktiv (achsenparallele Gitterzellen, nicht konturkonform an Rundungen).".into());
        }
    }

    if let Err(je) = ctx.check() {
        return fail_fem(
            FemStatus::Cancelled,
            "Voxel Hex8",
            e_mpa,
            nu,
            sy_mpa,
            mesh.positions.len(),
            t0,
            je.to_string(),
            warnings,
        );
    }

    let t_mesh = Instant::now();
    let bmin = mass_props.bbox_min;
    let bmax = mass_props.bbox_max;
    let span = [
        (bmax[0] - bmin[0]).max(1e-3),
        (bmax[1] - bmin[1]).max(1e-3),
        (bmax[2] - bmin[2]).max(1e-3),
    ];
    let [nx, ny, nz] = compute_adaptive_hex8_grid(span, config.grid_resolution);
    let hx = span[0] / nx as f64;
    let hy = span[1] / ny as f64;
    let hz = span[2] / nz as f64;

    // 1. Sample voxel centers and classify via OpenCASCADE BRepClass3d_SolidClassifier
    let mut centers = Vec::with_capacity(nx * ny * nz);
    for ix in 0..nx {
        for iy in 0..ny {
            for iz in 0..nz {
                centers.push([
                    bmin[0] + (ix as f64 + 0.5) * hx,
                    bmin[1] + (iy as f64 + 0.5) * hy,
                    bmin[2] + (iz as f64 + 0.5) * hz,
                ]);
            }
        }
    }
    let inside = solid.classify_points_in_solid(&centers);
    if inside.len() != centers.len() {
        return fail_fem(
            FemStatus::InvalidEmptyMesh,
            "Voxel Hex8",
            e_mpa,
            nu,
            sy_mpa,
            mesh.positions.len(),
            t0,
            "Abbruch: OCCT-Punktklassifizierung lieferte inkonsistente Voxel-Anzahl.",
            warnings,
        );
    }
    let mut raw_elems: Vec<[usize; 3]> = Vec::new();
    let mut idx = 0;
    for ix in 0..nx {
        for iy in 0..ny {
            for iz in 0..nz {
                if inside[idx] {
                    raw_elems.push([ix, iy, iz]);
                }
                idx += 1;
            }
        }
    }

    if raw_elems.is_empty() {
        return fail_fem(
            FemStatus::InvalidEmptyMesh,
            "Voxel Hex8",
            e_mpa,
            nu,
            sy_mpa,
            mesh.positions.len(),
            t0,
            "Abbruch: Keine gültigen Volumenelemente im Bauteil erkannt.",
            warnings,
        );
    }

    // 2. Keep only the connected component(s) that touch the fixed boundary to avoid singular rigid modes
    let elem_grid_idx = |ix: usize, iy: usize, iz: usize| (ix * ny + iy) * nz + iz;
    let mut elem_present = vec![false; nx * ny * nz];
    for &[ix, iy, iz] in &raw_elems {
        elem_present[elem_grid_idx(ix, iy, iz)] = true;
    }

    // Compute actual active bounds of classified voxels
    let mut amin = [f64::INFINITY; 3];
    let mut amax = [f64::NEG_INFINITY; 3];
    for &[ix, iy, iz] in &raw_elems {
        for o in HEX_OFFSETS {
            let p = [
                bmin[0] + (ix + o[0]) as f64 * hx,
                bmin[1] + (iy + o[1]) as f64 * hy,
                bmin[2] + (iz + o[2]) as f64 * hz,
            ];
            for k in 0..3 {
                amin[k] = amin[k].min(p[k]);
                amax[k] = amax[k].max(p[k]);
            }
        }
    }
    let btol = [hx * 0.55, hy * 0.55, hz * 0.55];

    let mut visited = vec![false; nx * ny * nz];
    let mut queue = VecDeque::new();
    let raw_centers: Vec<[f64; 3]> = raw_elems
        .iter()
        .map(|&[ix, iy, iz]| {
            [
                bmin[0] + (ix as f64 + 0.5) * hx,
                bmin[1] + (iy as f64 + 0.5) * hy,
                bmin[2] + (iz as f64 + 0.5) * hz,
            ]
        })
        .collect();
    let seed_tol = hx.max(hy).max(hz) * 1.15;
    let seed_mask = if !config.fixed_face_ids.is_empty() {
        select_nodes_on_brep_faces(&raw_centers, mesh, &config.fixed_face_ids, seed_tol)
    } else {
        raw_centers
            .iter()
            .map(|&c| {
                side_matches(
                    config.fixed_side,
                    c,
                    amin,
                    amax,
                    [hx * 1.05, hy * 1.05, hz * 1.05],
                )
            })
            .collect()
    };
    for (idx_e, &[ix, iy, iz]) in raw_elems.iter().enumerate() {
        if seed_mask[idx_e] {
            let gi = elem_grid_idx(ix, iy, iz);
            if !visited[gi] {
                visited[gi] = true;
                queue.push_back([ix, iy, iz]);
            }
        }
    }
    while let Some([ix, iy, iz]) = queue.pop_front() {
        let nbrs = [
            (ix.wrapping_sub(1), iy, iz),
            (ix + 1, iy, iz),
            (ix, iy.wrapping_sub(1), iz),
            (ix, iy + 1, iz),
            (ix, iy, iz.wrapping_sub(1)),
            (ix, iy, iz + 1),
        ];
        for (jx, jy, jz) in nbrs {
            if jx < nx && jy < ny && jz < nz {
                let gi = elem_grid_idx(jx, jy, jz);
                if elem_present[gi] && !visited[gi] {
                    visited[gi] = true;
                    queue.push_back([jx, jy, jz]);
                }
            }
        }
    }

    let elems: Vec<[usize; 3]> = raw_elems
        .into_iter()
        .filter(|&[ix, iy, iz]| visited[elem_grid_idx(ix, iy, iz)])
        .collect();
    if elems.is_empty() {
        return fail_fem(
            FemStatus::InvalidNoFixedNodes,
            "Voxel Hex8",
            e_mpa,
            nu,
            sy_mpa,
            mesh.positions.len(),
            t0,
            "Abbruch: Lagerfläche hat keine verbundenen Volumenelemente.",
            warnings,
        );
    }

    // 3. Index unique mesh nodes
    let mut node_map: HashMap<(usize, usize, usize), usize> = HashMap::new();
    let mut node_coords: Vec<[f64; 3]> = Vec::new();
    let mut elem_nodes: Vec<[usize; 8]> = Vec::with_capacity(elems.len());
    for &[ix, iy, iz] in &elems {
        let mut en = [0usize; 8];
        for (a, o) in HEX_OFFSETS.iter().enumerate() {
            let key = (ix + o[0], iy + o[1], iz + o[2]);
            let nid = *node_map.entry(key).or_insert_with(|| {
                let id = node_coords.len();
                node_coords.push([
                    bmin[0] + key.0 as f64 * hx,
                    bmin[1] + key.1 as f64 * hy,
                    bmin[2] + key.2 as f64 * hz,
                ]);
                id
            });
            en[a] = nid;
        }
        elem_nodes.push(en);
    }

    let num_nodes = node_coords.len();
    let ndof = num_nodes * 3;
    let actual_bytes = estimate_actual_fem_solver_bytes(ndof, elem_nodes.len(), 8);
    if let Err(msg) = ctx.check_mesh_budget(ndof, actual_bytes) {
        return fail_fem(
            FemStatus::ResourceBudgetExceeded,
            "Voxel Hex8",
            e_mpa,
            nu,
            sy_mpa,
            mesh.positions.len(),
            t0,
            msg,
            warnings,
        );
    }
    amin = [f64::INFINITY; 3];
    amax = [f64::NEG_INFINITY; 3];
    for p in &node_coords {
        for k in 0..3 {
            amin[k] = amin[k].min(p[k]);
            amax[k] = amax[k].max(p[k]);
        }
    }

    // 4. Identify fixed (Dirichlet) nodes and area-weighted loaded (Neumann) face nodes
    let mut face_tol = compute_scaled_face_tol((hx.max(hy).max(hz) * 0.65).max(0.5), amin, amax);
    let fixed_mask = if !config.fixed_face_ids.is_empty() {
        select_nodes_on_brep_faces(&node_coords, mesh, &config.fixed_face_ids, face_tol)
    } else {
        node_coords
            .iter()
            .map(|&p| side_matches(config.fixed_side, p, amin, amax, btol))
            .collect()
    };

    let mut fixed_dof = vec![false; ndof];
    let mut fixed_node_count = 0usize;
    for (nid, &is_fix) in fixed_mask.iter().enumerate() {
        if is_fix {
            fixed_dof[3 * nid] = true;
            fixed_dof[3 * nid + 1] = true;
            fixed_dof[3 * nid + 2] = true;
            fixed_node_count += 1;
        }
    }
    if fixed_node_count == 0 {
        return fail_fem(
            FemStatus::InvalidNoFixedNodes,
            "Voxel Hex8",
            e_mpa,
            nu,
            sy_mpa,
            mesh.positions.len(),
            t0,
            "Abbruch: Keine Lagerknoten auf gewählter Fixierfläche gefunden.",
            warnings,
        );
    }
    let bbox_diag =
        ((amax[0] - amin[0]).powi(2) + (amax[1] - amin[1]).powi(2) + (amax[2] - amin[2]).powi(2))
            .sqrt();
    if fixed_node_count < 3 || !fixed_nodes_are_non_collinear(&node_coords, &fixed_dof, bbox_diag) {
        let msg = if fixed_node_count < 3 {
            format!("Abbruch: Unzureichende Lagerung ({fixed_node_count} < 3 Lagerknoten).")
        } else {
            "Abbruch: Kollineare Lagerknoten — Rotation um die Lagerachse nicht gesperrt (Starrkörpermodus).".to_string()
        };
        return fail_fem(
            FemStatus::InvalidInsufficientSupports,
            "Voxel Hex8",
            e_mpa,
            nu,
            sy_mpa,
            mesh.positions.len(),
            t0,
            msg,
            warnings,
        );
    }

    // Filter out any disconnected Hex8 components not anchored to actual fixed nodes (lockstep pruning
    // of elems, elem_nodes, visited and node_map to prevent mismatched indices or rigid-body modes).
    let mut node_adj: Vec<Vec<usize>> = vec![Vec::new(); num_nodes];
    for en in &elem_nodes {
        let n0 = en[0];
        for &na in &en[1..] {
            node_adj[n0].push(na);
            node_adj[na].push(n0);
        }
    }
    let comp_report = filter_well_constrained_components(
        num_nodes,
        &node_coords,
        &node_adj,
        &fixed_dof,
        bbox_diag,
    );
    let anchored_node = comp_report.anchored_nodes;
    let orig_elem_count = elems.len();
    let mut kept_elems = Vec::with_capacity(elems.len());
    let mut kept_elem_nodes = Vec::with_capacity(elem_nodes.len());
    visited.fill(false);
    for (cell, en) in elems.into_iter().zip(elem_nodes) {
        if en.iter().all(|&nid| anchored_node[nid]) {
            visited[elem_grid_idx(cell[0], cell[1], cell[2])] = true;
            kept_elems.push(cell);
            kept_elem_nodes.push(en);
        }
    }
    let elems = kept_elems;
    let elem_nodes = kept_elem_nodes;
    node_map.retain(|_, nid| anchored_node[*nid]);
    if elems.len() < orig_elem_count {
        if comp_report.underconstrained_components > 0 {
            warnings.push(format!(
                "{} Voxel-Elemente aus {} unzureichend gelagerten/unverbundenen Komponenten entfernt (Starrkörpermodus verhindert).",
                orig_elem_count - elems.len(),
                comp_report.unanchored_components + comp_report.underconstrained_components
            ));
        } else {
            warnings.push(format!(
                "{} unverbundene Voxel-Elemente ohne Lagerkontakt entfernt (Starrkörpermodus verhindert).",
                orig_elem_count - elems.len()
            ));
        }
    }
    if elems.is_empty() {
        let status = if comp_report.underconstrained_components > 0 {
            FemStatus::InvalidInsufficientSupports
        } else {
            FemStatus::InvalidNoFixedNodes
        };
        return fail_fem(
            status,
            "Voxel Hex8",
            e_mpa,
            nu,
            sy_mpa,
            mesh.positions.len(),
            t0,
            "Abbruch: Kein zusammenhängendes Voxel-Netz mit Lagerkontakt.",
            warnings,
        );
    }

    if elems.len() < orig_elem_count {
        let (nmin, nmax) = recompute_anchored_bounds(&node_coords, &anchored_node);
        amin = nmin;
        amax = nmax;
        face_tol = compute_scaled_face_tol((hx.max(hy).max(hz) * 0.65).max(0.5), amin, amax);
    }

    // Consistent physical area-weighted nodal load distribution over ONLY exterior active voxel faces
    let load_mask = if !config.load_face_ids.is_empty() {
        select_nodes_on_brep_faces(&node_coords, mesh, &config.load_face_ids, face_tol)
    } else {
        node_coords
            .iter()
            .map(|&p| side_matches(config.load_side, p, amin, amax, btol))
            .collect()
    };
    const HEX_LOCAL_FACES: [([usize; 4], [isize; 3]); 6] = [
        ([0, 3, 7, 4], [-1, 0, 0]),
        ([1, 2, 6, 5], [1, 0, 0]),
        ([0, 1, 5, 4], [0, -1, 0]),
        ([3, 2, 6, 7], [0, 1, 0]),
        ([0, 1, 2, 3], [0, 0, -1]),
        ([4, 5, 6, 7], [0, 0, 1]),
    ];
    let face_areas = [hy * hz, hy * hz, hx * hz, hx * hz, hx * hy, hx * hy];
    let mut node_load_weight = vec![0.0_f64; num_nodes];
    let mut total_weight = 0.0_f64;
    for (&[ix, iy, iz], en) in elems.iter().zip(&elem_nodes) {
        for (fi, &(verts, [dx, dy, dz])) in HEX_LOCAL_FACES.iter().enumerate() {
            let jx = ix as isize + dx;
            let jy = iy as isize + dy;
            let jz = iz as isize + dz;
            let has_neighbor = jx >= 0
                && (jx as usize) < nx
                && jy >= 0
                && (jy as usize) < ny
                && jz >= 0
                && (jz as usize) < nz
                && visited[elem_grid_idx(jx as usize, jy as usize, jz as usize)];
            if has_neighbor {
                continue;
            }
            let f_nids = [en[verts[0]], en[verts[1]], en[verts[2]], en[verts[3]]];
            if f_nids
                .iter()
                .all(|&nid| anchored_node[nid] && load_mask[nid])
            {
                let w = face_areas[fi] * 0.25;
                for nid in f_nids {
                    if !fixed_dof[3 * nid] {
                        node_load_weight[nid] += w;
                        total_weight += w;
                    }
                }
            }
        }
    }
    if total_weight <= 1e-9 {
        // Fallback: load all non-fixed anchored nodes strictly on the load boundary layer (never interior layers)
        for (nid, &ok) in load_mask.iter().enumerate() {
            if anchored_node[nid] && !fixed_dof[3 * nid] && ok {
                node_load_weight[nid] += 1.0;
                total_weight += 1.0;
            }
        }
        if total_weight > 1e-9 {
            warnings.push(
                "Hinweis: Keine zusammenhängenden Voxel-Außenflächen auf der Lastfläche — gleichmäßige Knotenlast (Fallback) verwendet."
                    .into(),
            );
        }
    }

    if total_weight <= 1e-9 {
        return fail_fem(
            FemStatus::InvalidNoLoadNodes,
            "Voxel Hex8",
            e_mpa,
            nu,
            sy_mpa,
            mesh.positions.len(),
            t0,
            "Abbruch: Keine freien Lastknoten auf der gewählten Lastfläche (Fixier- und Lastseite identisch?).",
            warnings,
        );
    }
    let mut rhs = vec![0.0_f64; ndof];
    let inv_w = 1.0 / total_weight;
    for (nid, &w) in node_load_weight.iter().enumerate() {
        if w > 0.0 {
            let s = w * inv_w;
            rhs[3 * nid] += config.force_n[0] * s;
            rhs[3 * nid + 1] += config.force_n[1] * s;
            rhs[3 * nid + 2] += config.force_n[2] * s;
        }
    }
    for i in 0..ndof {
        if fixed_dof[i] {
            rhs[i] = 0.0;
        }
    }
    let volume_mesh_sha256 =
        match compute_volume_mesh_fingerprint_v3("hex8", &node_coords, &elem_nodes) {
            Ok(h) => h,
            Err(e) => {
                return fail_fem(
                    FemStatus::NotConverged,
                    "Voxel Hex8",
                    e_mpa,
                    nu,
                    sy_mpa,
                    mesh.positions.len(),
                    t0,
                    format!("Abbruch: Voxel-Hex8 Volumennetz-Fingerprint fehlgeschlagen: {e}"),
                    warnings,
                );
            }
        };
    let discrete_bc_sha256 = match compute_discrete_bc_fingerprint_v3(&fixed_dof, &rhs) {
        Ok(h) => h,
        Err(e) => {
            return fail_fem(
                FemStatus::NotConverged,
                "Voxel Hex8",
                e_mpa,
                nu,
                sy_mpa,
                mesh.positions.len(),
                t0,
                format!("Abbruch: Voxel-Hex8 Diskreter-BC-Fingerprint fehlgeschlagen: {e}"),
                warnings,
            );
        }
    };
    *discrete_out = Some(DiscreteSolveProof {
        volume_mesh_sha256,
        discrete_bc_sha256,
        tet10_jacobian_cert: None,
    });

    let meshing_ms = t_mesh.elapsed().as_secs_f64() * 1000.0;
    let t_solve = Instant::now();
    // 5. Compute single prototype H8 stiffness matrix and assemble sparse global K
    let dmat = elasticity_matrix(e_mpa, nu);
    let ke = hex8_stiffness(hx, hy, hz, &dmat);

    let mut rows: Vec<HashMap<usize, f64>> = vec![HashMap::new(); ndof];
    for en in &elem_nodes {
        let mut dofs = [0usize; 24];
        for a in 0..8 {
            dofs[3 * a] = 3 * en[a];
            dofs[3 * a + 1] = 3 * en[a] + 1;
            dofs[3 * a + 2] = 3 * en[a] + 2;
        }
        for i in 0..24 {
            let ri = dofs[i];
            if fixed_dof[ri] {
                continue;
            }
            for j in 0..24 {
                let cj = dofs[j];
                if fixed_dof[cj] {
                    continue;
                }
                let v = ke[i][j];
                if v.abs() > 1e-14 {
                    *rows[ri].entry(cj).or_insert(0.0) += v;
                }
            }
        }
    }

    // Convert sparse rows to compact CSR vectors & extract Jacobi preconditioner
    let mut elim_dof = vec![false; ndof];
    for i in 0..ndof {
        if fixed_dof[i] || rows[i].is_empty() {
            elim_dof[i] = true;
        } else {
            let diag = rows[i].get(&i).copied().unwrap_or(0.0);
            if !diag.is_finite() || diag <= 1e-12 {
                // NEVER silently clamp an invalid free DOF to u = 0 / rhs = 0!
                return fail_fem(
                    FemStatus::NotConverged,
                    "Voxel Hex8",
                    e_mpa,
                    nu,
                    sy_mpa,
                    mesh.positions.len(),
                    t0,
                    format!(
                        "Abbruch: Nicht-positive oder nicht-endliche Steifigkeitsdiagonale (DOF {i}, diag={diag:.3e})."
                    ),
                    warnings,
                );
            }
        }
    }
    let mut csr_cols: Vec<Vec<(usize, f64)>> = Vec::with_capacity(ndof);
    let mut inv_diag = vec![1.0_f64; ndof];
    for i in 0..ndof {
        if elim_dof[i] {
            csr_cols.push(vec![(i, 1.0)]);
            rhs[i] = 0.0;
            inv_diag[i] = 1.0;
        } else {
            let diag = rows[i].get(&i).copied().unwrap_or(1.0);
            inv_diag[i] = 1.0 / diag;
            let mut entries: Vec<(usize, f64)> =
                rows[i].drain().filter(|&(c, _)| !elim_dof[c]).collect();
            entries.sort_unstable_by_key(|&(c, _)| c);
            csr_cols.push(entries);
        }
    }

    // 6. Scale-invariant Jacobi-Preconditioned Conjugate Gradient (PCG)
    let rhs_norm = rhs.iter().map(|v| v * v).sum::<f64>().sqrt();
    if !rhs_norm.is_finite() || rhs_norm < 1e-12 {
        return fail_fem(
            FemStatus::InvalidZeroForce,
            "Voxel Hex8",
            e_mpa,
            nu,
            sy_mpa,
            mesh.positions.len(),
            t0,
            "Abbruch: Effektiver Lastvektor ist Null.",
            warnings,
        );
    }
    let max_iters = ndof.clamp(3000, 12000);
    let (u, iters) = match solve_pcg_linear_ctx(&csr_cols, &inv_diag, &rhs, 1e-6, max_iters, ctx) {
        Ok(sol) => sol,
        Err(PcgError::Cancelled(je)) => {
            return fail_fem(
                FemStatus::Cancelled,
                "Voxel Hex8",
                e_mpa,
                nu,
                sy_mpa,
                mesh.positions.len(),
                t0,
                je.to_string(),
                warnings,
            );
        }
        Err(PcgError::NotConverged(iters)) => {
            return fail_fem(
                FemStatus::NotConverged,
                "Voxel Hex8",
                e_mpa,
                nu,
                sy_mpa,
                mesh.positions.len(),
                t0,
                format!("PCG-Solver nach {iters} Iterationen nicht konvergiert."),
                warnings,
            );
        }
    };
    let strain_energy_mj: f64 = compute_signed_strain_energy_mj(&rhs, &u);
    if !strain_energy_mj.is_finite() || strain_energy_mj <= 0.0 {
        return fail_fem(
            FemStatus::NotConverged,
            "Voxel Hex8",
            e_mpa,
            nu,
            sy_mpa,
            mesh.positions.len(),
            t0,
            format!(
                "Abbruch: Nicht-positive oder nicht-endliche Verzerrungsenergie (Voxel Hex8: U={strain_energy_mj:.4e} mJ <= 0)."
            ),
            warnings,
        );
    }
    ctx.set_progress(0.85);

    // 7. Compute stress tensors at all 8 Gauss points (±1/√3) and extrapolate trilinearly to corners
    let sqrt3 = 3.0_f64.sqrt();
    let inv_sqrt3 = 1.0 / sqrt3;
    let mut db_gp = [[[0.0_f64; 24]; 6]; 8];
    for (g, &[sx, sy, sz]) in HEX_CORNERS.iter().enumerate() {
        let bg = b_matrix_hex8(sx * inv_sqrt3, sy * inv_sqrt3, sz * inv_sqrt3, hx, hy, hz);
        for r in 0..6 {
            for c in 0..24 {
                let mut s = 0.0;
                for k in 0..6 {
                    s += dmat[r][k] * bg[k][c];
                }
                db_gp[g][r][c] = s;
            }
        }
    }
    let mut extrap = [[0.0_f64; 8]; 8];
    for (a, &[cx, cy, cz]) in HEX_CORNERS.iter().enumerate() {
        for (g, &[gx, gy, gz]) in HEX_CORNERS.iter().enumerate() {
            extrap[a][g] =
                0.125 * (1.0 + sqrt3 * cx * gx) * (1.0 + sqrt3 * cy * gy) * (1.0 + sqrt3 * cz * gz);
        }
    }

    let mut node_sig_sum = vec![[0.0_f64; 6]; num_nodes];
    let mut node_sig_cnt = vec![0u32; num_nodes];

    for en in &elem_nodes {
        let mut ue = [0.0_f64; 24];
        for a in 0..8 {
            ue[3 * a] = u[3 * en[a]];
            ue[3 * a + 1] = u[3 * en[a] + 1];
            ue[3 * a + 2] = u[3 * en[a] + 2];
        }
        let mut gp_sig = [[0.0_f64; 6]; 8];
        for g in 0..8 {
            for r in 0..6 {
                let mut s = 0.0;
                for c in 0..24 {
                    s += db_gp[g][r][c] * ue[c];
                }
                gp_sig[g][r] = s;
            }
        }
        for (a, &nid) in en.iter().enumerate() {
            for k in 0..6 {
                let mut sk = 0.0;
                for g in 0..8 {
                    sk += extrap[a][g] * gp_sig[g][k];
                }
                node_sig_sum[nid][k] += sk;
            }
            node_sig_cnt[nid] += 1;
        }
    }

    let node_sig: Vec<[f64; 6]> = (0..num_nodes)
        .map(|i| {
            if node_sig_cnt[i] > 0 {
                let inv = 1.0 / node_sig_cnt[i] as f64;
                [
                    node_sig_sum[i][0] * inv,
                    node_sig_sum[i][1] * inv,
                    node_sig_sum[i][2] * inv,
                    node_sig_sum[i][3] * inv,
                    node_sig_sum[i][4] * inv,
                    node_sig_sum[i][5] * inv,
                ]
            } else {
                [0.0; 6]
            }
        })
        .collect();
    let node_vm: Vec<f64> = node_sig.iter().map(von_mises_from_tensor).collect();
    let max_vm = node_vm.iter().copied().fold(0.0_f64, f64::max);

    if let Some(pe) = probe_eval {
        *pe.out_vm_mpa = eval_probes_on_hex8_volume(
            pe.probes,
            &node_map,
            &node_coords,
            &anchored_node,
            &node_sig,
            bmin,
            hx,
            hy,
            hz,
            nx,
            ny,
            nz,
            pe.surface_tol_mm,
        );
    }

    let mut max_disp = 0.0_f64;
    for nid in 0..num_nodes {
        let d = (u[3 * nid].powi(2) + u[3 * nid + 1].powi(2) + u[3 * nid + 2].powi(2)).sqrt();
        if d > max_disp {
            max_disp = d;
        }
    }

    // 8. Map nodal Von-Mises stress & displacement onto RenderMesh vertices (explicitly tracking fallback count)
    let mut vertex_von_mises_mpa = Vec::with_capacity(mesh.positions.len());
    let mut vertex_displacements = Vec::with_capacity(mesh.positions.len());
    let mut fallback_vertex_count = 0usize;
    for vi in 0..mesh.positions.len() {
        let [vx, vy, vz] = mesh.world_position_f64(vi).unwrap_or([
            f64::from(mesh.positions[vi][0]),
            f64::from(mesh.positions[vi][1]),
            f64::from(mesh.positions[vi][2]),
        ]);
        // Exact trilinear Hex8 cell interpolation when all 8 cell corners are present in the active
        // 3D FEM volume mesh (using floating-origin-exact f64 world positions).
        let fx = (vx - bmin[0]) / hx;
        let fy = (vy - bmin[1]) / hy;
        let fz = (vz - bmin[2]) / hz;
        let mut trilinear_sample: Option<(f64, [f64; 3])> = None;
        if nx > 0 && ny > 0 && nz > 0 && fx.is_finite() && fy.is_finite() && fz.is_finite() {
            let ix = (fx.floor() as isize).clamp(0, (nx - 1) as isize) as usize;
            let iy = (fy.floor() as isize).clamp(0, (ny - 1) as isize) as usize;
            let iz = (fz.floor() as isize).clamp(0, (nz - 1) as isize) as usize;
            let tx = (fx - ix as f64).clamp(0.0, 1.0);
            let ty = (fy - iy as f64).clamp(0.0, 1.0);
            let tz = (fz - iz as f64).clamp(0.0, 1.0);
            let mut corners = [0usize; 8];
            let mut all_present = true;
            for dz in 0..=1usize {
                for dy in 0..=1usize {
                    for dx in 0..=1usize {
                        if let Some(&nid) = node_map.get(&(ix + dx, iy + dy, iz + dz)) {
                            corners[(dz << 2) | (dy << 1) | dx] = nid;
                        } else {
                            all_present = false;
                            break;
                        }
                    }
                    if !all_present {
                        break;
                    }
                }
                if !all_present {
                    break;
                }
            }
            if all_present {
                let wx = [1.0 - tx, tx];
                let wy = [1.0 - ty, ty];
                let wz = [1.0 - tz, tz];
                let mut vm_interp = 0.0_f64;
                let mut disp_interp = [0.0_f64; 3];
                for dz in 0..=1usize {
                    for dy in 0..=1usize {
                        for dx in 0..=1usize {
                            let w = wx[dx] * wy[dy] * wz[dz];
                            let nid = corners[(dz << 2) | (dy << 1) | dx];
                            vm_interp += w * node_vm[nid];
                            disp_interp[0] += w * u[3 * nid];
                            disp_interp[1] += w * u[3 * nid + 1];
                            disp_interp[2] += w * u[3 * nid + 2];
                        }
                    }
                }
                if vm_interp.is_finite() && disp_interp.iter().all(|v| v.is_finite()) {
                    trilinear_sample = Some((vm_interp, disp_interp));
                }
            }
        }
        if let Some((vm_interp, disp_interp)) = trilinear_sample {
            vertex_von_mises_mpa.push(vm_interp as f32);
            vertex_displacements.push([
                disp_interp[0] as f32,
                disp_interp[1] as f32,
                disp_interp[2] as f32,
            ]);
            continue;
        }

        let gx = (fx.round() as isize).clamp(0, nx as isize) as usize;
        let gy = (fy.round() as isize).clamp(0, ny as isize) as usize;
        let gz = (fz.round() as isize).clamp(0, nz as isize) as usize;

        let chosen_nid = if let Some(&nid) = node_map.get(&(gx, gy, gz)) {
            nid
        } else {
            let mut found = None;
            'ring: for dx in -1isize..=1 {
                for dy in -1isize..=1 {
                    for dz in -1isize..=1 {
                        let kx = (gx as isize + dx).clamp(0, nx as isize) as usize;
                        let ky = (gy as isize + dy).clamp(0, ny as isize) as usize;
                        let kz = (gz as isize + dz).clamp(0, nz as isize) as usize;
                        if let Some(&nid) = node_map.get(&(kx, ky, kz)) {
                            found = Some(nid);
                            break 'ring;
                        }
                    }
                }
            }
            found.unwrap_or_else(|| {
                fallback_vertex_count += 1;
                let mut best = 0usize;
                let mut best_d2 = f64::INFINITY;
                for (nid, &nc) in node_coords.iter().enumerate() {
                    if !anchored_node[nid] {
                        continue;
                    }
                    let d2 = (nc[0] - vx).powi(2) + (nc[1] - vy).powi(2) + (nc[2] - vz).powi(2);
                    if d2 < best_d2 {
                        best_d2 = d2;
                        best = nid;
                    }
                }
                best
            })
        };

        vertex_von_mises_mpa.push(node_vm[chosen_nid] as f32);
        vertex_displacements.push([
            u[3 * chosen_nid] as f32,
            u[3 * chosen_nid + 1] as f32,
            u[3 * chosen_nid + 2] as f32,
        ]);
    }
    if fallback_vertex_count > 0 {
        warnings.push(format!(
            "{fallback_vertex_count} von {} CAD-Vertices via Nearest-Node-Fallback abgebildet (Voxel-Gitter).",
            mesh.positions.len()
        ));
    }

    let min_safety_factor =
        if max_vm.is_finite() && max_vm > 0.0 && sy_mpa.is_finite() && sy_mpa > 0.0 {
            (sy_mpa / max_vm).min(999.0)
        } else {
            0.0
        };

    // Compute global 6-DOF static support reactions R_fixed = sum(Ke * ue) AND moments at fixed DOFs
    let mut reaction_force_n = [0.0_f64; 3];
    let mut reaction_moment_n_mm = [0.0_f64; 3];
    let (pivot_r0, l_char_mm) = compute_mesh_pivot_and_lchar(&node_coords);
    for en in &elem_nodes {
        let mut ue = [0.0_f64; 24];
        for a in 0..8 {
            let nid = en[a];
            ue[3 * a] = u[3 * nid];
            ue[3 * a + 1] = u[3 * nid + 1];
            ue[3 * a + 2] = u[3 * nid + 2];
        }
        for (a, &nid) in en.iter().enumerate() {
            if fixed_dof[3 * nid] {
                let mut fnod = [0.0_f64; 3];
                for (d, fd) in fnod.iter_mut().enumerate() {
                    let row = 3 * a + d;
                    let mut fi = 0.0;
                    for col in 0..24 {
                        fi += ke[row][col] * ue[col];
                    }
                    *fd = fi;
                    reaction_force_n[d] += fi;
                }
                let arm = [
                    node_coords[nid][0] - pivot_r0[0],
                    node_coords[nid][1] - pivot_r0[1],
                    node_coords[nid][2] - pivot_r0[2],
                ];
                let dm = cross3_fem(arm, fnod);
                reaction_moment_n_mm[0] += dm[0];
                reaction_moment_n_mm[1] += dm[1];
                reaction_moment_n_mm[2] += dm[2];
            }
        }
    }
    let eq_err_abs = ((reaction_force_n[0] + config.force_n[0]).powi(2)
        + (reaction_force_n[1] + config.force_n[1]).powi(2)
        + (reaction_force_n[2] + config.force_n[2]).powi(2))
    .sqrt();
    let equilibrium_error_rel = eq_err_abs / f_mag.max(1e-12);
    let moment_equilibrium_error_rel = compute_moment_equilibrium_error_rel(
        &node_coords,
        &rhs,
        pivot_r0,
        l_char_mm,
        f_mag.max(1e-12),
        reaction_moment_n_mm,
    );
    if !equilibrium_error_rel.is_finite()
        || equilibrium_error_rel > 0.05
        || !moment_equilibrium_error_rel.is_finite()
        || moment_equilibrium_error_rel > 0.05
    {
        return fail_fem(
            FemStatus::NotConverged,
            "Voxel Hex8",
            e_mpa,
            nu,
            sy_mpa,
            mesh.positions.len(),
            t0,
            format!(
                "Abbruch: 6-DOF statisches Gleichgewicht (Voxel Hex8) verletzt (Kraft {:.2}%, Moment {:.2}% > 5%).",
                equilibrium_error_rel * 100.0,
                moment_equilibrium_error_rel * 100.0
            ),
            warnings,
        );
    }

    let solve_ms = t_solve.elapsed().as_secs_f64() * 1000.0;
    ctx.set_progress(1.0);
    let mut res = FemResult {
        status: FemStatus::Valid,
        mesher_used: format!("Voxel Hex8 ({nx}x{ny}x{nz})"),
        num_elements: elems.len(),
        num_nodes,
        num_dofs: ndof,
        cg_iterations: iters,
        converged: true,
        numerical_solve_converged: true,
        youngs_modulus_mpa: e_mpa,
        poissons_ratio: nu,
        yield_strength_mpa: sy_mpa,
        max_displacement_mm: max_disp,
        max_von_mises_mpa: max_vm,
        min_safety_factor,
        strain_energy_mj,
        reaction_force_n,
        equilibrium_error_rel,
        reaction_moment_n_mm,
        moment_equilibrium_error_rel,
        fallback_vertex_count,
        vertex_von_mises_mpa,
        vertex_displacements,
        elapsed_ms: t0.elapsed().as_secs_f64() * 1000.0,
        meshing_ms,
        solve_ms,
        errors: Vec::new(),
        warnings,
        quality: None,
        integrity: None,
        physical_validity: FemPhysicalValidityAssessment::default(),
        overall_verdict: crate::verify::OverallEngineeringVerdict::NotVerified,
        safety_release_allowed: false,
    };
    res.finalize_physical_validity(mass_props, false, None);
    res
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MeshConvergencePoint {
    pub grid_resolution: usize,
    pub status: FemStatus,
    pub num_elements: usize,
    pub num_dofs: usize,
    pub max_displacement_mm: f64,
    pub max_von_mises_mpa: f64,
    pub min_safety_factor: f64,
    pub converged: bool,
    pub elapsed_ms: f64,
    pub errors: Vec<String>,
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct MeshConvergenceTolerance {
    pub max_stress_delta_pct: f64,
    pub max_displacement_delta_pct: f64,
}

impl Default for MeshConvergenceTolerance {
    fn default() -> Self {
        Self {
            max_stress_delta_pct: 10.0,
            max_displacement_delta_pct: 5.0,
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MeshConvergenceReport {
    pub levels: Vec<MeshConvergencePoint>,
    /// Strictly increasing, deduplicated refinement sequence actually evaluated.
    #[serde(default)]
    pub normalized_resolutions: Vec<usize>,
    pub stress_delta_pct: f64,
    pub displacement_delta_pct: f64,
    pub stress_tolerance_pct: f64,
    pub displacement_tolerance_pct: f64,
    pub stress_converged: bool,
    pub displacement_converged: bool,
    #[serde(default)]
    pub strictly_refined: bool,
    pub failed_levels: Vec<(usize, FemStatus, String)>,
    #[serde(default)]
    pub warnings: Vec<String>,
    pub mesh_converged: bool,
}

/// Runs a multi-level mesh refinement convergence study with default engineering tolerances
/// (requires >= 3 distinct strictly-increasing refinement levels; stress <= 10%, displacement <= 5%).
pub fn run_mesh_convergence(
    solid: &BrepSolid,
    mesh: &RenderMesh,
    mass_props: &MassProperties,
    base_cfg: &FemConfig,
    resolutions: &[usize],
) -> MeshConvergenceReport {
    run_mesh_convergence_with_tol(
        solid,
        mesh,
        mass_props,
        base_cfg,
        resolutions,
        MeshConvergenceTolerance::default(),
    )
}

/// Runs a multi-level mesh refinement convergence study with explicit stress & displacement tolerances.
/// Automatically normalizes (clamps, sorts, deduplicates) the resolution sequence and verifies that
/// element counts strictly increase across levels before declaring convergence.
pub fn run_mesh_convergence_with_tol(
    solid: &BrepSolid,
    mesh: &RenderMesh,
    mass_props: &MassProperties,
    base_cfg: &FemConfig,
    resolutions: &[usize],
    tol: MeshConvergenceTolerance,
) -> MeshConvergenceReport {
    run_mesh_convergence_with_context(
        solid,
        mesh,
        mass_props,
        base_cfg,
        resolutions,
        tol,
        None,
        &crate::job::JobContext::new(),
    )
}

/// Cooperative-cancellation and TNP-aware multi-level mesh convergence study.
#[allow(clippy::too_many_arguments)]
pub fn run_mesh_convergence_with_context(
    solid: &BrepSolid,
    mesh: &RenderMesh,
    mass_props: &MassProperties,
    base_cfg: &FemConfig,
    resolutions: &[usize],
    tol: MeshConvergenceTolerance,
    registry: Option<&crate::tnp::TnpRegistry>,
    ctx: &crate::job::JobContext,
) -> MeshConvergenceReport {
    let mut warnings = Vec::new();
    let clamped: Vec<usize> = resolutions.iter().map(|&r| r.clamp(4, 18)).collect();
    let mut normalized_resolutions = clamped.clone();
    normalized_resolutions.sort_unstable();
    normalized_resolutions.dedup();

    if normalized_resolutions != clamped {
        warnings.push(format!(
            "Verfeinerungsfolge normalisiert (sortiert & dedupliziert): {:?} -> {:?}",
            resolutions, normalized_resolutions
        ));
    }

    if let Err(msg) = verify_solid_matches_mesh_and_mass_props(solid, mesh, mass_props) {
        warnings.push(msg.clone());
        let failed_levels = normalized_resolutions
            .iter()
            .map(|&res| (res, FemStatus::InvalidBoundaryReference, msg.clone()))
            .collect();
        return MeshConvergenceReport {
            levels: Vec::new(),
            normalized_resolutions,
            stress_delta_pct: f64::NAN,
            displacement_delta_pct: f64::NAN,
            stress_tolerance_pct: tol.max_stress_delta_pct,
            displacement_tolerance_pct: tol.max_displacement_delta_pct,
            stress_converged: false,
            displacement_converged: false,
            strictly_refined: false,
            failed_levels,
            warnings,
            mesh_converged: false,
        };
    }

    let mut levels = Vec::with_capacity(normalized_resolutions.len());
    let mut failed_levels = Vec::new();
    let total = normalized_resolutions.len().max(1) as f32;
    for (idx, &res) in normalized_resolutions.iter().enumerate() {
        if let Err(je) = ctx.check() {
            warnings.push(format!("Netzkonvergenz abgebrochen: {je}"));
            failed_levels.push((res, FemStatus::Cancelled, je.to_string()));
            break;
        }
        ctx.set_progress((idx as f32) / total);
        let mut cfg = base_cfg.clone();
        cfg.grid_resolution = res;
        let r = run_fem_analysis_with_tnp(solid, mesh, mass_props, &cfg, registry, ctx);
        if r.status != FemStatus::Valid || !r.converged {
            failed_levels.push((res, r.status, r.errors.join("; ")));
        }
        let cancelled = r.status == FemStatus::Cancelled;
        levels.push(MeshConvergencePoint {
            grid_resolution: res,
            status: r.status,
            num_elements: r.num_elements,
            num_dofs: r.num_dofs,
            max_displacement_mm: r.max_displacement_mm,
            max_von_mises_mpa: r.max_von_mises_mpa,
            min_safety_factor: r.min_safety_factor,
            converged: r.status == FemStatus::Valid && r.converged,
            elapsed_ms: r.elapsed_ms,
            errors: r.errors,
        });
        if cancelled {
            break;
        }
    }
    ctx.set_progress(1.0);

    let has_enough_levels = levels.len() >= 3;
    let all_valid = failed_levels.is_empty() && levels.iter().all(|l| l.converged);
    let strictly_refined = has_enough_levels
        && levels
            .windows(2)
            .all(|w| w[1].num_elements > w[0].num_elements);
    if has_enough_levels && all_valid && !strictly_refined {
        warnings.push("Elementanzahl stieg zwischen zwei Stufen nicht streng monoton an.".into());
    }

    let (stress_delta_pct, displacement_delta_pct) = if levels.len() >= 2 && all_valid {
        let prev = &levels[levels.len() - 2];
        let last = &levels[levels.len() - 1];
        let ds = if last.max_von_mises_mpa.abs() > 1e-6 {
            ((last.max_von_mises_mpa - prev.max_von_mises_mpa).abs() / last.max_von_mises_mpa)
                * 100.0
        } else {
            f64::INFINITY
        };
        let dd = if last.max_displacement_mm.abs() > 1e-9 {
            ((last.max_displacement_mm - prev.max_displacement_mm).abs() / last.max_displacement_mm)
                * 100.0
        } else {
            f64::INFINITY
        };
        (ds, dd)
    } else {
        (f64::NAN, f64::NAN)
    };

    let stress_converged = has_enough_levels
        && all_valid
        && strictly_refined
        && stress_delta_pct.is_finite()
        && stress_delta_pct <= tol.max_stress_delta_pct;
    let displacement_converged = has_enough_levels
        && all_valid
        && strictly_refined
        && displacement_delta_pct.is_finite()
        && displacement_delta_pct <= tol.max_displacement_delta_pct;
    let mesh_converged = stress_converged && displacement_converged;

    MeshConvergenceReport {
        levels,
        normalized_resolutions,
        stress_delta_pct,
        displacement_delta_pct,
        stress_tolerance_pct: tol.max_stress_delta_pct,
        displacement_tolerance_pct: tol.max_displacement_delta_pct,
        stress_converged,
        displacement_converged,
        strictly_refined,
        failed_levels,
        warnings,
        mesh_converged,
    }
}

fn default_adaptive_max_memory_bytes() -> usize {
    512 * 1024 * 1024 // 512 MiB pre-solve safety cap
}

fn default_true_adaptive() -> bool {
    true
}

/// Configuration for automatic adaptive FEM mesh convergence refinement with singularity detection.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct AdaptiveConvergenceConfig {
    pub start_resolution: usize,
    pub max_resolution: usize,
    pub resolution_step: usize,
    pub max_dofs: usize,
    /// Pre-solve RAM budget in bytes checked BEFORE invoking the mesher/solver.
    #[serde(default = "default_adaptive_max_memory_bytes")]
    pub max_memory_bytes: usize,
    pub target_disp_rel_pct: f64,
    pub target_energy_rel_pct: f64,
    pub target_stress_rel_pct: f64,
    /// Require at least 3 refined meshes and a valid Richardson/GCI discretization estimate before
    /// reporting `ConvergenceVerdict::Converged` (default `true`; prevents premature 2-grid PASS).
    #[serde(default = "default_true_adaptive")]
    pub require_3grid_richardson: bool,
    /// Require at least 4 refined meshes with a passed non-circular independent 4th-grid check
    /// (`fourth_grid_verified == Some(true)`) before reporting `ConvergenceVerdict::Converged`.
    /// Note: even when `false`, an explicit failed 4-grid check (`Some(false)`) ALWAYS blocks `Converged`!
    #[serde(default)]
    pub require_4grid_verification: bool,
    /// Optional explicit upper bound on 3-grid fine-mesh displacement GCI (%).
    /// When `None`, defaults tightly to `(2.0 * target_disp_rel_pct).max(0.5)` (no 10% floor).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_gci_disp_pct: Option<f64>,
    /// Optional explicit upper bound on 3-grid fine-mesh strain-energy GCI (%).
    /// When `None`, defaults tightly to `(2.0 * target_energy_rel_pct).max(0.5)` (no 10% floor).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_gci_energy_pct: Option<f64>,
    /// Optional 3D stress probe coordinates (mm) away from sharp re-entrant corners/supports.
    #[serde(default)]
    pub probe_points_mm: Vec<[f64; 3]>,
}

impl Default for AdaptiveConvergenceConfig {
    fn default() -> Self {
        Self {
            start_resolution: 6,
            max_resolution: 16,
            resolution_step: 3,
            max_dofs: 60_000,
            max_memory_bytes: default_adaptive_max_memory_bytes(),
            target_disp_rel_pct: 2.0,
            target_energy_rel_pct: 3.0,
            target_stress_rel_pct: 5.0,
            require_3grid_richardson: true,
            require_4grid_verification: false,
            max_gci_disp_pct: None,
            max_gci_energy_pct: None,
            probe_points_mm: Vec::new(),
        }
    }
}

/// Explicit discretization verification maturity tier distinguishing pure step-delta numerical
/// convergence from verified 3-grid Richardson GCI and independent 4-grid verification.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "SCREAMING_SNAKE_CASE")]
pub enum FemVerificationLevel {
    /// Not converged, failed, cancelled, or blocked by GCI / 4-grid / probe / singularity gates.
    #[default]
    Unverified,
    /// Step-to-step displacement/energy/stress deltas met targets without Richardson GCI proof.
    NumericalConvergence,
    /// 3-grid non-uniform Richardson/GCI verified within configured GCI limits.
    ThreeGridVerified,
    /// Non-circular independent 4th-grid verification confirmed the 3-grid Richardson limit.
    FourGridVerified,
    /// Cross-validated against an independent analytical or external solver benchmark.
    IndependentlyValidated,
}

/// Engineering release verdict returned by [`run_adaptive_mesh_convergence`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "SCREAMING_SNAKE_CASE")]
pub enum ConvergenceVerdict {
    /// Displacement, strain energy, and stresses converged within target thresholds.
    Converged,
    /// Global displacement and strain energy converged while peak stress kept diverging
    /// monotonically (classic re-entrant corner / Dirichlet edge singularity).
    StressSingularityDetected,
    /// Stopped upon hitting `max_resolution`, `max_dofs`, or `max_memory_bytes` before convergence.
    BudgetExhausted,
    /// Requested probe measurement point was missing/invalid (never treated as 0 MPa or Converged).
    NotVerified,
    /// Cancelled via [`crate::job::JobContext`].
    Cancelled,
    /// Solver or boundary-condition error prevented convergence evaluation.
    Failed,
}

/// Classification of 3-grid Richardson convergence behavior (ASME V&V 20-2009 / Roache GCI).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum GciConvergenceStatus {
    /// Monotonic convergence inside the asymptotic range (`0.85 <= AR <= 1.15`).
    AsymptoticMonotonic,
    /// Monotonic error decrease, but outside the verified asymptotic range (conservative `Fs = 3.0`).
    NonAsymptoticMonotonic,
    /// Three consecutive grids produced identical outputs (`|e12| <= 1e-12*scale && |e23| <= 1e-12*scale`):
    /// cannot distinguish exact linear-field reproduction from stagnant meshing or modeling lock-in
    /// without an independent reference — NEVER reported as verified asymptotic convergence.
    StationaryUnverified,
    /// Non-uniform Richardson equation had no bracketed or residual-verified positive order `p`.
    OrderUnresolved,
    /// Alternating sign between consecutive mesh refinements (`e12 * e23 < 0`).
    Oscillatory,
    /// Error magnitude increased upon mesh refinement (`|e23| >= |e12|`).
    Divergent,
    /// Insufficient refinement ratio or fewer than 3 valid grids.
    #[default]
    InsufficientRefinement,
}

/// Quantified Richardson-extrapolation & Roache Grid Convergence Index (GCI) discretization estimate
/// with independent observed orders for displacement and strain energy, exact non-uniform refinement
/// root-finding (Celik / ASME V&V 20-2009) with explicit residual verification, uncapped GCI
/// uncertainty, stagnation separation, and asymptotic-range audit.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DiscretizationEstimate {
    pub observed_order_disp: f64,
    #[serde(default)]
    pub observed_order_energy: f64,
    pub extrapolated_displacement_mm: f64,
    pub gci_disp_fine_pct: f64,
    pub extrapolated_strain_energy_mj: f64,
    pub gci_energy_fine_pct: f64,
    pub monotonic_convergence: bool,
    #[serde(default)]
    pub asymptotic_ratio_disp: Option<f64>,
    #[serde(default)]
    pub asymptotic_ratio_energy: Option<f64>,
    #[serde(default)]
    pub disp_status: GciConvergenceStatus,
    #[serde(default)]
    pub energy_status: GciConvergenceStatus,
    #[serde(default)]
    pub asymptotic_range_verified: bool,
    /// Coarse-to-medium refinement ratio `r12 = h1 / h2` (or `(N2/N1)^(1/3)` fallback).
    #[serde(default)]
    pub r12: f64,
    /// Medium-to-fine refinement ratio `r23 = h2 / h3` (or `(N3/N2)^(1/3)` fallback).
    #[serde(default)]
    pub r23: f64,
    /// Explicit provenance of refinement ratios (`"CharacteristicMeshSize"` or `"ElementCountCubeRoot"`).
    #[serde(default)]
    pub refinement_ratio_source: String,
    /// Relative root-finding residual of the non-uniform Richardson equation for displacement (`None` if unresolved).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub richardson_residual_disp: Option<f64>,
    /// Relative root-finding residual of the non-uniform Richardson equation for strain energy (`None` if unresolved).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub richardson_residual_energy: Option<f64>,
    /// Independent non-circular 4-grid check: when >= 4 grid levels exist, tests whether the 4th
    /// finest grid lands strictly inside the 3-grid Richardson GCI band for BOTH displacement AND
    /// strain energy predicted solely from grids `(n-4, n-3, n-2)`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub fourth_grid_verified: Option<bool>,
    /// Relative discrepancy (%) between the independent 4th grid displacement and the 3-grid
    /// Richardson extrapolation computed from the preceding 3 coarser grids.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub fourth_grid_relative_error_pct: Option<f64>,
    /// Relative discrepancy (%) between the independent 4th grid strain energy and the 3-grid
    /// Richardson extrapolation computed from the preceding 3 coarser grids.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub fourth_grid_energy_relative_error_pct: Option<f64>,
    /// Worst-case fine-grid Richardson GCI (%) across all requested 3D local von Mises stress probes
    /// (`probe_von_mises_mpa`), when present and finite across the 3 finest grids.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub gci_probe_stress_fine_pct: Option<f64>,
    /// Worst-case relative discrepancy (%) between the independent 4th grid local stress
    /// (`probe_von_mises_mpa` when configured, otherwise non-singular `max_von_mises_mpa`) and
    /// its 3-grid Richardson extrapolation from the 3 coarser grids.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub fourth_grid_stress_relative_error_pct: Option<f64>,
    /// Independent 4-grid verification verdict across all configured 3D local von Mises stress
    /// probes (`None` when no 3D stress probes are configured; `Some(true)` only when every probe
    /// is finite and lands strictly inside its exact 3-grid Richardson GCI band).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub fourth_grid_probe_stress_verified: Option<bool>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct AdaptiveConvergenceStep {
    pub grid_resolution: usize,
    pub num_elements: usize,
    pub num_dofs: usize,
    /// Characteristic spatial element size `h` in mm (`max_dim / grid_res` for VoxelHex8,
    /// `(volume / num_elements)^(1/3)` for conformal meshes) when available.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub characteristic_h_mm: Option<f64>,
    pub max_displacement_mm: f64,
    pub strain_energy_mj: f64,
    pub max_von_mises_mpa: f64,
    /// Measured von Mises stress at each requested 3D probe point (`None` if missing/unmeasured — NEVER 0.0!).
    pub probe_von_mises_mpa: Vec<Option<f64>>,
    pub disp_delta_pct: Option<f64>,
    pub energy_delta_pct: Option<f64>,
    pub stress_delta_pct: Option<f64>,
    pub equilibrium_error_rel: f64,
    pub elapsed_ms: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct AdaptiveConvergenceReport {
    pub verdict: ConvergenceVerdict,
    #[serde(default)]
    pub verification_level: FemVerificationLevel,
    pub steps: Vec<AdaptiveConvergenceStep>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub final_result: Option<FemResult>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub discretization_estimate: Option<DiscretizationEstimate>,
    pub singularity_suspected: bool,
    pub summary_de: String,
    pub warnings: Vec<String>,
}

/// Symmetric, sign- and zero-safe relative percentage change between `previous` and `current`.
/// Scales by `max(|previous|, |current|, floor)` so a drop from `100.0 -> 0.0` yields `Some(100.0)`
/// (never a false `0.0%`), and non-finite inputs yield `None`.
pub fn relative_change_pct(previous: f64, current: f64, floor: f64) -> Option<f64> {
    if !previous.is_finite() || !current.is_finite() || !floor.is_finite() || floor <= 0.0 {
        return None;
    }
    let scale = previous.abs().max(current.abs()).max(floor);
    Some(((current - previous).abs() / scale) * 100.0)
}

/// Conservative pre-solve estimate of `(estimated_dofs, estimated_memory_bytes)` for a given
/// mesh resolution, mesher kind, and part bounding box so oversized problems abort cleanly
/// BEFORE allocating sparse matrices or invoking external meshers.
pub fn estimate_fem_dofs_and_memory_bytes(
    grid_resolution: usize,
    mesher: FemMesherKind,
    bbox_min: [f64; 3],
    bbox_max: [f64; 3],
) -> (usize, usize) {
    let dx = (bbox_max[0] - bbox_min[0]).abs().max(1e-3);
    let dy = (bbox_max[1] - bbox_min[1]).abs().max(1e-3);
    let dz = (bbox_max[2] - bbox_min[2]).abs().max(1e-3);
    let max_d = dx.max(dy).max(dz);
    let r = grid_resolution.clamp(2, 64) as f64;
    let nx = ((dx / max_d) * r).ceil().max(2.0) as usize;
    let ny = ((dy / max_d) * r).ceil().max(2.0) as usize;
    let nz = ((dz / max_d) * r).ceil().max(2.0) as usize;
    let base_nodes = (nx + 1).saturating_mul(ny + 1).saturating_mul(nz + 1);
    let (node_mult, bytes_per_dof) = match mesher {
        FemMesherKind::VoxelHex8 => (1.0_f64, 1_600usize),
        FemMesherKind::AutoConformalTet4 | FemMesherKind::ConformalTet4Gmsh => {
            (1.35_f64, 1_800usize)
        }
        FemMesherKind::ConformalTet10Gmsh => (6.0_f64, 3_200usize),
    };
    let est_nodes = ((base_nodes as f64) * node_mult).ceil() as usize;
    let est_dofs = est_nodes.saturating_mul(3);
    let est_bytes = est_dofs.saturating_mul(bytes_per_dof);
    (est_dofs, est_bytes)
}

/// Stage-2 post-mesh solver memory estimate computed directly from actual generated mesh
/// topology (`ndof`, `num_elements`, `nodes_per_elem`) BEFORE allocating sparse stiffness
/// matrices, assembly triplets, or LDLT factorization buffers.
pub fn estimate_actual_fem_solver_bytes(
    ndof: usize,
    num_elements: usize,
    nodes_per_elem: usize,
) -> usize {
    let local_dofs = nodes_per_elem.saturating_mul(3);
    let mesh_and_vec_bytes = ndof
        .saturating_mul(64)
        .saturating_add(num_elements.saturating_mul(nodes_per_elem.saturating_mul(16)));
    let elem_upper_entries = local_dofs.saturating_mul(local_dofs + 1) / 2;
    let coo_bytes = num_elements
        .saturating_mul(elem_upper_entries)
        .saturating_mul(24);
    let csr_and_factor_bytes = match nodes_per_elem {
        10 => ndof.saturating_mul(3_200),
        8 => ndof.saturating_mul(1_600),
        _ => ndof.saturating_mul(1_800),
    };
    mesh_and_vec_bytes
        .saturating_add(coo_bytes)
        .saturating_add(csr_and_factor_bytes)
}

/// Exact root-finder for the general non-uniform Richardson convergence equation (Celik / ASME V&V 20):
/// `(r23^p * (r12^p - 1)) / (r23^p - 1) = |e12| / |e23|`
///
/// Returns `Some((p, rel_residual))` ONLY when a unique positive root is strictly bracketed on
/// `[1e-4, 25.0]` AND satisfies the equation residual check `|f(p) - abs_ratio| / max(abs_ratio, 1) <= 1e-6`.
/// An unbracketed root (outside `[1e-4, 25.0]`) strictly returns `None` instead of fabricating `25.0`.
fn solve_richardson_order_nonuniform(r12: f64, r23: f64, abs_ratio: f64) -> Option<(f64, f64)> {
    if !r12.is_finite()
        || !r23.is_finite()
        || !abs_ratio.is_finite()
        || r12 <= 1.0
        || r23 <= 1.0
        || abs_ratio <= 0.0
    {
        return None;
    }
    let lim_zero = r12.ln() / r23.ln();
    if abs_ratio <= lim_zero + 1e-12 {
        return None;
    }
    let eval = |p: f64| -> f64 {
        let a = r23.powf(p);
        let b = r12.powf(p) - 1.0;
        let denom = a - 1.0;
        if denom.abs() < 1e-15 {
            lim_zero
        } else {
            (a * b) / denom
        }
    };
    const MAX_P: f64 = 25.0;
    let mut lo = 1e-4_f64;
    let f_lo = eval(lo);
    if !f_lo.is_finite() || f_lo > abs_ratio {
        return None;
    }
    let mut hi = 1.0_f64;
    while hi < MAX_P {
        let f_hi = eval(hi);
        if !f_hi.is_finite() {
            return None;
        }
        if f_hi >= abs_ratio {
            break;
        }
        hi = (hi * 2.0).min(MAX_P);
    }
    let f_hi = eval(hi);
    if !f_hi.is_finite() || f_hi < abs_ratio {
        // Root lies beyond MAX_P or overflows f64 — NEVER fabricate an unbracketed upper bound!
        return None;
    }
    for _ in 0..96 {
        let mid = 0.5 * (lo + hi);
        let fm = eval(mid);
        if !fm.is_finite() {
            return None;
        }
        if fm < abs_ratio {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    let p = 0.5 * (lo + hi);
    let f_p = eval(p);
    if !p.is_finite() || !f_p.is_finite() {
        return None;
    }
    let rel_residual = (f_p - abs_ratio).abs() / abs_ratio.max(1.0);
    if rel_residual > 1e-6 {
        return None;
    }
    Some((p, rel_residual))
}

struct QuantityGci {
    order: f64,
    extrapolated: f64,
    gci_fine_pct: f64,
    asymptotic_ratio: Option<f64>,
    richardson_residual: Option<f64>,
    status: GciConvergenceStatus,
}

fn evaluate_quantity_gci(
    f1: f64,
    f2: f64,
    f3: f64,
    r12: f64,
    r23: f64,
    formal_p: f64,
) -> QuantityGci {
    let e12 = f2 - f1;
    let e23 = f3 - f2;
    let scale = f3.abs().max(f2.abs()).max(f1.abs()).max(1e-9);
    // Identical results across 3 meshes NEVER prove asymptotic convergence (could be mesh
    // stagnation, locked BCs, or modeling error) -> classify honestly as `StationaryUnverified`.
    if e23.abs() <= 1e-12 * scale && e12.abs() <= 1e-12 * scale {
        return QuantityGci {
            order: formal_p,
            extrapolated: f3,
            gci_fine_pct: 0.0,
            asymptotic_ratio: None,
            richardson_residual: None,
            status: GciConvergenceStatus::StationaryUnverified,
        };
    }

    let rel23_pct = relative_change_pct(f2, f3, 1e-9).unwrap_or(f64::INFINITY);
    let rel12_pct = relative_change_pct(f1, f2, 1e-9).unwrap_or(f64::INFINITY);

    if e12.abs() <= 1e-15 * scale {
        let denom = (r23.powf(formal_p) - 1.0).max(1e-6);
        return QuantityGci {
            order: formal_p,
            extrapolated: f3,
            gci_fine_pct: 3.0 * rel23_pct / denom,
            asymptotic_ratio: None,
            richardson_residual: None,
            status: GciConvergenceStatus::Divergent,
        };
    }
    if e23.abs() <= 1e-12 * scale {
        // Fine-grid step stagnated while coarse step changed: observed order cannot be resolved cleanly.
        return QuantityGci {
            order: formal_p,
            extrapolated: f3,
            gci_fine_pct: 0.0,
            asymptotic_ratio: None,
            richardson_residual: None,
            status: GciConvergenceStatus::OrderUnresolved,
        };
    }
    let ratio_signed = e23 / e12;
    let lim_zero = r12.ln() / r23.ln();
    if ratio_signed < 0.0 {
        let denom = (r23.powf(formal_p) - 1.0).max(1e-6);
        // General non-uniform oscillatory growth criterion: compare |e23|/ln(r23) vs |e12|/ln(r12)
        // (reduces cleanly to |e23| >= |e12| when r12 == r23).
        let status = if e23.abs() * r12.ln() >= e12.abs() * r23.ln() {
            GciConvergenceStatus::Divergent
        } else {
            GciConvergenceStatus::Oscillatory
        };
        return QuantityGci {
            order: formal_p,
            extrapolated: f3,
            gci_fine_pct: 3.0 * rel23_pct / denom,
            asymptotic_ratio: None,
            richardson_residual: None,
            status,
        };
    }

    // Exact general non-uniform Richardson monotonicity theorem:
    // For g(p) = (r23^p * (r12^p - 1)) / (r23^p - 1), g is strictly increasing on (0, +inf) with
    // lim_{p -> 0+} g(p) = ln(r12) / ln(r23). Thus a positive convergence order p > 0 exists
    // IF AND ONLY IF |e12| / |e23| > ln(r12) / ln(r23) (even when |e23| > |e12| for r23 > r12!).
    let abs_ratio = e12.abs() / e23.abs().max(1e-30);
    if !abs_ratio.is_finite() || abs_ratio <= lim_zero + 1e-12 {
        let denom = (r23.powf(formal_p) - 1.0).max(1e-6);
        return QuantityGci {
            order: formal_p,
            extrapolated: f3,
            gci_fine_pct: 3.0 * rel23_pct / denom,
            asymptotic_ratio: None,
            richardson_residual: None,
            status: GciConvergenceStatus::Divergent,
        };
    }

    let solved = solve_richardson_order_nonuniform(r12, r23, abs_ratio);
    let (p_obs, richardson_residual, has_valid_order) = match solved {
        Some((p, res)) if p.is_finite() && p >= 0.05 => (p, Some(res), true),
        _ => (formal_p.min(0.5), None, false),
    };
    // Clamp effective GCI order at `formal_p` when `p_obs > formal_p` so artificially inflated
    // observed order (e.g. non-asymptotic cancellation artifacts) cannot unconservatively collapse
    // discretization uncertainty toward zero (ASME V&V 20 / Oberkampf & Roy conservative bound).
    let p_eff = p_obs.min(formal_p);
    let denom23_obs = (r23.powf(p_obs) - 1.0).max(1e-6);
    let denom23_gci = (r23.powf(p_eff) - 1.0).max(1e-6);
    let raw_gci_fine = rel23_pct / denom23_gci;

    // Evaluate Roache's asymptotic range ratio against the FORMAL element order `formal_p`
    // (NEVER substituting `p_obs` back into its own defining equation, which is an algebraic
    // tautology collapsing to ~1.0 even for arbitrarily slow garbage orders like p_obs = 0.07!).
    let formal_denom23 = (r23.powf(formal_p) - 1.0).max(1e-6);
    let formal_denom12 = (r12.powf(formal_p) - 1.0).max(1e-6);
    let formal_gci_fine = rel23_pct / formal_denom23;
    let formal_gci_coarse = rel12_pct / formal_denom12;
    let asymp_ratio = if has_valid_order && formal_gci_fine > 1e-12 && formal_gci_coarse.is_finite()
    {
        Some(formal_gci_coarse / (r23.powf(formal_p) * formal_gci_fine))
    } else {
        None
    };
    let order_consistent_with_formal =
        has_valid_order && p_obs >= 0.5 * formal_p && p_obs <= 1.5 * formal_p;
    let in_asymptotic_range = order_consistent_with_formal
        && asymp_ratio.is_some_and(|ar| ar.is_finite() && (0.75..=1.25).contains(&ar));
    let fs = if in_asymptotic_range { 1.25 } else { 3.0 };
    let status = if !has_valid_order {
        GciConvergenceStatus::OrderUnresolved
    } else if in_asymptotic_range {
        GciConvergenceStatus::AsymptoticMonotonic
    } else {
        GciConvergenceStatus::NonAsymptoticMonotonic
    };
    let ext = f3 + e23 / denom23_obs;
    QuantityGci {
        order: p_obs,
        extrapolated: ext,
        gci_fine_pct: fs * raw_gci_fine,
        asymptotic_ratio: asymp_ratio,
        richardson_residual,
        status,
    }
}

pub fn compute_richardson_gci(
    steps: &[AdaptiveConvergenceStep],
    mesher: FemMesherKind,
) -> Option<DiscretizationEstimate> {
    if steps.len() < 3 {
        return None;
    }
    let s1 = &steps[steps.len() - 3];
    let s2 = &steps[steps.len() - 2];
    let s3 = &steps[steps.len() - 1];
    if !s1.max_displacement_mm.is_finite()
        || !s2.max_displacement_mm.is_finite()
        || !s3.max_displacement_mm.is_finite()
        || !s1.strain_energy_mj.is_finite()
        || !s2.strain_energy_mj.is_finite()
        || !s3.strain_energy_mj.is_finite()
    {
        return None;
    }

    // Prefer explicit spatial characteristic mesh sizes `h1 > h2 > h3 > 0` when recorded;
    // fall back to global `(N_{k+1} / N_k)^(1/3)` only when spatial sizes are unavailable.
    let (r12, r23, refinement_ratio_source) = match (
        s1.characteristic_h_mm,
        s2.characteristic_h_mm,
        s3.characteristic_h_mm,
    ) {
        (Some(h1), Some(h2), Some(h3))
            if h1.is_finite()
                && h2.is_finite()
                && h3.is_finite()
                && h3 > 0.0
                && h1 > h2
                && h2 > h3 =>
        {
            (h1 / h2, h2 / h3, "CharacteristicMeshSize".to_string())
        }
        _ => {
            if s1.num_elements == 0
                || s2.num_elements <= s1.num_elements
                || s3.num_elements <= s2.num_elements
            {
                return None;
            }
            (
                (s2.num_elements as f64 / s1.num_elements as f64).cbrt(),
                (s3.num_elements as f64 / s2.num_elements as f64).cbrt(),
                "ElementCountCubeRoot".to_string(),
            )
        }
    };
    if !r12.is_finite() || !r23.is_finite() || r12 <= 1.02 || r23 <= 1.02 {
        return None;
    }
    let formal_p = match mesher {
        FemMesherKind::ConformalTet10Gmsh => 2.0_f64,
        _ => 1.0_f64,
    };

    let q_u = evaluate_quantity_gci(
        s1.max_displacement_mm,
        s2.max_displacement_mm,
        s3.max_displacement_mm,
        r12,
        r23,
        formal_p,
    );
    let q_e = evaluate_quantity_gci(
        s1.strain_energy_mj,
        s2.strain_energy_mj,
        s3.strain_energy_mj,
        r12,
        r23,
        formal_p,
    );

    let monotonic = matches!(
        q_u.status,
        GciConvergenceStatus::AsymptoticMonotonic | GciConvergenceStatus::NonAsymptoticMonotonic
    ) && matches!(
        q_e.status,
        GciConvergenceStatus::AsymptoticMonotonic | GciConvergenceStatus::NonAsymptoticMonotonic
    );
    let asymptotic_range_verified = q_u.status == GciConvergenceStatus::AsymptoticMonotonic
        && q_e.status == GciConvergenceStatus::AsymptoticMonotonic;

    // Evaluate 3-grid Richardson GCI across any requested 3D local von Mises stress probes.
    let n_probes = s3.probe_von_mises_mpa.len();
    let gci_probe_stress_fine_pct: Option<f64> = if n_probes > 0 {
        let mut worst_gci = 0.0_f64;
        let mut all_valid = true;
        for k in 0..n_probes {
            match (
                s1.probe_von_mises_mpa.get(k).copied().flatten(),
                s2.probe_von_mises_mpa.get(k).copied().flatten(),
                s3.probe_von_mises_mpa.get(k).copied().flatten(),
            ) {
                (Some(p1), Some(p2), Some(p3))
                    if p1.is_finite() && p2.is_finite() && p3.is_finite() =>
                {
                    let qp = evaluate_quantity_gci(p1, p2, p3, r12, r23, formal_p);
                    let qp_mono = matches!(
                        qp.status,
                        GciConvergenceStatus::AsymptoticMonotonic
                            | GciConvergenceStatus::NonAsymptoticMonotonic
                    );
                    let p_scale = p1.abs().max(p2.abs()).max(p3.abs()).max(1e-6);
                    let p_spread_rel = (p2 - p1).abs().max((p3 - p2).abs()) / p_scale;
                    // On an exact/far-field constant stress state (e.g. uniform tensile bar),
                    // Hex8/Tet10 stress at an interior probe is already mesh-independent within
                    // iterative solver / f32-sampling tolerance (<= 0.1% spread across all 3 grids)
                    // while global displacement & strain energy confirm active monotonic refinement;
                    // any genuine oscillation or divergence (> 0.1% spread) still fails closed.
                    let qp_exact_constant_field = monotonic && p_spread_rel <= 1e-3;
                    if qp_mono && qp.gci_fine_pct.is_finite() {
                        worst_gci = worst_gci.max(qp.gci_fine_pct);
                    } else if qp_exact_constant_field {
                        let noise_bound_pct = (p_spread_rel * 300.0).min(0.5);
                        worst_gci = worst_gci.max(noise_bound_pct);
                    } else {
                        all_valid = false;
                    }
                }
                _ => {
                    all_valid = false;
                }
            }
        }
        if all_valid {
            Some(worst_gci)
        } else {
            None
        }
    } else {
        None
    };

    // Non-circular independent 4-grid verification when >= 4 refined levels exist:
    // predict limit from the 3 coarser grids ONLY, then require the 4th finest grid to land
    // STRICTLY inside the predicted 3-grid GCI band AND strictly closer to (not regressing or
    // stagnating from) the extrapolated limit for displacement, strain energy, AND every
    // configured 3D local von Mises stress probe (no `||` bypass, no 1.5% floor).
    let (
        fourth_grid_verified,
        fourth_grid_relative_error_pct,
        fourth_grid_energy_relative_error_pct,
        fourth_grid_stress_relative_error_pct,
        fourth_grid_probe_stress_verified,
    ) = if steps.len() >= 4 {
        if let Some(pred3) = compute_richardson_gci(&steps[..steps.len() - 1], mesher) {
            let s0 = &steps[steps.len() - 4];
            let u4 = s3.max_displacement_mm;
            let u3 = s2.max_displacement_mm;
            let u_ext = pred3.extrapolated_displacement_mm;
            let e4 = s3.strain_energy_mj;
            let e3 = s2.strain_energy_mj;
            let e_ext = pred3.extrapolated_strain_energy_mj;
            if [u4, u3, u_ext, e4, e3, e_ext].iter().all(|v| v.is_finite())
                && pred3.gci_disp_fine_pct.is_finite()
                && pred3.gci_energy_fine_pct.is_finite()
            {
                let scale_u = u4.abs().max(u_ext.abs()).max(1e-12);
                let err4_u_pct = ((u4 - u_ext).abs() / scale_u) * 100.0;
                let closer_u = (u4 - u_ext).abs() < (u3 - u_ext).abs();
                let within_band_u = err4_u_pct <= pred3.gci_disp_fine_pct.max(1e-6);

                let scale_e = e4.abs().max(e_ext.abs()).max(1e-12);
                let err4_e_pct = ((e4 - e_ext).abs() / scale_e) * 100.0;
                let closer_e = (e4 - e_ext).abs() < (e3 - e_ext).abs();
                let within_band_e = err4_e_pct <= pred3.gci_energy_fine_pct.max(1e-6);

                // Local 3D stress probe 4-grid check (strict when probes are configured) or
                // transparent peak-stress 4-grid discrepancy measurement when no probes exist.
                let (probe_ok_opt, stress_err_opt) = if n_probes > 0 {
                    let mut all_probes_ok = true;
                    let mut worst_err_pct = 0.0_f64;
                    let mut any_err = false;
                    for k in 0..n_probes {
                        match (
                            s0.probe_von_mises_mpa.get(k).copied().flatten(),
                            s1.probe_von_mises_mpa.get(k).copied().flatten(),
                            s2.probe_von_mises_mpa.get(k).copied().flatten(),
                            s3.probe_von_mises_mpa.get(k).copied().flatten(),
                        ) {
                            (Some(p1), Some(p2), Some(p3), Some(p4))
                                if [p1, p2, p3, p4].iter().all(|v| v.is_finite()) =>
                            {
                                let qp_coarse = evaluate_quantity_gci(
                                    p1, p2, p3, pred3.r12, pred3.r23, formal_p,
                                );
                                let qp_fine = evaluate_quantity_gci(p2, p3, p4, r12, r23, formal_p);
                                let p_ext = qp_coarse.extrapolated;
                                let scale_p = p4.abs().max(p_ext.abs()).max(1e-6);
                                let err4_p_pct = ((p4 - p_ext).abs() / scale_p) * 100.0;
                                if err4_p_pct.is_finite() {
                                    worst_err_pct = worst_err_pct.max(err4_p_pct);
                                    any_err = true;
                                }
                                let p_mono_coarse = matches!(
                                    qp_coarse.status,
                                    GciConvergenceStatus::AsymptoticMonotonic
                                        | GciConvergenceStatus::NonAsymptoticMonotonic
                                );
                                let p_mono_fine = matches!(
                                    qp_fine.status,
                                    GciConvergenceStatus::AsymptoticMonotonic
                                        | GciConvergenceStatus::NonAsymptoticMonotonic
                                );
                                let closer_p = (p4 - p_ext).abs() < (p3 - p_ext).abs();
                                let within_band_p = qp_coarse.gci_fine_pct.is_finite()
                                    && err4_p_pct <= qp_coarse.gci_fine_pct.max(1e-6);
                                if !(p_mono_coarse && p_mono_fine && closer_p && within_band_p) {
                                    all_probes_ok = false;
                                }
                            }
                            _ => {
                                all_probes_ok = false;
                            }
                        }
                    }
                    (Some(all_probes_ok), any_err.then_some(worst_err_pct))
                } else {
                    // Transparently measure 4-grid peak von Mises stress discrepancy when coarse
                    // stress is monotonic (reported without falsely blocking singular corners).
                    let qs = evaluate_quantity_gci(
                        s0.max_von_mises_mpa,
                        s1.max_von_mises_mpa,
                        s2.max_von_mises_mpa,
                        pred3.r12,
                        pred3.r23,
                        formal_p,
                    );
                    let err_s = if matches!(
                        qs.status,
                        GciConvergenceStatus::AsymptoticMonotonic
                            | GciConvergenceStatus::NonAsymptoticMonotonic
                    ) && qs.extrapolated.is_finite()
                        && s3.max_von_mises_mpa.is_finite()
                    {
                        let scale_s = s3
                            .max_von_mises_mpa
                            .abs()
                            .max(qs.extrapolated.abs())
                            .max(1e-6);
                        Some(((s3.max_von_mises_mpa - qs.extrapolated).abs() / scale_s) * 100.0)
                    } else {
                        None
                    };
                    (None, err_s)
                };

                let pred3_bands_bounded = pred3.gci_disp_fine_pct.is_finite()
                    && pred3.gci_energy_fine_pct.is_finite()
                    && pred3.gci_disp_fine_pct <= 50.0
                    && pred3.gci_energy_fine_pct <= 50.0;
                let ok = pred3.monotonic_convergence
                    && pred3_bands_bounded
                    && monotonic
                    && err4_u_pct.is_finite()
                    && err4_e_pct.is_finite()
                    && within_band_u
                    && closer_u
                    && within_band_e
                    && closer_e
                    && probe_ok_opt.unwrap_or(true);
                (
                    Some(ok),
                    Some(err4_u_pct),
                    Some(err4_e_pct),
                    stress_err_opt,
                    probe_ok_opt,
                )
            } else {
                (
                    Some(false),
                    None,
                    None,
                    None,
                    (n_probes > 0).then_some(false),
                )
            }
        } else {
            (None, None, None, None, None)
        }
    } else {
        (None, None, None, None, None)
    };

    Some(DiscretizationEstimate {
        observed_order_disp: q_u.order,
        observed_order_energy: q_e.order,
        extrapolated_displacement_mm: q_u.extrapolated,
        gci_disp_fine_pct: q_u.gci_fine_pct,
        extrapolated_strain_energy_mj: q_e.extrapolated,
        gci_energy_fine_pct: q_e.gci_fine_pct,
        monotonic_convergence: monotonic,
        asymptotic_ratio_disp: q_u.asymptotic_ratio,
        asymptotic_ratio_energy: q_e.asymptotic_ratio,
        disp_status: q_u.status,
        energy_status: q_e.status,
        asymptotic_range_verified,
        r12,
        r23,
        refinement_ratio_source,
        richardson_residual_disp: q_u.richardson_residual,
        richardson_residual_energy: q_e.richardson_residual,
        fourth_grid_verified,
        fourth_grid_relative_error_pct,
        fourth_grid_energy_relative_error_pct,
        gci_probe_stress_fine_pct,
        fourth_grid_stress_relative_error_pct,
        fourth_grid_probe_stress_verified,
    })
}

/// Exact closest point on triangle `(a, b, c)` returning `(dist_sq, [w_a, w_b, w_c])`.
fn closest_point_on_triangle_bary(
    p: [f64; 3],
    a: [f64; 3],
    b: [f64; 3],
    c: [f64; 3],
) -> (f64, [f64; 3]) {
    let sub = |u: [f64; 3], v: [f64; 3]| [u[0] - v[0], u[1] - v[1], u[2] - v[2]];
    let dot = |u: [f64; 3], v: [f64; 3]| u[0] * v[0] + u[1] * v[1] + u[2] * v[2];
    let dist_sq_bary = |w: [f64; 3]| -> (f64, [f64; 3]) {
        let q = [
            w[0] * a[0] + w[1] * b[0] + w[2] * c[0],
            w[0] * a[1] + w[1] * b[1] + w[2] * c[1],
            w[0] * a[2] + w[1] * b[2] + w[2] * c[2],
        ];
        let d = sub(p, q);
        (dot(d, d), w)
    };
    let ab = sub(b, a);
    let ac = sub(c, a);
    let ap = sub(p, a);
    let d1 = dot(ab, ap);
    let d2 = dot(ac, ap);
    if d1 <= 0.0 && d2 <= 0.0 {
        return dist_sq_bary([1.0, 0.0, 0.0]);
    }
    let bp = sub(p, b);
    let d3 = dot(ab, bp);
    let d4 = dot(ac, bp);
    if d3 >= 0.0 && d4 <= d3 {
        return dist_sq_bary([0.0, 1.0, 0.0]);
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        let v = (d1 / (d1 - d3).max(1e-30)).clamp(0.0, 1.0);
        return dist_sq_bary([1.0 - v, v, 0.0]);
    }
    let cp = sub(p, c);
    let d5 = dot(ab, cp);
    let d6 = dot(ac, cp);
    if d6 >= 0.0 && d5 <= d6 {
        return dist_sq_bary([0.0, 0.0, 1.0]);
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        let w = (d2 / (d2 - d6).max(1e-30)).clamp(0.0, 1.0);
        return dist_sq_bary([1.0 - w, 0.0, w]);
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        let w = ((d4 - d3) / ((d4 - d3) + (d5 - d6)).max(1e-30)).clamp(0.0, 1.0);
        return dist_sq_bary([0.0, 1.0 - w, w]);
    }
    let sum_area = va + vb + vc;
    if !sum_area.is_finite() || sum_area <= 1e-30 {
        let cand = [
            dist_sq_bary([1.0, 0.0, 0.0]),
            dist_sq_bary([0.0, 1.0, 0.0]),
            dist_sq_bary([0.0, 0.0, 1.0]),
        ];
        return cand
            .into_iter()
            .min_by(|x, y| x.0.total_cmp(&y.0))
            .unwrap_or((f64::INFINITY, [1.0, 0.0, 0.0]));
    }
    let v = (vb / sum_area).clamp(0.0, 1.0);
    let w = (vc / sum_area).clamp(0.0, 1.0 - v);
    dist_sq_bary([(1.0 - v - w).max(0.0), v, w])
}

/// Detects a mesh-refinement stress singularity using `ln(r)`-normalized growth exponents
/// `alpha = ln(s_k / s_{k-1}) / ln(r_k)` and normalized slopes `(s_k - s_{k-1}) / ln(r_k)`.
///
/// Normalizes the observed relative stress rise to a reference mesh doubling (`r_ref = 2.0`),
/// `sd_norm_2 = (1 - 2^(-alpha_23)) * 100%`, so small refinement ratios (e.g. `r = 1.1` on a
/// Williams corner singularity `sigma ~ h^(-0.45)`) cannot hide behind a small raw step delta `sd`.
///
/// Returns `Some((alpha_23, is_diverging_power_law))` when `sd_norm_2 > (2.5 * target_stress_pct).max(12.0)`.
/// `is_diverging_power_law` is `true` when the `ln(r)`-normalized slope is non-decaying
/// (`slope_23 >= 0.90 * slope_12`), distinguishing genuine power-law/logarithmic singularities from
/// smooth monotonic convergence from below.
fn detect_stress_singularity_ln_r(
    s0: f64,
    s1: f64,
    s2: f64,
    r12: f64,
    r23: f64,
    target_stress_pct: f64,
) -> Option<(f64, bool)> {
    if ![s0, s1, s2, r12, r23, target_stress_pct]
        .iter()
        .all(|v| v.is_finite())
        || s0 <= 0.0
        || !(s2 > s1 && s1 > s0)
        || r12 <= 1.02
        || r23 <= 1.02
    {
        return None;
    }
    let ln_r12 = r12.ln();
    let ln_r23 = r23.ln();
    if ln_r12 <= 1e-9 || ln_r23 <= 1e-9 {
        return None;
    }
    let alpha_23 = (s2 / s1).ln() / ln_r23;
    let slope_12 = (s1 - s0) / ln_r12;
    let slope_23 = (s2 - s1) / ln_r23;
    let sd_norm_2_pct = (1.0 - 2.0_f64.powf(-alpha_23)) * 100.0;
    let thresh_pct = (2.5 * target_stress_pct).max(12.0);
    let is_diverging_power_law = slope_23 >= 0.90 * slope_12 && sd_norm_2_pct > thresh_pct;
    if sd_norm_2_pct > thresh_pct {
        Some((alpha_23, is_diverging_power_law))
    } else {
        None
    }
}

/// Automatically refines the FEM mesh until displacement, Clapeyron strain energy, and stresses
/// (or user probe points) stabilize within [`AdaptiveConvergenceConfig`] tolerances, checking
/// DOF & RAM budgets BEFORE solving, never interpreting missing stress probes as 0 MPa, and
/// reporting Richardson/GCI discretization error when >= 3 meshes are solved.
pub fn run_adaptive_mesh_convergence(
    solid: &BrepSolid,
    mesh: &RenderMesh,
    mass_props: &MassProperties,
    base_cfg: &FemConfig,
    adaptive_cfg: &AdaptiveConvergenceConfig,
    registry: Option<&crate::tnp::TnpRegistry>,
    ctx: &crate::job::JobContext,
) -> AdaptiveConvergenceReport {
    let start_res = adaptive_cfg.start_resolution.clamp(4, 18);
    let max_res = adaptive_cfg.max_resolution.clamp(start_res, 18);
    let step_res = adaptive_cfg.resolution_step.max(1);
    let max_dofs = adaptive_cfg.max_dofs.max(300);
    let max_mem = adaptive_cfg.max_memory_bytes.max(1_048_576);
    let target_disp = adaptive_cfg.target_disp_rel_pct.clamp(0.1, 25.0);
    let target_energy = adaptive_cfg.target_energy_rel_pct.clamp(0.1, 25.0);
    let target_stress = adaptive_cfg.target_stress_rel_pct.clamp(0.2, 30.0);

    if let Err(msg) = verify_solid_matches_mesh_and_mass_props(solid, mesh, mass_props) {
        return AdaptiveConvergenceReport {
            verdict: ConvergenceVerdict::Failed,
            verification_level: FemVerificationLevel::Unverified,
            discretization_estimate: None,
            steps: Vec::new(),
            final_result: None,
            singularity_suspected: false,
            summary_de: format!(
                "Adaptive FEM-Netzkonvergenz blockiert (Pre-Solve-Provenienzpruefung fehlgeschlagen): {msg}"
            ),
            warnings: vec![msg],
        };
    }

    let bbox_diag = ((mass_props.bbox_max[0] - mass_props.bbox_min[0]).powi(2)
        + (mass_props.bbox_max[1] - mass_props.bbox_min[1]).powi(2)
        + (mass_props.bbox_max[2] - mass_props.bbox_min[2]).powi(2))
    .sqrt()
    .max(1.0);
    let max_surface_tol = (bbox_diag * 0.05).max(1.0);

    // Pre-validate optional 3D stress probe points in exact f64 (preserving floating-origin
    // precision and NEVER mutating `mesh.positions` or breaking `vert_face_ids` / B-Rep BCs).
    // Valid interior points (OCCT BRepClass3d_SolidClassifier) or points within `max_surface_tol`
    // of the B-Rep surface are evaluated directly on each solved 3D volume mesh via shape-function
    // interpolation; out-of-domain or non-finite probes stay `None` (NEVER coerced to 0.0 MPa!).
    let finite_probes: Vec<[f64; 3]> = adaptive_cfg
        .probe_points_mm
        .iter()
        .copied()
        .filter(|pt| pt[0].is_finite() && pt[1].is_finite() && pt[2].is_finite())
        .collect();
    let inside_flags = if finite_probes.is_empty() {
        Vec::new()
    } else {
        solid.classify_points_in_solid(&finite_probes)
    };
    let mut finite_cursor = 0usize;
    let validated_probes: Vec<Option<[f64; 3]>> = adaptive_cfg
        .probe_points_mm
        .iter()
        .map(|&pt| {
            if !pt[0].is_finite() || !pt[1].is_finite() || !pt[2].is_finite() {
                return None;
            }
            let is_inside = inside_flags.get(finite_cursor).copied().unwrap_or(false);
            finite_cursor += 1;
            let mut valid = is_inside;
            if !valid {
                let n_verts = mesh.positions.len();
                let mut best_d2 = f64::INFINITY;
                for tri in mesh.indices.as_chunks::<3>().0 {
                    let (i0, i1, i2) = (tri[0] as usize, tri[1] as usize, tri[2] as usize);
                    if i0 >= n_verts || i1 >= n_verts || i2 >= n_verts {
                        continue;
                    }
                    let (Some(p0), Some(p1), Some(p2)) = (
                        mesh.world_position_f64(i0),
                        mesh.world_position_f64(i1),
                        mesh.world_position_f64(i2),
                    ) else {
                        continue;
                    };
                    let (d2, _bary) = closest_point_on_triangle_bary(pt, p0, p1, p2);
                    if d2 < best_d2 {
                        best_d2 = d2;
                    }
                }
                valid = best_d2.sqrt() <= max_surface_tol;
            }
            valid.then_some(pt)
        })
        .collect();

    let mut steps: Vec<AdaptiveConvergenceStep> = Vec::new();
    let mut warnings: Vec<String> = Vec::new();
    let mut final_result: Option<FemResult> = None;

    let mut cur_res = start_res;
    let total_planned = ((max_res - start_res) / step_res + 1).max(1) as f32;
    let mut step_idx = 0usize;

    while cur_res <= max_res {
        if let Err(je) = ctx.consume_fuel(1) {
            return AdaptiveConvergenceReport {
                verdict: ConvergenceVerdict::Cancelled,
                verification_level: FemVerificationLevel::Unverified,
                discretization_estimate: compute_richardson_gci(&steps, base_cfg.mesher),
                steps,
                final_result,
                singularity_suspected: false,
                summary_de: format!("Adaptive FEM-Netzkonvergenz abgebrochen: {je}"),
                warnings,
            };
        }

        // Pre-solve DOF & RAM budget check BEFORE allocating mesh or invoking the solver!
        let (est_dofs, est_bytes) = estimate_fem_dofs_and_memory_bytes(
            cur_res,
            base_cfg.mesher,
            mass_props.bbox_min,
            mass_props.bbox_max,
        );
        if est_dofs > max_dofs || est_bytes > max_mem {
            warnings.push(format!(
                "Vorab-Budgetgrenze bei Aufloesung {cur_res} ueberschritten (geschaetzt ~{est_dofs} DOFs / {:.1} MiB vs. Budget {max_dofs} DOFs / {:.1} MiB): kontrollierter Abbruch vor Solver-Start.",
                est_bytes as f64 / (1024.0 * 1024.0),
                max_mem as f64 / (1024.0 * 1024.0)
            ));
            break;
        }

        ctx.set_progress((step_idx as f32) / total_planned);
        step_idx += 1;

        let mut cfg = base_cfg.clone();
        cfg.grid_resolution = cur_res;
        let step_ctx = ctx.with_resource_limits(Some(max_dofs), Some(max_mem));
        let presolve_proof = match capture_presolve_fem_proof(
            solid, mesh, mass_props, &cfg, registry, None, None,
        ) {
            Ok(proof) => proof,
            Err(msg) => {
                warnings.push(msg.clone());
                return AdaptiveConvergenceReport {
                        verdict: ConvergenceVerdict::Failed,
                        verification_level: FemVerificationLevel::Unverified,
                        discretization_estimate: compute_richardson_gci(&steps, base_cfg.mesher),
                        steps,
                        final_result,
                        singularity_suspected: false,
                        summary_de: format!(
                            "Adaptive FEM-Netzkonvergenz fehlgeschlagen bei Aufloesung {cur_res} (Pre-Solve-Bindung): {msg}"
                        ),
                        warnings,
                    };
            }
        };
        let mut discrete_proof = None;
        let mut probe_vm: Vec<Option<f64>> = vec![None; validated_probes.len()];
        let probe_req = (!validated_probes.is_empty()).then(|| VolumeProbeEval {
            probes: &validated_probes,
            surface_tol_mm: max_surface_tol,
            out_vm_mpa: &mut probe_vm,
        });
        let mut res = run_fem_analysis_with_tnp_inner(
            solid,
            mesh,
            mass_props,
            &cfg,
            registry,
            &step_ctx,
            &mut discrete_proof,
            probe_req,
        );
        if res.status == FemStatus::Cancelled {
            res.seal_integrity_from_presolve(presolve_proof, discrete_proof);
            return AdaptiveConvergenceReport {
                verdict: ConvergenceVerdict::Cancelled,
                verification_level: FemVerificationLevel::Unverified,
                discretization_estimate: compute_richardson_gci(&steps, base_cfg.mesher),
                steps,
                final_result,
                singularity_suspected: false,
                summary_de: "Adaptive FEM-Netzkonvergenz wurde abgebrochen.".into(),
                warnings,
            };
        }
        if res.status == FemStatus::ResourceBudgetExceeded {
            warnings.extend(res.errors.clone());
            break;
        }
        if res.status != FemStatus::Valid || !res.converged {
            res.seal_integrity_from_presolve(presolve_proof, discrete_proof);
            warnings.extend(res.errors.clone());
            return AdaptiveConvergenceReport {
                verdict: ConvergenceVerdict::Failed,
                verification_level: FemVerificationLevel::Unverified,
                discretization_estimate: compute_richardson_gci(&steps, base_cfg.mesher),
                steps,
                final_result: Some(res),
                singularity_suspected: false,
                summary_de: format!(
                    "Adaptive FEM-Netzkonvergenz fehlgeschlagen bei Aufloesung {cur_res}: {}",
                    warnings.join("; ")
                ),
                warnings,
            };
        }

        // Preserve exact probe count (missing/out-of-volume probes remain `None`).
        probe_vm.resize(validated_probes.len(), None);
        res.seal_integrity_from_presolve(presolve_proof, discrete_proof);

        let (disp_delta, energy_delta, stress_delta) = if let Some(prev) = steps.last() {
            (
                relative_change_pct(prev.max_displacement_mm, res.max_displacement_mm, 1e-9),
                relative_change_pct(prev.strain_energy_mj, res.strain_energy_mj, 1e-9),
                relative_change_pct(prev.max_von_mises_mpa, res.max_von_mises_mpa, 1e-6),
            )
        } else {
            (None, None, None)
        };

        let cur_dofs = res.num_dofs;
        let cur_elems = res.num_elements;
        let characteristic_h_mm = match base_cfg.mesher {
            FemMesherKind::VoxelHex8 => {
                let span = [
                    (mass_props.bbox_max[0] - mass_props.bbox_min[0])
                        .abs()
                        .max(1e-3),
                    (mass_props.bbox_max[1] - mass_props.bbox_min[1])
                        .abs()
                        .max(1e-3),
                    (mass_props.bbox_max[2] - mass_props.bbox_min[2])
                        .abs()
                        .max(1e-3),
                ];
                let [nx, ny, nz] = compute_adaptive_hex8_grid(span, cur_res);
                let h_eff =
                    ((span[0] / nx as f64) * (span[1] / ny as f64) * (span[2] / nz as f64)).cbrt();
                (h_eff.is_finite() && h_eff > 1e-9).then_some(h_eff)
            }
            _ => {
                (mass_props.volume_mm3.is_finite() && mass_props.volume_mm3 > 1e-9 && cur_elems > 0)
                    .then_some((mass_props.volume_mm3 / (cur_elems as f64)).cbrt())
            }
        };
        steps.push(AdaptiveConvergenceStep {
            grid_resolution: cur_res,
            num_elements: cur_elems,
            num_dofs: cur_dofs,
            characteristic_h_mm,
            max_displacement_mm: res.max_displacement_mm,
            strain_energy_mj: res.strain_energy_mj,
            max_von_mises_mpa: res.max_von_mises_mpa,
            probe_von_mises_mpa: probe_vm,
            disp_delta_pct: disp_delta,
            energy_delta_pct: energy_delta,
            stress_delta_pct: stress_delta,
            equilibrium_error_rel: res.equilibrium_error_rel,
            elapsed_ms: res.elapsed_ms,
        });
        final_result = Some(res);

        // If any requested probe point could not be measured, block false convergence -> NotVerified!
        let missing_probe = steps
            .last()
            .is_some_and(|s| s.probe_von_mises_mpa.iter().any(|p| p.is_none()));
        if missing_probe {
            warnings.push(
                "Mindestens ein angeforderter 3D-Spannungs-Sondenpunkt liegt ausserhalb des Netzes oder hat keinen gueltigen Messwert (NOT_VERIFIED)."
                    .into(),
            );
            ctx.set_progress(1.0);
            return AdaptiveConvergenceReport {
                verdict: ConvergenceVerdict::NotVerified,
                verification_level: FemVerificationLevel::Unverified,
                discretization_estimate: compute_richardson_gci(&steps, base_cfg.mesher),
                steps,
                final_result,
                singularity_suspected: false,
                summary_de: "NOT_VERIFIED: Angeforderter FEM-Sondenpunkt nicht messbar.".into(),
                warnings,
            };
        }

        // Evaluate stopping criteria once >= 2 meaningfully refined levels exist (r > 1.02)
        if steps.len() >= 2 {
            let prev = &steps[steps.len() - 2];
            let last = &steps[steps.len() - 1];
            let pair_refinement_ratio = |a: &AdaptiveConvergenceStep,
                                         b: &AdaptiveConvergenceStep|
             -> f64 {
                match (a.characteristic_h_mm, b.characteristic_h_mm) {
                    (Some(ha), Some(hb)) if ha.is_finite() && hb.is_finite() && hb > 0.0 => ha / hb,
                    _ => {
                        if a.num_elements > 0 && b.num_elements > a.num_elements {
                            (b.num_elements as f64 / a.num_elements as f64).cbrt()
                        } else {
                            1.0
                        }
                    }
                }
            };
            let step_refinement_ratio = pair_refinement_ratio(prev, last);
            let refined = last.num_elements > prev.num_elements && step_refinement_ratio > 1.02;
            let dd = last.disp_delta_pct.unwrap_or(f64::INFINITY);
            let ed = last.energy_delta_pct.unwrap_or(f64::INFINITY);
            let sd = last.stress_delta_pct.unwrap_or(f64::INFINITY);

            let probes_ok = if last.probe_von_mises_mpa.is_empty() {
                true
            } else {
                last.probe_von_mises_mpa
                    .iter()
                    .zip(&prev.probe_von_mises_mpa)
                    .all(|(c_opt, p_opt)| match (p_opt, c_opt) {
                        (Some(p), Some(c)) => {
                            relative_change_pct(*p, *c, 1e-3).is_some_and(|d| d <= target_stress)
                        }
                        _ => false,
                    })
            };

            let singularity_hit = if steps.len() >= 3
                && refined
                && dd <= target_disp
                && ed <= target_energy
                && probes_ok
            {
                let prev2 = &steps[steps.len() - 3];
                let r12 = pair_refinement_ratio(prev2, prev);
                detect_stress_singularity_ln_r(
                    prev2.max_von_mises_mpa,
                    prev.max_von_mises_mpa,
                    last.max_von_mises_mpa,
                    r12,
                    step_refinement_ratio,
                    target_stress,
                )
            } else {
                None
            };
            let diverging_singularity_blocks_pass = last.probe_von_mises_mpa.is_empty()
                && singularity_hit.is_some_and(|(_, is_div)| is_div);

            if refined
                && dd <= target_disp
                && ed <= target_energy
                && sd <= target_stress
                && probes_ok
                && !diverging_singularity_blocks_pass
            {
                let disc = compute_richardson_gci(&steps, base_cfg.mesher);
                // P0 guard: when 3-grid Richardson verification is required (default), NEVER emit
                // `ConvergenceVerdict::Converged` after only 2 grids or when `disc` is `None`!
                // Likewise, when `require_4grid_verification` is enabled, require >= 4 grids with
                // `fourth_grid_verified == Some(true)`.
                if adaptive_cfg.require_3grid_richardson && (steps.len() < 3 || disc.is_none()) {
                    if steps.len() >= 3 {
                        warnings.push(
                            "3-Netz-Richardson-GCI konnte nicht berechnet werden — kein Konvergenz-PASS ohne GCI-Nachweis."
                                .into(),
                        );
                    }
                    // Continue refining to at least a 3rd grid so Richardson/GCI can be verified.
                } else if adaptive_cfg.require_4grid_verification
                    && (steps.len() < 4
                        || disc
                            .as_ref()
                            .is_none_or(|g| g.fourth_grid_verified != Some(true)))
                {
                    if steps.len() >= 4 {
                        warnings.push(
                            "Verpflichtende unabhaengige 4-Netz-Pruefung nicht bestanden (fourth_grid_verified != true) — kein Konvergenz-PASS."
                                .into(),
                        );
                    }
                    // Continue refining to obtain verified 4th grid.
                } else {
                    let max_gci_disp = adaptive_cfg
                        .max_gci_disp_pct
                        .filter(|v| v.is_finite() && *v > 0.0)
                        .unwrap_or_else(|| (target_disp * 2.0).max(0.5));
                    let max_gci_energy = adaptive_cfg
                        .max_gci_energy_pct
                        .filter(|v| v.is_finite() && *v > 0.0)
                        .unwrap_or_else(|| (target_energy * 2.0).max(0.5));
                    let unverified_or_non_convergent_3grid = disc.as_ref().is_some_and(|g| {
                        matches!(
                            g.disp_status,
                            GciConvergenceStatus::Oscillatory
                                | GciConvergenceStatus::Divergent
                                | GciConvergenceStatus::StationaryUnverified
                                | GciConvergenceStatus::OrderUnresolved
                                | GciConvergenceStatus::InsufficientRefinement
                        ) || matches!(
                            g.energy_status,
                            GciConvergenceStatus::Oscillatory
                                | GciConvergenceStatus::Divergent
                                | GciConvergenceStatus::StationaryUnverified
                                | GciConvergenceStatus::OrderUnresolved
                                | GciConvergenceStatus::InsufficientRefinement
                        )
                    });
                    let has_stress_probes = !last.probe_von_mises_mpa.is_empty();
                    let max_gci_stress = (target_stress * 2.0).max(1.0);
                    let failed_probe_gci_3grid = has_stress_probes
                        && disc.as_ref().is_some_and(|g| {
                            g.gci_probe_stress_fine_pct
                                .is_none_or(|p| !p.is_finite() || p > max_gci_stress)
                        });
                    let excessive_gci_3grid = disc.as_ref().is_some_and(|g| {
                        !g.gci_disp_fine_pct.is_finite()
                            || !g.gci_energy_fine_pct.is_finite()
                            || g.gci_disp_fine_pct > max_gci_disp
                            || g.gci_energy_fine_pct > max_gci_energy
                    }) || failed_probe_gci_3grid;
                    // P0 guard: even when `require_4grid_verification == false`, an explicitly
                    // FAILED 4th-grid verification (`Some(false)`) MUST ALWAYS block `Converged`!
                    let failed_4grid = disc
                        .as_ref()
                        .is_some_and(|g| g.fourth_grid_verified == Some(false));
                    if unverified_or_non_convergent_3grid || excessive_gci_3grid || failed_4grid {
                        if failed_4grid {
                            warnings.push(format!(
                                "Unabhaengige 4-Netz-Pruefung fehlgeschlagen (4.-Netz-Abweichung {:.2}% ausserhalb der 3-Netz-Richardson-Vorhersage) — Konvergenz-PASS blockiert.",
                                disc.as_ref()
                                    .and_then(|g| g.fourth_grid_relative_error_pct)
                                    .unwrap_or(f64::NAN)
                            ));
                        } else if disc.as_ref().is_some_and(|g| {
                            g.disp_status == GciConvergenceStatus::StationaryUnverified
                                || g.energy_status == GciConvergenceStatus::StationaryUnverified
                        }) {
                            warnings.push(
                                "3-Netz-Richardson-Pruefung meldet StationaryUnverified (identische Werte ueber 3 Netze — kein automatisches Konvergenz-PASS)."
                                    .into(),
                            );
                        } else if disc.as_ref().is_some_and(|g| {
                            g.disp_status == GciConvergenceStatus::OrderUnresolved
                                || g.energy_status == GciConvergenceStatus::OrderUnresolved
                        }) {
                            warnings.push(
                                "3-Netz-Richardson-Ordnung nicht eindeutig verifiziert (OrderUnresolved — kein automatisches Konvergenz-PASS)."
                                    .into(),
                            );
                        } else if failed_probe_gci_3grid {
                            warnings.push(format!(
                                "3-Netz-GCI der konfigurierten 3D-Spannungssonden nicht konvergiert oder ueberschreitet Limit (GCI_probe <= {max_gci_stress:.2}%) — kein Konvergenz-PASS."
                            ));
                        } else if excessive_gci_3grid {
                            warnings.push(format!(
                                "3-Netz-GCI-Diskretisierungsunsicherheit ueberschreitet zulaessiges Limit (GCI_u <= {max_gci_disp:.2}%, GCI_E <= {max_gci_energy:.2}%) trotz kleinem Stufenschritt — weitere Verfeinerung erforderlich."
                            ));
                        } else {
                            warnings.push(
                                "3-Netz-Richardson-Pruefung zeigt oszillierendes, divergierendes oder unzureichend verfeinertes Verhalten (kein gesichertes Konvergenz-PASS)."
                                    .into(),
                            );
                        }
                    } else {
                        let verification_level = if disc
                            .as_ref()
                            .is_some_and(|g| g.fourth_grid_verified == Some(true))
                        {
                            FemVerificationLevel::FourGridVerified
                        } else if disc.is_some() {
                            FemVerificationLevel::ThreeGridVerified
                        } else {
                            FemVerificationLevel::NumericalConvergence
                        };
                        let gci_suffix = disc
                            .as_ref()
                            .map(|g| {
                                format!(
                                    ", GCI_u={:.2}% (p={:.2}), GCI_E={:.2}% (p={:.2})",
                                    g.gci_disp_fine_pct,
                                    g.observed_order_disp,
                                    g.gci_energy_fine_pct,
                                    g.observed_order_energy
                                )
                            })
                            .unwrap_or_default();
                        ctx.set_progress(1.0);
                        return AdaptiveConvergenceReport {
                            verdict: ConvergenceVerdict::Converged,
                            verification_level,
                            summary_de: format!(
                                "Konvergiert ({verification_level:?}) nach {} Stufen (res={}, {} Elemente, dU={dd:.2}%, dE={ed:.2}%, dSigma={sd:.2}%{gci_suffix}).",
                                steps.len(),
                                last.grid_resolution,
                                last.num_elements
                            ),
                            discretization_estimate: disc,
                            steps,
                            final_result,
                            singularity_suspected: false,
                            warnings,
                        };
                    }
                }
            }

            // Stress singularity detection (normalized by ln(r)): >= 3 levels, global displacement &
            // strain energy converged, probes (if any) converged, yet peak von Mises grows sharply
            // with refinement (including Williams corner singularities at small refinement ratio r).
            if let Some((alpha_23, _is_div)) = singularity_hit {
                let s0 = steps[steps.len() - 3].max_von_mises_mpa;
                let s1 = prev.max_von_mises_mpa;
                let s2 = last.max_von_mises_mpa;
                warnings.push(format!(
                    "Spannungssingularitaet vermutet: Verschiebung (dU={dd:.2}%) und Dehnenergie (dE={ed:.2}%) sind konvergiert, aber Max-Spannung steigt monoton ({s0:.1} -> {s1:.1} -> {s2:.1} MPa, +{sd:.1}%, ln(r)-Exponent alpha={alpha_23:.2}). Bitte Auswertung an Sondenpunkten oder Kerbradius verrunden."
                ));
                let disc = compute_richardson_gci(&steps, base_cfg.mesher);
                ctx.set_progress(1.0);
                return AdaptiveConvergenceReport {
                    verdict: ConvergenceVerdict::StressSingularityDetected,
                    verification_level: FemVerificationLevel::Unverified,
                    summary_de: format!(
                        "Globale Steifigkeit konvergiert (dU={dd:.2}%, dE={ed:.2}%), aber lokale Spannungssingularitaet erkannt ({s0:.1} -> {s1:.1} -> {s2:.1} MPa, alpha={alpha_23:.2})."
                    ),
                    discretization_estimate: disc,
                    steps,
                    final_result,
                    singularity_suspected: true,
                    warnings,
                };
            }
        }

        if cur_dofs >= max_dofs || cur_res + step_res > max_res {
            break;
        }
        cur_res += step_res;
    }

    ctx.set_progress(1.0);
    let disc = compute_richardson_gci(&steps, base_cfg.mesher);
    let summary_de = if let Some(last) = steps.last() {
        format!(
            "Ressourcenbudget erreicht nach {} Stufen (res={}, {} DOFs, dU={:.2}%, dSigma={:.2}%).",
            steps.len(),
            last.grid_resolution,
            last.num_dofs,
            last.disp_delta_pct.unwrap_or(f64::NAN),
            last.stress_delta_pct.unwrap_or(f64::NAN)
        )
    } else {
        "Ressourcenbudget vor dem ersten Solver-Lauf ueberschritten (kontrollierter Abbruch)."
            .into()
    };
    AdaptiveConvergenceReport {
        verdict: ConvergenceVerdict::BudgetExhausted,
        verification_level: FemVerificationLevel::Unverified,
        discretization_estimate: disc,
        steps,
        final_result,
        singularity_suspected: false,
        summary_de,
        warnings,
    }
}

struct ModalAssembly {
    mesher_used: String,
    num_elements: usize,
    node_coords: Vec<[f64; 3]>,
    csr_cols: Vec<Vec<(usize, f64)>>,
    inv_diag: Vec<f64>,
    mass_diag: Vec<f64>,
    free_dofs: Vec<usize>,
    search_radius: f64,
    warnings: Vec<String>,
    discrete_volume_mesh_sha256: String,
    discrete_bc_sha256: String,
}

fn fail_modal(
    status: FemStatus,
    mesher_used: impl Into<String>,
    t0: Instant,
    mut warnings: Vec<String>,
    msg: impl Into<String>,
) -> ModalAnalysisResult {
    let mesher_str = mesher_used.into();
    let elem_type = ModalElementType::from_mesher_label(&mesher_str);
    let reason = msg.into();
    warnings.push(reason.clone());
    let overall_verdict = if status == FemStatus::Cancelled {
        crate::verify::OverallEngineeringVerdict::NotVerified
    } else {
        crate::verify::OverallEngineeringVerdict::Fail
    };
    ModalAnalysisResult {
        status,
        mesher_used: mesher_str.clone(),
        num_elements: 0,
        num_nodes: 0,
        modes: Vec::new(),
        elapsed_ms: t0.elapsed().as_secs_f64() * 1000.0,
        warnings,
        integrity: None,
        numerical_eigen_converged: false,
        model_provenance: ModalModelProvenance {
            model_kind: ModalModelKind::Continuum3DFea,
            element_type: elem_type,
            mesher_used: mesher_str,
            num_elements: 0,
            num_nodes: 0,
            grid_resolution: 0,
            boundary_condition: "FailedBeforeSolve".into(),
            material_name: String::new(),
            youngs_modulus_mpa: 0.0,
            poissons_ratio: 0.0,
            density_g_cm3: 0.0,
            mass_source: "NotAssembled".into(),
            not_equivalent_to_1d_campbell: true,
            externally_physically_validated: false,
        },
        convergence: ModalConvergenceEvidence {
            status: ModalConvergenceStatus::SingleMeshUnverified,
            converged: false,
            mesh_levels_evaluated: 0,
            coarse_num_elements: None,
            fine_num_elements: None,
            max_frequency_change_pct: None,
            min_mode_shape_correlation_mac: None,
            max_allowed_frequency_change_pct: 5.0,
            min_required_mac: 0.80,
            tracked_modes: Vec::new(),
            analytical_reference_hz: None,
            analytical_relative_error_pct: None,
            summary: format!("Modal solve failed ({status:?}): {reason}"),
        },
        release_bindable: false,
        overall_verdict,
        mode_shape_fields: None,
    }
}

/// Scale-invariant Jacobi-preconditioned Conjugate Gradient solver for `K * x = rhs` with
/// cooperative `JobContext` cancellation and deadline checks.
fn solve_pcg_modal(
    csr_cols: &[Vec<(usize, f64)>],
    inv_diag: &[f64],
    rhs: &[f64],
    rel_tol: f64,
    max_iters: usize,
    ctx: &crate::job::JobContext,
) -> Result<Vec<f64>, PcgError> {
    let ndof = rhs.len();
    if rhs.iter().any(|v| !v.is_finite()) {
        return Err(PcgError::NotConverged(0));
    }
    let rhs_norm = rhs.iter().map(|v| v * v).sum::<f64>().sqrt();
    if !rhs_norm.is_finite() {
        return Err(PcgError::NotConverged(0));
    }
    if rhs_norm < 1e-30 {
        return Ok(vec![0.0_f64; ndof]);
    }
    solve_pcg_linear_ctx(csr_cols, inv_diag, rhs, rel_tol, max_iters, ctx).map(|(u, _)| u)
}

/// Cyclic Jacobi symmetric eigenvalue solver for small dense `q x q` Rayleigh-Ritz matrices.
/// Returns `(eigenvalues_asc, eigenvectors_cols)` where `eigenvectors_cols[j]` is the j-th eigenvector.
fn jacobi_symmetric_eigen(mut a: Vec<Vec<f64>>) -> (Vec<f64>, Vec<Vec<f64>>) {
    let q = a.len();
    if q == 0 {
        return (Vec::new(), Vec::new());
    }
    for i in 0..q {
        for j in (i + 1)..q {
            let avg = 0.5 * (a[i][j] + a[j][i]);
            a[i][j] = avg;
            a[j][i] = avg;
        }
    }
    let mut z = vec![vec![0.0_f64; q]; q];
    for (i, row) in z.iter_mut().enumerate() {
        row[i] = 1.0;
    }

    for _sweep in 0..60 {
        let mut max_off = 0.0_f64;
        let max_diag = (0..q).map(|i| a[i][i].abs()).fold(1e-30_f64, f64::max);
        for p in 0..q {
            for r in (p + 1)..q {
                let apq = a[p][r];
                if apq.abs() <= 1e-15 * max_diag {
                    continue;
                }
                max_off = max_off.max(apq.abs());
                let tau = (a[r][r] - a[p][p]) / (2.0 * apq);
                let t = if tau >= 0.0 {
                    1.0 / (tau + (1.0 + tau * tau).sqrt())
                } else {
                    -1.0 / (-tau + (1.0 + tau * tau).sqrt())
                };
                let c = 1.0 / (1.0 + t * t).sqrt();
                let s = t * c;

                let app = a[p][p];
                let arr = a[r][r];
                a[p][p] = app - t * apq;
                a[r][r] = arr + t * apq;
                a[p][r] = 0.0;
                a[r][p] = 0.0;

                for k in 0..q {
                    if k == p || k == r {
                        continue;
                    }
                    let akp = a[k][p];
                    let akr = a[k][r];
                    a[k][p] = c * akp - s * akr;
                    a[p][k] = a[k][p];
                    a[k][r] = s * akp + c * akr;
                    a[r][k] = a[k][r];
                }
                for row in &mut z {
                    let zkp = row[p];
                    let zkr = row[r];
                    row[p] = c * zkp - s * zkr;
                    row[r] = s * zkp + c * zkr;
                }
            }
        }
        if max_off <= 1e-13 * max_diag {
            break;
        }
    }

    let mut order: Vec<usize> = (0..q).collect();
    order.sort_by(|&i, &j| a[i][i].total_cmp(&a[j][j]));
    let vals: Vec<f64> = order.iter().map(|&i| a[i][i]).collect();
    let vecs: Vec<Vec<f64>> = order
        .iter()
        .map(|&col| (0..q).map(|row| z[row][col]).collect())
        .collect();
    (vals, vecs)
}

type ModalCsrMatrix = (Vec<Vec<(usize, f64)>>, Vec<f64>, Vec<usize>);

fn finalize_modal_csr(
    ndof: usize,
    mut rows: Vec<HashMap<usize, f64>>,
    fixed_dof: &[bool],
    mass_diag: &mut [f64],
) -> ModalCsrMatrix {
    let mut elim_dof = vec![false; ndof];
    for i in 0..ndof {
        let diag = rows[i].get(&i).copied().unwrap_or(0.0);
        if fixed_dof[i]
            || rows[i].is_empty()
            || !mass_diag[i].is_finite()
            || mass_diag[i] <= 1e-24
            || !diag.is_finite()
            || diag <= 0.0
        {
            elim_dof[i] = true;
            mass_diag[i] = 0.0;
        }
    }
    let mut csr_cols: Vec<Vec<(usize, f64)>> = Vec::with_capacity(ndof);
    let mut inv_diag = vec![1.0_f64; ndof];
    let mut free_dofs = Vec::new();
    for i in 0..ndof {
        if elim_dof[i] {
            csr_cols.push(vec![(i, 1.0)]);
            inv_diag[i] = 1.0;
        } else {
            let diag = rows[i].get(&i).copied().unwrap_or(1.0);
            inv_diag[i] = 1.0 / diag;
            let mut entries: Vec<(usize, f64)> =
                rows[i].drain().filter(|&(c, _)| !elim_dof[c]).collect();
            entries.sort_unstable_by_key(|&(c, _)| c);
            csr_cols.push(entries);
            free_dofs.push(i);
        }
    }
    (csr_cols, inv_diag, free_dofs)
}

#[allow(clippy::too_many_arguments)]
fn assemble_modal_tet10(
    gmsh_bin: &Path,
    solid: &BrepSolid,
    mesh: &RenderMesh,
    mass_props: &MassProperties,
    cfg: &FemConfig,
    rho_tonne_per_mm3: f64,
    num_modes: usize,
    ctx: &crate::job::JobContext,
) -> Result<ModalAssembly, (FemStatus, String, Vec<String>)> {
    let e_mpa = cfg.material.youngs_modulus_mpa();
    let nu = cfg.material.poissons_ratio();
    let base_clmax = compute_gmsh_clmax(
        mass_props.bbox_min,
        mass_props.bbox_max,
        cfg.grid_resolution,
    );
    let ValidatedTet10Mesh {
        node_coords,
        mut tets,
        strategy_used,
        effective_clmax_mm: clmax,
        mut warnings,
    } = generate_validated_tet10_mesh(gmsh_bin, solid, mass_props, base_clmax, "modal10", ctx)
        .map_err(|e| {
            let st = if e.starts_with("CANCELLED:") || ctx.is_cancelled() {
                FemStatus::Cancelled
            } else {
                FemStatus::MeshingFailed
            };
            (st, e, Vec::new())
        })?;

    if tets.is_empty() || node_coords.len() < 10 {
        return Err((
            FemStatus::InvalidEmptyMesh,
            "Gmsh erzeugte kein gueltiges Tet10-Netz fuer die Modalanalyse.".into(),
            warnings,
        ));
    }

    let num_nodes = node_coords.len();
    let ndof = num_nodes * 3;
    let mut amin = [f64::INFINITY; 3];
    let mut amax = [f64::NEG_INFINITY; 3];
    for p in &node_coords {
        for k in 0..3 {
            amin[k] = amin[k].min(p[k]);
            amax[k] = amax[k].max(p[k]);
        }
    }
    let face_tol = compute_scaled_face_tol((clmax * 0.14).clamp(0.15, 1.5), amin, amax);
    let fixed_mask = if !cfg.fixed_face_ids.is_empty() {
        select_nodes_on_brep_faces(&node_coords, mesh, &cfg.fixed_face_ids, face_tol)
    } else {
        select_conformal_side_nodes(&node_coords, cfg.fixed_side, amin, amax, None, true)
    };

    let mut fixed_dof = vec![false; ndof];
    let mut fixed_node_count = 0usize;
    for (nid, &is_fix) in fixed_mask.iter().enumerate() {
        if is_fix {
            fixed_dof[3 * nid] = true;
            fixed_dof[3 * nid + 1] = true;
            fixed_dof[3 * nid + 2] = true;
            fixed_node_count += 1;
        }
    }
    if fixed_node_count == 0 {
        return Err((
            FemStatus::InvalidNoFixedNodes,
            "Abbruch: Keine Lagerknoten fuer die Modalanalyse gefunden.".into(),
            warnings,
        ));
    }
    let bbox_diag =
        ((amax[0] - amin[0]).powi(2) + (amax[1] - amin[1]).powi(2) + (amax[2] - amin[2]).powi(2))
            .sqrt();
    if fixed_node_count < 3 || !fixed_nodes_are_non_collinear(&node_coords, &fixed_dof, bbox_diag) {
        return Err((
            FemStatus::InvalidInsufficientSupports,
            "Abbruch: Unzureichende oder kollineare Lagerung fuer die Modalanalyse.".into(),
            warnings,
        ));
    }

    // Keep only components anchored to fixed supports
    let mut node_adj: Vec<Vec<usize>> = vec![Vec::new(); num_nodes];
    for tet in &tets {
        for a in 0..4 {
            for b in (a + 1)..4 {
                node_adj[tet[a]].push(tet[b]);
                node_adj[tet[b]].push(tet[a]);
            }
        }
        for (e_idx, &(a, b)) in TET10_EDGE_PAIRS.iter().enumerate() {
            let m = tet[4 + e_idx];
            node_adj[tet[a]].push(m);
            node_adj[m].push(tet[a]);
            node_adj[tet[b]].push(m);
            node_adj[m].push(tet[b]);
        }
    }
    let comp_report = filter_well_constrained_components(
        num_nodes,
        &node_coords,
        &node_adj,
        &fixed_dof,
        bbox_diag,
    );
    let orig = tets.len();
    tets.retain(|t| t.iter().all(|&nid| comp_report.anchored_nodes[nid]));
    if tets.len() < orig {
        if comp_report.underconstrained_components > 0 {
            warnings.push(format!(
                "{} Tet10-Elemente aus {} unzureichend gelagerten/unverbundenen Komponenten entfernt (Starrkoerpermodus verhindert).",
                orig - tets.len(),
                comp_report.unanchored_components + comp_report.underconstrained_components
            ));
        } else {
            warnings.push(format!(
                "{} unverbundene Tet10-Elemente entfernt.",
                orig - tets.len()
            ));
        }
    }
    if tets.is_empty() {
        let status = if comp_report.underconstrained_components > 0 {
            FemStatus::InvalidInsufficientSupports
        } else {
            FemStatus::InvalidNoFixedNodes
        };
        return Err((
            status,
            "Abbruch: Kein zusammenhaengendes, statisch bestimmtes Tet10-Netz mit Lagerkontakt."
                .into(),
            warnings,
        ));
    }

    let dmat = elasticity_matrix(e_mpa, nu);
    let mut rows: Vec<HashMap<usize, f64>> = vec![HashMap::new(); ndof];
    let mut mass_diag = vec![0.0_f64; ndof];
    let mut valid_elems = 0usize;

    for tet in &tets {
        let mut pts = [[0.0_f64; 3]; 10];
        for a in 0..10 {
            pts[a] = node_coords[tet[a]];
        }
        let (cert, _fast, _min_s, stiffness_opt) = tet10_stiffness_and_gp_certified(&pts, &dmat);
        if let Some((ke, gp_data)) = stiffness_opt {
            valid_elems += 1;
            let elem_vol: f64 = gp_data.iter().map(|(_, w)| *w).sum();
            let elem_mass = rho_tonne_per_mm3 * elem_vol;
            // Strictly positive HRZ diagonal mass lumping for quadratic Tet10:
            // corners = 1/36 * m_e each (4/36 = 1/9), mid-edge = 4/27 * m_e each (24/27 = 8/9)
            let m_corner = elem_mass / 36.0;
            let m_mid = elem_mass * (4.0 / 27.0);
            let mut dofs = [0usize; 30];
            for a in 0..10 {
                let nid = tet[a];
                let m_node = if a < 4 { m_corner } else { m_mid };
                dofs[3 * a] = 3 * nid;
                dofs[3 * a + 1] = 3 * nid + 1;
                dofs[3 * a + 2] = 3 * nid + 2;
                if !fixed_dof[3 * nid] {
                    mass_diag[3 * nid] += m_node;
                    mass_diag[3 * nid + 1] += m_node;
                    mass_diag[3 * nid + 2] += m_node;
                }
            }
            for i in 0..30 {
                let ri = dofs[i];
                if fixed_dof[ri] {
                    continue;
                }
                for j in 0..30 {
                    let cj = dofs[j];
                    if fixed_dof[cj] {
                        continue;
                    }
                    let v = ke[i][j];
                    if v.abs() > 1e-14 {
                        *rows[ri].entry(cj).or_insert(0.0) += v;
                    }
                }
            }
        } else {
            return Err((
                FemStatus::MeshingFailed,
                format!(
                    "TET10_INVERTED_ELEMENTS_REJECTED: Nicht ganzheitlich positiv zertifiziertes Tet10-Element bei Modal-Assemblierung abgelehnt ({cert:?})."
                ),
                warnings,
            ));
        }
    }

    let (csr_cols, inv_diag, free_dofs) =
        finalize_modal_csr(ndof, rows, &fixed_dof, &mut mass_diag);
    let discrete_volume_mesh_sha256 =
        compute_volume_mesh_fingerprint_v3("Tet10-Modal", &node_coords, &tets)
            .map_err(|e| (FemStatus::InvalidEmptyMesh, e, warnings.clone()))?;
    let discrete_bc_sha256 = compute_modal_discrete_bc_fingerprint_v3(
        &fixed_dof,
        &mass_diag,
        e_mpa,
        nu,
        rho_tonne_per_mm3,
        num_modes,
    )
    .map_err(|e| (FemStatus::InvalidBoundaryReference, e, warnings.clone()))?;
    Ok(ModalAssembly {
        mesher_used: format!(
            "Conformal Tet10 (Gmsh {} order=2, clmax={clmax:.1} mm)",
            strategy_used.label()
        ),
        num_elements: valid_elems,
        node_coords,
        csr_cols,
        inv_diag,
        mass_diag,
        free_dofs,
        search_radius: clmax * 0.6,
        warnings,
        discrete_volume_mesh_sha256,
        discrete_bc_sha256,
    })
}

#[allow(clippy::too_many_arguments)]
fn assemble_modal_tet4(
    gmsh_bin: &Path,
    solid: &BrepSolid,
    mesh: &RenderMesh,
    mass_props: &MassProperties,
    cfg: &FemConfig,
    rho_tonne_per_mm3: f64,
    num_modes: usize,
    ctx: &crate::job::JobContext,
) -> Result<ModalAssembly, (FemStatus, String, Vec<String>)> {
    let e_mpa = cfg.material.youngs_modulus_mpa();
    let nu = cfg.material.poissons_ratio();
    let base_clmax = compute_gmsh_clmax(
        mass_props.bbox_min,
        mass_props.bbox_max,
        cfg.grid_resolution,
    );
    let (msh_txt, strategy_used, clmax, mut warnings) =
        run_gmsh_with_retry(gmsh_bin, solid, base_clmax, 1, "modal4", ctx).map_err(|e| {
            let st = if e.starts_with("CANCELLED:") || ctx.is_cancelled() {
                FemStatus::Cancelled
            } else {
                FemStatus::MeshingFailed
            };
            (st, e, Vec::new())
        })?;

    let mut id_to_idx: HashMap<usize, usize> = HashMap::new();
    let mut node_coords: Vec<[f64; 3]> = Vec::new();
    let mut tets: Vec<[usize; 4]> = Vec::new();
    let mut section = "";
    let mut skip_count_line = false;
    for line in msh_txt.lines() {
        let t = line.trim();
        if t == "$Nodes" {
            section = "nodes";
            skip_count_line = true;
            continue;
        } else if t == "$EndNodes" || t == "$EndElements" {
            section = "";
            continue;
        } else if t == "$Elements" {
            section = "elems";
            skip_count_line = true;
            continue;
        }
        if skip_count_line {
            skip_count_line = false;
            continue;
        }
        if section == "nodes" {
            let parts: Vec<&str> = t.split_whitespace().collect();
            if parts.len() >= 4 {
                if let (Ok(id), Ok(x), Ok(y), Ok(z)) = (
                    parts[0].parse::<usize>(),
                    parts[1].parse::<f64>(),
                    parts[2].parse::<f64>(),
                    parts[3].parse::<f64>(),
                ) {
                    if x.is_finite() && y.is_finite() && z.is_finite() {
                        let idx = node_coords.len();
                        id_to_idx.insert(id, idx);
                        node_coords.push([x, y, z]);
                    }
                }
            }
        } else if section == "elems" {
            let parts: Vec<&str> = t.split_whitespace().collect();
            if parts.len() >= 7 {
                if let (Ok(etype), Ok(ntags)) =
                    (parts[1].parse::<usize>(), parts[2].parse::<usize>())
                {
                    if etype == 4 && parts.len() >= 3 + ntags + 4 {
                        let base = 3 + ntags;
                        if let (Ok(a), Ok(b), Ok(c), Ok(d)) = (
                            parts[base].parse::<usize>(),
                            parts[base + 1].parse::<usize>(),
                            parts[base + 2].parse::<usize>(),
                            parts[base + 3].parse::<usize>(),
                        ) {
                            if let (Some(&ia), Some(&ib), Some(&ic), Some(&id_)) = (
                                id_to_idx.get(&a),
                                id_to_idx.get(&b),
                                id_to_idx.get(&c),
                                id_to_idx.get(&d),
                            ) {
                                tets.push([ia, ib, ic, id_]);
                            }
                        }
                    }
                }
            }
        }
    }

    if tets.is_empty() || node_coords.len() < 4 {
        return Err((
            FemStatus::InvalidEmptyMesh,
            "Gmsh erzeugte kein gueltiges Tet4-Netz fuer die Modalanalyse.".into(),
            warnings,
        ));
    }

    let num_nodes = node_coords.len();
    let ndof = num_nodes * 3;
    let mut amin = [f64::INFINITY; 3];
    let mut amax = [f64::NEG_INFINITY; 3];
    for p in &node_coords {
        for k in 0..3 {
            amin[k] = amin[k].min(p[k]);
            amax[k] = amax[k].max(p[k]);
        }
    }
    let face_tol = compute_scaled_face_tol((clmax * 0.14).clamp(0.15, 1.5), amin, amax);
    let fixed_mask = if !cfg.fixed_face_ids.is_empty() {
        select_nodes_on_brep_faces(&node_coords, mesh, &cfg.fixed_face_ids, face_tol)
    } else {
        select_conformal_side_nodes(&node_coords, cfg.fixed_side, amin, amax, None, true)
    };

    let mut fixed_dof = vec![false; ndof];
    let mut fixed_node_count = 0usize;
    for (nid, &is_fix) in fixed_mask.iter().enumerate() {
        if is_fix {
            fixed_dof[3 * nid] = true;
            fixed_dof[3 * nid + 1] = true;
            fixed_dof[3 * nid + 2] = true;
            fixed_node_count += 1;
        }
    }
    if fixed_node_count == 0 {
        return Err((
            FemStatus::InvalidNoFixedNodes,
            "Abbruch: Keine Lagerknoten fuer die Modalanalyse gefunden.".into(),
            warnings,
        ));
    }
    let bbox_diag =
        ((amax[0] - amin[0]).powi(2) + (amax[1] - amin[1]).powi(2) + (amax[2] - amin[2]).powi(2))
            .sqrt();
    if fixed_node_count < 3 || !fixed_nodes_are_non_collinear(&node_coords, &fixed_dof, bbox_diag) {
        return Err((
            FemStatus::InvalidInsufficientSupports,
            "Abbruch: Unzureichende oder kollineare Lagerung fuer die Modalanalyse.".into(),
            warnings,
        ));
    }

    let mut node_adj: Vec<Vec<usize>> = vec![Vec::new(); num_nodes];
    for tet in &tets {
        for a in 0..4 {
            for b in (a + 1)..4 {
                node_adj[tet[a]].push(tet[b]);
                node_adj[tet[b]].push(tet[a]);
            }
        }
    }
    let comp_report = filter_well_constrained_components(
        num_nodes,
        &node_coords,
        &node_adj,
        &fixed_dof,
        bbox_diag,
    );
    let orig = tets.len();
    tets.retain(|t| t.iter().all(|&nid| comp_report.anchored_nodes[nid]));
    if tets.len() < orig {
        if comp_report.underconstrained_components > 0 {
            warnings.push(format!(
                "{} Tet4-Elemente aus {} unzureichend gelagerten/unverbundenen Komponenten entfernt (Starrkoerpermodus verhindert).",
                orig - tets.len(),
                comp_report.unanchored_components + comp_report.underconstrained_components
            ));
        } else {
            warnings.push(format!(
                "{} unverbundene Tet4-Elemente entfernt.",
                orig - tets.len()
            ));
        }
    }
    if tets.is_empty() {
        let status = if comp_report.underconstrained_components > 0 {
            FemStatus::InvalidInsufficientSupports
        } else {
            FemStatus::InvalidNoFixedNodes
        };
        return Err((
            status,
            "Abbruch: Kein zusammenhaengendes, statisch bestimmtes Tet4-Netz mit Lagerkontakt."
                .into(),
            warnings,
        ));
    }

    let dmat = elasticity_matrix(e_mpa, nu);
    let mut rows: Vec<HashMap<usize, f64>> = vec![HashMap::new(); ndof];
    let mut mass_diag = vec![0.0_f64; ndof];
    let mut valid_elems = 0usize;

    for tet in &tets {
        let pts = [
            node_coords[tet[0]],
            node_coords[tet[1]],
            node_coords[tet[2]],
            node_coords[tet[3]],
        ];
        if let Some((ke, _, vol)) = tet4_stiffness_and_b(&pts, &dmat) {
            valid_elems += 1;
            let m_node = (rho_tonne_per_mm3 * vol) * 0.25;
            let mut dofs = [0usize; 12];
            for a in 0..4 {
                let nid = tet[a];
                dofs[3 * a] = 3 * nid;
                dofs[3 * a + 1] = 3 * nid + 1;
                dofs[3 * a + 2] = 3 * nid + 2;
                if !fixed_dof[3 * nid] {
                    mass_diag[3 * nid] += m_node;
                    mass_diag[3 * nid + 1] += m_node;
                    mass_diag[3 * nid + 2] += m_node;
                }
            }
            for i in 0..12 {
                let ri = dofs[i];
                if fixed_dof[ri] {
                    continue;
                }
                for j in 0..12 {
                    let cj = dofs[j];
                    if fixed_dof[cj] {
                        continue;
                    }
                    let v = ke[i][j];
                    if v.abs() > 1e-14 {
                        *rows[ri].entry(cj).or_insert(0.0) += v;
                    }
                }
            }
        }
    }

    let (csr_cols, inv_diag, free_dofs) =
        finalize_modal_csr(ndof, rows, &fixed_dof, &mut mass_diag);
    let discrete_volume_mesh_sha256 =
        compute_volume_mesh_fingerprint_v3("Tet4-Modal", &node_coords, &tets)
            .map_err(|e| (FemStatus::InvalidEmptyMesh, e, warnings.clone()))?;
    let discrete_bc_sha256 = compute_modal_discrete_bc_fingerprint_v3(
        &fixed_dof,
        &mass_diag,
        e_mpa,
        nu,
        rho_tonne_per_mm3,
        num_modes,
    )
    .map_err(|e| (FemStatus::InvalidBoundaryReference, e, warnings.clone()))?;
    Ok(ModalAssembly {
        mesher_used: format!(
            "Conformal Tet4 (Gmsh {}, clmax={clmax:.1} mm)",
            strategy_used.label()
        ),
        num_elements: valid_elems,
        node_coords,
        csr_cols,
        inv_diag,
        mass_diag,
        free_dofs,
        search_radius: clmax * 0.75,
        warnings,
        discrete_volume_mesh_sha256,
        discrete_bc_sha256,
    })
}

#[allow(clippy::too_many_arguments)]
fn assemble_modal_hex8(
    solid: &BrepSolid,
    mesh: &RenderMesh,
    mass_props: &MassProperties,
    cfg: &FemConfig,
    rho_tonne_per_mm3: f64,
    num_modes: usize,
    mut warnings: Vec<String>,
) -> Result<ModalAssembly, (FemStatus, String, Vec<String>)> {
    let e_mpa = cfg.material.youngs_modulus_mpa();
    let nu = cfg.material.poissons_ratio();
    let bmin = mass_props.bbox_min;
    let bmax = mass_props.bbox_max;
    let span = [
        (bmax[0] - bmin[0]).max(1e-3),
        (bmax[1] - bmin[1]).max(1e-3),
        (bmax[2] - bmin[2]).max(1e-3),
    ];
    let [nx, ny, nz] = compute_adaptive_hex8_grid(span, cfg.grid_resolution);
    let hx = span[0] / nx as f64;
    let hy = span[1] / ny as f64;
    let hz = span[2] / nz as f64;

    let mut centers = Vec::with_capacity(nx * ny * nz);
    for ix in 0..nx {
        for iy in 0..ny {
            for iz in 0..nz {
                centers.push([
                    bmin[0] + (ix as f64 + 0.5) * hx,
                    bmin[1] + (iy as f64 + 0.5) * hy,
                    bmin[2] + (iz as f64 + 0.5) * hz,
                ]);
            }
        }
    }
    let inside = solid.classify_points_in_solid(&centers);
    if inside.len() != centers.len() {
        return Err((
            FemStatus::InvalidEmptyMesh,
            "Abbruch: OCCT-Punktklassifizierung lieferte inkonsistente Voxel-Anzahl fuer Modalanalyse.".into(),
            warnings,
        ));
    }
    let mut raw_elems: Vec<[usize; 3]> = Vec::new();
    let mut idx = 0;
    for ix in 0..nx {
        for iy in 0..ny {
            for iz in 0..nz {
                if inside[idx] {
                    raw_elems.push([ix, iy, iz]);
                }
                idx += 1;
            }
        }
    }
    if raw_elems.is_empty() {
        return Err((
            FemStatus::InvalidEmptyMesh,
            "Abbruch: Keine gueltigen Voxel-Elemente fuer die Modalanalyse erkannt.".into(),
            warnings,
        ));
    }

    let elem_grid_idx = |ix: usize, iy: usize, iz: usize| (ix * ny + iy) * nz + iz;
    let mut elem_present = vec![false; nx * ny * nz];
    for &[ix, iy, iz] in &raw_elems {
        elem_present[elem_grid_idx(ix, iy, iz)] = true;
    }

    let mut amin = [f64::INFINITY; 3];
    let mut amax = [f64::NEG_INFINITY; 3];
    for &[ix, iy, iz] in &raw_elems {
        for o in HEX_OFFSETS {
            let p = [
                bmin[0] + (ix + o[0]) as f64 * hx,
                bmin[1] + (iy + o[1]) as f64 * hy,
                bmin[2] + (iz + o[2]) as f64 * hz,
            ];
            for k in 0..3 {
                amin[k] = amin[k].min(p[k]);
                amax[k] = amax[k].max(p[k]);
            }
        }
    }
    let btol = [hx * 0.55, hy * 0.55, hz * 0.55];
    let mut face_tol = compute_scaled_face_tol((hx.max(hy).max(hz) * 0.65).max(0.5), amin, amax);

    // Seed BFS from elements touching the fixed boundary
    let mut visited = vec![false; nx * ny * nz];
    let mut queue = VecDeque::new();
    let mut raw_node_coords: Vec<[f64; 3]> = Vec::new();
    let mut raw_node_map: HashMap<(usize, usize, usize), usize> = HashMap::new();
    if !cfg.fixed_face_ids.is_empty() {
        for &[ix, iy, iz] in &raw_elems {
            for o in HEX_OFFSETS {
                let key = (ix + o[0], iy + o[1], iz + o[2]);
                raw_node_map.entry(key).or_insert_with(|| {
                    let id = raw_node_coords.len();
                    raw_node_coords.push([
                        bmin[0] + key.0 as f64 * hx,
                        bmin[1] + key.1 as f64 * hy,
                        bmin[2] + key.2 as f64 * hz,
                    ]);
                    id
                });
            }
        }
        let raw_fix =
            select_nodes_on_brep_faces(&raw_node_coords, mesh, &cfg.fixed_face_ids, face_tol);
        for &[ix, iy, iz] in &raw_elems {
            let touches = HEX_OFFSETS
                .iter()
                .any(|o| raw_fix[raw_node_map[&(ix + o[0], iy + o[1], iz + o[2])]]);
            if touches {
                let g = elem_grid_idx(ix, iy, iz);
                if !visited[g] {
                    visited[g] = true;
                    queue.push_back([ix, iy, iz]);
                }
            }
        }
    } else {
        for &[ix, iy, iz] in &raw_elems {
            let touches = HEX_OFFSETS.iter().any(|o| {
                let p = [
                    bmin[0] + (ix + o[0]) as f64 * hx,
                    bmin[1] + (iy + o[1]) as f64 * hy,
                    bmin[2] + (iz + o[2]) as f64 * hz,
                ];
                side_matches(cfg.fixed_side, p, amin, amax, btol)
            });
            if touches {
                let g = elem_grid_idx(ix, iy, iz);
                if !visited[g] {
                    visited[g] = true;
                    queue.push_back([ix, iy, iz]);
                }
            }
        }
    }

    let mut elems: Vec<[usize; 3]> = Vec::new();
    while let Some([ix, iy, iz]) = queue.pop_front() {
        elems.push([ix, iy, iz]);
        for (dx, dy, dz) in [
            (-1isize, 0, 0),
            (1, 0, 0),
            (0, -1, 0),
            (0, 1, 0),
            (0, 0, -1),
            (0, 0, 1),
        ] {
            let jx = ix as isize + dx;
            let jy = iy as isize + dy;
            let jz = iz as isize + dz;
            if jx >= 0
                && (jx as usize) < nx
                && jy >= 0
                && (jy as usize) < ny
                && jz >= 0
                && (jz as usize) < nz
            {
                let g = elem_grid_idx(jx as usize, jy as usize, jz as usize);
                if elem_present[g] && !visited[g] {
                    visited[g] = true;
                    queue.push_back([jx as usize, jy as usize, jz as usize]);
                }
            }
        }
    }
    if elems.len() < raw_elems.len() {
        warnings.push(format!(
            "{} unverbundene Voxel-Elemente entfernt.",
            raw_elems.len() - elems.len()
        ));
    }
    if elems.is_empty() {
        return Err((
            FemStatus::InvalidNoFixedNodes,
            "Abbruch: Keine Lagerknoten im Voxel-Netz gefunden.".into(),
            warnings,
        ));
    }

    let mut node_map: HashMap<(usize, usize, usize), usize> = HashMap::new();
    let mut node_coords: Vec<[f64; 3]> = Vec::new();
    let mut elem_nodes: Vec<[usize; 8]> = Vec::with_capacity(elems.len());
    for &[ix, iy, iz] in &elems {
        let mut en = [0usize; 8];
        for (a, o) in HEX_OFFSETS.iter().enumerate() {
            let key = (ix + o[0], iy + o[1], iz + o[2]);
            let nid = *node_map.entry(key).or_insert_with(|| {
                let id = node_coords.len();
                node_coords.push([
                    bmin[0] + key.0 as f64 * hx,
                    bmin[1] + key.1 as f64 * hy,
                    bmin[2] + key.2 as f64 * hz,
                ]);
                id
            });
            en[a] = nid;
        }
        elem_nodes.push(en);
    }

    let num_nodes = node_coords.len();
    let ndof = num_nodes * 3;
    amin = [f64::INFINITY; 3];
    amax = [f64::NEG_INFINITY; 3];
    for p in &node_coords {
        for k in 0..3 {
            amin[k] = amin[k].min(p[k]);
            amax[k] = amax[k].max(p[k]);
        }
    }
    face_tol = compute_scaled_face_tol((hx.max(hy).max(hz) * 0.65).max(0.5), amin, amax);
    let fixed_mask = if !cfg.fixed_face_ids.is_empty() {
        select_nodes_on_brep_faces(&node_coords, mesh, &cfg.fixed_face_ids, face_tol)
    } else {
        node_coords
            .iter()
            .map(|&p| side_matches(cfg.fixed_side, p, amin, amax, btol))
            .collect()
    };
    let mut fixed_dof = vec![false; ndof];
    let mut fixed_node_count = 0usize;
    for (nid, &is_fix) in fixed_mask.iter().enumerate() {
        if is_fix {
            fixed_dof[3 * nid] = true;
            fixed_dof[3 * nid + 1] = true;
            fixed_dof[3 * nid + 2] = true;
            fixed_node_count += 1;
        }
    }
    if fixed_node_count == 0 {
        return Err((
            FemStatus::InvalidNoFixedNodes,
            "Abbruch: Keine Lagerknoten fuer die Modalanalyse gefunden.".into(),
            warnings,
        ));
    }
    let bbox_diag =
        ((amax[0] - amin[0]).powi(2) + (amax[1] - amin[1]).powi(2) + (amax[2] - amin[2]).powi(2))
            .sqrt();
    if fixed_node_count < 3 || !fixed_nodes_are_non_collinear(&node_coords, &fixed_dof, bbox_diag) {
        return Err((
            FemStatus::InvalidInsufficientSupports,
            "Abbruch: Unzureichende oder kollineare Lagerung fuer die Modalanalyse.".into(),
            warnings,
        ));
    }

    // Lockstep pruning of elems, elem_nodes, visited, and node_map to anchored components
    let mut node_adj: Vec<Vec<usize>> = vec![Vec::new(); num_nodes];
    for en in &elem_nodes {
        let n0 = en[0];
        for &na in &en[1..] {
            node_adj[n0].push(na);
            node_adj[na].push(n0);
        }
    }
    let comp_report = filter_well_constrained_components(
        num_nodes,
        &node_coords,
        &node_adj,
        &fixed_dof,
        bbox_diag,
    );
    let anchored_node = comp_report.anchored_nodes;
    let orig_elem_count = elems.len();
    let mut kept_elems = Vec::with_capacity(elems.len());
    let mut kept_elem_nodes = Vec::with_capacity(elem_nodes.len());
    visited.fill(false);
    for (cell, en) in elems.into_iter().zip(elem_nodes) {
        if en.iter().all(|&nid| anchored_node[nid]) {
            visited[elem_grid_idx(cell[0], cell[1], cell[2])] = true;
            kept_elems.push(cell);
            kept_elem_nodes.push(en);
        }
    }
    let elems = kept_elems;
    let elem_nodes = kept_elem_nodes;
    node_map.retain(|_, nid| anchored_node[*nid]);
    let _ = (&visited, &node_map);
    if elems.len() < orig_elem_count {
        if comp_report.underconstrained_components > 0 {
            warnings.push(format!(
                "{} Voxel-Elemente aus {} unzureichend gelagerten/unverbundenen Komponenten entfernt (Starrkoerpermodus verhindert).",
                orig_elem_count - elems.len(),
                comp_report.unanchored_components + comp_report.underconstrained_components
            ));
        } else {
            warnings.push(format!(
                "{} unverbundene Voxel-Elemente ohne Lagerkontakt entfernt.",
                orig_elem_count - elems.len()
            ));
        }
    }
    if elems.is_empty() {
        let status = if comp_report.underconstrained_components > 0 {
            FemStatus::InvalidInsufficientSupports
        } else {
            FemStatus::InvalidNoFixedNodes
        };
        return Err((
            status,
            "Abbruch: Kein zusammenhaengendes, statisch bestimmtes Voxel-Netz mit Lagerkontakt fuer die Modalanalyse."
                .into(),
            warnings,
        ));
    }

    let dmat = elasticity_matrix(e_mpa, nu);
    let ke = hex8_stiffness(hx, hy, hz, &dmat);
    let m_node = (rho_tonne_per_mm3 * hx * hy * hz) * 0.125;

    let mut rows: Vec<HashMap<usize, f64>> = vec![HashMap::new(); ndof];
    let mut mass_diag = vec![0.0_f64; ndof];
    for en in &elem_nodes {
        let mut dofs = [0usize; 24];
        for a in 0..8 {
            let nid = en[a];
            dofs[3 * a] = 3 * nid;
            dofs[3 * a + 1] = 3 * nid + 1;
            dofs[3 * a + 2] = 3 * nid + 2;
            if !fixed_dof[3 * nid] {
                mass_diag[3 * nid] += m_node;
                mass_diag[3 * nid + 1] += m_node;
                mass_diag[3 * nid + 2] += m_node;
            }
        }
        for i in 0..24 {
            let ri = dofs[i];
            if fixed_dof[ri] {
                continue;
            }
            for j in 0..24 {
                let cj = dofs[j];
                if fixed_dof[cj] {
                    continue;
                }
                let v = ke[i][j];
                if v.abs() > 1e-14 {
                    *rows[ri].entry(cj).or_insert(0.0) += v;
                }
            }
        }
    }

    let (csr_cols, inv_diag, free_dofs) =
        finalize_modal_csr(ndof, rows, &fixed_dof, &mut mass_diag);
    let discrete_volume_mesh_sha256 =
        compute_volume_mesh_fingerprint_v3("Hex8-Modal", &node_coords, &elem_nodes)
            .map_err(|e| (FemStatus::InvalidEmptyMesh, e, warnings.clone()))?;
    let discrete_bc_sha256 = compute_modal_discrete_bc_fingerprint_v3(
        &fixed_dof,
        &mass_diag,
        e_mpa,
        nu,
        rho_tonne_per_mm3,
        num_modes,
    )
    .map_err(|e| (FemStatus::InvalidBoundaryReference, e, warnings.clone()))?;
    Ok(ModalAssembly {
        mesher_used: format!("Voxel Hex8 ({nx}x{ny}x{nz})"),
        num_elements: elems.len(),
        node_coords,
        csr_cols,
        inv_diag,
        mass_diag,
        free_dofs,
        search_radius: hx.max(hy).max(hz) * 1.2,
        warnings,
        discrete_volume_mesh_sha256,
        discrete_bc_sha256,
    })
}

/// Runs a 3D linear elastic modal / natural frequency analysis (`K * u = omega^2 * M * u`)
/// using consistent mm-N-s-tonne units (`rho_tonne_per_mm3 = density_kg_m3 * 1e-12`) and
/// Shift-Invert Subspace Iteration with PCG solves and Rayleigh-Ritz Jacobi projection.
pub fn run_modal_analysis(
    solid: &BrepSolid,
    mesh: &RenderMesh,
    mass_props: &MassProperties,
    cfg: &FemConfig,
    num_modes: usize,
) -> ModalAnalysisResult {
    run_modal_analysis_with_context(
        solid,
        mesh,
        mass_props,
        cfg,
        num_modes,
        None,
        &crate::job::JobContext::new(),
    )
}

/// Authoritative snapshot-bound 3D modal analysis entry point sealing a Schema v3
/// [`MultiPhysicsIntegrityCertificate`] bound to `snapshot` and `config`.
pub fn run_modal_analysis_on_snapshot(
    snapshot: &FemSolveSnapshot,
    config: &ModalFemConfig,
    ctx: &crate::job::JobContext,
) -> Result<ModalAnalysisResult, String> {
    if config.base.material != snapshot.material {
        return Err(format!(
            "Werkstoff-Mismatch vor Modal-FEM-Solve: ModalFemConfig.base.material={:?} stimmt nicht mit Snapshot.material={:?} ueberein.",
            config.base.material, snapshot.material
        ));
    }
    if config.num_modes == 0 {
        return Err("ModalFemConfig.num_modes muss >= 1 sein.".into());
    }
    if let Some(ref prov) = snapshot.tessellation_provenance {
        prov.verify_against(&snapshot.solid, &snapshot.mesh)?;
    }
    let physics_cfg_sha = compute_modal_physics_config_fingerprint_v3(
        config,
        &snapshot.mesh,
        &snapshot.mass_props,
        Some(&snapshot.tnp_registry),
    )?;
    let presolve = capture_presolve_multiphysics_proof(
        &snapshot.solid,
        &snapshot.mesh,
        &snapshot.mass_props,
        config.base.material,
        Some(&snapshot.tnp_registry),
        physics_cfg_sha,
        Some(&snapshot.binding),
        snapshot.tessellation_provenance.as_deref(),
    )?;
    Ok(run_modal_analysis_internal_bound(
        &snapshot.solid,
        &snapshot.mesh,
        &snapshot.mass_props,
        &config.base,
        config.num_modes,
        Some(&snapshot.tnp_registry),
        Some(presolve),
        ctx,
    ))
}

/// Authoritative document-bound 3D modal analysis entry point capturing an immutable
/// [`FemSolveSnapshot`] from `(doc, rebuild)` BEFORE meshing or solving.
pub fn run_modal_analysis_for_document(
    doc: &crate::document::PartDocument,
    rebuild: &crate::eval::RebuildOutput,
    config: &ModalFemConfig,
    ctx: &crate::job::JobContext,
) -> Result<ModalAnalysisResult, String> {
    ensure_verified_document_material(doc, "Modal-FEM")?;
    if config.base.material != doc.material {
        return Err(format!(
            "Werkstoff-Mismatch vor Modal-FEM-Solve: ModalFemConfig.base.material={:?} stimmt nicht mit PartDocument.material={:?} ueberein.",
            config.base.material, doc.material
        ));
    }
    let snapshot = FemSolveSnapshot::capture(doc, rebuild)?;
    run_modal_analysis_on_snapshot(&snapshot, config, ctx)
}

/// Cooperative-cancellation and TNP-aware modal eigenvalue analysis (unbound exploratory when
/// called directly; seals Schema v3 hashes with `model_hash = None` so it is never attachable).
pub fn run_modal_analysis_with_context(
    solid: &BrepSolid,
    mesh: &RenderMesh,
    mass_props: &MassProperties,
    cfg: &FemConfig,
    num_modes: usize,
    registry: Option<&crate::tnp::TnpRegistry>,
    ctx: &crate::job::JobContext,
) -> ModalAnalysisResult {
    let t0 = Instant::now();
    let modal_cfg = ModalFemConfig::from_fem_config(cfg.clone(), num_modes.max(1));
    let presolve =
        match compute_modal_physics_config_fingerprint_v3(&modal_cfg, mesh, mass_props, registry)
            .and_then(|cfg_sha| {
                capture_presolve_multiphysics_proof(
                    solid,
                    mesh,
                    mass_props,
                    cfg.material,
                    registry,
                    cfg_sha,
                    None,
                    None,
                )
            }) {
            Ok(p) => Some(p),
            Err(msg) => {
                return fail_modal(
                    FemStatus::InvalidBoundaryReference,
                    "Pre-Solve Provenance Check",
                    t0,
                    Vec::new(),
                    msg,
                );
            }
        };
    run_modal_analysis_internal_bound(
        solid, mesh, mass_props, cfg, num_modes, registry, presolve, ctx,
    )
}

#[allow(clippy::too_many_arguments)]
fn run_modal_analysis_internal_bound(
    solid: &BrepSolid,
    mesh: &RenderMesh,
    mass_props: &MassProperties,
    cfg: &FemConfig,
    num_modes: usize,
    registry: Option<&crate::tnp::TnpRegistry>,
    presolve: Option<PreSolveMultiPhysicsProof>,
    ctx: &crate::job::JobContext,
) -> ModalAnalysisResult {
    let t0 = Instant::now();
    let k_req = num_modes.clamp(1, 6);
    let density_kg_m3 = cfg.material.density_g_cm3() * 1000.0;
    let rho_tonne_per_mm3 = density_kg_m3 * 1e-12;
    let mut warnings = Vec::new();

    let seal_result = |mut res: ModalAnalysisResult,
                       discrete: Option<DiscreteSolveProof>|
     -> ModalAnalysisResult {
        if let Some(proof) = presolve.clone() {
            match compute_modal_result_payload_sha256(&res).and_then(|payload_sha| {
                seal_multiphysics_certificate(
                    MultiPhysicsSolverKind::Modal,
                    res.mesher_used.clone(),
                    proof,
                    discrete,
                    payload_sha,
                )
            }) {
                Ok(cert) => res.integrity = Some(cert),
                Err(e) => {
                    res.integrity = None;
                    res.warnings
                        .push(format!("Modal-Integritaetsversiegelung abgelehnt: {e}"));
                }
            }
        }
        res
    };

    if let Err(je) = ctx.check() {
        return seal_result(
            fail_modal(
                FemStatus::Cancelled,
                "Pre-Check",
                t0,
                warnings,
                je.to_string(),
            ),
            None,
        );
    }
    if let Err(msg) = verify_solid_matches_mesh_and_mass_props(solid, mesh, mass_props) {
        return seal_result(
            fail_modal(
                FemStatus::InvalidBoundaryReference,
                "Pre-Solve Provenance Check",
                t0,
                warnings,
                msg,
            ),
            None,
        );
    }
    let resolved_cfg = match resolve_fem_boundaries(cfg, mesh, registry) {
        Ok(c) => c,
        Err(msg) => {
            return seal_result(
                fail_modal(
                    FemStatus::InvalidBoundaryReference,
                    "TNP Boundary Check",
                    t0,
                    warnings,
                    msg,
                ),
                None,
            );
        }
    };
    let cfg = &resolved_cfg;

    if !rho_tonne_per_mm3.is_finite() || rho_tonne_per_mm3 <= 0.0 {
        return seal_result(
            fail_modal(
                FemStatus::InvalidEmptyMesh,
                "Pre-Check",
                t0,
                warnings,
                "Ungueltige Werkstoffdichte fuer die Modalanalyse.",
            ),
            None,
        );
    }

    let asm_res: Result<ModalAssembly, (FemStatus, String, Vec<String>)> = match cfg.mesher {
        FemMesherKind::ConformalTet10Gmsh => match find_gmsh_binary() {
            Some(bin) => assemble_modal_tet10(
                &bin,
                solid,
                mesh,
                mass_props,
                cfg,
                rho_tonne_per_mm3,
                k_req,
                ctx,
            ),
            None => Err((
                FemStatus::MeshingFailed,
                "Gmsh nicht gefunden — Tet10-Modalanalyse nicht verfuegbar.".into(),
                warnings,
            )),
        },
        FemMesherKind::ConformalTet4Gmsh => match find_gmsh_binary() {
            Some(bin) => assemble_modal_tet4(
                &bin,
                solid,
                mesh,
                mass_props,
                cfg,
                rho_tonne_per_mm3,
                k_req,
                ctx,
            ),
            None => Err((
                FemStatus::MeshingFailed,
                "Gmsh nicht gefunden — Tet4-Modalanalyse nicht verfuegbar.".into(),
                warnings,
            )),
        },
        FemMesherKind::AutoConformalTet4 => {
            if let Some(bin) = find_gmsh_binary() {
                match assemble_modal_tet4(
                    &bin,
                    solid,
                    mesh,
                    mass_props,
                    cfg,
                    rho_tonne_per_mm3,
                    k_req,
                    ctx,
                ) {
                    Ok(a) => Ok(a),
                    Err((FemStatus::MeshingFailed, e, mut w)) => {
                        w.push(format!(
                            "Gmsh Tet4 fehlgeschlagen ({e}) — Fallback auf Voxel-Hex8."
                        ));
                        assemble_modal_hex8(
                            solid,
                            mesh,
                            mass_props,
                            cfg,
                            rho_tonne_per_mm3,
                            k_req,
                            w,
                        )
                    }
                    Err((status, msg, w)) => Err((status, msg, w)),
                }
            } else {
                warnings.push(
                    "Hinweis: Gmsh nicht installiert — Modalanalyse nutzt Voxel-Hex8.".into(),
                );
                assemble_modal_hex8(
                    solid,
                    mesh,
                    mass_props,
                    cfg,
                    rho_tonne_per_mm3,
                    k_req,
                    warnings,
                )
            }
        }
        FemMesherKind::VoxelHex8 => assemble_modal_hex8(
            solid,
            mesh,
            mass_props,
            cfg,
            rho_tonne_per_mm3,
            k_req,
            warnings,
        ),
    };

    let asm = match asm_res {
        Ok(a) => a,
        Err((status, msg, w)) => {
            return seal_result(fail_modal(status, cfg.mesher.label(), t0, w, msg), None);
        }
    };
    let discrete_proof = DiscreteSolveProof {
        volume_mesh_sha256: asm.discrete_volume_mesh_sha256.clone(),
        discrete_bc_sha256: asm.discrete_bc_sha256.clone(),
        tet10_jacobian_cert: None,
    };

    let num_nodes = asm.node_coords.len();
    let ndof = num_nodes * 3;
    let est_modal_bytes = estimate_actual_fem_solver_bytes(ndof, asm.num_elements, 8);
    if let Err(err) = ctx.check_mesh_budget(ndof, est_modal_bytes) {
        return fail_modal(
            FemStatus::ResourceBudgetExceeded,
            asm.mesher_used,
            t0,
            asm.warnings,
            format!("Modalanalyse abgebrochen (Ressourcenlimit): {err}"),
        );
    }
    let n_free = asm.free_dofs.len();
    if n_free == 0 {
        return fail_modal(
            FemStatus::InvalidInsufficientSupports,
            asm.mesher_used,
            t0,
            asm.warnings,
            "Abbruch: Keine freien Freiheitsgrade fuer die Modalanalyse vorhanden.",
        );
    }

    let k = k_req.min(n_free);
    let q = (k + 6).min(2 * k + 4).min(n_free);
    let warnings = asm.warnings;

    let direct_modal_budget = effective_direct_factor_budget_bytes(ctx);
    let cached_ldlt: Option<(
        crate::fem_direct::SparseSymCsc,
        crate::fem_direct::SupernodalCholeskyFactor,
    )> = if ndof <= MAX_SUPERNODAL_DIRECT_DOFS && direct_modal_budget > 0 {
        crate::fem_direct::SparseSymCsc::from_sorted_sym_csr(&asm.csr_cols)
            .ok()
            .and_then(|k_csc| {
                crate::fem_direct::SupernodalCholeskyFactor::factorize_with_budget(
                    &k_csc,
                    direct_modal_budget,
                )
                .ok()
                .map(|f| (k_csc, f))
            })
    } else {
        None
    };

    let m_dot = |a: &[f64], b: &[f64]| -> f64 {
        let mut s = 0.0;
        for &i in &asm.free_dofs {
            s += a[i] * asm.mass_diag[i] * b[i];
        }
        s
    };

    // Two-pass Modified Gram-Schmidt in the M-inner product (`V^T M V = I`)
    let m_orthonormalize = |vecs: &mut Vec<Vec<f64>>| {
        let mut basis: Vec<Vec<f64>> = Vec::with_capacity(vecs.len());
        for mut v in vecs.drain(..) {
            for _pass in 0..2 {
                for b in &basis {
                    let proj = m_dot(&v, b);
                    if proj.is_finite() && proj != 0.0 {
                        for &i in &asm.free_dofs {
                            v[i] -= proj * b[i];
                        }
                    }
                }
            }
            let nrm = m_dot(&v, &v).sqrt();
            if nrm.is_finite() && nrm > 1e-24 {
                let inv = 1.0 / nrm;
                for &i in &asm.free_dofs {
                    v[i] *= inv;
                }
                basis.push(v);
            }
        }
        *vecs = basis;
    };

    // Deterministic, rich initial subspace spanning translation/bending/torsion modes across all 3 axes
    let bmin = mass_props.bbox_min;
    let bmax = mass_props.bbox_max;
    let mid = [
        0.5 * (bmin[0] + bmax[0]),
        0.5 * (bmin[1] + bmax[1]),
        0.5 * (bmin[2] + bmax[2]),
    ];
    let inv_span = [
        1.0 / (bmax[0] - bmin[0]).abs().max(1.0),
        1.0 / (bmax[1] - bmin[1]).abs().max(1.0),
        1.0 / (bmax[2] - bmin[2]).abs().max(1.0),
    ];

    let mut subspace: Vec<Vec<f64>> = Vec::with_capacity(q);
    for j in 0..q {
        let mut v = vec![0.0_f64; ndof];
        for &dof in &asm.free_dofs {
            let nid = dof / 3;
            let comp = dof % 3;
            let p = asm.node_coords[nid];
            let sx = (p[0] - mid[0]) * inv_span[0];
            let sy = (p[1] - mid[1]) * inv_span[1];
            let sz = (p[2] - mid[2]) * inv_span[2];
            // Deterministic hash perturbation prevents accidental symmetry orthogonality
            let h = ((dof as u64)
                .wrapping_mul(6364136223846793005)
                .wrapping_add((j as u64 + 1) * 1442695040888963407)
                >> 33) as f64
                / ((1u64 << 31) as f64)
                - 0.5;
            let smooth = match j % 9 {
                0 => {
                    if comp == 1 {
                        1.0 + sx
                    } else {
                        0.05 * h
                    }
                }
                1 => {
                    if comp == 2 {
                        1.0 + sx
                    } else {
                        0.05 * h
                    }
                }
                2 => {
                    if comp == 0 {
                        1.0 + sy + sz
                    } else {
                        0.05 * h
                    }
                }
                3 => {
                    if comp == 1 {
                        sx * sx + 0.3 * sz
                    } else if comp == 2 {
                        -sy
                    } else {
                        0.05 * h
                    }
                }
                4 => {
                    if comp == 2 {
                        sx * sx - 0.3 * sy
                    } else if comp == 1 {
                        sz
                    } else {
                        0.05 * h
                    }
                }
                5 => {
                    if comp == 0 {
                        sx + sy * sz
                    } else {
                        0.1 * h
                    }
                }
                6 => {
                    if comp == 1 {
                        (3.0 * sx).sin()
                    } else {
                        0.05 * h
                    }
                }
                7 => {
                    if comp == 2 {
                        (3.0 * sx).cos()
                    } else {
                        0.05 * h
                    }
                }
                _ => (sx + 2.0 * sy - sz) + 0.25 * h,
            };
            v[dof] = smooth + 1e-2 * h;
        }
        subspace.push(v);
    }
    m_orthonormalize(&mut subspace);
    if subspace.len() < k {
        return fail_modal(
            FemStatus::NotConverged,
            asm.mesher_used,
            t0,
            warnings,
            "Konnte keinen ausreichend grossen M-orthogonalen Startunterraum konstruieren.",
        );
    }

    let max_pcg_iters = ndof.clamp(4000, 15000);
    let max_subspace_iters = 32usize;
    let mut prev_lambdas = vec![f64::INFINITY; q];
    let mut final_lambdas: Vec<f64> = Vec::new();
    let mut converged = false;

    for iter in 0..max_subspace_iters {
        if let Err(je) = ctx.check() {
            return fail_modal(
                FemStatus::Cancelled,
                asm.mesher_used,
                t0,
                warnings,
                je.to_string(),
            );
        }
        ctx.set_progress(0.45 + 0.50 * (iter as f32 / max_subspace_iters as f32));
        let cur_q = subspace.len();
        let mut y_vecs: Vec<Vec<f64>> = Vec::with_capacity(cur_q);

        // Shift-invert step: solve K * y_j = M * v_j via PCG
        for v in &subspace {
            let mut rhs = vec![0.0_f64; ndof];
            for &i in &asm.free_dofs {
                rhs[i] = asm.mass_diag[i] * v[i];
            }
            let y = if let Some((ref k_csc, ref factor)) = cached_ldlt {
                let mut sol = factor.solve(&rhs);
                let ku = k_csc.matvec(&sol);
                let r1: Vec<f64> = rhs.iter().zip(&ku).map(|(a, b)| a - b).collect();
                let d1 = factor.solve(&r1);
                for (a, b) in sol.iter_mut().zip(&d1) {
                    *a += *b;
                }
                if sol.iter().any(|x| !x.is_finite()) {
                    return fail_modal(
                        FemStatus::NotConverged,
                        asm.mesher_used,
                        t0,
                        warnings,
                        "LDL^T-Loesung waehrend der Modalanalyse (K y = M v) ergab NaN/Inf.",
                    );
                }
                sol
            } else {
                match solve_pcg_modal(&asm.csr_cols, &asm.inv_diag, &rhs, 1e-8, max_pcg_iters, ctx)
                {
                    Ok(y) => y,
                    Err(PcgError::Cancelled(err)) => {
                        return fail_modal(
                            FemStatus::Cancelled,
                            asm.mesher_used,
                            t0,
                            warnings,
                            format!("Modalanalyse abgebrochen: {err}"),
                        );
                    }
                    Err(PcgError::NotConverged(_)) => {
                        return fail_modal(
                            FemStatus::NotConverged,
                            asm.mesher_used,
                            t0,
                            warnings,
                            "PCG-Loesung waehrend der Modalanalyse (K y = M v) fehlgeschlagen.",
                        );
                    }
                }
            };
            y_vecs.push(y);
        }

        // M-orthonormalize Y -> Q so Q^T M Q = I
        m_orthonormalize(&mut y_vecs);
        let rq = y_vecs.len();
        if rq < k {
            return fail_modal(
                FemStatus::NotConverged,
                asm.mesher_used,
                t0,
                warnings,
                "Unterraum-Rangverlust waehrend der Modalanalyse.",
            );
        }

        // Rayleigh-Ritz projection: K_proj[a][b] = q_a^T (K * q_b)
        let mut kq_vecs: Vec<Vec<f64>> = Vec::with_capacity(rq);
        for qv in &y_vecs {
            let mut kq = vec![0.0_f64; ndof];
            for &i in &asm.free_dofs {
                let mut sum = 0.0;
                for &(c, val) in &asm.csr_cols[i] {
                    sum += val * qv[c];
                }
                kq[i] = sum;
            }
            kq_vecs.push(kq);
        }

        let mut k_proj = vec![vec![0.0_f64; rq]; rq];
        for a in 0..rq {
            for b in a..rq {
                let mut s = 0.0;
                for &i in &asm.free_dofs {
                    s += y_vecs[a][i] * kq_vecs[b][i];
                }
                k_proj[a][b] = s;
                k_proj[b][a] = s;
            }
        }

        let (lambdas, z_cols) = jacobi_symmetric_eigen(k_proj);

        // Rotate Ritz vectors back into full DOF space: v_j = sum_a Z[a][j] * q_a
        let mut next_subspace: Vec<Vec<f64>> = Vec::with_capacity(rq);
        for col in &z_cols {
            let mut v = vec![0.0_f64; ndof];
            for (a, &coef) in col.iter().enumerate() {
                if coef.abs() < 1e-16 {
                    continue;
                }
                for &i in &asm.free_dofs {
                    v[i] += coef * y_vecs[a][i];
                }
            }
            next_subspace.push(v);
        }
        subspace = next_subspace;

        // Check relative eigenvalue convergence on the lowest `k` modes plus any immediate
        // boundary-degenerate companion modes (within <= 2% frequency spacing of mode `k`).
        let mut k_conv = k;
        if k > 0 && lambdas.len() > k {
            let f_last = lambdas[k - 1].max(0.0).sqrt() / std::f64::consts::TAU;
            let mut f_cluster_start = f_last;
            for j in (0..k - 1).rev() {
                let fj = lambdas[j].max(0.0).sqrt() / std::f64::consts::TAU;
                if fj.is_finite()
                    && fj > 1e-12
                    && (f_cluster_start - fj).abs() / f_cluster_start.max(fj)
                        <= DEGENERATE_CLUSTER_MAX_REL_GAP
                    && (f_last - fj).abs() / f_last.max(fj) <= DEGENERATE_CLUSTER_MAX_REL_SPAN
                {
                    f_cluster_start = fj;
                } else {
                    break;
                }
            }
            let mut f_prev_ext = f_last;
            while k_conv < lambdas.len() && k_conv < k + 3 && f_last.is_finite() && f_last > 1e-12 {
                let lam_ext = lambdas[k_conv];
                if !lam_ext.is_finite() || lam_ext <= 1e-12 {
                    break;
                }
                let f_ext = lam_ext.sqrt() / std::f64::consts::TAU;
                let adj_gap = (f_ext - f_prev_ext).abs() / f_ext.max(f_prev_ext);
                let total_span = (f_ext - f_cluster_start).abs() / f_ext.max(f_cluster_start);
                if adj_gap <= DEGENERATE_CLUSTER_MAX_REL_GAP
                    && total_span <= DEGENERATE_CLUSTER_MAX_REL_SPAN
                {
                    f_prev_ext = f_ext;
                    k_conv += 1;
                } else {
                    break;
                }
            }
        }
        let mut max_rel_change = 0.0_f64;
        let mut all_positive = true;
        for (j, &lam) in lambdas.iter().enumerate().take(k_conv) {
            if !lam.is_finite() || lam <= 0.0 {
                all_positive = false;
                max_rel_change = f64::INFINITY;
                continue;
            }
            let prev = prev_lambdas.get(j).copied().unwrap_or(f64::INFINITY);
            if prev.is_finite() && prev > 0.0 {
                let rel = (lam - prev).abs() / lam.max(1e-12);
                max_rel_change = max_rel_change.max(rel);
            } else {
                max_rel_change = f64::INFINITY;
            }
        }
        let copy_len = prev_lambdas.len().min(lambdas.len());
        prev_lambdas[..copy_len].copy_from_slice(&lambdas[..copy_len]);
        final_lambdas = lambdas;
        if all_positive && iter >= 2 && max_rel_change < 1e-4 {
            converged = true;
            break;
        }
    }

    if !converged {
        return fail_modal(
            FemStatus::NotConverged,
            asm.mesher_used,
            t0,
            warnings,
            "Abbruch: Subspace-Iteration der Modalanalyse nicht konvergiert.",
        );
    }

    let mut modes = Vec::with_capacity(k);
    for (j, u_mode) in subspace.iter().enumerate().take(k) {
        let raw_lam = final_lambdas.get(j).copied().unwrap_or(f64::NAN);
        if !raw_lam.is_finite() || raw_lam <= 1e-12 {
            return fail_modal(
                FemStatus::InvalidInsufficientSupports,
                asm.mesher_used,
                t0,
                warnings,
                format!(
                    "Abbruch: Unzureichende Lagerung — Starrkoerpermodus oder ungueltiger Eigenwert in Mode {} (lambda={raw_lam:.3e}).",
                    j + 1
                ),
            );
        }
        let lam = raw_lam;
        let omega_rad_s = lam.sqrt();
        let frequency_hz = omega_rad_s / std::f64::consts::TAU;

        let mut node_amp = vec![0.0_f64; num_nodes];
        let mut max_amp = 0.0_f64;
        for nid in 0..num_nodes {
            let a = (u_mode[3 * nid].powi(2)
                + u_mode[3 * nid + 1].powi(2)
                + u_mode[3 * nid + 2].powi(2))
            .sqrt();
            node_amp[nid] = a;
            if a > max_amp {
                max_amp = a;
            }
        }
        if max_amp > 1e-15 {
            let inv = 1.0 / max_amp;
            for a in &mut node_amp {
                *a *= inv;
            }
        }
        let (vertex_amplitudes, _, _) =
            map_nodes_to_render_mesh(&asm.node_coords, &node_amp, u_mode, mesh, asm.search_radius);

        modes.push(ModalMode {
            mode_index: j + 1,
            frequency_hz,
            omega_rad_s,
            vertex_amplitudes,
        });
    }

    let elem_type = ModalElementType::from_mesher_label(&asm.mesher_used);
    let bc_summary = if !cfg.fixed_face_ids.is_empty() {
        format!("RigidClamp(BRepFaces {:?})", cfg.fixed_face_ids)
    } else {
        format!("RigidClamp(BoundarySide::{:?})", cfg.fixed_side)
    };
    let mass_source = match elem_type {
        ModalElementType::Tet10 => "HRZ diagonal lumped mass matrix (quadratic Tet10)".to_string(),
        ModalElementType::Tet4 => "Diagonal lumped mass matrix (linear Tet4)".to_string(),
        ModalElementType::Hex8 => "Diagonal lumped mass matrix (voxel Hex8)".to_string(),
        ModalElementType::Unknown => "Diagonal lumped mass matrix".to_string(),
    };
    let model_provenance = ModalModelProvenance {
        model_kind: ModalModelKind::Continuum3DFea,
        element_type: elem_type,
        mesher_used: asm.mesher_used.clone(),
        num_elements: asm.num_elements,
        num_nodes,
        grid_resolution: cfg.grid_resolution,
        boundary_condition: bc_summary,
        material_name: cfg.material.name().to_string(),
        youngs_modulus_mpa: cfg.material.youngs_modulus_mpa(),
        poissons_ratio: cfg.material.poissons_ratio(),
        density_g_cm3: cfg.material.density_g_cm3(),
        mass_source,
        not_equivalent_to_1d_campbell: true,
        externally_physically_validated: false,
    };
    let convergence = ModalConvergenceEvidence::single_mesh_unverified(asm.num_elements, elem_type);
    let mut warnings = warnings;
    warnings.push(format!(
        "Hinweis: Einzelnetz-Modalanalyse ({:?}, {} Elemente) — Eigenwerte numerisch geloest, aber Netzkonvergenz NICHT geprueft (SingleMeshUnverified, release_bindable=false).",
        elem_type, asm.num_elements
    ));

    let mode_dof_slices: Vec<&[f64]> = subspace.iter().take(k).map(Vec::as_slice).collect();
    // Collect any converged boundary-degenerate companion eigenvectors from `subspace[k..]`
    // belonging to the same degenerate multiplet as the final requested mode `modes[k-1]`.
    let mut boundary_companion_dofs: Vec<(f64, &[f64])> = Vec::new();
    if let Some(last_mode) = modes.last() {
        let f_last = last_mode.frequency_hz;
        let mut f_cluster_start = f_last;
        for m in modes.iter().rev().skip(1) {
            let fj = m.frequency_hz;
            if fj.is_finite()
                && fj > 1e-12
                && (f_cluster_start - fj).abs() / f_cluster_start.max(fj)
                    <= DEGENERATE_CLUSTER_MAX_REL_GAP
                && (f_last - fj).abs() / f_last.max(fj) <= DEGENERATE_CLUSTER_MAX_REL_SPAN
            {
                f_cluster_start = fj;
            } else {
                break;
            }
        }
        let mut f_prev_ext = f_last;
        for j in k..subspace.len().min(final_lambdas.len()).min(k + 3) {
            let lam_ext = final_lambdas[j];
            if !lam_ext.is_finite() || lam_ext <= 1e-12 {
                break;
            }
            let f_ext = lam_ext.sqrt() / std::f64::consts::TAU;
            let adj_gap = (f_ext - f_prev_ext).abs() / f_ext.max(f_prev_ext);
            let total_span = (f_ext - f_cluster_start).abs() / f_ext.max(f_cluster_start);
            if adj_gap <= DEGENERATE_CLUSTER_MAX_REL_GAP
                && total_span <= DEGENERATE_CLUSTER_MAX_REL_SPAN
            {
                boundary_companion_dofs.push((f_ext, subspace[j].as_slice()));
                f_prev_ext = f_ext;
            } else {
                break;
            }
        }
    }
    let mode_shape_fields = sample_modal_vector_field_set(
        &asm.node_coords,
        &mode_dof_slices,
        &boundary_companion_dofs,
        mass_props.bbox_min,
        mass_props.bbox_max,
        asm.search_radius,
    );

    seal_result(
        ModalAnalysisResult {
            status: FemStatus::Valid,
            mesher_used: asm.mesher_used,
            num_elements: asm.num_elements,
            num_nodes,
            modes,
            elapsed_ms: t0.elapsed().as_secs_f64() * 1000.0,
            warnings,
            integrity: None,
            numerical_eigen_converged: true,
            model_provenance,
            convergence,
            release_bindable: false,
            overall_verdict: crate::verify::OverallEngineeringVerdict::NotVerified,
            mode_shape_fields,
        },
        Some(discrete_proof),
    )
}

pub(crate) type Tet4MeshData = (Vec<[f64; 3]>, Vec<[usize; 4]>, f64);

/// Builds a compacted conformal `Tet4` mesh from a 3D `BrepSolid` using Gmsh, dropping degenerate
/// tetrahedra and compacting away orphan `$Nodes` so every remaining node belongs to at least one
/// non-degenerate element (preventing zero pivots in Sparse $LDL^T$).
pub(crate) fn build_conformal_tet4_for_multiphysics(
    solid: &BrepSolid,
    mass_props: &MassProperties,
    grid_resolution: usize,
) -> Result<Tet4MeshData, String> {
    build_conformal_tet4_for_multiphysics_ctx(
        solid,
        mass_props,
        grid_resolution,
        &crate::job::JobContext::new(),
    )
}

pub(crate) fn build_conformal_tet4_for_multiphysics_ctx(
    solid: &BrepSolid,
    mass_props: &MassProperties,
    grid_resolution: usize,
    ctx: &crate::job::JobContext,
) -> Result<Tet4MeshData, String> {
    if let Err(je) = ctx.check() {
        return Err(format!("CANCELLED: {je}"));
    }
    let bmin = mass_props.bbox_min;
    let bmax = mass_props.bbox_max;
    let gmsh_bin = find_gmsh_binary().ok_or_else(|| {
        "Gmsh binary not found for conformal Tet4 multiphysics meshing".to_string()
    })?;
    let base_clmax = compute_gmsh_clmax(bmin, bmax, grid_resolution);
    let (msh_txt, _strategy, clmax, _warnings) =
        run_gmsh_with_retry(&gmsh_bin, solid, base_clmax, 1, "mp4", ctx)?;

    let mut id_to_idx: HashMap<usize, usize> = HashMap::new();
    let mut raw_nodes: Vec<[f64; 3]> = Vec::new();
    let mut raw_tets: Vec<[usize; 4]> = Vec::new();
    let mut section = "";
    let mut skip_count_line = false;
    for line in msh_txt.lines() {
        let t = line.trim();
        if t == "$Nodes" {
            section = "nodes";
            skip_count_line = true;
            continue;
        } else if t == "$EndNodes" || t == "$EndElements" {
            section = "";
            continue;
        } else if t == "$Elements" {
            section = "elems";
            skip_count_line = true;
            continue;
        }
        if skip_count_line {
            skip_count_line = false;
            continue;
        }
        if section == "nodes" {
            let parts: Vec<&str> = t.split_whitespace().collect();
            if parts.len() >= 4 {
                if let (Ok(id), Ok(x), Ok(y), Ok(z)) = (
                    parts[0].parse::<usize>(),
                    parts[1].parse::<f64>(),
                    parts[2].parse::<f64>(),
                    parts[3].parse::<f64>(),
                ) {
                    if x.is_finite() && y.is_finite() && z.is_finite() {
                        let idx = raw_nodes.len();
                        id_to_idx.insert(id, idx);
                        raw_nodes.push([x, y, z]);
                    }
                }
            }
        } else if section == "elems" {
            let parts: Vec<&str> = t.split_whitespace().collect();
            if parts.len() >= 7 {
                if let (Ok(etype), Ok(ntags)) =
                    (parts[1].parse::<usize>(), parts[2].parse::<usize>())
                {
                    if etype == 4 && parts.len() >= 3 + ntags + 4 {
                        let base = 3 + ntags;
                        if let (Ok(a), Ok(b), Ok(c), Ok(d)) = (
                            parts[base].parse::<usize>(),
                            parts[base + 1].parse::<usize>(),
                            parts[base + 2].parse::<usize>(),
                            parts[base + 3].parse::<usize>(),
                        ) {
                            if let (Some(&ia), Some(&ib), Some(&ic), Some(&id_)) = (
                                id_to_idx.get(&a),
                                id_to_idx.get(&b),
                                id_to_idx.get(&c),
                                id_to_idx.get(&d),
                            ) {
                                let pts =
                                    [raw_nodes[ia], raw_nodes[ib], raw_nodes[ic], raw_nodes[id_]];
                                if crate::fem_physics::tet4_vol_and_grads(pts).is_some() {
                                    raw_tets.push([ia, ib, ic, id_]);
                                }
                            }
                        }
                    }
                }
            }
        }
    }

    // Compact away orphan nodes not referenced by any valid tetrahedron
    let mut old_to_new: Vec<Option<usize>> = vec![None; raw_nodes.len()];
    let mut nodes: Vec<[f64; 3]> = Vec::with_capacity(raw_nodes.len());
    let mut tets: Vec<[usize; 4]> = Vec::with_capacity(raw_tets.len());
    for tet in raw_tets {
        let mut mapped = [0usize; 4];
        for k in 0..4 {
            let old = tet[k];
            mapped[k] = match old_to_new[old] {
                Some(nidx) => nidx,
                None => {
                    let nidx = nodes.len();
                    old_to_new[old] = Some(nidx);
                    nodes.push(raw_nodes[old]);
                    nidx
                }
            };
        }
        tets.push(mapped);
    }

    if tets.is_empty() || nodes.len() < 4 {
        return Err("Gmsh Tet4 multiphysics mesh contains no valid tetrahedra".into());
    }
    Ok((nodes, tets, clmax))
}

fn select_multiphysics_bc_nodes(
    nodes: &[[f64; 3]],
    mesh: &RenderMesh,
    face_ids: &[u32],
    side: BoundarySide,
    clmax: f64,
) -> Vec<usize> {
    let mut amin = [f64::INFINITY; 3];
    let mut amax = [f64::NEG_INFINITY; 3];
    for p in nodes {
        for k in 0..3 {
            amin[k] = amin[k].min(p[k]);
            amax[k] = amax[k].max(p[k]);
        }
    }
    if !face_ids.is_empty() {
        let face_tol = compute_scaled_face_tol((clmax * 0.14).clamp(0.15, 1.5), amin, amax);
        return select_nodes_on_brep_faces(nodes, mesh, face_ids, face_tol)
            .into_iter()
            .enumerate()
            .filter_map(|(i, hit)| hit.then_some(i))
            .collect();
    }
    // Tight surface tolerance (0.1% of span, capped at 0.05 mm) so interior nodes are never grabbed
    let btol = [
        ((amax[0] - amin[0]).abs() * 1e-3).clamp(1e-4, 0.05),
        ((amax[1] - amin[1]).abs() * 1e-3).clamp(1e-4, 0.05),
        ((amax[2] - amin[2]).abs() * 1e-3).clamp(1e-4, 0.05),
    ];
    nodes
        .iter()
        .enumerate()
        .filter(|(_, &p)| side_matches(side, p, amin, amax, btol))
        .map(|(i, _)| i)
        .collect()
}

/// Runs live 3D steady-state thermal conduction analysis on a B-Rep solid using Gmsh conformal `Tet4`
/// meshing and [`crate::fem_physics::solve_steady_state_thermal`]. Supports explicit `fixed_face_ids`
/// (cold boundary) and `load_face_ids` (hot boundary) with tight surface-node matching.
pub fn run_thermal_analysis(
    solid: &BrepSolid,
    mesh: &RenderMesh,
    mass_props: &MassProperties,
    config: &FemConfig,
    hot_temp_c: f64,
    cold_temp_c: f64,
    conductivity_w_mk: f64,
) -> Result<crate::fem_physics::ThermalAnalysisResult, String> {
    run_thermal_analysis_with_context(
        solid,
        mesh,
        mass_props,
        config,
        hot_temp_c,
        cold_temp_c,
        conductivity_w_mk,
        None,
        &crate::job::JobContext::new(),
    )
}

/// Authoritative snapshot-bound 3D steady-state thermal conduction FEM entry point sealing a
/// Schema v3 [`MultiPhysicsIntegrityCertificate`] bound to `snapshot` and `config`.
pub fn run_thermal_analysis_on_snapshot(
    snapshot: &FemSolveSnapshot,
    config: &ThermalFemConfig,
    ctx: &crate::job::JobContext,
) -> Result<crate::fem_physics::ThermalAnalysisResult, String> {
    if config.base.material != snapshot.material {
        return Err(format!(
            "Werkstoff-Mismatch vor Thermal-FEM-Solve: ThermalFemConfig.base.material={:?} stimmt nicht mit Snapshot.material={:?} ueberein.",
            config.base.material, snapshot.material
        ));
    }
    if let Some(ref prov) = snapshot.tessellation_provenance {
        prov.verify_against(&snapshot.solid, &snapshot.mesh)?;
    }
    run_thermal_analysis_internal_bound(
        &snapshot.solid,
        &snapshot.mesh,
        &snapshot.mass_props,
        config,
        Some(&snapshot.tnp_registry),
        Some(&snapshot.binding),
        snapshot.tessellation_provenance.as_deref(),
        ctx,
    )
}

/// Authoritative document-bound 3D steady-state thermal conduction FEM entry point capturing an
/// immutable [`FemSolveSnapshot`] directly from `(doc, rebuild)` BEFORE meshing or solving.
pub fn run_thermal_analysis_for_document(
    doc: &crate::document::PartDocument,
    rebuild: &crate::eval::RebuildOutput,
    config: &ThermalFemConfig,
    ctx: &crate::job::JobContext,
) -> Result<crate::fem_physics::ThermalAnalysisResult, String> {
    ensure_verified_document_material(doc, "Thermal-FEM")?;
    if config.base.material != doc.material {
        return Err(format!(
            "Werkstoff-Mismatch vor Thermal-FEM-Solve: ThermalFemConfig.base.material={:?} stimmt nicht mit PartDocument.material={:?} ueberein.",
            config.base.material, doc.material
        ));
    }
    let snapshot = FemSolveSnapshot::capture(doc, rebuild)?;
    run_thermal_analysis_on_snapshot(&snapshot, config, ctx)
}

#[allow(clippy::too_many_arguments)]
pub fn run_thermal_analysis_with_context(
    solid: &BrepSolid,
    mesh: &RenderMesh,
    mass_props: &MassProperties,
    config: &FemConfig,
    hot_temp_c: f64,
    cold_temp_c: f64,
    conductivity_w_mk: f64,
    registry: Option<&crate::tnp::TnpRegistry>,
    ctx: &crate::job::JobContext,
) -> Result<crate::fem_physics::ThermalAnalysisResult, String> {
    let th_cfg = ThermalFemConfig::from_fem_config(
        config.clone(),
        hot_temp_c,
        cold_temp_c,
        conductivity_w_mk,
    );
    run_thermal_analysis_internal_bound(solid, mesh, mass_props, &th_cfg, registry, None, None, ctx)
}

#[allow(clippy::too_many_arguments)]
fn run_thermal_analysis_internal_bound(
    solid: &BrepSolid,
    mesh: &RenderMesh,
    mass_props: &MassProperties,
    th_cfg: &ThermalFemConfig,
    registry: Option<&crate::tnp::TnpRegistry>,
    binding: Option<&FemModelBindingContext>,
    explicit_provenance: Option<&hainbuch_kernel::TessellationProvenance>,
    ctx: &crate::job::JobContext,
) -> Result<crate::fem_physics::ThermalAnalysisResult, String> {
    ctx.check().map_err(|e| e.to_string())?;
    let physics_cfg_sha =
        compute_thermal_physics_config_fingerprint_v3(th_cfg, mesh, mass_props, registry)?;
    let presolve = capture_presolve_multiphysics_proof(
        solid,
        mesh,
        mass_props,
        th_cfg.base.material,
        registry,
        physics_cfg_sha,
        binding,
        explicit_provenance,
    )?;
    let resolved_cfg = resolve_fem_boundaries(&th_cfg.base, mesh, registry)?;
    let config = &resolved_cfg;
    let hot_temp_c = th_cfg.hot_temp_c;
    let cold_temp_c = th_cfg.cold_temp_c;
    let conductivity_w_mk = th_cfg.conductivity_w_mk;
    let internal_heat_w_m3 = th_cfg.internal_heat_w_m3;
    if !hot_temp_c.is_finite() || !cold_temp_c.is_finite() {
        return Err("Thermal boundary temperatures must be finite".into());
    }
    if !conductivity_w_mk.is_finite() || conductivity_w_mk <= 0.0 {
        return Err("Thermal conductivity must be finite and strictly positive".into());
    }
    if !internal_heat_w_m3.is_finite() {
        return Err("Thermal internal heat generation must be finite".into());
    }
    if config.fixed_face_ids.is_empty()
        && config.load_face_ids.is_empty()
        && config.fixed_side == config.load_side
    {
        return Err(
            "Thermal cold (fixed_side) and hot (load_side) boundaries must be distinct".into(),
        );
    }

    let (nodes, tets, clmax) =
        build_conformal_tet4_for_multiphysics_ctx(solid, mass_props, config.grid_resolution, ctx)?;
    ctx.check_mesh_budget(
        nodes.len(),
        estimate_actual_fem_solver_bytes(nodes.len(), tets.len(), 4),
    )
    .map_err(|e| e.to_string())?;
    ctx.set_progress(0.5);
    let cold_nodes = select_multiphysics_bc_nodes(
        &nodes,
        mesh,
        &config.fixed_face_ids,
        config.fixed_side,
        clmax,
    );
    let mut hot_nodes =
        select_multiphysics_bc_nodes(&nodes, mesh, &config.load_face_ids, config.load_side, clmax);
    if cold_nodes.is_empty() || hot_nodes.is_empty() {
        return Err("Thermal boundary sides/faces have no mesh nodes".into());
    }
    // Exclude any nodes overlapping cold_nodes so conflicting Dirichlet temperatures never silently
    // overwrite each other into an isothermal solution.
    let cold_set: HashSet<usize> = cold_nodes.iter().copied().collect();
    hot_nodes.retain(|nid| !cold_set.contains(nid));
    if hot_nodes.is_empty() {
        return Err(
            "Thermal hot boundary completely overlaps cold boundary; choose distinct faces/sides"
                .into(),
        );
    }
    let dirichlet_bcs = vec![
        crate::fem_physics::ThermalDirichletBc {
            node_indices: cold_nodes,
            temperature_c: cold_temp_c,
        },
        crate::fem_physics::ThermalDirichletBc {
            node_indices: hot_nodes,
            temperature_c: hot_temp_c,
        },
    ];
    let volume_mesh_sha256 = compute_volume_mesh_fingerprint_v3("Tet4-Thermal", &nodes, &tets)?;
    let discrete_bc_sha256 = compute_thermal_discrete_bc_fingerprint_v3(
        &dirichlet_bcs,
        &[],
        &[],
        conductivity_w_mk,
        internal_heat_w_m3,
    )?;
    let mut res = crate::fem_physics::solve_steady_state_thermal(
        &crate::fem_physics::ThermalAnalysisInput {
            nodes_mm: nodes,
            tets,
            conductivity_w_mk,
            internal_heat_w_m3,
            dirichlet_bcs,
            convection_bcs: vec![],
            heat_flux_bcs: vec![],
        },
    )?;
    let payload_sha = compute_thermal_result_payload_sha256(&res)?;
    let cert = seal_multiphysics_certificate(
        MultiPhysicsSolverKind::Thermal,
        format!("Conformal Tet4 Thermal (Gmsh, clmax={clmax:.1} mm)"),
        presolve,
        Some(DiscreteSolveProof {
            volume_mesh_sha256,
            discrete_bc_sha256,
            tet10_jacobian_cert: None,
        }),
        payload_sha,
    )?;
    res.integrity = Some(cert);
    Ok(res)
}

/// Runs live 3D linear eigenvalue buckling analysis (`K * phi = -lambda * K_G * phi`) on a B-Rep
/// solid using Gmsh conformal `Tet4` meshing and [`crate::fem_physics::solve_linear_buckling`].
/// Supports explicit `fixed_face_ids` / `load_face_ids` and excludes fixed nodes from load
/// distribution so 100% of `config.force_n` acts on free loaded nodes.
pub fn run_buckling_analysis(
    solid: &BrepSolid,
    mesh: &RenderMesh,
    mass_props: &MassProperties,
    config: &FemConfig,
    num_modes: usize,
) -> Result<crate::fem_physics::BucklingAnalysisResult, String> {
    run_buckling_analysis_with_context(
        solid,
        mesh,
        mass_props,
        config,
        num_modes,
        None,
        &crate::job::JobContext::new(),
    )
}

/// Authoritative snapshot-bound 3D linear eigenvalue buckling FEM entry point sealing a Schema v3
/// [`MultiPhysicsIntegrityCertificate`] bound to `snapshot` and `config`.
pub fn run_buckling_analysis_on_snapshot(
    snapshot: &FemSolveSnapshot,
    config: &BucklingFemConfig,
    ctx: &crate::job::JobContext,
) -> Result<crate::fem_physics::BucklingAnalysisResult, String> {
    if config.base.material != snapshot.material {
        return Err(format!(
            "Werkstoff-Mismatch vor Buckling-FEM-Solve: BucklingFemConfig.base.material={:?} stimmt nicht mit Snapshot.material={:?} ueberein.",
            config.base.material, snapshot.material
        ));
    }
    if config.num_modes == 0 {
        return Err("BucklingFemConfig.num_modes muss >= 1 sein.".into());
    }
    if let Some(ref prov) = snapshot.tessellation_provenance {
        prov.verify_against(&snapshot.solid, &snapshot.mesh)?;
    }
    run_buckling_analysis_internal_bound(
        &snapshot.solid,
        &snapshot.mesh,
        &snapshot.mass_props,
        config,
        Some(&snapshot.tnp_registry),
        Some(&snapshot.binding),
        snapshot.tessellation_provenance.as_deref(),
        ctx,
    )
}

/// Authoritative document-bound 3D linear eigenvalue buckling FEM entry point capturing an
/// immutable [`FemSolveSnapshot`] directly from `(doc, rebuild)` BEFORE meshing or solving.
pub fn run_buckling_analysis_for_document(
    doc: &crate::document::PartDocument,
    rebuild: &crate::eval::RebuildOutput,
    config: &BucklingFemConfig,
    ctx: &crate::job::JobContext,
) -> Result<crate::fem_physics::BucklingAnalysisResult, String> {
    ensure_verified_document_material(doc, "Buckling-FEM")?;
    if config.base.material != doc.material {
        return Err(format!(
            "Werkstoff-Mismatch vor Buckling-FEM-Solve: BucklingFemConfig.base.material={:?} stimmt nicht mit PartDocument.material={:?} ueberein.",
            config.base.material, doc.material
        ));
    }
    let snapshot = FemSolveSnapshot::capture(doc, rebuild)?;
    run_buckling_analysis_on_snapshot(&snapshot, config, ctx)
}

pub fn run_buckling_analysis_with_context(
    solid: &BrepSolid,
    mesh: &RenderMesh,
    mass_props: &MassProperties,
    config: &FemConfig,
    num_modes: usize,
    registry: Option<&crate::tnp::TnpRegistry>,
    ctx: &crate::job::JobContext,
) -> Result<crate::fem_physics::BucklingAnalysisResult, String> {
    let bk_cfg = BucklingFemConfig::from_fem_config(config.clone(), num_modes.max(1));
    run_buckling_analysis_internal_bound(
        solid, mesh, mass_props, &bk_cfg, registry, None, None, ctx,
    )
}

#[allow(clippy::too_many_arguments)]
fn run_buckling_analysis_internal_bound(
    solid: &BrepSolid,
    mesh: &RenderMesh,
    mass_props: &MassProperties,
    bk_cfg: &BucklingFemConfig,
    registry: Option<&crate::tnp::TnpRegistry>,
    binding: Option<&FemModelBindingContext>,
    explicit_provenance: Option<&hainbuch_kernel::TessellationProvenance>,
    ctx: &crate::job::JobContext,
) -> Result<crate::fem_physics::BucklingAnalysisResult, String> {
    ctx.check().map_err(|e| e.to_string())?;
    let physics_cfg_sha =
        compute_buckling_physics_config_fingerprint_v3(bk_cfg, mesh, mass_props, registry)?;
    let presolve = capture_presolve_multiphysics_proof(
        solid,
        mesh,
        mass_props,
        bk_cfg.base.material,
        registry,
        physics_cfg_sha,
        binding,
        explicit_provenance,
    )?;
    let resolved_cfg = resolve_fem_boundaries(&bk_cfg.base, mesh, registry)?;
    let config = &resolved_cfg;
    let effective_modes = bk_cfg.num_modes.clamp(1, 6);
    if !config.force_n.iter().all(|v| v.is_finite()) {
        return Err("Buckling force_n components must all be finite".into());
    }
    let force_mag = config.force_n[0]
        .hypot(config.force_n[1])
        .hypot(config.force_n[2]);
    if !force_mag.is_finite() || force_mag < 1e-12 || force_mag > 1e12 {
        return Err("Buckling force_n magnitude must be finite, non-zero, and <= 1e12 N".into());
    }

    let (nodes, tets, clmax) =
        build_conformal_tet4_for_multiphysics_ctx(solid, mass_props, config.grid_resolution, ctx)?;
    ctx.check_mesh_budget(
        nodes.len() * 3,
        estimate_actual_fem_solver_bytes(nodes.len() * 3, tets.len(), 4),
    )
    .map_err(|e| e.to_string())?;
    ctx.set_progress(0.5);
    let fixed_nodes = select_multiphysics_bc_nodes(
        &nodes,
        mesh,
        &config.fixed_face_ids,
        config.fixed_side,
        clmax,
    );
    let mut load_nodes =
        select_multiphysics_bc_nodes(&nodes, mesh, &config.load_face_ids, config.load_side, clmax);
    if fixed_nodes.is_empty() {
        return Err("Buckling fixed boundary side/face has no mesh nodes".into());
    }
    // Exclude fixed nodes BEFORE distributing force_n so no load share is lost to Dirichlet DOFs
    // (which would unconservatively inflate critical_load_factor).
    let fixed_set: HashSet<usize> = fixed_nodes.iter().copied().collect();
    load_nodes.retain(|nid| !fixed_set.contains(nid));
    if load_nodes.is_empty() {
        return Err(
            "Buckling load boundary has no free nodes after excluding fixed support nodes".into(),
        );
    }
    let inv_n = 1.0 / (load_nodes.len() as f64);
    let nodal_forces_n: Vec<(usize, [f64; 3])> = load_nodes
        .into_iter()
        .map(|nid| {
            (
                nid,
                [
                    config.force_n[0] * inv_n,
                    config.force_n[1] * inv_n,
                    config.force_n[2] * inv_n,
                ],
            )
        })
        .collect();
    let e_mpa = config.material.youngs_modulus_mpa();
    let nu = config.material.poissons_ratio();
    let volume_mesh_sha256 = compute_volume_mesh_fingerprint_v3("Tet4-Buckling", &nodes, &tets)?;
    let discrete_bc_sha256 = compute_buckling_discrete_bc_fingerprint_v3(
        nodes.len() * 3,
        &fixed_nodes,
        &nodal_forces_n,
        e_mpa,
        nu,
        effective_modes,
    )?;
    let mut res =
        crate::fem_physics::solve_linear_buckling(&crate::fem_physics::BucklingAnalysisInput {
            nodes_mm: nodes,
            tets,
            youngs_modulus_mpa: e_mpa,
            poissons_ratio: nu,
            fixed_nodes,
            nodal_forces_n,
            num_modes: effective_modes,
        })?;
    let payload_sha = compute_buckling_result_payload_sha256(&res)?;
    let cert = seal_multiphysics_certificate(
        MultiPhysicsSolverKind::Buckling,
        format!("Conformal Tet4 Buckling (Gmsh, clmax={clmax:.1} mm)"),
        presolve,
        Some(DiscreteSolveProof {
            volume_mesh_sha256,
            discrete_bc_sha256,
            tet10_jacobian_cert: None,
        }),
        payload_sha,
    )?;
    res.integrity = Some(cert);
    Ok(res)
}

/// Runs live 3D coupled thermo-mechanical FEM (`T(x,y,z) -> eps_th = alpha*(T - T_ref) ->
/// thermal displacement & Cauchy/von Mises stress`) on a B-Rep solid using Gmsh conformal `Tet4`
/// meshing and [`crate::fem_physics::solve_coupled_thermomechanical`].
///
/// The `fixed_face_ids` / `fixed_side` boundary is clamped structurally (`ux=uy=uz=0`) and held
/// at `cold_temp_c`, while `load_face_ids` / `load_side` is held at `hot_temp_c` (plus optional
/// superimposed mechanical `config.force_n`).
#[allow(clippy::too_many_arguments)]
pub fn run_thermomechanical_analysis(
    solid: &BrepSolid,
    mesh: &RenderMesh,
    mass_props: &MassProperties,
    config: &FemConfig,
    hot_temp_c: f64,
    cold_temp_c: f64,
    ref_temp_c: f64,
    conductivity_w_mk: f64,
    alpha_per_k: f64,
) -> Result<crate::fem_physics::ThermoMechanicalResult, String> {
    run_thermomechanical_analysis_with_context(
        solid,
        mesh,
        mass_props,
        config,
        hot_temp_c,
        cold_temp_c,
        ref_temp_c,
        conductivity_w_mk,
        alpha_per_k,
        None,
        &crate::job::JobContext::new(),
    )
}

/// Authoritative snapshot-bound coupled 3D thermo-mechanical FEM entry point sealing a Schema v3
/// [`MultiPhysicsIntegrityCertificate`] bound to `snapshot` and `config`.
pub fn run_thermomechanical_analysis_on_snapshot(
    snapshot: &FemSolveSnapshot,
    config: &ThermoMechanicalFemConfig,
    ctx: &crate::job::JobContext,
) -> Result<crate::fem_physics::ThermoMechanicalResult, String> {
    if config.base.material != snapshot.material {
        return Err(format!(
            "Werkstoff-Mismatch vor ThermoMechanical-FEM-Solve: ThermoMechanicalFemConfig.base.material={:?} stimmt nicht mit Snapshot.material={:?} ueberein.",
            config.base.material, snapshot.material
        ));
    }
    if let Some(ref prov) = snapshot.tessellation_provenance {
        prov.verify_against(&snapshot.solid, &snapshot.mesh)?;
    }
    run_thermomechanical_analysis_internal_bound(
        &snapshot.solid,
        &snapshot.mesh,
        &snapshot.mass_props,
        config,
        Some(&snapshot.tnp_registry),
        Some(&snapshot.binding),
        snapshot.tessellation_provenance.as_deref(),
        ctx,
    )
}

/// Authoritative document-bound coupled 3D thermo-mechanical FEM entry point capturing an
/// immutable [`FemSolveSnapshot`] directly from `(doc, rebuild)` BEFORE meshing or solving.
pub fn run_thermomechanical_analysis_for_document(
    doc: &crate::document::PartDocument,
    rebuild: &crate::eval::RebuildOutput,
    config: &ThermoMechanicalFemConfig,
    ctx: &crate::job::JobContext,
) -> Result<crate::fem_physics::ThermoMechanicalResult, String> {
    if config.base.material != doc.material {
        return Err(format!(
            "Werkstoff-Mismatch vor ThermoMechanical-FEM-Solve: ThermoMechanicalFemConfig.base.material={:?} stimmt nicht mit PartDocument.material={:?} ueberein.",
            config.base.material, doc.material
        ));
    }
    let snapshot = FemSolveSnapshot::capture(doc, rebuild)?;
    run_thermomechanical_analysis_on_snapshot(&snapshot, config, ctx)
}

#[allow(clippy::too_many_arguments)]
pub fn run_thermomechanical_analysis_with_context(
    solid: &BrepSolid,
    mesh: &RenderMesh,
    mass_props: &MassProperties,
    config: &FemConfig,
    hot_temp_c: f64,
    cold_temp_c: f64,
    ref_temp_c: f64,
    conductivity_w_mk: f64,
    alpha_per_k: f64,
    registry: Option<&crate::tnp::TnpRegistry>,
    ctx: &crate::job::JobContext,
) -> Result<crate::fem_physics::ThermoMechanicalResult, String> {
    let tm_cfg = ThermoMechanicalFemConfig::from_fem_config(
        config.clone(),
        hot_temp_c,
        cold_temp_c,
        ref_temp_c,
        conductivity_w_mk,
        alpha_per_k,
    );
    run_thermomechanical_analysis_internal_bound(
        solid, mesh, mass_props, &tm_cfg, registry, None, None, ctx,
    )
}

#[allow(clippy::too_many_arguments)]
fn run_thermomechanical_analysis_internal_bound(
    solid: &BrepSolid,
    mesh: &RenderMesh,
    mass_props: &MassProperties,
    tm_cfg: &ThermoMechanicalFemConfig,
    registry: Option<&crate::tnp::TnpRegistry>,
    binding: Option<&FemModelBindingContext>,
    explicit_provenance: Option<&hainbuch_kernel::TessellationProvenance>,
    ctx: &crate::job::JobContext,
) -> Result<crate::fem_physics::ThermoMechanicalResult, String> {
    ctx.check().map_err(|e| e.to_string())?;
    let physics_cfg_sha =
        compute_thermomechanical_physics_config_fingerprint_v3(tm_cfg, mesh, mass_props, registry)?;
    let presolve = capture_presolve_multiphysics_proof(
        solid,
        mesh,
        mass_props,
        tm_cfg.base.material,
        registry,
        physics_cfg_sha,
        binding,
        explicit_provenance,
    )?;
    let resolved_cfg = resolve_fem_boundaries(&tm_cfg.base, mesh, registry)?;
    let config = &resolved_cfg;
    let hot_temp_c = tm_cfg.hot_temp_c;
    let cold_temp_c = tm_cfg.cold_temp_c;
    let ref_temp_c = tm_cfg.ref_temp_c;
    let conductivity_w_mk = tm_cfg.conductivity_w_mk;
    let alpha_per_k = tm_cfg.alpha_per_k;
    let internal_heat_w_m3 = tm_cfg.internal_heat_w_m3;
    if !hot_temp_c.is_finite() || !cold_temp_c.is_finite() || !ref_temp_c.is_finite() {
        return Err("Thermo-mechanical temperatures must be finite".into());
    }
    if !conductivity_w_mk.is_finite() || conductivity_w_mk <= 0.0 {
        return Err("Thermal conductivity must be finite and strictly positive".into());
    }
    if !alpha_per_k.is_finite() || alpha_per_k < 0.0 {
        return Err("Thermal expansion coefficient alpha_per_k must be finite and >= 0".into());
    }
    if !internal_heat_w_m3.is_finite() {
        return Err("Thermo-mechanical internal heat generation must be finite".into());
    }
    if !config.force_n.iter().all(|v| v.is_finite()) {
        return Err("Thermo-mechanical force_n components must be finite".into());
    }
    if config.fixed_face_ids.is_empty()
        && config.load_face_ids.is_empty()
        && config.fixed_side == config.load_side
    {
        return Err(
            "Thermo-mechanical cold/fixed boundary and hot boundary must be distinct".into(),
        );
    }

    let (nodes, tets, clmax) =
        build_conformal_tet4_for_multiphysics_ctx(solid, mass_props, config.grid_resolution, ctx)?;
    ctx.check_mesh_budget(
        nodes.len() * 3,
        estimate_actual_fem_solver_bytes(nodes.len() * 3, tets.len(), 4),
    )
    .map_err(|e| e.to_string())?;
    ctx.set_progress(0.5);
    let cold_fixed_nodes = select_multiphysics_bc_nodes(
        &nodes,
        mesh,
        &config.fixed_face_ids,
        config.fixed_side,
        clmax,
    );
    let mut hot_load_nodes =
        select_multiphysics_bc_nodes(&nodes, mesh, &config.load_face_ids, config.load_side, clmax);
    if cold_fixed_nodes.is_empty() || hot_load_nodes.is_empty() {
        return Err("Thermo-mechanical boundary sides/faces have no mesh nodes".into());
    }
    let cold_set: HashSet<usize> = cold_fixed_nodes.iter().copied().collect();
    hot_load_nodes.retain(|nid| !cold_set.contains(nid));
    if hot_load_nodes.is_empty() {
        return Err(
            "Thermo-mechanical hot boundary completely overlaps cold/fixed boundary".into(),
        );
    }

    let force_mag = config.force_n[0]
        .hypot(config.force_n[1])
        .hypot(config.force_n[2]);
    if !force_mag.is_finite() || force_mag > 1e12 {
        return Err("Thermo-mechanical force_n magnitude must be finite and <= 1e12 N".into());
    }
    let nodal_forces_n: Vec<(usize, [f64; 3])> = if force_mag > 1e-12 {
        let inv_n = 1.0 / (hot_load_nodes.len() as f64);
        hot_load_nodes
            .iter()
            .map(|&nid| {
                (
                    nid,
                    [
                        config.force_n[0] * inv_n,
                        config.force_n[1] * inv_n,
                        config.force_n[2] * inv_n,
                    ],
                )
            })
            .collect()
    } else {
        Vec::new()
    };

    let dirichlet_bcs = vec![
        crate::fem_physics::ThermalDirichletBc {
            node_indices: cold_fixed_nodes.clone(),
            temperature_c: cold_temp_c,
        },
        crate::fem_physics::ThermalDirichletBc {
            node_indices: hot_load_nodes,
            temperature_c: hot_temp_c,
        },
    ];
    let e_mpa = config.material.youngs_modulus_mpa();
    let nu = config.material.poissons_ratio();
    let sy_mpa = config.material.yield_strength_mpa();
    let volume_mesh_sha256 =
        compute_volume_mesh_fingerprint_v3("Tet4-ThermoMechanical", &nodes, &tets)?;
    let thermal_bc_sha = compute_thermal_discrete_bc_fingerprint_v3(
        &dirichlet_bcs,
        &[],
        &[],
        conductivity_w_mk,
        internal_heat_w_m3,
    )?;
    let discrete_bc_sha256 = compute_thermomechanical_discrete_bc_fingerprint_v3(
        &thermal_bc_sha,
        nodes.len() * 3,
        &cold_fixed_nodes,
        &[],
        &nodal_forces_n,
        ref_temp_c,
        alpha_per_k,
        e_mpa,
        nu,
        sy_mpa,
    )?;

    let mut res = crate::fem_physics::solve_coupled_thermomechanical(
        &crate::fem_physics::ThermoMechanicalInput {
            thermal: crate::fem_physics::ThermalAnalysisInput {
                nodes_mm: nodes,
                tets,
                conductivity_w_mk,
                internal_heat_w_m3,
                dirichlet_bcs,
                convection_bcs: vec![],
                heat_flux_bcs: vec![],
            },
            ref_temp_c,
            alpha_per_k,
            youngs_modulus_mpa: e_mpa,
            poissons_ratio: nu,
            yield_strength_mpa: sy_mpa,
            fixed_nodes: cold_fixed_nodes,
            fixed_dofs: vec![],
            nodal_forces_n,
        },
    )?;
    let payload_sha = compute_thermomechanical_result_payload_sha256(&res)?;
    let cert = seal_multiphysics_certificate(
        MultiPhysicsSolverKind::ThermoMechanical,
        format!("Conformal Tet4 ThermoMechanical (Gmsh, clmax={clmax:.1} mm)"),
        presolve,
        Some(DiscreteSolveProof {
            volume_mesh_sha256,
            discrete_bc_sha256,
            tet10_jacobian_cert: None,
        }),
        payload_sha,
    )?;
    res.integrity = Some(cert);
    Ok(res)
}

/// Runs live 3D nonlinear elastoplastic FEM (`J2 von Mises` radial-return plasticity with bilinear
/// isotropic hardening and incremental Newton-Raphson + Sparse $LDL^T$ tangent solves) on a B-Rep
/// solid using Gmsh conformal `Tet4` meshing (unbound exploratory call: `model_hash = None`).
pub fn run_elastoplastic_analysis(
    solid: &BrepSolid,
    mesh: &RenderMesh,
    mass_props: &MassProperties,
    config: &FemConfig,
    tangent_modulus_mpa: f64,
    num_load_steps: usize,
) -> Result<crate::fem_physics::ElastoplasticResult, String> {
    run_elastoplastic_analysis_with_context(
        solid,
        mesh,
        mass_props,
        config,
        tangent_modulus_mpa,
        num_load_steps,
        None,
        &crate::job::JobContext::new(),
    )
}

/// Authoritative snapshot-bound 3D J2 elastoplastic FEM entry point sealing a Schema v3
/// [`MultiPhysicsIntegrityCertificate`] bound to `snapshot` and `config`.
pub fn run_elastoplastic_analysis_on_snapshot(
    snapshot: &FemSolveSnapshot,
    config: &ElastoplasticFemConfig,
    ctx: &crate::job::JobContext,
) -> Result<crate::fem_physics::ElastoplasticResult, String> {
    if config.base.material != snapshot.material {
        return Err(format!(
            "Werkstoff-Mismatch vor Elastoplastic-FEM-Solve: ElastoplasticFemConfig.base.material={:?} stimmt nicht mit Snapshot.material={:?} ueberein.",
            config.base.material, snapshot.material
        ));
    }
    if let Some(ref prov) = snapshot.tessellation_provenance {
        prov.verify_against(&snapshot.solid, &snapshot.mesh)?;
    }
    run_elastoplastic_analysis_internal_bound(
        &snapshot.solid,
        &snapshot.mesh,
        &snapshot.mass_props,
        config,
        Some(&snapshot.tnp_registry),
        Some(&snapshot.binding),
        snapshot.tessellation_provenance.as_deref(),
        ctx,
    )
}

/// Authoritative document-bound 3D J2 elastoplastic FEM entry point capturing an immutable
/// [`FemSolveSnapshot`] directly from `(doc, rebuild)` BEFORE meshing or solving.
pub fn run_elastoplastic_analysis_for_document(
    doc: &crate::document::PartDocument,
    rebuild: &crate::eval::RebuildOutput,
    config: &ElastoplasticFemConfig,
    ctx: &crate::job::JobContext,
) -> Result<crate::fem_physics::ElastoplasticResult, String> {
    if config.base.material != doc.material {
        return Err(format!(
            "Werkstoff-Mismatch vor Elastoplastic-FEM-Solve: ElastoplasticFemConfig.base.material={:?} stimmt nicht mit PartDocument.material={:?} ueberein.",
            config.base.material, doc.material
        ));
    }
    let snapshot = FemSolveSnapshot::capture(doc, rebuild)?;
    run_elastoplastic_analysis_on_snapshot(&snapshot, config, ctx)
}

#[allow(clippy::too_many_arguments)]
pub fn run_elastoplastic_analysis_with_context(
    solid: &BrepSolid,
    mesh: &RenderMesh,
    mass_props: &MassProperties,
    config: &FemConfig,
    tangent_modulus_mpa: f64,
    num_load_steps: usize,
    registry: Option<&crate::tnp::TnpRegistry>,
    ctx: &crate::job::JobContext,
) -> Result<crate::fem_physics::ElastoplasticResult, String> {
    let ep_cfg = ElastoplasticFemConfig::from_fem_config(
        config.clone(),
        tangent_modulus_mpa,
        num_load_steps.clamp(1, 20),
    );
    run_elastoplastic_analysis_internal_bound(
        solid, mesh, mass_props, &ep_cfg, registry, None, None, ctx,
    )
}

#[allow(clippy::too_many_arguments)]
fn run_elastoplastic_analysis_internal_bound(
    solid: &BrepSolid,
    mesh: &RenderMesh,
    mass_props: &MassProperties,
    ep_cfg: &ElastoplasticFemConfig,
    registry: Option<&crate::tnp::TnpRegistry>,
    binding: Option<&FemModelBindingContext>,
    explicit_provenance: Option<&hainbuch_kernel::TessellationProvenance>,
    ctx: &crate::job::JobContext,
) -> Result<crate::fem_physics::ElastoplasticResult, String> {
    ctx.check().map_err(|e| e.to_string())?;
    let physics_cfg_sha =
        compute_elastoplastic_physics_config_fingerprint_v3(ep_cfg, mesh, mass_props, registry)?;
    let presolve = capture_presolve_multiphysics_proof(
        solid,
        mesh,
        mass_props,
        ep_cfg.base.material,
        registry,
        physics_cfg_sha,
        binding,
        explicit_provenance,
    )?;
    let resolved_cfg = resolve_fem_boundaries(&ep_cfg.base, mesh, registry)?;
    let config = &resolved_cfg;
    if !config.force_n.iter().all(|v| v.is_finite()) {
        return Err("Elastoplastic force_n components must all be finite".into());
    }
    let force_mag = config.force_n[0]
        .hypot(config.force_n[1])
        .hypot(config.force_n[2]);
    if !force_mag.is_finite() || force_mag < 1e-12 || force_mag > 1e12 {
        return Err(
            "Elastoplastic force_n magnitude must be finite, non-zero, and <= 1e12 N".into(),
        );
    }
    let e_mpa = config.material.youngs_modulus_mpa();
    let nu = config.material.poissons_ratio();
    let sy0 = ep_cfg.effective_yield_stress_mpa();
    let tangent_modulus_mpa = ep_cfg.tangent_modulus_mpa;
    if !sy0.is_finite() || sy0 <= 0.0 {
        return Err("yield_stress_mpa must be finite and > 0".into());
    }
    if !tangent_modulus_mpa.is_finite()
        || tangent_modulus_mpa < 0.0
        || tangent_modulus_mpa >= 0.99 * e_mpa
    {
        return Err("tangent_modulus_mpa must be finite and in [0, 0.99 * E)".into());
    }
    let schedule = ep_cfg.effective_load_schedule();

    let (nodes, tets, clmax) =
        build_conformal_tet4_for_multiphysics_ctx(solid, mass_props, config.grid_resolution, ctx)?;
    ctx.check_mesh_budget(
        nodes.len() * 3,
        estimate_actual_fem_solver_bytes(nodes.len() * 3, tets.len(), 4),
    )
    .map_err(|e| e.to_string())?;
    ctx.set_progress(0.5);
    let fixed_nodes = select_multiphysics_bc_nodes(
        &nodes,
        mesh,
        &config.fixed_face_ids,
        config.fixed_side,
        clmax,
    );
    let mut load_nodes =
        select_multiphysics_bc_nodes(&nodes, mesh, &config.load_face_ids, config.load_side, clmax);
    if fixed_nodes.is_empty() {
        return Err("Elastoplastic fixed boundary side/face has no mesh nodes".into());
    }
    let fixed_set: HashSet<usize> = fixed_nodes.iter().copied().collect();
    load_nodes.retain(|nid| !fixed_set.contains(nid));
    if load_nodes.is_empty() {
        return Err(
            "Elastoplastic load boundary has no free nodes after excluding fixed support nodes"
                .into(),
        );
    }
    let inv_n = 1.0 / (load_nodes.len() as f64);
    let nodal_forces_n: Vec<(usize, [f64; 3])> = load_nodes
        .into_iter()
        .map(|nid| {
            (
                nid,
                [
                    config.force_n[0] * inv_n,
                    config.force_n[1] * inv_n,
                    config.force_n[2] * inv_n,
                ],
            )
        })
        .collect();
    let volume_mesh_sha256 =
        compute_volume_mesh_fingerprint_v3("Tet4-Elastoplastic", &nodes, &tets)?;
    let discrete_bc_sha256 = compute_elastoplastic_discrete_bc_fingerprint_v3(
        nodes.len() * 3,
        &fixed_nodes,
        &[],
        &nodal_forces_n,
        e_mpa,
        nu,
        sy0,
        tangent_modulus_mpa,
        &schedule,
        ep_cfg.convergence_rel_tol,
    )?;

    let mut res = crate::fem_physics::solve_elastoplastic_fem_with_schedule(
        &crate::fem_physics::ElastoplasticInput {
            nodes_mm: nodes,
            tets,
            youngs_modulus_mpa: e_mpa,
            poissons_ratio: nu,
            yield_strength_mpa: sy0,
            tangent_modulus_mpa,
            fixed_nodes,
            fixed_dofs: vec![],
            nodal_forces_n,
            num_load_steps: ep_cfg.num_load_steps.clamp(1, 20),
        },
        &schedule,
        ep_cfg.convergence_rel_tol,
    )?;
    let payload_sha = compute_elastoplastic_result_payload_sha256(&res)?;
    let cert = seal_multiphysics_certificate(
        MultiPhysicsSolverKind::Elastoplastic,
        format!("Conformal Tet4 Elastoplastic J2 (Gmsh, clmax={clmax:.1} mm)"),
        presolve,
        Some(DiscreteSolveProof {
            volume_mesh_sha256,
            discrete_bc_sha256,
            tet10_jacobian_cert: None,
        }),
        payload_sha,
    )?;
    res.integrity = Some(Box::new(cert));
    Ok(res)
}

/// Single external load step for snapshot-bound incremental N-body contact FEM
/// ([`run_incremental_nbody_contact_on_snapshot`]).
///
/// Applies resultant force `force_n` (`[Fx, Fy, Fz]` in N) distributed across the loaded body's
/// selected boundary nodes plus optional axial `bolt_pretension_n` (N, `>= 0`).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SnapshotContactLoadStep {
    pub label: String,
    pub force_n: [f64; 3],
    #[serde(default)]
    pub bolt_pretension_n: f64,
}

type SnapshotNBodyContactSetup = (
    Vec<crate::fem_physics::ContactBodyMesh>,
    Vec<usize>,
    Vec<usize>,
    f64,
);

fn build_nbody_contact_meshes_and_bcs_from_snapshot(
    snapshot: &MultiBodyContactSnapshot,
    config: &MultiBodyContactFemConfig,
    ctx: &crate::job::JobContext,
) -> Result<SnapshotNBodyContactSetup, String> {
    let mut bodies = Vec::with_capacity(snapshot.body_count());
    let mut fixed_nodes = Vec::new();
    let mut load_nodes = Vec::new();
    let mut max_clmax = 0.0_f64;

    for (idx, entry) in snapshot.bodies.iter().enumerate() {
        if let Some(ref prov) = entry.tessellation_provenance {
            prov.verify_against(&entry.solid, &entry.mesh)?;
        }
        let (mut nodes, tets, clmax) = build_conformal_tet4_for_multiphysics_ctx(
            &entry.solid,
            &entry.mass_props,
            config.base.grid_resolution,
            ctx,
        )?;
        max_clmax = max_clmax.max(clmax);
        let apply_tf = !is_identity_transform_4x4(&entry.summary.world_transform_4x4);
        if idx == config.fixed_body_index && !config.base.fixed_face_ids.is_empty() {
            fixed_nodes = select_multiphysics_bc_nodes(
                &nodes,
                &entry.mesh,
                &config.base.fixed_face_ids,
                config.base.fixed_side,
                clmax,
            );
        }
        if idx == config.loaded_body_index && !config.base.load_face_ids.is_empty() {
            load_nodes = select_multiphysics_bc_nodes(
                &nodes,
                &entry.mesh,
                &config.base.load_face_ids,
                config.base.load_side,
                clmax,
            );
        }
        if apply_tf {
            for p in &mut nodes {
                *p = apply_transform_4x4_to_point(*p, &entry.summary.world_transform_4x4);
            }
        }
        if idx == config.fixed_body_index && config.base.fixed_face_ids.is_empty() {
            fixed_nodes = select_multiphysics_bc_nodes(
                &nodes,
                &entry.mesh,
                &[],
                config.base.fixed_side,
                clmax,
            );
        }
        if idx == config.loaded_body_index && config.base.load_face_ids.is_empty() {
            load_nodes = select_multiphysics_bc_nodes(
                &nodes,
                &entry.mesh,
                &[],
                config.base.load_side,
                clmax,
            );
        }
        let mat = entry.summary.material;
        bodies.push(crate::fem_physics::ContactBodyMesh {
            name: entry.summary.name.clone(),
            nodes_mm: nodes,
            tets,
            youngs_modulus_mpa: mat.youngs_modulus_mpa(),
            poissons_ratio: mat.poissons_ratio(),
            yield_strength_mpa: mat.yield_strength_mpa(),
        });
    }
    if config.fixed_body_index == config.loaded_body_index {
        let fixed_set: HashSet<usize> = fixed_nodes.iter().copied().collect();
        load_nodes.retain(|nid| !fixed_set.contains(nid));
    }
    if fixed_nodes.is_empty() || load_nodes.is_empty() {
        return Err("N-body contact fixed or load boundary has no mesh nodes".into());
    }
    Ok((bodies, fixed_nodes, load_nodes, max_clmax))
}

/// Authoritative snapshot-bound **monotonic single-shot** 2-body contact FEM entry point binding
/// BOTH participating CAD `BrepSolid`s, their `f64` world poses/transforms, per-body
/// `MeshProvenanceTrust`, materials, contact interface parameters (`friction_mu`,
/// `bolt_pretension_n`, `contact_tolerance_mm`, `penalty_scale`), discrete multi-body volume
/// meshes & contact BCs, and solved outputs.
///
/// **History-Model Contract:** Always executes a single-shot regularized monotonic solve
/// (`contact_history_model == "monotonic_single_shot_regularized"`,
/// `path_history_supported == false`). It does NOT represent path-dependent unloading hysteresis,
/// gap-open/recontact, or reverse shear; use [`run_incremental_nbody_contact_on_snapshot`] or
/// [`crate::fem_physics::solve_multibody_contact_fem_incremental`] with an explicit load-step
/// sequence when contact path history is required.
pub fn run_multibody_contact_on_snapshot(
    snapshot: &MultiBodyContactSnapshot,
    config: &MultiBodyContactFemConfig,
    ctx: &crate::job::JobContext,
) -> Result<crate::fem_physics::MultiBodyContactResult, String> {
    ctx.check().map_err(|e| e.to_string())?;
    if snapshot.body_count() != 2 {
        return Err(format!(
            "run_multibody_contact_on_snapshot erfordert exakt 2 Koerper (Snapshot hat {}).",
            snapshot.body_count()
        ));
    }
    let physics_cfg_sha = compute_contact_physics_config_fingerprint_v3(config, snapshot)?;
    let entry_a = &snapshot.bodies[0];
    let entry_b = &snapshot.bodies[1];
    if let Some(ref prov) = entry_a.tessellation_provenance {
        prov.verify_against(&entry_a.solid, &entry_a.mesh)?;
    }
    if let Some(ref prov) = entry_b.tessellation_provenance {
        prov.verify_against(&entry_b.solid, &entry_b.mesh)?;
    }
    let force_mag = config.base.force_n[0]
        .hypot(config.base.force_n[1])
        .hypot(config.base.force_n[2]);
    if !force_mag.is_finite() || force_mag > 1e12 {
        return Err("Multi-body contact force_n magnitude must be finite and <= 1e12 N".into());
    }

    let (mut nodes_a, tets_a, clmax_a) = build_conformal_tet4_for_multiphysics_ctx(
        &entry_a.solid,
        &entry_a.mass_props,
        config.base.grid_resolution,
        ctx,
    )?;
    let (mut nodes_b, tets_b, clmax_b) = build_conformal_tet4_for_multiphysics_ctx(
        &entry_b.solid,
        &entry_b.mass_props,
        config.base.grid_resolution,
        ctx,
    )?;
    // Select explicit face-ID BCs in local solid coordinates before transforming into world pose,
    // or select bounding-side BCs directly in world pose so rotated/translated bodies match world sides.
    let fixed_nodes_a = if !config.base.fixed_face_ids.is_empty() {
        let sel = select_multiphysics_bc_nodes(
            &nodes_a,
            &entry_a.mesh,
            &config.base.fixed_face_ids,
            config.base.fixed_side,
            clmax_a,
        );
        if !is_identity_transform_4x4(&entry_a.summary.world_transform_4x4) {
            for p in &mut nodes_a {
                *p = apply_transform_4x4_to_point(*p, &entry_a.summary.world_transform_4x4);
            }
        }
        sel
    } else {
        if !is_identity_transform_4x4(&entry_a.summary.world_transform_4x4) {
            for p in &mut nodes_a {
                *p = apply_transform_4x4_to_point(*p, &entry_a.summary.world_transform_4x4);
            }
        }
        select_multiphysics_bc_nodes(
            &nodes_a,
            &entry_a.mesh,
            &[],
            config.base.fixed_side,
            clmax_a,
        )
    };
    let load_nodes_b = if !config.base.load_face_ids.is_empty() {
        let sel = select_multiphysics_bc_nodes(
            &nodes_b,
            &entry_b.mesh,
            &config.base.load_face_ids,
            config.base.load_side,
            clmax_b,
        );
        if !is_identity_transform_4x4(&entry_b.summary.world_transform_4x4) {
            for p in &mut nodes_b {
                *p = apply_transform_4x4_to_point(*p, &entry_b.summary.world_transform_4x4);
            }
        }
        sel
    } else {
        if !is_identity_transform_4x4(&entry_b.summary.world_transform_4x4) {
            for p in &mut nodes_b {
                *p = apply_transform_4x4_to_point(*p, &entry_b.summary.world_transform_4x4);
            }
        }
        select_multiphysics_bc_nodes(&nodes_b, &entry_b.mesh, &[], config.base.load_side, clmax_b)
    };
    if fixed_nodes_a.is_empty() || load_nodes_b.is_empty() {
        return Err("Multi-body contact fixed or load boundary has no mesh nodes".into());
    }
    let inv_n = 1.0 / (load_nodes_b.len() as f64);
    let nodal_forces_b_n: Vec<(usize, [f64; 3])> = load_nodes_b
        .into_iter()
        .map(|nid| {
            (
                nid,
                [
                    config.base.force_n[0] * inv_n,
                    config.base.force_n[1] * inv_n,
                    config.base.force_n[2] * inv_n,
                ],
            )
        })
        .collect();
    let body_a = crate::fem_physics::ContactBodyMesh {
        name: entry_a.summary.name.clone(),
        nodes_mm: nodes_a,
        tets: tets_a,
        youngs_modulus_mpa: entry_a.summary.material.youngs_modulus_mpa(),
        poissons_ratio: entry_a.summary.material.poissons_ratio(),
        yield_strength_mpa: entry_a.summary.material.yield_strength_mpa(),
    };
    let body_b = crate::fem_physics::ContactBodyMesh {
        name: entry_b.summary.name.clone(),
        nodes_mm: nodes_b,
        tets: tets_b,
        youngs_modulus_mpa: entry_b.summary.material.youngs_modulus_mpa(),
        poissons_ratio: entry_b.summary.material.poissons_ratio(),
        yield_strength_mpa: entry_b.summary.material.yield_strength_mpa(),
    };
    let volume_mesh_sha256 = compute_multibody_volume_mesh_fingerprint_v3(
        "Tet4-Contact2",
        &[body_a.clone(), body_b.clone()],
    )?;
    let discrete_bc_sha256 = compute_multibody_contact_discrete_bc_fingerprint_v3(
        config.contact_mode,
        config.contact_normal_a_to_b,
        config.contact_tolerance_mm,
        config.contact_area_mm2,
        config.bolt_pretension_n,
        &config.interface_pretensions,
        config.penalty_scale,
        0,
        1,
        &fixed_nodes_a,
        &nodal_forces_b_n,
    )?;

    let mut res = crate::fem_physics::solve_multibody_contact_fem_with_penalty_scale(
        &crate::fem_physics::MultiBodyContactInput {
            body_a,
            body_b,
            contact_mode: config.contact_mode,
            contact_normal_a_to_b: config.contact_normal_a_to_b,
            contact_tolerance_mm: config.contact_tolerance_mm,
            contact_area_mm2: config.contact_area_mm2,
            bolt_pretension_n: config.bolt_pretension_n,
            fixed_nodes_a,
            fixed_dofs_a: vec![],
            fixed_dofs_b: vec![],
            nodal_forces_b_n,
        },
        config.penalty_scale,
    )?;
    let presolve = if let Some(ab) = snapshot.anchor_binding() {
        PreSolveMultiPhysicsProof {
            model_hash: Some(ab.model_hash().to_string()),
            brep_solid_sha256: ab.brep_solid_sha256().to_string(),
            geometry_mesh_sha256: ab.geometry_sha256().to_string(),
            material_fingerprint_sha256: ab.material_sha256().to_string(),
            tnp_registry_sha256: ab.tnp_registry_sha256().to_string(),
            physics_config_sha256: physics_cfg_sha,
            provenance_trust: Some(snapshot.aggregate_provenance_trust()),
        }
    } else {
        PreSolveMultiPhysicsProof {
            model_hash: Some(snapshot.composite_model_hash().to_string()),
            brep_solid_sha256: snapshot.composite_brep_sha256().to_string(),
            geometry_mesh_sha256: snapshot.composite_geometry_sha256().to_string(),
            material_fingerprint_sha256: snapshot.composite_material_sha256().to_string(),
            tnp_registry_sha256: snapshot.composite_tnp_sha256().to_string(),
            physics_config_sha256: physics_cfg_sha,
            provenance_trust: Some(snapshot.aggregate_provenance_trust()),
        }
    };
    let payload_sha = compute_multibody_contact_result_payload_sha256(&res)?;
    let cert = seal_multiphysics_certificate(
        MultiPhysicsSolverKind::MultibodyContact,
        format!("Conformal Tet4 2-Body Contact (Gmsh, clmax={clmax_a:.1}/{clmax_b:.1} mm)"),
        presolve,
        Some(DiscreteSolveProof {
            volume_mesh_sha256,
            discrete_bc_sha256,
            tet10_jacobian_cert: None,
        }),
        payload_sha,
    )?;
    res.integrity = Some(Box::new(cert));
    Ok(res)
}

/// Authoritative snapshot-bound **monotonic single-shot** N-body assembly contact FEM entry point
/// binding ALL `N >= 2` participating CAD `BrepSolid`s, world poses/transforms, per-body
/// `MeshProvenanceTrust`, materials, contact mode/friction/preload, discrete volume meshes & BCs,
/// and solved outputs.
///
/// **History-Model Contract:** Always executes a single-shot regularized monotonic solve
/// (`contact_history_model == "monotonic_single_shot_regularized"`,
/// `path_history_supported == false`). Neither Desktop UI nor MCP JSON should interpret this
/// single-shot solve as path-dependent contact history; for unloading hysteresis, open-gap
/// recontact, or reverse shear, supply an explicit sequence of [`SnapshotContactLoadStep`] steps
/// to [`run_incremental_nbody_contact_on_snapshot`].
pub fn run_nbody_contact_on_snapshot(
    snapshot: &MultiBodyContactSnapshot,
    config: &MultiBodyContactFemConfig,
    ctx: &crate::job::JobContext,
) -> Result<crate::fem_physics::NBodyContactResult, String> {
    ctx.check().map_err(|e| e.to_string())?;
    let physics_cfg_sha = compute_contact_physics_config_fingerprint_v3(config, snapshot)?;
    let force_mag = config.base.force_n[0]
        .hypot(config.base.force_n[1])
        .hypot(config.base.force_n[2]);
    if !force_mag.is_finite() || force_mag > 1e12 {
        return Err("N-body contact force_n magnitude must be finite and <= 1e12 N".into());
    }

    let (bodies, fixed_nodes, load_nodes, max_clmax) =
        build_nbody_contact_meshes_and_bcs_from_snapshot(snapshot, config, ctx)?;
    let inv_n = 1.0 / (load_nodes.len() as f64);
    let nodal_forces_n: Vec<(usize, [f64; 3])> = load_nodes
        .into_iter()
        .map(|nid| {
            (
                nid,
                [
                    config.base.force_n[0] * inv_n,
                    config.base.force_n[1] * inv_n,
                    config.base.force_n[2] * inv_n,
                ],
            )
        })
        .collect();
    let volume_mesh_sha256 =
        compute_multibody_volume_mesh_fingerprint_v3("Tet4-ContactN", &bodies)?;
    let discrete_bc_sha256 = compute_multibody_contact_discrete_bc_fingerprint_v3(
        config.contact_mode,
        config.contact_normal_a_to_b,
        config.contact_tolerance_mm,
        config.contact_area_mm2,
        config.bolt_pretension_n,
        &config.interface_pretensions,
        config.penalty_scale,
        config.fixed_body_index,
        config.loaded_body_index,
        &fixed_nodes,
        &nodal_forces_n,
    )?;
    let explicit_pret = if config.interface_pretensions.is_empty() {
        None
    } else {
        Some(config.interface_pretensions.as_slice())
    };
    let mut res = crate::fem_physics::solve_nbody_contact_fem_with_options(
        &crate::fem_physics::NBodyContactInput {
            bodies,
            contact_mode: config.contact_mode,
            contact_tolerance_mm: config.contact_tolerance_mm,
            fixed_body_index: config.fixed_body_index,
            fixed_nodes,
            fixed_dofs: vec![],
            loaded_body_index: config.loaded_body_index,
            nodal_forces_n,
            bolt_pretension_n: config.bolt_pretension_n,
        },
        explicit_pret,
        config.penalty_scale,
    )?;
    let presolve = if let Some(ab) = snapshot.anchor_binding() {
        PreSolveMultiPhysicsProof {
            model_hash: Some(ab.model_hash().to_string()),
            brep_solid_sha256: ab.brep_solid_sha256().to_string(),
            geometry_mesh_sha256: ab.geometry_sha256().to_string(),
            material_fingerprint_sha256: ab.material_sha256().to_string(),
            tnp_registry_sha256: ab.tnp_registry_sha256().to_string(),
            physics_config_sha256: physics_cfg_sha,
            provenance_trust: Some(snapshot.aggregate_provenance_trust()),
        }
    } else {
        PreSolveMultiPhysicsProof {
            model_hash: Some(snapshot.composite_model_hash().to_string()),
            brep_solid_sha256: snapshot.composite_brep_sha256().to_string(),
            geometry_mesh_sha256: snapshot.composite_geometry_sha256().to_string(),
            material_fingerprint_sha256: snapshot.composite_material_sha256().to_string(),
            tnp_registry_sha256: snapshot.composite_tnp_sha256().to_string(),
            physics_config_sha256: physics_cfg_sha,
            provenance_trust: Some(snapshot.aggregate_provenance_trust()),
        }
    };
    let payload_sha = compute_nbody_contact_result_payload_sha256(&res)?;
    let cert = seal_multiphysics_certificate(
        MultiPhysicsSolverKind::MultibodyContact,
        format!(
            "Conformal Tet4 N-Body Contact ({} bodies, Gmsh, clmax<={max_clmax:.1} mm)",
            snapshot.body_count()
        ),
        presolve,
        Some(DiscreteSolveProof {
            volume_mesh_sha256,
            discrete_bc_sha256,
            tet10_jacobian_cert: None,
        }),
        payload_sha,
    )?;
    res.integrity = Some(Box::new(cert));
    Ok(res)
}

/// Snapshot-bound **path-dependent incremental** N-body assembly contact FEM entry point using
/// exact Coulomb return-mapping with cleanly separated `tangential_stick_origin_mm` (`u_ref`) and
/// true frictional plastic slip `plastic_slip_vec_mm` (`u_p_fric`).
///
/// Requires an explicit multi-step load sequence (`load_steps`) because contact path history
/// (loading, unloading hysteresis, gap-open/recontact, reverse shear) cannot be inferred from a
/// single static force vector. Every returned step result carries
/// `contact_history_model == "incremental_coulomb_return_mapping"`,
/// `path_history_supported == true`, and explicit SPD-tangent / small-sliding caveats.
///
/// Note: If an intermediate load step lifts off into an open gap, ensure the loaded body has
/// kinematic support (e.g., via an elastic guide/flexure in the assembly geometry) so it remains
/// statically nonsingular in open contact; floating unconstrained rigid bodies fail Pillar 2
/// static equilibrium (`equilibrium_error_rel > 1e-2`).
pub fn run_incremental_nbody_contact_on_snapshot(
    snapshot: &MultiBodyContactSnapshot,
    config: &MultiBodyContactFemConfig,
    load_steps: &[SnapshotContactLoadStep],
    ctx: &crate::job::JobContext,
) -> Result<crate::fem_physics::IncrementalNBodyContactResult, String> {
    ctx.check().map_err(|e| e.to_string())?;
    if load_steps.is_empty() {
        return Err(
            "run_incremental_nbody_contact_on_snapshot requires at least one SnapshotContactLoadStep"
                .into(),
        );
    }
    let _physics_cfg_sha = compute_contact_physics_config_fingerprint_v3(config, snapshot)?;
    for (si, step) in load_steps.iter().enumerate() {
        if !step.force_n.iter().all(|v| v.is_finite()) {
            return Err(format!(
                "Incremental contact step {si} ('{}') has non-finite force_n",
                step.label
            ));
        }
        let mag = step.force_n[0]
            .hypot(step.force_n[1])
            .hypot(step.force_n[2]);
        if !mag.is_finite() || mag > 1e12 {
            return Err(format!(
                "Incremental contact step {si} ('{}') force_n magnitude must be <= 1e12 N",
                step.label
            ));
        }
        if !step.bolt_pretension_n.is_finite() || step.bolt_pretension_n < 0.0 {
            return Err(format!(
                "Incremental contact step {si} ('{}') has invalid bolt_pretension_n={}",
                step.label, step.bolt_pretension_n
            ));
        }
    }
    let (bodies, fixed_nodes, load_nodes, _max_clmax) =
        build_nbody_contact_meshes_and_bcs_from_snapshot(snapshot, config, ctx)?;
    let inv_n = 1.0 / (load_nodes.len() as f64);
    let steps: Vec<crate::fem_physics::ContactLoadStep> = load_steps
        .iter()
        .map(|s| crate::fem_physics::ContactLoadStep {
            label: s.label.clone(),
            nodal_forces_n: load_nodes
                .iter()
                .map(|&nid| {
                    (
                        nid,
                        [
                            s.force_n[0] * inv_n,
                            s.force_n[1] * inv_n,
                            s.force_n[2] * inv_n,
                        ],
                    )
                })
                .collect(),
            bolt_pretension_n: s.bolt_pretension_n,
        })
        .collect();
    crate::fem_physics::solve_nbody_contact_fem_incremental(
        &crate::fem_physics::NBodyContactInput {
            bodies,
            contact_mode: config.contact_mode,
            contact_tolerance_mm: config.contact_tolerance_mm,
            fixed_body_index: config.fixed_body_index,
            fixed_nodes,
            fixed_dofs: vec![],
            loaded_body_index: config.loaded_body_index,
            nodal_forces_n: vec![],
            bolt_pretension_n: config.bolt_pretension_n,
        },
        &steps,
        config.penalty_scale,
    )
}

/// Runs live 3D multi-body assembly contact FEM (`Bonded`, `FrictionlessCompressionOnly`, or
/// `FrictionalCompressionOnly` with optional bolt pretension clamping force) across two mating
/// B-Rep solids (`solid_a` clamped on `config.fixed_side`, `solid_b` loaded on `config.load_side`).
/// Unbound legacy entry point (`model_hash = None` — use [`run_multibody_contact_on_snapshot`]
/// for snapshot-bound release evidence).
#[allow(clippy::too_many_arguments)]
pub fn run_multibody_contact_analysis(
    solid_a: &BrepSolid,
    mesh_a: &RenderMesh,
    mass_props_a: &MassProperties,
    material_a: MaterialKind,
    solid_b: &BrepSolid,
    mesh_b: &RenderMesh,
    mass_props_b: &MassProperties,
    material_b: MaterialKind,
    config: &FemConfig,
    contact_mode: crate::fem_physics::ContactMode,
    contact_normal_a_to_b: [f64; 3],
    contact_tolerance_mm: f64,
    bolt_pretension_n: f64,
) -> Result<crate::fem_physics::MultiBodyContactResult, String> {
    verify_solid_matches_mesh_and_mass_props(solid_a, mesh_a, mass_props_a)?;
    verify_solid_matches_mesh_and_mass_props(solid_b, mesh_b, mass_props_b)?;
    if !config.force_n.iter().all(|v| v.is_finite()) {
        return Err("Multi-body contact force_n components must all be finite".into());
    }
    let force_mag = config.force_n[0]
        .hypot(config.force_n[1])
        .hypot(config.force_n[2]);
    if !force_mag.is_finite() || force_mag > 1e12 {
        return Err("Multi-body contact force_n magnitude must be finite and <= 1e12 N".into());
    }
    if !contact_tolerance_mm.is_finite() || contact_tolerance_mm <= 0.0 {
        return Err("contact_tolerance_mm must be finite and > 0".into());
    }
    if !bolt_pretension_n.is_finite() || bolt_pretension_n < 0.0 {
        return Err("bolt_pretension_n must be finite and >= 0".into());
    }
    let (nodes_a, tets_a, clmax_a) =
        build_conformal_tet4_for_multiphysics(solid_a, mass_props_a, config.grid_resolution)?;
    let (nodes_b, tets_b, clmax_b) =
        build_conformal_tet4_for_multiphysics(solid_b, mass_props_b, config.grid_resolution)?;
    let fixed_nodes_a = select_multiphysics_bc_nodes(
        &nodes_a,
        mesh_a,
        &config.fixed_face_ids,
        config.fixed_side,
        clmax_a,
    );
    let load_nodes_b = select_multiphysics_bc_nodes(
        &nodes_b,
        mesh_b,
        &config.load_face_ids,
        config.load_side,
        clmax_b,
    );
    if fixed_nodes_a.is_empty() || load_nodes_b.is_empty() {
        return Err("Multi-body contact fixed or load boundary has no mesh nodes".into());
    }
    let inv_n = 1.0 / (load_nodes_b.len() as f64);
    let nodal_forces_b_n: Vec<(usize, [f64; 3])> = load_nodes_b
        .into_iter()
        .map(|nid| {
            (
                nid,
                [
                    config.force_n[0] * inv_n,
                    config.force_n[1] * inv_n,
                    config.force_n[2] * inv_n,
                ],
            )
        })
        .collect();
    crate::fem_physics::solve_multibody_contact_fem(&crate::fem_physics::MultiBodyContactInput {
        body_a: crate::fem_physics::ContactBodyMesh {
            name: "BodyA".into(),
            nodes_mm: nodes_a,
            tets: tets_a,
            youngs_modulus_mpa: material_a.youngs_modulus_mpa(),
            poissons_ratio: material_a.poissons_ratio(),
            yield_strength_mpa: material_a.yield_strength_mpa(),
        },
        body_b: crate::fem_physics::ContactBodyMesh {
            name: "BodyB".into(),
            nodes_mm: nodes_b,
            tets: tets_b,
            youngs_modulus_mpa: material_b.youngs_modulus_mpa(),
            poissons_ratio: material_b.poissons_ratio(),
            yield_strength_mpa: material_b.yield_strength_mpa(),
        },
        contact_mode,
        contact_normal_a_to_b,
        contact_tolerance_mm,
        contact_area_mm2: 0.0,
        bolt_pretension_n,
        fixed_nodes_a,
        fixed_dofs_a: vec![],
        fixed_dofs_b: vec![],
        nodal_forces_b_n,
    })
}

/// Authoritative snapshot-bound 3D Total-Lagrangian large-deformation (`NLGEOM`) FEM entry point
/// sealing a Schema v3 [`MultiPhysicsIntegrityCertificate`] bound to `snapshot` and `config`.
pub fn run_nlgeom_analysis_on_snapshot(
    snapshot: &FemSolveSnapshot,
    config: &NlgeomFemConfig,
    ctx: &crate::job::JobContext,
) -> Result<crate::fem_physics::NlgeomResult, String> {
    if config.base.material != snapshot.material {
        return Err(format!(
            "Werkstoff-Mismatch vor NLGEOM-FEM-Solve: NlgeomFemConfig.base.material={:?} stimmt nicht mit Snapshot.material={:?} ueberein.",
            config.base.material, snapshot.material
        ));
    }
    if let Some(ref prov) = snapshot.tessellation_provenance {
        prov.verify_against(&snapshot.solid, &snapshot.mesh)?;
    }
    run_nlgeom_analysis_internal_bound(
        &snapshot.solid,
        &snapshot.mesh,
        &snapshot.mass_props,
        config,
        Some(&snapshot.tnp_registry),
        Some(&snapshot.binding),
        snapshot.tessellation_provenance.as_deref(),
        ctx,
    )
}

/// Authoritative document-bound 3D `NLGEOM` FEM entry point capturing an immutable
/// [`FemSolveSnapshot`] directly from `(doc, rebuild)` BEFORE meshing or solving.
pub fn run_nlgeom_analysis_for_document(
    doc: &crate::document::PartDocument,
    rebuild: &crate::eval::RebuildOutput,
    config: &NlgeomFemConfig,
    ctx: &crate::job::JobContext,
) -> Result<crate::fem_physics::NlgeomResult, String> {
    if config.base.material != doc.material {
        return Err(format!(
            "Werkstoff-Mismatch vor NLGEOM-FEM-Solve: NlgeomFemConfig.base.material={:?} stimmt nicht mit PartDocument.material={:?} ueberein.",
            config.base.material, doc.material
        ));
    }
    let snapshot = FemSolveSnapshot::capture(doc, rebuild)?;
    run_nlgeom_analysis_on_snapshot(&snapshot, config, ctx)
}

/// Runs live 3D large-deformation geometrically nonlinear (`NLGEOM`, Total-Lagrangian Green-Lagrange
/// finite strain + stress-stiffening tangent) FEM on a B-Rep solid using Gmsh conformal `Tet4` meshing
/// (unbound call: `model_hash = None` — use [`run_nlgeom_analysis_on_snapshot`] for release evidence).
pub fn run_nlgeom_analysis_with_context(
    solid: &BrepSolid,
    mesh: &RenderMesh,
    mass_props: &MassProperties,
    config: &FemConfig,
    num_load_steps: usize,
    registry: Option<&crate::tnp::TnpRegistry>,
    ctx: &crate::job::JobContext,
) -> Result<crate::fem_physics::NlgeomResult, String> {
    let nl_cfg = NlgeomFemConfig::from_fem_config(config.clone(), num_load_steps.clamp(1, 24));
    run_nlgeom_analysis_internal_bound(solid, mesh, mass_props, &nl_cfg, registry, None, None, ctx)
}

#[allow(clippy::too_many_arguments)]
fn run_nlgeom_analysis_internal_bound(
    solid: &BrepSolid,
    mesh: &RenderMesh,
    mass_props: &MassProperties,
    nl_cfg: &NlgeomFemConfig,
    registry: Option<&crate::tnp::TnpRegistry>,
    binding: Option<&FemModelBindingContext>,
    explicit_provenance: Option<&hainbuch_kernel::TessellationProvenance>,
    ctx: &crate::job::JobContext,
) -> Result<crate::fem_physics::NlgeomResult, String> {
    ctx.check().map_err(|e| e.to_string())?;
    let physics_cfg_sha =
        compute_nlgeom_physics_config_fingerprint_v3(nl_cfg, mesh, mass_props, registry)?;
    let presolve = capture_presolve_multiphysics_proof(
        solid,
        mesh,
        mass_props,
        nl_cfg.base.material,
        registry,
        physics_cfg_sha,
        binding,
        explicit_provenance,
    )?;
    let resolved_cfg = resolve_fem_boundaries(&nl_cfg.base, mesh, registry)?;
    let config = &resolved_cfg;
    if !config.force_n.iter().all(|v| v.is_finite()) {
        return Err("NLGEOM force_n components must all be finite".into());
    }
    let force_mag = config.force_n[0]
        .hypot(config.force_n[1])
        .hypot(config.force_n[2]);
    if !force_mag.is_finite() || force_mag < 1e-12 || force_mag > 1e12 {
        return Err("NLGEOM force_n magnitude must be finite, non-zero, and <= 1e12 N".into());
    }
    let (nodes, tets, clmax) =
        build_conformal_tet4_for_multiphysics_ctx(solid, mass_props, config.grid_resolution, ctx)?;
    ctx.check_mesh_budget(
        nodes.len() * 3,
        estimate_actual_fem_solver_bytes(nodes.len() * 3, tets.len(), 4),
    )
    .map_err(|e| e.to_string())?;
    ctx.set_progress(0.5);
    let fixed_nodes = select_multiphysics_bc_nodes(
        &nodes,
        mesh,
        &config.fixed_face_ids,
        config.fixed_side,
        clmax,
    );
    let mut load_nodes =
        select_multiphysics_bc_nodes(&nodes, mesh, &config.load_face_ids, config.load_side, clmax);
    if fixed_nodes.is_empty() {
        return Err("NLGEOM fixed boundary side/face has no mesh nodes".into());
    }
    let fixed_set: HashSet<usize> = fixed_nodes.iter().copied().collect();
    load_nodes.retain(|nid| !fixed_set.contains(nid));
    if load_nodes.is_empty() {
        return Err(
            "NLGEOM load boundary has no free nodes after excluding fixed support nodes".into(),
        );
    }
    let inv_n = 1.0 / (load_nodes.len() as f64);
    let nodal_forces_n: Vec<(usize, [f64; 3])> = load_nodes
        .into_iter()
        .map(|nid| {
            (
                nid,
                [
                    config.force_n[0] * inv_n,
                    config.force_n[1] * inv_n,
                    config.force_n[2] * inv_n,
                ],
            )
        })
        .collect();
    let e_mpa = config.material.youngs_modulus_mpa();
    let nu = config.material.poissons_ratio();
    let eff_steps = nl_cfg.num_load_steps.clamp(1, 24);
    let volume_mesh_sha256 = compute_volume_mesh_fingerprint_v3("Tet4-NLGEOM", &nodes, &tets)?;
    let discrete_bc_sha256 = compute_nlgeom_discrete_bc_fingerprint_v3(
        nodes.len() * 3,
        &fixed_nodes,
        &[],
        &nodal_forces_n,
        e_mpa,
        nu,
        eff_steps,
        nl_cfg.convergence_rel_tol,
    )?;
    let mut res = crate::fem_physics::solve_nlgeom_fem_with_tol(
        &crate::fem_physics::NlgeomInput {
            nodes_mm: nodes,
            tets,
            youngs_modulus_mpa: e_mpa,
            poissons_ratio: nu,
            fixed_nodes,
            fixed_dofs: vec![],
            nodal_forces_n,
            num_load_steps: eff_steps,
        },
        nl_cfg.convergence_rel_tol,
    )?;
    let payload_sha = compute_nlgeom_result_payload_sha256(&res)?;
    let cert = seal_multiphysics_certificate(
        MultiPhysicsSolverKind::Nlgeom,
        format!("Conformal Tet4 NLGEOM Total-Lagrangian (Gmsh, clmax={clmax:.1} mm)"),
        presolve,
        Some(DiscreteSolveProof {
            volume_mesh_sha256,
            discrete_bc_sha256,
            tet10_jacobian_cert: None,
        }),
        payload_sha,
    )?;
    res.integrity = Some(Box::new(cert));
    Ok(res)
}

/// Runs live automatic N-body assembly contact FEM across all built parts of an
/// `AssemblyBuildOutput` (`N >= 2`), automatically discovering every mating contact interface
/// and supporting `Bonded`, `FrictionlessCompressionOnly`, and Coulomb `FrictionalCompressionOnly`.
#[allow(clippy::too_many_arguments)]
pub fn run_nbody_assembly_contact_analysis(
    assembly_out: &crate::assembly::AssemblyBuildOutput,
    materials: &[MaterialKind],
    fixed_body_index: usize,
    loaded_body_index: usize,
    config: &FemConfig,
    contact_mode: crate::fem_physics::ContactMode,
    contact_tolerance_mm: f64,
    bolt_pretension_n: f64,
) -> Result<crate::fem_physics::NBodyContactResult, String> {
    let n_parts = assembly_out.component_parts.len();
    if n_parts < 2 {
        return Err("N-body assembly contact FEM requires at least 2 built assembly parts".into());
    }
    if fixed_body_index >= n_parts || loaded_body_index >= n_parts {
        return Err("fixed_body_index or loaded_body_index out of range".into());
    }
    if !config.force_n.iter().all(|v| v.is_finite()) {
        return Err("N-body contact force_n components must all be finite".into());
    }
    let force_mag = config.force_n[0]
        .hypot(config.force_n[1])
        .hypot(config.force_n[2]);
    if !force_mag.is_finite() || force_mag > 1e12 {
        return Err("N-body contact force_n magnitude must be finite and <= 1e12 N".into());
    }
    if !contact_tolerance_mm.is_finite() || contact_tolerance_mm <= 0.0 {
        return Err("contact_tolerance_mm must be finite and > 0".into());
    }
    if !bolt_pretension_n.is_finite() || bolt_pretension_n < 0.0 {
        return Err("bolt_pretension_n must be finite and >= 0".into());
    }

    let mut bodies = Vec::with_capacity(n_parts);
    let mut fixed_nodes = Vec::new();
    let mut load_nodes = Vec::new();

    for (idx, part) in assembly_out.component_parts.iter().enumerate() {
        let mp = part.solid.mass_properties();
        let (nodes, tets, clmax) =
            build_conformal_tet4_for_multiphysics(&part.solid, &mp, config.grid_resolution)?;
        let mesh = part.solid.tessellate(0.5, 0.35);
        if idx == fixed_body_index {
            fixed_nodes = select_multiphysics_bc_nodes(
                &nodes,
                &mesh,
                &config.fixed_face_ids,
                config.fixed_side,
                clmax,
            );
        }
        if idx == loaded_body_index {
            load_nodes = select_multiphysics_bc_nodes(
                &nodes,
                &mesh,
                &config.load_face_ids,
                config.load_side,
                clmax,
            );
        }
        let mat = materials.get(idx).copied().unwrap_or(config.material);
        bodies.push(crate::fem_physics::ContactBodyMesh {
            name: part.name.clone(),
            nodes_mm: nodes,
            tets,
            youngs_modulus_mpa: mat.youngs_modulus_mpa(),
            poissons_ratio: mat.poissons_ratio(),
            yield_strength_mpa: mat.yield_strength_mpa(),
        });
    }
    if fixed_body_index == loaded_body_index {
        let fixed_set: HashSet<usize> = fixed_nodes.iter().copied().collect();
        load_nodes.retain(|nid| !fixed_set.contains(nid));
    }
    if fixed_nodes.is_empty() || load_nodes.is_empty() {
        return Err("N-body assembly contact fixed or load boundary has no mesh nodes".into());
    }
    let inv_n = 1.0 / (load_nodes.len() as f64);
    let nodal_forces_n: Vec<(usize, [f64; 3])> = load_nodes
        .into_iter()
        .map(|nid| {
            (
                nid,
                [
                    config.force_n[0] * inv_n,
                    config.force_n[1] * inv_n,
                    config.force_n[2] * inv_n,
                ],
            )
        })
        .collect();
    crate::fem_physics::solve_nbody_contact_fem(&crate::fem_physics::NBodyContactInput {
        bodies,
        contact_mode,
        contact_tolerance_mm,
        fixed_body_index,
        fixed_nodes,
        fixed_dofs: vec![],
        loaded_body_index,
        nodal_forces_n,
        bolt_pretension_n,
    })
}

/// Builds an explicit non-release-grade exploratory [`MultiPhysicsIntegrityCertificate`] for
/// `Elastoplastic`, `Nlgeom`, or `MultibodyContact` (`release_binding_supported = false`,
/// `release_classification = ExploratoryNotReleaseBound`, `validation_level = NumericalSimulation`).
pub fn build_exploratory_multiphysics_certificate<T: Serialize>(
    solver_kind: MultiPhysicsSolverKind,
    mesher_used: impl Into<String>,
    result: &T,
    binding: Option<&FemModelBindingContext>,
    physics_config_summary: &str,
) -> Result<MultiPhysicsIntegrityCertificate, String> {
    if solver_kind.release_binding_supported() {
        return Err(format!(
            "build_exploratory_multiphysics_certificate ist nur fuer explorative Solver zulaessig (nicht {:?}).",
            solver_kind
        ));
    }
    let zero_hash = crate::drawing::sha256_hex(b"hainbuch-exploratory-unbound-v3");
    let config_hash = crate::drawing::sha256_hex(
        format!(
            "hainbuch-exploratory-config-v3:{:?}:{physics_config_summary}",
            solver_kind
        )
        .as_bytes(),
    );
    let proof = PreSolveMultiPhysicsProof {
        model_hash: binding.map(|b| b.model_hash.clone()),
        brep_solid_sha256: binding
            .map(|b| b.brep_solid_sha256.clone())
            .unwrap_or_else(|| zero_hash.clone()),
        geometry_mesh_sha256: binding
            .map(|b| b.geometry_sha256.clone())
            .unwrap_or_else(|| zero_hash.clone()),
        material_fingerprint_sha256: binding
            .map(|b| b.material_sha256.clone())
            .unwrap_or_else(|| zero_hash.clone()),
        tnp_registry_sha256: binding
            .map(|b| b.tnp_registry_sha256.clone())
            .unwrap_or(zero_hash),
        physics_config_sha256: config_hash,
        provenance_trust: binding.map(|b| b.provenance_trust),
    };
    let payload_sha = compute_exploratory_result_payload_sha256(solver_kind, result)?;
    seal_multiphysics_certificate(solver_kind, mesher_used, proof, None, payload_sha)
}

/// Wraps an exploratory (`Elastoplastic`, `Nlgeom`, `MultibodyContact`) result with explicit
/// `release_grade = false`, `ExploratoryNotReleaseBound` classification, and a non-release-bound
/// Schema v3 certificate that `EngineeringEvidenceGraph` strictly rejects with
/// `MULTIPHYSICS_SOLVER_NOT_RELEASE_BOUND`.
pub fn wrap_exploratory_multiphysics_result<T: Serialize>(
    solver_kind: MultiPhysicsSolverKind,
    mesher_used: impl Into<String>,
    result: T,
    binding: Option<&FemModelBindingContext>,
    physics_config_summary: &str,
) -> Result<ExploratoryMultiPhysicsResult<T>, String> {
    let certificate = build_exploratory_multiphysics_certificate(
        solver_kind,
        mesher_used,
        &result,
        binding,
        physics_config_summary,
    )?;
    let diag = format!(
        "{MULTIPHYSICS_SOLVER_NOT_RELEASE_BOUND_CODE}: Solver {:?} ist als ExploratoryNotReleaseBound (release_grade=false) eingestuft und nicht fuer freigaberelevante Nachweise zugelassen; keine externe physische Validierung.",
        solver_kind
    );
    Ok(ExploratoryMultiPhysicsResult {
        result,
        certificate,
        release_grade: false,
        release_classification: MultiPhysicsReleaseClassification::ExploratoryNotReleaseBound,
        release_block_reason_code: MULTIPHYSICS_SOLVER_NOT_RELEASE_BOUND_CODE.to_string(),
        externally_physically_validated: false,
        diagnostics: vec![diag],
    })
}

/// Runs J2 elastoplastic FEM on a [`FemSolveSnapshot`] in explicit non-release-grade exploratory
/// screening mode (`release_grade = false`, `ExploratoryNotReleaseBound`). Prefer
/// [`run_elastoplastic_analysis_on_snapshot`] for release-bindable Schema v3 evidence.
pub fn run_elastoplastic_exploratory_on_snapshot(
    snapshot: &FemSolveSnapshot,
    config: &FemConfig,
    tangent_modulus_mpa: f64,
    num_load_steps: usize,
    ctx: &crate::job::JobContext,
) -> Result<ExploratoryMultiPhysicsResult<crate::fem_physics::ElastoplasticResult>, String> {
    if config.material != snapshot.material {
        return Err(format!(
            "Werkstoff-Mismatch vor Elastoplastic-FEM-Solve: FemConfig.material={:?} vs Snapshot.material={:?}.",
            config.material, snapshot.material
        ));
    }
    let res = run_elastoplastic_analysis_with_context(
        &snapshot.solid,
        &snapshot.mesh,
        &snapshot.mass_props,
        config,
        tangent_modulus_mpa,
        num_load_steps,
        Some(&snapshot.tnp_registry),
        ctx,
    )?;
    let cfg_summary = format!(
        "mat={:?};et={tangent_modulus_mpa:.6};steps={num_load_steps};res={};F={:?}",
        config.material, config.grid_resolution, config.force_n
    );
    wrap_exploratory_multiphysics_result(
        MultiPhysicsSolverKind::ExploratoryScreening,
        "Conformal Tet4 Elastoplastic J2 (Exploratory)",
        res,
        Some(&snapshot.binding),
        &cfg_summary,
    )
}

/// Runs geometrically nonlinear `NLGEOM` FEM on a [`FemSolveSnapshot`] in explicit non-release-grade
/// exploratory screening mode (`release_grade = false`, `ExploratoryNotReleaseBound`). Prefer
/// [`run_nlgeom_analysis_on_snapshot`] for release-bindable Schema v3 evidence.
pub fn run_nlgeom_exploratory_on_snapshot(
    snapshot: &FemSolveSnapshot,
    config: &FemConfig,
    num_load_steps: usize,
    ctx: &crate::job::JobContext,
) -> Result<ExploratoryMultiPhysicsResult<crate::fem_physics::NlgeomResult>, String> {
    if config.material != snapshot.material {
        return Err(format!(
            "Werkstoff-Mismatch vor NLGEOM-FEM-Solve: FemConfig.material={:?} vs Snapshot.material={:?}.",
            config.material, snapshot.material
        ));
    }
    let res = run_nlgeom_analysis_with_context(
        &snapshot.solid,
        &snapshot.mesh,
        &snapshot.mass_props,
        config,
        num_load_steps,
        Some(&snapshot.tnp_registry),
        ctx,
    )?;
    let cfg_summary = format!(
        "mat={:?};steps={num_load_steps};res={};F={:?}",
        config.material, config.grid_resolution, config.force_n
    );
    wrap_exploratory_multiphysics_result(
        MultiPhysicsSolverKind::ExploratoryScreening,
        "Conformal Tet4 NLGEOM Total-Lagrangian (Exploratory)",
        res,
        Some(&snapshot.binding),
        &cfg_summary,
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn uniaxial_compression_matches_hookes_law() {
        // 20 x 40 x 20 mm steel bar under -40,000 N axial load (A = 400 mm², sigma = 100 MPa)
        let bar = BrepSolid::make_box([20.0, 40.0, 20.0], [0.0, 0.0, 0.0]).unwrap();
        let mesh = bar.tessellate(0.5, 0.3);
        let mp = bar.mass_properties();
        let cfg = FemConfig {
            grid_resolution: 8,
            fixed_side: BoundarySide::BottomY,
            load_side: BoundarySide::TopY,
            force_n: [0.0, -40_000.0, 0.0],
            material: MaterialKind::AlloySteel42CrMo4,
            mesher: FemMesherKind::VoxelHex8,
            ..Default::default()
        };
        let res = run_fem_analysis(&bar, &mesh, &mp, &cfg);
        assert_eq!(res.status, FemStatus::Valid);
        assert!(res.converged, "PCG did not converge");
        assert!(res.num_elements > 40);
        // Expected axial stress ~100 MPa (with slight Poisson constraint at fixed base)
        assert!(
            res.max_von_mises_mpa > 85.0 && res.max_von_mises_mpa < 140.0,
            "unexpected Von-Mises stress: {} MPa",
            res.max_von_mises_mpa
        );
        // Expected axial shortening delta = F*L/(E*A) = 40000*40/(210000*400) = 0.01905 mm
        assert!(
            res.max_displacement_mm > 0.014 && res.max_displacement_mm < 0.024,
            "unexpected displacement: {} mm",
            res.max_displacement_mm
        );
        assert!(res.min_safety_factor > 4.0 && res.min_safety_factor < 8.5);
        assert_eq!(res.vertex_von_mises_mpa.len(), mesh.positions.len());
    }

    #[test]
    fn fem_fails_safely_on_zero_force_and_coincident_bc() {
        let bar = BrepSolid::make_box([20.0, 40.0, 20.0], [0.0, 0.0, 0.0]).unwrap();
        let mesh = bar.tessellate(0.5, 0.3);
        let mp = bar.mass_properties();

        // Zero force MUST fail safely, never report converged or SF=99
        let zero_cfg = FemConfig {
            force_n: [0.0, 0.0, 0.0],
            mesher: FemMesherKind::VoxelHex8,
            ..Default::default()
        };
        let r_zero = run_fem_analysis(&bar, &mesh, &mp, &zero_cfg);
        assert_eq!(r_zero.status, FemStatus::InvalidZeroForce);
        assert!(!r_zero.converged);
        assert_eq!(r_zero.min_safety_factor, 0.0);
        assert!(!r_zero.errors.is_empty());

        // Fixed side == Load side MUST fail safely (no free load nodes!)
        let same_cfg = FemConfig {
            grid_resolution: 8,
            fixed_side: BoundarySide::BottomY,
            load_side: BoundarySide::BottomY,
            force_n: [0.0, -5000.0, 0.0],
            material: MaterialKind::AlloySteel42CrMo4,
            mesher: FemMesherKind::VoxelHex8,
            ..Default::default()
        };
        let r_same = run_fem_analysis(&bar, &mesh, &mp, &same_cfg);
        assert_eq!(r_same.status, FemStatus::InvalidNoLoadNodes);
        assert!(!r_same.converged);
        assert_eq!(r_same.min_safety_factor, 0.0);
        assert!(!r_same.errors.is_empty());
    }

    #[test]
    fn cantilever_beam_bending_benchmark_and_mesh_convergence() {
        let beam = BrepSolid::make_box([60.0, 12.0, 12.0], [0.0, 0.0, 0.0]).unwrap();
        let mesh = beam.tessellate(0.5, 0.3);
        let mp = beam.mass_properties();
        let cfg = FemConfig {
            grid_resolution: 8,
            fixed_side: BoundarySide::LeftX,
            load_side: BoundarySide::RightX,
            force_n: [0.0, -500.0, 0.0],
            material: MaterialKind::AlloySteel42CrMo4,
            mesher: FemMesherKind::VoxelHex8,
            ..Default::default()
        };
        let conv = run_mesh_convergence(&beam, &mesh, &mp, &cfg, &[6, 9, 12]);
        assert_eq!(conv.levels.len(), 3);
        assert!(conv.levels.iter().all(|l| l.converged));
        assert!(
            conv.levels[2].max_displacement_mm >= conv.levels[0].max_displacement_mm * 0.95,
            "expected refinement to relieve H8 bending stiffness: {:?}",
            conv.levels
        );
        let fine = &conv.levels[2];
        assert!(
            fine.max_displacement_mm > 0.04 && fine.max_displacement_mm < 0.14,
            "unexpected cantilever tip deflection: {} mm",
            fine.max_displacement_mm
        );
        assert!(
            fine.max_von_mises_mpa > 40.0 && fine.max_von_mises_mpa < 180.0,
            "unexpected cantilever root stress: {} MPa",
            fine.max_von_mises_mpa
        );
    }

    #[test]
    fn conformal_tet4_gmsh_solves_hooke_bar_when_available() {
        let require_gmsh = std::env::var("HAINBUCH_REQUIRE_GMSH").as_deref() == Ok("1");
        if find_gmsh_binary().is_none() {
            assert!(
                !require_gmsh,
                "HAINBUCH_REQUIRE_GMSH=1 set, but gmsh binary not found!"
            );
            return;
        }
        let bar = BrepSolid::make_box([20.0, 40.0, 20.0], [0.0, 0.0, 0.0]).unwrap();
        let mesh = bar.tessellate(0.5, 0.3);
        let mp = bar.mass_properties();
        let cfg = FemConfig {
            grid_resolution: 8,
            fixed_side: BoundarySide::BottomY,
            load_side: BoundarySide::TopY,
            force_n: [0.0, -40_000.0, 0.0],
            material: MaterialKind::AlloySteel42CrMo4,
            mesher: FemMesherKind::ConformalTet4Gmsh,
            ..Default::default()
        };
        let res = run_fem_analysis(&bar, &mesh, &mp, &cfg);
        assert_eq!(res.status, FemStatus::Valid, "errors: {:?}", res.errors);
        assert!(res.converged);
        assert!(res.mesher_used.contains("Conformal Tet4"));
        assert!(res.num_elements > 50);
        assert!(
            res.max_displacement_mm > 0.012 && res.max_displacement_mm < 0.026,
            "unexpected Tet4 axial shortening: {} mm",
            res.max_displacement_mm
        );
    }

    #[test]
    fn conformal_tet4_gmsh_solves_hainbuch_flange() {
        let require_gmsh = std::env::var("HAINBUCH_REQUIRE_GMSH").as_deref() == Ok("1");
        if find_gmsh_binary().is_none() {
            assert!(
                !require_gmsh,
                "HAINBUCH_REQUIRE_GMSH=1 set, but gmsh binary not found!"
            );
            return;
        }
        let doc = crate::PartDocument::sample_hainbuch_flange();
        let out = doc.rebuild(0.5);
        let solid = out.solid.expect("flange solid");
        let mesh = out.mesh;
        let mp = out.mass_props;
        let cfg = FemConfig {
            grid_resolution: 7,
            fixed_side: BoundarySide::BottomY,
            load_side: BoundarySide::TopY,
            force_n: [0.0, -15_000.0, 0.0],
            material: MaterialKind::AlloySteel42CrMo4,
            mesher: FemMesherKind::AutoConformalTet4,
            ..Default::default()
        };
        let res = run_fem_analysis(&solid, &mesh, &mp, &cfg);
        assert_eq!(res.status, FemStatus::Valid, "errors: {:?}", res.errors);
        assert!(res.converged);
        assert!(res.mesher_used.contains("Conformal Tet4"));
        assert!(res.num_elements > 100);
        assert!(res.max_von_mises_mpa > 0.5 && res.min_safety_factor > 1.0);
    }

    #[test]
    fn gmsh_small_and_large_parts_scale_without_panicking() {
        // Verify scale-invariant clmax never panics across 0.5 mm, 2 mm, 5 mm, and 100 mm
        for span in [0.5_f64, 2.0, 5.0, 100.0] {
            let cl = compute_gmsh_clmax([0.0; 3], [span, span, span], 8);
            assert!(
                cl.is_finite() && cl > 0.0 && cl < span,
                "bad clmax {cl} for span {span}"
            );
        }
        let require_gmsh = std::env::var("HAINBUCH_REQUIRE_GMSH").as_deref() == Ok("1");
        if find_gmsh_binary().is_none() {
            assert!(
                !require_gmsh,
                "HAINBUCH_REQUIRE_GMSH=1 set, but gmsh binary not found!"
            );
            return;
        }
        for &span in &[0.5_f64, 2.0, 5.0, 100.0] {
            let cube = BrepSolid::make_box([span, span, span], [0.0, 0.0, 0.0]).unwrap();
            let mesh = cube.tessellate((span * 0.05).max(0.01), 0.3);
            let mp = cube.mass_properties();
            let area = span * span;
            let force_n = -100.0 * area; // constant 100 MPa nominal axial pressure
            let cfg = FemConfig {
                grid_resolution: 6,
                fixed_side: BoundarySide::BottomY,
                load_side: BoundarySide::TopY,
                force_n: [0.0, force_n, 0.0],
                material: MaterialKind::AlloySteel42CrMo4,
                mesher: FemMesherKind::ConformalTet4Gmsh,
                ..Default::default()
            };
            let res = run_fem_analysis(&cube, &mesh, &mp, &cfg);
            assert_eq!(
                res.status,
                FemStatus::Valid,
                "failed for span={span}mm: {:?}",
                res.errors
            );
            assert!(res.converged && res.num_elements >= 5);
            let expected_u = 100.0 * span / 210_000.0;
            assert!(
                res.max_displacement_mm > expected_u * 0.55
                    && res.max_displacement_mm < expected_u * 1.45,
                "span={span}mm: expected u ~ {expected_u:.6} mm, got {:.6} mm",
                res.max_displacement_mm
            );
        }
    }

    #[test]
    fn tet4_constant_strain_patch_test_exact_to_machine_precision() {
        // Exact FEM Patch Test: subdivide a 10x10x10 mm cube into 5 conformal Tet4 elements
        // and prescribe exact uniaxial tension displacement field u = [eps*x, -nu*eps*y, -nu*eps*z].
        let e = 210_000.0_f64;
        let nu = 0.3_f64;
        let eps_x = 1e-3_f64; // analytical sigma_xx = E * eps_x = 210.0 MPa, all other stresses = 0
        let dmat = elasticity_matrix(e, nu);
        let l = 10.0_f64;
        let nodes: [[f64; 3]; 8] = [
            [0.0, 0.0, 0.0],
            [l, 0.0, 0.0],
            [l, l, 0.0],
            [0.0, l, 0.0],
            [0.0, 0.0, l],
            [l, 0.0, l],
            [l, l, l],
            [0.0, l, l],
        ];
        // Kuhn/5-tet exact conformal subdivision of cube (total volume = l^3 = 1000 mm^3)
        let tets: [[usize; 4]; 5] = [
            [0, 1, 3, 4],
            [1, 2, 3, 6],
            [1, 4, 5, 6],
            [3, 4, 6, 7],
            [1, 3, 4, 6],
        ];
        let u_exact: Vec<[f64; 3]> = nodes
            .iter()
            .map(|p| [eps_x * p[0], -nu * eps_x * p[1], -nu * eps_x * p[2]])
            .collect();

        let mut total_vol = 0.0;
        let mut net_force = [0.0_f64; 3];
        for tet in &tets {
            let pts = [nodes[tet[0]], nodes[tet[1]], nodes[tet[2]], nodes[tet[3]]];
            let (ke, bmat, vol) = tet4_stiffness_and_b(&pts, &dmat).expect("valid tet");
            total_vol += vol;
            let mut ue = [0.0_f64; 12];
            for a in 0..4 {
                ue[3 * a] = u_exact[tet[a]][0];
                ue[3 * a + 1] = u_exact[tet[a]][1];
                ue[3 * a + 2] = u_exact[tet[a]][2];
            }
            // Recover element strain & stress
            let mut eps = [0.0_f64; 6];
            for r in 0..6 {
                for c in 0..12 {
                    eps[r] += bmat[r][c] * ue[c];
                }
            }
            let mut sig = [0.0_f64; 6];
            for r in 0..6 {
                for k in 0..6 {
                    sig[r] += dmat[r][k] * eps[k];
                }
            }
            assert!(
                (sig[0] - 210.0).abs() < 1e-6,
                "sigma_xx mismatch: {}",
                sig[0]
            );
            for (k, &s_k) in sig.iter().enumerate().skip(1) {
                assert!(s_k.abs() < 1e-6, "non-zero stress component {k}: {s_k}");
            }
            // Verify nodal internal force balance (sum of forces on every element = 0)
            for i in 0..12 {
                let mut fi = 0.0;
                for j in 0..12 {
                    fi += ke[i][j] * ue[j];
                }
                net_force[i % 3] += fi;
            }
        }
        assert!((total_vol - 1000.0).abs() < 1e-9);
        assert!(
            net_force[0].abs() < 1e-6 && net_force[1].abs() < 1e-6 && net_force[2].abs() < 1e-6
        );
    }

    #[test]
    fn mesh_convergence_rejects_single_level_and_failed_levels() {
        let bar = BrepSolid::make_box([20.0, 40.0, 20.0], [0.0, 0.0, 0.0]).unwrap();
        let mesh = bar.tessellate(0.5, 0.3);
        let mp = bar.mass_properties();
        let cfg = FemConfig {
            grid_resolution: 8,
            fixed_side: BoundarySide::BottomY,
            load_side: BoundarySide::TopY,
            force_n: [0.0, -40_000.0, 0.0],
            material: MaterialKind::AlloySteel42CrMo4,
            mesher: FemMesherKind::VoxelHex8,
            ..Default::default()
        };
        // Single resolution MUST NEVER report mesh_converged = true!
        let one = run_mesh_convergence(&bar, &mesh, &mp, &cfg, &[8]);
        assert!(!one.mesh_converged);
        assert!(!one.stress_converged);
        assert!(!one.displacement_converged);
        assert!(one.stress_delta_pct.is_nan());

        // Zero-force failure MUST report failed_levels explicitly
        let mut bad_cfg = cfg.clone();
        bad_cfg.force_n = [0.0, 0.0, 0.0];
        let failed = run_mesh_convergence(&bar, &mesh, &mp, &bad_cfg, &[6, 8, 10]);
        assert!(!failed.mesh_converged);
        assert_eq!(failed.failed_levels.len(), 3);
        assert_eq!(failed.failed_levels[0].1, FemStatus::InvalidZeroForce);

        // Unordered + duplicate resolutions [10, 6, 8, 8] MUST be normalized to [6, 8, 10] with warning
        let norm = run_mesh_convergence(&bar, &mesh, &mp, &cfg, &[10, 6, 8, 8]);
        assert_eq!(norm.normalized_resolutions, vec![6, 8, 10]);
        assert!(!norm.warnings.is_empty());
        assert!(norm.strictly_refined);

        // Duplicate single resolution [8, 8, 8] deduplicates to [8] -> MUST NOT report mesh_converged!
        let dup_only = run_mesh_convergence(&bar, &mesh, &mp, &cfg, &[8, 8, 8]);
        assert_eq!(dup_only.normalized_resolutions, vec![8]);
        assert!(!dup_only.mesh_converged);
    }

    #[test]
    fn tet4_distorted_elements_pure_shear_patch_and_global_equilibrium() {
        // 1. Distorted / sheared parallelepiped subdivided into 5 non-orthogonal Tet4 elements
        //    under exact pure shear displacement u = [gamma * y, 0, 0] -> exact tau_xy = G * gamma!
        let e = 210_000.0_f64;
        let nu = 0.3_f64;
        let g_shear = e / (2.0 * (1.0 + nu));
        let gamma = 2e-3_f64;
        let expected_tau_xy = g_shear * gamma;
        let dmat = elasticity_matrix(e, nu);

        // Intentionally skewed & stretched 3D parallelepiped
        let nodes: [[f64; 3]; 8] = [
            [0.0, 0.0, 0.0],
            [12.0, 1.5, 0.5],
            [15.0, 11.0, 2.0],
            [3.0, 9.5, 1.5],
            [1.0, 0.5, 8.0],
            [13.0, 2.0, 8.5],
            [16.0, 11.5, 10.0],
            [4.0, 10.0, 9.5],
        ];
        let tets: [[usize; 4]; 5] = [
            [0, 1, 3, 4],
            [1, 2, 3, 6],
            [1, 4, 5, 6],
            [3, 4, 6, 7],
            [1, 3, 4, 6],
        ];
        let u_shear: Vec<[f64; 3]> = nodes.iter().map(|p| [gamma * p[1], 0.0, 0.0]).collect();
        for tet in &tets {
            let pts = [nodes[tet[0]], nodes[tet[1]], nodes[tet[2]], nodes[tet[3]]];
            let (_ke, bmat, vol) = tet4_stiffness_and_b(&pts, &dmat).expect("valid distorted tet");
            assert!(vol > 1.0);
            let mut ue = [0.0_f64; 12];
            for a in 0..4 {
                ue[3 * a] = u_shear[tet[a]][0];
                ue[3 * a + 1] = u_shear[tet[a]][1];
                ue[3 * a + 2] = u_shear[tet[a]][2];
            }
            let mut eps = [0.0_f64; 6];
            for r in 0..6 {
                for c in 0..12 {
                    eps[r] += bmat[r][c] * ue[c];
                }
            }
            let mut sig = [0.0_f64; 6];
            for r in 0..6 {
                for k in 0..6 {
                    sig[r] += dmat[r][k] * eps[k];
                }
            }
            assert!(
                (sig[3] - expected_tau_xy).abs() < 1e-6,
                "tau_xy mismatch: {} vs {}",
                sig[3],
                expected_tau_xy
            );
            for k in [0, 1, 2, 4, 5] {
                assert!(
                    sig[k].abs() < 1e-6,
                    "non-zero spurious stress component {k}: {}",
                    sig[k]
                );
            }
        }

        // 2. Global static equilibrium (Newton's 3rd law: R_fixed + F_applied == 0) on BOTH Hex8 and Tet4!
        let bar = BrepSolid::make_box([20.0, 40.0, 20.0], [0.0, 0.0, 0.0]).unwrap();
        let mesh = bar.tessellate(0.5, 0.3);
        let mp = bar.mass_properties();
        let cfg_h8 = FemConfig {
            grid_resolution: 7,
            fixed_side: BoundarySide::BottomY,
            load_side: BoundarySide::TopY,
            force_n: [3000.0, -25_000.0, -1500.0],
            material: MaterialKind::AlloySteel42CrMo4,
            mesher: FemMesherKind::VoxelHex8,
            ..Default::default()
        };
        let r_h8 = run_fem_analysis(&bar, &mesh, &mp, &cfg_h8);
        assert_eq!(r_h8.status, FemStatus::Valid);
        assert!(
            r_h8.equilibrium_error_rel < 1e-4,
            "Hex8 static equilibrium error too high: {:.6} (R={:?})",
            r_h8.equilibrium_error_rel,
            r_h8.reaction_force_n
        );

        let require_gmsh = std::env::var("HAINBUCH_REQUIRE_GMSH").as_deref() == Ok("1");
        if find_gmsh_binary().is_some() {
            let mut cfg_t4 = cfg_h8;
            cfg_t4.mesher = FemMesherKind::ConformalTet4Gmsh;
            let r_t4 = run_fem_analysis(&bar, &mesh, &mp, &cfg_t4);
            assert_eq!(r_t4.status, FemStatus::Valid);
            assert!(
                r_t4.equilibrium_error_rel < 1e-4,
                "Tet4 static equilibrium error too high: {:.6} (R={:?})",
                r_t4.equilibrium_error_rel,
                r_t4.reaction_force_n
            );
        } else {
            assert!(
                !require_gmsh,
                "HAINBUCH_REQUIRE_GMSH=1 set, but gmsh binary not found!"
            );
        }
    }

    #[test]
    fn fem_kirsch_stress_concentration_thin_wall_and_disconnected_body_benchmarks() {
        let require_gmsh = std::env::var("HAINBUCH_REQUIRE_GMSH").as_deref() == Ok("1");
        if find_gmsh_binary().is_none() {
            assert!(
                !require_gmsh,
                "HAINBUCH_REQUIRE_GMSH=1 set, but gmsh binary not found!"
            );
            return;
        }

        // 1. STRESS CONCENTRATION BENCHMARK: 60 x 80 x 6 mm plate with central Ø16 mm through-hole
        //    under uniaxial tension (F = +36,000 N -> nominal gross stress = 36000 / (60*6) = 100 MPa;
        //    finite-width Peterson/Kirsch Kt ~ 2.4 -> peak stress >> 180 MPa around hole equator).
        let plate = BrepSolid::make_box([60.0, 80.0, 6.0], [-30.0, 0.0, -3.0]).unwrap();
        let hole = BrepSolid::extrude_circle(
            hainbuch_kernel::PlaneFrame::front(),
            [0.0, 40.0],
            8.0,
            20.0,
            true,
        )
        .unwrap();
        let holed_plate = plate.cut(&hole).unwrap();
        let mesh_p = holed_plate.tessellate(0.4, 0.25);
        let mp_p = holed_plate.mass_properties();
        let cfg_p = FemConfig {
            grid_resolution: 12,
            fixed_side: BoundarySide::BottomY,
            load_side: BoundarySide::TopY,
            force_n: [0.0, 36_000.0, 0.0],
            material: MaterialKind::AlloySteel42CrMo4,
            mesher: FemMesherKind::ConformalTet4Gmsh,
            ..Default::default()
        };
        let r_p = run_fem_analysis(&holed_plate, &mesh_p, &mp_p, &cfg_p);
        assert_eq!(
            r_p.status,
            FemStatus::Valid,
            "plate-with-hole errors: {:?}",
            r_p.errors
        );
        assert!(
            r_p.equilibrium_error_rel < 1e-4,
            "plate equilibrium error: {}",
            r_p.equilibrium_error_rel
        );
        let sigma_nom = 36_000.0 / (60.0 * 6.0); // 100 MPa
        assert!(
            r_p.max_von_mises_mpa > sigma_nom * 1.75,
            "expected stress concentration > 1.75x nominal ({sigma_nom} MPa), got {:.1} MPa",
            r_p.max_von_mises_mpa
        );

        // 2. THIN-WALLED HOLLOW STEEL SLEEVE (OD 50, ID 42 -> 4 mm wall, H=30 mm) axial compression
        let outer = BrepSolid::extrude_circle(
            hainbuch_kernel::PlaneFrame::top(),
            [0.0, 0.0],
            25.0,
            30.0,
            false,
        )
        .unwrap();
        let inner = BrepSolid::extrude_circle(
            hainbuch_kernel::PlaneFrame::top(),
            [0.0, 0.0],
            21.0,
            80.0,
            true,
        )
        .unwrap();
        let sleeve = outer.cut(&inner).unwrap();
        let mesh_s = sleeve.tessellate(0.4, 0.25);
        let mp_s = sleeve.mass_properties();
        let area_ring = std::f64::consts::PI * (25.0_f64.powi(2) - 21.0_f64.powi(2)); // 578.05 mm^2
        let force_y = -20_000.0_f64;
        let expected_u = (force_y.abs() * 30.0) / (210_000.0 * area_ring); // 0.00494 mm
        let cfg_s = FemConfig {
            grid_resolution: 10,
            fixed_side: BoundarySide::BottomY,
            load_side: BoundarySide::TopY,
            force_n: [0.0, force_y, 0.0],
            material: MaterialKind::AlloySteel42CrMo4,
            mesher: FemMesherKind::ConformalTet4Gmsh,
            ..Default::default()
        };
        let r_s = run_fem_analysis(&sleeve, &mesh_s, &mp_s, &cfg_s);
        assert_eq!(
            r_s.status,
            FemStatus::Valid,
            "thin sleeve errors: {:?}",
            r_s.errors
        );
        assert!(r_s.equilibrium_error_rel < 1e-4);
        assert!(
            r_s.max_displacement_mm > expected_u * 0.65
                && r_s.max_displacement_mm < expected_u * 1.35,
            "thin-wall sleeve displacement: expected ~{expected_u:.5} mm, got {:.5} mm",
            r_s.max_displacement_mm
        );

        // 3. DISCONNECTED MULTI-BODY GEOMETRY: floating unanchored box MUST be filtered by Tet4 BFS
        //    without rigid-body singularity!
        let b1 = BrepSolid::make_box([20.0, 20.0, 20.0], [0.0, 0.0, 0.0]).unwrap();
        let b2 = BrepSolid::make_box([20.0, 20.0, 20.0], [60.0, 0.0, 0.0]).unwrap();
        let disconnected = b1.combine_compound(&b2).unwrap();
        let mesh_d = disconnected.tessellate(0.5, 0.3);
        let mp_d = disconnected.mass_properties();
        let cfg_d = FemConfig {
            grid_resolution: 7,
            fixed_side: BoundarySide::LeftX, // only anchors b1 (x=0), leaves b2 (x=60..80) floating!
            load_side: BoundarySide::TopY,
            force_n: [0.0, -5000.0, 0.0],
            material: MaterialKind::AlloySteel42CrMo4,
            mesher: FemMesherKind::ConformalTet4Gmsh,
            ..Default::default()
        };
        let r_d = run_fem_analysis(&disconnected, &mesh_d, &mp_d, &cfg_d);
        assert_eq!(
            r_d.status,
            FemStatus::Valid,
            "disconnected body should isolate anchored body: {:?}",
            r_d.errors
        );
        assert!(r_d.converged && r_d.equilibrium_error_rel < 1e-4);
        assert!(
            r_d.warnings
                .iter()
                .any(|w| w.contains("unverbundene Tet4-Elemente")),
            "expected explicit warning about removed floating body elements: {:?}",
            r_d.warnings
        );

        // 4. TIMOSHENKO CANTILEVER BEAM CONVERGENCE ON CONFORMAL TET4
        let beam = BrepSolid::make_box([60.0, 12.0, 12.0], [0.0, 0.0, 0.0]).unwrap();
        let mesh_b = beam.tessellate(0.5, 0.3);
        let mp_b = beam.mass_properties();
        let cfg_b = FemConfig {
            grid_resolution: 8,
            fixed_side: BoundarySide::LeftX,
            load_side: BoundarySide::RightX,
            force_n: [0.0, -500.0, 0.0],
            material: MaterialKind::AlloySteel42CrMo4,
            mesher: FemMesherKind::ConformalTet4Gmsh,
            ..Default::default()
        };
        let conv_t4 = run_mesh_convergence(&beam, &mesh_b, &mp_b, &cfg_b, &[6, 9, 13]);
        assert!(conv_t4.failed_levels.is_empty());
        assert!(conv_t4.strictly_refined);
        // Refinement relieves linear-Tet4 bending stiffness monotonically toward analytical Timoshenko (~0.102 mm)
        assert!(
            conv_t4.levels[2].max_displacement_mm > conv_t4.levels[0].max_displacement_mm,
            "expected finer Tet4 cantilever mesh to relieve bending stiffness: {:?}",
            conv_t4.levels
        );
    }

    #[test]
    fn tet4_surface_load_only_counts_exterior_boundary_faces() {
        // Two tetrahedra sharing an interior triangular face [0, 1, 2] where ALL 5 nodes lie within
        // the load tolerance band (simulating a thin top boundary layer of slivers).
        // Exterior faces on the top plane z=0: ONLY face [0, 1, 3] and [1, 2, 3]? Let's construct an
        // exact 2-tet prism-like pair sharing interior triangle (0, 1, 2) of area 50 mm²:
        // Tet A = [0, 1, 2, 3], Tet B = [0, 1, 2, 4].
        // Shared face [0, 1, 2] has incidence count == 2 and MUST NOT be counted as an exterior face!
        let nodes = vec![
            [0.0, 0.0, 0.0],   // 0
            [10.0, 0.0, 0.0],  // 1
            [0.0, 10.0, 0.0],  // 2
            [0.0, 0.0, 0.05],  // 3 (very close to plane, all nodes marked as load nodes)
            [0.0, 0.0, -0.05], // 4 (on the opposite side of shared face [0,1,2])
        ];
        let tets = vec![[0, 1, 2, 3], [0, 1, 2, 4]];
        let ext = extract_exterior_tet4_faces(&tets);
        assert_eq!(
            ext.len(),
            6,
            "2 tetrahedra sharing 1 interior face must have exactly 6 exterior faces (not 8!)"
        );
        // Shared face [0, 1, 2] must NOT appear in exterior faces
        assert!(
            !ext.iter().any(|tri| {
                let mut k = *tri;
                k.sort_unstable();
                k == [0, 1, 2]
            }),
            "shared interior face [0,1,2] must never appear in exterior boundary faces"
        );

        // If ONLY nodes 0, 1, 2 are marked as load nodes, NO exterior face has all 3 vertices in {0,1,2},
        // so total exterior surface load weight MUST be 0.0 (whereas buggy double-counting added 2 * 50 = 100!)
        let only_interior_tri = vec![true, true, true, false, false];
        let (_w, total) = compute_tet4_exterior_load_weights(&tets, &nodes, &only_interior_tri);
        assert!(
            total.abs() < 1e-12,
            "interior shared face must contribute 0.0 exterior load weight, got {total}"
        );

        // On a 5-tet unit cube (10x10x10 mm), top face Y=10 has exact area 100.0 mm² (2 exterior triangles)
        let l = 10.0_f64;
        let cube_nodes = vec![
            [0.0, 0.0, 0.0],
            [l, 0.0, 0.0],
            [l, l, 0.0],
            [0.0, l, 0.0],
            [0.0, 0.0, l],
            [l, 0.0, l],
            [l, l, l],
            [0.0, l, l],
        ];
        let cube_tets = vec![
            [0, 1, 3, 4],
            [1, 2, 3, 6],
            [1, 4, 5, 6],
            [3, 4, 6, 7],
            [1, 3, 4, 6],
        ];
        let top_mask: Vec<bool> = cube_nodes.iter().map(|p| (p[1] - l).abs() < 1e-6).collect();
        let (_cw, cube_top_area) =
            compute_tet4_exterior_load_weights(&cube_tets, &cube_nodes, &top_mask);
        assert!(
            (cube_top_area - 100.0).abs() < 1e-6,
            "expected exact 100.0 mm² top exterior area on cube, got {cube_top_area}"
        );
    }

    #[test]
    fn tet10_cantilever_beam_matches_timoshenko_analytical_within_10_pct() {
        let require_gmsh = std::env::var("HAINBUCH_REQUIRE_GMSH").as_deref() == Ok("1");
        if find_gmsh_binary().is_none() {
            assert!(
                !require_gmsh,
                "HAINBUCH_REQUIRE_GMSH=1 set, but gmsh binary not found!"
            );
            return;
        }
        // 60 x 12 x 12 mm 42CrMo4 steel cantilever beam, F = -500 N at free end (RightX), fixed at LeftX
        // Analytical Timoshenko tip deflection:
        //   delta_b = F * L^3 / (3 * E * I) = 500 * 60^3 / (3 * 210000 * 1728) = 0.099206 mm
        //   delta_s = F * L / (kappa * G * A) = 500 * 60 / (0.8497 * 80769.23 * 144) = 0.003036 mm
        //   delta_total = 0.102242 mm
        let l = 60.0_f64;
        let b = 12.0_f64;
        let h = 12.0_f64;
        let f_y = 500.0_f64;
        let e = MaterialKind::AlloySteel42CrMo4.youngs_modulus_mpa();
        let nu = MaterialKind::AlloySteel42CrMo4.poissons_ratio();
        let g = e / (2.0 * (1.0 + nu));
        let i_zz = b * h.powi(3) / 12.0;
        let area = b * h;
        let kappa = 10.0 * (1.0 + nu) / (12.0 + 11.0 * nu);
        let delta_timoshenko =
            (f_y * l.powi(3)) / (3.0 * e * i_zz) + (f_y * l) / (kappa * g * area);

        let beam = BrepSolid::make_box([l, h, b], [0.0, 0.0, 0.0]).unwrap();
        let mesh = beam.tessellate(0.5, 0.3);
        let mp = beam.mass_properties();

        // Select exact B-Rep face IDs for LeftX (-X normal) and RightX (+X normal) to test B-Rep Face BCs!
        let left_face_id = mesh
            .faces
            .iter()
            .find(|f| f.is_planar && f.normal[0] < -0.95)
            .expect("LeftX B-Rep face")
            .id;
        let right_face_id = mesh
            .faces
            .iter()
            .find(|f| f.is_planar && f.normal[0] > 0.95)
            .expect("RightX B-Rep face")
            .id;

        let cfg = FemConfig {
            grid_resolution: 8,
            fixed_side: BoundarySide::BottomY, // intentionally different to prove fixed_face_ids overrides!
            load_side: BoundarySide::TopY,
            fixed_face_ids: vec![left_face_id],
            load_face_ids: vec![right_face_id],
            force_n: [0.0, -f_y, 0.0],
            material: MaterialKind::AlloySteel42CrMo4,
            mesher: FemMesherKind::ConformalTet10Gmsh,
            ..FemConfig::default()
        };
        let res = run_fem_analysis(&beam, &mesh, &mp, &cfg);
        assert_eq!(
            res.status,
            FemStatus::Valid,
            "Tet10 cantilever failed: {:?}",
            res.errors
        );
        assert!(res.converged, "Tet10 PCG must converge");
        assert!(res.mesher_used.contains("Conformal Tet10"));
        assert!(
            res.equilibrium_error_rel < 1e-4,
            "Tet10 static equilibrium error too high: {:.6} (R={:?})",
            res.equilibrium_error_rel,
            res.reaction_force_n
        );
        let rel_err = (res.max_displacement_mm - delta_timoshenko).abs() / delta_timoshenko;
        assert!(
            rel_err < 0.10,
            "Tet10 cantilever deflection {:.5} mm differs from analytical Timoshenko {:.5} mm by {:.1}% (must be < 10%)",
            res.max_displacement_mm,
            delta_timoshenko,
            rel_err * 100.0
        );
        // Bending outer-fiber root stress sigma = M*c/I = (500*60)*6/1728 = 104.17 MPa (slightly higher at clamped corner)
        assert!(
            res.max_von_mises_mpa > 85.0 && res.max_von_mises_mpa < 220.0,
            "unexpected Tet10 cantilever root Von-Mises stress: {:.1} MPa",
            res.max_von_mises_mpa
        );
    }

    #[test]
    fn gmsh_healing_geo_contains_all_occ_autofix_and_stage_options() {
        let p = std::path::Path::new("/tmp/sample_conrod.step");
        let s1 = build_gmsh_healing_geo(p, 12.0, GmshStrategy::Stage1DelaunayOccAutoFix);
        for req in [
            "SetFactory(\"OpenCASCADE\");",
            "Geometry.OCCFixDegenerated = 1;",
            "Geometry.OCCFixSmallEdges = 1;",
            "Geometry.OCCFixSmallFaces = 1;",
            "Geometry.OCCSewFaces = 0;",
            "Geometry.OCCAutoFix = 1;",
            "Geometry.OCCMakeSolids = 1;",
            "Mesh.MeshSizeFromCurvature = 10;",
            "Mesh.Algorithm = 6;",
            "Mesh.Algorithm3D = 1;",
            "Merge \"/tmp/sample_conrod.step\";",
        ] {
            assert!(s1.contains(req), "Stage 1 geo missing `{req}`:\n{s1}");
        }
        // OCC healing options must precede Merge so Gmsh applies them during STEP import!
        assert!(
            s1.find("Geometry.OCCAutoFix = 1;").unwrap() < s1.find("Merge ").unwrap(),
            "OCCAutoFix must appear before Merge"
        );

        let s2 = build_gmsh_healing_geo(p, 12.0, GmshStrategy::Stage2HxtMeshAdapt);
        for req in [
            "Geometry.OCCSewFaces = 1;",
            "Mesh.Algorithm3D = 10;",
            "Mesh.Algorithm = 1;",
            "Geometry.Tolerance = 1e-4;",
            "Mesh.ToleranceEdgeLength = 0.05;",
            "Mesh.MeshSizeMax = 15.000000;",
        ] {
            assert!(s2.contains(req), "Stage 2 geo missing `{req}`:\n{s2}");
        }

        let s3 = build_gmsh_healing_geo(p, 12.0, GmshStrategy::Stage3DelaunayFine);
        for req in [
            "Geometry.OCCSewFaces = 0;",
            "Mesh.Algorithm3D = 1;",
            "Mesh.Algorithm = 1;",
            "Geometry.Tolerance = 1e-4;",
            "Mesh.MeshSizeFactor = 0.65;",
            "Mesh.MeshSizeFromCurvature = 12;",
            "Mesh.Optimize = 1;",
            "Mesh.MeshSizeMax = 7.200000;",
        ] {
            assert!(s3.contains(req), "Stage 3 geo missing `{req}`:\n{s3}");
        }
        // Must NEVER use Netgen-dependent Frontal 3D (Algorithm3D = 4), which fails on Ubuntu apt gmsh!
        assert!(
            !s3.contains("Mesh.Algorithm3D = 4;"),
            "Stage 3 must be Netgen-free (no Mesh.Algorithm3D = 4):\n{s3}"
        );

        let s4 = build_gmsh_healing_geo(p, 12.0, GmshStrategy::Stage4FineDelaunayRecovery);
        for req in [
            "Geometry.OCCSewFaces = 0;",
            "Geometry.OCCMakeSolids = 0;",
            "Mesh.Algorithm3D = 1;",
            "Mesh.Algorithm = 1;",
            "Mesh.MeshSizeFromCurvature = 15;",
            "Mesh.Optimize = 1;",
            "Mesh.MeshSizeMax = 4.200000;",
        ] {
            assert!(s4.contains(req), "Stage 4 geo missing `{req}`:\n{s4}");
        }
        assert!(
            !s4.contains("Mesh.Algorithm3D = 4;"),
            "Stage 4 must be Netgen-free (no Mesh.Algorithm3D = 4):\n{s4}"
        );
    }

    #[test]
    fn adaptive_hex8_grid_enforces_thin_axis_resolution_and_monotonic_refinement() {
        // W16 Titanium Connecting Rod bounding envelope: 14 x 189 x 84 mm
        let conrod_span = [14.0, 189.0, 84.0];
        let g6 = compute_adaptive_hex8_grid(conrod_span, 6);
        let g10 = compute_adaptive_hex8_grid(conrod_span, 10);
        let g14 = compute_adaptive_hex8_grid(conrod_span, 14);
        let g18 = compute_adaptive_hex8_grid(conrod_span, 18);

        for (res, g) in [(6, g6), (10, g10), (14, g14), (18, g18)] {
            assert!(
                g[0] >= 5,
                "res={res}: thin axis (14 mm) must have >= 5 voxels, got {:?}",
                g
            );
            assert!(
                g[0] <= 42 && g[1] <= 42 && g[2] <= 42,
                "res={res}: axis cell cap (42) exceeded: {:?}",
                g
            );
            let total = g[0] * g[1] * g[2];
            assert!(
                total <= 12_000,
                "res={res}: total bbox cells ({total}) exceeded cap: {:?}",
                g
            );
        }
        // Strictly monotonic cell refinement across grid resolutions
        let c6 = g6[0] * g6[1] * g6[2];
        let c10 = g10[0] * g10[1] * g10[2];
        let c14 = g14[0] * g14[1] * g14[2];
        let c18 = g18[0] * g18[1] * g18[2];
        assert!(
            c6 < c10 && c10 < c14 && c14 <= c18,
            "expected monotonic Hex8 refinement on thin conrod: {c6}, {c10}, {c14}, {c18}"
        );

        // Verify slender 14 x 189 x 84 mm thin beam actually solves & converges under VoxelHex8
        let thin_beam = BrepSolid::make_box(conrod_span, [0.0, 0.0, 0.0]).unwrap();
        let mesh = thin_beam.tessellate(1.0, 0.3);
        let mp = thin_beam.mass_properties();
        let cfg = FemConfig {
            grid_resolution: 10,
            fixed_side: BoundarySide::BottomY,
            load_side: BoundarySide::TopY,
            force_n: [0.0, -98_000.0, 0.0],
            material: MaterialKind::TitaniumTi6Al4V,
            mesher: FemMesherKind::VoxelHex8,
            ..Default::default()
        };
        let res = run_fem_analysis(&thin_beam, &mesh, &mp, &cfg);
        assert_eq!(
            res.status,
            FemStatus::Valid,
            "thin beam Hex8 failed: {:?}",
            res.errors
        );
        assert!(res.converged);
        assert!(
            res.equilibrium_error_rel < 1e-4,
            "thin beam equilibrium error too high: {}",
            res.equilibrium_error_rel
        );
        // Nominal axial stress = 98,000 / (14 * 84) = 83.33 MPa; analytical shortening = 98000*189/(114000*1176) = 0.1381 mm
        assert!(
            res.max_displacement_mm > 0.10 && res.max_displacement_mm < 0.18,
            "unexpected thin beam displacement: {:.4} mm",
            res.max_displacement_mm
        );
    }

    #[test]
    fn wave1_fem_collinearity_check_tet10_inversion_and_hex8_8gp_bending_stress() {
        // 1. Collinear fixed nodes must be rejected while non-collinear triangle passes
        let collinear_pts = [
            [0.0, 0.0, 0.0],
            [5.0, 0.0, 0.0],
            [10.0, 0.0, 0.0],
            [20.0, 0.0, 0.0],
        ];
        let all_fixed = vec![true; collinear_pts.len() * 3];
        assert!(
            !fixed_nodes_are_non_collinear(&collinear_pts, &all_fixed, 20.0),
            "collinear supports must be flagged to prevent rigid-body rotation"
        );
        let tri_pts = [[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [5.0, 2.0, 0.0]];
        let tri_fixed = vec![true; tri_pts.len() * 3];
        assert!(fixed_nodes_are_non_collinear(&tri_pts, &tri_fixed, 20.0));

        // 2. Tet10 Jacobian sign consistency: pulling a mid-edge node past the opposite face
        // causes local Jacobian sign flip across Gauss points and must return None
        let dmat = elasticity_matrix(210_000.0, 0.3);
        let mut pts = [
            [0.0, 0.0, 0.0],
            [10.0, 0.0, 0.0],
            [0.0, 10.0, 0.0],
            [0.0, 0.0, 10.0],
            [5.0, 0.0, 0.0], // 4: (0,1)
            [5.0, 5.0, 0.0], // 5: (1,2)
            [0.0, 5.0, 0.0], // 6: (0,2)
            [0.0, 0.0, 5.0], // 7: (0,3)
            [0.0, 5.0, 5.0], // 8: (2,3)
            [5.0, 0.0, 5.0], // 9: (1,3)
        ];
        assert!(
            tet10_stiffness_and_gp(&pts, &dmat).is_some(),
            "valid regular Tet10 must assemble cleanly"
        );
        // Severely distort mid-edge node 4 beyond vertex 0 along -X so Jacobian flips sign locally
        pts[4] = [-8.0, 0.0, 0.0];
        assert!(
            tet10_stiffness_and_gp(&pts, &dmat).is_none(),
            "locally inverted Tet10 must be rejected when Gauss-point Jacobians disagree in sign"
        );
        // Subtle mid-edge shift that leaves Gauss points positive but inverts corner 0 Jacobian!
        let mut corner_inv_pts = [
            [0.0, 0.0, 0.0],
            [10.0, 0.0, 0.0],
            [0.0, 10.0, 0.0],
            [0.0, 0.0, 10.0],
            [2.0, 0.0, 0.0], // shifted close to vertex 0 -> corner Jacobian < 0!
            [5.0, 5.0, 0.0],
            [0.0, 5.0, 0.0],
            [0.0, 0.0, 5.0],
            [0.0, 5.0, 5.0],
            [5.0, 0.0, 5.0],
        ];
        let ca = audit_single_tet10(&corner_inv_pts);
        assert!(ca.linear_ok && !ca.corner_ok && !ca.is_valid());
        assert!(
            tet10_stiffness_and_gp(&corner_inv_pts, &dmat).is_none(),
            "corner-inverted curved Tet10 MUST also be rejected fail-closed"
        );
        // Bounded local mid-node untangler recovers strictly valid curved Tet10 while preserving volume
        let tets_one = [[0usize, 1, 2, 3, 4, 5, 6, 7, 8, 9]];
        let exact_vol = 10.0 * 10.0 * 10.0 / 6.0;
        let untangled =
            try_untangle_curved_tet10_midnodes(&mut corner_inv_pts, &tets_one, exact_vol);
        assert!(
            untangled.is_some(),
            "bounded mid-node untangler must rescue curved-only corner inversion"
        );
        let (n_relaxed, clean_a) = untangled.unwrap();
        assert!(n_relaxed >= 1);
        assert_eq!(clean_a.total_invalid_elements, 0);
        assert!(clean_a.min_linear_scaled_jacobian > 0.0);
        assert!(clean_a.min_quadratic_scaled_jacobian > 0.0);
        assert!(tet10_stiffness_and_gp(&corner_inv_pts, &dmat).is_some());

        // Genuinely linear-inverted Tet10 (swapped corners 1 <-> 2) MUST NEVER be rescued!
        let mut lin_inv_pts = corner_inv_pts;
        lin_inv_pts.swap(1, 2);
        let la = audit_single_tet10(&lin_inv_pts);
        assert!(!la.linear_ok && !la.is_valid());
        assert!(
            try_untangle_curved_tet10_midnodes(&mut lin_inv_pts, &tets_one, exact_vol).is_none(),
            "linear-inverted Tet10 MUST fail closed (never silently bypassed)"
        );

        // Verify high-order Gmsh geo emits Netgen-free OptHom directives before Merge
        let ho_geo = build_gmsh_healing_geo_with_high_order(
            std::path::Path::new("/tmp/dn110_r1.step"),
            16.0,
            GmshStrategy::Stage1DelaunayOccAutoFix,
            GmshHighOrderProfile::StandardElasticOpt,
        );
        assert!(ho_geo.contains("Mesh.HighOrderOptimize = 2;"));
        assert!(ho_geo.contains("Mesh.Optimize = 1;"));
        assert!(!ho_geo.contains("Mesh.OptimizeNetgen"));
        assert!(!ho_geo.contains("Mesh.Algorithm3D = 4;"));
        assert!(
            ho_geo.find("Mesh.HighOrderOptimize = 2;").unwrap() < ho_geo.find("Merge ").unwrap()
        );

        // 3. Single-element-thick pure bending test: 8-GP trilinear extrapolation recovers
        // non-zero outer-fiber bending stress (whereas center-point B(0,0,0) reported ~0 MPa!)
        let sqrt3 = 3.0_f64.sqrt();
        let inv_sqrt3 = 1.0 / sqrt3;
        let hx = 10.0;
        let hy = 10.0;
        let hz = 10.0;
        let kappa = 1e-4; // pure bending u_x = kappa * x * y -> eps_xx = kappa * y (0 at y=0, ±kappa*5 at corners!)
        let mut ue = [0.0_f64; 24];
        for (a, &[sx, sy, _sz]) in HEX_CORNERS.iter().enumerate() {
            let x = sx * hx * 0.5;
            let y = sy * hy * 0.5;
            ue[3 * a] = kappa * x * y;
        }
        // Center point (0,0,0) sees ZERO bending strain
        let b0 = b_matrix_hex8(0.0, 0.0, 0.0, hx, hy, hz);
        let eps_center: f64 = (0..24).map(|c| b0[0][c] * ue[c]).sum();
        assert!(
            eps_center.abs() < 1e-12,
            "center eps_xx must be 0 in pure bending"
        );

        // 8-GP evaluation + trilinear extrapolation recovers exact outer-fiber strain ±kappa*(hy/2)
        let mut gp_eps = [0.0_f64; 8];
        for (g, &[sx, sy, sz]) in HEX_CORNERS.iter().enumerate() {
            let bg = b_matrix_hex8(sx * inv_sqrt3, sy * inv_sqrt3, sz * inv_sqrt3, hx, hy, hz);
            gp_eps[g] = (0..24).map(|c| bg[0][c] * ue[c]).sum();
        }
        let mut corner_eps_top = 0.0_f64;
        let [cx, cy, cz] = HEX_CORNERS[2]; // (+1, +1, -1) top fiber y = +hy/2
        for (g, &[gx, gy, gz]) in HEX_CORNERS.iter().enumerate() {
            let w =
                0.125 * (1.0 + sqrt3 * cx * gx) * (1.0 + sqrt3 * cy * gy) * (1.0 + sqrt3 * cz * gz);
            corner_eps_top += w * gp_eps[g];
        }
        let expected_top_eps = kappa * (hy * 0.5);
        assert!(
            (corner_eps_top - expected_top_eps).abs() < 1e-12,
            "8-GP trilinear extrapolation must recover exact bending fiber strain {expected_top_eps}, got {corner_eps_top}"
        );
    }

    #[test]
    fn modal_analysis_cantilever_first_mode_matches_euler_bernoulli() {
        // Uniform steel cantilever beam: L = 200 mm (X), h = 10 mm (Y), b = 20 mm (Z), fixed at LeftX.
        // Analytical Euler-Bernoulli 1st bending frequency (softest Y bending, I = b * h^3 / 12):
        //   omega_1 = (1.87510407)^2 * sqrt(E * I / (rho * A * L^4))
        //   f_1 = omega_1 / (2 * PI) ≈ 208.88 Hz
        let l_mm = 200.0_f64;
        let h_mm = 10.0_f64;
        let b_mm = 20.0_f64;
        let beam = BrepSolid::make_box([l_mm, h_mm, b_mm], [0.0, 0.0, 0.0]).expect("beam box");
        let mesh = beam.tessellate(0.5, 0.3);
        let mp = beam.mass_properties();

        let mat = MaterialKind::AlloySteel42CrMo4;
        let e_mpa = mat.youngs_modulus_mpa();
        let rho_tonne_mm3 = mat.density_g_cm3() * 1000.0 * 1e-12;
        let area = b_mm * h_mm;
        let inertia = b_mm * h_mm.powi(3) / 12.0;
        let beta1_l = 1.87510407_f64;
        let omega1_eb =
            (beta1_l * beta1_l) * (e_mpa * inertia / (rho_tonne_mm3 * area * l_mm.powi(4))).sqrt();
        let f1_eb = omega1_eb / std::f64::consts::TAU;

        let mesher = if find_gmsh_binary().is_some() {
            FemMesherKind::ConformalTet10Gmsh
        } else {
            FemMesherKind::VoxelHex8
        };
        let cfg = FemConfig {
            grid_resolution: 8,
            fixed_side: BoundarySide::LeftX,
            load_side: BoundarySide::RightX,
            fixed_face_ids: Vec::new(),
            load_face_ids: Vec::new(),
            force_n: [0.0, 0.0, 0.0], // Modal analysis requires no external load!
            material: mat,
            mesher,
            ..FemConfig::default()
        };

        let res = run_modal_analysis(&beam, &mesh, &mp, &cfg, 3);
        assert_eq!(
            res.status,
            FemStatus::Valid,
            "modal failed: {:?}",
            res.warnings
        );
        assert_eq!(res.modes.len(), 3);
        assert!(res.num_elements > 0 && res.num_nodes > 0);

        let f1 = res.modes[0].frequency_hz;
        let f2 = res.modes[1].frequency_hz;
        let f3 = res.modes[2].frequency_hz;
        assert!(
            f1 > 0.0 && f1 <= f2 && f2 <= f3,
            "modes must be strictly positive and ordered: f1={f1:.2}, f2={f2:.2}, f3={f3:.2}"
        );

        let rel_err = (f1 - f1_eb).abs() / f1_eb;
        assert!(
            rel_err < 0.15,
            "Cantilever f1={f1:.2} Hz diverged from Euler-Bernoulli f1_eb={f1_eb:.2} Hz (rel_err={:.1}%, mesher={})",
            rel_err * 100.0,
            res.mesher_used
        );

        for (idx, m) in res.modes.iter().enumerate() {
            assert_eq!(m.mode_index, idx + 1);
            assert!((m.omega_rad_s - m.frequency_hz * std::f64::consts::TAU).abs() < 1e-6);
            assert_eq!(m.vertex_amplitudes.len(), mesh.positions.len());
            let max_v = m.vertex_amplitudes.iter().copied().fold(0.0_f32, f32::max);
            assert!(
                max_v > 0.5 && max_v <= 1.001,
                "normalized amplitude out of range: {max_v}"
            );
        }
    }

    #[test]
    fn gmsh_geo_escaping_private_temp_dir_and_subprocess_timeout() {
        // 1. .geo path escaping neutralizes quotes, backslashes and newlines
        let tricky = Path::new("/tmp/dir\"quote\\sub\ninject/part.step");
        let geo = build_gmsh_healing_geo(tricky, 10.0, GmshStrategy::Stage1DelaunayOccAutoFix);
        assert!(
            geo.contains("Merge \"/tmp/dir\\\"quote/subinject/part.step\";"),
            "unexpected escaped Merge line in geo:\n{geo}"
        );

        // 2. Private temp dir has 0o700 permissions on Unix and cleans up on drop
        let saved_path = {
            let td = PrivateTempDir::new("hainbuch_priv_test").expect("create private temp dir");
            assert!(td.path.is_dir());
            #[cfg(unix)]
            {
                use std::os::unix::fs::PermissionsExt;
                let mode = std::fs::metadata(&td.path).unwrap().permissions().mode() & 0o777;
                assert_eq!(
                    mode, 0o700,
                    "private temp dir must be 0o700, got {:o}",
                    mode
                );
            }
            td.path.clone()
        };
        assert!(
            !saved_path.exists(),
            "PrivateTempDir must remove directory on drop"
        );

        // 3. Subprocess timeout kills hung child cleanly on Unix
        #[cfg(unix)]
        {
            let mut slow_cmd = Command::new("/bin/sleep");
            slow_cmd.arg("10");
            let t0 = Instant::now();
            let err = run_command_with_timeout(slow_cmd, Duration::from_millis(200))
                .expect_err("sleeping subprocess must time out and be killed");
            assert!(
                err.contains("Timeout"),
                "expected timeout error message, got: {err}"
            );
            assert!(
                t0.elapsed() < Duration::from_secs(3),
                "timeout took too long: {:?}",
                t0.elapsed()
            );
        }
    }

    #[test]
    fn modal_auto_conformal_does_not_swallow_bc_error() {
        let mut doc = crate::PartDocument::empty("ModalBcGuard");
        let mut sk = hainbuch_sketch::Sketch2D::new();
        sk.add_rectangle(40.0, 0.0, 80.0, 20.0, false);
        let sk_id = doc.push_feature(
            "SkBeam",
            crate::FeatureKind::Sketch {
                plane: crate::PlaneRef::new(crate::BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        doc.push_feature(
            "Beam",
            crate::FeatureKind::ExtrudeBoss {
                sketch_id: sk_id,
                depth_mm: 20.0,
                symmetric: false,
                reverse: false,
            },
        );
        let out = doc.rebuild(0.35);
        let solid = out.solid.as_ref().expect("modal beam solid");
        let cfg = FemConfig {
            material: MaterialKind::AlloySteel42CrMo4,
            mesher: FemMesherKind::AutoConformalTet4,
            grid_resolution: 8,
            fixed_side: BoundarySide::LeftX,
            load_side: BoundarySide::RightX,
            fixed_face_ids: vec![999_999],
            load_face_ids: Vec::new(),
            force_n: [0.0, -500.0, 0.0],
            ..FemConfig::default()
        };
        let res = run_modal_analysis(solid, &out.mesh, &out.mass_props, &cfg, 3);
        assert_eq!(
            res.status,
            FemStatus::InvalidNoFixedNodes,
            "invalid boundary condition must return InvalidNoFixedNodes, got {:?}: warnings={:?}",
            res.status,
            res.warnings
        );
        assert!(
            !res.warnings
                .iter()
                .any(|w| w.contains("Fallback auf Voxel-Hex8")),
            "AutoConformalTet4 must NOT fall back to Voxel-Hex8 on BC errors, warnings={:?}",
            res.warnings
        );
    }

    #[test]
    fn v481_fem_pcg_tiny_load_converges_nan_rejected_and_underconstrained_component_pruned() {
        // 1. Static FEM PCG must converge cleanly on tiny 1e-3 N load (scale-invariant tolerance)
        let bar = BrepSolid::make_box([20.0, 40.0, 20.0], [0.0, 0.0, 0.0]).unwrap();
        let mesh = bar.tessellate(0.5, 0.3);
        let mp = bar.mass_properties();
        for mesher in [FemMesherKind::VoxelHex8, FemMesherKind::AutoConformalTet4] {
            let cfg = FemConfig {
                grid_resolution: 8,
                fixed_side: BoundarySide::BottomY,
                load_side: BoundarySide::TopY,
                force_n: [0.0, -1e-3, 0.0],
                material: MaterialKind::AlloySteel42CrMo4,
                mesher,
                ..Default::default()
            };
            let res = run_fem_analysis(&bar, &mesh, &mp, &cfg);
            assert_eq!(
                res.status,
                FemStatus::Valid,
                "1e-3 N tiny load must converge cleanly on {mesher:?}: {:?}",
                res.warnings
            );
            assert!(res.converged);
            assert!(
                res.max_von_mises_mpa.is_finite() && res.max_von_mises_mpa > 0.0,
                "expected finite positive stress on 1e-3 N load, got {}",
                res.max_von_mises_mpa
            );
        }

        // 2. NaN / Inf entries in PCG MUST be rejected cleanly (never silently converged)
        let csr_nan = vec![vec![(0, f64::NAN)]];
        let inv_diag = vec![1.0];
        let rhs_ok = vec![1.0];
        assert!(
            solve_pcg_linear(&csr_nan, &inv_diag, &rhs_ok, 1e-6, 100).is_err(),
            "NaN stiffness entry must return Err, never Converged"
        );
        let csr_ok = vec![vec![(0, 10.0)]];
        let rhs_nan = vec![f64::NAN];
        assert!(
            solve_pcg_linear(&csr_ok, &inv_diag, &rhs_nan, 1e-6, 100).is_err(),
            "NaN rhs must return Err, never Converged"
        );

        // 3. Multi-component rigid-body detection: component 0 has 3 non-collinear fixed nodes (kept),
        // component 1 has 2 collinear fixed nodes (under-constrained rotational rigid-body mode -> pruned!)
        let coords = vec![
            // Comp 0 (well-constrained triangle + apex)
            [0.0, 0.0, 0.0],
            [10.0, 0.0, 0.0],
            [0.0, 0.0, 10.0],
            [0.0, 10.0, 0.0],
            // Comp 1 (only 2 fixed nodes -> rigid-body rotation mode!)
            [50.0, 0.0, 0.0],
            [60.0, 0.0, 0.0],
            [55.0, 10.0, 0.0],
        ];
        let adj = vec![
            vec![1, 2, 3],
            vec![0, 2, 3],
            vec![0, 1, 3],
            vec![0, 1, 2],
            vec![5, 6],
            vec![4, 6],
            vec![4, 5],
        ];
        let mut fixed = vec![false; coords.len() * 3];
        for nid in [0usize, 1, 2, 4, 5] {
            fixed[3 * nid] = true;
            fixed[3 * nid + 1] = true;
            fixed[3 * nid + 2] = true;
        }
        let rep = filter_well_constrained_components(coords.len(), &coords, &adj, &fixed, 70.0);
        assert_eq!(rep.underconstrained_components, 1);
        assert!(rep.anchored_nodes[0] && rep.anchored_nodes[3]);
        assert!(!rep.anchored_nodes[4] && !rep.anchored_nodes[6]);
    }

    #[test]
    fn live_thermal_analysis_matches_1d_heat_conduction_and_validates_bcs() {
        if find_gmsh_binary().is_none() {
            return;
        }
        // 20 x 40 x 20 mm steel bar, T_cold = 20 C on BottomY, T_hot = 100 C on TopY, k = 42 W/(m*K)
        // Analytical heat flux: q = k * (100 - 20) / 0.040 m = 84,000 W/m^2
        let bar = BrepSolid::make_box([20.0, 40.0, 20.0], [0.0, 0.0, 0.0]).unwrap();
        let mesh = bar.tessellate(0.5, 0.3);
        let mp = bar.mass_properties();

        let cfg = FemConfig {
            grid_resolution: 8,
            fixed_side: BoundarySide::BottomY,
            load_side: BoundarySide::TopY,
            ..FemConfig::default()
        };
        let res = run_thermal_analysis(&bar, &mesh, &mp, &cfg, 100.0, 20.0, 42.0)
            .expect("live thermal analysis should succeed");
        assert!((res.min_temp_c - 20.0).abs() < 1e-3);
        assert!((res.max_temp_c - 100.0).abs() < 1e-3);
        assert!(
            (res.max_heat_flux_w_m2 - 84_000.0).abs() / 84_000.0 < 0.05,
            "Expected ~84,000 W/m^2, got {:.1}",
            res.max_heat_flux_w_m2
        );

        // Identical cold/hot sides must be rejected rather than silently solving isothermal
        let same_side_cfg = FemConfig {
            fixed_side: BoundarySide::BottomY,
            load_side: BoundarySide::BottomY,
            ..cfg.clone()
        };
        assert!(run_thermal_analysis(&bar, &mesh, &mp, &same_side_cfg, 100.0, 20.0, 42.0).is_err());

        // Explicit B-Rep face IDs (BottomY face vs TopY face) must work identically
        let bot_fid = mesh
            .faces
            .iter()
            .find(|f| (f64::from(f.centroid[1]) - mp.bbox_min[1]).abs() < 0.5)
            .expect("bottom face")
            .id;
        let top_fid = mesh
            .faces
            .iter()
            .find(|f| (f64::from(f.centroid[1]) - mp.bbox_max[1]).abs() < 0.5)
            .expect("top face")
            .id;
        let face_cfg = FemConfig {
            fixed_side: BoundarySide::LeftX,
            load_side: BoundarySide::LeftX, // overridden by explicit face IDs
            fixed_face_ids: vec![bot_fid],
            load_face_ids: vec![top_fid],
            ..cfg
        };
        let face_res = run_thermal_analysis(&bar, &mesh, &mp, &face_cfg, 100.0, 20.0, 42.0)
            .expect("thermal with explicit face_ids should succeed");
        assert!((face_res.max_heat_flux_w_m2 - 84_000.0).abs() / 84_000.0 < 0.05);
    }

    #[test]
    fn live_buckling_analysis_computes_positive_critical_load_and_guards_inputs() {
        if find_gmsh_binary().is_none() {
            return;
        }
        // Slender 10 x 80 x 10 mm steel column clamped at BottomY, compressed along -Y at TopY
        let col = BrepSolid::make_box([10.0, 80.0, 10.0], [0.0, 0.0, 0.0]).unwrap();
        let mesh = col.tessellate(0.5, 0.3);
        let mp = col.mass_properties();

        let cfg = FemConfig {
            grid_resolution: 8,
            fixed_side: BoundarySide::BottomY,
            load_side: BoundarySide::TopY,
            force_n: [0.0, -10_000.0, 0.0],
            ..FemConfig::default()
        };
        let res = run_buckling_analysis(&col, &mesh, &mp, &cfg, 2)
            .expect("live buckling analysis should succeed");
        assert!(res.critical_load_factor.is_finite() && res.critical_load_factor > 0.0);
        assert!(!res.modes.is_empty());

        // Non-finite force_n must be rejected explicitly
        let bad_force_cfg = FemConfig {
            force_n: [f64::NAN, -10_000.0, 0.0],
            ..cfg.clone()
        };
        assert!(run_buckling_analysis(&col, &mesh, &mp, &bad_force_cfg, 1).is_err());

        // Overlapping fixed & load sides must be rejected cleanly
        let overlap_cfg = FemConfig {
            fixed_side: BoundarySide::BottomY,
            load_side: BoundarySide::BottomY,
            ..cfg
        };
        assert!(run_buckling_analysis(&col, &mesh, &mp, &overlap_cfg, 1).is_err());
    }

    #[test]
    fn v15_cooperative_cancellation_tnp_boundary_refs_and_adaptive_convergence() {
        // 1. Subprocess cancellation terminates sleeping child in < 500 ms (zero zombie PIDs)
        #[cfg(unix)]
        {
            let ctx = crate::job::JobContext::new();
            let cancel_handle = ctx.clone();
            std::thread::spawn(move || {
                std::thread::sleep(Duration::from_millis(60));
                cancel_handle.cancel();
            });
            let mut slow = Command::new("/bin/sleep");
            slow.arg("30");
            let t0 = Instant::now();
            let err = run_command_with_timeout_ctx(slow, Duration::from_secs(10), &ctx)
                .expect_err("cancelled subprocess must terminate immediately");
            assert!(
                err.contains("CANCELLED"),
                "expected CANCELLED error, got: {err}"
            );
            assert!(
                t0.elapsed() < Duration::from_secs(2),
                "cancellation took too long: {:?}",
                t0.elapsed()
            );
        }

        // 2. Persistent TNP BoundaryReference survives upstream geometry change AND blocks on broken/split faces
        let mut doc = crate::PartDocument::empty("TnpFemBoundary");
        let mut sk = hainbuch_sketch::Sketch2D::new();
        sk.add_rectangle(50.0, 0.0, 100.0, 20.0, false);
        let sk_id = doc.push_feature(
            "SkBase",
            crate::FeatureKind::Sketch {
                plane: crate::PlaneRef::new(crate::BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        doc.push_feature(
            "BaseBar",
            crate::FeatureKind::ExtrudeBoss {
                sketch_id: sk_id,
                depth_mm: 20.0,
                symmetric: false,
                reverse: false,
            },
        );
        let out1 = doc.rebuild(0.35);
        let left_fid = out1
            .mesh
            .faces
            .iter()
            .find(|f| f.is_planar && f.normal[0] < -0.95)
            .expect("left face")
            .id;
        let right_fid = out1
            .mesh
            .faces
            .iter()
            .find(|f| f.is_planar && f.normal[0] > 0.95)
            .expect("right face")
            .id;
        let fixed_ref =
            BoundaryReference::capture_from_mesh(left_fid, &out1.mesh, Some(&out1.tnp_registry))
                .expect("capture fixed ref");
        let load_ref =
            BoundaryReference::capture_from_mesh(right_fid, &out1.mesh, Some(&out1.tnp_registry))
                .expect("capture load ref");
        assert!(fixed_ref.topology_key.is_some());
        assert!(load_ref.topology_key.is_some());

        // Add a through-hole in the middle of the bar (shifts face IDs across the whole B-Rep!)
        let mut sk_hole = hainbuch_sketch::Sketch2D::new();
        sk_hole.add_circle(50.0, 0.0, 4.0, false);
        let sk_h_id = doc.push_feature(
            "SkHole",
            crate::FeatureKind::Sketch {
                plane: crate::PlaneRef::new(crate::BasePlane::Top, 20.0),
                plane_feature_id: None,
                sketch: sk_hole,
            },
        );
        doc.push_feature(
            "MidHole",
            crate::FeatureKind::ExtrudeCut {
                sketch_id: sk_h_id,
                depth_mm: 25.0,
                symmetric: false,
                through_all: true,
                reverse: true,
            },
        );
        let out2 = doc.rebuild(0.35);
        let solid2 = out2.solid.as_ref().expect("holed bar solid");
        let tnp_cfg = FemConfig {
            grid_resolution: 6,
            fixed_side: BoundarySide::BottomY, // intentionally wrong side; fixed_refs must govern!
            load_side: BoundarySide::BottomY,
            fixed_refs: vec![fixed_ref],
            load_refs: vec![load_ref],
            force_n: [0.0, -500.0, 0.0],
            mesher: FemMesherKind::VoxelHex8,
            ..FemConfig::default()
        };
        let fem_ok = run_fem_analysis_with_tnp(
            solid2,
            &out2.mesh,
            &out2.mass_props,
            &tnp_cfg,
            Some(&out2.tnp_registry),
            &crate::job::JobContext::new(),
        );
        assert_eq!(
            fem_ok.status,
            FemStatus::Valid,
            "TNP BoundaryReference must resolve cleanly after hole cut: {:?}",
            fem_ok.errors
        );
        assert!(fem_ok.strain_energy_mj > 0.0);

        // Deleted/missing TNP face reference MUST block FEM with InvalidBoundaryReference
        let mut broken_cfg = tnp_cfg.clone();
        broken_cfg.fixed_refs[0].topology_key = Some(crate::tnp::TnpFaceKey {
            feature_id: 9999,
            role: crate::tnp::TnpRole::Side,
            local_index: 99,
            split_index: 0,
        });
        let fem_blocked = run_fem_analysis_with_tnp(
            solid2,
            &out2.mesh,
            &out2.mass_props,
            &broken_cfg,
            Some(&out2.tnp_registry),
            &crate::job::JobContext::new(),
        );
        assert_eq!(fem_blocked.status, FemStatus::InvalidBoundaryReference);
        assert!(!fem_blocked.converged);

        // 3. Adaptive mesh convergence honors immediate cancellation & converges on simple bar
        let pre_cancelled = crate::job::JobContext::new();
        pre_cancelled.cancel();
        let ac_cancel = run_adaptive_mesh_convergence(
            solid2,
            &out2.mesh,
            &out2.mass_props,
            &tnp_cfg,
            &AdaptiveConvergenceConfig::default(),
            Some(&out2.tnp_registry),
            &pre_cancelled,
        );
        assert_eq!(ac_cancel.verdict, ConvergenceVerdict::Cancelled);

        let bar = BrepSolid::make_box([60.0, 15.0, 15.0], [0.0, 0.0, 0.0]).unwrap();
        let bar_mesh = bar.tessellate(0.5, 0.3);
        let bar_mp = bar.mass_properties();
        let ac_cfg = AdaptiveConvergenceConfig {
            start_resolution: 5,
            max_resolution: 11,
            resolution_step: 3,
            max_dofs: 30_000,
            target_disp_rel_pct: 15.0,
            target_energy_rel_pct: 15.0,
            target_stress_rel_pct: 25.0,
            probe_points_mm: vec![[30.0, 7.5, 7.5]],
            ..AdaptiveConvergenceConfig::default()
        };
        let ac_fem_cfg = FemConfig {
            fixed_side: BoundarySide::LeftX,
            load_side: BoundarySide::RightX,
            force_n: [1000.0, 0.0, 0.0],
            mesher: FemMesherKind::VoxelHex8,
            ..FemConfig::default()
        };
        let ac_rep = run_adaptive_mesh_convergence(
            &bar,
            &bar_mesh,
            &bar_mp,
            &ac_fem_cfg,
            &ac_cfg,
            None,
            &crate::job::JobContext::new(),
        );
        assert!(
            matches!(
                ac_rep.verdict,
                ConvergenceVerdict::Converged | ConvergenceVerdict::StressSingularityDetected
            ),
            "Adaptive convergence on tensile bar should converge or flag singularity: {:?}, warnings={:?}, disc={:?}, probes={:?}",
            ac_rep.summary_de,
            ac_rep.warnings,
            ac_rep.discretization_estimate,
            ac_rep.steps.iter().map(|s| &s.probe_von_mises_mpa).collect::<Vec<_>>()
        );
        assert!(ac_rep.steps.len() >= 2);
        assert!(ac_rep.steps[0].strain_energy_mj > 0.0);
    }

    #[test]
    fn repro_v19_7_adaptive_brep_face_bcs_with_volume_probes() {
        // Reproduces P0 #2: adaptive mesh convergence with explicit B-Rep face_ids + interior
        // 3D probe_points_mm previously pushed probes onto eval_mesh.positions, breaking
        // `vert_face_ids.len() == positions.len()` -> `InvalidNoFixedNodes`, and breaking
        // `has_floating_origin_local()`.
        for &offset_x in &[0.0_f64, 250_000.0_f64] {
            let bar = BrepSolid::make_box([60.0, 15.0, 15.0], [offset_x, 0.0, 0.0]).unwrap();
            let mesh = bar.tessellate(0.5, 0.3);
            let mp = bar.mass_properties();
            let left_fid = mesh
                .faces
                .iter()
                .find(|f| f.is_planar && f.normal[0] < -0.95)
                .expect("left planar face")
                .id;
            let right_fid = mesh
                .faces
                .iter()
                .find(|f| f.is_planar && f.normal[0] > 0.95)
                .expect("right planar face")
                .id;
            let cfg = FemConfig {
                fixed_side: BoundarySide::BottomY, // intentionally wrong; fixed_face_ids must govern
                load_side: BoundarySide::BottomY,
                fixed_face_ids: vec![left_fid],
                load_face_ids: vec![right_fid],
                force_n: [1000.0, 0.0, 0.0],
                mesher: FemMesherKind::VoxelHex8,
                ..FemConfig::default()
            };
            let acfg = AdaptiveConvergenceConfig {
                start_resolution: 5,
                max_resolution: 9,
                resolution_step: 2,
                target_disp_rel_pct: 20.0,
                target_energy_rel_pct: 20.0,
                target_stress_rel_pct: 25.0,
                require_3grid_richardson: false,
                probe_points_mm: vec![[offset_x + 30.0, 7.5, 7.5]],
                ..AdaptiveConvergenceConfig::default()
            };
            let rep = run_adaptive_mesh_convergence(
                &bar,
                &mesh,
                &mp,
                &cfg,
                &acfg,
                None,
                &crate::job::JobContext::new(),
            );
            assert_ne!(
                rep.verdict,
                ConvergenceVerdict::Failed,
                "Adaptive convergence with B-Rep face BCs + probes at offset_x={offset_x} must NOT fail: {} / {:?}",
                rep.summary_de,
                rep.warnings
            );
            let probe_val = rep.steps[0].probe_von_mises_mpa[0]
                .expect("valid interior probe stress must be evaluated");
            // Uniaxial tension: F = 1000 N, A = 15 * 15 = 225 mm^2 -> sigma = 4.444 MPa
            assert!(
                (probe_val - (1000.0 / 225.0)).abs() < 1.0,
                "Expected interior probe von Mises ~4.44 MPa at offset_x={offset_x}, got {probe_val}"
            );
            let final_res = rep.final_result.as_ref().expect("final result");
            assert_eq!(final_res.vertex_von_mises_mpa.len(), mesh.positions.len());
            assert!(final_res.verify_integrity());
        }

        // Also verify Conformal Tet4 & Tet10 volume barycentric probe evaluation with B-Rep face BCs
        if find_gmsh_binary().is_some() {
            let bar = BrepSolid::make_box([60.0, 15.0, 15.0], [0.0, 0.0, 0.0]).unwrap();
            let mesh = bar.tessellate(0.5, 0.3);
            let mp = bar.mass_properties();
            let left_fid = mesh
                .faces
                .iter()
                .find(|f| f.is_planar && f.normal[0] < -0.95)
                .unwrap()
                .id;
            let right_fid = mesh
                .faces
                .iter()
                .find(|f| f.is_planar && f.normal[0] > 0.95)
                .unwrap()
                .id;
            for mesher in [
                FemMesherKind::ConformalTet4Gmsh,
                FemMesherKind::ConformalTet10Gmsh,
            ] {
                let cfg = FemConfig {
                    fixed_side: BoundarySide::BottomY,
                    load_side: BoundarySide::BottomY,
                    fixed_face_ids: vec![left_fid],
                    load_face_ids: vec![right_fid],
                    force_n: [1000.0, 0.0, 0.0],
                    mesher,
                    ..FemConfig::default()
                };
                let acfg = AdaptiveConvergenceConfig {
                    start_resolution: 5,
                    max_resolution: 7,
                    resolution_step: 2,
                    target_disp_rel_pct: 25.0,
                    target_energy_rel_pct: 25.0,
                    target_stress_rel_pct: 30.0,
                    require_3grid_richardson: false,
                    probe_points_mm: vec![[30.0, 7.5, 7.5]],
                    ..AdaptiveConvergenceConfig::default()
                };
                let rep = run_adaptive_mesh_convergence(
                    &bar,
                    &mesh,
                    &mp,
                    &cfg,
                    &acfg,
                    None,
                    &crate::job::JobContext::new(),
                );
                assert_ne!(
                    rep.verdict,
                    ConvergenceVerdict::Failed,
                    "Adaptive convergence ({mesher:?}) with B-Rep face BCs + 3D probe failed: {}",
                    rep.summary_de
                );
                let p_vm =
                    rep.steps[0].probe_von_mises_mpa[0].expect("interior probe stress on tet mesh");
                assert!(
                    (p_vm - (1000.0 / 225.0)).abs() < 1.2,
                    "Expected ~4.44 MPa on {mesher:?} interior probe, got {p_vm}"
                );
            }
        }
    }

    #[test]
    fn repro_v19_7_same_mass_properties_foreign_mesh_rejected_at_0m_and_250m() {
        // Reproduces P0 #5: two 20x20x20 cubes with centered Ø8 through-hole along X vs Z have
        // IDENTICAL MassProperties (volume, surface area, CoM, bbox, num_faces, num_edges, num_solids).
        // Pairing solid_X with mesh_Z MUST fail closed in capture_fem_model_binding_from_parts
        // and FemSolveSnapshot::capture_from_parts at BOTH 0 m and 250 m!
        for &offset_x in &[0.0_f64, 250_000.0_f64] {
            let cube = BrepSolid::make_box([20.0, 20.0, 20.0], [offset_x, 0.0, 0.0]).unwrap();
            let hole_x =
                BrepSolid::make_cylinder(4.0, 24.0, [offset_x - 2.0, 10.0, 10.0], [1.0, 0.0, 0.0])
                    .unwrap();
            let hole_z =
                BrepSolid::make_cylinder(4.0, 24.0, [offset_x + 10.0, 10.0, -2.0], [0.0, 0.0, 1.0])
                    .unwrap();
            let solid_x = cube.cut(&hole_x).unwrap();
            let solid_z = cube.cut(&hole_z).unwrap();

            let mesh_x = solid_x.tessellate(0.25, 0.35);
            let mesh_z = solid_z.tessellate(0.25, 0.35);
            let mp_x = solid_x.mass_properties();
            let mp_z = solid_z.mass_properties();

            // Confirm identical MassProperties precondition
            assert_eq!(mp_x.num_faces, mp_z.num_faces);
            assert_eq!(mp_x.num_edges, mp_z.num_edges);
            assert_eq!(mp_x.num_solids, mp_z.num_solids);
            assert!((mp_x.volume_mm3 - mp_z.volume_mm3).abs() < 1e-3);
            assert!((mp_x.surface_area_mm2 - mp_z.surface_area_mm2).abs() < 1e-3);

            let doc = crate::document::PartDocument::empty("SameMassPropsCube");
            let reg = crate::tnp::TnpRegistry::new();

            // Genuine matched pair MUST succeed quickly
            let t_chk = Instant::now();
            assert!(
                verify_solid_matches_mesh_and_mass_props(&solid_x, &mesh_x, &mp_x).is_ok(),
                "verify_solid_matches_mesh_and_mass_props must succeed on matched pair at offset_x={offset_x}"
            );
            let chk_ms = t_chk.elapsed().as_secs_f64() * 1000.0;
            eprintln!(
                "verify_solid_matches_mesh_and_mass_props (cube+hole, offset_x={offset_x}): {chk_ms:.3} ms"
            );
            assert!(
                capture_fem_model_binding_from_parts(
                    &doc,
                    false,
                    &[],
                    &solid_x,
                    &mesh_x,
                    &mp_x,
                    &reg
                )
                .is_ok(),
                "Genuine matched (solid_X, mesh_X) at offset_x={offset_x} must succeed"
            );
            assert!(
                FemSolveSnapshot::capture_from_parts(
                    &doc,
                    false,
                    &[],
                    &solid_x,
                    Arc::new(mesh_x.clone()),
                    mp_x,
                    reg.clone(),
                )
                .is_ok(),
                "Genuine matched FemSolveSnapshot at offset_x={offset_x} must succeed"
            );

            // Foreign mesh_Z paired with solid_X (despite identical MassProperties!) MUST FAIL CLOSED!
            assert!(
                capture_fem_model_binding_from_parts(
                    &doc, false, &[], &solid_x, &mesh_z, &mp_x, &reg
                )
                .is_err(),
                "Foreign mesh_Z with identical MassProperties at offset_x={offset_x} MUST be rejected by capture_fem_model_binding_from_parts"
            );
            assert!(
                FemSolveSnapshot::capture_from_parts(
                    &doc,
                    false,
                    &[],
                    &solid_x,
                    Arc::new(mesh_z.clone()),
                    mp_x,
                    reg.clone(),
                )
                .is_err(),
                "Foreign mesh_Z with identical MassProperties at offset_x={offset_x} MUST be rejected by FemSolveSnapshot::capture_from_parts"
            );

            // Spoofed mesh: valid solid_X face table paired with foreign mesh_Z triangles/vertices MUST ALSO FAIL CLOSED!
            let mut spoofed_mesh = mesh_z.clone();
            spoofed_mesh.faces = mesh_x.faces.clone();
            assert!(
                capture_fem_model_binding_from_parts(
                    &doc,
                    false,
                    &[],
                    &solid_x,
                    &spoofed_mesh,
                    &mp_x,
                    &reg,
                )
                .is_err(),
                "Spoofed mesh with solid_X faces metadata but mesh_Z triangles at offset_x={offset_x} MUST fail closed"
            );
        }
    }

    #[test]
    fn repro_v19_7_gci_order_clamping_and_verification_pillars_bounds() {
        // 1. Inflated observed order p_obs = 8.0 on Tet10 (formal_p = 2.0) MUST clamp p_eff = 2.0
        //    in GCI calculation so uncertainty cannot collapse toward zero.
        let r12 = 1.20_f64;
        let r23 = 1.25_f64;
        let h3 = 1.0_f64;
        let h2 = h3 * r23;
        let h1 = h2 * r12;
        let mk = |h: f64, n: usize| AdaptiveConvergenceStep {
            grid_resolution: 8,
            num_elements: n,
            num_dofs: n * 3,
            characteristic_h_mm: Some(h),
            max_displacement_mm: 10.0 - 0.05 * h.powf(8.0),
            strain_energy_mj: 50.0 - 0.25 * h.powf(8.0),
            max_von_mises_mpa: 100.0,
            probe_von_mises_mpa: Vec::new(),
            disp_delta_pct: None,
            energy_delta_pct: None,
            stress_delta_pct: None,
            equilibrium_error_rel: 1e-9,
            elapsed_ms: 1.0,
        };
        let steps = vec![mk(h1, 500), mk(h2, 1_000), mk(h3, 2_000)];
        let est = compute_richardson_gci(&steps, FemMesherKind::ConformalTet10Gmsh)
            .expect("high-order GCI");
        assert!(
            (est.observed_order_disp - 8.0).abs() < 0.05,
            "observed_order_disp should still report true solved p_obs ~ 8.0, got {}",
            est.observed_order_disp
        );
        let f2 = steps[1].max_displacement_mm;
        let f3 = steps[2].max_displacement_mm;
        let rel23_pct = ((f3 - f2).abs() / f3.abs()) * 100.0;
        let expected_clamped_gci = 3.0 * rel23_pct / (r23.powf(2.0) - 1.0);
        assert!(
            est.gci_disp_fine_pct >= expected_clamped_gci - 1e-6,
            "Inflated p_obs=8.0 MUST clamp p_eff=min(p_obs, formal_p=2.0) in GCI: expected >= {expected_clamped_gci:.4}%, got {:.4}%",
            est.gci_disp_fine_pct
        );

        // 2. verification_pillars() MUST fail discretization_gci_verified on excessive (> 15%) or NaN/Inf GCI
        let bar = BrepSolid::make_box([20.0, 20.0, 20.0], [0.0; 3]).unwrap();
        let mesh = bar.tessellate(0.5, 0.3);
        let mp = bar.mass_properties();
        let res = run_fem_analysis(
            &bar,
            &mesh,
            &mp,
            &FemConfig {
                mesher: FemMesherKind::VoxelHex8,
                grid_resolution: 5,
                force_n: [0.0, -200.0, 0.0],
                ..FemConfig::default()
            },
        );
        for bad_gci_val in [250.0_f64, f64::NAN, f64::INFINITY, -1.0_f64] {
            let mut bad_est = est.clone();
            bad_est.gci_disp_fine_pct = bad_gci_val;
            let pillars = res.verification_pillars(None, Some(&bad_est));
            assert_eq!(
                pillars.discretization_gci_verified,
                Some(false),
                "verification_pillars MUST reject GCI={bad_gci_val:?}"
            );
        }
    }

    #[test]
    fn repro_v19_7_tet10_zz_stress_error_is_genuine_nonzero_on_bending() {
        if find_gmsh_binary().is_none() {
            return;
        }
        let beam = BrepSolid::make_box([100.0, 20.0, 20.0], [0.0; 3]).unwrap();
        let mesh = beam.tessellate(0.5, 0.35);
        let mp = beam.mass_properties();
        let res = run_fem_analysis(
            &beam,
            &mesh,
            &mp,
            &FemConfig {
                mesher: FemMesherKind::ConformalTet10Gmsh,
                grid_resolution: 6,
                fixed_side: BoundarySide::LeftX,
                load_side: BoundarySide::RightX,
                force_n: [0.0, -1000.0, 0.0],
                ..FemConfig::default()
            },
        );
        assert_eq!(res.status, FemStatus::Valid);
        let q = res.quality.as_ref().expect("Tet10 quality report");
        assert!(
            q.zz_stress_error_pct.is_finite() && q.zz_stress_error_pct > 0.05,
            "Coarse Tet10 bending MUST report genuine non-zero ZZ stress error (not fake 0.00% from empty slice!), got {:.4}%",
            q.zz_stress_error_pct
        );
    }

    #[test]
    fn repro_v19_7_voxel_hex8_floating_origin_world_position_f64() {
        // At 250,000 mm (250 m), f32 ULP is 0.015625 mm. On a fine 2x4x2 mm part (or a 20x40x20 mm
        // cantilever where f32 positions are quantized/perturbed while local_positions+origin_offset_mm
        // hold exact f64 coords), Voxel Hex8 MUST map stresses via `mesh.world_position_f64()`.
        let offset = 250_000.0_f64;
        let bar = BrepSolid::make_box([20.0, 40.0, 20.0], [offset, 0.0, 0.0]).unwrap();
        let mut mesh = bar.tessellate(0.5, 0.3);
        let mp = bar.mass_properties();
        assert!(mesh.has_floating_origin_local());
        // Corrupt ONLY the legacy f32 `mesh.positions` by +50 mm while keeping exact floating-origin
        // `origin_offset_mm + local_positions` intact: if Voxel Hex8 wrongly reads raw `mesh.positions`
        // instead of `world_position_f64`, every vertex misses the [offset, offset+20] grid and
        // triggers fallback_vertex_count == mesh.positions.len()!
        for p in &mut mesh.positions {
            p[0] += 50.0;
        }
        let res = run_fem_analysis(
            &bar,
            &mesh,
            &mp,
            &FemConfig {
                mesher: FemMesherKind::VoxelHex8,
                grid_resolution: 6,
                fixed_side: BoundarySide::BottomY,
                load_side: BoundarySide::TopY,
                force_n: [0.0, -40_000.0, 0.0],
                ..FemConfig::default()
            },
        );
        assert_eq!(res.status, FemStatus::Valid, "errors={:?}", res.errors);
        assert_eq!(
            res.fallback_vertex_count, 0,
            "Voxel Hex8 vertex mapping MUST use world_position_f64() rather than raw f32 mesh.positions"
        );
        let max_v_vm = res
            .vertex_von_mises_mpa
            .iter()
            .copied()
            .fold(0.0_f32, f32::max);
        assert!(
            (f64::from(max_v_vm) - 100.0).abs() < 10.0,
            "Expected ~100 MPa uniaxial compression on 20x20 cross-section at 250 m, got {max_v_vm}"
        );
    }

    #[test]
    fn repro_v19_7_negative_strain_energy_and_ln_r_singularity_and_volume_probe_bounds() {
        // 1. Signed strain energy must NEVER mask negative work behind `.abs()`
        let rhs = [1000.0, 0.0, 0.0];
        let u_bad = [-0.25, 0.0, 0.0];
        let u_neg = compute_signed_strain_energy_mj(&rhs, &u_bad);
        assert!(
            u_neg < 0.0 && (u_neg + 125.0).abs() < 1e-12,
            "Negative strain energy must remain signed (-125.0 mJ), got {u_neg}"
        );

        let bar = BrepSolid::make_box([20.0, 20.0, 20.0], [0.0; 3]).unwrap();
        let mesh = bar.tessellate(0.5, 0.3);
        let mp = bar.mass_properties();
        let mut fem_neg = run_fem_analysis(
            &bar,
            &mesh,
            &mp,
            &FemConfig {
                mesher: FemMesherKind::VoxelHex8,
                grid_resolution: 5,
                force_n: [0.0, -200.0, 0.0],
                ..FemConfig::default()
            },
        );
        assert_eq!(fem_neg.status, FemStatus::Valid);
        assert!(fem_neg.verify_numerical_invariants().valid);

        fem_neg.strain_energy_mj = -10.0;
        let inv_neg = fem_neg.verify_numerical_invariants();
        assert!(!inv_neg.valid && !inv_neg.strain_energy_ok);
        let (md_neg, _) = fem_neg.generate_nachweis_report("NegEnergy", "42CrMo4");
        assert!(
            !md_neg.contains("BESTANDEN"),
            "Nachweis report must block BESTANDEN when numerical invariants fail:\n{md_neg}"
        );

        fem_neg.strain_energy_mj = 0.0;
        assert!(
            !fem_neg.verify_numerical_invariants().strain_energy_ok,
            "Zero strain energy must fail SPD numerical invariants"
        );

        // 2. Singularity detection normalized by ln(r):
        //    Williams corner singularity sigma(h) = 100 * h^(-0.45) at small r = 1.1:
        //    raw sd is only 4.38% (< 5% target_stress!), yet alpha_23 = 0.45 and slope grows -> MUST detect!
        let h0 = 1.21_f64;
        let h1 = 1.10_f64;
        let h2 = 1.00_f64;
        let s0 = 100.0 * h0.powf(-0.45);
        let s1 = 100.0 * h1.powf(-0.45);
        let s2 = 100.0 * h2.powf(-0.45);
        let hit = detect_stress_singularity_ln_r(s0, s1, s2, h0 / h1, h1 / h2, 5.0)
            .expect("Williams singularity at r=1.1 MUST be detected via ln(r) normalization");
        assert!(
            (hit.0 - 0.45).abs() < 1e-3 && hit.1,
            "Expected diverging power-law singularity alpha~0.45, got {hit:?}"
        );

        // Smooth convergent stress sigma(h) = 100 - 2*h^2 MUST NOT trigger singularity!
        let sc0 = 100.0 - 2.0 * 16.0;
        let sc1 = 100.0 - 2.0 * 4.0;
        let sc2 = 100.0 - 2.0 * 1.0;
        assert!(
            detect_stress_singularity_ln_r(sc0, sc1, sc2, 2.0, 2.0, 5.0).is_none(),
            "Smooth convergent stress sequence must NOT be misclassified as a singularity"
        );

        // 3. Direct f64 Tet4/Tet10 volume probe barycentric interpolation accuracy + out-of-volume rejection
        let tet4_nodes = [
            [250_000.0, 0.0, 0.0],
            [250_010.0, 0.0, 0.0],
            [250_000.0, 10.0, 0.0],
            [250_000.0, 0.0, 10.0],
        ];
        let tet4_conn = [[0, 1, 2, 3]];
        // Linear uniaxial stress field sigma_xx(x) = 10 * (x - 250_000) MPa -> at x=250_002.5, sigma_xx = 25 MPa
        let tet4_sig = [
            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            [100.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        ];
        let probe_res = eval_probes_on_tet4_volume(
            &[
                Some([250_002.5, 2.5, 2.5]),   // exact interior point
                Some([250_050.0, 50.0, 50.0]), // far outside volume -> MUST be None
            ],
            &tet4_nodes,
            &tet4_conn,
            &tet4_sig,
            10.0,
            1.0,
        );
        let vm_in = probe_res[0].expect("interior probe at 250 m");
        assert!(
            (vm_in - 25.0).abs() < 1e-9,
            "Exact f64 Tet4 barycentric probe at 250 m expected 25.0 MPa, got {vm_in}"
        );
        assert!(
            probe_res[1].is_none(),
            "Out-of-volume Tet4 probe must return None, got {:?}",
            probe_res[1]
        );

        // 4. Direct f64 Tet10 quadratic isoparametric volume probe interpolation at 250 m + out-of-volume rejection
        //    Quadratic uniaxial stress field sigma_xx(x) = (x - 250_000)^2 MPa on [0..10]^3 corner tet:
        //    at x = 250_002.5 (r = 0.25), exact sigma_xx = 6.25 MPa!
        let tet10_nodes = [
            [250_000.0, 0.0, 0.0],
            [250_010.0, 0.0, 0.0],
            [250_000.0, 10.0, 0.0],
            [250_000.0, 0.0, 10.0],
            [250_005.0, 0.0, 0.0], // 4=(0,1)
            [250_005.0, 5.0, 0.0], // 5=(1,2)
            [250_000.0, 5.0, 0.0], // 6=(0,2)
            [250_000.0, 0.0, 5.0], // 7=(0,3)
            [250_000.0, 5.0, 5.0], // 8=(2,3)
            [250_005.0, 0.0, 5.0], // 9=(1,3)
        ];
        let tet10_conn = [[0, 1, 2, 3, 4, 5, 6, 7, 8, 9]];
        let tet10_sig: [[f64; 6]; 10] = tet10_nodes.map(|p| {
            let dx = p[0] - 250_000.0;
            [dx * dx, 0.0, 0.0, 0.0, 0.0, 0.0]
        });
        let probe10_res = eval_probes_on_tet10_volume(
            &[Some([250_002.5, 2.5, 2.5]), Some([250_050.0, 50.0, 50.0])],
            &tet10_nodes,
            &tet10_conn,
            &tet10_sig,
            10.0,
            1.0,
        );
        let vm10_in = probe10_res[0].expect("interior Tet10 probe at 250 m");
        assert!(
            (vm10_in - 6.25).abs() < 1e-8,
            "Exact f64 quadratic Tet10 probe at 250 m expected 6.25 MPa, got {vm10_in}"
        );
        assert!(
            probe10_res[1].is_none(),
            "Out-of-volume Tet10 probe must return None, got {:?}",
            probe10_res[1]
        );
    }

    fn build_gt_96_face_flange() -> BrepSolid {
        // 240x240x16 mm precision mounting plate with 10x11 = 110 through-holes -> 116 B-Rep faces (> 96 cap!)
        let plate = BrepSolid::make_box([240.0, 16.0, 240.0], [-120.0, 0.0, -120.0]).unwrap();
        let mut holes = Vec::with_capacity(110);
        for ix in 0..10 {
            for iz in 0..11 {
                let cx = -99.0 + (ix as f64) * 22.0;
                let cz = -100.0 + (iz as f64) * 20.0;
                // Slightly smaller radius on the last 16 holes so their face areas strictly rank > 96
                let r = if ix * 11 + iz >= 94 { 2.0 } else { 4.0 };
                let h = BrepSolid::make_cylinder(r, 24.0, [cx, -4.0, cz], [0.0, 1.0, 0.0]).unwrap();
                holes.push(h);
            }
        }
        let refs: Vec<&BrepSolid> = holes.iter().collect();
        plate.cut_many(&refs).unwrap()
    }

    fn mutate_vertex_world_f64(mesh: &mut RenderMesh, vi: usize, delta: [f64; 3]) {
        if mesh.has_floating_origin_local() {
            mesh.local_positions[vi][0] += delta[0] as f32;
            mesh.local_positions[vi][1] += delta[1] as f32;
            mesh.local_positions[vi][2] += delta[2] as f32;
        }
        mesh.positions[vi][0] += delta[0] as f32;
        mesh.positions[vi][1] += delta[1] as f32;
        mesh.positions[vi][2] += delta[2] as f32;
    }

    #[test]
    fn repro_v19_8_1_gt_96_face_tampering_above_96_rejected() {
        let solid = build_gt_96_face_flange();
        let mesh = solid.tessellate(0.5, 0.35);
        let mp = solid.mass_properties();
        assert!(
            mp.num_faces >= 110,
            "Expected >= 110 faces on multi-hole flange, got {}",
            mp.num_faces
        );

        let t0 = Instant::now();
        verify_solid_matches_mesh_and_mass_props(&solid, &mesh, &mp)
            .expect("genuine >96-face flange must pass");
        let ok_ms = t0.elapsed().as_secs_f64() * 1000.0;
        eprintln!(
            "[repro >96-face] faces={} verts={} tris={} genuine_check={ok_ms:.3} ms",
            mp.num_faces,
            mesh.positions.len(),
            mesh.indices.len() / 3
        );

        // Sort faces descending by area_mm2 and pick a face strictly ranked > 96 (rank #105)
        let mut by_area: Vec<(u32, f64)> = mesh.faces.iter().map(|f| (f.id, f.area_mm2)).collect();
        by_area.sort_unstable_by(|a, b| b.1.total_cmp(&a.1));
        let (target_fid, target_area) = by_area[104];
        eprintln!(
            "[repro >96-face] tampering ONLY rank #105 face_id={target_fid} (area={target_area:.2} mm^2)"
        );

        // Attack A: Perturb all vertices belonging ONLY to face ranked #105 by +1.5 mm in X (still strictly inside plate bbox!)
        let mut tampered_vert = mesh.clone();
        let mut moved = 0usize;
        for vi in 0..tampered_vert.positions.len() {
            if tampered_vert.vert_face_ids[vi] == target_fid {
                mutate_vertex_world_f64(&mut tampered_vert, vi, [1.5, 0.0, 0.0]);
                moved += 1;
            }
        }
        assert!(moved > 0, "Target face #{target_fid} must have vertices");
        let res_a = verify_solid_matches_mesh_and_mass_props(&solid, &tampered_vert, &mp);
        assert!(
            res_a.is_err(),
            "Tampering vertices ONLY on face ranked > 96 (fid={target_fid}, moved={moved}) MUST be rejected!"
        );

        let doc = crate::document::PartDocument::empty("Flange116");
        let reg = crate::tnp::TnpRegistry::new();
        assert!(
            capture_fem_model_binding_from_parts(
                &doc,
                false,
                &[],
                &solid,
                &tampered_vert,
                &mp,
                &reg
            )
            .is_err(),
            "capture_fem_model_binding_from_parts MUST reject >96-face tampering"
        );
        assert!(
            FemSolveSnapshot::capture_from_parts(
                &doc,
                false,
                &[],
                &solid,
                Arc::new(tampered_vert),
                mp,
                reg,
            )
            .is_err(),
            "FemSolveSnapshot::capture_from_parts MUST reject >96-face tampering"
        );

        // Attack B: Delete ALL triangles belonging ONLY to face ranked #105
        let mut deleted_face_tris = mesh.clone();
        let mut kept = Vec::with_capacity(deleted_face_tris.indices.len());
        let mut dropped = 0usize;
        for tri in deleted_face_tris.indices.as_chunks::<3>().0 {
            let fid0 = deleted_face_tris.vert_face_ids[tri[0] as usize];
            if fid0 == target_fid {
                dropped += 1;
            } else {
                kept.extend_from_slice(tri);
            }
        }
        assert!(dropped > 0);
        deleted_face_tris.indices = kept;
        assert!(
            verify_solid_matches_mesh_and_mass_props(&solid, &deleted_face_tris, &mp).is_err(),
            "Deleting all triangles on face ranked > 96 (fid={target_fid}, dropped={dropped}) MUST be rejected!"
        );
    }

    #[test]
    fn repro_v19_8_1_non_largest_triangle_perturbation_rejected() {
        // Plate with a center bore has a top planar face with many triangles AND a cylindrical bore with many triangles.
        let plate = BrepSolid::make_box([60.0, 20.0, 60.0], [0.0, 0.0, 0.0]).unwrap();
        let bore =
            BrepSolid::make_cylinder(10.0, 28.0, [30.0, -4.0, 30.0], [0.0, 1.0, 0.0]).unwrap();
        let solid = plate.cut(&bore).unwrap();
        let mesh = solid.tessellate(0.25, 0.25);
        let mp = solid.mass_properties();

        verify_solid_matches_mesh_and_mass_props(&solid, &mesh, &mp)
            .expect("genuine holed plate must pass");

        // Find the top planar face (+Y) and its largest triangle, then perturb a vertex NOT in that largest triangle
        let top_face = mesh
            .faces
            .iter()
            .find(|f| f.is_planar && f.normal[1] > 0.95)
            .expect("top planar face");
        let top_fid = top_face.id;

        let mut best_area2 = -1.0_f64;
        let mut best_tri = [0usize; 3];
        let mut face_verts = HashSet::new();
        for tri in mesh.indices.as_chunks::<3>().0 {
            let (i0, i1, i2) = (tri[0] as usize, tri[1] as usize, tri[2] as usize);
            if mesh.vert_face_ids[i0] != top_fid {
                continue;
            }
            face_verts.insert(i0);
            face_verts.insert(i1);
            face_verts.insert(i2);
            let p0 = mesh.world_position_f64(i0).unwrap();
            let p1 = mesh.world_position_f64(i1).unwrap();
            let p2 = mesh.world_position_f64(i2).unwrap();
            let e1 = [p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]];
            let e2 = [p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2]];
            let cr = cross3_fem(e1, e2);
            let a2 = (cr[0] * cr[0] + cr[1] * cr[1] + cr[2] * cr[2]).sqrt();
            if a2 > best_area2 {
                best_area2 = a2;
                best_tri = [i0, i1, i2];
            }
        }
        let non_largest_vi = face_verts
            .into_iter()
            .find(|vi| !best_tri.contains(vi))
            .expect("top face must have a vertex outside its single largest triangle");

        // Pull that single non-largest triangle vertex 2.0 mm downward into the plate (strictly inside bbox!)
        let mut tampered = mesh.clone();
        mutate_vertex_world_f64(&mut tampered, non_largest_vi, [0.0, -2.0, 0.0]);
        assert!(
            verify_solid_matches_mesh_and_mass_props(&solid, &tampered, &mp).is_err(),
            "Perturbing a non-largest triangle vertex (vi={non_largest_vi}) on planar face #{top_fid} MUST be rejected!"
        );

        // Also test non-largest triangle vertex perturbation on the curved cylindrical bore face!
        let bore_face = mesh
            .faces
            .iter()
            .find(|f| f.is_cylindrical)
            .expect("cylindrical bore face");
        let bore_fid = bore_face.id;
        let mut best_cyl_a2 = -1.0_f64;
        let mut best_cyl_tri = [0usize; 3];
        let mut cyl_verts = HashSet::new();
        for tri in mesh.indices.as_chunks::<3>().0 {
            let (i0, i1, i2) = (tri[0] as usize, tri[1] as usize, tri[2] as usize);
            if mesh.vert_face_ids[i0] != bore_fid {
                continue;
            }
            cyl_verts.insert(i0);
            cyl_verts.insert(i1);
            cyl_verts.insert(i2);
            let p0 = mesh.world_position_f64(i0).unwrap();
            let p1 = mesh.world_position_f64(i1).unwrap();
            let p2 = mesh.world_position_f64(i2).unwrap();
            let e1 = [p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]];
            let e2 = [p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2]];
            let cr = cross3_fem(e1, e2);
            let a2 = (cr[0] * cr[0] + cr[1] * cr[1] + cr[2] * cr[2]).sqrt();
            if a2 > best_cyl_a2 {
                best_cyl_a2 = a2;
                best_cyl_tri = [i0, i1, i2];
            }
        }
        let non_largest_cyl_vi = cyl_verts
            .into_iter()
            .find(|vi| !best_cyl_tri.contains(vi))
            .expect("bore face must have a vertex outside its single largest triangle");
        let mut tampered_cyl = mesh.clone();
        mutate_vertex_world_f64(&mut tampered_cyl, non_largest_cyl_vi, [2.0, 0.0, 0.0]);
        assert!(
            verify_solid_matches_mesh_and_mass_props(&solid, &tampered_cyl, &mp).is_err(),
            "Perturbing a non-largest triangle vertex (vi={non_largest_cyl_vi}) on cylindrical face #{bore_fid} MUST be rejected!"
        );
    }

    #[test]
    fn repro_v19_8_1_missing_or_partial_face_triangles_rejected() {
        let solid = BrepSolid::make_box([40.0, 30.0, 20.0], [0.0, 0.0, 0.0]).unwrap();
        let mesh = solid.tessellate(0.5, 0.35);
        let mp = solid.mass_properties();

        verify_solid_matches_mesh_and_mass_props(&solid, &mesh, &mp)
            .expect("genuine box must pass");

        // Attack A: Delete ALL triangles on face #1 (leaving mesh.faces and positions intact)
        let mut all_dropped = mesh.clone();
        all_dropped.indices = all_dropped
            .indices
            .as_chunks::<3>()
            .0
            .iter()
            .filter(|tri| all_dropped.vert_face_ids[tri[0] as usize] != 1)
            .flat_map(|tri| tri.iter().copied())
            .collect();
        assert!(
            verify_solid_matches_mesh_and_mass_props(&solid, &all_dropped, &mp).is_err(),
            "Deleting ALL triangles from face #1 MUST be rejected (no silent continue on missing triangles)!"
        );

        // Attack B: Delete HALF of the triangles on face #1 (1 of 2 triangles on a box face -> 50% area missing!)
        let mut half_dropped = mesh.clone();
        let mut dropped_one = false;
        let mut kept = Vec::with_capacity(half_dropped.indices.len());
        for tri in half_dropped.indices.as_chunks::<3>().0 {
            if !dropped_one && half_dropped.vert_face_ids[tri[0] as usize] == 1 {
                dropped_one = true;
                continue;
            }
            kept.extend_from_slice(tri);
        }
        assert!(dropped_one);
        half_dropped.indices = kept;
        assert!(
            verify_solid_matches_mesh_and_mass_props(&solid, &half_dropped, &mp).is_err(),
            "Deleting HALF of the triangles on face #1 MUST be rejected via per-face triangle area coverage!"
        );
    }

    #[test]
    fn repro_v19_8_1_corrupted_triangulation_connectivity_vert_face_ids_rejected() {
        let solid = BrepSolid::make_box([40.0, 30.0, 20.0], [0.0, 0.0, 0.0]).unwrap();
        let mesh = solid.tessellate(0.5, 0.35);
        let mp = solid.mass_properties();

        // Find a vertex that ONLY appears in triangle slot 1 or 2 (never slot 0), OR mutate indices so it's slot 1/2
        let mut slot0_verts = HashSet::new();
        for tri in mesh.indices.as_chunks::<3>().0 {
            slot0_verts.insert(tri[0] as usize);
        }
        let target_tri_idx = mesh
            .indices
            .as_chunks::<3>()
            .0
            .iter()
            .position(|tri| {
                !slot0_verts.contains(&(tri[1] as usize))
                    || !slot0_verts.contains(&(tri[2] as usize))
            })
            .expect("box mesh must have a triangle with a vertex only in slot 1 or 2");
        let tri = [
            mesh.indices[target_tri_idx * 3] as usize,
            mesh.indices[target_tri_idx * 3 + 1] as usize,
            mesh.indices[target_tri_idx * 3 + 2] as usize,
        ];
        let corrupt_vi = if !slot0_verts.contains(&tri[1]) {
            tri[1]
        } else {
            tri[2]
        };
        let orig_fid = mesh.vert_face_ids[corrupt_vi];
        let other_fid = if orig_fid == 1 { 2 } else { 1 };

        // Attack A: Mutate 2nd/3rd vertex's vert_face_ids to another valid face ID (cross-face corrupted triangle!)
        let mut cross_face = mesh.clone();
        cross_face.vert_face_ids[corrupt_vi] = other_fid;
        assert!(
            verify_solid_matches_mesh_and_mass_props(&solid, &cross_face, &mp).is_err(),
            "Corrupting 2nd/3rd vertex vert_face_ids to another face ({orig_fid} -> {other_fid}) MUST be rejected!"
        );

        // Attack B: Mutate 2nd/3rd vertex's vert_face_ids to invalid out-of-range ID (0 and 999)
        let mut zero_fid = mesh.clone();
        zero_fid.vert_face_ids[corrupt_vi] = 0;
        assert!(
            verify_solid_matches_mesh_and_mass_props(&solid, &zero_fid, &mp).is_err(),
            "Corrupting 2nd/3rd vertex vert_face_ids to 0 MUST be rejected!"
        );

        let mut oob_fid = mesh.clone();
        oob_fid.vert_face_ids[corrupt_vi] = mp.num_faces + 42;
        assert!(
            verify_solid_matches_mesh_and_mass_props(&solid, &oob_fid, &mp).is_err(),
            "Corrupting 2nd/3rd vertex vert_face_ids out of range MUST be rejected!"
        );
    }

    #[test]
    fn repro_v19_8_1_swapped_small_faces_and_adaptive_convergence_bypass_rejected() {
        // Part A: Swapped small faces on a plate with two symmetric equal-area holes
        let plate = BrepSolid::make_box([80.0, 16.0, 40.0], [0.0, 0.0, 0.0]).unwrap();
        let h1 = BrepSolid::make_cylinder(5.0, 24.0, [20.0, -4.0, 20.0], [0.0, 1.0, 0.0]).unwrap();
        let h2 = BrepSolid::make_cylinder(5.0, 24.0, [60.0, -4.0, 20.0], [0.0, 1.0, 0.0]).unwrap();
        let solid = plate.cut_many(&[&h1, &h2]).unwrap();
        let mesh = solid.tessellate(0.35, 0.3);
        let mp = solid.mass_properties();

        let cyl_fids: Vec<u32> = mesh
            .faces
            .iter()
            .filter(|f| f.is_cylindrical)
            .map(|f| f.id)
            .collect();
        assert_eq!(cyl_fids.len(), 2, "Expected 2 equal-area hole faces");
        let (fa, fb) = (cyl_fids[0], cyl_fids[1]);

        // Swap vert_face_ids between the two equal-area small hole faces (keeping mesh.faces intact!)
        let mut swapped = mesh.clone();
        for fid in &mut swapped.vert_face_ids {
            if *fid == fa {
                *fid = fb;
            } else if *fid == fb {
                *fid = fa;
            }
        }
        assert!(
            verify_solid_matches_mesh_and_mass_props(&solid, &swapped, &mp).is_err(),
            "Swapping triangles between two equal-area small faces (#{fa} <-> #{fb}) MUST be rejected!"
        );

        // Part B: Mismatched (solid_X, mesh_Z) with identical MassProperties passed to
        // `run_adaptive_mesh_convergence` MUST FAIL CLOSED (not silently ignore `.ok()` and converge!)
        let cube = BrepSolid::make_box([20.0, 20.0, 20.0], [0.0, 0.0, 0.0]).unwrap();
        let hx = BrepSolid::make_cylinder(4.0, 24.0, [-2.0, 10.0, 10.0], [1.0, 0.0, 0.0]).unwrap();
        let hz = BrepSolid::make_cylinder(4.0, 24.0, [10.0, 10.0, -2.0], [0.0, 0.0, 1.0]).unwrap();
        let solid_x = cube.cut(&hx).unwrap();
        let solid_z = cube.cut(&hz).unwrap();
        let mesh_z = solid_z.tessellate(0.25, 0.35);
        let mp_x = solid_x.mass_properties();
        let cfg = FemConfig {
            mesher: FemMesherKind::VoxelHex8,
            grid_resolution: 5,
            force_n: [0.0, -500.0, 0.0],
            ..FemConfig::default()
        };
        let acfg = AdaptiveConvergenceConfig {
            start_resolution: 5,
            max_resolution: 7,
            resolution_step: 2,
            require_3grid_richardson: false,
            ..AdaptiveConvergenceConfig::default()
        };
        let rep = run_adaptive_mesh_convergence(
            &solid_x,
            &mesh_z,
            &mp_x,
            &cfg,
            &acfg,
            None,
            &crate::job::JobContext::new(),
        );
        assert_eq!(
            rep.verdict,
            ConvergenceVerdict::Failed,
            "run_adaptive_mesh_convergence MUST fail closed on mismatched (solid_X, mesh_Z), got {:?} ({})",
            rep.verdict,
            rep.summary_de
        );
    }

    #[test]
    fn repro_v19_8_1_positive_controls_0m_250m_750m_curved_and_hainbuch_parts() {
        // 1. Floating-origin precision at 0 m, 250 m, and 750 m (BOTH authoritative AND cold exhaustive!)
        for &offset_mm in &[0.0_f64, 250_000.0_f64, 750_000.0_f64] {
            let bx = BrepSolid::make_box([40.0, 20.0, 40.0], [offset_mm, 0.0, 0.0]).unwrap();
            let cyl = BrepSolid::make_cylinder(
                8.0,
                28.0,
                [offset_mm + 20.0, -4.0, 20.0],
                [0.0, 1.0, 0.0],
            )
            .unwrap();
            let solid = bx.cut(&cyl).unwrap();
            let mesh = solid.tessellate(0.25, 0.30);
            let mp = solid.mass_properties();

            let t_auth = Instant::now();
            let auth_rep = solid
                .verify_mesh_provenance(&mesh, &mp)
                .unwrap_or_else(|e| {
                    panic!("Authoritative provenance at offset={offset_mm} mm must pass: {e}")
                });
            let auth_ms = t_auth.elapsed().as_secs_f64() * 1000.0;
            assert!(auth_rep.used_authoritative_provenance);

            let t_ex = Instant::now();
            let ex_rep = verify_solid_mesh_exhaustive(&solid, &mesh, &mp).unwrap_or_else(|e| {
                panic!("Exhaustive check at offset={offset_mm} mm must pass: {e}")
            });
            let ex_ms = t_ex.elapsed().as_secs_f64() * 1000.0;
            assert!(!ex_rep.used_authoritative_provenance);
            assert_eq!(ex_rep.checked_faces, mp.num_faces);
            assert_eq!(ex_rep.checked_vertices, mesh.positions.len() as u64);
            assert_eq!(ex_rep.checked_triangles, (mesh.indices.len() / 3) as u64);
            eprintln!(
                "[positive floating-origin] offset={offset_mm:.0} mm | faces={} tris={} | auth={auth_ms:.3} ms | exhaustive={ex_ms:.3} ms (max_v_err={:.3e} mm)",
                mp.num_faces,
                mesh.indices.len() / 3,
                ex_rep.max_vertex_error_mm
            );
        }

        // 2. Curved surfaces: cylinder + cone + fillet + torus (BOTH authoritative AND cold exhaustive!)
        let curved_block = BrepSolid::make_box([40.0, 30.0, 40.0], [0.0, 0.0, 0.0]).unwrap();
        let cb_mesh0 = curved_block.tessellate(0.5, 0.35);
        let all_edges: Vec<u32> = cb_mesh0.edges.iter().map(|e| e.id).collect();
        let filleted = curved_block.fillet(&all_edges[..4], 3.0).unwrap();
        let filleted_mesh = filleted.tessellate(0.2, 0.25);
        let filleted_mp = filleted.mass_properties();
        let t_f_auth = Instant::now();
        verify_solid_matches_mesh_and_mass_props(&filleted, &filleted_mesh, &filleted_mp)
            .expect("filleted curved solid (auth) must pass");
        let f_auth_ms = t_f_auth.elapsed().as_secs_f64() * 1000.0;
        let t_f_ex = Instant::now();
        let f_ex = verify_solid_mesh_exhaustive(&filleted, &filleted_mesh, &filleted_mp)
            .expect("filleted curved solid (exhaustive) must pass");
        let f_ex_ms = t_f_ex.elapsed().as_secs_f64() * 1000.0;
        assert_eq!(f_ex.checked_faces, filleted_mp.num_faces);
        eprintln!(
            "[positive filleted] faces={} tris={} | auth={f_auth_ms:.3} ms | exhaustive={f_ex_ms:.3} ms (max_v_err={:.3e} mm, max_area_err={:.4})",
            filleted_mp.num_faces,
            filleted_mesh.indices.len() / 3,
            f_ex.max_vertex_error_mm,
            f_ex.max_face_area_rel_error
        );

        // Conical + cylindrical + toroidal revolved mandrel (filleted cylinder edge creates Torus!)
        let cone_profile = vec![
            [10.0, 0.0],
            [28.0, 0.0],
            [28.0, 12.0],
            [18.0, 36.0],
            [10.0, 36.0],
        ];
        let cone_solid = BrepSolid::revolve_polygon(
            hainbuch_kernel::PlaneFrame::front(),
            &cone_profile,
            [0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            360.0,
        )
        .unwrap();
        let cone_mesh0 = cone_solid.tessellate(0.2, 0.25);
        let circ_edge_ids: Vec<u32> = cone_mesh0
            .edges
            .iter()
            .filter(|e| e.is_circular && e.radius_mm > 20.0)
            .take(1)
            .map(|e| e.id)
            .collect();
        let cone_torus_solid = if !circ_edge_ids.is_empty() {
            cone_solid.fillet(&circ_edge_ids, 2.0).unwrap_or(cone_solid)
        } else {
            cone_solid
        };
        let cone_mesh = cone_torus_solid.tessellate(0.2, 0.25);
        let cone_mp = cone_torus_solid.mass_properties();
        assert!(
            cone_mesh
                .faces
                .iter()
                .any(|f| f.surface_type == hainbuch_kernel::SurfaceKind::Cone),
            "Expected Cone face"
        );
        assert!(
            cone_mesh
                .faces
                .iter()
                .any(|f| f.surface_type == hainbuch_kernel::SurfaceKind::Torus),
            "Expected Torus fillet face"
        );
        let t_c_auth = Instant::now();
        verify_solid_matches_mesh_and_mass_props(&cone_torus_solid, &cone_mesh, &cone_mp)
            .expect("conical+toroidal revolved solid (auth) must pass");
        let c_auth_ms = t_c_auth.elapsed().as_secs_f64() * 1000.0;
        let t_c_ex = Instant::now();
        let c_ex = verify_solid_mesh_exhaustive(&cone_torus_solid, &cone_mesh, &cone_mp)
            .expect("conical+toroidal revolved solid (exhaustive) must pass");
        let c_ex_ms = t_c_ex.elapsed().as_secs_f64() * 1000.0;
        assert_eq!(c_ex.checked_faces, cone_mp.num_faces);
        eprintln!(
            "[positive cone+cyl+torus] faces={} tris={} | auth={c_auth_ms:.3} ms | exhaustive={c_ex_ms:.3} ms (max_v_err={:.3e} mm, max_area_err={:.4})",
            cone_mp.num_faces,
            cone_mesh.indices.len() / 3,
            c_ex.max_vertex_error_mm,
            c_ex.max_face_area_rel_error
        );

        // 3. >96-face multi-hole flange (116 faces): measure BOTH authoritative AND cold exhaustive!
        let flange116 = build_gt_96_face_flange();
        let flange116_mesh = flange116.tessellate(0.5, 0.35);
        let flange116_mp = flange116.mass_properties();
        let t_116_auth = Instant::now();
        verify_solid_matches_mesh_and_mass_props(&flange116, &flange116_mesh, &flange116_mp)
            .expect("116-face flange (auth) must pass");
        let ms_116_auth = t_116_auth.elapsed().as_secs_f64() * 1000.0;
        let t_116_ex = Instant::now();
        let ex_116 = verify_solid_mesh_exhaustive(&flange116, &flange116_mesh, &flange116_mp)
            .expect("116-face flange (exhaustive) must pass");
        let ms_116_ex = t_116_ex.elapsed().as_secs_f64() * 1000.0;
        assert_eq!(ex_116.checked_faces, flange116_mp.num_faces);
        eprintln!(
            "[positive >96-face flange] faces={} tris={} | auth={ms_116_auth:.3} ms | exhaustive={ms_116_ex:.3} ms (max_v_err={:.3e} mm, max_area_err={:.4})",
            flange116_mp.num_faces,
            flange116_mesh.indices.len() / 3,
            ex_116.max_vertex_error_mm,
            ex_116.max_face_area_rel_error
        );

        // 4. Realistic Hainbuch_Spannflansch_DN110 (BOTH authoritative AND cold exhaustive!)
        let flange_doc = crate::document::PartDocument::sample_hainbuch_flange();
        let flange_build = flange_doc.rebuild(0.25);
        let flange_solid = flange_build.solid.as_ref().expect("Spannflansch solid");
        let t_sf_auth = Instant::now();
        verify_solid_matches_mesh_and_mass_props(
            flange_solid,
            &flange_build.mesh,
            &flange_build.mass_props,
        )
        .expect("Hainbuch_Spannflansch_DN110 (auth) must pass");
        let sf_auth_ms = t_sf_auth.elapsed().as_secs_f64() * 1000.0;
        let t_sf_ex = Instant::now();
        let sf_ex = verify_solid_mesh_exhaustive(
            flange_solid,
            &flange_build.mesh,
            &flange_build.mass_props,
        )
        .expect("Hainbuch_Spannflansch_DN110 (exhaustive) must pass");
        let sf_ex_ms = t_sf_ex.elapsed().as_secs_f64() * 1000.0;
        assert_eq!(sf_ex.checked_faces, flange_build.mass_props.num_faces);
        eprintln!(
            "[positive Hainbuch_Spannflansch_DN110] faces={} tris={} | auth={sf_auth_ms:.3} ms | exhaustive={sf_ex_ms:.3} ms (max_v_err={:.3e} mm, max_area_err={:.4})",
            flange_build.mass_props.num_faces,
            flange_build.mesh.indices.len() / 3,
            sf_ex.max_vertex_error_mm,
            sf_ex.max_face_area_rel_error
        );

        // 5. Realistic examples/toplus_65_spannfutter_iso702.hcad (525 faces! BOTH auth AND cold exhaustive!)
        let workspace_root = Path::new(env!("CARGO_MANIFEST_DIR"))
            .parent()
            .and_then(|p| p.parent())
            .expect("workspace root");
        let toplus_path = workspace_root
            .join("examples")
            .join("toplus_65_spannfutter_iso702.hcad");
        let toplus_doc = crate::document::PartDocument::load_from_file(&toplus_path)
            .expect("load toplus_65_spannfutter_iso702.hcad");
        let toplus_build = toplus_doc.rebuild(0.25);
        let toplus_solid = toplus_build.solid.as_ref().expect("TOPlus 65 solid");
        let t_tp_auth = Instant::now();
        verify_solid_matches_mesh_and_mass_props(
            toplus_solid,
            &toplus_build.mesh,
            &toplus_build.mass_props,
        )
        .expect("toplus_65_spannfutter_iso702 (auth) must pass");
        let tp_auth_ms = t_tp_auth.elapsed().as_secs_f64() * 1000.0;
        let t_tp_ex = Instant::now();
        let tp_ex = verify_solid_mesh_exhaustive(
            toplus_solid,
            &toplus_build.mesh,
            &toplus_build.mass_props,
        )
        .expect("toplus_65_spannfutter_iso702 (exhaustive) must pass");
        let tp_ex_ms = t_tp_ex.elapsed().as_secs_f64() * 1000.0;
        assert_eq!(tp_ex.checked_faces, toplus_build.mass_props.num_faces);
        eprintln!(
            "[positive toplus_65_spannfutter_iso702] faces={} tris={} | auth={tp_auth_ms:.3} ms | exhaustive={tp_ex_ms:.3} ms (max_v_err={:.3e} mm, max_area_err={:.4})",
            toplus_build.mass_props.num_faces,
            toplus_build.mesh.indices.len() / 3,
            tp_ex.max_vertex_error_mm,
            tp_ex.max_face_area_rel_error
        );
    }

    #[test]
    fn repro_v19_8_1_authoritative_provenance_tamper_and_all_api_entry_points_rejected() {
        let doc = crate::document::PartDocument::sample_hainbuch_flange();
        let build = doc.rebuild(0.25);
        let solid = build.solid.as_ref().expect("flange solid");
        let mp = build.mass_props;

        // 1. Authoritative coupled tessellation -> FemSolveSnapshot::capture_authoritative succeeds
        let auth = solid
            .tessellate_authoritative(0.25, 0.25)
            .expect("tessellate_authoritative");
        let snap = FemSolveSnapshot::capture_authoritative(
            &doc,
            false,
            &[],
            solid,
            &auth,
            mp,
            build.tnp_registry.clone(),
        )
        .expect("capture_authoritative on intact mesh must succeed");
        assert!(snap.tessellation_provenance().is_some());

        // Document-bound capture via RebuildOutput also preserves authoritative provenance!
        let doc_snap = FemSolveSnapshot::capture(&doc, &build).expect("doc snapshot capture");
        assert!(
            doc_snap.tessellation_provenance().is_some(),
            "FemSolveSnapshot::capture from doc.rebuild() must carry authoritative tessellation provenance"
        );

        // 2. Single vertex perturbation (even tiny 1e-4 mm!) invalidates provenance token & fails closed!
        let mut mut_vert = auth.mesh().clone();
        mutate_vertex_world_f64(&mut mut_vert, 0, [1e-4, 0.0, 0.0]);
        assert!(
            auth.provenance().verify_against(solid, &mut_vert).is_err(),
            "1e-4 mm vertex shift MUST immediately invalidate TessellationProvenance"
        );
        assert!(
            FemSolveSnapshot::capture_with_provenance(
                &doc,
                false,
                &[],
                solid,
                Arc::new(mut_vert),
                auth.provenance(),
                mp,
                build.tnp_registry.clone(),
            )
            .is_err(),
            "FemSolveSnapshot::capture_with_provenance MUST reject 1-vertex mutated mesh"
        );

        // 3. Single vert_face_ids flip invalidates provenance token & fails closed!
        let mut mut_fid = auth.mesh().clone();
        mut_fid.vert_face_ids[0] = if mut_fid.vert_face_ids[0] == 1 { 2 } else { 1 };
        assert!(
            FemSolveSnapshot::capture_with_provenance(
                &doc,
                false,
                &[],
                solid,
                Arc::new(mut_fid),
                auth.provenance(),
                mp,
                build.tnp_registry.clone(),
            )
            .is_err(),
            "FemSolveSnapshot::capture_with_provenance MUST reject 1-vert_face_ids flipped mesh"
        );

        // 4. Single triangle winding swap invalidates provenance token & fails closed!
        let mut mut_tri = auth.mesh().clone();
        mut_tri.indices.swap(1, 2);
        assert!(
            FemSolveSnapshot::capture_with_provenance(
                &doc,
                false,
                &[],
                solid,
                Arc::new(mut_tri),
                auth.provenance(),
                mp,
                build.tnp_registry.clone(),
            )
            .is_err(),
            "FemSolveSnapshot::capture_with_provenance MUST reject swapped-triangle mesh"
        );

        // 5. Audit ALL public FEM analysis entry points reject equal-MassProperties foreign mesh!
        let cube = BrepSolid::make_box([20.0, 20.0, 20.0], [0.0, 0.0, 0.0]).unwrap();
        let hx = BrepSolid::make_cylinder(4.0, 24.0, [-2.0, 10.0, 10.0], [1.0, 0.0, 0.0]).unwrap();
        let hz = BrepSolid::make_cylinder(4.0, 24.0, [10.0, 10.0, -2.0], [0.0, 0.0, 1.0]).unwrap();
        let solid_x = cube.cut(&hx).unwrap();
        let solid_z = cube.cut(&hz).unwrap();
        let mesh_x = solid_x.tessellate(0.25, 0.35);
        let mesh_z = solid_z.tessellate(0.25, 0.35);
        let mp_x = solid_x.mass_properties();
        let ctx = crate::job::JobContext::new();
        let cfg = FemConfig {
            mesher: FemMesherKind::VoxelHex8,
            grid_resolution: 5,
            force_n: [0.0, -500.0, 0.0],
            ..FemConfig::default()
        };

        assert_eq!(
            run_fem_analysis(&solid_x, &mesh_z, &mp_x, &cfg).status,
            FemStatus::InvalidBoundaryReference
        );
        assert_eq!(
            run_fem_analysis_with_tnp(&solid_x, &mesh_z, &mp_x, &cfg, None, &ctx).status,
            FemStatus::InvalidBoundaryReference
        );
        let mc_rep = run_mesh_convergence(&solid_x, &mesh_z, &mp_x, &cfg, &[5, 6, 7]);
        assert!(
            !mc_rep.mesh_converged && mc_rep.levels.is_empty() && !mc_rep.failed_levels.is_empty()
        );
        assert_eq!(
            run_modal_analysis(&solid_x, &mesh_z, &mp_x, &cfg, 2).status,
            FemStatus::InvalidBoundaryReference
        );
        assert!(run_thermal_analysis(&solid_x, &mesh_z, &mp_x, &cfg, 100.0, 20.0, 42.0).is_err());
        assert!(run_buckling_analysis(&solid_x, &mesh_z, &mp_x, &cfg, 2).is_err());
        assert!(run_thermomechanical_analysis(
            &solid_x, &mesh_z, &mp_x, &cfg, 100.0, 20.0, 20.0, 42.0, 1.2e-5
        )
        .is_err());
        assert!(run_elastoplastic_analysis(&solid_x, &mesh_z, &mp_x, &cfg, 5000.0, 2).is_err());
        assert!(
            run_nlgeom_analysis_with_context(&solid_x, &mesh_z, &mp_x, &cfg, 2, None, &ctx)
                .is_err()
        );
        assert!(run_multibody_contact_analysis(
            &solid_x,
            &mesh_z,
            &mp_x,
            MaterialKind::AlloySteel42CrMo4,
            &solid_x,
            &mesh_x,
            &mp_x,
            MaterialKind::AlloySteel42CrMo4,
            &cfg,
            crate::fem_physics::ContactMode::Bonded,
            [0.0, 1.0, 0.0],
            0.1,
            0.0,
        )
        .is_err());
        assert!(
            build_discrete_tet10_problem(&solid_x, &mesh_z, &mp_x, &cfg, None, None, &ctx).is_err()
        );
        if find_gmsh_binary().is_some() {
            let tet10_cfg = FemConfig {
                mesher: FemMesherKind::ConformalTet10Gmsh,
                grid_resolution: 5,
                force_n: [0.0, -500.0, 0.0],
                ..FemConfig::default()
            };
            let prob = build_discrete_tet10_problem(
                &solid_x, &mesh_x, &mp_x, &tet10_cfg, None, None, &ctx,
            )
            .expect("genuine discrete Tet10 problem");
            assert!(
                solve_discrete_tet10_problem(&prob, &mesh_z, &ctx).is_err(),
                "solve_discrete_tet10_problem MUST reject foreign mesh_z paired with solid_x problem"
            );
        }
    }

    #[test]
    fn tet10_cubic_bernstein_exact_identity_bey_subdivision_and_counterexample_fail_closed() {
        // 1. Exact synthetic counterexample F(r,s,t) = (0.5 r^2 - 0.65 r, (r - 0.85) s, t)
        //    Exact det(DF(r,s,t)) = (r - 0.65)(r - 0.85):
        //    - Linear det = +0.1275 > 0
        //    - Corner dets = {+0.5525, +0.0525, +0.5525, +0.5525} > 0
        //    - 4-GP dets = {+0.3643034, +0.0170898, +0.3643034, +0.3643034} > 0 (min = +0.0170898)
        //    - Baseline c216464 SILENTLY ACCEPTED this element (inverted == 0, assembled == true)!
        //    - Yet interior point (r=0.75, s=0.075, t=0.075) has exact det = -0.01 < 0!
        let ce_pts: [[f64; 3]; 10] = [
            [0.0, 0.0, 0.0],
            [-0.15, 0.0, 0.0],
            [0.0, -0.85, 0.0],
            [0.0, 0.0, 1.0],
            [-0.2, 0.0, 0.0],
            [-0.2, -0.175, 0.0],
            [0.0, -0.425, 0.0],
            [0.0, 0.0, 0.5],
            [0.0, -0.425, 0.5],
            [-0.2, 0.0, 0.5],
        ];
        let (b_ce, eps_ce) = tet10_cubic_bernstein_coeffs(&ce_pts);
        assert!(eps_ce > 0.0 && eps_ce < 1e-11);
        // Verify cubic Bernstein polynomial matches analytical (r - 0.65)(r - 0.85) to < 1e-13!
        for ir in 0..=5 {
            for is in 0..=(5 - ir) {
                for it in 0..=(5 - ir - is) {
                    let r = (ir as f64) / 5.0;
                    let s = (is as f64) / 5.0;
                    let t = (it as f64) / 5.0;
                    let l = [1.0 - r - s - t, r, s, t];
                    let val_b = eval_cubic_bernstein(&b_ce, l);
                    let val_exact = (r - 0.65) * (r - 0.85);
                    assert!(
                        (val_b - val_exact).abs() < 1e-13,
                        "Bernstein polynomial mismatch at ({r},{s},{t}): {val_b} vs {val_exact}"
                    );
                }
            }
        }
        // Verify exact Bey 8-child subdivision polynomial identity across all 8 children!
        let ref_v: [[f64; 4]; 4] = [
            [1.0, 0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ];
        for (c_idx, pairs) in BEY_CHILDREN_PAIRS.iter().enumerate() {
            let b_child = subdivide_bey_child(&b_ce, c_idx);
            let mut w = [[0.0_f64; 4]; 4];
            for (q, &(pa, pb)) in pairs.iter().enumerate() {
                for j in 0..4 {
                    w[q][j] = 0.5 * (ref_v[pa][j] + ref_v[pb][j]);
                }
            }
            for &(u, v, t) in &[
                (0.25, 0.25, 0.25),
                (0.1, 0.2, 0.3),
                (0.6, 0.15, 0.15),
                (0.0, 0.0, 0.0),
                (1.0, 0.0, 0.0),
            ] {
                let l_loc = [1.0 - u - v - t, u, v, t];
                let mut l_par = [0.0_f64; 4];
                for j in 0..4 {
                    l_par[j] = l_loc[0] * w[0][j]
                        + l_loc[1] * w[1][j]
                        + l_loc[2] * w[2][j]
                        + l_loc[3] * w[3][j];
                }
                let val_child = eval_cubic_bernstein(&b_child, l_loc);
                let val_parent = eval_cubic_bernstein(&b_ce, l_par);
                assert!(
                    (val_child - val_parent).abs() < 1e-14,
                    "Bey child {c_idx} subdivision mismatch: {val_child} vs {val_parent}"
                );
            }
        }

        // Candidate MUST classify synthetic counterexample as CertifiedInverted with negative
        // interior witness (det <= -0.01 near r=0.75) and reject it in BOTH audit & assembly!
        let ce_cert = certify_tet10_jacobian(&ce_pts);
        match ce_cert {
            Tet10JacobianCert::CertifiedInverted {
                witness_rst,
                det_at_witness,
                subdivisions,
            } => {
                let l0 = 1.0 - witness_rst[0] - witness_rst[1] - witness_rst[2];
                assert!(
                    l0 > 0.0
                        && witness_rst[0] > 0.0
                        && witness_rst[1] > 0.0
                        && witness_rst[2] > 0.0,
                    "Expected strictly interior witness in T_hat, got {witness_rst:?} (L0={l0})"
                );
                assert!(
                    (witness_rst[0] - 0.75).abs() < 0.05 && det_at_witness <= -0.01 + 1e-12,
                    "Expected witness near r=0.75 with det <= -0.01, got rst={witness_rst:?}, det={det_at_witness}"
                );
                let (det_check, _) = tet10_jacobian_det_and_scale(
                    &ce_pts,
                    [l0, witness_rst[0], witness_rst[1], witness_rst[2]],
                );
                assert!((det_check - det_at_witness).abs() < 1e-13);
                assert!(subdivisions >= 1);
            }
            other => {
                panic!("Synthetic counterexample MUST return CertifiedInverted, got {other:?}")
            }
        }
        let ce_tets = [[0usize, 1, 2, 3, 4, 5, 6, 7, 8, 9]];
        let (ce_audit, ce_invalid) = audit_tet10_mesh(&ce_pts, &ce_tets);
        assert_eq!(ce_audit.inverted_linear_elements, 0);
        assert_eq!(ce_audit.inverted_gauss_elements, 0);
        assert_eq!(ce_audit.inverted_corner_elements, 0);
        assert_eq!(ce_audit.certified_positive_elements, 0);
        assert_eq!(ce_audit.certified_inverted_elements, 1);
        assert_eq!(ce_audit.inconclusive_elements, 0);
        assert_eq!(ce_audit.total_invalid_elements, 1);
        assert_eq!(ce_invalid, vec![0]);
        let dmat = elasticity_matrix(210_000.0, 0.29);
        assert!(
            tet10_stiffness_and_gp(&ce_pts, &dmat).is_none(),
            "Candidate tet10_stiffness_and_gp MUST reject synthetic interior-inverted counterexample!"
        );

        // 2. Fast affine positive control + floating-origin translation invariance (0 m, 250 m, 750 m)
        for &offset_mm in &[0.0_f64, 250_000.0_f64, 750_000.0_f64] {
            let aff_pts: [[f64; 3]; 10] = [
                [offset_mm, 0.0, 0.0],
                [offset_mm + 10.0, 0.0, 0.0],
                [offset_mm, 10.0, 0.0],
                [offset_mm, 0.0, 10.0],
                [offset_mm + 5.0, 0.0, 0.0],
                [offset_mm + 5.0, 5.0, 0.0],
                [offset_mm, 5.0, 0.0],
                [offset_mm, 0.0, 5.0],
                [offset_mm, 5.0, 5.0],
                [offset_mm + 5.0, 0.0, 5.0],
            ];
            let (cert, fast, _) = certify_tet10_jacobian_detailed(&aff_pts);
            assert!(
                fast,
                "Affine Tet10 at offset={offset_mm} must hit fast affine path"
            );
            assert!(
                matches!(cert, Tet10JacobianCert::CertifiedPositive { min_bernstein_lb, subdivisions: 0 } if (min_bernstein_lb - 1000.0).abs() < 1e-9),
                "Affine Tet10 at offset={offset_mm} failed: {cert:?}"
            );
            assert!(tet10_stiffness_and_gp(&aff_pts, &dmat).is_some());
        }

        // 3. Curved valid positive controls:
        //    (a) Curved cylindrical/fillet arc element certified at depth 0
        let r_cyl = 20.0_f64;
        let th = 0.25_f64; // ~14.3 deg arc
        let cyl_pts: [[f64; 3]; 10] = [
            [r_cyl, 0.0, 0.0],
            [r_cyl * th.cos(), r_cyl * th.sin(), 0.0],
            [r_cyl - 4.0, 2.0, 0.0],
            [r_cyl - 2.0, 1.0, 6.0],
            [r_cyl * (0.5 * th).cos(), r_cyl * (0.5 * th).sin(), 0.0], // curved outer arc mid-edge
            [
                0.5 * (r_cyl * th.cos() + r_cyl - 4.0),
                0.5 * (r_cyl * th.sin() + 2.0),
                0.0,
            ],
            [0.5 * (r_cyl + r_cyl - 4.0), 1.0, 0.0],
            [r_cyl - 1.0, 0.5, 3.0],
            [r_cyl - 3.0, 1.5, 3.0],
            [
                0.5 * (r_cyl * th.cos() + r_cyl - 2.0),
                0.5 * (r_cyl * th.sin() + 1.0),
                3.0,
            ],
        ];
        let (cyl_cert, cyl_fast, _) = certify_tet10_jacobian_detailed(&cyl_pts);
        assert!(
            !cyl_fast,
            "Curved cylinder Tet10 must use exact cubic Bernstein path"
        );
        assert!(
            matches!(cyl_cert, Tet10JacobianCert::CertifiedPositive { min_bernstein_lb, subdivisions: 0 } if min_bernstein_lb > 0.0),
            "Curved cylindrical Tet10 must certify positive at depth 0: {cyl_cert:?}"
        );
        assert!(tet10_stiffness_and_gp(&cyl_pts, &dmat).is_some());

        //    (b) Tight curved valid positive element whose depth-0 min_b < 0 yet true min det = +0.005 > 0,
        //        certified positive via adaptive 8-child Bey subdivision!
        let node_rst: [(f64, f64, f64); 10] = [
            (0.0, 0.0, 0.0),
            (1.0, 0.0, 0.0),
            (0.0, 1.0, 0.0),
            (0.0, 0.0, 1.0),
            (0.5, 0.0, 0.0),
            (0.5, 0.5, 0.0),
            (0.0, 0.5, 0.0),
            (0.0, 0.0, 0.5),
            (0.0, 0.5, 0.5),
            (0.5, 0.0, 0.5),
        ];
        let mut subdiv_pos_pts = [[0.0_f64; 3]; 10];
        for (i, &(r, s, t)) in node_rst.iter().enumerate() {
            // det(DF) = (r - 0.75)^2 + 0.05*(s + 0.1) >= 0.005 everywhere on T_hat!
            subdiv_pos_pts[i] = [
                0.5 * r * r - 0.75 * r - 0.05 * s,
                (r - 0.75) * s + 0.1 * r,
                t,
            ];
        }
        let (b_sp, _) = tet10_cubic_bernstein_coeffs(&subdiv_pos_pts);
        assert!(
            b_sp.iter().copied().fold(f64::INFINITY, f64::min) < 0.0,
            "Test control must have negative depth-0 Bernstein lower bound to exercise subdivision"
        );
        let sp_cert = certify_tet10_jacobian(&subdiv_pos_pts);
        assert!(
            matches!(sp_cert, Tet10JacobianCert::CertifiedPositive { min_bernstein_lb, subdivisions } if subdivisions >= 1 && min_bernstein_lb > 0.0049 && min_bernstein_lb <= 0.005001),
            "Tight curved valid Tet10 must certify positive via adaptive subdivision: {sp_cert:?}"
        );
        assert!(tet10_stiffness_and_gp(&subdiv_pos_pts, &dmat).is_some());

        // 4. Zero-det degenerate element -> MUST fail closed!
        let zero_pts: [[f64; 3]; 10] = [
            [0.0, 0.0, 0.0],
            [10.0, 0.0, 0.0],
            [0.0, 10.0, 0.0],
            [5.0, 5.0, 0.0], // coplanar in z = 0!
            [5.0, 0.0, 0.0],
            [5.0, 5.0, 0.0],
            [0.0, 5.0, 0.0],
            [2.5, 2.5, 0.0],
            [2.5, 7.5, 0.0],
            [7.5, 2.5, 0.0],
        ];
        let zero_cert = certify_tet10_jacobian(&zero_pts);
        assert!(
            matches!(zero_cert, Tet10JacobianCert::CertifiedInverted { det_at_witness, .. } if det_at_witness == 0.0),
            "Zero-det degenerate element must return CertifiedInverted(det=0), got {zero_cert:?}"
        );
        assert!(tet10_stiffness_and_gp(&zero_pts, &dmat).is_none());

        // 5. Near-singular elements hitting Inconclusive -> MUST fail closed!
        //    (a) Affine near-singular det = 1e-15 (< eps_round ~ 1.14e-13)
        let ns_aff_pts: [[f64; 3]; 10] = [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1e-15],
            [0.5, 0.0, 0.0],
            [0.5, 0.5, 0.0],
            [0.0, 0.5, 0.0],
            [0.0, 0.0, 0.5e-15],
            [0.0, 0.5, 0.5e-15],
            [0.5, 0.0, 0.5e-15],
        ];
        let ns_aff_cert = certify_tet10_jacobian(&ns_aff_pts);
        assert!(
            ns_aff_cert.is_inconclusive(),
            "Near-singular affine det=1e-15 MUST return Inconclusive, got {ns_aff_cert:?}"
        );
        let (ns_aff_audit, _) = audit_tet10_mesh(&ns_aff_pts, &ce_tets);
        assert_eq!(ns_aff_audit.inconclusive_elements, 1);
        assert_eq!(ns_aff_audit.total_invalid_elements, 1);
        assert!(tet10_stiffness_and_gp(&ns_aff_pts, &dmat).is_none());

        //    (b) Curved near-singular det_min = 1e-12 at non-dyadic r = 0.7 -> Inconclusive -> fail closed!
        let mut ns_curv_pts = [[0.0_f64; 3]; 10];
        for (i, &(r, s, t)) in node_rst.iter().enumerate() {
            // det(DF) = (r - 0.7)^2 + 1e-6 * (s + 1e-6) >= 1e-12 > 0 everywhere, non-dyadic min!
            ns_curv_pts[i] = [
                0.5 * r * r - 0.7 * r - 1e-6 * s,
                (r - 0.7) * s + 1e-6 * r,
                t,
            ];
        }
        let ns_curv_cert = certify_tet10_jacobian(&ns_curv_pts);
        assert!(
            ns_curv_cert.is_inconclusive(),
            "Near-singular curved det_min=1e-12 at r=0.7 MUST return Inconclusive, got {ns_curv_cert:?}"
        );
        let (ns_curv_audit, _) = audit_tet10_mesh(&ns_curv_pts, &ce_tets);
        assert_eq!(ns_curv_audit.inconclusive_elements, 1);
        assert_eq!(ns_curv_audit.certified_positive_elements, 0);
        assert_eq!(ns_curv_audit.total_invalid_elements, 1);
        assert!(tet10_stiffness_and_gp(&ns_curv_pts, &dmat).is_none());

        // 6. Measure per-element certification runtime (microseconds) across all 4 regimes!
        let aff_bench: [[f64; 3]; 10] = [
            [0.0, 0.0, 0.0],
            [10.0, 0.0, 0.0],
            [0.0, 10.0, 0.0],
            [0.0, 0.0, 10.0],
            [5.0, 0.0, 0.0],
            [5.0, 5.0, 0.0],
            [0.0, 5.0, 0.0],
            [0.0, 0.0, 5.0],
            [0.0, 5.0, 5.0],
            [5.0, 0.0, 5.0],
        ];
        let iters = 2_000usize;
        let t_aff = Instant::now();
        let mut sink = 0usize;
        for _ in 0..iters {
            if certify_tet10_jacobian(&aff_bench).is_certified_positive() {
                sink += 1;
            }
        }
        let us_aff = t_aff.elapsed().as_secs_f64() * 1e6 / (iters as f64);

        let t_cyl = Instant::now();
        for _ in 0..iters {
            if certify_tet10_jacobian(&cyl_pts).is_certified_positive() {
                sink += 1;
            }
        }
        let us_cyl = t_cyl.elapsed().as_secs_f64() * 1e6 / (iters as f64);

        let t_sub = Instant::now();
        for _ in 0..iters {
            if certify_tet10_jacobian(&subdiv_pos_pts).is_certified_positive() {
                sink += 1;
            }
        }
        let us_sub = t_sub.elapsed().as_secs_f64() * 1e6 / (iters as f64);

        let t_ce = Instant::now();
        for _ in 0..iters {
            if certify_tet10_jacobian(&ce_pts).is_inverted() {
                sink += 1;
            }
        }
        let us_ce = t_ce.elapsed().as_secs_f64() * 1e6 / (iters as f64);
        assert_eq!(sink, 4 * iters);

        eprintln!(
            "[Tet10 Cert Unit Benchmarks] counterexample={ce_cert:?} | subdiv_pos={sp_cert:?} | ns_aff={ns_aff_cert:?} | ns_curv={ns_curv_cert:?} | per-elem runtime: affine={us_aff:.3} us, curved_d0={us_cyl:.3} us, curved_subdiv={us_sub:.3} us, counterex_inv={us_ce:.3} us"
        );
    }
}
