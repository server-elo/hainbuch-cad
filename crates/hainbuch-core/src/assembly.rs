use crate::{CoreError, MaterialKind, PartDocument};
use hainbuch_kernel::{
    AssemblyStepPart, BrepSolid, CollisionReport, KernelError, KernelErrorCode, MassProperties,
    PlaneFrame, RenderMesh,
};
use serde::{Deserialize, Serialize};
use std::collections::{HashMap, HashSet, VecDeque};
use std::path::{Path, PathBuf};
use std::sync::{Mutex, OnceLock};
use std::time::{Instant, UNIX_EPOCH};

const MAX_ASSEMBLY_SOLID_CACHE_ENTRIES: usize = 128;
const MAX_MESH_DEFLECTIONS_PER_ENTRY: usize = 4;

/// Two 3D AABBs separated by strictly more than this distance (mm) are provably
/// disjoint and cannot overlap volumetrically.
const INTERFERENCE_AABB_EPS_MM: f64 = 1e-6;

/// Pairs whose AABB gap is within this threshold (mm) always run exact OCCT
/// `BRepExtrema_DistShapeShape`; distant pairs beyond this threshold are pruned
/// via branch-and-bound whenever a closer exact clearance is already known.
const EXACT_CLEARANCE_RADIUS_MM: f64 = 50.0;

#[derive(Debug, Clone, PartialEq, Eq, Hash)]
enum SolidCacheKey {
    EmbeddedPart {
        h1: u64,
        h2: u64,
        len: usize,
    },
    StepFile {
        path: PathBuf,
        file_len: u64,
        mtime_secs: u64,
        mtime_nanos: u32,
    },
}

struct CachedLocalPart {
    solid: BrepSolid,
    mass_props: MassProperties,
    meshes: Vec<(u64, RenderMesh)>,
    diagnostics: Vec<String>,
    last_used: u64,
}

struct AssemblySolidCache {
    entries: HashMap<SolidCacheKey, CachedLocalPart>,
    tick: u64,
    hits: u64,
    misses: u64,
}

impl AssemblySolidCache {
    fn new() -> Self {
        Self {
            entries: HashMap::new(),
            tick: 0,
            hits: 0,
            misses: 0,
        }
    }

    fn next_tick(&mut self) -> u64 {
        self.tick = self.tick.wrapping_add(1);
        self.tick
    }

    fn insert_lru(&mut self, key: SolidCacheKey, mut entry: CachedLocalPart) {
        entry.last_used = self.next_tick();
        if !self.entries.contains_key(&key)
            && self.entries.len() >= MAX_ASSEMBLY_SOLID_CACHE_ENTRIES
        {
            if let Some(oldest_key) = self
                .entries
                .iter()
                .min_by_key(|(_, v)| v.last_used)
                .map(|(k, _)| k.clone())
            {
                self.entries.remove(&oldest_key);
            }
        }
        self.entries.insert(key, entry);
    }
}

fn assembly_solid_cache() -> &'static Mutex<AssemblySolidCache> {
    static CACHE: OnceLock<Mutex<AssemblySolidCache>> = OnceLock::new();
    CACHE.get_or_init(|| Mutex::new(AssemblySolidCache::new()))
}

/// Clears the global thread-safe assembly B-Rep solid cache.
pub fn clear_assembly_solid_cache() {
    if let Ok(mut guard) = assembly_solid_cache().lock() {
        guard.entries.clear();
        guard.hits = 0;
        guard.misses = 0;
        guard.tick = 0;
    }
}

/// Returns `(cached_entries, cache_hits, cache_misses)` for the global assembly B-Rep cache.
pub fn assembly_solid_cache_stats() -> (usize, u64, u64) {
    match assembly_solid_cache().lock() {
        Ok(guard) => (guard.entries.len(), guard.hits, guard.misses),
        Err(_) => (0, 0, 0),
    }
}

/// Deterministic 128-bit double-FNV1a hash over canonical byte slices (no random seed).
fn hash_bytes_128(bytes: &[u8]) -> (u64, u64) {
    let mut h1: u64 = 0xcbf29ce484222325;
    let mut h2: u64 = 0x84222325cbf29ce4;
    for &b in bytes {
        h1 ^= b as u64;
        h1 = h1.wrapping_mul(0x100000001b3);
        h2 = h2.wrapping_mul(0x00000100000001b3);
        h2 ^= (b as u64).wrapping_add(0x9e);
    }
    (h1, h2)
}

fn embedded_part_cache_key(part: &PartDocument) -> Option<SolidCacheKey> {
    // Hash strictly the geometry-determining state so identical parts with different document names
    // or display materials share both the OCCT B-Rep cache and 1-draw-call GPU instancing batches.
    let mut bytes = serde_json::to_vec(&(
        &part.features,
        &part.parameters,
        &part.parameter_bindings,
        part.rollback_count,
    ))
    .ok()?;
    // Mix external file metadata for any unsuppressed ImportedStep features so modifying an
    // external STEP file on disk immediately invalidates cached EmbeddedPart solids!
    for feat in &part.features {
        if feat.suppressed {
            continue;
        }
        if let crate::FeatureKind::ImportedStep { path } = &feat.kind {
            let p = Path::new(path);
            let canon = std::fs::canonicalize(p).unwrap_or_else(|_| p.to_path_buf());
            bytes.extend_from_slice(b"|STEP:");
            bytes.extend_from_slice(canon.to_string_lossy().as_bytes());
            if let Ok(meta) = std::fs::metadata(p) {
                bytes.extend_from_slice(&meta.len().to_le_bytes());
                let (secs, nanos) = meta
                    .modified()
                    .ok()
                    .and_then(|t| t.duration_since(UNIX_EPOCH).ok())
                    .map(|d| (d.as_secs(), d.subsec_nanos()))
                    .unwrap_or((0, 0));
                bytes.extend_from_slice(&secs.to_le_bytes());
                bytes.extend_from_slice(&nanos.to_le_bytes());
            } else {
                bytes.extend_from_slice(b"|MISSING");
            }
        }
    }
    let (h1, h2) = hash_bytes_128(&bytes);
    Some(SolidCacheKey::EmbeddedPart {
        h1,
        h2,
        len: bytes.len(),
    })
}

fn step_file_cache_key(path: &Path) -> Option<SolidCacheKey> {
    let meta = std::fs::metadata(path).ok()?;
    let file_len = meta.len();
    let (mtime_secs, mtime_nanos) = meta
        .modified()
        .ok()
        .and_then(|t| t.duration_since(UNIX_EPOCH).ok())
        .map(|d| (d.as_secs(), d.subsec_nanos()))
        .unwrap_or((0, 0));
    let key_path = std::fs::canonicalize(path).unwrap_or_else(|_| path.to_path_buf());
    Some(SolidCacheKey::StepFile {
        path: key_path,
        file_len,
        mtime_secs,
        mtime_nanos,
    })
}

fn lookup_cached_part(
    key: &SolidCacheKey,
    deflection_bits: u64,
) -> Option<(BrepSolid, MassProperties, Option<RenderMesh>, Vec<String>)> {
    let mut guard = assembly_solid_cache().lock().ok()?;
    let tick = guard.next_tick();
    let entry = guard.entries.get_mut(key)?;
    entry.last_used = tick;
    let solid = entry.solid.deep_copy().ok()?;
    let mp = entry.mass_props;
    let mesh = entry
        .meshes
        .iter()
        .find(|(bits, _)| *bits == deflection_bits)
        .map(|(_, m)| m.clone());
    let diags = entry.diagnostics.clone();
    guard.hits = guard.hits.wrapping_add(1);
    Some((solid, mp, mesh, diags))
}

fn record_cache_miss() {
    if let Ok(mut guard) = assembly_solid_cache().lock() {
        guard.misses = guard.misses.wrapping_add(1);
    }
}

fn insert_cached_part(
    key: SolidCacheKey,
    solid: &BrepSolid,
    mass_props: MassProperties,
    mesh: Option<(u64, RenderMesh)>,
    diagnostics: Vec<String>,
) {
    let Ok(solid_copy) = solid.deep_copy() else {
        return;
    };
    let mut meshes = Vec::new();
    if let Some(m) = mesh {
        meshes.push(m);
    }
    if let Ok(mut guard) = assembly_solid_cache().lock() {
        guard.insert_lru(
            key,
            CachedLocalPart {
                solid: solid_copy,
                mass_props,
                meshes,
                diagnostics,
                last_used: 0,
            },
        );
    }
}

fn store_cached_mesh(key: &SolidCacheKey, deflection_bits: u64, mesh: RenderMesh) {
    if let Ok(mut guard) = assembly_solid_cache().lock() {
        if let Some(entry) = guard.entries.get_mut(key) {
            if !entry.meshes.iter().any(|(b, _)| *b == deflection_bits) {
                if entry.meshes.len() >= MAX_MESH_DEFLECTIONS_PER_ENTRY {
                    entry.meshes.remove(0);
                }
                entry.meshes.push((deflection_bits, mesh));
            }
        }
    }
}

#[inline]
fn is_zero_vec3(v: [f64; 3]) -> bool {
    v[0].abs() < 1e-9 && v[1].abs() < 1e-9 && v[2].abs() < 1e-9
}

#[inline]
fn translate_mass_props(mp: &MassProperties, p: [f64; 3]) -> MassProperties {
    let mut out = *mp;
    out.center_of_mass = v3_add(mp.center_of_mass, p);
    out.bbox_min = v3_add(mp.bbox_min, p);
    out.bbox_max = v3_add(mp.bbox_max, p);
    out
}

/// Branch-and-bound predicate deciding whether a provably non-overlapping pair
/// (`aabb_dist > INTERFERENCE_AABB_EPS_MM`) can safely skip OCCT `BRepExtrema`.
///
/// Exactness guarantee:
/// - Whenever `aabb_dist <= INTERFERENCE_AABB_EPS_MM`, never prunes (must check interference).
/// - Whenever `aabb_dist <= EXACT_CLEARANCE_RADIUS_MM` (50 mm), never prunes (exact near clearance).
/// - Whenever `best_min_clearance` is `None` or `aabb_dist < best`, never prunes (exact global min clearance).
#[inline]
fn should_prune_exact_distance(aabb_dist: f64, best_min_clearance: Option<f64>) -> bool {
    if aabb_dist <= INTERFERENCE_AABB_EPS_MM || aabb_dist <= EXACT_CLEARANCE_RADIUS_MM {
        return false;
    }
    match best_min_clearance {
        Some(best) => aabb_dist >= best,
        None => false,
    }
}

pub const ASSEMBLY_SCHEMA_VERSION: u32 = 1;

pub type ComponentId = u32;
pub type MateId = u32;

#[derive(Debug, Clone, Serialize, Deserialize)]
pub enum ComponentSource {
    EmbeddedPart(Box<PartDocument>),
    StepFile { path: PathBuf },
    SubAssembly(Box<AssemblyDocument>),
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct AssemblyComponent {
    pub id: ComponentId,
    pub name: String,
    #[serde(default)]
    pub part_number: String,
    pub source: ComponentSource,
    #[serde(default)]
    pub translation_mm: [f64; 3],
    #[serde(default)]
    pub rotation_deg: [f64; 3],
    #[serde(default)]
    pub fixed: bool,
    #[serde(default)]
    pub flexible: bool,
    #[serde(default)]
    pub suppressed: bool,
    #[serde(default = "default_comp_color")]
    pub color: [f32; 3],
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub material: Option<MaterialKind>,
}

fn default_comp_color() -> [f32; 3] {
    [0.72, 0.76, 0.80]
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum MateAxis {
    X,
    Y,
    Z,
}

impl MateAxis {
    pub fn unit_vec(self) -> [f64; 3] {
        match self {
            MateAxis::X => [1.0, 0.0, 0.0],
            MateAxis::Y => [0.0, 1.0, 0.0],
            MateAxis::Z => [0.0, 0.0, 1.0],
        }
    }
}

/// Local 3D geometric reference (point + unit axis) attached in a component's own body frame
/// (e.g. a planar face centroid + normal, or a cylindrical bore axis).
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct MateAnchor {
    pub origin_mm: [f64; 3],
    pub axis: [f64; 3],
}

impl MateAnchor {
    pub fn new(origin_mm: [f64; 3], axis: [f64; 3]) -> Self {
        Self {
            origin_mm,
            axis: v3_norm(axis),
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub enum MateKind {
    Rigid {
        offset_mm: [f64; 3],
    },
    Coincident {
        axis: MateAxis,
        offset_mm: f64,
    },
    Concentric {
        axis: MateAxis,
    },
    Distance {
        axis: MateAxis,
        distance_mm: f64,
    },
    /// Revolute (hinge) joint: constrains all 3 translations + 2 axis tilts (5 DOF),
    /// leaving 1 rotational DOF free about the mate axis.
    Revolute {
        axis: MateAxis,
        #[serde(default)]
        axial_offset_mm: f64,
    },
    /// Prismatic (slider) joint: constrains 2 transverse translations + all 3 rotations (5 DOF),
    /// leaving 1 translational DOF free along the mate axis.
    Slider {
        axis: MateAxis,
        #[serde(default)]
        angle_deg: f64,
    },
    Parallel {
        axis: MateAxis,
    },
    Perpendicular {
        axis: MateAxis,
    },
    Angle {
        axis: MateAxis,
        angle_deg: f64,
    },
    LimitDistance {
        axis: MateAxis,
        min_mm: f64,
        max_mm: f64,
    },
    GearRatio {
        axis: MateAxis,
        ratio: f64,
    },
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum ComponentDofStatus {
    Fixed,
    FullyConstrained,
    UnderConstrained(u8),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum AssemblySolveStatus {
    FullyConstrained,
    UnderConstrained,
    OverConstrained,
    Inconsistent,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum MateStatus {
    Satisfied,
    Redundant,
    Conflicting,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MateDiagnostic {
    pub mate_id: MateId,
    #[serde(default)]
    pub mate_index: usize,
    pub name: String,
    pub status: MateStatus,
    /// Diagnostic severity: `"ok"`, `"warning"`, or `"error"`.
    #[serde(default)]
    pub severity: String,
    /// Human-readable German root-cause explanation for conflicting or redundant mates.
    #[serde(default)]
    pub cause_de: String,
    /// Actionable German repair suggestion.
    #[serde(default)]
    pub suggestion_de: String,
    /// Strictly linear position residual in millimetres (never mixed with degrees).
    pub residual_mm: f64,
    /// Strictly angular orientation residual in degrees.
    #[serde(default)]
    pub angular_residual_deg: f64,
}

/// Assembly-level machining feature applied in world space across assembled component solids.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub enum AssemblyFeature {
    CutHole {
        name: String,
        origin: [f64; 3],
        axis_dir: [f64; 3],
        diameter_mm: f64,
        depth_mm: f64,
        #[serde(default)]
        target_components: Vec<String>,
    },
}

fn default_one() -> usize {
    1
}

/// Parametric assembly-level component pattern or mirror expanded during `solve_and_build`.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub enum AssemblyPattern {
    Linear {
        id: u32,
        name: String,
        source_component_id: ComponentId,
        dir_1: [f64; 3],
        step_1_mm: f64,
        count_1: usize,
        #[serde(default)]
        dir_2: [f64; 3],
        #[serde(default)]
        step_2_mm: f64,
        #[serde(default = "default_one")]
        count_2: usize,
    },
    Circular {
        id: u32,
        name: String,
        source_component_id: ComponentId,
        axis_origin: [f64; 3],
        axis_dir: [f64; 3],
        count: usize,
        total_angle_deg: f64,
    },
    Mirror {
        id: u32,
        name: String,
        source_component_id: ComponentId,
        plane_origin: [f64; 3],
        plane_normal: [f64; 3],
    },
}

impl AssemblyPattern {
    pub fn id(&self) -> u32 {
        match self {
            AssemblyPattern::Linear { id, .. }
            | AssemblyPattern::Circular { id, .. }
            | AssemblyPattern::Mirror { id, .. } => *id,
        }
    }

    pub fn name(&self) -> &str {
        match self {
            AssemblyPattern::Linear { name, .. }
            | AssemblyPattern::Circular { name, .. }
            | AssemblyPattern::Mirror { name, .. } => name.as_str(),
        }
    }

    pub fn source_component_id(&self) -> ComponentId {
        match self {
            AssemblyPattern::Linear {
                source_component_id,
                ..
            }
            | AssemblyPattern::Circular {
                source_component_id,
                ..
            }
            | AssemblyPattern::Mirror {
                source_component_id,
                ..
            } => *source_component_id,
        }
    }
}

/// Motion sweep type for kinematic interference & clearance studies.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum MotionKind {
    RotateDeg,
    TranslateMm,
}

/// Per-frame collision & clearance evaluation produced by [`run_motion_study`].
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MotionFrameResult {
    pub step_index: usize,
    pub value: f64,
    pub has_collision: bool,
    pub collision_count: usize,
    pub max_interference_volume_mm3: f64,
    pub min_clearance_mm: Option<f64>,
    pub colliding_pairs: Vec<(String, String)>,
}

/// Full multi-frame kinematic sweep report returned by [`run_motion_study`].
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MotionStudyReport {
    pub component_id: String,
    pub component_name: String,
    pub kind: MotionKind,
    pub start_val: f64,
    pub end_val: f64,
    pub steps: usize,
    pub frames: Vec<MotionFrameResult>,
    pub any_collision: bool,
    pub first_collision_value: Option<f64>,
    pub overall_min_clearance_mm: Option<f64>,
    pub elapsed_ms: f64,
    pub warnings: Vec<String>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct AssemblyMate {
    pub id: MateId,
    pub name: String,
    pub comp_a: ComponentId,
    pub comp_b: ComponentId,
    pub kind: MateKind,
    #[serde(default)]
    pub anchor_a: Option<MateAnchor>,
    #[serde(default)]
    pub anchor_b: Option<MateAnchor>,
    #[serde(default)]
    pub suppressed: bool,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum InContextSource {
    /// Reads an evaluated global parameter from the source component's `PartDocument::parameters`.
    GlobalParam { name: String },
    /// Reads a primary numeric dimension (`depth_mm`, `diameter_mm`, `radius_mm`, `thickness_mm`,
    /// `distance_mm`) from a named feature in the source component.
    FeatureDimension { feature_name: String },
    /// Exact built B-Rep bounding-box span along local X (mm).
    BboxSizeX,
    /// Exact built B-Rep bounding-box span along local Y (mm).
    BboxSizeY,
    /// Exact built B-Rep bounding-box span along local Z (mm).
    BboxSizeZ,
    /// Exact built B-Rep bounding-box minimum X (mm).
    BboxMinX,
    /// Exact built B-Rep bounding-box minimum Y (mm).
    BboxMinY,
    /// Exact built B-Rep bounding-box minimum Z (mm).
    BboxMinZ,
    /// Exact built B-Rep bounding-box maximum X (mm).
    BboxMaxX,
    /// Exact built B-Rep bounding-box maximum Y (mm).
    BboxMaxY,
    /// Exact built B-Rep bounding-box maximum Z (mm).
    BboxMaxZ,
}

fn default_link_scale() -> f64 {
    1.0
}

/// Top-Down In-Context parametric cross-part reference inside an assembly.
///
/// During `AssemblyDocument::solve_and_build`, links are evaluated in topological order
/// (`source_comp_id -> target_comp_id`) with cycle detection, propagating
/// `applied = source_value * scale + offset_mm` into `target_part.parameters[target_param]`
/// before dependent components are rebuilt.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct InContextLink {
    pub id: u32,
    pub name: String,
    pub source_comp_id: ComponentId,
    pub source: InContextSource,
    pub target_comp_id: ComponentId,
    /// Global parameter name updated on the target `EmbeddedPart`.
    pub target_param: String,
    #[serde(default = "default_link_scale")]
    pub scale: f64,
    #[serde(default)]
    pub offset_mm: f64,
    #[serde(default)]
    pub suppressed: bool,
}

/// Evaluation record for a single Top-Down In-Context reference link during assembly build.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct InContextResolvedLink {
    pub link_id: u32,
    pub name: String,
    pub source_comp_id: ComponentId,
    pub target_comp_id: ComponentId,
    pub target_param: String,
    pub source_value: Option<f64>,
    pub applied_value: Option<f64>,
    pub ok: bool,
    pub error: Option<String>,
}

/// Named assembly configuration snapshotting component/mate suppression states, mate numeric
/// overrides (e.g. open/closed jaw stroke or angle), and exploded display factor.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AssemblyConfiguration {
    pub name: String,
    #[serde(default)]
    pub description: String,
    #[serde(default)]
    pub suppressed_components: Vec<ComponentId>,
    #[serde(default)]
    pub suppressed_mates: Vec<MateId>,
    #[serde(default)]
    pub mate_value_overrides: std::collections::BTreeMap<MateId, f64>,
    #[serde(default)]
    pub exploded_factor: Option<f64>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct AssemblyDocument {
    #[serde(default = "default_asm_version")]
    pub schema_version: u32,
    pub name: String,
    pub components: Vec<AssemblyComponent>,
    #[serde(default)]
    pub mates: Vec<AssemblyMate>,
    #[serde(default)]
    pub patterns: Vec<AssemblyPattern>,
    #[serde(default)]
    pub assembly_features: Vec<AssemblyFeature>,
    #[serde(default)]
    pub in_context_links: Vec<InContextLink>,
    #[serde(default)]
    pub configurations: Vec<AssemblyConfiguration>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub active_configuration: Option<String>,
    #[serde(default)]
    pub exploded_factor: f64,
    #[serde(default = "default_next_id")]
    next_comp_id: ComponentId,
    #[serde(default = "default_next_id")]
    next_mate_id: MateId,
    #[serde(default = "default_next_id")]
    next_pattern_id: u32,
    #[serde(default = "default_next_id")]
    next_link_id: u32,
}

fn default_asm_version() -> u32 {
    ASSEMBLY_SCHEMA_VERSION
}

fn default_next_id() -> u32 {
    1
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct AssemblyCollision {
    pub comp_a_id: ComponentId,
    pub comp_a_name: String,
    pub comp_b_id: ComponentId,
    pub comp_b_name: String,
    pub report: CollisionReport,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct BomItem {
    pub item_no: usize,
    pub part_number: String,
    pub name: String,
    pub material: String,
    pub quantity: usize,
    pub unit_mass_grams: f64,
    pub total_mass_grams: f64,
    pub volume_cm3: f64,
}

#[derive(Debug, Clone, Serialize)]
pub struct ComponentRenderData {
    pub id: ComponentId,
    pub name: String,
    pub part_number: String,
    pub color: [f32; 3],
    pub translation_mm: [f64; 3],
    pub rotation_deg: [f64; 3],
    pub mass_grams: f64,
    pub volume_mm3: f64,
    pub interferes: bool,
    /// Content-addressed geometry batch key shared by identical parts and non-mirrored pattern
    /// instances for 1-draw-call GPU instancing in `hainbuch-app`.
    pub geometry_key: u64,
    /// Shared untransformed part-local mesh for GPU instancing (when rigid-transform instancing applies).
    #[serde(skip)]
    pub local_mesh: Option<std::sync::Arc<RenderMesh>>,
    pub mesh: RenderMesh,
}

/// Built, world-positioned component solid with its display name, part number, and RGB color
/// for flat named + colored AP214 XDE assembly STEP export.
pub struct BuiltAssemblyPart {
    pub name: String,
    pub part_number: String,
    pub color: [f32; 3],
    pub solid: BrepSolid,
}

pub struct AssemblyBuildOutput {
    pub components: Vec<ComponentRenderData>,
    pub collisions: Vec<AssemblyCollision>,
    pub bom: Vec<BomItem>,
    pub total_mass_grams: f64,
    pub center_of_gravity_mm: [f64; 3],
    pub min_clearance_mm: Option<f64>,
    pub solve_status: AssemblySolveStatus,
    pub total_remaining_dof: usize,
    pub dof_status: HashMap<ComponentId, ComponentDofStatus>,
    pub mate_diagnostics: Vec<MateDiagnostic>,
    /// Maximum linear position residual across all active mates (strictly in mm).
    pub mate_residual_mm: f64,
    /// Maximum angular orientation residual across all active mates (strictly in degrees).
    pub mate_angular_residual_deg: f64,
    pub compound_solid: Option<BrepSolid>,
    /// Exploded display compound built from `display_solid`s when `exploded_factor > 0` (for exploded drawings).
    pub exploded_compound_solid: Option<BrepSolid>,
    pub component_parts: Vec<BuiltAssemblyPart>,
    pub in_context_resolved: Vec<InContextResolvedLink>,
    pub diagnostics: Vec<String>,
    pub elapsed_ms: f64,
}

pub type AssemblySolveOutput = AssemblyBuildOutput;

/// Summary returned after exporting a solved assembly to ROS/MuJoCo/Isaac **URDF** XML + STL meshes.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct UrdfExportReport {
    pub urdf_path: String,
    pub meshes_dir: String,
    pub robot_name: String,
    pub link_count: usize,
    pub joint_count: usize,
    pub total_mass_kg: f64,
    pub mesh_files: Vec<String>,
}

fn sanitize_urdf_ident(raw: &str, fallback: &str) -> String {
    let mut out = String::with_capacity(raw.len());
    for ch in raw.chars() {
        if ch.is_ascii_alphanumeric() || ch == '_' {
            out.push(ch.to_ascii_lowercase());
        } else if (ch == '-' || ch == ' ' || ch == '.' || ch == '/') && !out.ends_with('_') {
            out.push('_');
        }
    }
    let trimmed = out.trim_matches('_').to_string();
    if trimmed.is_empty() {
        fallback.to_string()
    } else if trimmed.chars().next().is_some_and(|c| c.is_ascii_digit()) {
        format!("l_{trimmed}")
    } else {
        trimmed
    }
}

impl AssemblyBuildOutput {
    /// Exports this solved assembly as a flat 1-level named + colored AP214 XDE STEP file.
    pub fn export_assembly_step(
        &self,
        path: &Path,
        assembly_name: &str,
    ) -> Result<(), KernelError> {
        if !self.component_parts.is_empty() {
            let parts: Vec<AssemblyStepPart<'_>> = self
                .component_parts
                .iter()
                .map(|p| {
                    let label = if !p.name.trim().is_empty() {
                        p.name.clone()
                    } else if !p.part_number.trim().is_empty() {
                        p.part_number.clone()
                    } else {
                        "Component".to_string()
                    };
                    AssemblyStepPart {
                        solid: &p.solid,
                        name: label,
                        rgba: [p.color[0], p.color[1], p.color[2], 1.0],
                    }
                })
                .collect();
            BrepSolid::export_assembly_step(path, assembly_name, &parts)
        } else if let Some(ref compound) = self.compound_solid {
            compound.export_step(path)
        } else {
            Err(KernelError {
                code: KernelErrorCode::NullShape,
                message: "Cannot export STEP: assembly produced no geometry".to_string(),
            })
        }
    }

    /// Exports this solved assembly as a ROS / MuJoCo / Isaac-compatible **URDF** XML robot
    /// description (SI meters & kg) together with per-link STL visual/collision meshes.
    ///
    /// - Every built component becomes a `<link>` with exact OCCT mass (kg), center of gravity (m),
    ///   box-equivalent diagonal inertia tensor (`kg*m^2`), RGB material, and STL mesh scaled `0.001`.
    /// - Active `MateKind::Revolute`, `Slider`, `LimitDistance`, `Rigid`, `Coincident`, and `Concentric`
    ///   mates are translated into a cycle-free kinematic `<joint>` tree (`revolute`, `prismatic`, `fixed`).
    pub fn export_urdf(
        &self,
        asm: &AssemblyDocument,
        urdf_path: &Path,
    ) -> Result<UrdfExportReport, String> {
        if self.components.is_empty() || self.component_parts.is_empty() {
            return Err("Cannot export URDF: assembly has no built components".into());
        }
        let parent_dir = urdf_path
            .parent()
            .filter(|p| !p.as_os_str().is_empty())
            .unwrap_or_else(|| Path::new("."));
        std::fs::create_dir_all(parent_dir)
            .map_err(|e| format!("Failed to create URDF output dir: {e}"))?;

        let stem = urdf_path
            .file_stem()
            .and_then(|s| s.to_str())
            .unwrap_or("hainbuch_robot");
        let meshes_rel = format!("{}_meshes", sanitize_urdf_ident(stem, "robot"));
        let meshes_dir = parent_dir.join(&meshes_rel);
        std::fs::create_dir_all(&meshes_dir)
            .map_err(|e| format!("Failed to create URDF meshes dir: {e}"))?;

        let robot_name = sanitize_urdf_ident(&asm.name, "hainbuch_robot");
        let n_links = self.components.len().min(self.component_parts.len());

        // Assign unique sanitized link names per component ID
        let mut used_names: std::collections::HashSet<String> = std::collections::HashSet::new();
        let mut comp_id_to_link: HashMap<ComponentId, String> = HashMap::new();
        let mut link_names: Vec<String> = Vec::with_capacity(n_links);
        for comp in self.components.iter().take(n_links) {
            let base = sanitize_urdf_ident(&comp.name, &format!("link_{}", comp.id));
            let mut candidate = base.clone();
            let mut suffix = 2usize;
            while !used_names.insert(candidate.clone()) {
                candidate = format!("{base}_{suffix}");
                suffix += 1;
            }
            comp_id_to_link.insert(comp.id, candidate.clone());
            link_names.push(candidate);
        }

        let mut xml = String::with_capacity(n_links * 1024);
        xml.push_str("<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n");
        xml.push_str(
            "<!-- Generated by Hainbuch CAD URDF Exporter (SI units: meters, kilograms) -->\n",
        );
        xml.push_str(&format!("<robot name=\"{robot_name}\">\n"));

        let mut mesh_files = Vec::with_capacity(n_links);
        let mut total_mass_kg = 0.0_f64;

        for (i, comp) in self.components.iter().take(n_links).enumerate() {
            let part = &self.component_parts[i];
            let link_name = &link_names[i];
            let stl_filename = format!("{link_name}.stl");
            let stl_abs = meshes_dir.join(&stl_filename);
            part.solid
                .export_stl(&stl_abs, 0.25)
                .map_err(|e| format!("Failed to export URDF STL for '{link_name}': {e}"))?;
            mesh_files.push(stl_abs.to_string_lossy().to_string());

            let mp = part.solid.mass_properties();
            let mass_kg = (comp.mass_grams * 1e-3).max(1e-6);
            total_mass_kg += mass_kg;
            let cog_m = [
                mp.center_of_mass[0] * 1e-3,
                mp.center_of_mass[1] * 1e-3,
                mp.center_of_mass[2] * 1e-3,
            ];
            let dx = ((mp.bbox_max[0] - mp.bbox_min[0]).abs() * 1e-3).max(1e-3);
            let dy = ((mp.bbox_max[1] - mp.bbox_min[1]).abs() * 1e-3).max(1e-3);
            let dz = ((mp.bbox_max[2] - mp.bbox_min[2]).abs() * 1e-3).max(1e-3);
            let ixx = (mass_kg / 12.0) * (dy * dy + dz * dz);
            let iyy = (mass_kg / 12.0) * (dx * dx + dz * dz);
            let izz = (mass_kg / 12.0) * (dx * dx + dy * dy);
            let rel_mesh_uri = format!("{meshes_rel}/{stl_filename}");
            let [r, g, b] = comp.color;

            xml.push_str(&format!(
                "  <link name=\"{link_name}\">\n\
                 \x20\x20\x20\x20<inertial>\n\
                 \x20\x20\x20\x20\x20\x20<origin xyz=\"{:.6} {:.6} {:.6}\" rpy=\"0 0 0\"/>\n\
                 \x20\x20\x20\x20\x20\x20<mass value=\"{:.6}\"/>\n\
                 \x20\x20\x20\x20\x20\x20<inertia ixx=\"{:.8e}\" ixy=\"0\" ixz=\"0\" iyy=\"{:.8e}\" iyz=\"0\" izz=\"{:.8e}\"/>\n\
                 \x20\x20\x20\x20</inertial>\n\
                 \x20\x20\x20\x20<visual>\n\
                 \x20\x20\x20\x20\x20\x20<origin xyz=\"0 0 0\" rpy=\"0 0 0\"/>\n\
                 \x20\x20\x20\x20\x20\x20<geometry>\n\
                 \x20\x20\x20\x20\x20\x20\x20\x20<mesh filename=\"{rel_mesh_uri}\" scale=\"0.001 0.001 0.001\"/>\n\
                 \x20\x20\x20\x20\x20\x20</geometry>\n\
                 \x20\x20\x20\x20\x20\x20<material name=\"{link_name}_mat\">\n\
                 \x20\x20\x20\x20\x20\x20\x20\x20<color rgba=\"{r:.4} {g:.4} {b:.4} 1.0\"/>\n\
                 \x20\x20\x20\x20\x20\x20</material>\n\
                 \x20\x20\x20\x20</visual>\n\
                 \x20\x20\x20\x20<collision>\n\
                 \x20\x20\x20\x20\x20\x20<origin xyz=\"0 0 0\" rpy=\"0 0 0\"/>\n\
                 \x20\x20\x20\x20\x20\x20<geometry>\n\
                 \x20\x20\x20\x20\x20\x20\x20\x20<mesh filename=\"{rel_mesh_uri}\" scale=\"0.001 0.001 0.001\"/>\n\
                 \x20\x20\x20\x20\x20\x20</geometry>\n\
                 \x20\x20\x20\x20</collision>\n\
                 \x20\x20</link>\n",
                cog_m[0], cog_m[1], cog_m[2], mass_kg, ixx, iyy, izz,
            ));
        }

        // Build a valid connected kinematic tree rooted at the first fixed component (or link 0)
        let root_id = asm
            .components
            .iter()
            .find(|c| !c.suppressed && c.fixed && comp_id_to_link.contains_key(&c.id))
            .map(|c| c.id)
            .unwrap_or(self.components[0].id);
        let mut connected: std::collections::HashSet<ComponentId> =
            std::collections::HashSet::new();
        connected.insert(root_id);

        let mut joint_count = 0usize;
        // Pass 1: translate kinematic mates into tree edges whenever one endpoint is connected
        let mut progress = true;
        while progress {
            progress = false;
            for mate in &asm.mates {
                if mate.suppressed {
                    continue;
                }
                let a_in = connected.contains(&mate.comp_a);
                let b_in = connected.contains(&mate.comp_b);
                if a_in == b_in {
                    continue;
                }
                let (parent_id, child_id) = if a_in {
                    (mate.comp_a, mate.comp_b)
                } else {
                    (mate.comp_b, mate.comp_a)
                };
                let (Some(parent_link), Some(child_link)) = (
                    comp_id_to_link.get(&parent_id),
                    comp_id_to_link.get(&child_id),
                ) else {
                    continue;
                };
                connected.insert(child_id);
                progress = true;
                joint_count += 1;

                let jname = sanitize_urdf_ident(&mate.name, &format!("joint_{joint_count}"));
                let jname = format!("{jname}_{joint_count}");
                let (jtype, axis_opt, limits_opt) = match &mate.kind {
                    MateKind::Revolute { axis, .. } => (
                        "revolute",
                        Some(axis.unit_vec()),
                        Some((-std::f64::consts::PI, std::f64::consts::PI)),
                    ),
                    MateKind::Slider { axis, .. } => {
                        ("prismatic", Some(axis.unit_vec()), Some((-0.25, 0.25)))
                    }
                    MateKind::LimitDistance {
                        axis,
                        min_mm,
                        max_mm,
                    } => (
                        "prismatic",
                        Some(axis.unit_vec()),
                        Some((min_mm * 1e-3, max_mm * 1e-3)),
                    ),
                    _ => ("fixed", None, None),
                };

                xml.push_str(&format!(
                    "  <joint name=\"{jname}\" type=\"{jtype}\">\n\
                     \x20\x20\x20\x20<parent link=\"{parent_link}\"/>\n\
                     \x20\x20\x20\x20<child link=\"{child_link}\"/>\n\
                     \x20\x20\x20\x20<origin xyz=\"0 0 0\" rpy=\"0 0 0\"/>\n"
                ));
                if let Some(ax) = axis_opt {
                    xml.push_str(&format!(
                        "    <axis xyz=\"{:.6} {:.6} {:.6}\"/>\n",
                        ax[0], ax[1], ax[2]
                    ));
                }
                if let Some((lo, hi)) = limits_opt {
                    xml.push_str(&format!(
                        "    <limit lower=\"{lo:.6}\" upper=\"{hi:.6}\" effort=\"100.0\" velocity=\"2.0\"/>\n"
                    ));
                }
                xml.push_str("  </joint>\n");
            }
        }

        // Pass 2: attach any remaining unmated/pattern links via fixed joints to root_link
        let root_link = comp_id_to_link[&root_id].clone();
        for i in 0..n_links {
            let cid = self.components[i].id;
            if connected.insert(cid) {
                joint_count += 1;
                let child_link = &link_names[i];
                xml.push_str(&format!(
                    "  <joint name=\"fixed_{child_link}_{joint_count}\" type=\"fixed\">\n\
                     \x20\x20\x20\x20<parent link=\"{root_link}\"/>\n\
                     \x20\x20\x20\x20<child link=\"{child_link}\"/>\n\
                     \x20\x20\x20\x20<origin xyz=\"0 0 0\" rpy=\"0 0 0\"/>\n\
                     \x20\x20</joint>\n"
                ));
            }
        }

        xml.push_str("</robot>\n");
        std::fs::write(urdf_path, &xml).map_err(|e| format!("Failed to write URDF file: {e}"))?;

        Ok(UrdfExportReport {
            urdf_path: urdf_path.to_string_lossy().to_string(),
            meshes_dir: meshes_dir.to_string_lossy().to_string(),
            robot_name,
            link_count: n_links,
            joint_count,
            total_mass_kg,
            mesh_files,
        })
    }
}

impl AssemblyDocument {
    pub fn empty(name: impl Into<String>) -> Self {
        Self {
            schema_version: ASSEMBLY_SCHEMA_VERSION,
            name: name.into(),
            components: Vec::new(),
            mates: Vec::new(),
            patterns: Vec::new(),
            assembly_features: Vec::new(),
            in_context_links: Vec::new(),
            configurations: Vec::new(),
            active_configuration: None,
            exploded_factor: 0.0,
            next_comp_id: 1,
            next_mate_id: 1,
            next_pattern_id: 1,
            next_link_id: 1,
        }
    }

    /// Snapshots the current assembly suppression states, mate values, and exploded factor
    /// into a named `AssemblyConfiguration` (overwriting if a configuration with `name` exists).
    pub fn save_configuration(&mut self, name: impl Into<String>, description: impl Into<String>) {
        let name = name.into();
        let suppressed_components: Vec<ComponentId> = self
            .components
            .iter()
            .filter(|c| c.suppressed)
            .map(|c| c.id)
            .collect();
        let suppressed_mates: Vec<MateId> = self
            .mates
            .iter()
            .filter(|m| m.suppressed)
            .map(|m| m.id)
            .collect();
        let mut mate_value_overrides = std::collections::BTreeMap::new();
        for m in &self.mates {
            let val_opt = match m.kind {
                MateKind::Distance { distance_mm, .. } => Some(distance_mm),
                MateKind::Coincident { offset_mm, .. } => Some(offset_mm),
                MateKind::Angle { angle_deg, .. } => Some(angle_deg),
                MateKind::Revolute {
                    axial_offset_mm, ..
                } => Some(axial_offset_mm),
                MateKind::Slider { angle_deg, .. } => Some(angle_deg),
                _ => None,
            };
            if let Some(v) = val_opt {
                mate_value_overrides.insert(m.id, v);
            }
        }
        let cfg = AssemblyConfiguration {
            name: name.clone(),
            description: description.into(),
            suppressed_components,
            suppressed_mates,
            mate_value_overrides,
            exploded_factor: Some(self.exploded_factor),
        };
        if let Some(existing) = self.configurations.iter_mut().find(|c| c.name == name) {
            *existing = cfg;
        } else {
            self.configurations.push(cfg);
        }
        self.active_configuration = Some(name);
    }

    /// Activates a saved `AssemblyConfiguration` by name, applying component/mate suppressions,
    /// mate numeric overrides, and exploded display factor.
    pub fn activate_configuration(&mut self, name: &str) -> Result<(), String> {
        let Some(cfg) = self
            .configurations
            .iter()
            .find(|c| c.name.eq_ignore_ascii_case(name))
            .cloned()
        else {
            return Err(format!("Baugruppen-Konfiguration '{name}' nicht gefunden"));
        };
        let sup_c: std::collections::HashSet<ComponentId> =
            cfg.suppressed_components.iter().copied().collect();
        let sup_m: std::collections::HashSet<MateId> =
            cfg.suppressed_mates.iter().copied().collect();
        for c in &mut self.components {
            c.suppressed = sup_c.contains(&c.id);
        }
        for m in &mut self.mates {
            m.suppressed = sup_m.contains(&m.id);
            if let Some(&v) = cfg.mate_value_overrides.get(&m.id) {
                if v.is_finite() {
                    match &mut m.kind {
                        MateKind::Distance { distance_mm, .. } => *distance_mm = v,
                        MateKind::Coincident { offset_mm, .. } => *offset_mm = v,
                        MateKind::Angle { angle_deg, .. } => *angle_deg = v,
                        MateKind::Revolute {
                            axial_offset_mm, ..
                        } => *axial_offset_mm = v,
                        MateKind::Slider { angle_deg, .. } => *angle_deg = v,
                        _ => {}
                    }
                }
            }
        }
        if let Some(ef) = cfg.exploded_factor {
            if ef.is_finite() {
                self.exploded_factor = ef.clamp(0.0, 2.5);
            }
        }
        self.active_configuration = Some(cfg.name);
        Ok(())
    }

    pub fn delete_configuration(&mut self, name: &str) -> bool {
        let before = self.configurations.len();
        self.configurations
            .retain(|c| !c.name.eq_ignore_ascii_case(name));
        if self
            .active_configuration
            .as_deref()
            .is_some_and(|a| a.eq_ignore_ascii_case(name))
        {
            self.active_configuration = None;
        }
        self.configurations.len() != before
    }

    /// Registers a Top-Down In-Context cross-part reference link (`source_comp -> target_comp.target_param`).
    #[allow(clippy::too_many_arguments)]
    pub fn add_in_context_link(
        &mut self,
        name: impl Into<String>,
        source_comp_id: ComponentId,
        source: InContextSource,
        target_comp_id: ComponentId,
        target_param: impl Into<String>,
        scale: f64,
        offset_mm: f64,
    ) -> u32 {
        let id = self.next_link_id;
        self.next_link_id += 1;
        self.in_context_links.push(InContextLink {
            id,
            name: name.into(),
            source_comp_id,
            source,
            target_comp_id,
            target_param: target_param.into(),
            scale,
            offset_mm,
            suppressed: false,
        });
        id
    }

    #[allow(clippy::too_many_arguments)]
    pub fn add_part_component(
        &mut self,
        name: impl Into<String>,
        part_number: impl Into<String>,
        part: PartDocument,
        translation_mm: [f64; 3],
        rotation_deg: [f64; 3],
        fixed: bool,
        color: [f32; 3],
    ) -> ComponentId {
        let id = self.next_comp_id;
        self.next_comp_id += 1;
        self.components.push(AssemblyComponent {
            id,
            name: name.into(),
            part_number: part_number.into(),
            source: ComponentSource::EmbeddedPart(Box::new(part)),
            translation_mm,
            rotation_deg,
            fixed,
            flexible: false,
            suppressed: false,
            color,
            material: None,
        });
        id
    }

    #[allow(clippy::too_many_arguments)]
    pub fn add_step_component(
        &mut self,
        name: impl Into<String>,
        part_number: impl Into<String>,
        path: PathBuf,
        translation_mm: [f64; 3],
        rotation_deg: [f64; 3],
        fixed: bool,
        color: [f32; 3],
    ) -> ComponentId {
        let id = self.next_comp_id;
        self.next_comp_id += 1;
        self.components.push(AssemblyComponent {
            id,
            name: name.into(),
            part_number: part_number.into(),
            source: ComponentSource::StepFile { path },
            translation_mm,
            rotation_deg,
            fixed,
            flexible: false,
            suppressed: false,
            color,
            material: None,
        });
        id
    }

    #[allow(clippy::too_many_arguments)]
    pub fn add_subassembly_component(
        &mut self,
        name: impl Into<String>,
        part_number: impl Into<String>,
        sub: AssemblyDocument,
        translation_mm: [f64; 3],
        rotation_deg: [f64; 3],
        fixed: bool,
        color: [f32; 3],
    ) -> ComponentId {
        let id = self.next_comp_id;
        self.next_comp_id += 1;
        self.components.push(AssemblyComponent {
            id,
            name: name.into(),
            part_number: part_number.into(),
            source: ComponentSource::SubAssembly(Box::new(sub)),
            translation_mm,
            rotation_deg,
            fixed,
            flexible: false,
            suppressed: false,
            color,
            material: None,
        });
        id
    }

    #[allow(clippy::too_many_arguments)]
    pub fn add_flexible_subassembly_component(
        &mut self,
        name: impl Into<String>,
        part_number: impl Into<String>,
        sub: AssemblyDocument,
        translation_mm: [f64; 3],
        rotation_deg: [f64; 3],
        fixed: bool,
        color: [f32; 3],
    ) -> ComponentId {
        let id = self.next_comp_id;
        self.next_comp_id += 1;
        self.components.push(AssemblyComponent {
            id,
            name: name.into(),
            part_number: part_number.into(),
            source: ComponentSource::SubAssembly(Box::new(sub)),
            translation_mm,
            rotation_deg,
            fixed,
            flexible: true,
            suppressed: false,
            color,
            material: None,
        });
        id
    }

    /// Toggles whether a sub-assembly component solves flexibly (propagating internal DOF).
    pub fn set_component_flexible(&mut self, comp_id: ComponentId, flexible: bool) -> bool {
        if let Some(c) = self.components.iter_mut().find(|c| c.id == comp_id) {
            c.flexible = flexible;
            true
        } else {
            false
        }
    }

    #[allow(clippy::too_many_arguments)]
    pub fn add_linear_pattern(
        &mut self,
        name: impl Into<String>,
        source_component_id: ComponentId,
        dir_1: [f64; 3],
        step_1_mm: f64,
        count_1: usize,
        dir_2: [f64; 3],
        step_2_mm: f64,
        count_2: usize,
    ) -> u32 {
        let id = self.next_pattern_id;
        self.next_pattern_id += 1;
        self.patterns.push(AssemblyPattern::Linear {
            id,
            name: name.into(),
            source_component_id,
            dir_1,
            step_1_mm,
            count_1,
            dir_2,
            step_2_mm,
            count_2,
        });
        id
    }

    pub fn add_circular_pattern(
        &mut self,
        name: impl Into<String>,
        source_component_id: ComponentId,
        axis_origin: [f64; 3],
        axis_dir: [f64; 3],
        count: usize,
        total_angle_deg: f64,
    ) -> u32 {
        let id = self.next_pattern_id;
        self.next_pattern_id += 1;
        self.patterns.push(AssemblyPattern::Circular {
            id,
            name: name.into(),
            source_component_id,
            axis_origin,
            axis_dir,
            count,
            total_angle_deg,
        });
        id
    }

    pub fn add_mirror_pattern(
        &mut self,
        name: impl Into<String>,
        source_component_id: ComponentId,
        plane_origin: [f64; 3],
        plane_normal: [f64; 3],
    ) -> u32 {
        let id = self.next_pattern_id;
        self.next_pattern_id += 1;
        self.patterns.push(AssemblyPattern::Mirror {
            id,
            name: name.into(),
            source_component_id,
            plane_origin,
            plane_normal,
        });
        id
    }

    pub fn add_mate(
        &mut self,
        name: impl Into<String>,
        comp_a: ComponentId,
        comp_b: ComponentId,
        kind: MateKind,
    ) -> MateId {
        self.add_geometric_mate(name, comp_a, comp_b, kind, None, None)
    }

    pub fn add_geometric_mate(
        &mut self,
        name: impl Into<String>,
        comp_a: ComponentId,
        comp_b: ComponentId,
        kind: MateKind,
        anchor_a: Option<MateAnchor>,
        anchor_b: Option<MateAnchor>,
    ) -> MateId {
        let id = self.next_mate_id;
        self.next_mate_id += 1;
        self.mates.push(AssemblyMate {
            id,
            name: name.into(),
            comp_a,
            comp_b,
            kind,
            anchor_a,
            anchor_b,
            suppressed: false,
        });
        id
    }

    pub fn save_to_file(&self, path: &Path) -> Result<(), CoreError> {
        let mut out = self.clone();
        out.schema_version = ASSEMBLY_SCHEMA_VERSION;
        out.validate()?;
        let json = serde_json::to_string_pretty(&out)?;
        if let Some(parent) = path.parent() {
            if !parent.as_os_str().is_empty() {
                std::fs::create_dir_all(parent)?;
            }
        }
        static TMP_COUNTER: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
        let seq = TMP_COUNTER.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        let stem = path
            .file_name()
            .and_then(|n| n.to_str())
            .unwrap_or("assembly");
        let tmp_path = path.with_file_name(format!(".{stem}.{}.{seq}.tmp", std::process::id()));
        std::fs::write(&tmp_path, json)?;
        if let Err(e) = std::fs::rename(&tmp_path, path) {
            let _ = std::fs::remove_file(&tmp_path);
            return Err(e.into());
        }
        for link in &self.in_context_links {
            if !link.scale.is_finite() || !link.offset_mm.is_finite() {
                return Err(CoreError::InvalidDocument(format!(
                    "In-Context Referenz '{}': scale und offset_mm müssen endlich sein.",
                    link.name
                )));
            }
            if link.target_param.trim().is_empty() {
                return Err(CoreError::InvalidDocument(format!(
                    "In-Context Referenz '{}': target_param darf nicht leer sein.",
                    link.name
                )));
            }
        }
        Ok(())
    }

    pub fn load_from_file(path: &Path) -> Result<Self, CoreError> {
        let json = std::fs::read_to_string(path)?;
        Self::from_json_str(&json)
    }

    pub fn validate(&self) -> Result<(), CoreError> {
        if !self.exploded_factor.is_finite() {
            return Err(CoreError::InvalidDocument(
                "Baugruppe enthält nicht-finiten Explosionsfaktor.".into(),
            ));
        }
        let mut comp_ids: HashSet<ComponentId> = HashSet::with_capacity(self.components.len());
        for c in &self.components {
            if c.id == 0 {
                return Err(CoreError::InvalidDocument(format!(
                    "Komponente '{}' besitzt ungültige ID 0.",
                    c.name
                )));
            }
            if !comp_ids.insert(c.id) {
                return Err(CoreError::InvalidDocument(format!(
                    "Doppelte Komponenten-ID {} in Baugruppe '{}'.",
                    c.id, self.name
                )));
            }
            if !c.translation_mm.iter().all(|v| v.is_finite()) {
                return Err(CoreError::InvalidDocument(format!(
                    "Komponente '{}' (ID {}) besitzt nicht-finite Translation.",
                    c.name, c.id
                )));
            }
            if !c.rotation_deg.iter().all(|v| v.is_finite()) {
                return Err(CoreError::InvalidDocument(format!(
                    "Komponente '{}' (ID {}) besitzt nicht-finite Rotation.",
                    c.name, c.id
                )));
            }
            let q = Quat::from_euler_xyz_deg(c.rotation_deg);
            let q_norm2 = q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;
            if !q.w.is_finite()
                || !q.x.is_finite()
                || !q.y.is_finite()
                || !q.z.is_finite()
                || !q_norm2.is_finite()
                || q_norm2 <= 1e-12
            {
                return Err(CoreError::InvalidDocument(format!(
                    "Komponente '{}' (ID {}) besitzt ungültiges Pose-Quaternion.",
                    c.name, c.id
                )));
            }
            if !c.color.iter().all(|v| v.is_finite()) {
                return Err(CoreError::InvalidDocument(format!(
                    "Komponente '{}' (ID {}) besitzt nicht-finite Farbwerte.",
                    c.name, c.id
                )));
            }
            if let ComponentSource::SubAssembly(sub) = &c.source {
                sub.validate()?;
            }
        }

        let mut mate_ids: HashSet<MateId> = HashSet::with_capacity(self.mates.len());
        for m in &self.mates {
            if !mate_ids.insert(m.id) {
                return Err(CoreError::InvalidDocument(format!(
                    "Doppelte Verknüpfungs-ID {} in Baugruppe '{}'.",
                    m.id, self.name
                )));
            }
            if !comp_ids.contains(&m.comp_a) || !comp_ids.contains(&m.comp_b) {
                return Err(CoreError::InvalidDocument(format!(
                    "Verknüpfung '{}' (ID {}) referenziert unbekannte Komponenten-ID ({}, {}).",
                    m.name, m.id, m.comp_a, m.comp_b
                )));
            }
            if m.comp_a == m.comp_b {
                return Err(CoreError::InvalidDocument(format!(
                    "Verknüpfung '{}' (ID {}) verweist auf dieselbe Komponente {}.",
                    m.name, m.id, m.comp_a
                )));
            }
            for anc in [m.anchor_a, m.anchor_b].into_iter().flatten() {
                if !anc.origin_mm.iter().all(|v| v.is_finite())
                    || !anc.axis.iter().all(|v| v.is_finite())
                    || v3_dot(anc.axis, anc.axis) <= 1e-12
                {
                    return Err(CoreError::InvalidDocument(format!(
                        "Verknüpfung '{}' (ID {}) besitzt ungültigen Ankerpunkt oder Null-Achse.",
                        m.name, m.id
                    )));
                }
            }
            let params_ok = match &m.kind {
                MateKind::Rigid { offset_mm } => offset_mm.iter().all(|v| v.is_finite()),
                MateKind::Coincident { offset_mm, .. } => offset_mm.is_finite(),
                MateKind::Concentric { .. }
                | MateKind::Parallel { .. }
                | MateKind::Perpendicular { .. } => true,
                MateKind::Distance { distance_mm, .. } => distance_mm.is_finite(),
                MateKind::Revolute {
                    axial_offset_mm, ..
                } => axial_offset_mm.is_finite(),
                MateKind::Slider { angle_deg, .. } | MateKind::Angle { angle_deg, .. } => {
                    angle_deg.is_finite()
                }
                MateKind::LimitDistance { min_mm, max_mm, .. } => {
                    min_mm.is_finite() && max_mm.is_finite()
                }
                MateKind::GearRatio { ratio, .. } => ratio.is_finite() && ratio.abs() > 1e-9,
            };
            if !params_ok {
                return Err(CoreError::InvalidDocument(format!(
                    "Verknüpfung '{}' (ID {}) besitzt ungültige Parameter.",
                    m.name, m.id
                )));
            }
        }

        const MAX_PATTERN_INSTANCES: usize = 128;
        let mut pattern_ids: HashSet<u32> = HashSet::with_capacity(self.patterns.len());
        for pat in &self.patterns {
            let pid = pat.id();
            if !pattern_ids.insert(pid) {
                return Err(CoreError::InvalidDocument(format!(
                    "Doppelte Muster-ID {} in Baugruppe '{}'.",
                    pid, self.name
                )));
            }
            let src_id = pat.source_component_id();
            if !comp_ids.contains(&src_id) {
                return Err(CoreError::InvalidDocument(format!(
                    "Muster '{}' (ID {}) referenziert unbekannte Komponenten-ID {}.",
                    pat.name(),
                    pid,
                    src_id
                )));
            }
            match pat {
                AssemblyPattern::Linear {
                    name,
                    dir_1,
                    step_1_mm,
                    count_1,
                    dir_2,
                    step_2_mm,
                    count_2,
                    ..
                } => {
                    if *count_1 == 0
                        || *count_2 == 0
                        || *count_1 > MAX_PATTERN_INSTANCES
                        || *count_2 > MAX_PATTERN_INSTANCES
                        || count_1.saturating_mul(*count_2) > MAX_PATTERN_INSTANCES
                    {
                        return Err(CoreError::InvalidDocument(format!(
                            "Lineares Muster '{name}': Instanzanzahl ({count_1} × {count_2}) muss zwischen 1 und {MAX_PATTERN_INSTANCES} liegen."
                        )));
                    }
                    if !step_1_mm.is_finite()
                        || !step_2_mm.is_finite()
                        || !dir_1.iter().all(|v| v.is_finite())
                        || !dir_2.iter().all(|v| v.is_finite())
                        || v3_dot(*dir_1, *dir_1) <= 1e-12
                        || (*count_2 > 1 && v3_dot(*dir_2, *dir_2) <= 1e-12)
                    {
                        return Err(CoreError::InvalidDocument(format!(
                            "Lineares Muster '{name}': ungültige Richtung oder nicht-finiter Abstand."
                        )));
                    }
                }
                AssemblyPattern::Circular {
                    name,
                    axis_origin,
                    axis_dir,
                    count,
                    total_angle_deg,
                    ..
                } => {
                    if *count == 0 || *count > MAX_PATTERN_INSTANCES {
                        return Err(CoreError::InvalidDocument(format!(
                            "Kreismuster '{name}': Instanzanzahl ({count}) muss zwischen 1 und {MAX_PATTERN_INSTANCES} liegen."
                        )));
                    }
                    if !axis_origin.iter().all(|v| v.is_finite())
                        || !axis_dir.iter().all(|v| v.is_finite())
                        || v3_dot(*axis_dir, *axis_dir) <= 1e-12
                        || !total_angle_deg.is_finite()
                        || total_angle_deg.abs() > 360.0
                    {
                        return Err(CoreError::InvalidDocument(format!(
                            "Kreismuster '{name}': ungültige Drehachse oder Gesamtwinkel."
                        )));
                    }
                }
                AssemblyPattern::Mirror {
                    name,
                    plane_origin,
                    plane_normal,
                    ..
                } => {
                    if !plane_origin.iter().all(|v| v.is_finite())
                        || !plane_normal.iter().all(|v| v.is_finite())
                        || v3_dot(*plane_normal, *plane_normal) <= 1e-12
                    {
                        return Err(CoreError::InvalidDocument(format!(
                            "Spiegelmuster '{name}': ungültige Spiegelebene oder Nullnormale."
                        )));
                    }
                }
            }
        }
        for link in &self.in_context_links {
            if !link.scale.is_finite() || !link.offset_mm.is_finite() {
                return Err(CoreError::InvalidDocument(format!(
                    "In-Context Referenz '{}': scale und offset_mm müssen endlich sein.",
                    link.name
                )));
            }
            if link.target_param.trim().is_empty() {
                return Err(CoreError::InvalidDocument(format!(
                    "In-Context Referenz '{}': target_param darf nicht leer sein.",
                    link.name
                )));
            }
        }
        Ok(())
    }

    pub fn from_json_str(s: &str) -> Result<Self, CoreError> {
        let mut doc: Self = serde_json::from_str(s)?;
        if doc.schema_version > ASSEMBLY_SCHEMA_VERSION {
            return Err(CoreError::UnsupportedVersion {
                found: doc.schema_version,
                supported: ASSEMBLY_SCHEMA_VERSION,
            });
        }
        doc.validate()?;
        let max_cid = doc.components.iter().map(|c| c.id).max().unwrap_or(0);
        if doc.next_comp_id <= max_cid {
            doc.next_comp_id = max_cid + 1;
        }
        let max_mid = doc.mates.iter().map(|m| m.id).max().unwrap_or(0);
        if doc.next_mate_id <= max_mid {
            doc.next_mate_id = max_mid + 1;
        }
        let max_pid = doc.patterns.iter().map(|p| p.id()).max().unwrap_or(0);
        if doc.next_pattern_id <= max_pid {
            doc.next_pattern_id = max_pid + 1;
        }
        let max_lid = doc.in_context_links.iter().map(|l| l.id).max().unwrap_or(0);
        if doc.next_link_id <= max_lid {
            doc.next_link_id = max_lid + 1;
        }
        Ok(doc)
    }

    /// Industrial Hainbuch TOPlus clamping system assembly preset (4 constrained parts, 0 collisions).
    pub fn sample_hainbuch_chuck_assembly() -> Self {
        use crate::{BasePlane, FeatureKind, PlaneRef};
        use hainbuch_sketch::Sketch2D;

        let mut asm = Self::empty("Hainbuch_Spannsystem_TOPlus_65");

        // 1. Base Clamping Flange (Fixed)
        let flange = PartDocument::sample_hainbuch_flange();
        let flange_id = asm.add_part_component(
            "Spannflansch DN110",
            "HB-1001-DN110",
            flange,
            [0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
            true,
            [0.72, 0.76, 0.81],
        );

        // 2. Clamping Collet Head (SK65) seated cleanly above flange (Y = 36.2 mm)
        let mut collet = PartDocument::empty("Spannkopf_SK65");
        collet.material = MaterialKind::AlloySteel42CrMo4;
        collet.push_feature(
            "Außenkegel",
            FeatureKind::LoftConic {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                bottom_dia_mm: 66.0,
                mid_dia_mm: 56.0,
                top_dia_mm: 46.0,
                height_mm: 42.0,
                ruled: false,
            },
        );
        collet.push_feature(
            "Spannbohrung Ø30",
            FeatureKind::HoleWizard {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                x_mm: 0.0,
                y_mm: 0.0,
                diameter_mm: 30.0,
                depth_mm: 55.0,
                through_all: true,
                counterbore_dia_mm: 0.0,
                counterbore_depth_mm: 0.0,
                thread_designation: None,
                countersink_dia_mm: 0.0,
                countersink_angle_deg: 90.0,
                modeled_thread_3d: false,
            },
        );
        let collet_id = asm.add_part_component(
            "Spannkopf SK65",
            "HB-2040-SK65",
            collet,
            [0.0, 46.5, 0.0],
            [0.0, 0.0, 0.0],
            false,
            [0.36, 0.40, 0.46],
        );

        // 3. Precision Workpiece Shaft Ø28 seated cleanly inside the Ø30 collet bore
        let mut shaft = PartDocument::empty("Werkstueck_Welle_D28");
        shaft.material = MaterialKind::BrassCuZn39Pb3;
        let mut sk_shaft = Sketch2D::new();
        sk_shaft.add_circle(0.0, 0.0, 14.0, false);
        let sk_sid = shaft.push_feature(
            "Wellenprofil Ø28",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk_shaft,
            },
        );
        shaft.push_feature(
            "Welle austragen",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_sid,
                depth_mm: 58.0,
                symmetric: false,
                reverse: false,
            },
        );
        let shaft_id = asm.add_part_component(
            "Werkstück Welle Ø28",
            "WK-0280-CU",
            shaft,
            [0.0, 44.0, 0.0],
            [0.0, 0.0, 0.0],
            false,
            [0.82, 0.67, 0.32],
        );

        // 4. Lower Hainbuch Protective Collar Ring below flange
        let mut ring = PartDocument::empty("Schutzring_DN110");
        ring.material = MaterialKind::Aluminum6061;
        let mut sk_ring = Sketch2D::new();
        sk_ring.add_circle(0.0, 0.0, 56.0, false);
        let sk_rid = ring.push_feature(
            "Ringprofil",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk_ring,
            },
        );
        ring.push_feature(
            "Ring austragen",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_rid,
                depth_mm: 10.0,
                symmetric: false,
                reverse: false,
            },
        );
        ring.push_feature(
            "Innenbohrung Ø82",
            FeatureKind::HoleWizard {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                x_mm: 0.0,
                y_mm: 0.0,
                diameter_mm: 82.0,
                depth_mm: 20.0,
                through_all: true,
                counterbore_dia_mm: 0.0,
                counterbore_depth_mm: 0.0,
                thread_designation: None,
                countersink_dia_mm: 0.0,
                countersink_angle_deg: 90.0,
                modeled_thread_3d: false,
            },
        );
        let ring_id = asm.add_part_component(
            "Hainbuch Schutzring",
            "HB-3090-RED",
            ring,
            [0.0, -10.5, 0.0],
            [0.0, 0.0, 0.0],
            false,
            [0.78, 0.14, 0.20],
        );

        // Kinematic Mates
        asm.add_mate(
            "Konzentrisch Flansch–Spannkopf",
            flange_id,
            collet_id,
            MateKind::Concentric { axis: MateAxis::Y },
        );
        asm.add_mate(
            "Auflage Flansch–Spannkopf",
            flange_id,
            collet_id,
            MateKind::Distance {
                axis: MateAxis::Y,
                distance_mm: 46.5,
            },
        );
        asm.add_mate(
            "Drehgelenk Spannkopf–Welle",
            collet_id,
            shaft_id,
            MateKind::Revolute {
                axis: MateAxis::Y,
                axial_offset_mm: 7.5,
            },
        );
        asm.add_mate(
            "Konzentrisch Flansch–Schutzring",
            flange_id,
            ring_id,
            MateKind::Concentric { axis: MateAxis::Y },
        );
        asm.add_mate(
            "Abstand Schutzring",
            flange_id,
            ring_id,
            MateKind::Distance {
                axis: MateAxis::Y,
                distance_mm: -10.5,
            },
        );

        asm
    }

    pub fn solve_and_build(&self, linear_deflection: f64) -> AssemblyBuildOutput {
        let t0 = Instant::now();
        let mut diagnostics = Vec::new();

        // 0a. Top-Down In-Context Assembly Reference propagation (topological order + cycle detection)
        let mut working_asm_owned: Option<AssemblyDocument> = None;
        let in_context_resolved = if !self.in_context_links.is_empty() {
            let mut cloned = self.clone();
            let resolved =
                resolve_in_context_links(&mut cloned, linear_deflection, &mut diagnostics);
            working_asm_owned = Some(cloned);
            resolved
        } else {
            Vec::new()
        };
        let active_asm: &AssemblyDocument = working_asm_owned.as_ref().unwrap_or(self);

        // 0b. Flatten flexible SubAssemblies into the parent solver so internal sub-assembly
        // components & mates keep their true internal DOF inside the parent assembly.
        let flattened = flatten_assembly_for_solve(active_asm);
        let solved_comps = &flattened.components;
        let solved_mates = &flattened.mates;

        // 1. Build 6-DOF SE(3) pose state (translation + unit quaternion) for all active components
        let mut pos: HashMap<ComponentId, [f64; 3]> = HashMap::new();
        let mut rot: HashMap<ComponentId, [f64; 3]> = HashMap::new();
        let mut active_ids: std::collections::HashSet<ComponentId> =
            std::collections::HashSet::new();
        let mut fixed_poses: HashMap<ComponentId, Pose3D> = HashMap::new();
        let mut free_index: HashMap<ComponentId, usize> = HashMap::new();
        let mut free_ids: Vec<ComponentId> = Vec::new();
        let mut free_poses: Vec<Pose3D> = Vec::new();
        for c in solved_comps {
            pos.insert(c.id, c.translation_mm);
            rot.insert(c.id, c.rotation_deg);
            active_ids.insert(c.id);
            let p3 = Pose3D {
                t: c.translation_mm,
                q: Quat::from_euler_xyz_deg(c.rotation_deg),
            };
            if !c.fixed {
                let idx = free_ids.len();
                free_index.insert(c.id, idx);
                free_ids.push(c.id);
                free_poses.push(p3);
            } else {
                fixed_poses.insert(c.id, p3);
            }
        }
        let n_vars = free_ids.len() * 6;

        // 2. Real SE(3) Quaternion Tangent-Space Levenberg-Marquardt Jacobian Constraint Solver
        // Characteristic length L_CHAR scales angular residuals (rad) into mm-equivalent units
        // for well-conditioned least-squares solves without mixing units in diagnostics.
        const L_CHAR_MM: f64 = 50.0;
        let comp_meta: HashMap<ComponentId, (&str, bool)> = solved_comps
            .iter()
            .map(|c| (c.id, (c.display_name.as_str(), c.fixed)))
            .collect();
        let active_mates: Vec<(usize, &AssemblyMate)> = solved_mates
            .iter()
            .filter(|(_, m)| {
                !m.suppressed && active_ids.contains(&m.comp_a) && active_ids.contains(&m.comp_b)
            })
            .map(|(orig_idx, m)| (*orig_idx, m))
            .collect();

        let eval_pose = |poses: &[Pose3D], cid: ComponentId| -> Pose3D {
            if let Some(&k) = free_index.get(&cid) {
                poses[k]
            } else {
                fixed_poses[&cid]
            }
        };

        struct ResidualBuf {
            scaled: Vec<f64>,
            raw: Vec<f64>,
            is_ang: Vec<bool>,
        }
        impl ResidualBuf {
            fn lin(&mut self, v_mm: f64) {
                self.scaled.push(v_mm);
                self.raw.push(v_mm);
                self.is_ang.push(false);
            }
            fn ang(&mut self, v_rad: f64) {
                self.scaled.push(v_rad * L_CHAR_MM);
                self.raw.push(v_rad);
                self.is_ang.push(true);
            }
        }

        // Returns (scaled_residuals, raw_residuals, is_angular_rad, mate_spans)
        // Optional `frozen_bases` locks each mate's `(ua, va)` tangent basis during finite-difference
        // Jacobian evaluation so `ortho_basis` threshold switching at `|n[0]| == 0.8` never injects
        // a discontinuous Jacobian jump.
        type ResidualEval = (Vec<f64>, Vec<f64>, Vec<bool>, Vec<(usize, usize)>);
        let eval_residuals_with_bases =
            |poses: &[Pose3D], frozen_bases: Option<&[([f64; 3], [f64; 3])]>| -> ResidualEval {
                let mut buf = ResidualBuf {
                    scaled: Vec::new(),
                    raw: Vec::new(),
                    is_ang: Vec::new(),
                };
                let mut spans = Vec::with_capacity(active_mates.len());

                for (mi, &(_, mate)) in active_mates.iter().enumerate() {
                    let start = buf.scaled.len();
                    let pa_pose = eval_pose(poses, mate.comp_a);
                    let pb_pose = eval_pose(poses, mate.comp_b);

                    let default_axis = match &mate.kind {
                        MateKind::Rigid { .. } => [0.0, 1.0, 0.0],
                        MateKind::Coincident { axis, .. }
                        | MateKind::Concentric { axis }
                        | MateKind::Distance { axis, .. }
                        | MateKind::Revolute { axis, .. }
                        | MateKind::Slider { axis, .. }
                        | MateKind::Parallel { axis }
                        | MateKind::Perpendicular { axis }
                        | MateKind::Angle { axis, .. }
                        | MateKind::LimitDistance { axis, .. }
                        | MateKind::GearRatio { axis, .. } => axis.unit_vec(),
                    };
                    let anc_a = mate
                        .anchor_a
                        .unwrap_or(MateAnchor::new([0.0; 3], default_axis));
                    let anc_b = mate
                        .anchor_b
                        .unwrap_or(MateAnchor::new([0.0; 3], default_axis));

                    // Transform local anchor points & unit axes into world space via exact SO(3) quaternions
                    let wa_p = v3_add(pa_pose.t, pa_pose.q.rot_vec(anc_a.origin_mm));
                    let wb_p = v3_add(pb_pose.t, pb_pose.q.rot_vec(anc_b.origin_mm));
                    let wa_n = v3_norm(pa_pose.q.rot_vec(anc_a.axis));
                    let wb_n = v3_norm(pb_pose.q.rot_vec(anc_b.axis));
                    let (ua, va) = if let Some(fb) = frozen_bases {
                        // Gram-Schmidt re-orthogonalize frozen tangent basis against perturbed wa_n smoothly
                        let u0 = fb[mi].0;
                        let d = v3_dot(u0, wa_n);
                        let u_proj = [
                            u0[0] - d * wa_n[0],
                            u0[1] - d * wa_n[1],
                            u0[2] - d * wa_n[2],
                        ];
                        let u_len = v3_dot(u_proj, u_proj).sqrt();
                        if u_len > 1e-8 {
                            let u = [u_proj[0] / u_len, u_proj[1] / u_len, u_proj[2] / u_len];
                            (u, v3_cross(wa_n, u))
                        } else {
                            ortho_basis(wa_n)
                        }
                    } else {
                        ortho_basis(wa_n)
                    };
                    let dp = v3_sub(wb_p, wa_p);

                    match &mate.kind {
                        MateKind::Rigid { offset_mm } => {
                            let target = v3_add(wa_p, pa_pose.q.rot_vec(*offset_mm));
                            let err_p = v3_sub(wb_p, target);
                            for &e in &err_p {
                                buf.lin(e);
                            }
                            let q_rel = pa_pose.q.conjugate().mul(pb_pose.q);
                            let rv = q_rel.to_rotvec();
                            for &r in &rv {
                                buf.ang(r);
                            }
                        }
                        MateKind::Coincident { offset_mm, .. } => {
                            buf.lin(v3_dot(dp, wa_n) - *offset_mm);
                            let [ea, eb] = axis_align_err(wa_n, wb_n, ua, va);
                            buf.ang(ea);
                            buf.ang(eb);
                        }
                        MateKind::Concentric { .. } => {
                            buf.lin(v3_dot(dp, ua));
                            buf.lin(v3_dot(dp, va));
                            let [ea, eb] = axis_align_err(wa_n, wb_n, ua, va);
                            buf.ang(ea);
                            buf.ang(eb);
                        }
                        MateKind::Distance { distance_mm, .. } => {
                            buf.lin(v3_dot(dp, wa_n) - *distance_mm);
                        }
                        MateKind::Revolute {
                            axial_offset_mm, ..
                        } => {
                            // True Revolute (Hinge) joint: locks all 3 translations + 2 axis tilts = 5 constraints.
                            // Rotation about the mate axis `wa_n` remains FREE (1 rotational DOF).
                            buf.lin(v3_dot(dp, ua));
                            buf.lin(v3_dot(dp, va));
                            buf.lin(v3_dot(dp, wa_n) - *axial_offset_mm);
                            let [ea, eb] = axis_align_err(wa_n, wb_n, ua, va);
                            buf.ang(ea);
                            buf.ang(eb);
                        }
                        MateKind::Slider { angle_deg, .. } => {
                            // True Prismatic (Slider) joint: locks 2 transverse translations + all 3 rotations = 5 constraints.
                            // Translation along the mate axis `wa_n` remains FREE (1 translational DOF).
                            buf.lin(v3_dot(dp, ua));
                            buf.lin(v3_dot(dp, va));
                            let [ea, eb] = axis_align_err(wa_n, wb_n, ua, va);
                            buf.ang(ea);
                            buf.ang(eb);
                            let rel_rad =
                                twist_between_frames(pa_pose.q, anc_a.axis, pb_pose.q, anc_b.axis);
                            buf.ang(wrap_rad(rel_rad - angle_deg.to_radians()));
                        }
                        MateKind::Parallel { .. } => {
                            let [ea, eb] = axis_align_err(wa_n, wb_n, ua, va);
                            buf.ang(ea);
                            buf.ang(eb);
                        }
                        MateKind::Perpendicular { .. } => {
                            buf.ang(v3_dot(wa_n, wb_n).clamp(-1.0, 1.0).asin());
                        }
                        MateKind::Angle { angle_deg, .. } => {
                            let rel_rad =
                                twist_between_frames(pa_pose.q, anc_a.axis, pb_pose.q, anc_b.axis);
                            buf.ang(wrap_rad(rel_rad - angle_deg.to_radians()));
                        }
                        MateKind::LimitDistance { min_mm, max_mm, .. } => {
                            let rel = v3_dot(dp, wa_n);
                            if rel < *min_mm {
                                buf.lin(rel - *min_mm);
                            } else if rel > *max_mm {
                                buf.lin(rel - *max_mm);
                            } else {
                                buf.lin(0.0);
                            }
                        }
                        MateKind::GearRatio { ratio, .. } => {
                            let ta = shaft_spin_angle(pa_pose.q, anc_a.axis);
                            let tb = shaft_spin_angle(pb_pose.q, anc_b.axis);
                            buf.ang(wrap_rad(tb + ta * (*ratio)));
                        }
                    }
                    spans.push((start, buf.scaled.len() - start));
                }
                (buf.scaled, buf.raw, buf.is_ang, spans)
            };
        let eval_residuals = |poses: &[Pose3D]| eval_residuals_with_bases(poses, None);

        let apply_tangent_step = |base: &[Pose3D], dx: &[f64]| -> Vec<Pose3D> {
            let mut out = base.to_vec();
            for k in 0..base.len() {
                out[k].t[0] += dx[6 * k];
                out[k].t[1] += dx[6 * k + 1];
                out[k].t[2] += dx[6 * k + 2];
                // Retract angular step (in rad) onto SO(3) via exponential map
                let w = [
                    dx[6 * k + 3] / L_CHAR_MM,
                    dx[6 * k + 4] / L_CHAR_MM,
                    dx[6 * k + 5] / L_CHAR_MM,
                ];
                out[k].q = Quat::from_rotvec(w).mul(out[k].q).normalized();
            }
            out
        };

        let compute_jacobian = |poses: &[Pose3D], m_rows: usize| -> Vec<f64> {
            let mut jac = vec![0.0_f64; m_rows * n_vars];
            if m_rows == 0 || n_vars == 0 {
                return jac;
            }
            // Freeze each mate's tangent basis `(ua, va)` at the linearization point `poses`
            let frozen_bases: Vec<([f64; 3], [f64; 3])> = active_mates
                .iter()
                .map(|&(_, mate)| {
                    let pa_pose = eval_pose(poses, mate.comp_a);
                    let default_axis = match &mate.kind {
                        MateKind::Rigid { .. } => [0.0, 1.0, 0.0],
                        MateKind::Coincident { axis, .. }
                        | MateKind::Concentric { axis }
                        | MateKind::Distance { axis, .. }
                        | MateKind::Revolute { axis, .. }
                        | MateKind::Slider { axis, .. }
                        | MateKind::Parallel { axis }
                        | MateKind::Perpendicular { axis }
                        | MateKind::Angle { axis, .. }
                        | MateKind::LimitDistance { axis, .. }
                        | MateKind::GearRatio { axis, .. } => axis.unit_vec(),
                    };
                    let anc_a = mate
                        .anchor_a
                        .unwrap_or(MateAnchor::new([0.0; 3], default_axis));
                    let wa_n = v3_norm(pa_pose.q.rot_vec(anc_a.axis));
                    ortho_basis(wa_n)
                })
                .collect();
            let eps = 1e-6_f64;
            let mut dx = vec![0.0_f64; n_vars];
            for c in 0..n_vars {
                dx[c] = eps;
                let pp = apply_tangent_step(poses, &dx);
                dx[c] = -eps;
                let pm = apply_tangent_step(poses, &dx);
                dx[c] = 0.0;
                let (rp, _, _, _) = eval_residuals_with_bases(&pp, Some(&frozen_bases));
                let (rm, _, _, _) = eval_residuals_with_bases(&pm, Some(&frozen_bases));
                let inv_2eps = 0.5 / eps;
                for row in 0..m_rows.min(rp.len()).min(rm.len()) {
                    jac[row * n_vars + c] = (rp[row] - rm[row]) * inv_2eps;
                }
            }
            jac
        };

        let mut lambda = 1e-4_f64;
        if n_vars > 0 && !active_mates.is_empty() {
            for _iter in 0..50 {
                let (r_cur, _, _, _) = eval_residuals(&free_poses);
                let m = r_cur.len();
                if m == 0 {
                    break;
                }
                let max_r = r_cur.iter().map(|v| v.abs()).fold(0.0_f64, f64::max);
                if max_r < 1e-8 {
                    break;
                }
                let cost_cur: f64 = r_cur.iter().map(|v| v * v).sum();
                let jac = compute_jacobian(&free_poses, m);

                // Form H = J^T J + lambda * I and g = -J^T r
                let mut h_mat = vec![0.0_f64; n_vars * n_vars];
                let mut g_vec = vec![0.0_f64; n_vars];
                for i in 0..n_vars {
                    let mut gs = 0.0;
                    for row in 0..m {
                        gs -= jac[row * n_vars + i] * r_cur[row];
                    }
                    g_vec[i] = gs;
                    for j in i..n_vars {
                        let mut s = 0.0;
                        for row in 0..m {
                            s += jac[row * n_vars + i] * jac[row * n_vars + j];
                        }
                        h_mat[i * n_vars + j] = s;
                        h_mat[j * n_vars + i] = s;
                    }
                    h_mat[i * n_vars + i] += lambda;
                }

                let Some(dq) = solve_dense_linear(&mut h_mat, &mut g_vec, n_vars) else {
                    lambda = (lambda * 10.0).min(1e8);
                    continue;
                };
                let max_dq = dq.iter().map(|v| v.abs()).fold(0.0_f64, f64::max);
                if max_dq < 1e-10 {
                    break;
                }

                // Cap single rotational step for global convergence from large initial misorientations
                let mut dq_clamped = dq;
                for k in 0..free_ids.len() {
                    let w_norm = (dq_clamped[6 * k + 3].powi(2)
                        + dq_clamped[6 * k + 4].powi(2)
                        + dq_clamped[6 * k + 5].powi(2))
                    .sqrt()
                        / L_CHAR_MM;
                    if w_norm > 0.7 {
                        let s = 0.7 / w_norm;
                        dq_clamped[6 * k + 3] *= s;
                        dq_clamped[6 * k + 4] *= s;
                        dq_clamped[6 * k + 5] *= s;
                    }
                }

                let poses_try = apply_tangent_step(&free_poses, &dq_clamped);
                let (r_try, _, _, _) = eval_residuals(&poses_try);
                let cost_try: f64 = r_try.iter().map(|v| v * v).sum();
                if cost_try < cost_cur {
                    free_poses = poses_try;
                    lambda = (lambda * 0.3).max(1e-10);
                } else {
                    lambda = (lambda * 5.0).min(1e8);
                }
            }
        }

        // 2b. Jacobian Rank-Based DOF, Redundancy & Separated Linear/Angular Conflict Diagnostics
        let (_r_final_scaled, r_raw_final, is_ang_final, mate_spans) = eval_residuals(&free_poses);
        let m_total = r_raw_final.len();
        let jac_final = compute_jacobian(&free_poses, m_total);

        let mut mate_residual_mm = 0.0_f64;
        let mut mate_angular_residual_deg = 0.0_f64;
        for row in 0..m_total {
            if is_ang_final[row] {
                mate_angular_residual_deg =
                    mate_angular_residual_deg.max(r_raw_final[row].abs().to_degrees());
            } else {
                mate_residual_mm = mate_residual_mm.max(r_raw_final[row].abs());
            }
        }

        // Write solved SE(3) poses back into pos/rot maps (exact Rz*Ry*Rx Euler matching OCCT)
        for (k, &cid) in free_ids.iter().enumerate() {
            pos.insert(cid, free_poses[k].t);
            rot.insert(cid, free_poses[k].q.to_euler_xyz_deg());
        }

        // Filter out strictly-zero inactive rows (e.g. LimitDistance inside valid window) for rank analysis
        let mut active_row_indices: Vec<usize> = Vec::new();
        for row in 0..m_total {
            let row_norm2: f64 = (0..n_vars)
                .map(|c| {
                    let v = jac_final[row * n_vars + c];
                    v * v
                })
                .sum();
            if row_norm2 > 1e-12 {
                active_row_indices.push(row);
            }
        }
        let (jac_rank, null_basis) =
            dense_nullspace_subset(&jac_final, n_vars, &active_row_indices, 1e-6);
        let total_remaining_dof = n_vars.saturating_sub(jac_rank);

        // Per-mate status (Conflicting / Redundant / Satisfied) with separate mm & deg residuals
        let mut mate_diagnostics = Vec::with_capacity(active_mates.len());
        let mut basis_rows: Vec<usize> = Vec::new();
        let mut basis_rank = 0usize;
        let mut any_conflicting = false;
        let mut any_redundant = false;

        for (mi, &(orig_mate_idx, mate)) in active_mates.iter().enumerate() {
            let (start, cnt) = mate_spans[mi];
            let mut m_lin_mm = 0.0_f64;
            let mut m_ang_deg = 0.0_f64;
            for idx in start..start + cnt {
                if is_ang_final[idx] {
                    m_ang_deg = m_ang_deg.max(r_raw_final[idx].abs().to_degrees());
                } else {
                    m_lin_mm = m_lin_mm.max(r_raw_final[idx].abs());
                }
            }

            let mut mate_active_rows = Vec::new();
            for row in start..start + cnt {
                let rn2: f64 = (0..n_vars)
                    .map(|c| {
                        let v = jac_final[row * n_vars + c];
                        v * v
                    })
                    .sum();
                if rn2 > 1e-12 {
                    mate_active_rows.push(row);
                }
            }

            let (comp_a_name, comp_a_fixed) = comp_meta
                .get(&mate.comp_a)
                .copied()
                .unwrap_or(("Komponente A", false));
            let (comp_b_name, comp_b_fixed) = comp_meta
                .get(&mate.comp_b)
                .copied()
                .unwrap_or(("Komponente B", false));

            let (status, severity, cause_de, suggestion_de) = if m_lin_mm > 1e-2 || m_ang_deg > 0.1
            {
                any_conflicting = true;
                diagnostics.push(format!(
                    "Konflikt in Verknüpfung '{}': Restfehler {:.3} mm / {:.2}°",
                    mate.name, m_lin_mm, m_ang_deg
                ));
                let (cause, sugg) = if comp_a_fixed && comp_b_fixed {
                    (
                        format!(
                            "Konflikt in Verknüpfung '{}': Beide Komponenten ('{}' und '{}') sind fixiert (Restfehler {:.3} mm / {:.2}°).",
                            mate.name, comp_a_name, comp_b_name, m_lin_mm, m_ang_deg
                        ),
                        format!(
                            "Fixierung von '{}' aufheben oder Zielwert der Verknüpfung '{}' anpassen.",
                            comp_b_name, mate.name
                        ),
                    )
                } else {
                    (
                        format!(
                            "Konflikt in Verknüpfung '{}' ({} ↔ {}): Restfehler {:.3} mm / {:.2}° widerspricht bestehenden Verknüpfungen.",
                            mate.name, comp_a_name, comp_b_name, m_lin_mm, m_ang_deg
                        ),
                        format!(
                            "Zielwert der Verknüpfung '{}' prüfen oder eine konkurrierende Verknüpfung unterdrücken.",
                            mate.name
                        ),
                    )
                };
                (MateStatus::Conflicting, "error".to_string(), cause, sugg)
            } else if !mate_active_rows.is_empty() {
                let mut candidate_rows = basis_rows.clone();
                candidate_rows.extend_from_slice(&mate_active_rows);
                let new_rank = matrix_rank_subset(&jac_final, n_vars, &candidate_rows, 1e-6);
                let expected = basis_rank + mate_active_rows.len();
                basis_rows = candidate_rows;
                basis_rank = new_rank;
                if new_rank < expected {
                    any_redundant = true;
                    diagnostics.push(format!(
                        "Überbestimmt / Redundant: Verknüpfung '{}' fügt keine neuen unabhängigen Zwangsbedingungen hinzu",
                        mate.name
                    ));
                    (
                        MateStatus::Redundant,
                        "warning".to_string(),
                        format!(
                            "Verknüpfung '{}' ({} ↔ {}) ist redundant / überbestimmt durch bereits definierte Verknüpfungen.",
                            mate.name, comp_a_name, comp_b_name
                        ),
                        format!(
                            "Verknüpfung '{}' unterdrücken oder entfernen, um Überbestimmung zu beseitigen.",
                            mate.name
                        ),
                    )
                } else {
                    (
                        MateStatus::Satisfied,
                        "ok".to_string(),
                        String::new(),
                        String::new(),
                    )
                }
            } else {
                (
                    MateStatus::Satisfied,
                    "ok".to_string(),
                    String::new(),
                    String::new(),
                )
            };

            mate_diagnostics.push(MateDiagnostic {
                mate_id: mate.id,
                mate_index: orig_mate_idx,
                name: mate.name.clone(),
                status,
                severity,
                cause_de,
                suggestion_de,
                residual_mm: m_lin_mm,
                angular_residual_deg: m_ang_deg,
            });
        }

        let solve_status = if any_conflicting {
            AssemblySolveStatus::Inconsistent
        } else if any_redundant || active_row_indices.len() > jac_rank {
            AssemblySolveStatus::OverConstrained
        } else if total_remaining_dof == 0 {
            AssemblySolveStatus::FullyConstrained
        } else {
            AssemblySolveStatus::UnderConstrained
        };

        // Per-component remaining DOF via projection of the global Jacobian right-nullspace
        // ker(J) onto each component's 6 tangent coordinates: dim(pi_k(ker(J))) = rank(N_k).
        // Unlike local 6-column block rank, this correctly detects floating/ungrounded rigid
        // chains (e.g. two unfixed rigidly-mated parts each have 6 remaining DOF, not 0).
        let mut dof_status = HashMap::new();
        let d_null = null_basis.len();
        for c in solved_comps {
            let st = if c.fixed {
                ComponentDofStatus::Fixed
            } else if let Some(&k) = free_index.get(&c.id) {
                if d_null == 0 {
                    ComponentDofStatus::FullyConstrained
                } else {
                    let mut sub = vec![0.0_f64; 6 * d_null];
                    for (j, vec_j) in null_basis.iter().enumerate() {
                        for r in 0..6 {
                            sub[r * d_null + j] = vec_j[6 * k + r];
                        }
                    }
                    let comp_dof = dense_rank(sub, 6, d_null, 1e-6);
                    if comp_dof == 0 {
                        ComponentDofStatus::FullyConstrained
                    } else {
                        ComponentDofStatus::UnderConstrained(comp_dof.min(6) as u8)
                    }
                }
            } else {
                ComponentDofStatus::UnderConstrained(6)
            };
            dof_status.insert(c.id, st);
        }
        // Populate top-level DOF entries for suppressed components and aggregated flexible sub-assemblies
        for c in &self.components {
            if let Some(child_ids) = flattened.flex_children.get(&c.id) {
                let free_ks: Vec<usize> = child_ids
                    .iter()
                    .filter_map(|cid| free_index.get(cid).copied())
                    .collect();
                let st = if free_ks.is_empty() {
                    ComponentDofStatus::Fixed
                } else if d_null == 0 {
                    ComponentDofStatus::FullyConstrained
                } else {
                    let rows = free_ks.len() * 6;
                    let mut sub = vec![0.0_f64; rows * d_null];
                    for (ci, &k) in free_ks.iter().enumerate() {
                        for (j, vec_j) in null_basis.iter().enumerate() {
                            for r in 0..6 {
                                sub[(ci * 6 + r) * d_null + j] = vec_j[6 * k + r];
                            }
                        }
                    }
                    let sub_dof = dense_rank(sub, rows, d_null, 1e-6);
                    if sub_dof == 0 {
                        ComponentDofStatus::FullyConstrained
                    } else {
                        ComponentDofStatus::UnderConstrained(sub_dof.min(255) as u8)
                    }
                };
                dof_status.insert(c.id, st);
            } else {
                dof_status.entry(c.id).or_insert_with(|| {
                    if c.fixed {
                        ComponentDofStatus::Fixed
                    } else {
                        ComponentDofStatus::UnderConstrained(6)
                    }
                });
            }
        }

        // 3. Build local B-Rep solids (via thread-safe LRU cache) and apply solved + exploded transforms
        // Note: `BrepSolid` is `Send`, and all OCCT C++ FFI entrypoints serialize through
        // `g_occt_kernel_mutex` in `hainbuch-kernel`, so B-Rep evaluation runs cleanly on the
        // calling thread while reusing cached B-Rep solids, mass properties, and local meshes.
        struct BuiltComp {
            id: ComponentId,
            root_comp_id: ComponentId,
            is_pattern_instance: bool,
            name: String,
            bom_name: String,
            part_number: String,
            material_name: String,
            density_g_cm3: f64,
            color: [f32; 3],
            translation: [f64; 3],
            assembled_translation: [f64; 3],
            rotation: [f64; 3],
            mass_grams: f64,
            volume_mm3: f64,
            center_of_mass: [f64; 3],
            bbox_min: [f64; 3],
            bbox_max: [f64; 3],
            sub_bom: Option<Vec<BomItem>>,
            solid: BrepSolid,
            display_solid: Option<BrepSolid>,
            geometry_key: u64,
            local_mesh: Option<std::sync::Arc<RenderMesh>>,
        }

        let mut built: Vec<BuiltComp> = Vec::new();
        let active_count = solved_comps.len();
        let exp_f = active_asm.exploded_factor.clamp(0.0, 2.5);
        let deflection_bits = linear_deflection.to_bits();

        for (ord, comp) in solved_comps.iter().enumerate() {
            let (local_solid_opt, local_mp_opt, local_mesh_opt, mat_kind, sub_override, cache_key) =
                match comp.source {
                    ComponentSource::EmbeddedPart(part) => {
                        let key_opt = embedded_part_cache_key(part);
                        if let Some(ref key) = key_opt {
                            if let Some((solid, mp, mesh, diags)) =
                                lookup_cached_part(key, deflection_bits)
                            {
                                for d in diags {
                                    diagnostics.push(format!("{}: {}", comp.display_name, d));
                                }
                                (Some(solid), Some(mp), mesh, part.material, None, key_opt)
                            } else {
                                record_cache_miss();
                                let out = part.rebuild(linear_deflection);
                                let raw_diags: Vec<String> =
                                    out.diagnostics.iter().map(|d| d.message.clone()).collect();
                                for d in &raw_diags {
                                    diagnostics.push(format!("{}: {}", comp.display_name, d));
                                }
                                if let Some(ref solid) = out.solid {
                                    insert_cached_part(
                                        key.clone(),
                                        solid,
                                        out.mass_props,
                                        Some((deflection_bits, out.mesh.clone())),
                                        raw_diags,
                                    );
                                }
                                (
                                    out.solid,
                                    Some(out.mass_props),
                                    Some(out.mesh),
                                    part.material,
                                    None,
                                    key_opt,
                                )
                            }
                        } else {
                            let out = part.rebuild(linear_deflection);
                            for d in &out.diagnostics {
                                diagnostics.push(format!("{}: {}", comp.display_name, d.message));
                            }
                            (
                                out.solid,
                                Some(out.mass_props),
                                Some(out.mesh),
                                part.material,
                                None,
                                None,
                            )
                        }
                    }
                    ComponentSource::StepFile { path } => {
                        let step_mat = comp.material.unwrap_or(MaterialKind::AlloySteel42CrMo4);
                        let key_opt = step_file_cache_key(path);
                        if let Some(ref key) = key_opt {
                            if let Some((solid, mp, mesh, _)) =
                                lookup_cached_part(key, deflection_bits)
                            {
                                (Some(solid), Some(mp), mesh, step_mat, None, key_opt)
                            } else {
                                record_cache_miss();
                                match crate::import_cad_file(path) {
                                    Ok(s) => {
                                        let mp = s.mass_properties();
                                        insert_cached_part(key.clone(), &s, mp, None, Vec::new());
                                        (Some(s), Some(mp), None, step_mat, None, key_opt)
                                    }
                                    Err(e) => {
                                        diagnostics.push(format!(
                                            "{}: STEP-Import fehlgeschlagen ({})",
                                            comp.display_name, e
                                        ));
                                        (None, None, None, step_mat, None, None)
                                    }
                                }
                            }
                        } else {
                            match crate::import_cad_file(path) {
                                Ok(s) => {
                                    let mp = s.mass_properties();
                                    (Some(s), Some(mp), None, step_mat, None, None)
                                }
                                Err(e) => {
                                    diagnostics.push(format!(
                                        "{}: STEP-Import fehlgeschlagen ({})",
                                        comp.display_name, e
                                    ));
                                    (None, None, None, step_mat, None, None)
                                }
                            }
                        }
                    }
                    ComponentSource::SubAssembly(sub) => {
                        let sub_out = sub.solve_and_build(linear_deflection);
                        for d in sub_out.diagnostics {
                            diagnostics.push(format!("{} > {}", comp.display_name, d));
                        }
                        let sub_vol_mm3: f64 = sub_out
                            .bom
                            .iter()
                            .map(|b| b.volume_cm3 * (b.quantity as f64) * 1000.0)
                            .sum();
                        (
                            sub_out.compound_solid,
                            None,
                            None,
                            MaterialKind::AlloySteel42CrMo4,
                            Some((
                                sub_out.total_mass_grams,
                                sub_out.center_of_gravity_mm,
                                sub_vol_mm3,
                                sub_out.bom,
                            )),
                            None,
                        )
                    }
                };
            let Some(local_solid) = local_solid_opt else {
                continue;
            };
            let p = *pos.get(&comp.id).unwrap_or(&comp.translation_mm);
            let r = *rot.get(&comp.id).unwrap_or(&comp.rotation_deg);
            let is_identity = is_zero_vec3(p) && is_zero_vec3(r);
            let is_pure_translation = is_zero_vec3(r);

            // Exploded displacement along spindle Y axis relative to fixed anchor
            let is_exploded = exp_f > 1e-4 && !comp.fixed;
            let display_p = if is_exploded {
                let sign = if p[1] >= 0.0 { 1.0 } else { -1.0 };
                let rank = if active_count > 1 {
                    (ord as f64) * 28.0
                } else {
                    0.0
                };
                [p[0], p[1] + sign * exp_f * (22.0 + rank), p[2]]
            } else {
                p
            };
            let display_is_identity = is_zero_vec3(display_p) && is_zero_vec3(r);

            // Compute content-addressed geometry key & shared untransformed local mesh once
            // BEFORE transforming `local_solid`, enabling 1-draw-call GPU instancing and zero
            // duplicate OCCT tessellations across identical parts & pattern instances.
            let geometry_key = match &cache_key {
                Some(key) => hash_solid_cache_key(key),
                None => (comp.id as u64) | (1u64 << 63),
            };
            let local_mesh_arc = match local_mesh_opt {
                Some(m) => Some(std::sync::Arc::new(m)),
                None => {
                    let m = local_solid.tessellate(linear_deflection, 0.25);
                    if let Some(ref key) = cache_key {
                        store_cached_mesh(key, deflection_bits, m.clone());
                    }
                    Some(std::sync::Arc::new(m))
                }
            };

            // Build transformed display solid only when exploded (avoids redundant OCCT deep_copy!)
            let display_solid = if is_exploded {
                local_solid.transformed(display_p, r).ok()
            } else {
                None
            };

            let assembled = if is_identity {
                local_solid
            } else {
                match local_solid.transformed(p, r) {
                    Ok(s) => s,
                    Err(e) => {
                        diagnostics.push(format!(
                            "{}: Transformation fehlgeschlagen ({})",
                            comp.display_name, e
                        ));
                        continue;
                    }
                }
            };

            let mp = if is_identity {
                local_mp_opt.unwrap_or_else(|| assembled.mass_properties())
            } else if is_pure_translation {
                if let Some(ref lmp) = local_mp_opt {
                    translate_mass_props(lmp, p)
                } else {
                    assembled.mass_properties()
                }
            } else {
                assembled.mass_properties()
            };

            let (mass_grams, volume_mm3, center_of_mass, sub_bom) =
                if let Some((sub_mass, sub_cog_local, sub_vol, sbom)) = sub_override {
                    let world_cog = if sub_mass > 1e-6 {
                        v3_add(p, Quat::from_euler_xyz_deg(r).rot_vec(sub_cog_local))
                    } else {
                        mp.center_of_mass
                    };
                    let vol = if sub_vol > 0.0 {
                        sub_vol
                    } else {
                        mp.volume_mm3
                    };
                    (sub_mass, vol, world_cog, Some(sbom))
                } else {
                    let mg = (mp.volume_mm3 / 1000.0) * mat_kind.density_g_cm3();
                    (mg, mp.volume_mm3, mp.center_of_mass, None)
                };

            let _ = display_is_identity;

            built.push(BuiltComp {
                id: comp.id,
                root_comp_id: comp.root_comp_id,
                is_pattern_instance: false,
                name: comp.display_name.clone(),
                bom_name: comp.bom_name.clone(),
                part_number: comp.part_number.clone(),
                material_name: mat_kind.name().to_string(),
                density_g_cm3: mat_kind.density_g_cm3(),
                color: comp.color,
                translation: display_p,
                assembled_translation: p,
                rotation: r,
                mass_grams,
                volume_mm3,
                center_of_mass,
                bbox_min: mp.bbox_min,
                bbox_max: mp.bbox_max,
                sub_bom,
                solid: assembled,
                display_solid,
                geometry_key,
                local_mesh: local_mesh_arc,
            });
        }

        // 3a. Expand Assembly Component Patterns & Mirrors (Linear, Circular, Mirror)
        // Generates real positioned B-Rep instances for merged 3D mesh, total mass/CoG,
        // pairwise collision detection, STEP export, and rolled-up BOM quantities.
        let mut next_pattern_comp_id: ComponentId = built
            .iter()
            .map(|b| b.id)
            .chain(self.components.iter().map(|c| c.id))
            .max()
            .unwrap_or(0)
            .saturating_add(1);

        let all_patterns: Vec<AssemblyPattern> = self
            .patterns
            .iter()
            .cloned()
            .chain(
                flattened.propagated_patterns.into_iter().map(
                    |(pat, anchor_info)| match anchor_info {
                        Some((anc_id, init_pose)) => {
                            let solved_pose = Pose3D {
                                t: *pos.get(&anc_id).unwrap_or(&init_pose.t),
                                q: rot
                                    .get(&anc_id)
                                    .map(|r| Quat::from_euler_xyz_deg(*r))
                                    .unwrap_or(init_pose.q),
                            };
                            let dq = solved_pose.q.mul(init_pose.q.conjugate()).normalized();
                            let dt = v3_sub(solved_pose.t, dq.rot_vec(init_pose.t));
                            transform_pattern_world(&pat, Pose3D { t: dt, q: dq })
                        }
                        None => pat,
                    },
                ),
            )
            .collect();

        for pat in &all_patterns {
            let src_id = pat.source_component_id();
            let src_indices: Vec<usize> = built
                .iter()
                .enumerate()
                .filter(|(_, b)| {
                    !b.is_pattern_instance && (b.id == src_id || b.root_comp_id == src_id)
                })
                .map(|(idx, _)| idx)
                .collect();
            if src_indices.is_empty() {
                continue;
            }

            match pat {
                AssemblyPattern::Linear {
                    name,
                    dir_1,
                    step_1_mm,
                    count_1,
                    dir_2,
                    step_2_mm,
                    count_2,
                    ..
                } => {
                    if !step_1_mm.is_finite()
                        || !step_2_mm.is_finite()
                        || !dir_1.iter().all(|v| v.is_finite())
                        || !dir_2.iter().all(|v| v.is_finite())
                        || v3_dot(*dir_1, *dir_1) <= 1e-12
                        || (*count_2 > 1 && v3_dot(*dir_2, *dir_2) <= 1e-12)
                    {
                        diagnostics.push(format!(
                            "Lineares Muster '{name}': ungültige Richtung oder Abstand – übersprungen."
                        ));
                        continue;
                    }
                    let c1 = (*count_1).clamp(1, 128);
                    let c2 = (*count_2).clamp(1, 128);
                    if c1.saturating_mul(c2) > 128 {
                        diagnostics.push(format!(
                            "Lineares Muster '{name}': Instanzanzahl ({c1} × {c2}) überschreitet Limit 128 – übersprungen."
                        ));
                        continue;
                    }
                    let d1 = v3_norm(*dir_1);
                    let d2 = if c2 > 1 { v3_norm(*dir_2) } else { [0.0; 3] };
                    let mut inst_num = 1usize;
                    let mut appended: Vec<BuiltComp> = Vec::new();
                    for i2 in 0..c2 {
                        for i1 in 0..c1 {
                            if i1 == 0 && i2 == 0 {
                                continue;
                            }
                            inst_num += 1;
                            let s1 = (i1 as f64) * (*step_1_mm);
                            let s2 = (i2 as f64) * (*step_2_mm);
                            let offset = [
                                d1[0] * s1 + d2[0] * s2,
                                d1[1] * s1 + d2[1] * s2,
                                d1[2] * s1 + d2[2] * s2,
                            ];
                            for &si in &src_indices {
                                let src = &built[si];
                                let inst_solid = if is_zero_vec3(offset) {
                                    src.solid.deep_copy()
                                } else {
                                    src.solid.transformed(offset, [0.0; 3])
                                };
                                let solid = match inst_solid {
                                    Ok(s) => s,
                                    Err(e) => {
                                        diagnostics.push(format!(
                                            "Lineares Muster '{name}' Instanz #{inst_num}: Transformation fehlgeschlagen ({e})"
                                        ));
                                        continue;
                                    }
                                };
                                let display_solid = src.display_solid.as_ref().and_then(|ds| {
                                    if is_zero_vec3(offset) {
                                        ds.deep_copy().ok()
                                    } else {
                                        ds.transformed(offset, [0.0; 3]).ok()
                                    }
                                });
                                let id = next_pattern_comp_id;
                                next_pattern_comp_id = next_pattern_comp_id.saturating_add(1);
                                appended.push(BuiltComp {
                                    id,
                                    root_comp_id: src.root_comp_id,
                                    is_pattern_instance: true,
                                    name: format!("{} [{} #{}]", src.name, name, inst_num),
                                    bom_name: src.bom_name.clone(),
                                    part_number: src.part_number.clone(),
                                    material_name: src.material_name.clone(),
                                    density_g_cm3: src.density_g_cm3,
                                    color: src.color,
                                    translation: v3_add(src.translation, offset),
                                    assembled_translation: v3_add(
                                        src.assembled_translation,
                                        offset,
                                    ),
                                    rotation: src.rotation,
                                    mass_grams: src.mass_grams,
                                    volume_mm3: src.volume_mm3,
                                    center_of_mass: v3_add(src.center_of_mass, offset),
                                    bbox_min: v3_add(src.bbox_min, offset),
                                    bbox_max: v3_add(src.bbox_max, offset),
                                    sub_bom: src.sub_bom.clone(),
                                    solid,
                                    display_solid,
                                    geometry_key: src.geometry_key,
                                    local_mesh: src.local_mesh.clone(),
                                });
                            }
                        }
                    }
                    built.extend(appended);
                }
                AssemblyPattern::Circular {
                    name,
                    axis_origin,
                    axis_dir,
                    count,
                    total_angle_deg,
                    ..
                } => {
                    if !axis_origin.iter().all(|v| v.is_finite())
                        || !axis_dir.iter().all(|v| v.is_finite())
                        || v3_dot(*axis_dir, *axis_dir) <= 1e-12
                        || !total_angle_deg.is_finite()
                        || total_angle_deg.abs() > 360.0
                    {
                        diagnostics.push(format!(
                            "Kreismuster '{name}': ungültige Drehachse oder Gesamtwinkel – übersprungen."
                        ));
                        continue;
                    }
                    let cnt = (*count).clamp(1, 128);
                    if cnt <= 1 {
                        continue;
                    }
                    let ax = v3_norm(*axis_dir);
                    let denom = if (total_angle_deg.abs() - 360.0).abs() > 1e-4 {
                        (cnt - 1) as f64
                    } else {
                        cnt as f64
                    };
                    let step_rad = total_angle_deg.to_radians() / denom;
                    let mut appended: Vec<BuiltComp> = Vec::new();
                    for i in 1..cnt {
                        let theta = step_rad * (i as f64);
                        let q_rot =
                            Quat::from_rotvec([ax[0] * theta, ax[1] * theta, ax[2] * theta]);
                        let delta_t = v3_sub(*axis_origin, q_rot.rot_vec(*axis_origin));
                        let delta_euler = q_rot.to_euler_xyz_deg();
                        for &si in &src_indices {
                            let src = &built[si];
                            let inst_solid = if theta.abs() < 1e-9 {
                                src.solid.deep_copy()
                            } else {
                                src.solid.transformed(delta_t, delta_euler)
                            };
                            let solid = match inst_solid {
                                Ok(s) => s,
                                Err(e) => {
                                    diagnostics.push(format!(
                                        "Kreismuster '{name}' Instanz #{}: Transformation fehlgeschlagen ({e})",
                                        i + 1
                                    ));
                                    continue;
                                }
                            };
                            let inst_mp = solid.mass_properties();
                            let display_solid = src.display_solid.as_ref().and_then(|ds| {
                                if theta.abs() < 1e-9 {
                                    ds.deep_copy().ok()
                                } else {
                                    ds.transformed(delta_t, delta_euler).ok()
                                }
                            });
                            let inst_assembled_t =
                                v3_add(delta_t, q_rot.rot_vec(src.assembled_translation));
                            let inst_display_t = v3_add(delta_t, q_rot.rot_vec(src.translation));
                            let inst_rot = q_rot
                                .mul(Quat::from_euler_xyz_deg(src.rotation))
                                .normalized()
                                .to_euler_xyz_deg();
                            let inst_cog = v3_add(delta_t, q_rot.rot_vec(src.center_of_mass));
                            let id = next_pattern_comp_id;
                            next_pattern_comp_id = next_pattern_comp_id.saturating_add(1);
                            appended.push(BuiltComp {
                                id,
                                root_comp_id: src.root_comp_id,
                                is_pattern_instance: true,
                                name: format!("{} [{} #{}]", src.name, name, i + 1),
                                bom_name: src.bom_name.clone(),
                                part_number: src.part_number.clone(),
                                material_name: src.material_name.clone(),
                                density_g_cm3: src.density_g_cm3,
                                color: src.color,
                                translation: inst_display_t,
                                assembled_translation: inst_assembled_t,
                                rotation: inst_rot,
                                mass_grams: src.mass_grams,
                                volume_mm3: src.volume_mm3,
                                center_of_mass: inst_cog,
                                bbox_min: inst_mp.bbox_min,
                                bbox_max: inst_mp.bbox_max,
                                sub_bom: src.sub_bom.clone(),
                                solid,
                                display_solid,
                                geometry_key: src.geometry_key,
                                local_mesh: src.local_mesh.clone(),
                            });
                        }
                    }
                    built.extend(appended);
                }
                AssemblyPattern::Mirror {
                    name,
                    plane_origin,
                    plane_normal,
                    ..
                } => {
                    if !plane_origin.iter().all(|v| v.is_finite())
                        || !plane_normal.iter().all(|v| v.is_finite())
                        || v3_dot(*plane_normal, *plane_normal) <= 1e-12
                    {
                        diagnostics.push(format!(
                            "Spiegelmuster '{name}': ungültige Spiegelebene – übersprungen."
                        ));
                        continue;
                    }
                    let n = v3_norm(*plane_normal);
                    let (u, v) = ortho_basis(n);
                    let mirror_frame = PlaneFrame {
                        origin: *plane_origin,
                        u_axis: u,
                        v_axis: v,
                        normal: n,
                    };
                    let mut appended: Vec<BuiltComp> = Vec::new();
                    for &si in &src_indices {
                        let src = &built[si];
                        let solid = match src.solid.mirror(mirror_frame, false) {
                            Ok(s) => s,
                            Err(e) => {
                                diagnostics.push(format!(
                                    "Spiegelmuster '{name}': Spiegelung fehlgeschlagen ({e})"
                                ));
                                continue;
                            }
                        };
                        let mir_mp = solid.mass_properties();
                        let display_solid = src
                            .display_solid
                            .as_ref()
                            .and_then(|ds| ds.mirror(mirror_frame, false).ok());
                        let mir_assembled_t =
                            reflect_point(src.assembled_translation, *plane_origin, n);
                        let mir_display_t = reflect_point(src.translation, *plane_origin, n);
                        let mir_cog = reflect_point(src.center_of_mass, *plane_origin, n);
                        let id = next_pattern_comp_id;
                        next_pattern_comp_id = next_pattern_comp_id.saturating_add(1);
                        appended.push(BuiltComp {
                            id,
                            root_comp_id: src.root_comp_id,
                            is_pattern_instance: true,
                            name: format!("{} [{}]", src.name, name),
                            bom_name: src.bom_name.clone(),
                            part_number: src.part_number.clone(),
                            material_name: src.material_name.clone(),
                            density_g_cm3: src.density_g_cm3,
                            color: src.color,
                            translation: mir_display_t,
                            assembled_translation: mir_assembled_t,
                            rotation: src.rotation,
                            mass_grams: src.mass_grams,
                            volume_mm3: src.volume_mm3,
                            center_of_mass: mir_cog,
                            bbox_min: mir_mp.bbox_min,
                            bbox_max: mir_mp.bbox_max,
                            sub_bom: src.sub_bom.clone(),
                            solid,
                            display_solid,
                            geometry_key: (id as u64) ^ 0x9E37_79B9_7F4A_7C15,
                            local_mesh: None,
                        });
                    }
                    built.extend(appended);
                }
            }
        }

        // 3b. Apply Assembly-Level Machining Features (e.g. aligned CutHole across assembled solids)
        for feat in &self.assembly_features {
            match feat {
                AssemblyFeature::CutHole {
                    name,
                    origin,
                    axis_dir,
                    diameter_mm,
                    depth_mm,
                    target_components,
                } => {
                    if !diameter_mm.is_finite()
                        || !depth_mm.is_finite()
                        || *diameter_mm <= 0.1
                        || *depth_mm <= 0.1
                        || origin.iter().any(|v| !v.is_finite())
                        || axis_dir.iter().any(|v| !v.is_finite())
                    {
                        diagnostics.push(format!(
                            "Baugruppen-Feature '{}': ungültige Bohrungsparameter (Ø={} mm, Tiefe={} mm)",
                            name, diameter_mm, depth_mm
                        ));
                        continue;
                    }
                    let dir = v3_norm(*axis_dir);
                    let lead_in = 0.1_f64;
                    let start_pt = [
                        origin[0] - dir[0] * lead_in,
                        origin[1] - dir[1] * lead_in,
                        origin[2] - dir[2] * lead_in,
                    ];
                    let tool = match BrepSolid::make_cylinder(
                        *diameter_mm * 0.5,
                        *depth_mm + lead_in,
                        start_pt,
                        dir,
                    ) {
                        Ok(s) => s,
                        Err(e) => {
                            diagnostics.push(format!(
                                "Baugruppen-Feature '{}': Werkzeugzylinder fehlgeschlagen ({})",
                                name, e
                            ));
                            continue;
                        }
                    };
                    let tool_mp = tool.mass_properties();

                    for b in &mut built {
                        let targeted = target_components.is_empty()
                            || target_components.iter().any(|t| {
                                t == &b.name || t == &b.part_number || t == &b.id.to_string()
                            });
                        if !targeted {
                            continue;
                        }
                        let (aabb_d, _, _) = aabb_closest_points(
                            b.bbox_min,
                            b.bbox_max,
                            tool_mp.bbox_min,
                            tool_mp.bbox_max,
                        );
                        if aabb_d > 1e-3 {
                            continue;
                        }
                        match b.solid.cut(&tool) {
                            Ok(cut_solid) => {
                                let new_mp = cut_solid.mass_properties();
                                let old_vol = b.volume_mm3.max(1e-9);
                                b.volume_mm3 = new_mp.volume_mm3;
                                b.mass_grams = if b.sub_bom.is_some() {
                                    b.mass_grams * (new_mp.volume_mm3 / old_vol)
                                } else {
                                    (new_mp.volume_mm3 / 1000.0) * b.density_g_cm3
                                };
                                b.center_of_mass = new_mp.center_of_mass;
                                b.bbox_min = new_mp.bbox_min;
                                b.bbox_max = new_mp.bbox_max;
                                b.solid = cut_solid;
                                if b.display_solid.is_some() {
                                    let exp_delta = v3_sub(b.translation, b.assembled_translation);
                                    b.display_solid = b.solid.transformed(exp_delta, [0.0; 3]).ok();
                                }
                                b.local_mesh = None;
                                b.geometry_key = (b.id as u64) ^ 0x517C_C1B7_2722_0A95;
                            }
                            Err(e) => {
                                diagnostics.push(format!(
                                    "Baugruppen-Feature '{}' auf '{}': Schnitt fehlgeschlagen ({})",
                                    name, b.name, e
                                ));
                            }
                        }
                    }
                }
            }
        }

        // 4. Exact 3D AABB Pre-Filter & Branch-and-Bound Pairwise Collision Pruning
        struct PairCandidate {
            pair_idx: usize,
            i: usize,
            j: usize,
            aabb_dist: f64,
            pa: [f64; 3],
            pb: [f64; 3],
        }

        let n_built = built.len();
        let n_pairs = n_built.saturating_mul(n_built.saturating_sub(1)) / 2;
        let mut pair_candidates = Vec::with_capacity(n_pairs);
        let mut pair_idx = 0usize;
        for i in 0..n_built {
            for j in (i + 1)..n_built {
                let (aabb_dist, pa, pb) = aabb_closest_points(
                    built[i].bbox_min,
                    built[i].bbox_max,
                    built[j].bbox_min,
                    built[j].bbox_max,
                );
                pair_candidates.push(PairCandidate {
                    pair_idx,
                    i,
                    j,
                    aabb_dist,
                    pa,
                    pb,
                });
                pair_idx += 1;
            }
        }

        // Sort by ascending AABB lower-bound distance so closest pairs tighten
        // `best_min_clearance` first, maximizing branch-and-bound pruning on distant pairs.
        pair_candidates.sort_by(|a, b| {
            a.aabb_dist
                .total_cmp(&b.aabb_dist)
                .then_with(|| a.pair_idx.cmp(&b.pair_idx))
        });

        let mut collision_slots: Vec<Option<AssemblyCollision>> = vec![None; n_pairs];
        let mut interfering_ids: HashMap<ComponentId, bool> = HashMap::new();
        let mut best_min_clearance: Option<f64> = None;

        for cand in pair_candidates {
            let rep = if cand.aabb_dist <= INTERFERENCE_AABB_EPS_MM {
                // Overlapping or touching AABBs: full exact OCCT narrowphase check.
                built[cand.i].solid.check_collision(&built[cand.j].solid)
            } else if should_prune_exact_distance(cand.aabb_dist, best_min_clearance) {
                // Distant disjoint AABBs cannot interfere and cannot beat `best_min_clearance`:
                // skip OCCT `BRepExtrema_DistShapeShape` using exact AABB lower bound.
                CollisionReport {
                    min_distance_mm: cand.aabb_dist,
                    interferes: false,
                    interference_volume_mm3: 0.0,
                    point_a: cand.pa,
                    point_b: cand.pb,
                }
            } else {
                // Disjoint AABBs within exact clearance radius (<= 50 mm) or capable of
                // improving `best_min_clearance`: compute exact OCCT surface distance while
                // guaranteeing `interferes = false` (disjoint AABBs cannot overlap).
                let mut exact = built[cand.i].solid.check_collision(&built[cand.j].solid);
                exact.interferes = false;
                exact.interference_volume_mm3 = 0.0;
                exact.min_distance_mm = exact.min_distance_mm.max(cand.aabb_dist);
                exact
            };

            if rep.interferes {
                interfering_ids.insert(built[cand.i].id, true);
                interfering_ids.insert(built[cand.j].id, true);
            } else {
                best_min_clearance = Some(match best_min_clearance {
                    Some(prev) => prev.min(rep.min_distance_mm),
                    None => rep.min_distance_mm,
                });
            }

            collision_slots[cand.pair_idx] = Some(AssemblyCollision {
                comp_a_id: built[cand.i].id,
                comp_a_name: built[cand.i].name.clone(),
                comp_b_id: built[cand.j].id,
                comp_b_name: built[cand.j].name.clone(),
                report: rep,
            });
        }

        let collisions: Vec<AssemblyCollision> = collision_slots.into_iter().flatten().collect();

        // 5. Build combined assembled STEP compound (non-exploded), exploded compound (when exploded),
        // assembly CoG, clearance & render meshes
        let mut compound_solid: Option<BrepSolid> = None;
        let mut exploded_compound_solid: Option<BrepSolid> = None;
        let any_exploded = exp_f > 1e-4;
        let mut render_components = Vec::with_capacity(built.len());
        let mut total_mass_grams = 0.0;
        let mut cog_accum = [0.0_f64; 3];
        for b in &built {
            total_mass_grams += b.mass_grams;
            cog_accum[0] += b.center_of_mass[0] * b.mass_grams;
            cog_accum[1] += b.center_of_mass[1] * b.mass_grams;
            cog_accum[2] += b.center_of_mass[2] * b.mass_grams;
            compound_solid = match compound_solid {
                None => b.solid.deep_copy().ok(),
                Some(acc) => acc.combine_compound(&b.solid).ok().or(Some(acc)),
            };
            if any_exploded {
                let disp = b.display_solid.as_ref().unwrap_or(&b.solid);
                exploded_compound_solid = match exploded_compound_solid {
                    None => disp.deep_copy().ok(),
                    Some(acc) => acc.combine_compound(disp).ok().or(Some(acc)),
                };
            }
            let mesh = if let Some(ref lm) = b.local_mesh {
                if is_zero_vec3(b.translation) && is_zero_vec3(b.rotation) {
                    (**lm).clone()
                } else {
                    transform_render_mesh_pose(lm, b.translation, b.rotation)
                }
            } else {
                let target_solid = b.display_solid.as_ref().unwrap_or(&b.solid);
                target_solid.tessellate(linear_deflection, 0.25)
            };
            render_components.push(ComponentRenderData {
                id: b.id,
                name: b.name.clone(),
                part_number: b.part_number.clone(),
                color: b.color,
                translation_mm: b.translation,
                rotation_deg: b.rotation,
                mass_grams: b.mass_grams,
                volume_mm3: b.volume_mm3,
                interferes: *interfering_ids.get(&b.id).unwrap_or(&false),
                geometry_key: b.geometry_key,
                local_mesh: b.local_mesh.clone(),
                mesh,
            });
        }
        let center_of_gravity_mm = if total_mass_grams > 1e-6 {
            [
                cog_accum[0] / total_mass_grams,
                cog_accum[1] / total_mass_grams,
                cog_accum[2] / total_mass_grams,
            ]
        } else {
            [0.0; 3]
        };
        let min_clearance_mm = collisions
            .iter()
            .filter(|c| !c.report.interferes)
            .map(|c| c.report.min_distance_mm)
            .reduce(f64::min);

        // 6. Recursive Bill of Materials (BOM): expands SubAssembly children with true materials & masses
        let mut bom_order: Vec<(String, String, String)> = Vec::new();
        let mut bom_map: HashMap<(String, String, String), (usize, f64, f64)> = HashMap::new();
        for b in &built {
            if let Some(ref sub_items) = b.sub_bom {
                for item in sub_items {
                    let key = (
                        item.part_number.clone(),
                        item.name.clone(),
                        item.material.clone(),
                    );
                    if !bom_map.contains_key(&key) {
                        bom_order.push(key.clone());
                    }
                    let entry =
                        bom_map
                            .entry(key)
                            .or_insert((0, item.unit_mass_grams, item.volume_cm3));
                    entry.0 += item.quantity;
                }
            } else {
                let key = (
                    b.part_number.clone(),
                    b.bom_name.clone(),
                    b.material_name.clone(),
                );
                if !bom_map.contains_key(&key) {
                    bom_order.push(key.clone());
                }
                let entry = bom_map
                    .entry(key)
                    .or_insert((0, b.mass_grams, b.volume_mm3 / 1000.0));
                entry.0 += 1;
            }
        }
        let bom: Vec<BomItem> = bom_order
            .into_iter()
            .enumerate()
            .map(|(i, key)| {
                let (qty, unit_m, vol_cm3) = bom_map[&key];
                BomItem {
                    item_no: i + 1,
                    part_number: key.0,
                    name: key.1,
                    material: key.2,
                    quantity: qty,
                    unit_mass_grams: unit_m,
                    total_mass_grams: unit_m * (qty as f64),
                    volume_cm3: vol_cm3,
                }
            })
            .collect();

        let component_parts: Vec<BuiltAssemblyPart> = built
            .into_iter()
            .map(|b| BuiltAssemblyPart {
                name: b.name,
                part_number: b.part_number,
                color: b.color,
                solid: b.solid,
            })
            .collect();

        AssemblyBuildOutput {
            components: render_components,
            collisions,
            bom,
            total_mass_grams,
            center_of_gravity_mm,
            min_clearance_mm,
            solve_status,
            total_remaining_dof,
            dof_status,
            mate_diagnostics,
            mate_residual_mm,
            mate_angular_residual_deg,
            compound_solid,
            exploded_compound_solid,
            component_parts,
            in_context_resolved,
            diagnostics,
            elapsed_ms: t0.elapsed().as_secs_f64() * 1000.0,
        }
    }
}

fn hash_solid_cache_key(key: &SolidCacheKey) -> u64 {
    use std::hash::{Hash, Hasher};
    let mut h = std::collections::hash_map::DefaultHasher::new();
    key.hash(&mut h);
    h.finish()
}

/// Rigidly transforms an untransformed part-local `RenderMesh` into assembly world space using the
/// exact OCCT extrinsic XYZ Euler convention (`M = T * Rz * Ry * Rx`), avoiding duplicate OCCT
/// tessellations across identical components and pattern instances.
fn transform_render_mesh_pose(
    local: &RenderMesh,
    translation_mm: [f64; 3],
    rotation_deg: [f64; 3],
) -> RenderMesh {
    let q = Quat::from_euler_xyz_deg(rotation_deg);
    let positions = local
        .positions
        .iter()
        .map(|p| {
            let v = v3_add(
                translation_mm,
                q.rot_vec([p[0] as f64, p[1] as f64, p[2] as f64]),
            );
            [v[0] as f32, v[1] as f32, v[2] as f32]
        })
        .collect();
    let normals = local
        .normals
        .iter()
        .map(|n| {
            let v = q.rot_vec([n[0] as f64, n[1] as f64, n[2] as f64]);
            [v[0] as f32, v[1] as f32, v[2] as f32]
        })
        .collect();
    let edge_positions = local
        .edge_positions
        .iter()
        .map(|p| {
            let v = v3_add(
                translation_mm,
                q.rot_vec([p[0] as f64, p[1] as f64, p[2] as f64]),
            );
            [v[0] as f32, v[1] as f32, v[2] as f32]
        })
        .collect();
    let faces = local
        .faces
        .iter()
        .map(|f| {
            let mut nf = f.clone();
            let c = v3_add(
                translation_mm,
                q.rot_vec([
                    f.centroid[0] as f64,
                    f.centroid[1] as f64,
                    f.centroid[2] as f64,
                ]),
            );
            let n = q.rot_vec([f.normal[0] as f64, f.normal[1] as f64, f.normal[2] as f64]);
            nf.centroid = [c[0] as f32, c[1] as f32, c[2] as f32];
            nf.normal = [n[0] as f32, n[1] as f32, n[2] as f32];
            nf
        })
        .collect();
    RenderMesh {
        positions,
        normals,
        vert_face_ids: local.vert_face_ids.clone(),
        indices: local.indices.clone(),
        edge_positions,
        edge_segment_ids: local.edge_segment_ids.clone(),
        faces,
        edges: Vec::new(),
    }
}

/// Infers an exact geometric `MateKind` and local-frame `MateAnchor`s from two 3D faces picked
/// on two distinct assembly components (`Cylinder+Cylinder -> Concentric`, `Plane+Plane -> Coincident`,
/// `Cylinder+Plane -> Perpendicular`).
pub fn infer_mate_from_picked_faces(
    comp_a: &ComponentRenderData,
    face_a_id: u32,
    comp_b: &ComponentRenderData,
    face_b_id: u32,
) -> Result<(MateKind, MateAnchor, MateAnchor, String), String> {
    if comp_a.id == comp_b.id {
        return Err(
            "Bitte zwei unterschiedliche Komponenten fuer eine Verknuepfung waehlen".into(),
        );
    }
    let fa = comp_a
        .mesh
        .faces
        .iter()
        .find(|f| f.id == face_a_id)
        .ok_or_else(|| format!("Flaeche #{face_a_id} auf '{}' nicht gefunden", comp_a.name))?;
    let fb = comp_b
        .mesh
        .faces
        .iter()
        .find(|f| f.id == face_b_id)
        .ok_or_else(|| format!("Flaeche #{face_b_id} auf '{}' nicht gefunden", comp_b.name))?;

    let to_local_anchor =
        |comp: &ComponentRenderData, world_pt: [f32; 3], world_dir: [f32; 3]| -> MateAnchor {
            let q_inv = Quat::from_euler_xyz_deg(comp.rotation_deg).conjugate();
            let rel = v3_sub(
                [world_pt[0] as f64, world_pt[1] as f64, world_pt[2] as f64],
                comp.translation_mm,
            );
            let loc_pt = q_inv.rot_vec(rel);
            let loc_ax = q_inv.rot_vec([
                world_dir[0] as f64,
                world_dir[1] as f64,
                world_dir[2] as f64,
            ]);
            MateAnchor::new(loc_pt, loc_ax)
        };

    let anchor_a = to_local_anchor(comp_a, fa.centroid, fa.normal);
    let anchor_b = to_local_anchor(comp_b, fb.centroid, fb.normal);

    let dominant_axis = |n: [f32; 3]| -> MateAxis {
        let (ax, ay, az) = (n[0].abs(), n[1].abs(), n[2].abs());
        if ax >= ay && ax >= az {
            MateAxis::X
        } else if ay >= az {
            MateAxis::Y
        } else {
            MateAxis::Z
        }
    };
    let axis = dominant_axis(fa.normal);

    if fa.is_cylindrical && fb.is_cylindrical {
        Ok((
            MateKind::Concentric { axis },
            anchor_a,
            anchor_b,
            format!("Konzentrisch F{face_a_id}-F{face_b_id}"),
        ))
    } else if fa.is_planar && fb.is_planar {
        Ok((
            MateKind::Coincident {
                axis,
                offset_mm: 0.0,
            },
            anchor_a,
            anchor_b,
            format!("Deckungsgleich F{face_a_id}-F{face_b_id}"),
        ))
    } else if (fa.is_cylindrical && fb.is_planar) || (fa.is_planar && fb.is_cylindrical) {
        Ok((
            MateKind::Perpendicular { axis },
            anchor_a,
            anchor_b,
            format!("Senkrecht F{face_a_id}-F{face_b_id}"),
        ))
    } else {
        Ok((
            MateKind::Coincident {
                axis,
                offset_mm: 0.0,
            },
            anchor_a,
            anchor_b,
            format!("Verknuepfung F{face_a_id}-F{face_b_id}"),
        ))
    }
}

fn extract_in_context_source_value(
    comp: &AssemblyComponent,
    source: &InContextSource,
    linear_deflection: f64,
) -> Result<f64, String> {
    match source {
        InContextSource::GlobalParam { name } => match &comp.source {
            ComponentSource::EmbeddedPart(part) => {
                let (resolved, _) = crate::params::resolve_parameters(&part.parameters);
                if let Some(&val) = resolved.get(name) {
                    return Ok(val);
                }
                let lower = name.to_ascii_lowercase();
                resolved
                    .iter()
                    .find(|(k, _)| k.to_ascii_lowercase() == lower)
                    .map(|(_, &v)| v)
                    .ok_or_else(|| {
                        format!(
                            "Globaler Parameter '{name}' in Quellkomponente '{}' nicht gefunden",
                            comp.name
                        )
                    })
            }
            _ => Err(format!(
                "Quellkomponente '{}' ist kein parametrisches EmbeddedPart für GlobalParam '{name}'",
                comp.name
            )),
        },
        InContextSource::FeatureDimension { feature_name } => match &comp.source {
            ComponentSource::EmbeddedPart(part) => {
                let lower = feature_name.to_ascii_lowercase();
                let feat = part
                    .features
                    .iter()
                    .find(|f| !f.suppressed && f.name.to_ascii_lowercase() == lower)
                    .ok_or_else(|| {
                        format!(
                            "Feature '{feature_name}' in Quellkomponente '{}' nicht gefunden",
                            comp.name
                        )
                    })?;
                match &feat.kind {
                    crate::FeatureKind::ExtrudeBoss { depth_mm, .. }
                    | crate::FeatureKind::ExtrudeCut { depth_mm, .. } => Ok(*depth_mm),
                    crate::FeatureKind::HoleWizard { diameter_mm, .. } => Ok(*diameter_mm),
                    crate::FeatureKind::Fillet { radius_mm, .. } => Ok(*radius_mm),
                    crate::FeatureKind::Chamfer { distance_mm, .. } => Ok(*distance_mm),
                    crate::FeatureKind::Shell { thickness_mm, .. } => Ok(*thickness_mm),
                    crate::FeatureKind::Thread { nominal_dia_mm, .. } => Ok(*nominal_dia_mm),
                    _ => Err(format!(
                        "Feature '{feature_name}' in '{}' hat keine primäre Einzeldimension",
                        comp.name
                    )),
                }
            }
            _ => Err(format!(
                "Quellkomponente '{}' ist kein parametrisches EmbeddedPart für Feature '{feature_name}'",
                comp.name
            )),
        },
        InContextSource::BboxSizeX
        | InContextSource::BboxSizeY
        | InContextSource::BboxSizeZ
        | InContextSource::BboxMinX
        | InContextSource::BboxMinY
        | InContextSource::BboxMinZ
        | InContextSource::BboxMaxX
        | InContextSource::BboxMaxY
        | InContextSource::BboxMaxZ => {
            let mp = match &comp.source {
                ComponentSource::EmbeddedPart(part) => {
                    let deflection_bits = linear_deflection.to_bits();
                    if let Some(key) = embedded_part_cache_key(part) {
                        if let Some((_, mp, _, _)) = lookup_cached_part(&key, deflection_bits) {
                            mp
                        } else {
                            let out = part.rebuild(linear_deflection);
                            if let Some(ref solid) = out.solid {
                                let diags: Vec<String> =
                                    out.diagnostics.iter().map(|d| d.message.clone()).collect();
                                insert_cached_part(
                                    key,
                                    solid,
                                    out.mass_props,
                                    Some((deflection_bits, out.mesh.clone())),
                                    diags,
                                );
                            }
                            out.mass_props
                        }
                    } else {
                        part.rebuild(linear_deflection).mass_props
                    }
                }
                ComponentSource::StepFile { path } => {
                    let solid = crate::import_cad_file(path)
                        .map_err(|e| format!("STEP-Import '{}': {e}", comp.name))?;
                    solid.mass_properties()
                }
                ComponentSource::SubAssembly(sub) => {
                    let out = sub.solve_and_build(linear_deflection);
                    out.compound_solid
                        .as_ref()
                        .map(|s| s.mass_properties())
                        .ok_or_else(|| {
                            format!("Unterbaugruppe '{}' hat keine Geometrie", comp.name)
                        })?
                }
            };
            Ok(match source {
                InContextSource::BboxSizeX => mp.bbox_max[0] - mp.bbox_min[0],
                InContextSource::BboxSizeY => mp.bbox_max[1] - mp.bbox_min[1],
                InContextSource::BboxSizeZ => mp.bbox_max[2] - mp.bbox_min[2],
                InContextSource::BboxMinX => mp.bbox_min[0],
                InContextSource::BboxMinY => mp.bbox_min[1],
                InContextSource::BboxMinZ => mp.bbox_min[2],
                InContextSource::BboxMaxX => mp.bbox_max[0],
                InContextSource::BboxMaxY => mp.bbox_max[1],
                InContextSource::BboxMaxZ => mp.bbox_max[2],
                _ => unreachable!(),
            })
        }
    }
}

/// Resolves all Top-Down In-Context cross-part links in topological order (Kahn's algorithm)
/// with deterministic cycle detection, updating target `EmbeddedPart::parameters` in-place
/// before assembly B-Rep evaluation.
fn resolve_in_context_links(
    asm: &mut AssemblyDocument,
    linear_deflection: f64,
    diagnostics: &mut Vec<String>,
) -> Vec<InContextResolvedLink> {
    let mut results = Vec::new();
    let active_links: Vec<InContextLink> = asm
        .in_context_links
        .iter()
        .filter(|l| !l.suppressed)
        .cloned()
        .collect();
    if active_links.is_empty() {
        return results;
    }

    let comp_ids: std::collections::HashSet<ComponentId> = asm
        .components
        .iter()
        .filter(|c| !c.suppressed)
        .map(|c| c.id)
        .collect();

    // 1. Validate endpoints & build topological graph over component IDs
    let mut valid_links: Vec<InContextLink> = Vec::new();
    let mut in_degree: HashMap<ComponentId, usize> = comp_ids.iter().map(|&id| (id, 0)).collect();
    let mut adj: HashMap<ComponentId, Vec<ComponentId>> = HashMap::new();
    let mut edge_seen: std::collections::HashSet<(ComponentId, ComponentId)> =
        std::collections::HashSet::new();

    for link in active_links {
        if link.source_comp_id == link.target_comp_id {
            let msg = format!(
                "In-Context Zyklus erkannt: Referenz '{}' verweist von Komponente #{} auf sich selbst.",
                link.name, link.source_comp_id
            );
            diagnostics.push(msg.clone());
            results.push(InContextResolvedLink {
                link_id: link.id,
                name: link.name,
                source_comp_id: link.source_comp_id,
                target_comp_id: link.target_comp_id,
                target_param: link.target_param,
                source_value: None,
                applied_value: None,
                ok: false,
                error: Some(msg),
            });
            continue;
        }
        if !comp_ids.contains(&link.source_comp_id) || !comp_ids.contains(&link.target_comp_id) {
            let msg = format!(
                "In-Context Referenz '{}': Quell- (#{}) oder Zielkomponente (#{}) nicht aktiv.",
                link.name, link.source_comp_id, link.target_comp_id
            );
            diagnostics.push(msg.clone());
            results.push(InContextResolvedLink {
                link_id: link.id,
                name: link.name,
                source_comp_id: link.source_comp_id,
                target_comp_id: link.target_comp_id,
                target_param: link.target_param,
                source_value: None,
                applied_value: None,
                ok: false,
                error: Some(msg),
            });
            continue;
        }
        if edge_seen.insert((link.source_comp_id, link.target_comp_id)) {
            adj.entry(link.source_comp_id)
                .or_default()
                .push(link.target_comp_id);
            *in_degree.entry(link.target_comp_id).or_insert(0) += 1;
        }
        valid_links.push(link);
    }

    // 2. Kahn's topological sort (deterministic ascending component-ID order)
    let mut ready: Vec<ComponentId> = in_degree
        .iter()
        .filter(|(_, &deg)| deg == 0)
        .map(|(&id, _)| id)
        .collect();
    ready.sort_unstable();

    let mut topo_order: Vec<ComponentId> = Vec::with_capacity(comp_ids.len());
    while !ready.is_empty() {
        let cur = ready.remove(0);
        topo_order.push(cur);
        if let Some(neighbors) = adj.get(&cur) {
            for &nxt in neighbors {
                if let Some(d) = in_degree.get_mut(&nxt) {
                    *d = d.saturating_sub(1);
                    if *d == 0 {
                        ready.push(nxt);
                    }
                }
            }
            ready.sort_unstable();
        }
    }

    let ordered_set: std::collections::HashSet<ComponentId> = topo_order.iter().copied().collect();
    if ordered_set.len() < comp_ids.len() {
        let mut cyclic_ids: Vec<ComponentId> = comp_ids
            .iter()
            .copied()
            .filter(|id| !ordered_set.contains(id))
            .collect();
        cyclic_ids.sort_unstable();
        let msg = format!(
            "In-Context Zyklus erkannt zwischen Komponenten {:?}",
            cyclic_ids
        );
        diagnostics.push(msg.clone());
        for link in &valid_links {
            if !ordered_set.contains(&link.source_comp_id)
                || !ordered_set.contains(&link.target_comp_id)
            {
                results.push(InContextResolvedLink {
                    link_id: link.id,
                    name: link.name.clone(),
                    source_comp_id: link.source_comp_id,
                    target_comp_id: link.target_comp_id,
                    target_param: link.target_param.clone(),
                    source_value: None,
                    applied_value: None,
                    ok: false,
                    error: Some(msg.clone()),
                });
            }
        }
    }

    // 3. Evaluate links targeting each component in topological order
    for target_cid in topo_order {
        let incoming: Vec<&InContextLink> = valid_links
            .iter()
            .filter(|l| l.target_comp_id == target_cid && ordered_set.contains(&l.source_comp_id))
            .collect();
        if incoming.is_empty() {
            continue;
        }
        // Compute all incoming values while reading immutable source components first
        type InContextEvalUpdate = (InContextLink, Result<(f64, f64), String>);
        let mut updates: Vec<InContextEvalUpdate> = Vec::with_capacity(incoming.len());
        for link in incoming {
            let eval_res = (|| -> Result<(f64, f64), String> {
                if !link.scale.is_finite() || !link.offset_mm.is_finite() {
                    return Err("scale/offset_mm nicht endlich".to_string());
                }
                let src_comp = asm
                    .components
                    .iter()
                    .find(|c| c.id == link.source_comp_id)
                    .ok_or_else(|| format!("Quellkomponente #{} fehlt", link.source_comp_id))?;
                let src_val =
                    extract_in_context_source_value(src_comp, &link.source, linear_deflection)?;
                if !src_val.is_finite() {
                    return Err("Quellwert nicht endlich".to_string());
                }
                let applied = src_val * link.scale + link.offset_mm;
                if !applied.is_finite() {
                    return Err("Berechneter Zielwert nicht endlich".to_string());
                }
                Ok((src_val, applied))
            })();
            updates.push((link.clone(), eval_res));
        }

        // Apply resolved values onto target EmbeddedPart::parameters
        let mut target_comp = asm.components.iter_mut().find(|c| c.id == target_cid);
        for (link, eval_res) in updates {
            match eval_res {
                Ok((src_val, applied)) => {
                    let applied_expr = format!("{applied:.6}");
                    match target_comp.as_mut() {
                        Some(tc) => match &mut tc.source {
                            ComponentSource::EmbeddedPart(part) => {
                                if let Some(existing) = part
                                    .parameters
                                    .iter_mut()
                                    .find(|p| p.name == link.target_param)
                                {
                                    existing.expr = applied_expr;
                                } else {
                                    part.parameters.push(crate::GlobalParameter::new(
                                        link.target_param.clone(),
                                        applied_expr,
                                    ));
                                }
                                results.push(InContextResolvedLink {
                                    link_id: link.id,
                                    name: link.name,
                                    source_comp_id: link.source_comp_id,
                                    target_comp_id: link.target_comp_id,
                                    target_param: link.target_param,
                                    source_value: Some(src_val),
                                    applied_value: Some(applied),
                                    ok: true,
                                    error: None,
                                });
                            }
                            _ => {
                                let msg = format!(
                                    "In-Context Referenz '{}': Zielkomponente '{}' ist kein EmbeddedPart.",
                                    link.name, tc.name
                                );
                                diagnostics.push(msg.clone());
                                results.push(InContextResolvedLink {
                                    link_id: link.id,
                                    name: link.name,
                                    source_comp_id: link.source_comp_id,
                                    target_comp_id: link.target_comp_id,
                                    target_param: link.target_param,
                                    source_value: Some(src_val),
                                    applied_value: None,
                                    ok: false,
                                    error: Some(msg),
                                });
                            }
                        },
                        None => {
                            let msg = format!("Zielkomponente #{target_cid} nicht gefunden");
                            diagnostics.push(msg.clone());
                            results.push(InContextResolvedLink {
                                link_id: link.id,
                                name: link.name,
                                source_comp_id: link.source_comp_id,
                                target_comp_id: link.target_comp_id,
                                target_param: link.target_param,
                                source_value: Some(src_val),
                                applied_value: None,
                                ok: false,
                                error: Some(msg),
                            });
                        }
                    }
                }
                Err(err) => {
                    diagnostics.push(format!("In-Context Referenz '{}': {err}", link.name));
                    results.push(InContextResolvedLink {
                        link_id: link.id,
                        name: link.name,
                        source_comp_id: link.source_comp_id,
                        target_comp_id: link.target_comp_id,
                        target_param: link.target_param,
                        source_value: None,
                        applied_value: None,
                        ok: false,
                        error: Some(err),
                    });
                }
            }
        }
    }

    results
}

/// Sweeps a single assembly component across `steps` kinematic frames (translation along or rotation
/// around an arbitrary 3D axis) and evaluates exact OCCT volumetric collisions and minimum clearance
/// at every frame.
#[allow(clippy::too_many_arguments)]
/// Solves 6-DOF SE(3) poses for free follower components under non-gear kinematic mates
/// using Levenberg-Marquardt in quaternion tangent space (used per frame by `run_motion_study`).
fn solve_kinematic_poses_lm(
    mates: &[&AssemblyMate],
    fixed_poses: &HashMap<ComponentId, Pose3D>,
    free_ids: &[ComponentId],
    init_free_poses: &[Pose3D],
) -> (Vec<Pose3D>, f64, f64) {
    const L_CHAR_MM: f64 = 50.0;
    let mut free_poses = init_free_poses.to_vec();
    let n_vars = free_ids.len() * 6;
    if n_vars == 0 || mates.is_empty() {
        return (free_poses, 0.0, 0.0);
    }
    let free_index: HashMap<ComponentId, usize> = free_ids
        .iter()
        .enumerate()
        .map(|(i, &cid)| (cid, i))
        .collect();

    let eval_pose = |poses: &[Pose3D], cid: ComponentId| -> Pose3D {
        if let Some(&k) = free_index.get(&cid) {
            poses[k]
        } else {
            fixed_poses[&cid]
        }
    };

    let mate_default_axis = |kind: &MateKind| -> [f64; 3] {
        match kind {
            MateKind::Rigid { .. } => [0.0, 1.0, 0.0],
            MateKind::Coincident { axis, .. }
            | MateKind::Concentric { axis }
            | MateKind::Distance { axis, .. }
            | MateKind::Revolute { axis, .. }
            | MateKind::Slider { axis, .. }
            | MateKind::Parallel { axis }
            | MateKind::Perpendicular { axis }
            | MateKind::Angle { axis, .. }
            | MateKind::LimitDistance { axis, .. }
            | MateKind::GearRatio { axis, .. } => axis.unit_vec(),
        }
    };

    let eval_residuals_with_bases = |poses: &[Pose3D],
                                     frozen_bases: Option<&[([f64; 3], [f64; 3])]>|
     -> (Vec<f64>, Vec<f64>, Vec<bool>) {
        struct StepResBuf {
            scaled: Vec<f64>,
            raw: Vec<f64>,
            is_ang: Vec<bool>,
        }
        impl StepResBuf {
            fn lin(&mut self, v: f64) {
                self.scaled.push(v);
                self.raw.push(v);
                self.is_ang.push(false);
            }
            fn ang(&mut self, v: f64) {
                self.scaled.push(v * L_CHAR_MM);
                self.raw.push(v);
                self.is_ang.push(true);
            }
        }
        let mut buf = StepResBuf {
            scaled: Vec::new(),
            raw: Vec::new(),
            is_ang: Vec::new(),
        };

        for (mi, &mate) in mates.iter().enumerate() {
            let pa_pose = eval_pose(poses, mate.comp_a);
            let pb_pose = eval_pose(poses, mate.comp_b);
            let default_axis = mate_default_axis(&mate.kind);
            let anc_a = mate
                .anchor_a
                .unwrap_or(MateAnchor::new([0.0; 3], default_axis));
            let anc_b = mate
                .anchor_b
                .unwrap_or(MateAnchor::new([0.0; 3], default_axis));
            let wa_p = v3_add(pa_pose.t, pa_pose.q.rot_vec(anc_a.origin_mm));
            let wb_p = v3_add(pb_pose.t, pb_pose.q.rot_vec(anc_b.origin_mm));
            let wa_n = v3_norm(pa_pose.q.rot_vec(anc_a.axis));
            let wb_n = v3_norm(pb_pose.q.rot_vec(anc_b.axis));
            let (ua, va) = if let Some(fb) = frozen_bases {
                let u0 = fb[mi].0;
                let d = v3_dot(u0, wa_n);
                let u_proj = [
                    u0[0] - d * wa_n[0],
                    u0[1] - d * wa_n[1],
                    u0[2] - d * wa_n[2],
                ];
                let u_len = v3_dot(u_proj, u_proj).sqrt();
                if u_len > 1e-8 {
                    let u = [u_proj[0] / u_len, u_proj[1] / u_len, u_proj[2] / u_len];
                    (u, v3_cross(wa_n, u))
                } else {
                    ortho_basis(wa_n)
                }
            } else {
                ortho_basis(wa_n)
            };
            let dp = v3_sub(wb_p, wa_p);

            match &mate.kind {
                MateKind::Rigid { offset_mm } => {
                    let target = v3_add(wa_p, pa_pose.q.rot_vec(*offset_mm));
                    let err_p = v3_sub(wb_p, target);
                    for &e in &err_p {
                        buf.lin(e);
                    }
                    let q_rel = pa_pose.q.conjugate().mul(pb_pose.q);
                    let rv = q_rel.to_rotvec();
                    for &r in &rv {
                        buf.ang(r);
                    }
                }
                MateKind::Coincident { offset_mm, .. } => {
                    buf.lin(v3_dot(dp, wa_n) - *offset_mm);
                    let [ea, eb] = axis_align_err(wa_n, wb_n, ua, va);
                    buf.ang(ea);
                    buf.ang(eb);
                }
                MateKind::Concentric { .. } => {
                    buf.lin(v3_dot(dp, ua));
                    buf.lin(v3_dot(dp, va));
                    let [ea, eb] = axis_align_err(wa_n, wb_n, ua, va);
                    buf.ang(ea);
                    buf.ang(eb);
                }
                MateKind::Distance { distance_mm, .. } => {
                    buf.lin(v3_dot(dp, wa_n) - *distance_mm);
                }
                MateKind::Revolute {
                    axial_offset_mm, ..
                } => {
                    buf.lin(v3_dot(dp, ua));
                    buf.lin(v3_dot(dp, va));
                    buf.lin(v3_dot(dp, wa_n) - *axial_offset_mm);
                    let [ea, eb] = axis_align_err(wa_n, wb_n, ua, va);
                    buf.ang(ea);
                    buf.ang(eb);
                }
                MateKind::Slider { angle_deg, .. } => {
                    buf.lin(v3_dot(dp, ua));
                    buf.lin(v3_dot(dp, va));
                    let [ea, eb] = axis_align_err(wa_n, wb_n, ua, va);
                    buf.ang(ea);
                    buf.ang(eb);
                    let rel_rad =
                        twist_between_frames(pa_pose.q, anc_a.axis, pb_pose.q, anc_b.axis);
                    buf.ang(wrap_rad(rel_rad - angle_deg.to_radians()));
                }
                MateKind::Parallel { .. } => {
                    let [ea, eb] = axis_align_err(wa_n, wb_n, ua, va);
                    buf.ang(ea);
                    buf.ang(eb);
                }
                MateKind::Perpendicular { .. } => {
                    buf.ang(v3_dot(wa_n, wb_n).clamp(-1.0, 1.0).asin());
                }
                MateKind::Angle { angle_deg, .. } => {
                    let rel_rad =
                        twist_between_frames(pa_pose.q, anc_a.axis, pb_pose.q, anc_b.axis);
                    buf.ang(wrap_rad(rel_rad - angle_deg.to_radians()));
                }
                MateKind::LimitDistance { min_mm, max_mm, .. } => {
                    let rel = v3_dot(dp, wa_n);
                    if rel < *min_mm {
                        buf.lin(rel - *min_mm);
                    } else if rel > *max_mm {
                        buf.lin(rel - *max_mm);
                    } else {
                        buf.lin(0.0);
                    }
                }
                MateKind::GearRatio { ratio, .. } => {
                    let ta = shaft_spin_angle(pa_pose.q, anc_a.axis);
                    let tb = shaft_spin_angle(pb_pose.q, anc_b.axis);
                    buf.ang(wrap_rad(tb + ta * (*ratio)));
                }
            }
        }
        (buf.scaled, buf.raw, buf.is_ang)
    };

    let apply_tangent_step = |base: &[Pose3D], dx: &[f64]| -> Vec<Pose3D> {
        let mut out = base.to_vec();
        for k in 0..base.len() {
            out[k].t[0] += dx[6 * k];
            out[k].t[1] += dx[6 * k + 1];
            out[k].t[2] += dx[6 * k + 2];
            let w = [
                dx[6 * k + 3] / L_CHAR_MM,
                dx[6 * k + 4] / L_CHAR_MM,
                dx[6 * k + 5] / L_CHAR_MM,
            ];
            out[k].q = Quat::from_rotvec(w).mul(out[k].q).normalized();
        }
        out
    };

    let mut lambda = 1e-4_f64;
    for _iter in 0..45 {
        let (r_cur, _, _) = eval_residuals_with_bases(&free_poses, None);
        let m = r_cur.len();
        if m == 0 {
            break;
        }
        let max_r = r_cur.iter().map(|v| v.abs()).fold(0.0_f64, f64::max);
        if max_r < 1e-8 {
            break;
        }
        let cost_cur: f64 = r_cur.iter().map(|v| v * v).sum();

        let frozen_bases: Vec<([f64; 3], [f64; 3])> = mates
            .iter()
            .map(|&mate| {
                let pa_pose = eval_pose(&free_poses, mate.comp_a);
                let default_axis = mate_default_axis(&mate.kind);
                let anc_a = mate
                    .anchor_a
                    .unwrap_or(MateAnchor::new([0.0; 3], default_axis));
                let wa_n = v3_norm(pa_pose.q.rot_vec(anc_a.axis));
                ortho_basis(wa_n)
            })
            .collect();
        let eps = 1e-6_f64;
        let mut jac = vec![0.0_f64; m * n_vars];
        let mut dx = vec![0.0_f64; n_vars];
        for c in 0..n_vars {
            dx[c] = eps;
            let pp = apply_tangent_step(&free_poses, &dx);
            dx[c] = -eps;
            let pm = apply_tangent_step(&free_poses, &dx);
            dx[c] = 0.0;
            let (rp, _, _) = eval_residuals_with_bases(&pp, Some(&frozen_bases));
            let (rm, _, _) = eval_residuals_with_bases(&pm, Some(&frozen_bases));
            let inv_2eps = 0.5 / eps;
            for row in 0..m.min(rp.len()).min(rm.len()) {
                jac[row * n_vars + c] = (rp[row] - rm[row]) * inv_2eps;
            }
        }

        let mut h_mat = vec![0.0_f64; n_vars * n_vars];
        let mut g_vec = vec![0.0_f64; n_vars];
        for i in 0..n_vars {
            let mut gs = 0.0;
            for row in 0..m {
                gs -= jac[row * n_vars + i] * r_cur[row];
            }
            g_vec[i] = gs;
            for j in i..n_vars {
                let mut s = 0.0;
                for row in 0..m {
                    s += jac[row * n_vars + i] * jac[row * n_vars + j];
                }
                h_mat[i * n_vars + j] = s;
                h_mat[j * n_vars + i] = s;
            }
            h_mat[i * n_vars + i] += lambda;
        }

        let Some(mut dq) = solve_dense_linear(&mut h_mat, &mut g_vec, n_vars) else {
            lambda = (lambda * 10.0).min(1e8);
            continue;
        };
        let max_dq = dq.iter().map(|v| v.abs()).fold(0.0_f64, f64::max);
        if max_dq < 1e-10 {
            break;
        }
        for k in 0..free_ids.len() {
            let w_norm = (dq[6 * k + 3].powi(2) + dq[6 * k + 4].powi(2) + dq[6 * k + 5].powi(2))
                .sqrt()
                / L_CHAR_MM;
            if w_norm > 0.7 {
                let s = 0.7 / w_norm;
                dq[6 * k + 3] *= s;
                dq[6 * k + 4] *= s;
                dq[6 * k + 5] *= s;
            }
        }
        let poses_try = apply_tangent_step(&free_poses, &dq);
        let (r_try, _, _) = eval_residuals_with_bases(&poses_try, None);
        let cost_try: f64 = r_try.iter().map(|v| v * v).sum();
        if cost_try < cost_cur {
            free_poses = poses_try;
            lambda = (lambda * 0.3).max(1e-10);
        } else {
            lambda = (lambda * 5.0).min(1e8);
        }
    }

    let (_, r_raw, is_ang) = eval_residuals_with_bases(&free_poses, None);
    let mut lin_res_mm = 0.0_f64;
    let mut ang_res_deg = 0.0_f64;
    for (v, &ang) in r_raw.iter().zip(is_ang.iter()) {
        if ang {
            ang_res_deg = ang_res_deg.max(v.abs().to_degrees());
        } else {
            lin_res_mm = lin_res_mm.max(v.abs());
        }
    }
    (free_poses, lin_res_mm, ang_res_deg)
}

#[allow(clippy::too_many_arguments)]
pub fn run_motion_study(
    doc: &AssemblyDocument,
    component_id: &str,
    axis_origin: [f64; 3],
    axis_dir: [f64; 3],
    kind: MotionKind,
    start_val: f64,
    end_val: f64,
    steps: usize,
) -> MotionStudyReport {
    let t0 = Instant::now();
    const MAX_MOTION_STEPS: usize = 360;
    let n_steps = steps.clamp(1, MAX_MOTION_STEPS);
    let mut warnings = Vec::new();
    if steps > MAX_MOTION_STEPS {
        warnings.push(format!(
            "Bewegungsstudie auf {MAX_MOTION_STEPS} Schritte begrenzt (angefordert: {steps})."
        ));
    }

    if !start_val.is_finite()
        || !end_val.is_finite()
        || axis_origin.iter().any(|v| !v.is_finite())
        || axis_dir.iter().any(|v| !v.is_finite())
    {
        warnings.push("Ungültige (nicht-finite) Bewegungsachsen- oder Bereichsparameter.".into());
        return MotionStudyReport {
            component_id: component_id.to_string(),
            component_name: String::new(),
            kind,
            start_val,
            end_val,
            steps: n_steps,
            frames: Vec::new(),
            any_collision: false,
            first_collision_value: None,
            overall_min_clearance_mm: None,
            elapsed_ms: t0.elapsed().as_secs_f64() * 1000.0,
            warnings,
        };
    }

    // Build baseline solved assembly once (non-exploded) so all static & moving solids are positioned
    let mut base_doc = doc.clone();
    base_doc.exploded_factor = 0.0;
    let base_out = base_doc.solve_and_build(0.4);

    // Match component by numeric ID, exact name, part number, or case-insensitive name
    let target_idx = base_out
        .components
        .iter()
        .enumerate()
        .find(|(_, c)| {
            c.id.to_string() == component_id
                || c.name == component_id
                || (!c.part_number.is_empty() && c.part_number == component_id)
        })
        .or_else(|| {
            let needle = component_id.to_lowercase();
            base_out
                .components
                .iter()
                .enumerate()
                .find(|(_, c)| c.name.to_lowercase() == needle)
        })
        .map(|(idx, _)| idx);

    let Some(target_idx) = target_idx else {
        warnings.push(format!(
            "Komponente '{}' wurde in der Baugruppe nicht gefunden (oder ist unterdrückt).",
            component_id
        ));
        return MotionStudyReport {
            component_id: component_id.to_string(),
            component_name: String::new(),
            kind,
            start_val,
            end_val,
            steps: n_steps,
            frames: Vec::new(),
            any_collision: false,
            first_collision_value: None,
            overall_min_clearance_mm: None,
            elapsed_ms: t0.elapsed().as_secs_f64() * 1000.0,
            warnings,
        };
    };

    if target_idx >= base_out.component_parts.len() {
        warnings.push("Keine B-Rep-Geometrie für Zielkomponente verfügbar.".into());
        return MotionStudyReport {
            component_id: component_id.to_string(),
            component_name: base_out.components[target_idx].name.clone(),
            kind,
            start_val,
            end_val,
            steps: n_steps,
            frames: Vec::new(),
            any_collision: false,
            first_collision_value: None,
            overall_min_clearance_mm: None,
            elapsed_ms: t0.elapsed().as_secs_f64() * 1000.0,
            warnings,
        };
    }

    let comp_name = base_out.components[target_idx].name.clone();
    let target_comp_id = base_out.components[target_idx].id;
    let dir = v3_norm(axis_dir);

    // Discover GearRatio-coupled follower gears when sweeping a rotation
    struct CoupledGearFollower {
        comp_idx: usize,
        comp_id: ComponentId,
        world_origin: [f64; 3],
        world_axis: [f64; 3],
        driver_local_axis: [f64; 3],
        total_ratio: f64,
    }
    let comp_id_to_idx: HashMap<ComponentId, usize> = base_out
        .components
        .iter()
        .enumerate()
        .map(|(i, c)| (c.id, i))
        .collect();
    let comp_fixed_map: HashMap<ComponentId, bool> = base_doc
        .components
        .iter()
        .map(|c| (c.id, c.fixed))
        .collect();
    let mut coupled_gears: Vec<CoupledGearFollower> = Vec::new();
    if kind == MotionKind::RotateDeg {
        let mut visited_ids: HashSet<ComponentId> = HashSet::new();
        visited_ids.insert(target_comp_id);
        let mut q_bfs: VecDeque<(ComponentId, [f64; 3], f64)> = VecDeque::new();
        q_bfs.push_back((target_comp_id, [0.0; 3], 1.0));
        while let Some((cur_id, root_local_ax, cur_ratio)) = q_bfs.pop_front() {
            for mate in &base_doc.mates {
                if mate.suppressed {
                    continue;
                }
                let MateKind::GearRatio { axis, ratio } = &mate.kind else {
                    continue;
                };
                if !ratio.is_finite() || ratio.abs() <= 1e-12 {
                    continue;
                }
                let (nbr_id, cur_local_ax, nbr_anchor, edge_ratio) = if mate.comp_a == cur_id {
                    let ax_a = mate
                        .anchor_a
                        .map(|a| v3_norm(a.axis))
                        .unwrap_or_else(|| axis.unit_vec());
                    let anc_b = mate
                        .anchor_b
                        .unwrap_or_else(|| MateAnchor::new([0.0; 3], axis.unit_vec()));
                    (mate.comp_b, ax_a, anc_b, -(*ratio))
                } else if mate.comp_b == cur_id {
                    let ax_b = mate
                        .anchor_b
                        .map(|a| v3_norm(a.axis))
                        .unwrap_or_else(|| axis.unit_vec());
                    let anc_a = mate
                        .anchor_a
                        .unwrap_or_else(|| MateAnchor::new([0.0; 3], axis.unit_vec()));
                    (mate.comp_a, ax_b, anc_a, -1.0 / (*ratio))
                } else {
                    continue;
                };
                if visited_ids.contains(&nbr_id) || *comp_fixed_map.get(&nbr_id).unwrap_or(&false) {
                    continue;
                }
                let Some(&nbr_idx) = comp_id_to_idx.get(&nbr_id) else {
                    continue;
                };
                if nbr_idx >= base_out.component_parts.len() {
                    continue;
                }
                visited_ids.insert(nbr_id);
                let driver_ax = if cur_id == target_comp_id {
                    cur_local_ax
                } else {
                    root_local_ax
                };
                let nbr_comp = &base_out.components[nbr_idx];
                let q_nbr0 = Quat::from_euler_xyz_deg(nbr_comp.rotation_deg);
                let world_origin = v3_add(
                    nbr_comp.translation_mm,
                    q_nbr0.rot_vec(nbr_anchor.origin_mm),
                );
                let world_axis = v3_norm(q_nbr0.rot_vec(nbr_anchor.axis));
                let next_ratio = cur_ratio * edge_ratio;
                coupled_gears.push(CoupledGearFollower {
                    comp_idx: nbr_idx,
                    comp_id: nbr_id,
                    world_origin,
                    world_axis,
                    driver_local_axis: driver_ax,
                    total_ratio: next_ratio,
                });
                q_bfs.push_back((nbr_id, driver_ax, next_ratio));
            }
        }
    }

    let mut moving_comp_ids: HashSet<ComponentId> = HashSet::new();
    moving_comp_ids.insert(target_comp_id);
    for g in &coupled_gears {
        moving_comp_ids.insert(g.comp_id);
    }

    // Discover non-gear kinematically coupled follower components reachable from driven/geared
    // components via active non-GearRatio mates (Rigid, Coincident, Concentric, Distance,
    // Revolute, Slider, Parallel, Perpendicular, Angle, LimitDistance).
    let mut kinematic_follower_ids: Vec<ComponentId> = Vec::new();
    {
        let mut kin_visited: HashSet<ComponentId> = moving_comp_ids.clone();
        let mut q_kin: VecDeque<ComponentId> = moving_comp_ids.iter().copied().collect();
        while let Some(cur_id) = q_kin.pop_front() {
            for mate in &base_doc.mates {
                if mate.suppressed || matches!(mate.kind, MateKind::GearRatio { .. }) {
                    continue;
                }
                let nbr_id = if mate.comp_a == cur_id {
                    mate.comp_b
                } else if mate.comp_b == cur_id {
                    mate.comp_a
                } else {
                    continue;
                };
                if kin_visited.contains(&nbr_id) || *comp_fixed_map.get(&nbr_id).unwrap_or(&false) {
                    continue;
                }
                let Some(&nbr_idx) = comp_id_to_idx.get(&nbr_id) else {
                    continue;
                };
                if nbr_idx >= base_out.component_parts.len() {
                    continue;
                }
                kin_visited.insert(nbr_id);
                kinematic_follower_ids.push(nbr_id);
                moving_comp_ids.insert(nbr_id);
                q_kin.push_back(nbr_id);
            }
        }
    }
    let kinematic_follower_set: HashSet<ComponentId> =
        kinematic_follower_ids.iter().copied().collect();
    let active_comp_set: HashSet<ComponentId> = base_out.components.iter().map(|c| c.id).collect();
    let kinematic_mates: Vec<&AssemblyMate> = base_doc
        .mates
        .iter()
        .filter(|m| {
            !m.suppressed
                && !matches!(m.kind, MateKind::GearRatio { .. })
                && active_comp_set.contains(&m.comp_a)
                && active_comp_set.contains(&m.comp_b)
                && (kinematic_follower_set.contains(&m.comp_a)
                    || kinematic_follower_set.contains(&m.comp_b))
        })
        .collect();
    let base_poses: HashMap<ComponentId, Pose3D> = base_out
        .components
        .iter()
        .map(|c| {
            (
                c.id,
                Pose3D {
                    t: c.translation_mm,
                    q: Quat::from_euler_xyz_deg(c.rotation_deg),
                },
            )
        })
        .collect();
    let mut prev_kin_poses: Vec<Pose3D> = kinematic_follower_ids
        .iter()
        .map(|cid| base_poses[cid])
        .collect();

    // Precompute static component bounding boxes & baseline static-vs-static interference/clearance
    let static_bboxes: Vec<([f64; 3], [f64; 3])> = base_out
        .component_parts
        .iter()
        .map(|p| {
            let mp = p.solid.mass_properties();
            (mp.bbox_min, mp.bbox_max)
        })
        .collect();

    let mut static_collisions: Vec<(String, String, f64)> = Vec::new();
    let mut static_min_clearance: Option<f64> = None;
    for col in &base_out.collisions {
        if moving_comp_ids.contains(&col.comp_a_id) || moving_comp_ids.contains(&col.comp_b_id) {
            continue;
        }
        if col.report.interferes {
            static_collisions.push((
                col.comp_a_name.clone(),
                col.comp_b_name.clone(),
                col.report.interference_volume_mm3,
            ));
        } else {
            static_min_clearance = Some(match static_min_clearance {
                Some(prev) => prev.min(col.report.min_distance_mm),
                None => col.report.min_distance_mm,
            });
        }
    }

    let base_solid = &base_out.component_parts[target_idx].solid;
    let q_driver0 = Quat::from_euler_xyz_deg(base_out.components[target_idx].rotation_deg);
    let mut frames = Vec::with_capacity(n_steps);
    let mut any_collision = false;
    let mut first_collision_value: Option<f64> = None;
    let mut overall_min_clearance_mm: Option<f64> = None;

    for step_index in 0..n_steps {
        let frac = if n_steps <= 1 {
            0.0
        } else {
            step_index as f64 / (n_steps - 1) as f64
        };
        let value = start_val + (end_val - start_val) * frac;

        let base_driver_pose = base_poses[&target_comp_id];
        let (swept_res, driver_step_pose) = match kind {
            MotionKind::TranslateMm => {
                let delta = [dir[0] * value, dir[1] * value, dir[2] * value];
                let step_pose = Pose3D {
                    t: v3_add(base_driver_pose.t, delta),
                    q: base_driver_pose.q,
                };
                let res = if is_zero_vec3(delta) {
                    base_solid.deep_copy()
                } else {
                    base_solid.transformed(delta, [0.0; 3])
                };
                (res, step_pose)
            }
            MotionKind::RotateDeg => {
                if value.abs() < 1e-9 {
                    (base_solid.deep_copy(), base_driver_pose)
                } else {
                    let rad = value.to_radians();
                    let q_rot = Quat::from_rotvec([dir[0] * rad, dir[1] * rad, dir[2] * rad]);
                    let euler = q_rot.to_euler_xyz_deg();
                    let t = v3_sub(axis_origin, q_rot.rot_vec(axis_origin));
                    let step_pose = Pose3D {
                        t: v3_add(t, q_rot.rot_vec(base_driver_pose.t)),
                        q: q_rot.mul(base_driver_pose.q).normalized(),
                    };
                    (base_solid.transformed(t, euler), step_pose)
                }
            }
        };

        let swept_solid = match swept_res {
            Ok(s) => s,
            Err(e) => {
                warnings.push(format!(
                    "Schritt {step_index} (Wert={value:.3}): Transformation fehlgeschlagen ({e})"
                ));
                continue;
            }
        };
        let swept_mp = swept_solid.mass_properties();

        // Transform GearRatio-coupled follower solids using exact Swing-Twist shaft spin measurement
        type MovingSolidEntry = (BrepSolid, ([f64; 3], [f64; 3]), String);
        let mut moving_map: HashMap<usize, MovingSolidEntry> =
            HashMap::with_capacity(1 + coupled_gears.len() + kinematic_follower_ids.len());
        moving_map.insert(
            target_idx,
            (
                swept_solid,
                (swept_mp.bbox_min, swept_mp.bbox_max),
                comp_name.clone(),
            ),
        );
        let mut fixed_poses_step = if !kinematic_follower_ids.is_empty() {
            let mut m = base_poses.clone();
            m.insert(target_comp_id, driver_step_pose);
            m
        } else {
            HashMap::new()
        };
        if kind == MotionKind::RotateDeg && !coupled_gears.is_empty() {
            let rad_total = value.to_radians();
            let n_sub = ((rad_total.abs() / std::f64::consts::FRAC_PI_4).ceil() as usize).max(1);
            for g in &coupled_gears {
                // Measure exact unwrapped shaft spin around the driver's true 3D shaft axis via Swing-Twist
                let mut accum_spin = 0.0_f64;
                let mut prev_spin = shaft_spin_angle(q_driver0, g.driver_local_axis);
                for s in 1..=n_sub {
                    let r_sub = rad_total * (s as f64 / n_sub as f64);
                    let q_sub = Quat::from_rotvec([dir[0] * r_sub, dir[1] * r_sub, dir[2] * r_sub])
                        .mul(q_driver0)
                        .normalized();
                    let cur_spin = shaft_spin_angle(q_sub, g.driver_local_axis);
                    accum_spin += wrap_rad(cur_spin - prev_spin);
                    prev_spin = cur_spin;
                }
                let theta_g = accum_spin * g.total_ratio;
                let g_base = &base_out.component_parts[g.comp_idx].solid;
                let g_pose0 = base_poses[&g.comp_id];
                let (g_res, g_step_pose) = if theta_g.abs() < 1e-9 {
                    (g_base.deep_copy(), g_pose0)
                } else {
                    let q_g = Quat::from_rotvec([
                        g.world_axis[0] * theta_g,
                        g.world_axis[1] * theta_g,
                        g.world_axis[2] * theta_g,
                    ]);
                    let euler_g = q_g.to_euler_xyz_deg();
                    let t_g = v3_sub(g.world_origin, q_g.rot_vec(g.world_origin));
                    let step_pose = Pose3D {
                        t: v3_add(t_g, q_g.rot_vec(g_pose0.t)),
                        q: q_g.mul(g_pose0.q).normalized(),
                    };
                    (g_base.transformed(t_g, euler_g), step_pose)
                };
                if !fixed_poses_step.is_empty() {
                    fixed_poses_step.insert(g.comp_id, g_step_pose);
                }
                match g_res {
                    Ok(g_solid) => {
                        let g_mp = g_solid.mass_properties();
                        moving_map.insert(
                            g.comp_idx,
                            (
                                g_solid,
                                (g_mp.bbox_min, g_mp.bbox_max),
                                base_out.component_parts[g.comp_idx].name.clone(),
                            ),
                        );
                    }
                    Err(e) => {
                        warnings.push(format!(
                            "Schritt {step_index}: Gekoppeltes Zahnrad '{}' Transformation fehlgeschlagen ({e})",
                            base_out.component_parts[g.comp_idx].name
                        ));
                    }
                }
            }
        }

        // Solve non-gear kinematic mate followers (Rigid, Coincident, Concentric, Distance,
        // Revolute, Slider, Parallel, Perpendicular, Angle, LimitDistance) at this motion frame.
        if !kinematic_follower_ids.is_empty() && !kinematic_mates.is_empty() {
            let (solved_kin, lin_res_mm, ang_res_deg) = solve_kinematic_poses_lm(
                &kinematic_mates,
                &fixed_poses_step,
                &kinematic_follower_ids,
                &prev_kin_poses,
            );
            if lin_res_mm > 0.5 || ang_res_deg > 1.0 {
                warnings.push(format!(
                    "Schritt {step_index} (Wert={value:.3}): Kinematik-Verknüpfungen nicht vollständig erfüllt (lin={lin_res_mm:.2} mm, ang={ang_res_deg:.2} deg)."
                ));
            }
            prev_kin_poses = solved_kin.clone();
            for (k, &fid) in kinematic_follower_ids.iter().enumerate() {
                let Some(&f_idx) = comp_id_to_idx.get(&fid) else {
                    continue;
                };
                let p_base = base_poses[&fid];
                let p_step = solved_kin[k];
                let delta_q = p_step.q.mul(p_base.q.conjugate()).normalized();
                let delta_t = v3_sub(p_step.t, delta_q.rot_vec(p_base.t));
                let delta_euler = delta_q.to_euler_xyz_deg();
                let f_base_solid = &base_out.component_parts[f_idx].solid;
                let f_res = if is_zero_vec3(delta_t) && is_zero_vec3(delta_euler) {
                    f_base_solid.deep_copy()
                } else {
                    f_base_solid.transformed(delta_t, delta_euler)
                };
                match f_res {
                    Ok(f_solid) => {
                        let f_mp = f_solid.mass_properties();
                        moving_map.insert(
                            f_idx,
                            (
                                f_solid,
                                (f_mp.bbox_min, f_mp.bbox_max),
                                base_out.component_parts[f_idx].name.clone(),
                            ),
                        );
                    }
                    Err(e) => {
                        warnings.push(format!(
                            "Schritt {step_index}: Kinematik-Folgeteil '{}' Transformation fehlgeschlagen ({e})",
                            base_out.component_parts[f_idx].name
                        ));
                    }
                }
            }
        }

        let mut frame_collisions: Vec<(String, String)> = static_collisions
            .iter()
            .map(|(a, b, _)| (a.clone(), b.clone()))
            .collect();
        let mut max_vol: f64 = static_collisions
            .iter()
            .map(|(_, _, v)| *v)
            .fold(0.0_f64, f64::max);
        let mut frame_min_clearance = static_min_clearance;

        let n_parts = base_out.component_parts.len();
        for i in 0..n_parts {
            for j in (i + 1)..n_parts {
                let i_mov = moving_map.contains_key(&i);
                let j_mov = moving_map.contains_key(&j);
                if !i_mov && !j_mov {
                    continue;
                }
                let (solid_i, (bi_min, bi_max), name_i) =
                    if let Some((s, bb, nm)) = moving_map.get(&i) {
                        (s, *bb, nm.as_str())
                    } else {
                        (
                            &base_out.component_parts[i].solid,
                            static_bboxes[i],
                            base_out.component_parts[i].name.as_str(),
                        )
                    };
                let (solid_j, (bj_min, bj_max), name_j) =
                    if let Some((s, bb, nm)) = moving_map.get(&j) {
                        (s, *bb, nm.as_str())
                    } else {
                        (
                            &base_out.component_parts[j].solid,
                            static_bboxes[j],
                            base_out.component_parts[j].name.as_str(),
                        )
                    };

                let (aabb_dist, _, _) = aabb_closest_points(bi_min, bi_max, bj_min, bj_max);

                let rep = if aabb_dist <= INTERFERENCE_AABB_EPS_MM {
                    solid_i.check_collision(solid_j)
                } else if should_prune_exact_distance(aabb_dist, frame_min_clearance) {
                    CollisionReport {
                        min_distance_mm: aabb_dist,
                        interferes: false,
                        interference_volume_mm3: 0.0,
                        point_a: [0.0; 3],
                        point_b: [0.0; 3],
                    }
                } else {
                    let mut exact = solid_i.check_collision(solid_j);
                    exact.interferes = false;
                    exact.interference_volume_mm3 = 0.0;
                    exact.min_distance_mm = exact.min_distance_mm.max(aabb_dist);
                    exact
                };

                if rep.interferes {
                    frame_collisions.push((name_i.to_string(), name_j.to_string()));
                    max_vol = max_vol.max(rep.interference_volume_mm3);
                } else {
                    frame_min_clearance = Some(match frame_min_clearance {
                        Some(prev) => prev.min(rep.min_distance_mm),
                        None => rep.min_distance_mm,
                    });
                }
            }
        }

        let has_collision = !frame_collisions.is_empty();
        if has_collision {
            any_collision = true;
            if first_collision_value.is_none() {
                first_collision_value = Some(value);
            }
        }
        if let Some(c) = frame_min_clearance {
            overall_min_clearance_mm = Some(match overall_min_clearance_mm {
                Some(prev) => prev.min(c),
                None => c,
            });
        }

        frames.push(MotionFrameResult {
            step_index,
            value,
            has_collision,
            collision_count: frame_collisions.len(),
            max_interference_volume_mm3: max_vol,
            min_clearance_mm: frame_min_clearance,
            colliding_pairs: frame_collisions,
        });
    }

    MotionStudyReport {
        component_id: component_id.to_string(),
        component_name: comp_name,
        kind,
        start_val,
        end_val,
        steps: n_steps,
        frames,
        any_collision,
        first_collision_value,
        overall_min_clearance_mm,
        elapsed_ms: t0.elapsed().as_secs_f64() * 1000.0,
        warnings,
    }
}

struct SolvedCompSpec<'a> {
    id: ComponentId,
    root_comp_id: ComponentId,
    display_name: String,
    bom_name: String,
    part_number: String,
    source: &'a ComponentSource,
    translation_mm: [f64; 3],
    rotation_deg: [f64; 3],
    fixed: bool,
    color: [f32; 3],
    material: Option<MaterialKind>,
}

struct FlattenedAssembly<'a> {
    components: Vec<SolvedCompSpec<'a>>,
    mates: Vec<(usize, AssemblyMate)>,
    flex_children: HashMap<ComponentId, Vec<ComponentId>>,
    propagated_patterns: Vec<(AssemblyPattern, Option<(ComponentId, Pose3D)>)>,
}

fn mate_default_axis(kind: &MateKind) -> [f64; 3] {
    match kind {
        MateKind::Rigid { .. } => [0.0, 1.0, 0.0],
        MateKind::Coincident { axis, .. }
        | MateKind::Concentric { axis }
        | MateKind::Distance { axis, .. }
        | MateKind::Revolute { axis, .. }
        | MateKind::Slider { axis, .. }
        | MateKind::Parallel { axis }
        | MateKind::Perpendicular { axis }
        | MateKind::Angle { axis, .. }
        | MateKind::LimitDistance { axis, .. }
        | MateKind::GearRatio { axis, .. } => axis.unit_vec(),
    }
}

fn remap_anchor_to_local(
    anchor: Option<MateAnchor>,
    default_axis: [f64; 3],
    anchor_local_pose: Pose3D,
) -> MateAnchor {
    let anc = anchor.unwrap_or_else(|| MateAnchor::new([0.0; 3], default_axis));
    let q_inv = anchor_local_pose.q.conjugate();
    let local_origin = q_inv.rot_vec(v3_sub(anc.origin_mm, anchor_local_pose.t));
    let local_axis = v3_norm(q_inv.rot_vec(anc.axis));
    MateAnchor {
        origin_mm: local_origin,
        axis: local_axis,
    }
}

fn transform_pattern_world(pat: &AssemblyPattern, pose: Pose3D) -> AssemblyPattern {
    match pat {
        AssemblyPattern::Linear {
            id,
            name,
            source_component_id,
            dir_1,
            step_1_mm,
            count_1,
            dir_2,
            step_2_mm,
            count_2,
        } => AssemblyPattern::Linear {
            id: *id,
            name: name.clone(),
            source_component_id: *source_component_id,
            dir_1: pose.q.rot_vec(*dir_1),
            step_1_mm: *step_1_mm,
            count_1: *count_1,
            dir_2: pose.q.rot_vec(*dir_2),
            step_2_mm: *step_2_mm,
            count_2: *count_2,
        },
        AssemblyPattern::Circular {
            id,
            name,
            source_component_id,
            axis_origin,
            axis_dir,
            count,
            total_angle_deg,
        } => AssemblyPattern::Circular {
            id: *id,
            name: name.clone(),
            source_component_id: *source_component_id,
            axis_origin: v3_add(pose.t, pose.q.rot_vec(*axis_origin)),
            axis_dir: pose.q.rot_vec(*axis_dir),
            count: *count,
            total_angle_deg: *total_angle_deg,
        },
        AssemblyPattern::Mirror {
            id,
            name,
            source_component_id,
            plane_origin,
            plane_normal,
        } => AssemblyPattern::Mirror {
            id: *id,
            name: name.clone(),
            source_component_id: *source_component_id,
            plane_origin: v3_add(pose.t, pose.q.rot_vec(*plane_origin)),
            plane_normal: pose.q.rot_vec(*plane_normal),
        },
    }
}

fn remap_pattern_source(pat: &AssemblyPattern, new_source_id: ComponentId) -> AssemblyPattern {
    let mut out = pat.clone();
    match &mut out {
        AssemblyPattern::Linear {
            source_component_id,
            ..
        }
        | AssemblyPattern::Circular {
            source_component_id,
            ..
        }
        | AssemblyPattern::Mirror {
            source_component_id,
            ..
        } => *source_component_id = new_source_id,
    }
    out
}

fn reflect_point(p: [f64; 3], plane_origin: [f64; 3], unit_normal: [f64; 3]) -> [f64; 3] {
    let d = v3_dot(v3_sub(p, plane_origin), unit_normal);
    [
        p[0] - 2.0 * d * unit_normal[0],
        p[1] - 2.0 * d * unit_normal[1],
        p[2] - 2.0 * d * unit_normal[2],
    ]
}

struct FlattenCtx<'a> {
    components: Vec<SolvedCompSpec<'a>>,
    mates: Vec<(usize, AssemblyMate)>,
    propagated_patterns: Vec<(AssemblyPattern, Option<(ComponentId, Pose3D)>)>,
    next_comp_id: ComponentId,
    next_mate_id: MateId,
    next_mate_idx: usize,
}

#[allow(clippy::too_many_arguments)]
fn flatten_flexible_sub<'a>(
    sub: &'a AssemblyDocument,
    parent_pose: Pose3D,
    parent_fixed: bool,
    name_prefix: &str,
    root_comp_id: ComponentId,
    depth: usize,
    ctx: &mut FlattenCtx<'a>,
    collected_children: &mut Vec<ComponentId>,
) -> Option<(ComponentId, Pose3D)> {
    const MAX_FLEX_DEPTH: usize = 16;
    if depth >= MAX_FLEX_DEPTH {
        return None;
    }

    // Determine the representative anchor component inside `sub` (first active fixed component,
    // or first active component if none is fixed).
    let anchor_orig_id = sub
        .components
        .iter()
        .find(|c| !c.suppressed && c.fixed)
        .or_else(|| sub.components.iter().find(|c| !c.suppressed))
        .map(|c| c.id)?;

    // Maps original inner component ID -> (flattened ID, local pose inside `sub`, was_inner_fixed)
    let mut local_map: HashMap<ComponentId, (ComponentId, Pose3D, bool)> = HashMap::new();

    for inner in &sub.components {
        if inner.suppressed {
            continue;
        }
        let inner_local = Pose3D {
            t: inner.translation_mm,
            q: Quat::from_euler_xyz_deg(inner.rotation_deg),
        };
        let world_pose = Pose3D {
            t: v3_add(parent_pose.t, parent_pose.q.rot_vec(inner_local.t)),
            q: parent_pose.q.mul(inner_local.q).normalized(),
        };
        let eff_fixed = parent_fixed && inner.fixed;
        let child_prefix = format!("{name_prefix} / {}", inner.name);

        if inner.flexible {
            if let ComponentSource::SubAssembly(nested_sub) = &inner.source {
                if let Some((nested_anc_id, nested_anc_local)) = flatten_flexible_sub(
                    nested_sub,
                    world_pose,
                    eff_fixed,
                    &child_prefix,
                    root_comp_id,
                    depth + 1,
                    ctx,
                    collected_children,
                ) {
                    let combined_local = Pose3D {
                        t: v3_add(inner_local.t, inner_local.q.rot_vec(nested_anc_local.t)),
                        q: inner_local.q.mul(nested_anc_local.q).normalized(),
                    };
                    local_map.insert(inner.id, (nested_anc_id, combined_local, inner.fixed));
                }
                continue;
            }
        }

        let flat_id = ctx.next_comp_id;
        ctx.next_comp_id = ctx.next_comp_id.saturating_add(1);
        ctx.components.push(SolvedCompSpec {
            id: flat_id,
            root_comp_id,
            display_name: child_prefix,
            bom_name: inner.name.clone(),
            part_number: inner.part_number.clone(),
            source: &inner.source,
            translation_mm: world_pose.t,
            rotation_deg: world_pose.q.to_euler_xyz_deg(),
            fixed: eff_fixed,
            color: inner.color,
            material: inner.material,
        });
        collected_children.push(flat_id);
        local_map.insert(inner.id, (flat_id, inner_local, inner.fixed));
    }

    let (anchor_flat_id, anchor_local_pose, _) = *local_map.get(&anchor_orig_id)?;
    let anchor_world_pose = Pose3D {
        t: v3_add(parent_pose.t, parent_pose.q.rot_vec(anchor_local_pose.t)),
        q: parent_pose.q.mul(anchor_local_pose.q).normalized(),
    };

    // When the flexible sub-assembly is NOT fixed in the parent, keep any multiple internal
    // grounded (`inner.fixed`) parts locked rigidly to the sub-assembly anchor so they move as
    // a single sub-assembly ground frame.
    if !parent_fixed {
        for (&orig_id, &(flat_id, local_pose, was_fixed)) in &local_map {
            if was_fixed && orig_id != anchor_orig_id {
                let rel_offset = anchor_local_pose
                    .q
                    .conjugate()
                    .rot_vec(v3_sub(local_pose.t, anchor_local_pose.t));
                let mate_id = ctx.next_mate_id;
                ctx.next_mate_id = ctx.next_mate_id.saturating_add(1);
                let mate_idx = ctx.next_mate_idx;
                ctx.next_mate_idx += 1;
                ctx.mates.push((
                    mate_idx,
                    AssemblyMate {
                        id: mate_id,
                        name: format!("{name_prefix} / Grundrahmen-Verbindung"),
                        comp_a: anchor_flat_id,
                        comp_b: flat_id,
                        kind: MateKind::Rigid {
                            offset_mm: rel_offset,
                        },
                        anchor_a: None,
                        anchor_b: None,
                        suppressed: false,
                    },
                ));
            }
        }
    }

    // Propagate internal mates into the parent constraint solver
    for m in &sub.mates {
        if m.suppressed {
            continue;
        }
        let (Some(&(flat_a, _, _)), Some(&(flat_b, _, _))) =
            (local_map.get(&m.comp_a), local_map.get(&m.comp_b))
        else {
            continue;
        };
        let mate_id = ctx.next_mate_id;
        ctx.next_mate_id = ctx.next_mate_id.saturating_add(1);
        let mate_idx = ctx.next_mate_idx;
        ctx.next_mate_idx += 1;
        let mut remapped = m.clone();
        remapped.id = mate_id;
        remapped.name = format!("{name_prefix} / {}", m.name);
        remapped.comp_a = flat_a;
        remapped.comp_b = flat_b;
        ctx.mates.push((mate_idx, remapped));
    }

    // Propagate internal patterns of the flexible sub-assembly
    for pat in &sub.patterns {
        if let Some(&(flat_src, _, _)) = local_map.get(&pat.source_component_id()) {
            let remapped = remap_pattern_source(pat, flat_src);
            let world_pat = transform_pattern_world(&remapped, parent_pose);
            ctx.propagated_patterns
                .push((world_pat, Some((anchor_flat_id, anchor_world_pose))));
        }
    }

    Some((anchor_flat_id, anchor_local_pose))
}

fn flatten_assembly_for_solve(doc: &AssemblyDocument) -> FlattenedAssembly<'_> {
    let next_comp_id = doc
        .components
        .iter()
        .map(|c| c.id)
        .max()
        .unwrap_or(0)
        .saturating_add(1);
    let next_mate_id = doc
        .mates
        .iter()
        .map(|m| m.id)
        .max()
        .unwrap_or(0)
        .saturating_add(1);

    let mut ctx = FlattenCtx {
        components: Vec::with_capacity(doc.components.len()),
        mates: Vec::with_capacity(doc.mates.len()),
        propagated_patterns: Vec::new(),
        next_comp_id,
        next_mate_id,
        next_mate_idx: doc.mates.len(),
    };
    let mut flex_anchors: HashMap<ComponentId, (ComponentId, Pose3D)> = HashMap::new();
    let mut flex_children: HashMap<ComponentId, Vec<ComponentId>> = HashMap::new();

    for c in &doc.components {
        if c.suppressed {
            continue;
        }
        if c.flexible {
            if let ComponentSource::SubAssembly(sub) = &c.source {
                let parent_pose = Pose3D {
                    t: c.translation_mm,
                    q: Quat::from_euler_xyz_deg(c.rotation_deg),
                };
                let mut children = Vec::new();
                if let Some(anc) = flatten_flexible_sub(
                    sub,
                    parent_pose,
                    c.fixed,
                    &c.name,
                    c.id,
                    0,
                    &mut ctx,
                    &mut children,
                ) {
                    flex_anchors.insert(c.id, anc);
                    flex_children.insert(c.id, children);
                }
                continue;
            }
        }
        ctx.components.push(SolvedCompSpec {
            id: c.id,
            root_comp_id: c.id,
            display_name: c.name.clone(),
            bom_name: c.name.clone(),
            part_number: c.part_number.clone(),
            source: &c.source,
            translation_mm: c.translation_mm,
            rotation_deg: c.rotation_deg,
            fixed: c.fixed,
            color: c.color,
            material: c.material,
        });
    }

    // Remap top-level mates onto flexible sub-assembly anchor components where applicable
    let mut top_mates: Vec<(usize, AssemblyMate)> = Vec::with_capacity(doc.mates.len());
    for (orig_idx, m) in doc.mates.iter().enumerate() {
        if m.suppressed {
            continue;
        }
        let mut rm = m.clone();
        let default_ax = mate_default_axis(&rm.kind);
        if let Some(&(flat_a, anc_pose_a)) = flex_anchors.get(&rm.comp_a) {
            rm.comp_a = flat_a;
            rm.anchor_a = Some(remap_anchor_to_local(rm.anchor_a, default_ax, anc_pose_a));
        }
        if let Some(&(flat_b, anc_pose_b)) = flex_anchors.get(&rm.comp_b) {
            rm.comp_b = flat_b;
            rm.anchor_b = Some(remap_anchor_to_local(rm.anchor_b, default_ax, anc_pose_b));
        }
        top_mates.push((orig_idx, rm));
    }
    top_mates.extend(ctx.mates);

    FlattenedAssembly {
        components: ctx.components,
        mates: top_mates,
        flex_children,
        propagated_patterns: ctx.propagated_patterns,
    }
}

/// Dense Gaussian elimination with partial pivoting for small N x N normal equations.
#[derive(Debug, Clone, Copy)]
struct Pose3D {
    t: [f64; 3],
    q: Quat,
}

#[derive(Debug, Clone, Copy)]
struct Quat {
    w: f64,
    x: f64,
    y: f64,
    z: f64,
}

impl Quat {
    const IDENTITY: Self = Self {
        w: 1.0,
        x: 0.0,
        y: 0.0,
        z: 0.0,
    };

    fn normalized(self) -> Self {
        let n = (self.w * self.w + self.x * self.x + self.y * self.y + self.z * self.z).sqrt();
        if n < 1e-15 {
            Self::IDENTITY
        } else {
            Self {
                w: self.w / n,
                x: self.x / n,
                y: self.y / n,
                z: self.z / n,
            }
        }
    }

    fn conjugate(self) -> Self {
        Self {
            w: self.w,
            x: -self.x,
            y: -self.y,
            z: -self.z,
        }
    }

    fn mul(self, o: Self) -> Self {
        Self {
            w: self.w * o.w - self.x * o.x - self.y * o.y - self.z * o.z,
            x: self.w * o.x + self.x * o.w + self.y * o.z - self.z * o.y,
            y: self.w * o.y - self.x * o.z + self.y * o.w + self.z * o.x,
            z: self.w * o.z + self.x * o.y - self.y * o.x + self.z * o.w,
        }
    }

    /// Extrinsic XYZ (`R = Rz(rz) * Ry(ry) * Rx(rx)`) matching OpenCASCADE `transform_shape`.
    fn from_euler_xyz_deg(deg: [f64; 3]) -> Self {
        let (hx, hy, hz) = (
            deg[0].to_radians() * 0.5,
            deg[1].to_radians() * 0.5,
            deg[2].to_radians() * 0.5,
        );
        let qx = Self {
            w: hx.cos(),
            x: hx.sin(),
            y: 0.0,
            z: 0.0,
        };
        let qy = Self {
            w: hy.cos(),
            x: 0.0,
            y: hy.sin(),
            z: 0.0,
        };
        let qz = Self {
            w: hz.cos(),
            x: 0.0,
            y: 0.0,
            z: hz.sin(),
        };
        qz.mul(qy).mul(qx).normalized()
    }

    /// Extracts extrinsic XYZ degrees (`R = Rz(rz) * Ry(ry) * Rx(rx)`) with explicit
    /// gimbal-lock handling when `ry -> ±90°` (`|sinp| >= 1 - 1e-7`).
    fn to_euler_xyz_deg(self) -> [f64; 3] {
        let q = self.normalized();
        let sinp = (2.0 * (q.w * q.y - q.z * q.x)).clamp(-1.0, 1.0);
        if sinp.abs() >= 1.0 - 1e-7 {
            let sgn = sinp.signum();
            let ry = sgn * std::f64::consts::FRAC_PI_2;
            let r01 = 2.0 * (q.x * q.y - q.w * q.z);
            let r11 = 1.0 - 2.0 * (q.x * q.x + q.z * q.z);
            let rx = (sgn * r01).atan2(r11);
            let rz = 0.0_f64;
            return [rx.to_degrees(), ry.to_degrees(), rz.to_degrees()];
        }
        let sinr_cosp = 2.0 * (q.w * q.x + q.y * q.z);
        let cosr_cosp = 1.0 - 2.0 * (q.x * q.x + q.y * q.y);
        let rx = sinr_cosp.atan2(cosr_cosp);
        let ry = sinp.asin();
        let siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
        let cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
        let rz = siny_cosp.atan2(cosy_cosp);
        [rx.to_degrees(), ry.to_degrees(), rz.to_degrees()]
    }

    fn from_rotvec(w: [f64; 3]) -> Self {
        let theta = (w[0] * w[0] + w[1] * w[1] + w[2] * w[2]).sqrt();
        if theta < 1e-12 {
            Self {
                w: 1.0,
                x: 0.5 * w[0],
                y: 0.5 * w[1],
                z: 0.5 * w[2],
            }
            .normalized()
        } else {
            let s = (0.5 * theta).sin() / theta;
            Self {
                w: (0.5 * theta).cos(),
                x: w[0] * s,
                y: w[1] * s,
                z: w[2] * s,
            }
            .normalized()
        }
    }

    fn to_rotvec(self) -> [f64; 3] {
        let mut q = self.normalized();
        if q.w < 0.0 {
            q.w = -q.w;
            q.x = -q.x;
            q.y = -q.y;
            q.z = -q.z;
        }
        let vnorm = (q.x * q.x + q.y * q.y + q.z * q.z).sqrt();
        if vnorm < 1e-12 {
            [2.0 * q.x, 2.0 * q.y, 2.0 * q.z]
        } else {
            let theta = 2.0 * vnorm.atan2(q.w);
            let k = theta / vnorm;
            [q.x * k, q.y * k, q.z * k]
        }
    }

    fn rot_vec(self, v: [f64; 3]) -> [f64; 3] {
        let u = [self.x, self.y, self.z];
        let uv = v3_cross(u, v);
        let uuv = v3_cross(u, uv);
        [
            v[0] + 2.0 * (self.w * uv[0] + uuv[0]),
            v[1] + 2.0 * (self.w * uv[1] + uuv[1]),
            v[2] + 2.0 * (self.w * uv[2] + uuv[2]),
        ]
    }
}

fn v3_add(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

fn v3_sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn v3_dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn v3_cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn v3_norm(a: [f64; 3]) -> [f64; 3] {
    let n = v3_dot(a, a).sqrt();
    if n < 1e-12 {
        [0.0, 1.0, 0.0]
    } else {
        [a[0] / n, a[1] / n, a[2] / n]
    }
}

fn ortho_basis(n: [f64; 3]) -> ([f64; 3], [f64; 3]) {
    let helper = if n[0].abs() < 0.8 {
        [1.0, 0.0, 0.0]
    } else {
        [0.0, 1.0, 0.0]
    };
    let u = v3_norm(v3_cross(n, helper));
    let v = v3_cross(n, u);
    (u, v)
}

fn wrap_rad(a: f64) -> f64 {
    if !a.is_finite() {
        return 0.0;
    }
    let w = (a + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU) - std::f64::consts::PI;
    if w <= -std::f64::consts::PI {
        std::f64::consts::PI
    } else {
        w
    }
}

/// Geodesic 2D axis-alignment residual (in radians) projecting the exact minimal rotation vector
/// from `wa_n` to `wb_n` onto the tangent basis `(ua, va)`.
/// Equals `[0, 0]` IF AND ONLY IF `wb_n == +wa_n` (never vanishes at the 180-deg inverted state!).
fn axis_align_err(wa_n: [f64; 3], wb_n: [f64; 3], ua: [f64; 3], va: [f64; 3]) -> [f64; 2] {
    let c = v3_cross(wa_n, wb_n);
    let sin_t = v3_dot(c, c).sqrt();
    let cos_t = v3_dot(wa_n, wb_n).clamp(-1.0, 1.0);
    if sin_t > 1e-8 {
        let theta = sin_t.atan2(cos_t);
        let scale = theta / sin_t;
        let rv = [c[0] * scale, c[1] * scale, c[2] * scale];
        [v3_dot(rv, ua), v3_dot(rv, va)]
    } else if cos_t >= 0.0 {
        [0.0, 0.0]
    } else {
        // Exact 180-degree antiparallel inversion: non-zero pi residual breaks the saddle point
        [std::f64::consts::PI, 0.0]
    }
}

/// Signed twist angle (radians) of body B's local anchor tangent relative to body A's local anchor
/// tangent projected perpendicular to world axis `wa_n = qa * local_ax_a`.
/// Works cleanly even when `local_ax_a != local_ax_b` and at arbitrary 3D orientations.
fn twist_between_frames(qa: Quat, local_ax_a: [f64; 3], qb: Quat, local_ax_b: [f64; 3]) -> f64 {
    let ax_a = v3_norm(local_ax_a);
    let ax_b = v3_norm(local_ax_b);
    let (ref_a, _) = ortho_basis(ax_a);
    let (ref_b, _) = ortho_basis(ax_b);
    let wa_n = v3_norm(qa.rot_vec(ax_a));
    let ta = v3_norm(qa.rot_vec(ref_a));
    let tb_raw = qb.rot_vec(ref_b);
    let dot_n = v3_dot(tb_raw, wa_n);
    let tb_proj = [
        tb_raw[0] - dot_n * wa_n[0],
        tb_raw[1] - dot_n * wa_n[1],
        tb_raw[2] - dot_n * wa_n[2],
    ];
    let tb_norm = v3_dot(tb_proj, tb_proj).sqrt();
    if tb_norm < 1e-9 {
        return 0.0;
    }
    let tb = [
        tb_proj[0] / tb_norm,
        tb_proj[1] / tb_norm,
        tb_proj[2] / tb_norm,
    ];
    let sin_a = v3_dot(wa_n, v3_cross(ta, tb));
    let cos_a = v3_dot(ta, tb);
    sin_a.atan2(cos_a)
}

/// Exact Swing-Twist decomposition returning the signed spin angle (radians in `[-pi, pi]`)
/// around the shaft's true local axis `local_axis` regardless of 3D orientation/tilt.
fn shaft_spin_angle(q: Quat, local_axis: [f64; 3]) -> f64 {
    let qn = q.normalized();
    let ax = v3_norm(local_axis);
    let v = [qn.x, qn.y, qn.z];
    let proj = v3_dot(v, ax);
    if qn.w * qn.w + proj * proj > 1e-18 {
        wrap_rad(2.0 * proj.atan2(qn.w))
    } else {
        // Exact 180-degree shaft inversion (w_swing == 0): extract spin in the plane perpendicular to `ax`
        let (u_ref, v_ref) = ortho_basis(ax);
        wrap_rad(2.0 * (-v3_dot(v, v_ref)).atan2(v3_dot(v, u_ref)))
    }
}

fn solve_dense_linear(a: &mut [f64], b: &mut [f64], n: usize) -> Option<Vec<f64>> {
    for col in 0..n {
        let mut pivot_row = col;
        let mut max_val = a[col * n + col].abs();
        for r in (col + 1)..n {
            let v = a[r * n + col].abs();
            if v > max_val {
                max_val = v;
                pivot_row = r;
            }
        }
        if max_val < 1e-14 {
            return None;
        }
        if pivot_row != col {
            for k in col..n {
                a.swap(col * n + k, pivot_row * n + k);
            }
            b.swap(col, pivot_row);
        }
        let piv = a[col * n + col];
        for r in (col + 1)..n {
            let factor = a[r * n + col] / piv;
            if factor.abs() < 1e-18 {
                continue;
            }
            for k in col..n {
                a[r * n + k] -= factor * a[col * n + k];
            }
            b[r] -= factor * b[col];
        }
    }
    let mut x = vec![0.0_f64; n];
    for i in (0..n).rev() {
        let mut sum = b[i];
        for k in (i + 1)..n {
            sum -= a[i * n + k] * x[k];
        }
        x[i] = sum / a[i * n + i];
    }
    Some(x)
}

/// Computes exact numerical rank of a row-subset matrix using Gaussian/Householder elimination with complete pivoting.
fn dense_rank(mut mat: Vec<f64>, rows: usize, cols: usize, tol: f64) -> usize {
    if rows == 0 || cols == 0 {
        return 0;
    }
    let mut rank = 0usize;
    let limit = rows.min(cols);
    for step in 0..limit {
        // Complete pivoting over submatrix [step..rows, step..cols]
        let mut best_r = step;
        let mut best_c = step;
        let mut best_v = 0.0_f64;
        for r in step..rows {
            for c in step..cols {
                let v = mat[r * cols + c].abs();
                if v > best_v {
                    best_v = v;
                    best_r = r;
                    best_c = c;
                }
            }
        }
        if best_v <= tol {
            break;
        }
        if best_r != step {
            for c in step..cols {
                mat.swap(step * cols + c, best_r * cols + c);
            }
        }
        if best_c != step {
            for r in 0..rows {
                mat.swap(r * cols + step, r * cols + best_c);
            }
        }
        let piv = mat[step * cols + step];
        for r in (step + 1)..rows {
            let f = mat[r * cols + step] / piv;
            if f.abs() < 1e-18 {
                continue;
            }
            for c in step..cols {
                mat[r * cols + c] -= f * mat[step * cols + c];
            }
        }
        rank += 1;
    }
    rank
}

fn matrix_rank_subset(jac: &[f64], n_cols: usize, rows: &[usize], tol: f64) -> usize {
    if rows.is_empty() || n_cols == 0 {
        return 0;
    }
    let mut sub = Vec::with_capacity(rows.len() * n_cols);
    for &r in rows {
        sub.extend_from_slice(&jac[r * n_cols..(r + 1) * n_cols]);
    }
    dense_rank(sub, rows.len(), n_cols, tol)
}

/// Computes exact minimum Euclidean distance and closest boundary points between two AABBs.
fn aabb_closest_points(
    a_min: [f64; 3],
    a_max: [f64; 3],
    b_min: [f64; 3],
    b_max: [f64; 3],
) -> (f64, [f64; 3], [f64; 3]) {
    let mut pa = [0.0_f64; 3];
    let mut pb = [0.0_f64; 3];
    let mut d2 = 0.0_f64;
    for k in 0..3 {
        if a_max[k] < b_min[k] {
            pa[k] = a_max[k];
            pb[k] = b_min[k];
            let g = b_min[k] - a_max[k];
            d2 += g * g;
        } else if b_max[k] < a_min[k] {
            pa[k] = a_min[k];
            pb[k] = b_max[k];
            let g = a_min[k] - b_max[k];
            d2 += g * g;
        } else {
            let mid = 0.5 * (a_min[k].max(b_min[k]) + a_max[k].min(b_max[k]));
            pa[k] = mid;
            pb[k] = mid;
        }
    }
    (d2.sqrt(), pa, pb)
}

/// Computes `(rank, null_basis)` of a row-subset of `jac` via Gauss-Jordan RREF with complete pivoting.
/// Each vector in `null_basis` has length `n_cols` and satisfies `J_sub * v = 0`.
fn dense_nullspace_subset(
    jac: &[f64],
    n_cols: usize,
    rows: &[usize],
    tol: f64,
) -> (usize, Vec<Vec<f64>>) {
    if n_cols == 0 {
        return (0, Vec::new());
    }
    let m = rows.len();
    if m == 0 {
        let mut basis = Vec::with_capacity(n_cols);
        for c in 0..n_cols {
            let mut v = vec![0.0_f64; n_cols];
            v[c] = 1.0;
            basis.push(v);
        }
        return (0, basis);
    }

    let mut mat = Vec::with_capacity(m * n_cols);
    for &r in rows {
        mat.extend_from_slice(&jac[r * n_cols..(r + 1) * n_cols]);
    }
    let mut col_perm: Vec<usize> = (0..n_cols).collect();
    let mut rank = 0usize;
    let limit = m.min(n_cols);

    for step in 0..limit {
        let mut best_r = step;
        let mut best_c = step;
        let mut best_v = 0.0_f64;
        for r in step..m {
            for c in step..n_cols {
                let v = mat[r * n_cols + c].abs();
                if v > best_v {
                    best_v = v;
                    best_r = r;
                    best_c = c;
                }
            }
        }
        if best_v <= tol {
            break;
        }
        if best_r != step {
            for c in 0..n_cols {
                mat.swap(step * n_cols + c, best_r * n_cols + c);
            }
        }
        if best_c != step {
            for r in 0..m {
                mat.swap(r * n_cols + step, r * n_cols + best_c);
            }
            col_perm.swap(step, best_c);
        }

        let piv = mat[step * n_cols + step];
        for c in step..n_cols {
            mat[step * n_cols + c] /= piv;
        }
        for r in 0..m {
            if r == step {
                continue;
            }
            let f = mat[r * n_cols + step];
            if f.abs() < 1e-18 {
                continue;
            }
            for c in step..n_cols {
                mat[r * n_cols + c] -= f * mat[step * n_cols + c];
            }
        }
        rank += 1;
    }

    let mut basis = Vec::with_capacity(n_cols.saturating_sub(rank));
    for free_c in rank..n_cols {
        let mut v = vec![0.0_f64; n_cols];
        v[col_perm[free_c]] = 1.0;
        for p in 0..rank {
            v[col_perm[p]] = -mat[p * n_cols + free_c];
        }
        basis.push(v);
    }
    (rank, basis)
}

pub fn bom_to_csv(bom: &[BomItem]) -> String {
    let mut out = String::from(
        "Pos;Artikelnummer;Benennung;Werkstoff;Menge;Einzelmasse_g;Gesamtmasse_g;Volumen_cm3\n",
    );
    for row in bom {
        out.push_str(&format!(
            "{};{};{};{};{};{:.1};{:.1};{:.2}\n",
            row.item_no,
            row.part_number,
            row.name,
            row.material,
            row.quantity,
            row.unit_mass_grams,
            row.total_mass_grams,
            row.volume_cm3
        ));
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sample_chuck_assembly_builds_without_collision_and_generates_bom() {
        let asm = AssemblyDocument::sample_hainbuch_chuck_assembly();
        let out = asm.solve_and_build(0.25);
        assert_eq!(out.components.len(), 4);
        assert_eq!(out.bom.len(), 4);
        assert!(out.total_mass_grams > 1000.0);
        let hits: Vec<_> = out
            .collisions
            .iter()
            .filter(|c| c.report.interferes)
            .collect();
        assert!(
            hits.is_empty(),
            "expected 0 collisions in default assembly, got: {:?}",
            hits
        );
        assert!(out.compound_solid.is_some());
        let csv = bom_to_csv(&out.bom);
        assert!(csv.contains("HB-1001-DN110"));
    }

    #[test]
    fn mate_collision_detected_when_components_overlap() {
        let mut asm = AssemblyDocument::sample_hainbuch_chuck_assembly();
        // Force collet down into flange so they overlap volumetrically
        for m in &mut asm.mates {
            if let MateKind::Distance { distance_mm, .. } = &mut m.kind {
                if *distance_mm > 20.0 {
                    *distance_mm = 10.0;
                }
            }
        }
        let out = asm.solve_and_build(0.3);
        let hits: Vec<_> = out
            .collisions
            .iter()
            .filter(|c| c.report.interferes)
            .collect();
        assert!(
            !hits.is_empty(),
            "expected volumetric collision when collet overlaps flange"
        );
        assert!(hits[0].report.interference_volume_mm3 > 100.0);
    }

    #[test]
    fn hcasm_json_roundtrip_and_exploded_view() {
        let mut asm = AssemblyDocument::sample_hainbuch_chuck_assembly();
        asm.exploded_factor = 1.0;
        let json = serde_json::to_string(&asm).unwrap();
        let loaded = AssemblyDocument::from_json_str(&json).unwrap();
        assert_eq!(loaded.components.len(), 4);
        assert_eq!(loaded.mates.len(), 5);
        let out = loaded.solve_and_build(0.3);
        // Collet should be exploded higher than its assembled Y=36.5
        assert!(out.components[1].translation_mm[1] > 50.0);
    }

    #[test]
    fn subassembly_limit_gear_mates_clearance_and_cog() {
        let mut sub = AssemblyDocument::empty("SubSpindle");
        let base_part = PartDocument::sample_hainbuch_flange();
        sub.add_part_component(
            "FlanschSub",
            "SUB-01",
            base_part.clone(),
            [0.0, 0.0, 0.0],
            [0.0; 3],
            true,
            [0.7, 0.7, 0.75],
        );

        let mut top = AssemblyDocument::empty("TopMachine");
        let c1 = top.add_subassembly_component(
            "SpindelBaugruppe",
            "ASM-100",
            sub,
            [0.0, 0.0, 0.0],
            [0.0; 3],
            true,
            [0.7, 0.7, 0.75],
        );
        let c2 = top.add_part_component(
            "Gegenstueck",
            "PRT-200",
            base_part,
            [0.0, 200.0, 0.0],
            [0.0; 3],
            false,
            [0.8, 0.2, 0.2],
        );
        top.add_mate(
            "LimitY",
            c1,
            c2,
            MateKind::LimitDistance {
                axis: MateAxis::Y,
                min_mm: 70.0,
                max_mm: 120.0,
            },
        );
        top.add_mate(
            "GearY",
            c1,
            c2,
            MateKind::GearRatio {
                axis: MateAxis::Y,
                ratio: 2.0,
            },
        );

        let out = top.solve_and_build(0.35);
        assert_eq!(out.components.len(), 2);
        assert!(out.mate_residual_mm < 1e-4);
        assert!((out.components[1].translation_mm[1] - 120.0).abs() < 1e-3);
        assert!(out.min_clearance_mm.unwrap_or(0.0) > 10.0);
        assert!(out.center_of_gravity_mm[1] > 40.0);
        assert_eq!(out.dof_status.get(&c1), Some(&ComponentDofStatus::Fixed));
    }

    #[test]
    fn jacobian_solver_detects_redundant_and_conflicting_mates_with_true_dof() {
        let base_part = PartDocument::sample_hainbuch_flange();

        // Case 1: TWO duplicate Coincident(Y) mates MUST NOT falsely report 0 remaining DOF!
        // Rank of two identical Coincident(Y) mates is 3 -> remaining DOF = 3, status = OverConstrained.
        let mut red_asm = AssemblyDocument::empty("RedundantTest");
        let a = red_asm.add_part_component(
            "Base",
            "A",
            base_part.clone(),
            [0.0; 3],
            [0.0; 3],
            true,
            [0.7; 3],
        );
        let b = red_asm.add_part_component(
            "PartB",
            "B",
            base_part.clone(),
            [10.0, 50.0, 0.0],
            [5.0, 0.0, 0.0],
            false,
            [0.8; 3],
        );
        red_asm.add_mate(
            "Coinc1",
            a,
            b,
            MateKind::Coincident {
                axis: MateAxis::Y,
                offset_mm: 20.0,
            },
        );
        red_asm.add_mate(
            "Coinc2_Dup",
            a,
            b,
            MateKind::Coincident {
                axis: MateAxis::Y,
                offset_mm: 20.0,
            },
        );
        let out_red = red_asm.solve_and_build(0.4);
        assert_eq!(out_red.solve_status, AssemblySolveStatus::OverConstrained);
        assert_eq!(
            out_red.total_remaining_dof, 3,
            "duplicate Coincident(Y) must leave 3 DOF, not 0"
        );
        assert_eq!(
            out_red.dof_status.get(&b),
            Some(&ComponentDofStatus::UnderConstrained(3))
        );
        assert_eq!(out_red.mate_diagnostics[0].status, MateStatus::Satisfied);
        assert_eq!(out_red.mate_diagnostics[1].status, MateStatus::Redundant);
        assert!(out_red.mate_residual_mm < 1e-4);

        // Case 2: Conflicting Distance(Y, 40) + Distance(Y, 80) MUST report Inconsistent + Conflicting mates!
        let mut conf_asm = AssemblyDocument::empty("ConflictTest");
        let ca = conf_asm.add_part_component(
            "Base",
            "A",
            base_part.clone(),
            [0.0; 3],
            [0.0; 3],
            true,
            [0.7; 3],
        );
        let cb = conf_asm.add_part_component(
            "PartB",
            "B",
            base_part,
            [0.0, 50.0, 0.0],
            [0.0; 3],
            false,
            [0.8; 3],
        );
        conf_asm.add_mate(
            "Dist40",
            ca,
            cb,
            MateKind::Distance {
                axis: MateAxis::Y,
                distance_mm: 40.0,
            },
        );
        conf_asm.add_mate(
            "Dist80",
            ca,
            cb,
            MateKind::Distance {
                axis: MateAxis::Y,
                distance_mm: 80.0,
            },
        );
        let out_conf = conf_asm.solve_and_build(0.4);
        assert_eq!(out_conf.solve_status, AssemblySolveStatus::Inconsistent);
        assert!(out_conf.mate_residual_mm > 15.0);
        assert!(out_conf
            .mate_diagnostics
            .iter()
            .all(|d| d.status == MateStatus::Conflicting));
    }

    #[test]
    fn geometric_3d_local_frame_mates_align_rotated_anchors_and_separate_residuals() {
        let base_part = PartDocument::sample_hainbuch_flange();
        let mut asm = AssemblyDocument::empty("Rotated3DMateTest");
        let rot_a = [30.0, 10.0, 45.0];
        let a = asm.add_part_component(
            "TiltedBase",
            "A",
            base_part.clone(),
            [15.0, -5.0, 8.0],
            rot_a,
            true,
            [0.7; 3],
        );
        let b = asm.add_part_component(
            "FreeSpindle",
            "B",
            base_part,
            [80.0, -40.0, 50.0],
            [20.0, -35.0, 15.0],
            false,
            [0.8; 3],
        );

        let anc_a = MateAnchor::new([10.0, 20.0, 5.0], [0.0, 1.0, 0.0]);
        let anc_b = MateAnchor::new([0.0, -15.0, 0.0], [0.0, 1.0, 0.0]);
        asm.add_geometric_mate(
            "GeoConcentric",
            a,
            b,
            MateKind::Concentric { axis: MateAxis::Y },
            Some(anc_a),
            Some(anc_b),
        );
        asm.add_geometric_mate(
            "GeoDist12",
            a,
            b,
            MateKind::Distance {
                axis: MateAxis::Y,
                distance_mm: 12.0,
            },
            Some(anc_a),
            Some(anc_b),
        );

        let out = asm.solve_and_build(0.4);
        assert_eq!(out.solve_status, AssemblySolveStatus::UnderConstrained);
        assert_eq!(
            out.total_remaining_dof, 1,
            "expected 1 spin DOF around tilted 3D axis"
        );
        assert!(
            out.mate_residual_mm < 1e-4,
            "linear residual too high: {} mm",
            out.mate_residual_mm
        );
        assert!(
            out.mate_angular_residual_deg < 1e-3,
            "angular residual too high: {} deg",
            out.mate_angular_residual_deg
        );

        // Verify exact 3D world-space alignment of the two local anchors
        let qa = Quat::from_euler_xyz_deg(rot_a);
        let qb = Quat::from_euler_xyz_deg(out.components[1].rotation_deg);
        let wa_n = qa.rot_vec(anc_a.axis);
        let wb_n = qb.rot_vec(anc_b.axis);
        assert!(
            (v3_dot(wa_n, wb_n) - 1.0).abs() < 1e-5,
            "3D axes not aligned"
        );

        let wa_p = v3_add([15.0, -5.0, 8.0], qa.rot_vec(anc_a.origin_mm));
        let wb_p = v3_add(
            out.components[1].translation_mm,
            qb.rot_vec(anc_b.origin_mm),
        );
        let sep = v3_sub(wb_p, wa_p);
        let expected_sep = [wa_n[0] * 12.0, wa_n[1] * 12.0, wa_n[2] * 12.0];
        let pos_err = v3_dot(v3_sub(sep, expected_sep), v3_sub(sep, expected_sep)).sqrt();
        assert!(pos_err < 1e-3, "3D anchor offset error: {} mm", pos_err);
    }

    #[test]
    fn revolute_leaves_only_axial_rotation_free_and_slider_leaves_only_axial_translation_free() {
        let base_part = PartDocument::sample_hainbuch_flange();

        // 1. REVOLUTE JOINT: perturb axial Y, transverse X/Z, tilt X/Z, AND spin around Y (37 deg & -112 deg)
        for &spin_deg in &[37.0_f64, -112.0_f64] {
            let mut asm = AssemblyDocument::empty("RevoluteDofTest");
            let a = asm.add_part_component(
                "Base",
                "A",
                base_part.clone(),
                [0.0; 3],
                [0.0; 3],
                true,
                [0.7; 3],
            );
            let b = asm.add_part_component(
                "Rotor",
                "B",
                base_part.clone(),
                [15.0, 42.0, -9.0],
                [18.0, spin_deg, -14.0],
                false,
                [0.8; 3],
            );
            asm.add_mate(
                "HingeY",
                a,
                b,
                MateKind::Revolute {
                    axis: MateAxis::Y,
                    axial_offset_mm: 20.0,
                },
            );
            let out = asm.solve_and_build(0.5);
            assert_eq!(out.solve_status, AssemblySolveStatus::UnderConstrained);
            assert_eq!(
                out.total_remaining_dof, 1,
                "Revolute must leave exactly 1 rotational DOF"
            );
            assert!(out.mate_residual_mm < 1e-4);
            assert!(out.mate_angular_residual_deg < 1e-3);
            // Axial position MUST be locked to 20.0 mm, transverse to 0.0 mm
            let p = out.components[1].translation_mm;
            assert!(
                (p[0]).abs() < 1e-3 && (p[1] - 20.0).abs() < 1e-3 && (p[2]).abs() < 1e-3,
                "Revolute translation not locked: {:?}",
                p
            );
            // Verify exact SO(3) axis alignment (zero tilt) and preserved free spin around Y
            // (checked via quaternion invariants rather than Euler branches which flip at |ry|>90 deg!)
            let qb = Quat::from_euler_xyz_deg(out.components[1].rotation_deg);
            let wb_n = qb.rot_vec([0.0, 1.0, 0.0]);
            assert!(
                wb_n[1] > 0.99999,
                "Revolute tilt not zeroed: world axis = {:?}",
                wb_n
            );
            let solved_spin =
                twist_between_frames(Quat::IDENTITY, [0.0, 1.0, 0.0], qb, [0.0, 1.0, 0.0])
                    .to_degrees();
            let spin_diff = wrap_rad((solved_spin - spin_deg).to_radians())
                .to_degrees()
                .abs();
            assert!(
                spin_diff < 25.0,
                "Revolute should leave spin free near {spin_deg}, got {solved_spin}"
            );
        }

        // 2. SLIDER (PRISMATIC) JOINT: perturb axial Y (25 mm & 95 mm), transverse X/Z, AND all 3 rotations
        for &slide_y in &[25.0_f64, 95.0_f64] {
            let mut asm = AssemblyDocument::empty("SliderDofTest");
            let a = asm.add_part_component(
                "Rail",
                "A",
                base_part.clone(),
                [0.0; 3],
                [0.0; 3],
                true,
                [0.7; 3],
            );
            let b = asm.add_part_component(
                "Carriage",
                "B",
                base_part.clone(),
                [12.0, slide_y, -8.0],
                [15.0, 40.0, -12.0],
                false,
                [0.8; 3],
            );
            asm.add_mate(
                "SlideY",
                a,
                b,
                MateKind::Slider {
                    axis: MateAxis::Y,
                    angle_deg: 0.0,
                },
            );
            let out = asm.solve_and_build(0.5);
            assert_eq!(out.solve_status, AssemblySolveStatus::UnderConstrained);
            assert_eq!(
                out.total_remaining_dof, 1,
                "Slider must leave exactly 1 translational DOF"
            );
            assert!(out.mate_residual_mm < 1e-4);
            assert!(out.mate_angular_residual_deg < 1e-3);
            // Transverse X, Z locked to 0; axial Y MUST stay free at slide_y!
            let p = out.components[1].translation_mm;
            assert!(
                p[0].abs() < 1e-3 && p[2].abs() < 1e-3,
                "Slider transverse not locked: {:?}",
                p
            );
            assert!(
                (p[1] - slide_y).abs() < 1e-3,
                "Slider must preserve free axial position {slide_y}, got {}",
                p[1]
            );
            // ALL 3 rotations (including axial spin!) MUST be locked to 0 deg!
            let r = out.components[1].rotation_deg;
            assert!(
                r[0].abs() < 1e-2 && r[1].abs() < 1e-2 && r[2].abs() < 1e-2,
                "Slider must lock all 3 rotations: {:?}",
                r
            );
        }

        // 3. 170-deg INVERTED AXIS MUST ALIGN TO +axis (NEVER CONVERGE TO 180-deg ANTIPARALLEL!)
        let mut inv_asm = AssemblyDocument::empty("InvertedAxisTest");
        let a = inv_asm.add_part_component(
            "Base",
            "A",
            base_part.clone(),
            [0.0; 3],
            [0.0; 3],
            true,
            [0.7; 3],
        );
        let b = inv_asm.add_part_component(
            "Flipped",
            "B",
            base_part.clone(),
            [0.0, 30.0, 0.0],
            [170.0, 0.0, 0.0],
            false,
            [0.8; 3],
        );
        inv_asm.add_mate(
            "CoincFlip",
            a,
            b,
            MateKind::Coincident {
                axis: MateAxis::Y,
                offset_mm: 10.0,
            },
        );
        let out_inv = inv_asm.solve_and_build(0.5);
        assert!(out_inv.mate_residual_mm < 1e-3 && out_inv.mate_angular_residual_deg < 0.05);
        let qb = Quat::from_euler_xyz_deg(out_inv.components[1].rotation_deg);
        let wb_n = qb.rot_vec([0.0, 1.0, 0.0]);
        assert!(
            wb_n[1] > 0.9999,
            "170-deg flipped body must align to +Y, not -Y! got {:?}",
            wb_n
        );

        // 4. MULTIPLE FIXED COMPONENTS CONFLICT DETECTION
        let mut two_fix = AssemblyDocument::empty("TwoFixedConflict");
        let fa = two_fix.add_part_component(
            "FixA",
            "A",
            base_part.clone(),
            [0.0, 0.0, 0.0],
            [0.0; 3],
            true,
            [0.7; 3],
        );
        let fb = two_fix.add_part_component(
            "FixB",
            "B",
            base_part,
            [0.0, 50.0, 0.0],
            [0.0; 3],
            true,
            [0.8; 3],
        );
        two_fix.add_mate(
            "ImpossibleDist",
            fa,
            fb,
            MateKind::Distance {
                axis: MateAxis::Y,
                distance_mm: 20.0,
            },
        );
        let out_two = two_fix.solve_and_build(0.5);
        assert_eq!(out_two.solve_status, AssemblySolveStatus::Inconsistent);
        assert!((out_two.mate_residual_mm - 30.0).abs() < 1e-3);
    }

    #[test]
    fn unfixed_rigidly_mated_chain_reports_6_remaining_dof_not_fully_constrained() {
        let mut part = PartDocument::empty("Block");
        let mut sk = hainbuch_sketch::Sketch2D::new();
        sk.add_rectangle(0.0, 0.0, 20.0, 20.0, false);
        let sid = part.push_feature(
            "Sk",
            crate::FeatureKind::Sketch {
                plane: crate::PlaneRef::new(crate::BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        part.push_feature(
            "Ext",
            crate::FeatureKind::ExtrudeBoss {
                sketch_id: sid,
                depth_mm: 10.0,
                symmetric: false,
                reverse: false,
            },
        );

        // Two unfixed parts rigidly mated together -> 6 global floating DOF, NOT FullyConstrained!
        let mut asm = AssemblyDocument::empty("FloatingChain");
        let a = asm.add_part_component(
            "PartA",
            "A-1",
            part.clone(),
            [0.0, 0.0, 0.0],
            [0.0; 3],
            false,
            [0.7; 3],
        );
        let b = asm.add_part_component(
            "PartB",
            "B-1",
            part,
            [0.0, 15.0, 0.0],
            [0.0; 3],
            false,
            [0.8; 3],
        );
        asm.add_mate(
            "RigidAB",
            a,
            b,
            MateKind::Rigid {
                offset_mm: [0.0, 15.0, 0.0],
            },
        );

        let out = asm.solve_and_build(0.5);
        assert_eq!(out.total_remaining_dof, 6);
        assert_eq!(out.solve_status, AssemblySolveStatus::UnderConstrained);
        assert_eq!(
            out.dof_status.get(&a),
            Some(&ComponentDofStatus::UnderConstrained(6))
        );
        assert_eq!(
            out.dof_status.get(&b),
            Some(&ComponentDofStatus::UnderConstrained(6))
        );
    }

    #[test]
    fn exploded_compound_solid_remains_assembled_and_subassembly_bom_is_recursive() {
        let mut alu_part = PartDocument::empty("AluPlate");
        alu_part.material = MaterialKind::Aluminum6061;
        let mut sk = hainbuch_sketch::Sketch2D::new();
        sk.add_rectangle(0.0, 0.0, 20.0, 20.0, false);
        let sid = alu_part.push_feature(
            "S",
            crate::FeatureKind::Sketch {
                plane: crate::PlaneRef::new(crate::BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        alu_part.push_feature(
            "E",
            crate::FeatureKind::ExtrudeBoss {
                sketch_id: sid,
                depth_mm: 10.0,
                symmetric: false,
                reverse: false,
            },
        );
        let expected_alu_mass = (4000.0 / 1000.0) * MaterialKind::Aluminum6061.density_g_cm3();

        let mut sub = AssemblyDocument::empty("AluSub");
        sub.add_part_component(
            "AluLeaf",
            "ALU-01",
            alu_part.clone(),
            [0.0; 3],
            [0.0; 3],
            true,
            [0.7; 3],
        );

        let mut top = AssemblyDocument::empty("TopAsm");
        top.exploded_factor = 1.5;
        let c1 = top
            .add_subassembly_component("Sub1", "SUB-TOP", sub, [0.0; 3], [0.0; 3], true, [0.7; 3]);
        let c2 = top.add_part_component(
            "AluLeaf",
            "ALU-01",
            alu_part,
            [0.0, 12.0, 0.0],
            [0.0; 3],
            false,
            [0.8; 3],
        );
        top.add_mate(
            "Rigid",
            c1,
            c2,
            MateKind::Rigid {
                offset_mm: [0.0, 12.0, 0.0],
            },
        );

        let out = top.solve_and_build(0.4);
        // Display component is exploded (Y > 40), but compound_solid MUST remain assembled (max Y <= 23)!
        assert!(out.components[1].translation_mm[1] > 40.0);
        let comp_mp = out.compound_solid.as_ref().unwrap().mass_properties();
        assert!(
            comp_mp.bbox_max[1] < 25.0,
            "compound_solid must export assembled (non-exploded) geometry, got max Y = {}",
            comp_mp.bbox_max[1]
        );
        // Recursive BOM merges the identical Aluminum leaf part from subassembly + top level -> qty 2
        assert_eq!(out.bom.len(), 1);
        assert_eq!(out.bom[0].quantity, 2);
        assert!((out.total_mass_grams - 2.0 * expected_alu_mass).abs() < 0.2);
    }

    #[test]
    fn aabb_closest_points_and_branch_and_bound_pruning_are_exact() {
        // 1. Overlapping AABBs -> 0.0 distance
        let (d_ov, _, _) = aabb_closest_points(
            [0.0, 0.0, 0.0],
            [10.0, 10.0, 10.0],
            [5.0, 5.0, 5.0],
            [15.0, 15.0, 15.0],
        );
        assert_eq!(d_ov, 0.0);

        // 2. Touching AABBs along X -> 0.0 distance
        let (d_touch, pa, pb) = aabb_closest_points(
            [0.0, 0.0, 0.0],
            [10.0, 10.0, 10.0],
            [10.0, 0.0, 0.0],
            [20.0, 10.0, 10.0],
        );
        assert_eq!(d_touch, 0.0);
        assert!((pa[0] - 10.0).abs() < 1e-12 && (pb[0] - 10.0).abs() < 1e-12);

        // 3. Separated along single axis (+Y by 12.5 mm)
        let (d_y, pa, pb) = aabb_closest_points(
            [-5.0, 0.0, -5.0],
            [5.0, 10.0, 5.0],
            [-2.0, 22.5, -2.0],
            [2.0, 30.0, 2.0],
        );
        assert!((d_y - 12.5).abs() < 1e-12);
        assert!((pa[1] - 10.0).abs() < 1e-12 && (pb[1] - 22.5).abs() < 1e-12);

        // 4. Separated in 3D by (3, 4, 12) -> exact Euclidean distance 13.0 mm
        let (d_3d, pa, pb) = aabb_closest_points(
            [0.0, 0.0, 0.0],
            [10.0, 10.0, 10.0],
            [13.0, 14.0, 22.0],
            [20.0, 20.0, 30.0],
        );
        assert!((d_3d - 13.0).abs() < 1e-12);
        assert_eq!(pa, [10.0, 10.0, 10.0]);
        assert_eq!(pb, [13.0, 14.0, 22.0]);

        // 5. Branch-and-bound pruning predicate exactness
        assert!(!should_prune_exact_distance(0.0, Some(0.0)));
        assert!(!should_prune_exact_distance(1e-7, Some(0.0)));
        assert!(!should_prune_exact_distance(25.0, Some(1.0))); // <= 50 mm always exact
        assert!(!should_prune_exact_distance(50.0, Some(1.0))); // boundary <= 50 mm always exact
        assert!(!should_prune_exact_distance(120.0, None)); // no clearance known yet -> must evaluate
        assert!(!should_prune_exact_distance(80.0, Some(100.0))); // could improve best_min_clearance -> must evaluate
        assert!(should_prune_exact_distance(80.0, Some(5.0))); // > 50 mm and >= best -> safely pruned!
        assert!(should_prune_exact_distance(80.0, Some(80.0))); // > 50 mm and >= best -> safely pruned!
    }

    #[test]
    fn brep_solid_cache_reuses_embedded_and_step_solids_with_identical_results() {
        let mut block = PartDocument::empty("CacheTestBlock");
        block.material = MaterialKind::Aluminum6061;
        let mut sk = hainbuch_sketch::Sketch2D::new();
        sk.add_rectangle(0.0, 0.0, 30.0, 20.0, false);
        let sid = block.push_feature(
            "Rect",
            crate::FeatureKind::Sketch {
                plane: crate::PlaneRef::new(crate::BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        block.push_feature(
            "Boss",
            crate::FeatureKind::ExtrudeBoss {
                sketch_id: sid,
                depth_mm: 15.0,
                symmetric: false,
                reverse: false,
            },
        );

        let mut asm = AssemblyDocument::empty("CacheConsistencyAsm");
        asm.add_part_component(
            "B1",
            "BLK-1",
            block.clone(),
            [0.0, 0.0, 0.0],
            [0.0; 3],
            true,
            [0.7; 3],
        );
        // Identical part placed 5 mm above -> 2nd instance hits cache on the very same build!
        asm.add_part_component(
            "B2",
            "BLK-2",
            block.clone(),
            [0.0, 20.0, 0.0],
            [0.0; 3],
            true,
            [0.8; 3],
        );
        // Distant 3rd instance 200 mm away -> exercises branch-and-bound pruning (> 50 mm & > 5 mm)
        asm.add_part_component(
            "B3",
            "BLK-3",
            block,
            [0.0, 220.0, 0.0],
            [0.0; 3],
            true,
            [0.9; 3],
        );

        let (_, hits_before, _) = assembly_solid_cache_stats();
        let out1 = asm.solve_and_build(0.35);
        let (_, hits_after_1, _) = assembly_solid_cache_stats();
        let out2 = asm.solve_and_build(0.35);
        let (entries_after_2, hits_after_2, _) = assembly_solid_cache_stats();

        assert!(entries_after_2 >= 1);
        assert!(
            hits_after_1 >= hits_before + 2,
            "expected at least 2 cache hits for duplicate components on first run ({hits_before} -> {hits_after_1})"
        );
        assert!(
            hits_after_2 >= hits_after_1 + 3,
            "expected all 3 components to hit cache on warm run ({hits_after_1} -> {hits_after_2})"
        );

        // Cold vs warm outputs must match exactly
        assert!((out1.total_mass_grams - out2.total_mass_grams).abs() < 1e-6);
        assert_eq!(out1.collisions.len(), 3);
        assert_eq!(out2.collisions.len(), 3);
        assert!(out1.collisions.iter().all(|c| !c.report.interferes));
        assert!(out2.collisions.iter().all(|c| !c.report.interferes));
        // Exact min clearance is 5.0 mm between B1 (Y=0..15) and B2 (Y=20..35)
        assert!((out1.min_clearance_mm.unwrap() - 5.0).abs() < 1e-3);
        assert!((out2.min_clearance_mm.unwrap() - 5.0).abs() < 1e-3);
        assert_eq!(
            out1.components[0].mesh.indices.len(),
            out2.components[0].mesh.indices.len()
        );
    }

    #[test]
    fn branch_and_bound_preserves_exact_collision_and_clearance_with_mixed_distances() {
        let mut cube = PartDocument::empty("UnitCube20");
        cube.material = MaterialKind::AlloySteel42CrMo4;
        let mut sk = hainbuch_sketch::Sketch2D::new();
        sk.add_rectangle(0.0, 0.0, 20.0, 20.0, false);
        let sid = cube.push_feature(
            "Sk",
            crate::FeatureKind::Sketch {
                plane: crate::PlaneRef::new(crate::BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        cube.push_feature(
            "Ext",
            crate::FeatureKind::ExtrudeBoss {
                sketch_id: sid,
                depth_mm: 20.0,
                symmetric: false,
                reverse: false,
            },
        );

        let mut asm = AssemblyDocument::empty("MixedDistanceAsm");
        // C1: Y in [0, 20], C2: Y in [15, 35] -> 5 mm volumetric overlap (20*20*5 = 2000 mm3)
        asm.add_part_component(
            "C1",
            "C-1",
            cube.clone(),
            [0.0, 0.0, 0.0],
            [0.0; 3],
            true,
            [0.7; 3],
        );
        asm.add_part_component(
            "C2",
            "C-2",
            cube.clone(),
            [0.0, 15.0, 0.0],
            [0.0; 3],
            true,
            [0.8; 3],
        );
        // C3: Y in [45, 65] -> 10 mm gap above C2 (within 50 mm exact radius)
        asm.add_part_component(
            "C3",
            "C-3",
            cube.clone(),
            [0.0, 45.0, 0.0],
            [0.0; 3],
            true,
            [0.9; 3],
        );
        // C4: Y in [300, 320] -> 235 mm above C3 (pruned via branch-and-bound)
        asm.add_part_component(
            "C4",
            "C-4",
            cube,
            [0.0, 300.0, 0.0],
            [0.0; 3],
            true,
            [0.6; 3],
        );

        let out = asm.solve_and_build(0.4);
        let hits: Vec<_> = out
            .collisions
            .iter()
            .filter(|c| c.report.interferes)
            .collect();
        assert_eq!(hits.len(), 1, "expected exactly 1 interfering pair (C1-C2)");
        assert!((hits[0].report.interference_volume_mm3 - 2000.0).abs() < 25.0);
        // Closest non-interfering pair is C2-C3 with exact 10.0 mm clearance
        assert!((out.min_clearance_mm.unwrap() - 10.0).abs() < 1e-3);
        assert!(out.components[0].interferes);
        assert!(out.components[1].interferes);
        assert!(!out.components[2].interferes);
        assert!(!out.components[3].interferes);
    }

    #[test]
    fn wave1_assembly_gimbal_lock_wrap_rad_suppressed_mates_and_step_cache_key() {
        // 1. Quat::to_euler_xyz_deg exact round-trip at gimbal lock ry = ±90 deg
        let test_vec = [1.3, -2.7, 4.1];
        for &(rx, ry, rz) in &[
            (37.0, 90.0, 25.0),
            (-112.0, 90.0, -45.0),
            (63.5, -90.0, 18.0),
            (-140.0, -90.0, 77.0),
            (0.0, 90.0, 90.0),
            (90.0, -90.0, 0.0),
        ] {
            let q_orig = Quat::from_euler_xyz_deg([rx, ry, rz]);
            let euler_rt = q_orig.to_euler_xyz_deg();
            assert!(euler_rt.iter().all(|v| v.is_finite()));
            let q_rt = Quat::from_euler_xyz_deg(euler_rt);
            let v1 = q_orig.rot_vec(test_vec);
            let v2 = q_rt.rot_vec(test_vec);
            let err = ((v1[0] - v2[0]).powi(2) + (v1[1] - v2[1]).powi(2) + (v1[2] - v2[2]).powi(2))
                .sqrt();
            assert!(
                err < 1e-6,
                "gimbal lock round-trip failed for [{rx},{ry},{rz}] -> {:?}, err={err}",
                euler_rt
            );
        }

        // 2. wrap_rad handles non-finite inputs without hanging and wraps large angles accurately
        assert_eq!(wrap_rad(f64::INFINITY), 0.0);
        assert_eq!(wrap_rad(f64::NEG_INFINITY), 0.0);
        assert_eq!(wrap_rad(f64::NAN), 0.0);
        assert!((wrap_rad(3.0 * std::f64::consts::PI) - std::f64::consts::PI).abs() < 1e-12);
        assert!(
            (wrap_rad(-1.5 * std::f64::consts::PI) - std::f64::consts::FRAC_PI_2).abs() < 1e-12
        );

        // 3. Mates referencing suppressed components must be ignored (no ghost fixed anchor!)
        let mut cube = PartDocument::empty("SupCube");
        let mut sk = hainbuch_sketch::Sketch2D::new();
        sk.add_rectangle(0.0, 0.0, 10.0, 10.0, false);
        let sid = cube.push_feature(
            "Sk",
            crate::FeatureKind::Sketch {
                plane: crate::PlaneRef::new(crate::BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        cube.push_feature(
            "Ext",
            crate::FeatureKind::ExtrudeBoss {
                sketch_id: sid,
                depth_mm: 10.0,
                symmetric: false,
                reverse: false,
            },
        );
        let mut asm = AssemblyDocument::empty("SuppressedMateTest");
        let id_ghost = asm.add_part_component(
            "Ghost",
            "G-1",
            cube.clone(),
            [100.0, 0.0, 0.0],
            [0.0; 3],
            true,
            [0.5; 3],
        );
        asm.components[0].suppressed = true;
        let id_live = asm.add_part_component(
            "Live",
            "L-1",
            cube,
            [0.0, 0.0, 0.0],
            [0.0; 3],
            false,
            [0.8; 3],
        );
        asm.add_mate(
            "GhostRigid",
            id_ghost,
            id_live,
            MateKind::Rigid {
                offset_mm: [0.0; 3],
            },
        );
        let out = asm.solve_and_build(0.4);
        assert!(
            out.mate_diagnostics.is_empty(),
            "mate to suppressed component must be inactive"
        );
        assert!(
            out.components[0].translation_mm[0].abs() < 1e-6,
            "live component must not snap to suppressed ghost anchor: {:?}",
            out.components[0].translation_mm
        );

        // 4. EmbeddedPart cache key changes when external ImportedStep file changes on disk
        let tmp_step =
            std::env::temp_dir().join(format!("hainbuch_cache_inval_{}.step", std::process::id()));
        let s1 = hainbuch_kernel::BrepSolid::make_box([10.0, 10.0, 10.0], [0.0; 3]).unwrap();
        s1.export_step(&tmp_step).unwrap();
        let mut p_doc = PartDocument::empty("StepWrap");
        p_doc.push_feature(
            "Import",
            crate::FeatureKind::ImportedStep {
                path: tmp_step.clone(),
            },
        );
        let k1 = embedded_part_cache_key(&p_doc).unwrap();
        let s2 = hainbuch_kernel::BrepSolid::make_box([25.0, 15.0, 12.0], [0.0; 3]).unwrap();
        s2.export_step(&tmp_step).unwrap();
        let k2 = embedded_part_cache_key(&p_doc).unwrap();
        let _ = std::fs::remove_file(&tmp_step);
        assert_ne!(
            k1, k2,
            "EmbeddedPart cache key must invalidate when external STEP file changes"
        );

        // 5. StepFile component respects optional `material` override for BOM/mass
        let tmp_step2 =
            std::env::temp_dir().join(format!("hainbuch_step_mat_{}.step", std::process::id()));
        let b10 = hainbuch_kernel::BrepSolid::make_box([10.0, 10.0, 10.0], [0.0; 3]).unwrap();
        b10.export_step(&tmp_step2).unwrap();
        let mut mat_asm = AssemblyDocument::empty("StepMatAsm");
        mat_asm.add_step_component(
            "CfrpBlock",
            "CF-1",
            tmp_step2.clone(),
            [0.0; 3],
            [0.0; 3],
            true,
            [0.2; 3],
        );
        mat_asm.components[0].material = Some(MaterialKind::CarbonFiberCFRP);
        let mat_out = mat_asm.solve_and_build(0.4);
        let _ = std::fs::remove_file(&tmp_step2);
        // 1 cm3 * 1.58 g/cm3 = 1.58 g (NOT 7.85 g steel!)
        assert!(
            (mat_out.total_mass_grams - 1.58).abs() < 0.05,
            "StepFile component must use custom CFRP density (1.58 g), got {:.3} g",
            mat_out.total_mass_grams
        );
    }

    #[test]
    fn assembly_export_step_produces_flat_named_colored_ap214_step() {
        let mut p1 = PartDocument::empty("Housing");
        let mut sk1 = hainbuch_sketch::Sketch2D::new();
        sk1.add_rectangle(0.0, 0.0, 30.0, 20.0, false);
        let sk1_id = p1.push_feature(
            "Sk1",
            crate::FeatureKind::Sketch {
                plane: crate::PlaneRef::new(crate::BasePlane::Front, 0.0),
                plane_feature_id: None,
                sketch: sk1,
            },
        );
        p1.push_feature(
            "Box1",
            crate::FeatureKind::ExtrudeBoss {
                sketch_id: sk1_id,
                depth_mm: 15.0,
                symmetric: false,
                reverse: false,
            },
        );
        let mut p2 = PartDocument::empty("Pin");
        let mut sk2 = hainbuch_sketch::Sketch2D::new();
        sk2.add_circle(0.0, 0.0, 6.0, false);
        let sk2_id = p2.push_feature(
            "Sk2",
            crate::FeatureKind::Sketch {
                plane: crate::PlaneRef::new(crate::BasePlane::Front, 0.0),
                plane_feature_id: None,
                sketch: sk2,
            },
        );
        p2.push_feature(
            "Cyl2",
            crate::FeatureKind::ExtrudeBoss {
                sketch_id: sk2_id,
                depth_mm: 25.0,
                symmetric: false,
                reverse: false,
            },
        );

        let mut asm = AssemblyDocument::empty("MiniGearbox");
        asm.add_part_component(
            "GearA",
            "GA-01",
            p1,
            [0.0, 0.0, 0.0],
            [0.0; 3],
            true,
            [0.82, 0.22, 0.18],
        );
        asm.add_part_component(
            "ShaftB",
            "SB-02",
            p2,
            [50.0, 0.0, 0.0],
            [0.0; 3],
            true,
            [0.22, 0.50, 0.85],
        );

        let out = asm.solve_and_build(0.35);
        assert_eq!(out.component_parts.len(), 2);

        let tmp =
            std::env::temp_dir().join(format!("core_flat_asm_export_{}.step", std::process::id()));
        out.export_assembly_step(&tmp, &asm.name)
            .expect("export_assembly_step");
        let text = std::fs::read_to_string(&tmp).expect("read step");

        assert!(text.contains("PRODUCT('MiniGearbox'"));
        assert!(text.contains("PRODUCT('GearA'"));
        assert!(text.contains("PRODUCT('ShaftB'"));
        assert!(text.contains("COLOUR_RGB"));
        assert!(text.contains("MILLI") && text.contains("METRE"));
        assert!(!text.contains("OPEN_SHELL"));
        assert!(!text.contains("1.1.1"));

        let reimported = BrepSolid::import_step(&tmp).expect("reimport step");
        let _ = std::fs::remove_file(&tmp);
        let expected_vol: f64 = out.components.iter().map(|c| c.volume_mm3).sum();
        assert!(
            (reimported.mass_properties().volume_mm3 - expected_vol).abs() < 1.0,
            "volume mismatch after round-trip"
        );
    }

    #[test]
    fn mate_diagnostics_report_severity_cause_and_suggestion_for_conflicts_and_redundancies() {
        let mut block = PartDocument::empty("DiagBlock");
        let mut sk = hainbuch_sketch::Sketch2D::new();
        sk.add_rectangle(0.0, 0.0, 20.0, 20.0, false);
        let sid = block.push_feature(
            "Sk",
            crate::FeatureKind::Sketch {
                plane: crate::PlaneRef::new(crate::BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        block.push_feature(
            "Ext",
            crate::FeatureKind::ExtrudeBoss {
                sketch_id: sid,
                depth_mm: 10.0,
                symmetric: false,
                reverse: false,
            },
        );

        // 1) Two fixed components with impossible distance mate -> error diagnostic mentioning fixed parts
        let mut asm_fix = AssemblyDocument::empty("FixedConflictDiag");
        let a = asm_fix.add_part_component(
            "PlatteA",
            "P-A",
            block.clone(),
            [0.0, 0.0, 0.0],
            [0.0; 3],
            true,
            [0.7; 3],
        );
        let b = asm_fix.add_part_component(
            "PlatteB",
            "P-B",
            block.clone(),
            [0.0, 40.0, 0.0],
            [0.0; 3],
            true,
            [0.8; 3],
        );
        asm_fix.add_mate(
            "Abstand15",
            a,
            b,
            MateKind::Distance {
                axis: MateAxis::Y,
                distance_mm: 15.0,
            },
        );

        let out_fix = asm_fix.solve_and_build(0.4);
        assert_eq!(out_fix.solve_status, AssemblySolveStatus::Inconsistent);
        assert_eq!(out_fix.mate_diagnostics.len(), 1);
        let md = &out_fix.mate_diagnostics[0];
        assert_eq!(md.mate_index, 0);
        assert_eq!(md.severity, "error");
        assert!(md.cause_de.contains("fixiert"), "cause_de={}", md.cause_de);
        assert!(!md.suggestion_de.is_empty());

        // 2) Duplicate coincident mate -> warning diagnostic for mate_index 1
        let mut asm_red = AssemblyDocument::empty("RedundantDiag");
        let ra = asm_red.add_part_component(
            "Base",
            "B-1",
            block.clone(),
            [0.0; 3],
            [0.0; 3],
            true,
            [0.7; 3],
        );
        let rb = asm_red.add_part_component(
            "Top",
            "T-1",
            block,
            [0.0, 25.0, 0.0],
            [0.0; 3],
            false,
            [0.8; 3],
        );
        asm_red.add_mate(
            "Auflage1",
            ra,
            rb,
            MateKind::Coincident {
                axis: MateAxis::Y,
                offset_mm: 10.0,
            },
        );
        asm_red.add_mate(
            "Auflage2Dup",
            ra,
            rb,
            MateKind::Coincident {
                axis: MateAxis::Y,
                offset_mm: 10.0,
            },
        );

        let out_red = asm_red.solve_and_build(0.4);
        assert_eq!(out_red.solve_status, AssemblySolveStatus::OverConstrained);
        assert_eq!(out_red.mate_diagnostics[0].severity, "ok");
        assert_eq!(out_red.mate_diagnostics[1].mate_index, 1);
        assert_eq!(out_red.mate_diagnostics[1].severity, "warning");
        assert!(out_red.mate_diagnostics[1].cause_de.contains("redundant"));
        assert!(!out_red.mate_diagnostics[1].suggestion_de.is_empty());
    }

    #[test]
    fn assembly_cut_hole_feature_cuts_aligned_bore_through_stacked_plates() {
        let mut plate = PartDocument::empty("Plate40x40x15");
        plate.material = MaterialKind::Aluminum6061;
        let mut sk = hainbuch_sketch::Sketch2D::new();
        sk.add_rectangle(0.0, 0.0, 40.0, 40.0, false);
        let sid = plate.push_feature(
            "Rect",
            crate::FeatureKind::Sketch {
                plane: crate::PlaneRef::new(crate::BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        plate.push_feature(
            "Boss",
            crate::FeatureKind::ExtrudeBoss {
                sketch_id: sid,
                depth_mm: 15.0,
                symmetric: false,
                reverse: false,
            },
        );
        // Each plate uncut volume = 40 * 40 * 15 = 24_000 mm^3

        let mut asm = AssemblyDocument::empty("DrilledStack");
        asm.add_part_component(
            "LowerPlate",
            "LP-1",
            plate.clone(),
            [0.0, 0.0, 0.0],
            [0.0; 3],
            true,
            [0.7; 3],
        );
        asm.add_part_component(
            "UpperPlate",
            "UP-2",
            plate.clone(),
            [0.0, 16.0, 0.0],
            [0.0; 3],
            true,
            [0.8; 3],
        );
        asm.add_part_component(
            "UntargetedPlate",
            "NT-3",
            plate,
            [0.0, 32.0, 0.0],
            [0.0; 3],
            true,
            [0.9; 3],
        );

        // Drill Ø10 mm through LowerPlate + UpperPlate along +Y (depth 40 mm), excluding UntargetedPlate
        asm.assembly_features.push(AssemblyFeature::CutHole {
            name: "Passstiftbohrung Ø10".into(),
            origin: [0.0, 0.0, 0.0],
            axis_dir: [0.0, 1.0, 0.0],
            diameter_mm: 10.0,
            depth_mm: 40.0,
            target_components: vec!["LowerPlate".into(), "UpperPlate".into()],
        });

        let out = asm.solve_and_build(0.35);
        let hole_vol_per_plate = std::f64::consts::PI * 5.0 * 5.0 * 15.0; // ~1178.10 mm^3
        let expected_cut_vol = 24_000.0 - hole_vol_per_plate;

        assert!(
            (out.components[0].volume_mm3 - expected_cut_vol).abs() < 2.0,
            "LowerPlate volume should reflect Ø10 hole: got {:.2}, expected {:.2}",
            out.components[0].volume_mm3,
            expected_cut_vol
        );
        assert!(
            (out.components[1].volume_mm3 - expected_cut_vol).abs() < 2.0,
            "UpperPlate volume should reflect Ø10 hole: got {:.2}, expected {:.2}",
            out.components[1].volume_mm3,
            expected_cut_vol
        );
        assert!(
            (out.components[2].volume_mm3 - 24_000.0).abs() < 1.0,
            "UntargetedPlate must remain uncut: got {:.2}",
            out.components[2].volume_mm3
        );
    }

    #[test]
    fn motion_study_sweeps_component_and_detects_collision_transition() {
        let mut cube = PartDocument::empty("MotionCube20");
        let mut sk = hainbuch_sketch::Sketch2D::new();
        sk.add_rectangle(0.0, 0.0, 20.0, 20.0, false);
        let sid = cube.push_feature(
            "Rect",
            crate::FeatureKind::Sketch {
                plane: crate::PlaneRef::new(crate::BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        cube.push_feature(
            "Boss",
            crate::FeatureKind::ExtrudeBoss {
                sketch_id: sid,
                depth_mm: 20.0,
                symmetric: false,
                reverse: false,
            },
        );

        let mut asm = AssemblyDocument::empty("LinearMotionStudy");
        // Base spans Y=[0..20], Slider starts at Y=[30..50] -> initial clearance = 10 mm
        asm.add_part_component(
            "Base",
            "B-1",
            cube.clone(),
            [0.0, 0.0, 0.0],
            [0.0; 3],
            true,
            [0.7; 3],
        );
        asm.add_part_component(
            "Slider",
            "S-2",
            cube,
            [0.0, 30.0, 0.0],
            [0.0; 3],
            true,
            [0.8; 3],
        );

        // Sweep Slider downward along -Y from 0 mm to 16 mm in 5 steps: [0, 4, 8, 12, 16]
        // Clearances: 10 mm, 6 mm, 2 mm, COLLISION (2 mm overlap), COLLISION (6 mm overlap)
        let rep = run_motion_study(
            &asm,
            "Slider",
            [0.0, 30.0, 0.0],
            [0.0, -1.0, 0.0],
            MotionKind::TranslateMm,
            0.0,
            16.0,
            5,
        );
        assert_eq!(rep.frames.len(), 5);
        assert!(
            rep.any_collision,
            "expected collision at end of downward sweep"
        );
        assert!(!rep.frames[0].has_collision);
        assert!((rep.frames[0].min_clearance_mm.unwrap() - 10.0).abs() < 1e-2);
        assert!(!rep.frames[1].has_collision);
        assert!((rep.frames[1].min_clearance_mm.unwrap() - 6.0).abs() < 1e-2);
        assert!(!rep.frames[2].has_collision);
        assert!((rep.frames[2].min_clearance_mm.unwrap() - 2.0).abs() < 1e-2);
        assert!(rep.frames[3].has_collision);
        assert!(rep.frames[4].has_collision);
        assert!((rep.first_collision_value.unwrap() - 12.0).abs() < 1e-6);

        // Also test collision-free rotation sweep around Y axis
        let rot_rep = run_motion_study(
            &asm,
            "Slider",
            [0.0, 30.0, 0.0],
            [0.0, 1.0, 0.0],
            MotionKind::RotateDeg,
            0.0,
            90.0,
            4,
        );
        assert_eq!(rot_rep.frames.len(), 4);
        assert!(
            !rot_rep.any_collision,
            "pure Y spin 10 mm above base must stay collision-free"
        );
        assert!((rot_rep.overall_min_clearance_mm.unwrap() - 10.0).abs() < 1e-2);
    }

    #[test]
    fn wave4_tilted_axis_gear_ratio_swing_twist_and_atomic_validation() {
        // 1a. Pure 3D swing (axis in XZ plane, perpendicular to Y) has zero Y-twist:
        // shaft_spin_angle(q_pure_swing * q_spin(deg, Y), Y) == deg to machine precision!
        let q_pure_swing = Quat::from_rotvec([0.8, 0.0, 0.5]);
        for deg in [-135.0_f64, -40.0, 0.0, 27.5, 95.0, 170.0] {
            let rad = deg.to_radians();
            let q_spin = Quat::from_rotvec([0.0, rad, 0.0]);
            let q_total = q_pure_swing.mul(q_spin).normalized();
            let measured = shaft_spin_angle(q_total, [0.0, 1.0, 0.0]).to_degrees();
            let diff = wrap_rad((measured - deg).to_radians()).to_degrees().abs();
            assert!(
                diff < 1e-6,
                "Pure-swing Swing-Twist failed at spin={deg}: measured={measured}, diff={diff}"
            );
        }
        // 1b. Arbitrary Euler tilt (R_z(35)*R_x(60)) has intrinsic baseline twist theta_0;
        // right-multiplying q_spin(deg, Y) shifts shaft_spin_angle by exact `deg`!
        let q_euler_tilt = Quat::from_euler_xyz_deg([60.0, 0.0, 35.0]);
        let base_spin = shaft_spin_angle(q_euler_tilt, [0.0, 1.0, 0.0]);
        for deg in [-135.0_f64, -40.0, 0.0, 27.5, 95.0, 170.0] {
            let rad = deg.to_radians();
            let q_total = q_euler_tilt
                .mul(Quat::from_rotvec([0.0, rad, 0.0]))
                .normalized();
            let delta =
                wrap_rad(shaft_spin_angle(q_total, [0.0, 1.0, 0.0]) - base_spin).to_degrees();
            let diff = wrap_rad((delta - deg).to_radians()).to_degrees().abs();
            assert!(
                diff < 1e-6,
                "Euler-tilt Swing-Twist delta failed at spin={deg}: delta={delta}, diff={diff}"
            );
        }

        // 2. Tilted-axis GearRatio in solve_and_build: GearA tilted 55 deg about X and spun +25 deg
        // around its tilted Y shaft; GearB (ratio 2.0) must solve to exact -50 deg shaft spin!
        let mut gear_part = PartDocument::empty("GearBar");
        let mut sk_arm = hainbuch_sketch::Sketch2D::new();
        sk_arm.add_rectangle(15.0, 0.0, 30.0, 10.0, false);
        let sk_arm_id = gear_part.push_feature(
            "SkArm",
            crate::FeatureKind::Sketch {
                plane: crate::PlaneRef::new(crate::BasePlane::Top, -5.0),
                plane_feature_id: None,
                sketch: sk_arm,
            },
        );
        gear_part.push_feature(
            "Arm",
            crate::FeatureKind::ExtrudeBoss {
                sketch_id: sk_arm_id,
                depth_mm: 10.0,
                symmetric: false,
                reverse: false,
            },
        );

        let q_tilt_a = Quat::from_euler_xyz_deg([55.0, 0.0, 0.0]);
        let q_a = q_tilt_a
            .mul(Quat::from_rotvec([0.0, 25.0_f64.to_radians(), 0.0]))
            .normalized();
        let euler_a = q_a.to_euler_xyz_deg();
        let euler_b_init = q_tilt_a.to_euler_xyz_deg();

        let mut asm = AssemblyDocument::empty("TiltedGearTrain");
        let ga = asm.add_part_component(
            "GearA",
            "G-A",
            gear_part.clone(),
            [0.0, 0.0, 0.0],
            euler_a,
            true,
            [0.7, 0.7, 0.8],
        );
        let gb = asm.add_part_component(
            "GearB",
            "G-B",
            gear_part.clone(),
            [60.0, 0.0, 0.0],
            euler_b_init,
            false,
            [0.8, 0.4, 0.2],
        );
        // Pin GearB onto parallel tilted shaft at X=60 via Revolute + GearRatio(2.0)
        asm.add_geometric_mate(
            "RevB",
            ga,
            gb,
            MateKind::Revolute {
                axis: MateAxis::Y,
                axial_offset_mm: 0.0,
            },
            Some(MateAnchor::new([60.0, 0.0, 0.0], [0.0, 1.0, 0.0])),
            Some(MateAnchor::new([0.0, 0.0, 0.0], [0.0, 1.0, 0.0])),
        );
        asm.add_mate(
            "GearAB",
            ga,
            gb,
            MateKind::GearRatio {
                axis: MateAxis::Y,
                ratio: 2.0,
            },
        );
        let out = asm.solve_and_build(0.5);
        assert!(
            out.mate_residual_mm < 1e-3,
            "tilted GearRatio must converge, residual={}",
            out.mate_residual_mm
        );
        let q_a_sol = Quat::from_euler_xyz_deg(out.components[0].rotation_deg);
        let q_b_sol = Quat::from_euler_xyz_deg(out.components[1].rotation_deg);
        let spin_a = shaft_spin_angle(q_a_sol, [0.0, 1.0, 0.0]).to_degrees();
        let spin_b = shaft_spin_angle(q_b_sol, [0.0, 1.0, 0.0]).to_degrees();
        assert!(
            (spin_a - 25.0).abs() < 1e-2,
            "GearA shaft spin expected 25 deg, got {spin_a}"
        );
        assert!(
            (spin_b - (-50.0)).abs() < 0.1,
            "GearB coupled shaft spin expected -50 deg under 55-deg tilt, got {spin_b}"
        );

        // 3. Coupled tilted GearRatio in run_motion_study: rotating GearA by +45 deg around its
        // tilted world shaft axis drives GearB by -90 deg, sweeping GearB's arm into a stationary pin!
        let mut pin = PartDocument::empty("ObstaclePin");
        let mut sk_pin = hainbuch_sketch::Sketch2D::new();
        sk_pin.add_rectangle(0.0, 0.0, 12.0, 12.0, false);
        let sk_pin_id = pin.push_feature(
            "SkPin",
            crate::FeatureKind::Sketch {
                plane: crate::PlaneRef::new(crate::BasePlane::Top, -6.0),
                plane_feature_id: None,
                sketch: sk_pin,
            },
        );
        pin.push_feature(
            "Pin",
            crate::FeatureKind::ExtrudeBoss {
                sketch_id: sk_pin_id,
                depth_mm: 12.0,
                symmetric: false,
                reverse: false,
            },
        );
        let world_shaft = q_tilt_a.rot_vec([0.0, 1.0, 0.0]);
        // At baseline GearB has spin -50 deg; after GearA rotates +45 deg, GearB rotates -90 deg
        // to total spin -140 deg. Place obstacle along GearB's arm at spin -140 deg!
        let q_b_target = q_tilt_a
            .mul(Quat::from_rotvec([0.0, (-140.0_f64).to_radians(), 0.0]))
            .normalized();
        let arm_tip_at_target = v3_add(
            out.components[1].translation_mm,
            q_b_target.rot_vec([20.0, 0.0, 0.0]),
        );
        asm.add_part_component(
            "Obstacle",
            "OBS-1",
            pin,
            arm_tip_at_target,
            [0.0; 3],
            true,
            [0.9, 0.1, 0.1],
        );
        let mot = run_motion_study(
            &asm,
            "GearA",
            [0.0, 0.0, 0.0],
            world_shaft,
            MotionKind::RotateDeg,
            0.0,
            45.0,
            5,
        );
        assert!(
            !mot.frames[0].has_collision,
            "baseline frame must be collision-free"
        );
        assert!(
            mot.any_collision,
            "coupled GearB must rotate into Obstacle during tilted GearA motion study"
        );
        assert!(
            mot.frames
                .last()
                .unwrap()
                .colliding_pairs
                .iter()
                .any(
                    |(a, b)| (a == "GearB" && b == "Obstacle") || (a == "Obstacle" && b == "GearB")
                ),
            "expected GearB <-> Obstacle collision, got {:?}",
            mot.frames.last().unwrap().colliding_pairs
        );

        // 4. Atomic save_to_file & strict load validation
        let tmp_dir =
            std::env::temp_dir().join(format!("hainbuch_asm_atomic_{}", std::process::id()));
        let _ = std::fs::create_dir_all(&tmp_dir);
        let save_path = tmp_dir.join("tilted_gear.hcasm");
        asm.save_to_file(&save_path).expect("atomic save assembly");
        let reloaded = AssemblyDocument::load_from_file(&save_path).expect("reload assembly");
        assert_eq!(reloaded.components.len(), asm.components.len());
        // No stale temp files left behind
        let stale_tmps = std::fs::read_dir(&tmp_dir)
            .unwrap()
            .filter_map(|e| e.ok())
            .filter(|e| e.file_name().to_string_lossy().ends_with(".tmp"))
            .count();
        assert_eq!(stale_tmps, 0, "atomic save must not leave .tmp files");
        let _ = std::fs::remove_dir_all(&tmp_dir);

        // Duplicate component ID rejected on load
        let mut bad_dup = asm.clone();
        bad_dup.components[1].id = bad_dup.components[0].id;
        let bad_dup_json = serde_json::to_string(&bad_dup).unwrap();
        assert!(
            AssemblyDocument::from_json_str(&bad_dup_json).is_err(),
            "duplicate component ID must be rejected on load"
        );

        // Dangling mate reference rejected on load
        let mut bad_mate = asm.clone();
        bad_mate.mates[0].comp_b = 9999;
        let bad_mate_json = serde_json::to_string(&bad_mate).unwrap();
        assert!(
            AssemblyDocument::from_json_str(&bad_mate_json).is_err(),
            "mate referencing missing component ID must be rejected on load"
        );

        // Non-finite translation rejected on validate
        let mut bad_nan = asm.clone();
        bad_nan.components[0].translation_mm[0] = f64::NAN;
        assert!(
            bad_nan.validate().is_err(),
            "non-finite translation must be rejected"
        );
    }

    #[test]
    fn v481_motion_study_respects_non_gear_kinematic_mates() {
        let mut cube = PartDocument::empty("Block20");
        let mut sk = hainbuch_sketch::Sketch2D::new();
        sk.add_rectangle(0.0, 0.0, 20.0, 20.0, false);
        let sk_id = cube.push_feature(
            "Sk",
            crate::FeatureKind::Sketch {
                plane: crate::PlaneRef::new(crate::BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        cube.push_feature(
            "Box",
            crate::FeatureKind::ExtrudeBoss {
                sketch_id: sk_id,
                depth_mm: 20.0,
                symmetric: false,
                reverse: false,
            },
        );

        // Driver at X=0, rigidly mated Follower at X=+30, stationary Obstacle at X=+60 (10 mm gap from Follower).
        // Translating Driver along +X by +20 mm MUST move Follower by +20 mm into Obstacle!
        let mut asm = AssemblyDocument::empty("KinematicFollowerMotion");
        let drv = asm.add_part_component(
            "Driver",
            "D-1",
            cube.clone(),
            [0.0, 0.0, 0.0],
            [0.0; 3],
            true,
            [0.6; 3],
        );
        let fol = asm.add_part_component(
            "Follower",
            "F-1",
            cube.clone(),
            [30.0, 0.0, 0.0],
            [0.0; 3],
            false,
            [0.4, 0.7, 0.4],
        );
        let _obs = asm.add_part_component(
            "Obstacle",
            "O-1",
            cube,
            [60.0, 0.0, 0.0],
            [0.0; 3],
            true,
            [0.9, 0.2, 0.2],
        );
        asm.add_mate(
            "RigidLink",
            drv,
            fol,
            MateKind::Rigid {
                offset_mm: [30.0, 0.0, 0.0],
            },
        );

        let mot = run_motion_study(
            &asm,
            "Driver",
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            MotionKind::TranslateMm,
            0.0,
            20.0,
            5,
        );
        assert!(
            !mot.frames[0].has_collision,
            "baseline frame must be collision-free"
        );
        assert!(
            mot.any_collision,
            "kinematically mated Follower must move with Driver and collide with Obstacle"
        );
        assert!(
            mot.frames
                .last()
                .unwrap()
                .colliding_pairs
                .iter()
                .any(|(a, b)| (a == "Follower" && b == "Obstacle")
                    || (a == "Obstacle" && b == "Follower")),
            "expected Follower <-> Obstacle collision, got {:?}",
            mot.frames.last().unwrap().colliding_pairs
        );
    }

    fn make_test_box_part(name: &str, w: f64, d: f64, h: f64) -> PartDocument {
        let mut part = PartDocument::empty(name);
        part.material = MaterialKind::AlloySteel42CrMo4;
        let mut sk = hainbuch_sketch::Sketch2D::new();
        sk.add_rectangle(0.0, 0.0, w, d, false);
        let sk_id = part.push_feature(
            "Skizze",
            crate::FeatureKind::Sketch {
                plane: crate::PlaneRef::new(crate::BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        part.push_feature(
            "Körper",
            crate::FeatureKind::ExtrudeBoss {
                sketch_id: sk_id,
                depth_mm: h,
                symmetric: false,
                reverse: false,
            },
        );
        part
    }

    #[test]
    fn v500_circular_linear_and_mirror_patterns_update_mesh_mass_collisions_and_bom() {
        use crate::toolbox::{generate_toolbox_part_document, ToolboxSpec};

        // 1. Circular pattern: 6x DIN 912 M8x30 socket screws on a Ø80 bolt circle (R = 40 mm)
        let bolt_spec = ToolboxSpec::Din912SocketScrew {
            metric_size: 8,
            length_mm: 30.0,
        };
        let bolt_part = generate_toolbox_part_document(&bolt_spec).expect("DIN 912 M8x30 part");
        let single_bolt_vol = bolt_spec.analytical_volume_mm3().expect("bolt volume");
        let single_bolt_mass =
            (single_bolt_vol / 1000.0) * MaterialKind::AlloySteel42CrMo4.density_g_cm3();

        let mut circ_asm = AssemblyDocument::empty("Lochkreis_6x_M8");
        let bolt_id = circ_asm.add_part_component(
            bolt_spec.display_name(),
            bolt_spec.part_number(),
            bolt_part,
            [40.0, 0.0, 0.0],
            [0.0; 3],
            true,
            [0.45, 0.48, 0.52],
        );
        circ_asm.add_circular_pattern(
            "Lochkreis Ø80",
            bolt_id,
            [0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            6,
            360.0,
        );
        circ_asm.validate().expect("circular pattern valid");

        let circ_out = circ_asm.solve_and_build(0.35);
        assert_eq!(
            circ_out.components.len(),
            6,
            "6x circular pattern must produce 6 rendered components"
        );
        assert!(circ_out.compound_solid.is_some());
        for c in &circ_out.components {
            assert!(!c.mesh.positions.is_empty());
            assert!(!c.mesh.indices.is_empty());
        }
        assert!(
            (circ_out.total_mass_grams - 6.0 * single_bolt_mass).abs() < 0.25,
            "total mass expected {:.3} g, got {:.3} g",
            6.0 * single_bolt_mass,
            circ_out.total_mass_grams
        );
        // Symmetric 6-bolt circle around Y axis must place CoG on (X=0, Z=0)
        assert!(circ_out.center_of_gravity_mm[0].abs() < 1e-2);
        assert!(circ_out.center_of_gravity_mm[2].abs() < 1e-2);
        assert!(
            circ_out.collisions.iter().all(|c| !c.report.interferes),
            "6 bolts on Ø80 circle must not collide"
        );
        assert_eq!(
            circ_out.bom.len(),
            1,
            "BOM must roll up all 6 bolts into 1 row"
        );
        assert_eq!(circ_out.bom[0].quantity, 6);
        assert!((circ_out.bom[0].total_mass_grams - circ_out.total_mass_grams).abs() < 0.1);

        // Place an obstacle at the 60-deg bolt position (X=20, Z=-34.641 or +34.641) to confirm
        // patterned instances participate in exact OCCT collision detection!
        let obstacle = make_test_box_part("Hindernis", 12.0, 12.0, 12.0);
        let bolt2_pos = circ_out.components[1].translation_mm;
        circ_asm.add_part_component(
            "Hindernis",
            "OBS-CIRC",
            obstacle,
            [bolt2_pos[0], -5.0, bolt2_pos[2]],
            [0.0; 3],
            true,
            [0.9, 0.2, 0.2],
        );
        let circ_hit_out = circ_asm.solve_and_build(0.35);
        assert!(
            circ_hit_out.collisions.iter().any(|c| c.report.interferes),
            "patterned circular instance must detect collision with obstacle"
        );

        // 2. Linear 2D pattern: 3 × 2 = 6 steel blocks (10×10×10 mm, mass 7.85 g each)
        let block = make_test_box_part("Spannklotz", 10.0, 10.0, 10.0);
        let mut lin_asm = AssemblyDocument::empty("Linearmuster_3x2");
        let blk_id = lin_asm.add_part_component(
            "Spannklotz",
            "HB-BLK-10",
            block.clone(),
            [0.0, 0.0, 0.0],
            [0.0; 3],
            true,
            [0.6, 0.65, 0.7],
        );
        lin_asm.add_linear_pattern(
            "Raster 3x2",
            blk_id,
            [1.0, 0.0, 0.0],
            25.0,
            3,
            [0.0, 0.0, 1.0],
            20.0,
            2,
        );
        lin_asm.validate().expect("linear pattern valid");
        let lin_out = lin_asm.solve_and_build(0.35);
        assert_eq!(lin_out.components.len(), 6);
        assert!((lin_out.total_mass_grams - 6.0 * 7.85).abs() < 0.05);
        assert!((lin_out.center_of_gravity_mm[0] - 25.0).abs() < 1e-2);
        assert!((lin_out.center_of_gravity_mm[2] - 10.0).abs() < 1e-2);
        assert!(lin_out.collisions.iter().all(|c| !c.report.interferes));
        assert_eq!(lin_out.bom.len(), 1);
        assert_eq!(lin_out.bom[0].quantity, 6);

        // Tight linear step (5 mm on 10 mm block) must detect self-collision between instances!
        let mut overlap_asm = AssemblyDocument::empty("LinearOverlap");
        let ov_id = overlap_asm.add_part_component(
            "Spannklotz",
            "HB-BLK-10",
            block.clone(),
            [0.0; 3],
            [0.0; 3],
            true,
            [0.6; 3],
        );
        overlap_asm.add_linear_pattern("Eng", ov_id, [1.0, 0.0, 0.0], 5.0, 2, [0.0; 3], 0.0, 1);
        let ov_out = overlap_asm.solve_and_build(0.35);
        assert!(
            ov_out.collisions.iter().any(|c| c.report.interferes),
            "overlapping linear pattern instances must report volumetric collision"
        );

        // 3. Mirror pattern across YZ plane (X = 0): block at X = +30 mirrors to X = -30
        let mut mir_asm = AssemblyDocument::empty("Spiegelbaugruppe");
        let m_id = mir_asm.add_part_component(
            "Spannklotz",
            "HB-BLK-10",
            block,
            [30.0, 0.0, 0.0],
            [0.0; 3],
            true,
            [0.5, 0.6, 0.7],
        );
        mir_asm.add_mirror_pattern("Spiegel YZ", m_id, [0.0, 0.0, 0.0], [1.0, 0.0, 0.0]);
        mir_asm.validate().expect("mirror pattern valid");
        let mir_out = mir_asm.solve_and_build(0.35);
        assert_eq!(mir_out.components.len(), 2);
        assert!((mir_out.total_mass_grams - 2.0 * 7.85).abs() < 0.05);
        assert!(
            mir_out.center_of_gravity_mm[0].abs() < 1e-2,
            "mirrored pair CoG X must be 0, got {}",
            mir_out.center_of_gravity_mm[0]
        );
        assert!((mir_out.components[1].translation_mm[0] - (-30.0)).abs() < 1e-2);
        assert!(mir_out.collisions.iter().all(|c| !c.report.interferes));
        assert_eq!(mir_out.bom.len(), 1);
        assert_eq!(mir_out.bom[0].quantity, 2);

        // 4. JSON round-trip & pattern validation limits
        let json = serde_json::to_string(&circ_asm).unwrap();
        let reloaded = AssemblyDocument::from_json_str(&json).unwrap();
        assert_eq!(reloaded.patterns.len(), 1);

        let mut bad_count = lin_asm.clone();
        bad_count.patterns[0] = AssemblyPattern::Linear {
            id: 1,
            name: "ZuGross".into(),
            source_component_id: blk_id,
            dir_1: [1.0, 0.0, 0.0],
            step_1_mm: 10.0,
            count_1: 200,
            dir_2: [0.0; 3],
            step_2_mm: 0.0,
            count_2: 1,
        };
        assert!(
            bad_count.validate().is_err(),
            "pattern count > 128 must be rejected"
        );

        let mut bad_src = mir_asm.clone();
        bad_src.patterns[0] = AssemblyPattern::Mirror {
            id: 1,
            name: "FehlendeQuelle".into(),
            source_component_id: 9999,
            plane_origin: [0.0; 3],
            plane_normal: [1.0, 0.0, 0.0],
        };
        assert!(
            bad_src.validate().is_err(),
            "pattern with unknown source_component_id must be rejected"
        );
    }

    #[test]
    fn v500_flexible_subassembly_preserves_internal_dof_compared_to_rigid() {
        let base_part = make_test_box_part("Grundplatte", 80.0, 80.0, 10.0);
        let housing_part = make_test_box_part("Zylindergehaeuse", 30.0, 30.0, 20.0);
        let slider_part = make_test_box_part("Schieber", 14.0, 14.0, 16.0);

        // Build sub-assembly with 1 internal translational DOF (Slider mate along Y)
        let mut sub = AssemblyDocument::empty("Hubmodul");
        let h_id = sub.add_part_component(
            "Zylindergehaeuse",
            "SUB-H01",
            housing_part,
            [0.0, 0.0, 0.0],
            [0.0; 3],
            true,
            [0.55, 0.60, 0.66],
        );
        let s_id = sub.add_part_component(
            "Schieber",
            "SUB-S02",
            slider_part,
            [0.0, 30.0, 0.0],
            [0.0; 3],
            false,
            [0.82, 0.44, 0.18],
        );
        sub.add_mate(
            "Fuehrung_Y",
            h_id,
            s_id,
            MateKind::Slider {
                axis: MateAxis::Y,
                angle_deg: 0.0,
            },
        );
        let sub_direct = sub.solve_and_build(0.35);
        assert_eq!(sub_direct.total_remaining_dof, 1);

        // Case A: Sub-assembly mounted via Rigid mate onto fixed parent base
        let mut parent = AssemblyDocument::empty("Hauptvorrichtung");
        let parent_base = parent.add_part_component(
            "Grundplatte",
            "TOP-001",
            base_part,
            [0.0, -15.0, 0.0],
            [0.0; 3],
            true,
            [0.70, 0.74, 0.78],
        );
        let sub_comp_id = parent.add_subassembly_component(
            "Hubmodul",
            "ASM-HUB",
            sub,
            [25.0, 5.0, 0.0],
            [0.0; 3],
            false,
            [0.6, 0.6, 0.65],
        );
        parent.add_mate(
            "Aufnahme_Hubmodul",
            parent_base,
            sub_comp_id,
            MateKind::Rigid {
                offset_mm: [25.0, 20.0, 0.0],
            },
        );

        // Rigid (flexible = false): internal slider DOF is frozen -> 0 remaining DOF
        let rigid_out = parent.solve_and_build(0.35);
        assert_eq!(rigid_out.total_remaining_dof, 0);
        assert_eq!(
            rigid_out.solve_status,
            AssemblySolveStatus::FullyConstrained
        );
        assert_eq!(
            rigid_out.dof_status.get(&sub_comp_id),
            Some(&ComponentDofStatus::FullyConstrained)
        );
        assert_eq!(rigid_out.components.len(), 2);

        // Flexible (flexible = true): internal slider DOF is preserved in parent solver -> 1 DOF!
        assert!(parent.set_component_flexible(sub_comp_id, true));
        let flex_out = parent.solve_and_build(0.35);
        assert_eq!(
            flex_out.total_remaining_dof, 1,
            "flexible sub-assembly must preserve its 1 internal Slider DOF in parent assembly"
        );
        assert_eq!(flex_out.solve_status, AssemblySolveStatus::UnderConstrained);
        assert_eq!(
            flex_out.dof_status.get(&sub_comp_id),
            Some(&ComponentDofStatus::UnderConstrained(1))
        );
        assert_eq!(
            flex_out.components.len(),
            3,
            "flexible sub-assembly expands its 2 internal parts alongside parent base"
        );
        assert!(flex_out.mate_residual_mm < 1e-3);
        assert!(flex_out.mate_angular_residual_deg < 1e-2);
        // Total mass and BOM quantities must match rigid mode identically
        assert!(
            (flex_out.total_mass_grams - rigid_out.total_mass_grams).abs() < 0.05,
            "flexible vs rigid mass mismatch: {} vs {}",
            flex_out.total_mass_grams,
            rigid_out.total_mass_grams
        );
        assert_eq!(flex_out.bom.len(), rigid_out.bom.len());

        // Case B: Backward-compatible legacy .hcasm JSON without `flexible` or `patterns`
        let mut legacy_val = serde_json::to_value(&parent).unwrap();
        let obj = legacy_val.as_object_mut().unwrap();
        obj.remove("patterns");
        obj.remove("next_pattern_id");
        for comp in obj.get_mut("components").unwrap().as_array_mut().unwrap() {
            comp.as_object_mut().unwrap().remove("flexible");
        }
        let legacy_json = serde_json::to_string(&legacy_val).unwrap();
        let loaded_legacy =
            AssemblyDocument::from_json_str(&legacy_json).expect("legacy hcasm must deserialize");
        assert!(loaded_legacy.patterns.is_empty());
        assert!(loaded_legacy.components.iter().all(|c| !c.flexible));
    }

    #[test]
    fn phase4_lightweight_assembly_deduplicates_identical_instances_via_sha256_cache() {
        let mut asm = AssemblyDocument::empty("BoltedFlange_48x");
        let bolt_doc = crate::toolbox::generate_toolbox_part_document(
            &crate::toolbox::ToolboxSpec::Din912SocketScrew {
                metric_size: 8,
                length_mm: 25.0,
            },
        )
        .expect("DIN 912 M8x25");
        for i in 0..12 {
            let ang = 2.0 * std::f64::consts::PI * (i as f64) / 12.0;
            asm.add_part_component(
                format!("Schraube_{}", i + 1),
                "DIN912-M8x25",
                bolt_doc.clone(),
                [40.0 * ang.cos(), 0.0, 40.0 * ang.sin()],
                [0.0, 0.0, 0.0],
                false,
                [0.65, 0.68, 0.72],
            );
        }
        let lw = asm.build_lightweight(0.4);
        assert_eq!(lw.instances.len(), 12);
        assert_eq!(
            lw.unique_mesh_keys, 1,
            "12 identical DIN 912 bolts must share 1 unique content-addressed mesh for GPU instancing"
        );
        assert!(lw.total_mass_grams > 0.0);
    }

    #[test]
    fn top_down_in_context_links_propagate_across_chain_and_detect_cycles() {
        use crate::{BasePlane, FeatureKind, GlobalParameter, ParameterBinding, PlaneRef};
        use hainbuch_sketch::Sketch2D;

        let make_block = |name: &str, depth_param: &str, default_depth: f64| -> PartDocument {
            let mut p = PartDocument::empty(name);
            p.parameters.push(GlobalParameter::new(
                depth_param,
                format!("{default_depth}"),
            ));
            let mut sk = Sketch2D::new();
            sk.add_rectangle(0.0, 0.0, 40.0, 40.0, false);
            let sid = p.push_feature(
                "BaseSketch",
                FeatureKind::Sketch {
                    plane: PlaneRef::new(BasePlane::Top, 0.0),
                    plane_feature_id: None,
                    sketch: sk,
                },
            );
            let eid = p.push_feature(
                "BlockExtrude",
                FeatureKind::ExtrudeBoss {
                    sketch_id: sid,
                    depth_mm: default_depth,
                    symmetric: false,
                    reverse: false,
                },
            );
            p.parameter_bindings.push(ParameterBinding {
                feature_id: eid,
                field: "depth_mm".to_string(),
                expr: depth_param.to_string(),
            });
            p
        };

        let mut asm = AssemblyDocument::empty("TopDownChain");
        // Part A: Master height = 24 mm
        let id_a = asm.add_part_component(
            "MasterBase",
            "TD-A",
            make_block("MasterBase", "MasterH", 24.0),
            [0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
            true,
            [0.6, 0.65, 0.7],
        );
        // Part B: Driven by Part A GlobalParam ("MasterH") * 0.5 + 3.0 -> 15.0 mm (default was 10.0)
        let id_b = asm.add_part_component(
            "MidSpacer",
            "TD-B",
            make_block("MidSpacer", "SpacerH", 10.0),
            [60.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
            true,
            [0.7, 0.6, 0.5],
        );
        // Part C: Driven by Part B BboxSizeY -> 15.0 * 2.0 = 30.0 mm (default was 8.0)
        let id_c = asm.add_part_component(
            "TopCap",
            "TD-C",
            make_block("TopCap", "CapH", 8.0),
            [120.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
            true,
            [0.5, 0.7, 0.6],
        );

        // Register links out of order (B->C before A->B) to verify Kahn topological ordering
        asm.add_in_context_link(
            "SpacerBbox_to_Cap",
            id_b,
            InContextSource::BboxSizeY,
            id_c,
            "CapH",
            2.0,
            0.0,
        );
        asm.add_in_context_link(
            "MasterH_to_Spacer",
            id_a,
            InContextSource::GlobalParam {
                name: "MasterH".to_string(),
            },
            id_b,
            "SpacerH",
            0.5,
            3.0,
        );

        let out = asm.solve_and_build(0.35);
        assert_eq!(out.in_context_resolved.len(), 2);
        assert!(
            out.in_context_resolved.iter().all(|r| r.ok),
            "All topological links must succeed: {:?}",
            out.in_context_resolved
        );

        // Volume of 40x40xH block = 1600 * H mm^3
        let comp_a = out.components.iter().find(|c| c.id == id_a).unwrap();
        let comp_b = out.components.iter().find(|c| c.id == id_b).unwrap();
        let comp_c = out.components.iter().find(|c| c.id == id_c).unwrap();
        assert!((comp_a.volume_mm3 - 40.0 * 40.0 * 24.0).abs() < 1.0);
        assert!(
            (comp_b.volume_mm3 - 40.0 * 40.0 * 15.0).abs() < 1.0,
            "Part B must rebuild to H=15mm (vol=24000), got {}",
            comp_b.volume_mm3
        );
        assert!(
            (comp_c.volume_mm3 - 40.0 * 40.0 * 30.0).abs() < 1.0,
            "Part C must rebuild to H=30mm via chained BboxSizeY (vol=48000), got {}",
            comp_c.volume_mm3
        );

        // Now inject a cycle C -> A and verify deterministic cycle detection without panic
        asm.add_in_context_link(
            "IllegalCycle",
            id_c,
            InContextSource::GlobalParam {
                name: "CapH".to_string(),
            },
            id_a,
            "MasterH",
            1.0,
            0.0,
        );
        let cyclic_out = asm.solve_and_build(0.35);
        assert!(
            cyclic_out
                .diagnostics
                .iter()
                .any(|d| d.contains("In-Context Zyklus")),
            "Cyclic in-context link must report an explicit cycle diagnostic: {:?}",
            cyclic_out.diagnostics
        );
        assert!(cyclic_out.in_context_resolved.iter().any(|r| !r.ok));
    }

    #[test]
    fn instanced_fastener_pattern_shares_geometry_key_and_local_mesh() {
        let mut asm = AssemblyDocument::empty("InstancedBoltCircle");
        let bolt = crate::toolbox::generate_toolbox_part_document(
            &crate::toolbox::ToolboxSpec::Din912SocketScrew {
                metric_size: 8,
                length_mm: 25.0,
            },
        )
        .expect("DIN 912 M8x25");
        let bolt_id = asm.add_part_component(
            "Schraube_M8",
            "DIN912-M8x25",
            bolt,
            [40.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
            true,
            [0.65, 0.68, 0.72],
        );
        asm.add_circular_pattern(
            "Lochkreis_12x",
            bolt_id,
            [0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            12,
            360.0,
        );
        let out = asm.solve_and_build(0.45);
        assert_eq!(out.components.len(), 12);
        let key0 = out.components[0].geometry_key;
        let lm0 = out.components[0]
            .local_mesh
            .as_ref()
            .expect("rigid component must carry shared local_mesh");
        for comp in &out.components {
            assert_eq!(comp.geometry_key, key0);
            let lm = comp
                .local_mesh
                .as_ref()
                .expect("pattern instance must carry shared local_mesh");
            assert!(
                std::sync::Arc::ptr_eq(lm, lm0),
                "All 12 circular pattern instances must share the exact same Arc<RenderMesh>"
            );
            assert!(!comp.mesh.positions.is_empty());
        }
    }

    #[test]
    fn export_urdf_writes_valid_kinematic_tree_with_stl_meshes_and_joints() {
        let asm = AssemblyDocument::sample_hainbuch_chuck_assembly();
        let out = asm.solve_and_build(0.4);
        let tmp_dir =
            std::env::temp_dir().join(format!("hainbuch_urdf_test_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&tmp_dir);
        let urdf_path = tmp_dir.join("chuck_robot.urdf");
        let rep = out
            .export_urdf(&asm, &urdf_path)
            .expect("URDF export must succeed");
        assert_eq!(rep.link_count, out.components.len());
        assert_eq!(rep.joint_count, out.components.len() - 1);
        assert!(rep.total_mass_kg > 0.1);
        assert_eq!(rep.mesh_files.len(), out.components.len());
        for mf in &rep.mesh_files {
            assert!(Path::new(mf).exists(), "Expected URDF STL mesh at {mf}");
        }
        let xml = std::fs::read_to_string(&urdf_path).expect("read URDF xml");
        assert!(xml.contains("<robot name=\"hainbuch_spannsystem_toplus_65\">"));
        assert!(xml.contains("<inertial>"));
        assert!(xml.contains("scale=\"0.001 0.001 0.001\""));
        assert!(xml.contains("<joint name="));
        let _ = std::fs::remove_dir_all(&tmp_dir);
    }
}

/// GPU-instancing-ready lightweight descriptor for a single assembly component instance.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct LightweightInstanceDesc {
    pub component_id: ComponentId,
    pub name: String,
    pub content_key: String,
    pub translation_mm: [f64; 3],
    pub rotation_deg: [f64; 3],
    pub bbox_min: [f64; 3],
    pub bbox_max: [f64; 3],
    pub mass_grams: f64,
}

/// Result of opening/building an assembly in Lightweight Mode (SHA-256 deduplicated meshes +
/// bounding boxes ready for 1-draw-call GPU Instancing; B-Rep hydrated lazily on demand).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct LightweightAssemblySummary {
    pub assembly_name: String,
    pub instances: Vec<LightweightInstanceDesc>,
    pub unique_mesh_keys: usize,
    pub total_mass_grams: f64,
    pub elapsed_ms: f64,
}

impl AssemblyDocument {
    /// Builds a lightweight GPU-instancing manifest using the SHA-256 content-addressable cache
    /// so duplicate standard parts (e.g. 48× DIN 912 bolts) build & tessellate **once**!
    pub fn build_lightweight(&self, deflection_mm: f64) -> LightweightAssemblySummary {
        let t0 = Instant::now();
        let mut instances = Vec::new();
        let mut unique_keys = std::collections::HashSet::new();
        let mut total_mass = 0.0;

        for comp in &self.components {
            if comp.suppressed {
                continue;
            }
            if let ComponentSource::EmbeddedPart(doc) = &comp.source {
                if let Some(art) = crate::cache::rebuild_cached(doc, deflection_mm) {
                    let mass_g = art.mass_props.volume_mm3 * 1e-3 * doc.material.density_g_cm3();
                    total_mass += mass_g;
                    unique_keys.insert(art.content_key.clone());
                    instances.push(LightweightInstanceDesc {
                        component_id: comp.id,
                        name: comp.name.clone(),
                        content_key: art.content_key,
                        translation_mm: comp.translation_mm,
                        rotation_deg: comp.rotation_deg,
                        bbox_min: art.mass_props.bbox_min,
                        bbox_max: art.mass_props.bbox_max,
                        mass_grams: mass_g,
                    });
                }
            }
        }
        LightweightAssemblySummary {
            assembly_name: self.name.clone(),
            instances,
            unique_mesh_keys: unique_keys.len(),
            total_mass_grams: total_mass,
            elapsed_ms: t0.elapsed().as_secs_f64() * 1000.0,
        }
    }
}
