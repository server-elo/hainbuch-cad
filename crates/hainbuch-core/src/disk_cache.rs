//! Persistent Content-Addressable SHA-256 Disk Cache for Tessellated B-Rep Meshes & Mass Properties.
//!
//! Enables instant Large-Design-Review (LDR / Lightweight) assembly reloads: once a part or
//! external `.step` component has been rebuilt and tessellated at a given deflection, its
//! gzip-compressed `RenderMesh` + `MassProperties` are atomically stored under a SHA-256 content
//! hash so subsequent reloads bypass OCCT B-Rep evaluation and STEP parsing completely.

use crate::drawing::sha256_hex;
use crate::eval::{FeatureDiagnostic, FeatureTiming, RefGeometry, Severity};
use crate::step_validation::StepImportEvaluationReport;
use crate::threads::{DetectedKnurl, DetectedThread};
use crate::tnp::{
    TnpEdgeFingerprint, TnpEdgeKey, TnpFaceKey, TnpGeometryFingerprint, TnpMergeLink, TnpRegistry,
    TnpSplitLink,
};
use crate::{FeatureId, ResolvedRefPlane};
use flate2::read::GzDecoder;
use flate2::write::GzEncoder;
use flate2::Compression;
use hainbuch_kernel::{
    BrepSolid, CollisionReport, DeepHealReport, GeometryAuditReport, MassProperties,
    OperationQualityReport, RenderMesh, SurfaceSeamContinuityReport,
};
use hainbuch_sketch::SolveReport;
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, HashMap};
use std::io::{Read, Write};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};

const CACHE_SCHEMA_VERSION: u32 = 3;
const BREP_CACHE_SCHEMA_VERSION: u32 = 1;
const COLLISION_CACHE_SCHEMA_VERSION: u32 = 1;
const PART_REBUILD_CACHE_SCHEMA_VERSION: u32 = 1;
const MAX_DECOMPRESSED_CACHE_BYTES: u64 = 64 * 1024 * 1024; // 64 MiB safety cap
const MAX_BREP_CACHE_FILE_BYTES: u64 = 64 * 1024 * 1024; // 64 MiB safety cap
const MAX_BREP_META_FILE_BYTES: u64 = 4 * 1024 * 1024; // 4 MiB safety cap
const MAX_PART_META_FILE_BYTES: u64 = 16 * 1024 * 1024; // 16 MiB safety cap
const MAX_COLLISION_META_FILE_BYTES: u64 = 64 * 1024; // 64 KiB safety cap
const DEFAULT_ANGULAR_DEFLECTION_RAD: f64 = 0.25;
pub const MAX_DISK_CACHE_ENTRIES: usize = 256;
pub const MAX_DISK_CACHE_BYTES: u64 = 512 * 1024 * 1024; // 512 MiB disk budget
pub const MAX_BREP_DISK_CACHE_ENTRIES: usize = 256;
pub const MAX_BREP_DISK_CACHE_BYTES: u64 = 512 * 1024 * 1024; // 512 MiB disk budget
pub const MAX_PART_REBUILD_CACHE_ENTRIES: usize = 128;
pub const MAX_PART_REBUILD_CACHE_BYTES: u64 = 1024 * 1024 * 1024; // 1 GiB disk budget
pub const MAX_COLLISION_DISK_CACHE_ENTRIES: usize = 512;
pub const MAX_COLLISION_DISK_CACHE_BYTES: u64 = 16 * 1024 * 1024; // 16 MiB disk budget

static DISK_CACHE_HITS: AtomicU64 = AtomicU64::new(0);
static DISK_CACHE_MISSES: AtomicU64 = AtomicU64::new(0);
static BREP_DISK_CACHE_HITS: AtomicU64 = AtomicU64::new(0);
static BREP_DISK_CACHE_MISSES: AtomicU64 = AtomicU64::new(0);
static PART_REBUILD_DISK_CACHE_HITS: AtomicU64 = AtomicU64::new(0);
static PART_REBUILD_DISK_CACHE_MISSES: AtomicU64 = AtomicU64::new(0);
static COLLISION_DISK_CACHE_HITS: AtomicU64 = AtomicU64::new(0);
static COLLISION_DISK_CACHE_MISSES: AtomicU64 = AtomicU64::new(0);

/// Returns `true` when persistent disk caching is explicitly disabled via environment variables
/// (`HAINBUCH_DISABLE_DISK_CACHE=1|true|yes|on` or `HAINBUCH_BREP_CACHE_DISABLE=1|true|yes|on`).
pub fn is_disk_cache_disabled() -> bool {
    for var in ["HAINBUCH_DISABLE_DISK_CACHE", "HAINBUCH_BREP_CACHE_DISABLE"] {
        if let Ok(val) = std::env::var(var) {
            let v = val.trim();
            if v == "1"
                || v.eq_ignore_ascii_case("true")
                || v.eq_ignore_ascii_case("yes")
                || v.eq_ignore_ascii_case("on")
            {
                return true;
            }
        }
    }
    false
}

/// Content-addressed OCCT B-Rep solid + `MassProperties` + non-error rebuild diagnostics loaded
/// from persistent disk cache (`<cache_dir>/<sha256>.brep` + `<sha256>.bmeta.json`).
pub struct CachedBrepEntry {
    pub solid: BrepSolid,
    pub mass_props: MassProperties,
    pub diagnostics: Vec<String>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
struct CachedBrepMeta {
    schema_version: u32,
    brep_sha256: String,
    mass_props: MassProperties,
    #[serde(default)]
    diagnostics: Vec<String>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
struct CachedCollisionMeta {
    schema_version: u32,
    report: CollisionReport,
}

/// Versioned payload persisted to `<cache_dir>/<sha256>.hmesh.gz`.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CachedMeshEntry {
    pub schema_version: u32,
    pub deflection_mm: f64,
    pub mass_props: MassProperties,
    pub mesh: RenderMesh,
    #[serde(default)]
    pub diagnostics: Vec<String>,
}

/// Live telemetry snapshot of the persistent SHA-256 disk mesh cache.
#[derive(Debug, Clone, Copy, Default, Serialize, Deserialize, PartialEq, Eq)]
pub struct DiskCacheStats {
    pub hits: u64,
    pub misses: u64,
    pub entry_count: usize,
    pub total_bytes_on_disk: u64,
}

/// Returns the default persistent disk cache directory (`~/.hainbuch-cad/mesh_cache` or temp fallback).
pub fn default_disk_cache_dir() -> PathBuf {
    if let Ok(custom) = std::env::var("HAINBUCH_MESH_CACHE_DIR") {
        if !custom.trim().is_empty() {
            return PathBuf::from(custom);
        }
    }
    if let Ok(home) = std::env::var("HOME").or_else(|_| std::env::var("USERPROFILE")) {
        return PathBuf::from(home).join(".hainbuch-cad").join("mesh_cache");
    }
    std::env::temp_dir().join("hainbuch_cad_mesh_cache")
}

/// Returns the default persistent B-Rep disk cache directory (`~/.hainbuch-cad/brep_cache`,
/// respecting `HAINBUCH_BREP_CACHE_DIR` or isolated under `HAINBUCH_MESH_CACHE_DIR/brep_cache`).
pub fn default_brep_cache_dir() -> PathBuf {
    if let Ok(custom) = std::env::var("HAINBUCH_BREP_CACHE_DIR") {
        if !custom.trim().is_empty() {
            return PathBuf::from(custom);
        }
    }
    if let Ok(custom_mesh) = std::env::var("HAINBUCH_MESH_CACHE_DIR") {
        if !custom_mesh.trim().is_empty() {
            return PathBuf::from(custom_mesh).join("brep_cache");
        }
    }
    if let Ok(home) = std::env::var("HOME").or_else(|_| std::env::var("USERPROFILE")) {
        return PathBuf::from(home).join(".hainbuch-cad").join("brep_cache");
    }
    std::env::temp_dir().join("hainbuch_cad_brep_cache")
}

/// Computes the deterministic SHA-256 cache key for a persistent B-Rep solid entry.
pub fn compute_brep_cache_key(source_fingerprint: &str) -> String {
    let mut payload = Vec::with_capacity(source_fingerprint.len() + 48);
    payload.extend_from_slice(b"HAINBUCH_BREP_CACHE_V1|OCCT_BREP_V11|");
    payload.extend_from_slice(source_fingerprint.as_bytes());
    sha256_hex(&payload)
}

/// Returns the sanitized `(brep_path, meta_path)` pair inside `cache_dir` for `source_fingerprint`.
pub fn brep_cache_file_paths(cache_dir: &Path, source_fingerprint: &str) -> (PathBuf, PathBuf) {
    let key = compute_brep_cache_key(source_fingerprint);
    let clean = sanitize_hex_key(&key);
    (
        cache_dir.join(format!("{clean}.brep")),
        cache_dir.join(format!("{clean}.bmeta.json")),
    )
}

fn sanitize_hex_key(key_hex: &str) -> String {
    key_hex
        .chars()
        .filter(|c| c.is_ascii_hexdigit())
        .take(64)
        .collect()
}

#[inline]
fn canonical_f64_bits(v: f64) -> Option<u64> {
    if !v.is_finite() {
        return None;
    }
    if v == 0.0 {
        Some(0.0_f64.to_bits())
    } else {
        Some(v.to_bits())
    }
}

/// Computes the deterministic SHA-256 cache key for an exact OCCT pairwise `CollisionReport`
/// bound to both components' cryptographic geometry fingerprints and exact 6-DOF world poses.
/// Returns `None` if any pose component is non-finite.
pub fn compute_collision_pair_cache_key(
    sha_a: &str,
    pos_a: [f64; 3],
    rot_a: [f64; 3],
    sha_b: &str,
    pos_b: [f64; 3],
    rot_b: [f64; 3],
) -> Option<String> {
    if sha_a.is_empty() || sha_b.is_empty() {
        return None;
    }
    let mut payload = Vec::with_capacity(sha_a.len() + sha_b.len() + 160);
    payload.extend_from_slice(b"HAINBUCH_COLLISION_CACHE_V1|OCCT_BREP_V11|");
    payload.extend_from_slice(sha_a.as_bytes());
    payload.push(b'|');
    for v in pos_a.into_iter().chain(rot_a) {
        payload.extend_from_slice(&canonical_f64_bits(v)?.to_le_bytes());
    }
    payload.push(b'|');
    payload.extend_from_slice(sha_b.as_bytes());
    payload.push(b'|');
    for v in pos_b.into_iter().chain(rot_b) {
        payload.extend_from_slice(&canonical_f64_bits(v)?.to_le_bytes());
    }
    Some(sha256_hex(&payload))
}

/// Computes the deterministic SHA-256 cache key for an arbitrary geometry fingerprint + deflection.
pub fn compute_disk_cache_key(source_fingerprint: &str, linear_deflection: f64) -> String {
    compute_disk_cache_key_with_angular(
        source_fingerprint,
        linear_deflection,
        DEFAULT_ANGULAR_DEFLECTION_RAD,
    )
}

/// Computes the deterministic SHA-256 cache key including both linear and angular tessellation deflection.
pub fn compute_disk_cache_key_with_angular(
    source_fingerprint: &str,
    linear_deflection: f64,
    angular_deflection: f64,
) -> String {
    let mut payload = Vec::with_capacity(source_fingerprint.len() + 64);
    payload.extend_from_slice(b"HAINBUCH_MESH_CACHE_V2|OCCT_BREP_V11|");
    payload.extend_from_slice(source_fingerprint.as_bytes());
    payload.push(b'|');
    payload.extend_from_slice(&linear_deflection.to_bits().to_le_bytes());
    payload.push(b'|');
    payload.extend_from_slice(&angular_deflection.to_bits().to_le_bytes());
    sha256_hex(&payload)
}

fn is_valid_mesh_and_mass_props(mesh: &RenderMesh, mp: &MassProperties) -> bool {
    if mesh.positions.is_empty()
        || mesh.indices.is_empty()
        || mesh.positions.len() != mesh.normals.len()
        || !mesh.indices.len().is_multiple_of(3)
        || (!mesh.vert_face_ids.is_empty() && mesh.vert_face_ids.len() != mesh.positions.len())
    {
        return false;
    }
    let Ok(n_verts) = u32::try_from(mesh.positions.len()) else {
        return false;
    };
    if !mesh
        .positions
        .iter()
        .all(|p| p.iter().all(|v| v.is_finite()))
        || !mesh.normals.iter().all(|n| n.iter().all(|v| v.is_finite()))
        || !mesh
            .edge_positions
            .iter()
            .all(|p| p.iter().all(|v| v.is_finite()))
        || !mesh.indices.iter().all(|&idx| idx < n_verts)
    {
        return false;
    }
    mp.volume_mm3.is_finite()
        && mp.volume_mm3 >= 0.0
        && mp.surface_area_mm2.is_finite()
        && mp.surface_area_mm2 >= 0.0
        && mp.center_of_mass.iter().all(|v| v.is_finite())
        && mp.bbox_min.iter().all(|v| v.is_finite())
        && mp.bbox_max.iter().all(|v| v.is_finite())
        && (0..3).all(|k| mp.bbox_min[k] <= mp.bbox_max[k] + 1e-9)
}

fn is_valid_cached_mesh_entry(entry: &CachedMeshEntry, expected_deflection: f64) -> bool {
    entry.schema_version == CACHE_SCHEMA_VERSION
        && entry.deflection_mm.is_finite()
        && entry.deflection_mm > 0.0
        && (entry.deflection_mm - expected_deflection).abs() <= 1e-9
        && is_valid_mesh_and_mass_props(&entry.mesh, &entry.mass_props)
}

fn is_cache_entry_file(path: &Path) -> bool {
    path.file_name()
        .and_then(|n| n.to_str())
        .is_some_and(|name| !name.starts_with('.') && name.ends_with(".hmesh.gz"))
}

fn evict_disk_cache_if_needed(cache_dir: &Path, protect_path: Option<&Path>) {
    evict_disk_cache_with_limits(
        cache_dir,
        MAX_DISK_CACHE_ENTRIES,
        MAX_DISK_CACHE_BYTES,
        protect_path,
    );
}

fn evict_disk_cache_with_limits(
    cache_dir: &Path,
    max_entries: usize,
    max_bytes: u64,
    protect_path: Option<&Path>,
) {
    let Ok(rd) = std::fs::read_dir(cache_dir) else {
        return;
    };
    let mut entries: Vec<(std::time::SystemTime, u64, PathBuf)> = Vec::new();
    let mut total_bytes = 0u64;
    for ent in rd.flatten() {
        let p = ent.path();
        if !is_cache_entry_file(&p) {
            continue;
        }
        if let Ok(meta) = ent.metadata() {
            let len = meta.len();
            let mtime = meta.modified().unwrap_or(std::time::UNIX_EPOCH);
            total_bytes = total_bytes.saturating_add(len);
            entries.push((mtime, len, p));
        }
    }
    if entries.len() <= max_entries && total_bytes <= max_bytes {
        return;
    }
    // Evict oldest-mtime files first, never evicting the just-written `protect_path`.
    entries.sort_by(|a, b| a.0.cmp(&b.0).then_with(|| a.2.cmp(&b.2)));
    let mut rem_count = entries.len();
    for (_mtime, len, path) in entries {
        if rem_count <= max_entries && total_bytes <= max_bytes {
            break;
        }
        if protect_path.is_some_and(|prot| prot == path.as_path()) {
            continue;
        }
        if std::fs::remove_file(&path).is_ok() {
            rem_count = rem_count.saturating_sub(1);
            total_bytes = total_bytes.saturating_sub(len);
        }
    }
}

fn cache_file_path(cache_dir: &Path, key_hex: &str) -> PathBuf {
    // Strictly sanitize key to lowercase hex so no path traversal is ever possible
    let clean: String = key_hex
        .chars()
        .filter(|c| c.is_ascii_hexdigit())
        .take(64)
        .collect();
    cache_dir.join(format!("{clean}.hmesh.gz"))
}

/// Looks up a previously cached `CachedMeshEntry` on disk. Returns `None` on miss or corruption.
pub fn load_cached_mesh_entry(
    cache_dir: &Path,
    source_fingerprint: &str,
    linear_deflection: f64,
) -> Option<CachedMeshEntry> {
    let key = compute_disk_cache_key(source_fingerprint, linear_deflection);
    let path = cache_file_path(cache_dir, &key);
    let file = match std::fs::File::open(&path) {
        Ok(f) => f,
        Err(_) => {
            DISK_CACHE_MISSES.fetch_add(1, Ordering::Relaxed);
            return None;
        }
    };
    let decoder = GzDecoder::new(file);
    let mut limited = decoder.take(MAX_DECOMPRESSED_CACHE_BYTES + 1);
    let mut raw = Vec::new();
    let read_ok =
        limited.read_to_end(&mut raw).is_ok() && raw.len() as u64 <= MAX_DECOMPRESSED_CACHE_BYTES;
    if !read_ok {
        drop(limited);
        let _ = std::fs::remove_file(&path);
        DISK_CACHE_MISSES.fetch_add(1, Ordering::Relaxed);
        return None;
    }
    drop(limited);
    match serde_json::from_slice::<CachedMeshEntry>(&raw) {
        Ok(entry) if is_valid_cached_mesh_entry(&entry, linear_deflection) => {
            DISK_CACHE_HITS.fetch_add(1, Ordering::Relaxed);
            Some(entry)
        }
        _ => {
            let _ = std::fs::remove_file(&path);
            DISK_CACHE_MISSES.fetch_add(1, Ordering::Relaxed);
            None
        }
    }
}

/// Atomically stores a gzip-compressed `CachedMeshEntry` on disk using exclusive temp-file + rename.
pub fn store_cached_mesh_entry(
    cache_dir: &Path,
    source_fingerprint: &str,
    linear_deflection: f64,
    mass_props: MassProperties,
    mesh: &RenderMesh,
) -> Result<PathBuf, String> {
    store_cached_mesh_entry_with_diagnostics(
        cache_dir,
        source_fingerprint,
        linear_deflection,
        mass_props,
        mesh,
        Vec::new(),
    )
}

/// Atomically stores a gzip-compressed `CachedMeshEntry` together with non-error rebuild diagnostics
/// so disk-cache hits never silently drop part warnings.
pub fn store_cached_mesh_entry_with_diagnostics(
    cache_dir: &Path,
    source_fingerprint: &str,
    linear_deflection: f64,
    mass_props: MassProperties,
    mesh: &RenderMesh,
    diagnostics: Vec<String>,
) -> Result<PathBuf, String> {
    if !linear_deflection.is_finite() || linear_deflection <= 0.0 {
        return Err("invalid non-positive or non-finite linear_deflection".into());
    }
    if !is_valid_mesh_and_mass_props(mesh, &mass_props) {
        return Err("refusing to cache empty or corrupt RenderMesh / MassProperties".into());
    }
    std::fs::create_dir_all(cache_dir).map_err(|e| format!("create_dir_all failed: {e}"))?;
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        let _ = std::fs::set_permissions(cache_dir, std::fs::Permissions::from_mode(0o700));
    }
    let key = compute_disk_cache_key(source_fingerprint, linear_deflection);
    let final_path = cache_file_path(cache_dir, &key);

    let entry = CachedMeshEntry {
        schema_version: CACHE_SCHEMA_VERSION,
        deflection_mm: linear_deflection,
        mass_props,
        mesh: mesh.clone(),
        diagnostics,
    };
    let json_bytes =
        serde_json::to_vec(&entry).map_err(|e| format!("cache serialize failed: {e}"))?;

    static TMP_SEQ: AtomicU64 = AtomicU64::new(0);
    let pid = std::process::id();
    let prefix = &key[..12.min(key.len())];
    let mut opened: Option<(PathBuf, std::fs::File)> = None;
    for _attempt in 0..16 {
        let seq = TMP_SEQ.fetch_add(1, Ordering::Relaxed);
        let cand = cache_dir.join(format!(".tmp.{prefix}.{pid}.{seq}.gz"));
        match std::fs::OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(&cand)
        {
            Ok(f) => {
                opened = Some((cand, f));
                break;
            }
            Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => continue,
            Err(e) => return Err(format!("exclusive tmp create failed: {e}")),
        }
    }
    let (tmp_path, tmp_file) =
        opened.ok_or_else(|| "failed to allocate exclusive temp cache file".to_string())?;

    let write_res: Result<(), String> = (|| {
        let mut encoder = GzEncoder::new(tmp_file, Compression::fast());
        encoder
            .write_all(&json_bytes)
            .map_err(|e| format!("gzip write failed: {e}"))?;
        let finished_file = encoder
            .finish()
            .map_err(|e| format!("gzip finish failed: {e}"))?;
        let _ = finished_file.sync_data();
        Ok(())
    })();
    if let Err(err) = write_res {
        let _ = std::fs::remove_file(&tmp_path);
        return Err(err);
    }

    if let Err(e) = std::fs::rename(&tmp_path, &final_path) {
        #[cfg(windows)]
        {
            let _ = std::fs::remove_file(&final_path);
            if let Err(e2) = std::fs::rename(&tmp_path, &final_path) {
                let _ = std::fs::remove_file(&tmp_path);
                return Err(format!("atomic rename failed: {e} / {e2}"));
            }
        }
        #[cfg(not(windows))]
        {
            let _ = std::fs::remove_file(&tmp_path);
            return Err(format!("atomic rename failed: {e}"));
        }
    }
    evict_disk_cache_if_needed(cache_dir, Some(&final_path));
    Ok(final_path)
}

/// Reports live hit/miss counters and current disk footprint of `cache_dir`.
pub fn disk_cache_stats(cache_dir: &Path) -> DiskCacheStats {
    let mut entry_count = 0usize;
    let mut total_bytes = 0u64;
    if let Ok(rd) = std::fs::read_dir(cache_dir) {
        for ent in rd.flatten() {
            let p = ent.path();
            if is_cache_entry_file(&p) {
                if let Ok(meta) = ent.metadata() {
                    entry_count += 1;
                    total_bytes = total_bytes.saturating_add(meta.len());
                }
            }
        }
    }
    DiskCacheStats {
        hits: DISK_CACHE_HITS.load(Ordering::Relaxed),
        misses: DISK_CACHE_MISSES.load(Ordering::Relaxed),
        entry_count,
        total_bytes_on_disk: total_bytes,
    }
}

/// Removes all `.hmesh.gz` (and stray `.tmp.*.gz`) entries in `cache_dir` and returns removed `.hmesh.gz` count.
pub fn clear_disk_cache(cache_dir: &Path) -> usize {
    let mut removed = 0usize;
    if let Ok(rd) = std::fs::read_dir(cache_dir) {
        for ent in rd.flatten() {
            let p = ent.path();
            if is_cache_entry_file(&p) {
                if std::fs::remove_file(&p).is_ok() {
                    removed += 1;
                }
            } else if p.extension().and_then(|e| e.to_str()) == Some("gz") {
                let _ = std::fs::remove_file(&p);
            }
        }
    }
    removed
}

fn is_valid_brep_mass_props(mp: &MassProperties) -> bool {
    mp.volume_mm3.is_finite()
        && mp.volume_mm3 > 0.0
        && mp.surface_area_mm2.is_finite()
        && mp.surface_area_mm2 > 0.0
        && mp.num_faces > 0
        && mp.center_of_mass.iter().all(|v| v.is_finite())
        && mp.bbox_min.iter().all(|v| v.is_finite())
        && mp.bbox_max.iter().all(|v| v.is_finite())
        && (0..3).all(|k| mp.bbox_min[k] <= mp.bbox_max[k] + 1e-9)
}

fn is_valid_collision_report(rep: &CollisionReport) -> bool {
    rep.min_distance_mm.is_finite()
        && rep.min_distance_mm >= 0.0
        && rep.interference_volume_mm3.is_finite()
        && rep.interference_volume_mm3 >= 0.0
        && rep.point_a.iter().all(|v| v.is_finite())
        && rep.point_b.iter().all(|v| v.is_finite())
}

fn read_file_bytes_capped(path: &Path, max_bytes: u64) -> Option<Vec<u8>> {
    let file = std::fs::File::open(path).ok()?;
    let meta = file.metadata().ok()?;
    if !meta.is_file() || meta.len() > max_bytes {
        return None;
    }
    let mut limited = file.take(max_bytes + 1);
    let mut buf = Vec::with_capacity((meta.len() as usize).min(1024 * 1024));
    limited.read_to_end(&mut buf).ok()?;
    if buf.len() as u64 > max_bytes {
        return None;
    }
    Some(buf)
}

fn atomic_rename_replace(tmp_path: &Path, final_path: &Path) -> Result<(), String> {
    if let Err(e) = std::fs::rename(tmp_path, final_path) {
        #[cfg(windows)]
        {
            let _ = std::fs::remove_file(final_path);
            if let Err(e2) = std::fs::rename(tmp_path, final_path) {
                let _ = std::fs::remove_file(tmp_path);
                return Err(format!("atomic rename failed: {e} / {e2}"));
            }
        }
        #[cfg(not(windows))]
        {
            let _ = std::fs::remove_file(tmp_path);
            return Err(format!("atomic rename failed: {e}"));
        }
    }
    Ok(())
}

fn create_exclusive_temp_file(
    cache_dir: &Path,
    prefix: &str,
    suffix: &str,
) -> Result<(PathBuf, std::fs::File), String> {
    static BREP_TMP_SEQ: AtomicU64 = AtomicU64::new(0);
    let pid = std::process::id();
    let short = &prefix[..12.min(prefix.len())];
    for _ in 0..16 {
        let seq = BREP_TMP_SEQ.fetch_add(1, Ordering::Relaxed);
        let cand = cache_dir.join(format!(".tmp.{short}.{pid}.{seq}.{suffix}"));
        match std::fs::OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(&cand)
        {
            Ok(f) => return Ok((cand, f)),
            Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => continue,
            Err(e) => return Err(format!("exclusive tmp create failed: {e}")),
        }
    }
    Err("failed to allocate exclusive temp cache file".to_string())
}

fn write_bytes_atomically(
    cache_dir: &Path,
    prefix: &str,
    suffix: &str,
    bytes: &[u8],
    final_path: &Path,
) -> Result<(), String> {
    let (tmp_path, mut tmp_file) = create_exclusive_temp_file(cache_dir, prefix, suffix)?;
    let write_res: Result<(), String> = (|| {
        tmp_file
            .write_all(bytes)
            .map_err(|e| format!("cache write failed: {e}"))?;
        let _ = tmp_file.sync_data();
        Ok(())
    })();
    drop(tmp_file);
    if let Err(err) = write_res {
        let _ = std::fs::remove_file(&tmp_path);
        return Err(err);
    }
    atomic_rename_replace(&tmp_path, final_path)
}

fn is_brep_cache_file(path: &Path) -> bool {
    path.file_name()
        .and_then(|n| n.to_str())
        .is_some_and(|name| !name.starts_with('.') && name.ends_with(".brep"))
}

fn is_collision_cache_file(path: &Path) -> bool {
    path.file_name()
        .and_then(|n| n.to_str())
        .is_some_and(|name| !name.starts_with('.') && name.ends_with(".hcoll.json"))
}

fn companion_meta_for_brep(brep_path: &Path) -> Option<PathBuf> {
    let stem = brep_path.file_stem()?.to_str()?;
    Some(brep_path.with_file_name(format!("{stem}.bmeta.json")))
}

fn evict_brep_disk_cache_with_limits(
    cache_dir: &Path,
    max_entries: usize,
    max_bytes: u64,
    protect_brep_path: Option<&Path>,
) {
    let Ok(rd) = std::fs::read_dir(cache_dir) else {
        return;
    };
    let mut entries: Vec<(std::time::SystemTime, u64, PathBuf, Option<PathBuf>)> = Vec::new();
    let mut total_bytes = 0u64;
    for ent in rd.flatten() {
        let p = ent.path();
        if !is_brep_cache_file(&p) {
            continue;
        }
        if let Ok(meta) = ent.metadata() {
            let mut pair_bytes = meta.len();
            let comp_meta = companion_meta_for_brep(&p);
            if let Some(ref mp) = comp_meta {
                if let Ok(mm) = std::fs::metadata(mp) {
                    pair_bytes = pair_bytes.saturating_add(mm.len());
                }
            }
            let mtime = meta.modified().unwrap_or(std::time::UNIX_EPOCH);
            total_bytes = total_bytes.saturating_add(pair_bytes);
            entries.push((mtime, pair_bytes, p, comp_meta));
        }
    }
    if entries.len() <= max_entries && total_bytes <= max_bytes {
        return;
    }
    entries.sort_by(|a, b| a.0.cmp(&b.0).then_with(|| a.2.cmp(&b.2)));
    let mut rem_count = entries.len();
    for (_mtime, pair_bytes, brep_path, meta_path) in entries {
        if rem_count <= max_entries && total_bytes <= max_bytes {
            break;
        }
        if protect_brep_path.is_some_and(|prot| prot == brep_path.as_path()) {
            continue;
        }
        if let Some(mp) = meta_path {
            let _ = std::fs::remove_file(mp);
        }
        if std::fs::remove_file(&brep_path).is_ok() {
            rem_count = rem_count.saturating_sub(1);
            total_bytes = total_bytes.saturating_sub(pair_bytes);
        }
    }
}

fn evict_collision_disk_cache_with_limits(
    cache_dir: &Path,
    max_entries: usize,
    max_bytes: u64,
    protect_path: Option<&Path>,
) {
    let Ok(rd) = std::fs::read_dir(cache_dir) else {
        return;
    };
    let mut entries: Vec<(std::time::SystemTime, u64, PathBuf)> = Vec::new();
    let mut total_bytes = 0u64;
    for ent in rd.flatten() {
        let p = ent.path();
        if !is_collision_cache_file(&p) {
            continue;
        }
        if let Ok(meta) = ent.metadata() {
            let len = meta.len();
            let mtime = meta.modified().unwrap_or(std::time::UNIX_EPOCH);
            total_bytes = total_bytes.saturating_add(len);
            entries.push((mtime, len, p));
        }
    }
    if entries.len() <= max_entries && total_bytes <= max_bytes {
        return;
    }
    entries.sort_by(|a, b| a.0.cmp(&b.0).then_with(|| a.2.cmp(&b.2)));
    let mut rem_count = entries.len();
    for (_mtime, len, path) in entries {
        if rem_count <= max_entries && total_bytes <= max_bytes {
            break;
        }
        if protect_path.is_some_and(|prot| prot == path.as_path()) {
            continue;
        }
        if std::fs::remove_file(&path).is_ok() {
            rem_count = rem_count.saturating_sub(1);
            total_bytes = total_bytes.saturating_sub(len);
        }
    }
}

/// Looks up a previously persisted content-addressed OCCT B-Rep solid + `MassProperties` on disk.
///
/// Integrity & corruption resilience:
/// - Verifies metadata schema version, finite `MassProperties`, and exact SHA-256 of `.brep` bytes
///   BEFORE invoking OpenCASCADE `BrepSolid::import_brep`.
/// - On ANY miss, SHA-256 mismatch, truncated file, corrupt JSON, or OCCT import error, purges
///   the corrupt pair and returns `None` (clean fail-open fallback to full rebuild).
pub fn load_cached_brep_entry(
    cache_dir: &Path,
    source_fingerprint: &str,
) -> Option<CachedBrepEntry> {
    if is_disk_cache_disabled() {
        return None;
    }
    let (brep_path, meta_path) = brep_cache_file_paths(cache_dir, source_fingerprint);
    let Some(meta_bytes) = read_file_bytes_capped(&meta_path, MAX_BREP_META_FILE_BYTES) else {
        if meta_path.exists() {
            let _ = std::fs::remove_file(&meta_path);
            let _ = std::fs::remove_file(&brep_path);
        }
        BREP_DISK_CACHE_MISSES.fetch_add(1, Ordering::Relaxed);
        return None;
    };
    let meta = match serde_json::from_slice::<CachedBrepMeta>(&meta_bytes) {
        Ok(m)
            if m.schema_version == BREP_CACHE_SCHEMA_VERSION
                && m.brep_sha256.len() == 64
                && m.brep_sha256.chars().all(|c| c.is_ascii_hexdigit())
                && is_valid_brep_mass_props(&m.mass_props) =>
        {
            m
        }
        _ => {
            let _ = std::fs::remove_file(&meta_path);
            let _ = std::fs::remove_file(&brep_path);
            BREP_DISK_CACHE_MISSES.fetch_add(1, Ordering::Relaxed);
            return None;
        }
    };
    let Some(brep_bytes) = read_file_bytes_capped(&brep_path, MAX_BREP_CACHE_FILE_BYTES) else {
        let _ = std::fs::remove_file(&meta_path);
        let _ = std::fs::remove_file(&brep_path);
        BREP_DISK_CACHE_MISSES.fetch_add(1, Ordering::Relaxed);
        return None;
    };
    if brep_bytes.is_empty() || !sha256_hex(&brep_bytes).eq_ignore_ascii_case(&meta.brep_sha256) {
        let _ = std::fs::remove_file(&meta_path);
        let _ = std::fs::remove_file(&brep_path);
        BREP_DISK_CACHE_MISSES.fetch_add(1, Ordering::Relaxed);
        return None;
    }
    let solid = match BrepSolid::import_brep(&brep_path) {
        Ok(s) => s,
        Err(_) => {
            let _ = std::fs::remove_file(&meta_path);
            let _ = std::fs::remove_file(&brep_path);
            BREP_DISK_CACHE_MISSES.fetch_add(1, Ordering::Relaxed);
            return None;
        }
    };
    BREP_DISK_CACHE_HITS.fetch_add(1, Ordering::Relaxed);
    Some(CachedBrepEntry {
        solid,
        mass_props: meta.mass_props,
        diagnostics: meta.diagnostics,
    })
}

/// Atomically persists an error-free OCCT `BrepSolid` + `MassProperties` + non-error diagnostics
/// under `<cache_dir>/<sha256>.brep` + `<sha256>.bmeta.json` using exclusive temp files + rename.
pub fn store_cached_brep_entry(
    cache_dir: &Path,
    source_fingerprint: &str,
    solid: &BrepSolid,
    mass_props: MassProperties,
    diagnostics: Vec<String>,
) -> Result<PathBuf, String> {
    if is_disk_cache_disabled() {
        return Err("disk cache disabled via environment".into());
    }
    if !is_valid_brep_mass_props(&mass_props) {
        return Err("refusing to cache empty, zero-volume, or non-finite B-Rep solid".into());
    }
    std::fs::create_dir_all(cache_dir).map_err(|e| format!("create_dir_all failed: {e}"))?;
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        let _ = std::fs::set_permissions(cache_dir, std::fs::Permissions::from_mode(0o700));
    }
    let key = compute_brep_cache_key(source_fingerprint);
    let (brep_path, meta_path) = brep_cache_file_paths(cache_dir, source_fingerprint);

    let (tmp_brep_path, tmp_brep_file) = create_exclusive_temp_file(cache_dir, &key, "brep")?;
    drop(tmp_brep_file);
    if let Err(e) = solid.export_brep(&tmp_brep_path) {
        let _ = std::fs::remove_file(&tmp_brep_path);
        return Err(format!("export_brep failed: {e}"));
    }
    let Some(brep_bytes) = read_file_bytes_capped(&tmp_brep_path, MAX_BREP_CACHE_FILE_BYTES) else {
        let _ = std::fs::remove_file(&tmp_brep_path);
        return Err("exported .brep exceeded size budget or could not be read back".into());
    };
    if brep_bytes.is_empty() {
        let _ = std::fs::remove_file(&tmp_brep_path);
        return Err("exported .brep is empty".into());
    }
    let brep_sha256 = sha256_hex(&brep_bytes);
    atomic_rename_replace(&tmp_brep_path, &brep_path)?;

    let meta = CachedBrepMeta {
        schema_version: BREP_CACHE_SCHEMA_VERSION,
        brep_sha256,
        mass_props,
        diagnostics,
    };
    let meta_json =
        serde_json::to_vec(&meta).map_err(|e| format!("brep meta serialize failed: {e}"))?;
    if let Err(e) = write_bytes_atomically(cache_dir, &key, "bmeta.json", &meta_json, &meta_path) {
        let _ = std::fs::remove_file(&brep_path);
        return Err(e);
    }

    evict_brep_disk_cache_with_limits(
        cache_dir,
        MAX_BREP_DISK_CACHE_ENTRIES,
        MAX_BREP_DISK_CACHE_BYTES,
        Some(&brep_path),
    );
    Ok(brep_path)
}

/// Reports live hit/miss counters and current disk footprint of persisted B-Rep entries in `cache_dir`.
pub fn brep_disk_cache_stats(cache_dir: &Path) -> DiskCacheStats {
    let mut entry_count = 0usize;
    let mut total_bytes = 0u64;
    if let Ok(rd) = std::fs::read_dir(cache_dir) {
        for ent in rd.flatten() {
            let p = ent.path();
            if is_brep_cache_file(&p) {
                if let Ok(meta) = ent.metadata() {
                    entry_count += 1;
                    total_bytes = total_bytes.saturating_add(meta.len());
                    if let Some(mp) = companion_meta_for_brep(&p) {
                        if let Ok(mm) = std::fs::metadata(mp) {
                            total_bytes = total_bytes.saturating_add(mm.len());
                        }
                    }
                }
            }
        }
    }
    DiskCacheStats {
        hits: BREP_DISK_CACHE_HITS.load(Ordering::Relaxed),
        misses: BREP_DISK_CACHE_MISSES.load(Ordering::Relaxed),
        entry_count,
        total_bytes_on_disk: total_bytes,
    }
}

/// Removes all `.brep`, `.bmeta.json`, `.hcoll.json`, and stray temp files in `cache_dir`,
/// returning the number of removed `.brep` entries.
pub fn clear_brep_disk_cache(cache_dir: &Path) -> usize {
    let mut removed = 0usize;
    if let Ok(rd) = std::fs::read_dir(cache_dir) {
        for ent in rd.flatten() {
            let p = ent.path();
            if is_brep_cache_file(&p) {
                if std::fs::remove_file(&p).is_ok() {
                    removed += 1;
                }
            } else if let Some(name) = p.file_name().and_then(|n| n.to_str()) {
                if name.ends_with(".bmeta.json")
                    || name.ends_with(".hcoll.json")
                    || name.starts_with(".tmp.")
                {
                    let _ = std::fs::remove_file(&p);
                }
            }
        }
    }
    removed
}

/// Looks up a previously persisted exact OCCT pairwise `CollisionReport` by content+pose SHA-256 key.
/// Returns `None` on miss, disabled cache, or corrupt/invalid entry (purging bad files).
pub fn load_cached_collision_report(cache_dir: &Path, pair_key: &str) -> Option<CollisionReport> {
    if is_disk_cache_disabled() {
        return None;
    }
    let clean = sanitize_hex_key(pair_key);
    if clean.len() < 16 {
        return None;
    }
    let path = cache_dir.join(format!("{clean}.hcoll.json"));
    let Some(bytes) = read_file_bytes_capped(&path, MAX_COLLISION_META_FILE_BYTES) else {
        if path.exists() {
            let _ = std::fs::remove_file(&path);
        }
        COLLISION_DISK_CACHE_MISSES.fetch_add(1, Ordering::Relaxed);
        return None;
    };
    match serde_json::from_slice::<CachedCollisionMeta>(&bytes) {
        Ok(entry)
            if entry.schema_version == COLLISION_CACHE_SCHEMA_VERSION
                && is_valid_collision_report(&entry.report) =>
        {
            COLLISION_DISK_CACHE_HITS.fetch_add(1, Ordering::Relaxed);
            Some(entry.report)
        }
        _ => {
            let _ = std::fs::remove_file(&path);
            COLLISION_DISK_CACHE_MISSES.fetch_add(1, Ordering::Relaxed);
            None
        }
    }
}

/// Atomically persists an exact OCCT pairwise `CollisionReport` under `<cache_dir>/<pair_key>.hcoll.json`.
pub fn store_cached_collision_report(
    cache_dir: &Path,
    pair_key: &str,
    report: &CollisionReport,
) -> Result<PathBuf, String> {
    if is_disk_cache_disabled() {
        return Err("disk cache disabled via environment".into());
    }
    if !is_valid_collision_report(report) {
        return Err("refusing to cache non-finite or negative CollisionReport".into());
    }
    let clean = sanitize_hex_key(pair_key);
    if clean.len() < 16 {
        return Err("invalid collision cache key".into());
    }
    std::fs::create_dir_all(cache_dir).map_err(|e| format!("create_dir_all failed: {e}"))?;
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        let _ = std::fs::set_permissions(cache_dir, std::fs::Permissions::from_mode(0o700));
    }
    let final_path = cache_dir.join(format!("{clean}.hcoll.json"));
    let meta = CachedCollisionMeta {
        schema_version: COLLISION_CACHE_SCHEMA_VERSION,
        report: *report,
    };
    let json_bytes =
        serde_json::to_vec(&meta).map_err(|e| format!("collision serialize failed: {e}"))?;
    write_bytes_atomically(cache_dir, &clean, "hcoll.json", &json_bytes, &final_path)?;
    evict_collision_disk_cache_with_limits(
        cache_dir,
        MAX_COLLISION_DISK_CACHE_ENTRIES,
        MAX_COLLISION_DISK_CACHE_BYTES,
        Some(&final_path),
    );
    Ok(final_path)
}

/// Reports live hit/miss counters and current disk footprint of persisted collision reports.
pub fn collision_disk_cache_stats(cache_dir: &Path) -> DiskCacheStats {
    let mut entry_count = 0usize;
    let mut total_bytes = 0u64;
    if let Ok(rd) = std::fs::read_dir(cache_dir) {
        for ent in rd.flatten() {
            let p = ent.path();
            if is_collision_cache_file(&p) {
                if let Ok(meta) = ent.metadata() {
                    entry_count += 1;
                    total_bytes = total_bytes.saturating_add(meta.len());
                }
            }
        }
    }
    DiskCacheStats {
        hits: COLLISION_DISK_CACHE_HITS.load(Ordering::Relaxed),
        misses: COLLISION_DISK_CACHE_MISSES.load(Ordering::Relaxed),
        entry_count,
        total_bytes_on_disk: total_bytes,
    }
}

// ============================================================================
// Persistent Content-Addressed SHA-256 `PartRebuild` Disk Cache
// ============================================================================

/// Lossless JSON-compatible wire encoding for [`TnpRegistry`] (avoids `serde_json` rejecting
/// struct keys in `HashMap<TnpFaceKey, _>` / `HashMap<TnpEdgeKey, _>`).
#[derive(Debug, Clone, Serialize, Deserialize)]
struct CachedTnpRegistry {
    face_id_to_key: Vec<(u32, TnpFaceKey)>,
    key_to_face_ids: Vec<(TnpFaceKey, Vec<u32>)>,
    edge_id_to_key: Vec<(u32, TnpEdgeKey)>,
    key_to_edge_ids: Vec<(TnpEdgeKey, Vec<u32>)>,
    #[serde(default)]
    split_ancestry: Vec<TnpSplitLink>,
    #[serde(default)]
    merge_ancestry: Vec<TnpMergeLink>,
    #[serde(default)]
    face_fingerprints: Vec<(TnpFaceKey, TnpGeometryFingerprint)>,
    #[serde(default)]
    edge_fingerprints: Vec<(TnpEdgeKey, TnpEdgeFingerprint)>,
    #[serde(default)]
    characteristic_length_mm: f64,
}

impl CachedTnpRegistry {
    fn from_registry(reg: &TnpRegistry) -> Self {
        let mut face_id_to_key: Vec<(u32, TnpFaceKey)> = reg
            .face_id_to_key
            .iter()
            .map(|(&id, k)| (id, k.clone()))
            .collect();
        face_id_to_key.sort_by_key(|a| a.0);

        let mut key_to_face_ids: Vec<(TnpFaceKey, Vec<u32>)> = reg
            .key_to_face_ids
            .iter()
            .map(|(k, v)| (k.clone(), v.clone()))
            .collect();
        key_to_face_ids.sort_by(|a, b| a.0.cmp(&b.0));

        let mut edge_id_to_key: Vec<(u32, TnpEdgeKey)> = reg
            .edge_id_to_key
            .iter()
            .map(|(&id, k)| (id, k.clone()))
            .collect();
        edge_id_to_key.sort_by_key(|a| a.0);

        let mut key_to_edge_ids: Vec<(TnpEdgeKey, Vec<u32>)> = reg
            .key_to_edge_ids
            .iter()
            .map(|(k, v)| (k.clone(), v.clone()))
            .collect();
        key_to_edge_ids.sort_by(|a, b| a.0.cmp(&b.0));

        let mut face_fingerprints: Vec<(TnpFaceKey, TnpGeometryFingerprint)> = reg
            .face_fingerprints
            .iter()
            .map(|(k, v)| (k.clone(), v.clone()))
            .collect();
        face_fingerprints.sort_by(|a, b| a.0.cmp(&b.0));

        let mut edge_fingerprints: Vec<(TnpEdgeKey, TnpEdgeFingerprint)> = reg
            .edge_fingerprints
            .iter()
            .map(|(k, v)| (k.clone(), v.clone()))
            .collect();
        edge_fingerprints.sort_by(|a, b| a.0.cmp(&b.0));

        Self {
            face_id_to_key,
            key_to_face_ids,
            edge_id_to_key,
            key_to_edge_ids,
            split_ancestry: reg.split_ancestry.clone(),
            merge_ancestry: reg.merge_ancestry.clone(),
            face_fingerprints,
            edge_fingerprints,
            characteristic_length_mm: reg.characteristic_length_mm,
        }
    }

    fn into_registry(self) -> TnpRegistry {
        TnpRegistry {
            face_id_to_key: self.face_id_to_key.into_iter().collect(),
            key_to_face_ids: self.key_to_face_ids.into_iter().collect(),
            edge_id_to_key: self.edge_id_to_key.into_iter().collect(),
            key_to_edge_ids: self.key_to_edge_ids.into_iter().collect(),
            split_ancestry: self.split_ancestry,
            merge_ancestry: self.merge_ancestry,
            face_fingerprints: self.face_fingerprints.into_iter().collect(),
            edge_fingerprints: self.edge_fingerprints.into_iter().collect(),
            characteristic_length_mm: self.characteristic_length_mm,
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
struct CachedPartRebuildMeta {
    schema_version: u32,
    deflection_mm: f64,
    brep_sha256: String,
    mesh_sha256: String,
    mass_props: MassProperties,
    #[serde(default)]
    resolved_parameters: BTreeMap<String, f64>,
    #[serde(default)]
    explicit_threads: Vec<DetectedThread>,
    #[serde(default)]
    detected_knurls: Vec<DetectedKnurl>,
    tnp_registry: CachedTnpRegistry,
    #[serde(default)]
    ref_planes: Vec<ResolvedRefPlane>,
    #[serde(default)]
    reference_geometry: Vec<RefGeometry>,
    #[serde(default)]
    diagnostics: Vec<FeatureDiagnostic>,
    #[serde(default)]
    sketch_reports: Vec<(FeatureId, SolveReport)>,
    #[serde(default)]
    feature_timings: Vec<FeatureTiming>,
    #[serde(default)]
    geometry_audit: Option<GeometryAuditReport>,
    #[serde(default)]
    last_operation_quality: Option<OperationQualityReport>,
    #[serde(default)]
    last_heal_report: Option<DeepHealReport>,
    #[serde(default)]
    step_import_reports: Vec<(FeatureId, StepImportEvaluationReport)>,
    #[serde(default)]
    surface_continuity_reports: BTreeMap<FeatureId, SurfaceSeamContinuityReport>,
    #[serde(default)]
    last_face_count: usize,
    #[serde(default)]
    last_edge_count: usize,
}

/// Complete, integrity-verified `PartDocument::rebuild` payload loaded from persistent disk cache
/// (`<cache_dir>/<sha256>.pbrep` + `<sha256>.pmesh.gz` + `<sha256>.pmeta.json`).
pub struct CachedPartRebuildEntry {
    pub solid: BrepSolid,
    pub mesh: RenderMesh,
    pub mass_props: MassProperties,
    pub resolved_parameters: BTreeMap<String, f64>,
    pub explicit_threads: Vec<DetectedThread>,
    pub detected_knurls: Vec<DetectedKnurl>,
    pub tnp_registry: TnpRegistry,
    pub ref_planes: Vec<ResolvedRefPlane>,
    pub reference_geometry: Vec<RefGeometry>,
    pub diagnostics: Vec<FeatureDiagnostic>,
    pub sketch_reports: HashMap<FeatureId, SolveReport>,
    pub feature_timings: Vec<FeatureTiming>,
    pub geometry_audit: Option<GeometryAuditReport>,
    pub last_operation_quality: Option<OperationQualityReport>,
    pub last_heal_report: Option<DeepHealReport>,
    pub step_import_reports: HashMap<FeatureId, StepImportEvaluationReport>,
    pub surface_continuity_reports: BTreeMap<FeatureId, SurfaceSeamContinuityReport>,
    pub last_face_count: usize,
    pub last_edge_count: usize,
}

/// Borrowed payload passed to [`store_cached_part_rebuild`] to persist a clean `PartDocument` build
/// atomically without cloning the OCCT `BrepSolid`.
pub struct PartRebuildCachePayload<'a> {
    pub solid: &'a BrepSolid,
    pub mesh: &'a RenderMesh,
    pub mass_props: MassProperties,
    pub resolved_parameters: &'a HashMap<String, f64>,
    pub explicit_threads: &'a [DetectedThread],
    pub detected_knurls: &'a [DetectedKnurl],
    pub tnp_registry: &'a TnpRegistry,
    pub ref_planes: &'a [ResolvedRefPlane],
    pub reference_geometry: &'a [RefGeometry],
    pub diagnostics: &'a [FeatureDiagnostic],
    pub sketch_reports: &'a HashMap<FeatureId, SolveReport>,
    pub feature_timings: &'a [FeatureTiming],
    pub geometry_audit: Option<&'a GeometryAuditReport>,
    pub last_operation_quality: Option<&'a OperationQualityReport>,
    pub last_heal_report: Option<&'a DeepHealReport>,
    pub step_import_reports: &'a HashMap<FeatureId, StepImportEvaluationReport>,
    pub surface_continuity_reports: &'a BTreeMap<FeatureId, SurfaceSeamContinuityReport>,
    pub last_face_count: usize,
    pub last_edge_count: usize,
}

/// Returns the default persistent `PartRebuild` disk cache directory (`~/.hainbuch-cad/part_cache`,
/// respecting `HAINBUCH_PART_CACHE_DIR`, `HAINBUCH_BREP_CACHE_DIR`, or `HAINBUCH_MESH_CACHE_DIR`).
pub fn default_part_rebuild_cache_dir() -> PathBuf {
    if let Ok(custom) = std::env::var("HAINBUCH_PART_CACHE_DIR") {
        if !custom.trim().is_empty() {
            return PathBuf::from(custom);
        }
    }
    if let Ok(custom_brep) = std::env::var("HAINBUCH_BREP_CACHE_DIR") {
        if !custom_brep.trim().is_empty() {
            return PathBuf::from(custom_brep).join("part_rebuild");
        }
    }
    if let Ok(custom_mesh) = std::env::var("HAINBUCH_MESH_CACHE_DIR") {
        if !custom_mesh.trim().is_empty() {
            return PathBuf::from(custom_mesh).join("part_rebuild");
        }
    }
    if let Ok(home) = std::env::var("HOME").or_else(|_| std::env::var("USERPROFILE")) {
        return PathBuf::from(home).join(".hainbuch-cad").join("part_cache");
    }
    std::env::temp_dir().join("hainbuch_cad_part_cache")
}

/// Returns the sanitized `(brep_path, mesh_gz_path, meta_path)` triplet inside `cache_dir`
/// for a 64-hex SHA-256 `PartRebuild` cache key.
pub fn part_rebuild_cache_file_paths(
    cache_dir: &Path,
    cache_key_hex: &str,
) -> (PathBuf, PathBuf, PathBuf) {
    let clean = sanitize_hex_key(cache_key_hex);
    (
        cache_dir.join(format!("{clean}.pbrep")),
        cache_dir.join(format!("{clean}.pmesh.gz")),
        cache_dir.join(format!("{clean}.pmeta.json")),
    )
}

fn is_part_rebuild_meta_file(path: &Path) -> bool {
    path.file_name()
        .and_then(|n| n.to_str())
        .is_some_and(|name| !name.starts_with('.') && name.ends_with(".pmeta.json"))
}

fn part_rebuild_companions_for_meta(meta_path: &Path) -> Option<(PathBuf, PathBuf)> {
    let name = meta_path.file_name()?.to_str()?;
    let stem = name.strip_suffix(".pmeta.json")?;
    Some((
        meta_path.with_file_name(format!("{stem}.pbrep")),
        meta_path.with_file_name(format!("{stem}.pmesh.gz")),
    ))
}

fn purge_part_rebuild_triplet(brep_path: &Path, mesh_path: &Path, meta_path: &Path) {
    let _ = std::fs::remove_file(meta_path);
    let _ = std::fs::remove_file(brep_path);
    let _ = std::fs::remove_file(mesh_path);
}

struct PartRebuildEvictionCandidate {
    mtime: std::time::SystemTime,
    triplet_bytes: u64,
    meta_path: PathBuf,
    companions: Option<(PathBuf, PathBuf)>,
}

fn evict_part_rebuild_disk_cache_with_limits(
    cache_dir: &Path,
    max_entries: usize,
    max_bytes: u64,
    protect_meta_path: Option<&Path>,
) {
    let Ok(rd) = std::fs::read_dir(cache_dir) else {
        return;
    };
    let mut entries: Vec<PartRebuildEvictionCandidate> = Vec::new();
    let mut total_bytes = 0u64;
    for ent in rd.flatten() {
        let p = ent.path();
        if !is_part_rebuild_meta_file(&p) {
            continue;
        }
        if let Ok(meta) = ent.metadata() {
            let mut triplet_bytes = meta.len();
            let companions = part_rebuild_companions_for_meta(&p);
            if let Some((ref bp, ref mp)) = companions {
                if let Ok(bm) = std::fs::metadata(bp) {
                    triplet_bytes = triplet_bytes.saturating_add(bm.len());
                }
                if let Ok(mm) = std::fs::metadata(mp) {
                    triplet_bytes = triplet_bytes.saturating_add(mm.len());
                }
            }
            let mtime = meta.modified().unwrap_or(std::time::UNIX_EPOCH);
            total_bytes = total_bytes.saturating_add(triplet_bytes);
            entries.push(PartRebuildEvictionCandidate {
                mtime,
                triplet_bytes,
                meta_path: p,
                companions,
            });
        }
    }
    if entries.len() <= max_entries && total_bytes <= max_bytes {
        return;
    }
    entries.sort_by(|a, b| {
        a.mtime
            .cmp(&b.mtime)
            .then_with(|| a.meta_path.cmp(&b.meta_path))
    });
    let mut rem_count = entries.len();
    for cand in entries {
        if rem_count <= max_entries && total_bytes <= max_bytes {
            break;
        }
        if protect_meta_path.is_some_and(|prot| prot == cand.meta_path.as_path()) {
            continue;
        }
        if let Some((bp, mp)) = cand.companions {
            let _ = std::fs::remove_file(bp);
            let _ = std::fs::remove_file(mp);
        }
        if std::fs::remove_file(&cand.meta_path).is_ok() {
            rem_count = rem_count.saturating_sub(1);
            total_bytes = total_bytes.saturating_sub(cand.triplet_bytes);
        }
    }
}

/// Looks up a previously persisted content-addressed `PartRebuild` entry on disk.
///
/// Integrity & corruption resilience:
/// - Verifies metadata schema version, deflection, finite `MassProperties`, zero error diagnostics,
///   exact SHA-256 of `.pmesh.gz` bytes + valid `RenderMesh`, and exact SHA-256 of `.pbrep` bytes
///   BEFORE invoking OpenCASCADE `BrepSolid::import_brep`.
/// - On ANY miss, SHA-256 mismatch, truncated file, corrupt JSON/gzip, or OCCT import error,
///   purges all 3 companion files and returns `None` (fail-open fallback to full rebuild).
pub fn load_cached_part_rebuild(
    cache_dir: &Path,
    cache_key_hex: &str,
    linear_deflection: f64,
) -> Option<CachedPartRebuildEntry> {
    if is_disk_cache_disabled() || !linear_deflection.is_finite() || linear_deflection <= 0.0 {
        return None;
    }
    let clean = sanitize_hex_key(cache_key_hex);
    if clean.len() < 16 {
        return None;
    }
    let (brep_path, mesh_path, meta_path) = part_rebuild_cache_file_paths(cache_dir, &clean);
    let Some(meta_bytes) = read_file_bytes_capped(&meta_path, MAX_PART_META_FILE_BYTES) else {
        if meta_path.exists() {
            purge_part_rebuild_triplet(&brep_path, &mesh_path, &meta_path);
        }
        PART_REBUILD_DISK_CACHE_MISSES.fetch_add(1, Ordering::Relaxed);
        return None;
    };
    let meta = match serde_json::from_slice::<CachedPartRebuildMeta>(&meta_bytes) {
        Ok(m)
            if m.schema_version == PART_REBUILD_CACHE_SCHEMA_VERSION
                && m.deflection_mm.is_finite()
                && m.deflection_mm > 0.0
                && (m.deflection_mm - linear_deflection).abs() <= 1e-9
                && m.brep_sha256.len() == 64
                && m.brep_sha256.chars().all(|c| c.is_ascii_hexdigit())
                && m.mesh_sha256.len() == 64
                && m.mesh_sha256.chars().all(|c| c.is_ascii_hexdigit())
                && is_valid_brep_mass_props(&m.mass_props)
                && !m.diagnostics.iter().any(|d| d.severity == Severity::Error) =>
        {
            m
        }
        _ => {
            purge_part_rebuild_triplet(&brep_path, &mesh_path, &meta_path);
            PART_REBUILD_DISK_CACHE_MISSES.fetch_add(1, Ordering::Relaxed);
            return None;
        }
    };

    let Some(mesh_gz_bytes) = read_file_bytes_capped(&mesh_path, MAX_BREP_CACHE_FILE_BYTES) else {
        purge_part_rebuild_triplet(&brep_path, &mesh_path, &meta_path);
        PART_REBUILD_DISK_CACHE_MISSES.fetch_add(1, Ordering::Relaxed);
        return None;
    };
    if mesh_gz_bytes.is_empty()
        || !sha256_hex(&mesh_gz_bytes).eq_ignore_ascii_case(&meta.mesh_sha256)
    {
        purge_part_rebuild_triplet(&brep_path, &mesh_path, &meta_path);
        PART_REBUILD_DISK_CACHE_MISSES.fetch_add(1, Ordering::Relaxed);
        return None;
    }
    let decoder = GzDecoder::new(mesh_gz_bytes.as_slice());
    let mut limited = decoder.take(MAX_DECOMPRESSED_CACHE_BYTES + 1);
    let mut mesh_raw = Vec::new();
    let mesh_read_ok = limited.read_to_end(&mut mesh_raw).is_ok()
        && mesh_raw.len() as u64 <= MAX_DECOMPRESSED_CACHE_BYTES;
    if !mesh_read_ok {
        purge_part_rebuild_triplet(&brep_path, &mesh_path, &meta_path);
        PART_REBUILD_DISK_CACHE_MISSES.fetch_add(1, Ordering::Relaxed);
        return None;
    }
    let _cached_mesh = match serde_json::from_slice::<RenderMesh>(&mesh_raw) {
        Ok(m) if is_valid_mesh_and_mass_props(&m, &meta.mass_props) => m,
        _ => {
            purge_part_rebuild_triplet(&brep_path, &mesh_path, &meta_path);
            PART_REBUILD_DISK_CACHE_MISSES.fetch_add(1, Ordering::Relaxed);
            return None;
        }
    };

    let Some(brep_bytes) = read_file_bytes_capped(&brep_path, MAX_BREP_CACHE_FILE_BYTES) else {
        purge_part_rebuild_triplet(&brep_path, &mesh_path, &meta_path);
        PART_REBUILD_DISK_CACHE_MISSES.fetch_add(1, Ordering::Relaxed);
        return None;
    };
    if brep_bytes.is_empty() || !sha256_hex(&brep_bytes).eq_ignore_ascii_case(&meta.brep_sha256) {
        purge_part_rebuild_triplet(&brep_path, &mesh_path, &meta_path);
        PART_REBUILD_DISK_CACHE_MISSES.fetch_add(1, Ordering::Relaxed);
        return None;
    }
    let solid = match BrepSolid::import_brep(&brep_path) {
        Ok(s) => s,
        Err(_) => {
            purge_part_rebuild_triplet(&brep_path, &mesh_path, &meta_path);
            PART_REBUILD_DISK_CACHE_MISSES.fetch_add(1, Ordering::Relaxed);
            return None;
        }
    };

    // Re-tessellate the imported `BrepSolid` live in-process (reusing embedded OCCT
    // `Poly_Triangulation` from `.pbrep`) so `hainbuch-kernel` mints a genuine, unforgeable
    // `TessellationProvenance` entry bound to `(solid_uid, canonical_brep_sha256, mesh_sha256)`.
    // Never grant authoritative provenance to an unverified deserialized mesh from disk.
    let live_mesh = match solid.tessellate_authoritative(linear_deflection, 0.25) {
        Ok(auth) => auth.into_parts().0,
        Err(_) => solid.tessellate(linear_deflection, 0.25),
    };
    if !is_valid_mesh_and_mass_props(&live_mesh, &meta.mass_props) {
        PART_REBUILD_DISK_CACHE_MISSES.fetch_add(1, Ordering::Relaxed);
        return None;
    }

    PART_REBUILD_DISK_CACHE_HITS.fetch_add(1, Ordering::Relaxed);
    Some(CachedPartRebuildEntry {
        solid,
        mesh: live_mesh,
        mass_props: meta.mass_props,
        resolved_parameters: meta.resolved_parameters,
        explicit_threads: meta.explicit_threads,
        detected_knurls: meta.detected_knurls,
        tnp_registry: meta.tnp_registry.into_registry(),
        ref_planes: meta.ref_planes,
        reference_geometry: meta.reference_geometry,
        diagnostics: meta.diagnostics,
        sketch_reports: meta.sketch_reports.into_iter().collect(),
        feature_timings: meta.feature_timings,
        geometry_audit: meta.geometry_audit,
        last_operation_quality: meta.last_operation_quality,
        last_heal_report: meta.last_heal_report,
        step_import_reports: meta.step_import_reports.into_iter().collect(),
        surface_continuity_reports: meta.surface_continuity_reports,
        last_face_count: meta.last_face_count,
        last_edge_count: meta.last_edge_count,
    })
}

/// Atomically persists a clean, error-free `PartDocument::rebuild` result (`BrepSolid`, gzipped
/// `RenderMesh`, and full metadata + TNP registry) under `cache_dir` using exclusive temp files
/// + atomic rename and bounded LRU eviction.
pub fn store_cached_part_rebuild(
    cache_dir: &Path,
    cache_key_hex: &str,
    linear_deflection: f64,
    payload: &PartRebuildCachePayload<'_>,
) -> Result<PathBuf, String> {
    if is_disk_cache_disabled() {
        return Err("disk cache disabled via environment".into());
    }
    if !linear_deflection.is_finite() || linear_deflection <= 0.0 {
        return Err("invalid non-positive or non-finite linear_deflection".into());
    }
    if payload
        .diagnostics
        .iter()
        .any(|d| d.severity == Severity::Error)
    {
        return Err("refusing to cache PartRebuild with error diagnostics".into());
    }
    if !is_valid_brep_mass_props(&payload.mass_props)
        || !is_valid_mesh_and_mass_props(payload.mesh, &payload.mass_props)
    {
        return Err("refusing to cache empty, zero-volume, or corrupt PartRebuild payload".into());
    }
    let clean = sanitize_hex_key(cache_key_hex);
    if clean.len() < 16 {
        return Err("invalid part rebuild cache key".into());
    }
    std::fs::create_dir_all(cache_dir).map_err(|e| format!("create_dir_all failed: {e}"))?;
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        let _ = std::fs::set_permissions(cache_dir, std::fs::Permissions::from_mode(0o700));
    }
    let (brep_path, mesh_path, meta_path) = part_rebuild_cache_file_paths(cache_dir, &clean);

    // 1. Export OCCT B-Rep atomically via exclusive temp file + rename
    let (tmp_brep_path, tmp_brep_file) = create_exclusive_temp_file(cache_dir, &clean, "pbrep")?;
    drop(tmp_brep_file);
    if let Err(e) = payload.solid.export_brep(&tmp_brep_path) {
        let _ = std::fs::remove_file(&tmp_brep_path);
        return Err(format!("export_brep failed: {e}"));
    }
    let Some(brep_bytes) = read_file_bytes_capped(&tmp_brep_path, MAX_BREP_CACHE_FILE_BYTES) else {
        let _ = std::fs::remove_file(&tmp_brep_path);
        return Err("exported .pbrep exceeded size budget or could not be read back".into());
    };
    if brep_bytes.is_empty() {
        let _ = std::fs::remove_file(&tmp_brep_path);
        return Err("exported .pbrep is empty".into());
    }
    let brep_sha256 = sha256_hex(&brep_bytes);
    atomic_rename_replace(&tmp_brep_path, &brep_path)?;

    // 2. Serialize & gzip companion RenderMesh atomically
    let mesh_json =
        serde_json::to_vec(payload.mesh).map_err(|e| format!("mesh serialize failed: {e}"))?;
    let mut gz_encoder = GzEncoder::new(Vec::new(), Compression::fast());
    gz_encoder
        .write_all(&mesh_json)
        .map_err(|e| format!("mesh gzip write failed: {e}"))?;
    let mesh_gz_bytes = gz_encoder
        .finish()
        .map_err(|e| format!("mesh gzip finish failed: {e}"))?;
    if mesh_gz_bytes.is_empty() || mesh_gz_bytes.len() as u64 > MAX_BREP_CACHE_FILE_BYTES {
        let _ = std::fs::remove_file(&brep_path);
        return Err("compressed .pmesh.gz empty or exceeded size budget".into());
    }
    let mesh_sha256 = sha256_hex(&mesh_gz_bytes);
    if let Err(e) =
        write_bytes_atomically(cache_dir, &clean, "pmesh.gz", &mesh_gz_bytes, &mesh_path)
    {
        let _ = std::fs::remove_file(&brep_path);
        return Err(e);
    }

    // 3. Commit metadata JSON LAST so readers never observe metadata before .pbrep + .pmesh.gz exist
    let resolved_parameters: BTreeMap<String, f64> = payload
        .resolved_parameters
        .iter()
        .map(|(k, &v)| (k.clone(), v))
        .collect();
    let mut sketch_reports: Vec<(FeatureId, SolveReport)> = payload
        .sketch_reports
        .iter()
        .map(|(&id, rep)| (id, rep.clone()))
        .collect();
    sketch_reports.sort_by_key(|(id, _)| *id);
    let mut step_import_reports: Vec<(FeatureId, StepImportEvaluationReport)> = payload
        .step_import_reports
        .iter()
        .map(|(&id, rep)| (id, rep.clone()))
        .collect();
    step_import_reports.sort_by_key(|(id, _)| *id);

    let meta = CachedPartRebuildMeta {
        schema_version: PART_REBUILD_CACHE_SCHEMA_VERSION,
        deflection_mm: linear_deflection,
        brep_sha256,
        mesh_sha256,
        mass_props: payload.mass_props,
        resolved_parameters,
        explicit_threads: payload.explicit_threads.to_vec(),
        detected_knurls: payload.detected_knurls.to_vec(),
        tnp_registry: CachedTnpRegistry::from_registry(payload.tnp_registry),
        ref_planes: payload.ref_planes.to_vec(),
        reference_geometry: payload.reference_geometry.to_vec(),
        diagnostics: payload.diagnostics.to_vec(),
        sketch_reports,
        feature_timings: payload.feature_timings.to_vec(),
        geometry_audit: payload.geometry_audit.cloned(),
        last_operation_quality: payload.last_operation_quality.cloned(),
        last_heal_report: payload.last_heal_report.cloned(),
        step_import_reports,
        surface_continuity_reports: payload.surface_continuity_reports.clone(),
        last_face_count: payload.last_face_count,
        last_edge_count: payload.last_edge_count,
    };
    let meta_json =
        serde_json::to_vec(&meta).map_err(|e| format!("part meta serialize failed: {e}"))?;
    if meta_json.len() as u64 > MAX_PART_META_FILE_BYTES {
        purge_part_rebuild_triplet(&brep_path, &mesh_path, &meta_path);
        return Err("part rebuild metadata exceeded size budget".into());
    }
    if let Err(e) = write_bytes_atomically(cache_dir, &clean, "pmeta.json", &meta_json, &meta_path)
    {
        purge_part_rebuild_triplet(&brep_path, &mesh_path, &meta_path);
        return Err(e);
    }

    evict_part_rebuild_disk_cache_with_limits(
        cache_dir,
        MAX_PART_REBUILD_CACHE_ENTRIES,
        MAX_PART_REBUILD_CACHE_BYTES,
        Some(&meta_path),
    );
    Ok(meta_path)
}

/// Reports live hit/miss counters and current disk footprint of persisted `PartRebuild` entries.
pub fn part_rebuild_disk_cache_stats(cache_dir: &Path) -> DiskCacheStats {
    let mut entry_count = 0usize;
    let mut total_bytes = 0u64;
    if let Ok(rd) = std::fs::read_dir(cache_dir) {
        for ent in rd.flatten() {
            let p = ent.path();
            if is_part_rebuild_meta_file(&p) {
                if let Ok(meta) = ent.metadata() {
                    entry_count += 1;
                    total_bytes = total_bytes.saturating_add(meta.len());
                    if let Some((bp, mp)) = part_rebuild_companions_for_meta(&p) {
                        if let Ok(bm) = std::fs::metadata(bp) {
                            total_bytes = total_bytes.saturating_add(bm.len());
                        }
                        if let Ok(mm) = std::fs::metadata(mp) {
                            total_bytes = total_bytes.saturating_add(mm.len());
                        }
                    }
                }
            }
        }
    }
    DiskCacheStats {
        hits: PART_REBUILD_DISK_CACHE_HITS.load(Ordering::Relaxed),
        misses: PART_REBUILD_DISK_CACHE_MISSES.load(Ordering::Relaxed),
        entry_count,
        total_bytes_on_disk: total_bytes,
    }
}

/// Removes all `.pmeta.json`, `.pbrep`, `.pmesh.gz`, and stray temp files in `cache_dir`,
/// returning the number of removed `PartRebuild` entries.
pub fn clear_part_rebuild_disk_cache(cache_dir: &Path) -> usize {
    let mut removed = 0usize;
    if let Ok(rd) = std::fs::read_dir(cache_dir) {
        for ent in rd.flatten() {
            let p = ent.path();
            if is_part_rebuild_meta_file(&p) {
                if std::fs::remove_file(&p).is_ok() {
                    removed += 1;
                }
            } else if let Some(name) = p.file_name().and_then(|n| n.to_str()) {
                if name.ends_with(".pbrep")
                    || name.ends_with(".pmesh.gz")
                    || name.starts_with(".tmp.")
                {
                    let _ = std::fs::remove_file(&p);
                }
            }
        }
    }
    removed
}

#[cfg(test)]
mod tests {
    use super::*;
    use hainbuch_kernel::BrepSolid;

    #[test]
    fn disk_mesh_cache_roundtrips_gzipped_mesh_and_mass_props_atomically() {
        let dir =
            std::env::temp_dir().join(format!("hainbuch_disk_cache_test_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);

        let solid = BrepSolid::make_box([50.0, 30.0, 20.0], [0.0, 0.0, 0.0]).unwrap();
        let mp = solid.mass_properties();
        let mesh = solid.tessellate(0.25, 0.3);

        assert!(load_cached_mesh_entry(&dir, "box_50x30x20", 0.25).is_none());
        store_cached_mesh_entry(&dir, "box_50x30x20", 0.25, mp, &mesh).expect("store cache");

        let hit = load_cached_mesh_entry(&dir, "box_50x30x20", 0.25).expect("cache hit");
        assert_eq!(hit.mesh.positions.len(), mesh.positions.len());
        assert_eq!(hit.mesh.indices.len(), mesh.indices.len());
        assert!((hit.mass_props.volume_mm3 - 30_000.0).abs() < 1e-2);

        let stats = disk_cache_stats(&dir);
        assert_eq!(stats.entry_count, 1);
        assert!(stats.total_bytes_on_disk > 0);
        assert_eq!(clear_disk_cache(&dir), 1);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn disk_mesh_cache_rejects_empty_or_corrupt_entries_and_purges_bad_files() {
        let dir = std::env::temp_dir().join(format!(
            "hainbuch_disk_cache_corrupt_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&dir);

        // 1. Empty mesh must be rejected upfront on store
        let empty_mesh = RenderMesh::default();
        let solid = BrepSolid::make_box([10.0, 10.0, 10.0], [0.0; 3]).unwrap();
        let mp = solid.mass_properties();
        assert!(store_cached_mesh_entry(&dir, "empty_bad", 0.25, mp, &empty_mesh).is_err());

        // 2. Store a valid mesh, then corrupt its out-of-bounds triangle index on disk -> load must delete & miss
        let mut bad_mesh = solid.tessellate(0.25, 0.3);
        let saved_path =
            store_cached_mesh_entry(&dir, "corrupt_idx", 0.25, mp, &bad_mesh).expect("store ok");
        assert!(saved_path.exists());

        bad_mesh.indices[0] = 999_999;
        let corrupt_entry = CachedMeshEntry {
            schema_version: CACHE_SCHEMA_VERSION,
            deflection_mm: 0.25,
            mass_props: mp,
            mesh: bad_mesh,
            diagnostics: Vec::new(),
        };
        let f = std::fs::File::create(&saved_path).unwrap();
        let mut enc = GzEncoder::new(f, Compression::fast());
        enc.write_all(&serde_json::to_vec(&corrupt_entry).unwrap())
            .unwrap();
        enc.finish().unwrap();

        assert!(
            load_cached_mesh_entry(&dir, "corrupt_idx", 0.25).is_none(),
            "Corrupt out-of-bounds mesh index must fail validation"
        );
        assert!(
            !saved_path.exists(),
            "Corrupt .hmesh.gz file must be deleted on validation failure"
        );
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn disk_mesh_cache_evicts_oldest_entries_and_separates_angular_deflection() {
        let k1 = compute_disk_cache_key_with_angular("part_fp", 0.25, 0.25);
        let k2 = compute_disk_cache_key_with_angular("part_fp", 0.25, 0.50);
        assert_ne!(k1, k2);
        assert_eq!(k1, compute_disk_cache_key("part_fp", 0.25));

        let dir =
            std::env::temp_dir().join(format!("hainbuch_disk_cache_evict_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        let solid = BrepSolid::make_box([12.0, 12.0, 12.0], [0.0; 3]).unwrap();
        let mp = solid.mass_properties();
        let mesh = solid.tessellate(0.3, 0.25);

        for i in 0..5 {
            store_cached_mesh_entry(&dir, &format!("evict_item_{i}"), 0.3, mp, &mesh).unwrap();
        }
        assert_eq!(disk_cache_stats(&dir).entry_count, 5);

        evict_disk_cache_with_limits(&dir, 2, u64::MAX, None);
        assert_eq!(disk_cache_stats(&dir).entry_count, 2);

        evict_disk_cache_with_limits(&dir, 10, 1, None);
        assert_eq!(disk_cache_stats(&dir).entry_count, 0);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn brep_disk_cache_roundtrips_corrupt_purges_and_evicts_cleanly() {
        let dir = std::env::temp_dir().join(format!(
            "hainbuch_brep_disk_cache_test_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&dir);

        let solid = BrepSolid::make_box([40.0, 25.0, 15.0], [0.0, 0.0, 0.0]).unwrap();
        let mp = solid.mass_properties();

        assert!(load_cached_brep_entry(&dir, "box_40x25x15").is_none());
        let saved =
            store_cached_brep_entry(&dir, "box_40x25x15", &solid, mp, vec!["info note".into()])
                .expect("store brep cache");
        assert!(saved.is_file());

        let hit = load_cached_brep_entry(&dir, "box_40x25x15").expect("brep cache hit");
        let reimp_mp = hit.solid.mass_properties();
        assert!((reimp_mp.volume_mm3 - 15_000.0).abs() < 1e-2);
        assert!((hit.mass_props.volume_mm3 - mp.volume_mm3).abs() < 1e-6);
        assert_eq!(hit.diagnostics, vec!["info note".to_string()]);

        // Corrupt `.brep` file -> must fail SHA-256 check, purge pair, and return None
        std::fs::write(&saved, b"CORRUPT_BREP_PAYLOAD_XYZ").expect("corrupt brep");
        assert!(load_cached_brep_entry(&dir, "box_40x25x15").is_none());
        assert!(!saved.exists(), "corrupt .brep must be purged");

        // Eviction test
        for i in 0..4 {
            store_cached_brep_entry(&dir, &format!("brep_evict_{i}"), &solid, mp, Vec::new())
                .unwrap();
        }
        assert_eq!(brep_disk_cache_stats(&dir).entry_count, 4);
        evict_brep_disk_cache_with_limits(&dir, 2, u64::MAX, None);
        assert_eq!(brep_disk_cache_stats(&dir).entry_count, 2);
        assert_eq!(clear_brep_disk_cache(&dir), 2);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn part_rebuild_disk_cache_roundtrips_tnp_purges_corrupt_and_evicts() {
        let dir = std::env::temp_dir().join(format!(
            "hainbuch_part_rebuild_cache_test_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&dir);

        let solid = BrepSolid::make_box([30.0, 20.0, 10.0], [0.0, 0.0, 0.0]).unwrap();
        let mp = solid.mass_properties();
        let mesh = solid.tessellate(0.25, 0.25);
        let mut tnp = TnpRegistry::from_generated_solid(1, &solid);
        tnp.populate_fingerprints_from_mesh(&mesh, &solid);
        let key = sha256_hex(b"part_rebuild_unit_test_key_v1");

        let mut params = HashMap::new();
        params.insert("W".to_string(), 30.0);
        let sketch_reports = HashMap::new();
        let step_reports = HashMap::new();
        let surf_reports = BTreeMap::new();
        let payload = PartRebuildCachePayload {
            solid: &solid,
            mesh: &mesh,
            mass_props: mp,
            resolved_parameters: &params,
            explicit_threads: &[],
            detected_knurls: &[],
            tnp_registry: &tnp,
            ref_planes: &[],
            reference_geometry: &[],
            diagnostics: &[],
            sketch_reports: &sketch_reports,
            feature_timings: &[],
            geometry_audit: None,
            last_operation_quality: None,
            last_heal_report: None,
            step_import_reports: &step_reports,
            surface_continuity_reports: &surf_reports,
            last_face_count: mp.num_faces as usize,
            last_edge_count: mp.num_edges as usize,
        };

        assert!(load_cached_part_rebuild(&dir, &key, 0.25).is_none());
        let saved_meta =
            store_cached_part_rebuild(&dir, &key, 0.25, &payload).expect("store part rebuild");
        assert!(saved_meta.is_file());

        // Error diagnostics must be refused upfront
        let err_diag = [FeatureDiagnostic::error(
            1,
            crate::eval::DiagCode::InvalidParameter,
            "bad",
        )];
        let bad_payload = PartRebuildCachePayload {
            diagnostics: &err_diag,
            ..payload
        };
        assert!(store_cached_part_rebuild(&dir, &key, 0.25, &bad_payload).is_err());

        // Exact hit + lossless TNP roundtrip + live authoritative tessellation provenance
        let hit = load_cached_part_rebuild(&dir, &key, 0.25).expect("part rebuild hit");
        assert!((hit.mass_props.volume_mm3 - 6_000.0).abs() < 1e-2);
        assert_eq!(hit.mesh.positions.len(), mesh.positions.len());
        assert_eq!(hit.mesh.indices.len(), mesh.indices.len());
        assert!(
            hit.solid
                .lookup_authoritative_tessellation_provenance(&hit.mesh)
                .is_some(),
            "disk-cache hit MUST carry live authoritative tessellation provenance"
        );
        assert_eq!(hit.tnp_registry.face_id_to_key, tnp.face_id_to_key);
        assert_eq!(hit.tnp_registry.edge_id_to_key, tnp.edge_id_to_key);
        assert_eq!(
            hit.tnp_registry.face_fingerprints.len(),
            tnp.face_fingerprints.len()
        );
        assert_eq!(hit.resolved_parameters.get("W").copied(), Some(30.0));

        // Corrupt `.pbrep` -> SHA-256 mismatch must purge all 3 files & return None
        let (brep_path, mesh_path, meta_path) = part_rebuild_cache_file_paths(&dir, &key);
        std::fs::write(&brep_path, b"CORRUPTED_PART_BREP").expect("corrupt pbrep");
        assert!(load_cached_part_rebuild(&dir, &key, 0.25).is_none());
        assert!(!brep_path.exists());
        assert!(!mesh_path.exists());
        assert!(!meta_path.exists());

        // Bounded eviction
        for i in 0..4 {
            let k = sha256_hex(format!("part_evict_{i}").as_bytes());
            store_cached_part_rebuild(&dir, &k, 0.25, &payload).expect("store evict");
        }
        assert_eq!(part_rebuild_disk_cache_stats(&dir).entry_count, 4);
        evict_part_rebuild_disk_cache_with_limits(&dir, 2, u64::MAX, None);
        assert_eq!(part_rebuild_disk_cache_stats(&dir).entry_count, 2);
        assert_eq!(clear_part_rebuild_disk_cache(&dir), 2);
        let _ = std::fs::remove_dir_all(&dir);
    }
}
