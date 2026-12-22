//! Persistent Content-Addressable SHA-256 Disk Cache for Tessellated B-Rep Meshes & Mass Properties.
//!
//! Enables instant Large-Design-Review (LDR / Lightweight) assembly reloads: once a part or
//! external `.step` component has been rebuilt and tessellated at a given deflection, its
//! gzip-compressed `RenderMesh` + `MassProperties` are atomically stored under a SHA-256 content
//! hash so subsequent reloads bypass OCCT B-Rep evaluation and STEP parsing completely.

use crate::drawing::sha256_hex;
use flate2::read::GzDecoder;
use flate2::write::GzEncoder;
use flate2::Compression;
use hainbuch_kernel::{MassProperties, RenderMesh};
use serde::{Deserialize, Serialize};
use std::io::{Read, Write};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};

const CACHE_SCHEMA_VERSION: u32 = 3;
const MAX_DECOMPRESSED_CACHE_BYTES: u64 = 64 * 1024 * 1024; // 64 MiB safety cap
const DEFAULT_ANGULAR_DEFLECTION_RAD: f64 = 0.25;
pub const MAX_DISK_CACHE_ENTRIES: usize = 256;
pub const MAX_DISK_CACHE_BYTES: u64 = 512 * 1024 * 1024; // 512 MiB disk budget

static DISK_CACHE_HITS: AtomicU64 = AtomicU64::new(0);
static DISK_CACHE_MISSES: AtomicU64 = AtomicU64::new(0);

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
}
