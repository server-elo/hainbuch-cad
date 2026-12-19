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

const CACHE_SCHEMA_VERSION: u32 = 1;
const MAX_DECOMPRESSED_CACHE_BYTES: u64 = 64 * 1024 * 1024; // 64 MiB safety cap

static DISK_CACHE_HITS: AtomicU64 = AtomicU64::new(0);
static DISK_CACHE_MISSES: AtomicU64 = AtomicU64::new(0);

/// Versioned payload persisted to `<cache_dir>/<sha256>.hmesh.gz`.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CachedMeshEntry {
    pub schema_version: u32,
    pub deflection_mm: f64,
    pub mass_props: MassProperties,
    pub mesh: RenderMesh,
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
    let mut payload = Vec::with_capacity(source_fingerprint.len() + 32);
    payload.extend_from_slice(b"HAINBUCH_MESH_CACHE_V1|");
    payload.extend_from_slice(source_fingerprint.as_bytes());
    payload.push(b'|');
    payload.extend_from_slice(&linear_deflection.to_bits().to_le_bytes());
    sha256_hex(&payload)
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
    if limited.read_to_end(&mut raw).is_err() || raw.len() as u64 > MAX_DECOMPRESSED_CACHE_BYTES {
        DISK_CACHE_MISSES.fetch_add(1, Ordering::Relaxed);
        return None;
    }
    match serde_json::from_slice::<CachedMeshEntry>(&raw) {
        Ok(entry) if entry.schema_version == CACHE_SCHEMA_VERSION => {
            DISK_CACHE_HITS.fetch_add(1, Ordering::Relaxed);
            Some(entry)
        }
        _ => {
            DISK_CACHE_MISSES.fetch_add(1, Ordering::Relaxed);
            None
        }
    }
}

/// Atomically stores a gzip-compressed `CachedMeshEntry` on disk using temp-file + rename.
pub fn store_cached_mesh_entry(
    cache_dir: &Path,
    source_fingerprint: &str,
    linear_deflection: f64,
    mass_props: MassProperties,
    mesh: &RenderMesh,
) -> Result<PathBuf, String> {
    std::fs::create_dir_all(cache_dir).map_err(|e| format!("create_dir_all failed: {e}"))?;
    let key = compute_disk_cache_key(source_fingerprint, linear_deflection);
    let final_path = cache_file_path(cache_dir, &key);

    let entry = CachedMeshEntry {
        schema_version: CACHE_SCHEMA_VERSION,
        deflection_mm: linear_deflection,
        mass_props,
        mesh: mesh.clone(),
    };
    let json_bytes =
        serde_json::to_vec(&entry).map_err(|e| format!("cache serialize failed: {e}"))?;

    static TMP_SEQ: AtomicU64 = AtomicU64::new(0);
    let seq = TMP_SEQ.fetch_add(1, Ordering::Relaxed);
    let tmp_path = cache_dir.join(format!(
        ".tmp.{}.{}.{seq}.gz",
        &key[..12],
        std::process::id()
    ));
    let tmp_file =
        std::fs::File::create(&tmp_path).map_err(|e| format!("tmp create failed: {e}"))?;
    let mut encoder = GzEncoder::new(tmp_file, Compression::fast());
    encoder
        .write_all(&json_bytes)
        .map_err(|e| format!("gzip write failed: {e}"))?;
    encoder
        .finish()
        .map_err(|e| format!("gzip finish failed: {e}"))?;

    if let Err(e) = std::fs::rename(&tmp_path, &final_path) {
        let _ = std::fs::remove_file(&tmp_path);
        return Err(format!("atomic rename failed: {e}"));
    }
    Ok(final_path)
}

/// Reports live hit/miss counters and current disk footprint of `cache_dir`.
pub fn disk_cache_stats(cache_dir: &Path) -> DiskCacheStats {
    let mut entry_count = 0usize;
    let mut total_bytes = 0u64;
    if let Ok(rd) = std::fs::read_dir(cache_dir) {
        for ent in rd.flatten() {
            let p = ent.path();
            if p.extension().and_then(|e| e.to_str()) == Some("gz") {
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

/// Removes all `.hmesh.gz` entries in `cache_dir` and returns the number of removed files.
pub fn clear_disk_cache(cache_dir: &Path) -> usize {
    let mut removed = 0usize;
    if let Ok(rd) = std::fs::read_dir(cache_dir) {
        for ent in rd.flatten() {
            let p = ent.path();
            if p.extension().and_then(|e| e.to_str()) == Some("gz")
                && std::fs::remove_file(&p).is_ok()
            {
                removed += 1;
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
}
