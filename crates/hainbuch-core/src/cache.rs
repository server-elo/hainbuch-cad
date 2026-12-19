//! Thread-safe Content-Addressable B-Rep & RenderMesh Cache (SHA-256 keyed).
//!
//! Eliminates redundant OpenCASCADE solid builds and tessellations when the same
//! parametric part or DIN/ISO standard fastener (e.g. 48× DIN 912 M8×30) is instanced
//! repeatedly inside large assemblies or re-evaluated at identical parameter states.

use crate::drawing::sha256_hex;
use crate::PartDocument;
use hainbuch_kernel::{BrepSolid, MassProperties, RenderMesh};
use std::collections::{HashMap, VecDeque};
use std::sync::{Arc, Mutex, OnceLock};

/// Cached immutable artifact for a content-addressed CAD solid + mesh + mass properties.
#[derive(Clone)]
pub struct CachedSolidArtifact {
    pub content_key: String,
    pub solid: Arc<Mutex<BrepSolid>>,
    pub mesh: Arc<RenderMesh>,
    pub mass_props: MassProperties,
}

/// Statistics for inspecting cache efficiency in profiling and CI tests.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct CacheStats {
    pub hits: u64,
    pub misses: u64,
    pub entries: usize,
}

struct ContentCacheInner {
    capacity: usize,
    map: HashMap<String, CachedSolidArtifact>,
    lru: VecDeque<String>,
    hits: u64,
    misses: u64,
}

impl ContentCacheInner {
    fn new(capacity: usize) -> Self {
        Self {
            capacity: capacity.max(8),
            map: HashMap::new(),
            lru: VecDeque::new(),
            hits: 0,
            misses: 0,
        }
    }

    fn get(&mut self, key: &str) -> Option<CachedSolidArtifact> {
        if let Some(entry) = self.map.get(key).cloned() {
            self.hits += 1;
            if let Some(pos) = self.lru.iter().position(|k| k == key) {
                self.lru.remove(pos);
            }
            self.lru.push_back(key.to_string());
            Some(entry)
        } else {
            self.misses += 1;
            None
        }
    }

    fn insert(&mut self, key: String, val: CachedSolidArtifact) {
        if self.map.contains_key(&key) {
            if let Some(pos) = self.lru.iter().position(|k| k == &key) {
                self.lru.remove(pos);
            }
        } else if self.map.len() >= self.capacity {
            if let Some(oldest) = self.lru.pop_front() {
                self.map.remove(&oldest);
            }
        }
        self.lru.push_back(key.clone());
        self.map.insert(key, val);
    }
}

static GLOBAL_SOLID_CACHE: OnceLock<Mutex<ContentCacheInner>> = OnceLock::new();

fn global_cache() -> &'static Mutex<ContentCacheInner> {
    GLOBAL_SOLID_CACHE.get_or_init(|| Mutex::new(ContentCacheInner::new(256)))
}

/// Deterministic key-sorted JSON serializer so `HashMap` fields inside `PartDocument`
/// (`tnp_face_refs`, `tnp_edge_refs`, `parameter_overrides`) always produce identical SHA-256 keys.
fn write_canonical_json(val: &serde_json::Value, out: &mut String) {
    match val {
        serde_json::Value::Null => out.push_str("null"),
        serde_json::Value::Bool(b) => out.push_str(if *b { "true" } else { "false" }),
        serde_json::Value::Number(n) => out.push_str(&n.to_string()),
        serde_json::Value::String(s) => {
            if let Ok(escaped) = serde_json::to_string(s) {
                out.push_str(&escaped);
            }
        }
        serde_json::Value::Array(arr) => {
            out.push('[');
            for (i, item) in arr.iter().enumerate() {
                if i > 0 {
                    out.push(',');
                }
                write_canonical_json(item, out);
            }
            out.push(']');
        }
        serde_json::Value::Object(map) => {
            out.push('{');
            let mut keys: Vec<&String> = map.keys().collect();
            keys.sort_unstable();
            for (i, k) in keys.into_iter().enumerate() {
                if i > 0 {
                    out.push(',');
                }
                if let Ok(escaped) = serde_json::to_string(k) {
                    out.push_str(&escaped);
                }
                out.push(':');
                write_canonical_json(&map[k], out);
            }
            out.push('}');
        }
    }
}

/// Computes a deterministic SHA-256 content key for a `PartDocument` and deflection tolerance.
/// Uses key-sorted canonical JSON so `HashMap` fields never cause spurious cache misses, and
/// includes referenced external STEP/IGES/BREP/STL file sizes & mtimes.
pub fn part_content_key(doc: &PartDocument, deflection_mm: f64) -> String {
    let mut payload = String::with_capacity(1024);
    match serde_json::to_value(doc) {
        Ok(val) => write_canonical_json(&val, &mut payload),
        Err(err) => payload.push_str(&format!("__non_serializable:{err}:{:?}", doc.name)),
    }
    let defl_bits = if deflection_mm.is_finite() {
        format!("{:.6}", deflection_mm)
    } else {
        "nonfinite".to_string()
    };
    payload.push_str(&format!("|defl:{defl_bits}"));
    for f in &doc.features {
        if let crate::FeatureKind::ImportedStep { path } = &f.kind {
            if let Ok(meta) = std::fs::metadata(path) {
                let len = meta.len();
                let mtime = meta
                    .modified()
                    .ok()
                    .and_then(|t| t.duration_since(std::time::UNIX_EPOCH).ok())
                    .map(|d| d.as_nanos())
                    .unwrap_or(0);
                payload.push_str(&format!("|ext:{}:{len}:{mtime}", path.display()));
            }
        }
    }
    sha256_hex(payload.as_bytes())
}

/// Looks up a previously built & tessellated solid by SHA-256 content key.
pub fn cache_get(key: &str) -> Option<CachedSolidArtifact> {
    global_cache().lock().ok()?.get(key)
}

/// Inserts a built & tessellated solid into the process-wide content-addressable cache.
pub fn cache_insert(artifact: CachedSolidArtifact) {
    if let Ok(mut guard) = global_cache().lock() {
        let key = artifact.content_key.clone();
        guard.insert(key, artifact);
    }
}

/// Returns global cache hit/miss/size statistics.
pub fn cache_stats() -> CacheStats {
    global_cache()
        .lock()
        .map(|g| CacheStats {
            hits: g.hits,
            misses: g.misses,
            entries: g.map.len(),
        })
        .unwrap_or_default()
}

/// Clears all entries and resets hit/miss counters (useful in deterministic benchmarks/tests).
pub fn cache_clear() {
    if let Ok(mut guard) = global_cache().lock() {
        guard.map.clear();
        guard.lru.clear();
        guard.hits = 0;
        guard.misses = 0;
    }
}

/// Builds (or retrieves from the SHA-256 content-addressable cache) a `PartDocument`'s
/// B-Rep solid, tessellated mesh, and mass properties.
pub fn rebuild_cached(doc: &PartDocument, deflection_mm: f64) -> Option<CachedSolidArtifact> {
    let key = part_content_key(doc, deflection_mm);
    if let Some(hit) = cache_get(&key) {
        return Some(hit);
    }
    let out = doc.rebuild(deflection_mm);
    let solid = out.solid?;
    let artifact = CachedSolidArtifact {
        content_key: key,
        solid: Arc::new(Mutex::new(solid)),
        mesh: Arc::new(out.mesh),
        mass_props: out.mass_props,
    };
    cache_insert(artifact.clone());
    Some(artifact)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::toolbox::{generate_toolbox_part_document, ToolboxSpec};

    #[test]
    fn content_addressable_cache_deduplicates_identical_fasteners() {
        let bolt_doc = generate_toolbox_part_document(&ToolboxSpec::Din912SocketScrew {
            metric_size: 8,
            length_mm: 30.0,
        })
        .expect("DIN 912 M8x30");
        let key = part_content_key(&bolt_doc, 0.35);
        // Ensure a fresh miss then 47 instant hits
        let before = cache_stats();
        let first = rebuild_cached(&bolt_doc, 0.35).expect("build bolt");
        assert_eq!(first.content_key, key);
        for _ in 0..47 {
            let cached = rebuild_cached(&bolt_doc, 0.35).expect("cached bolt");
            assert!(Arc::ptr_eq(&first.solid, &cached.solid));
            assert!(Arc::ptr_eq(&first.mesh, &cached.mesh));
        }
        let after = cache_stats();
        assert!(after.hits >= before.hits + 47);
    }
}
