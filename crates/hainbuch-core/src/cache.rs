//! Thread-safe Content-Addressable B-Rep & RenderMesh Cache (SHA-256 keyed).
//!
//! Eliminates redundant OpenCASCADE solid builds and tessellations when the same
//! parametric part or DIN/ISO standard fastener (e.g. 48× DIN 912 M8×30) is instanced
//! repeatedly inside large assemblies or re-evaluated at identical parameter states.

use crate::drawing::sha256_hex;
use crate::{FeatureDiagnostic, PartDocument};
use hainbuch_kernel::{BrepSolid, MassProperties, RenderMesh};
use std::collections::HashMap;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Condvar, Mutex, OnceLock, Weak};

/// Default memory budget for the process-wide content-addressable solid cache (256 MiB).
pub const DEFAULT_CACHE_MEMORY_BUDGET_BYTES: usize = 256 * 1024 * 1024;

/// Cached immutable artifact for a content-addressed CAD solid + mesh + mass properties + diagnostics.
/// Preserves rebuild diagnostics and error state (FIX-05), tracks heap memory footprint (FIX-07),
/// and carries a monotonic revision counter for provenance tracking (FIX-08).
#[derive(Clone)]
pub struct CachedSolidArtifact {
    pub content_key: String,
    pub solid: Arc<Mutex<BrepSolid>>,
    pub mesh: Arc<RenderMesh>,
    pub mass_props: MassProperties,
    pub diagnostics: Arc<Vec<FeatureDiagnostic>>,
    pub has_errors: bool,
    pub estimated_bytes: usize,
    /// Actual measured OCCT native B-Rep / NURBS / PCurve / triangulation footprint (bytes).
    pub native_occt_bytes: usize,
    pub revision: u64,
}

/// Queries live OS resident memory usage (RSS / Working Set in bytes) of the current process
/// with zero external crate dependencies (macOS Mach `task_info`, Linux `/proc/self/status`,
/// Windows `kernel32::K32GetProcessMemoryInfo`).
pub fn process_resident_memory_bytes() -> Option<usize> {
    #[cfg(target_os = "macos")]
    {
        #[repr(C)]
        struct MachTaskBasicInfo {
            virtual_size: u64,
            resident_size: u64,
            resident_size_max: u64,
            user_time: [u32; 2],
            system_time: [u32; 2],
            policy: i32,
            suspend_count: i32,
        }
        const MACH_TASK_BASIC_INFO: u32 = 20;
        extern "C" {
            static mach_task_self_: u32;
            fn task_info(
                target_task: u32,
                flavor: u32,
                task_info_out: *mut MachTaskBasicInfo,
                task_info_out_cnt: *mut u32,
            ) -> i32;
        }
        let mut info = MachTaskBasicInfo {
            virtual_size: 0,
            resident_size: 0,
            resident_size_max: 0,
            user_time: [0, 0],
            system_time: [0, 0],
            policy: 0,
            suspend_count: 0,
        };
        let mut count =
            (std::mem::size_of::<MachTaskBasicInfo>() / std::mem::size_of::<u32>()) as u32;
        // SAFETY: `info` is properly initialized and `count` matches `MACH_TASK_BASIC_INFO_COUNT`.
        let kr = unsafe { task_info(mach_task_self_, MACH_TASK_BASIC_INFO, &mut info, &mut count) };
        if kr == 0 && info.resident_size > 0 {
            usize::try_from(info.resident_size).ok()
        } else {
            None
        }
    }
    #[cfg(target_os = "linux")]
    {
        let status = std::fs::read_to_string("/proc/self/status").ok()?;
        for line in status.lines() {
            if let Some(rest) = line.strip_prefix("VmRSS:") {
                let kb = rest.split_whitespace().next()?.parse::<usize>().ok()?;
                return kb.checked_mul(1024);
            }
        }
        None
    }
    #[cfg(target_os = "windows")]
    {
        #[repr(C)]
        struct ProcessMemoryCounters {
            cb: u32,
            page_fault_count: u32,
            peak_working_set_size: usize,
            working_set_size: usize,
            quota_peak_paged_pool_usage: usize,
            quota_paged_pool_usage: usize,
            quota_peak_non_paged_pool_usage: usize,
            quota_non_paged_pool_usage: usize,
            pagefile_usage: usize,
            peak_pagefile_usage: usize,
        }
        #[link(name = "kernel32")]
        extern "system" {
            fn GetCurrentProcess() -> *mut std::ffi::c_void;
            fn K32GetProcessMemoryInfo(
                process: *mut std::ffi::c_void,
                ppsmem_counters: *mut ProcessMemoryCounters,
                cb: u32,
            ) -> i32;
        }
        let mut counters = ProcessMemoryCounters {
            cb: std::mem::size_of::<ProcessMemoryCounters>() as u32,
            page_fault_count: 0,
            peak_working_set_size: 0,
            working_set_size: 0,
            quota_peak_paged_pool_usage: 0,
            quota_paged_pool_usage: 0,
            quota_peak_non_paged_pool_usage: 0,
            quota_non_paged_pool_usage: 0,
            pagefile_usage: 0,
            peak_pagefile_usage: 0,
        };
        // SAFETY: `counters.cb` is set to exact struct size and `GetCurrentProcess()` returns the pseudo-handle.
        let ok =
            unsafe { K32GetProcessMemoryInfo(GetCurrentProcess(), &mut counters, counters.cb) };
        if ok != 0 && counters.working_set_size > 0 {
            Some(counters.working_set_size)
        } else {
            None
        }
    }
    #[cfg(not(any(target_os = "macos", target_os = "linux", target_os = "windows")))]
    {
        None
    }
}

fn estimate_mesh_and_diag_bytes(mesh: &RenderMesh, diagnostics: &[FeatureDiagnostic]) -> usize {
    let mesh_bytes = mesh.positions.len() * std::mem::size_of::<[f32; 3]>()
        + mesh.normals.len() * std::mem::size_of::<[f32; 3]>()
        + mesh.vert_face_ids.len() * std::mem::size_of::<u32>()
        + mesh.indices.len() * std::mem::size_of::<u32>()
        + mesh.edge_positions.len() * std::mem::size_of::<[f32; 3]>()
        + mesh.edge_segment_ids.len() * std::mem::size_of::<u32>()
        + mesh.faces.len() * std::mem::size_of::<hainbuch_kernel::FaceInfo>()
        + mesh.edges.len() * (std::mem::size_of::<hainbuch_kernel::EdgeInfo>() + 64);
    let diag_bytes: usize = diagnostics.iter().map(|d| d.message.len() + 64).sum();
    mesh_bytes.saturating_add(diag_bytes)
}

/// Measures actual heap + native OCCT memory footprint `(total_bytes, native_occt_bytes)` by
/// walking the real OCCT `TopoDS_Shape` NURBS/Bezier/triangulation/PCurve allocations rather than
/// relying solely on flat per-face/per-edge heuristics.
pub fn measure_artifact_bytes(
    solid: &BrepSolid,
    mesh: &RenderMesh,
    diagnostics: &[FeatureDiagnostic],
) -> (usize, usize) {
    let native_occt_bytes = solid.native_memory_bytes().max(256);
    let total = estimate_mesh_and_diag_bytes(mesh, diagnostics)
        .saturating_add(native_occt_bytes)
        .max(1_024);
    (total, native_occt_bytes)
}

/// Statistics for inspecting cache efficiency, measured Rust + native OCCT memory usage,
/// externally pinned evicted `Arc` handles, live OS process RSS, evictions, and single-flight coalescing.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct CacheStats {
    pub hits: u64,
    pub misses: u64,
    pub entries: usize,
    /// Measured bytes of currently cache-resident artifacts (Rust mesh + native OCCT + diagnostics).
    pub memory_bytes: usize,
    /// Measured native OCCT B-Rep / NURBS / triangulation bytes across cache-resident artifacts.
    pub native_occt_bytes: usize,
    /// Configured soft working-set cap for cache-resident entries (does not force-free external `Arc`s).
    pub memory_budget_bytes: usize,
    /// Number of evicted cache artifacts still kept alive in RAM by external caller `Arc` references.
    pub evicted_pinned_count: usize,
    /// Measured bytes of evicted cache artifacts still retained by external `Arc` references.
    pub evicted_pinned_bytes: usize,
    /// Live OS process resident memory (RSS / Working Set in bytes), if supported by the platform.
    pub process_rss_bytes: Option<usize>,
    pub evictions: u64,
    pub single_flight_coalesced: u64,
}

struct LruNode {
    key: String,
    val: Option<CachedSolidArtifact>,
    prev: Option<usize>,
    next: Option<usize>,
    occupied: bool,
}

/// Memory-weighted O(1) LRU cache backed by an arena doubly-linked list + hash index (FIX-07).
struct ContentCacheInner {
    max_entries: usize,
    max_bytes: usize,
    total_bytes: usize,
    total_native_occt_bytes: usize,
    index: HashMap<String, usize>,
    nodes: Vec<LruNode>,
    free_slots: Vec<usize>,
    /// Oldest (least-recently-used) entry index.
    head: Option<usize>,
    /// Newest (most-recently-used) entry index.
    tail: Option<usize>,
    /// Weak trackers for evicted artifacts that may still be retained in RAM by external `Arc` clones.
    evicted_live_refs: Vec<(Weak<Mutex<BrepSolid>>, usize)>,
    hits: u64,
    misses: u64,
    evictions: u64,
    single_flight_coalesced: u64,
}

impl ContentCacheInner {
    fn new(max_entries: usize, max_bytes: usize) -> Self {
        Self {
            max_entries: max_entries.max(8),
            max_bytes: max_bytes.max(64 * 1024),
            total_bytes: 0,
            total_native_occt_bytes: 0,
            index: HashMap::new(),
            nodes: Vec::new(),
            free_slots: Vec::new(),
            head: None,
            tail: None,
            evicted_live_refs: Vec::new(),
            hits: 0,
            misses: 0,
            evictions: 0,
            single_flight_coalesced: 0,
        }
    }

    fn prune_evicted_refs(&mut self) -> (usize, usize) {
        self.evicted_live_refs.retain(|(w, _)| w.strong_count() > 0);
        let count = self.evicted_live_refs.len();
        let bytes: usize = self
            .evicted_live_refs
            .iter()
            .fold(0usize, |acc, (_, b)| acc.saturating_add(*b));
        (count, bytes)
    }

    /// Unlinks `idx` from the doubly-linked list in O(1).
    fn unlink(&mut self, idx: usize) {
        let prev = self.nodes[idx].prev;
        let next = self.nodes[idx].next;
        match prev {
            Some(p) => self.nodes[p].next = next,
            None => self.head = next,
        }
        match next {
            Some(n) => self.nodes[n].prev = prev,
            None => self.tail = prev,
        }
        self.nodes[idx].prev = None;
        self.nodes[idx].next = None;
    }

    /// Appends an unlinked node `idx` to the MRU tail in O(1).
    fn push_tail(&mut self, idx: usize) {
        self.nodes[idx].prev = self.tail;
        self.nodes[idx].next = None;
        match self.tail {
            Some(t) => self.nodes[t].next = Some(idx),
            None => self.head = Some(idx),
        }
        self.tail = Some(idx);
    }

    fn remove_slot(&mut self, idx: usize) -> Option<CachedSolidArtifact> {
        self.unlink(idx);
        let key = std::mem::take(&mut self.nodes[idx].key);
        let evicted = self.nodes[idx].val.take();
        if let Some(ref old) = evicted {
            let bytes = old.estimated_bytes.max(1);
            self.total_bytes = self.total_bytes.saturating_sub(bytes);
            self.total_native_occt_bytes = self
                .total_native_occt_bytes
                .saturating_sub(old.native_occt_bytes);
            if Arc::strong_count(&old.solid) > 1 {
                self.evicted_live_refs
                    .push((Arc::downgrade(&old.solid), bytes));
                // Amortized O(1) pruning so long-running sessions never leak dead Weak entries
                // even when `cache_stats()` is never called.
                if self.evicted_live_refs.len() >= 64 {
                    let _ = self.prune_evicted_refs();
                }
            }
        }
        self.nodes[idx].occupied = false;
        self.index.remove(&key);
        self.free_slots.push(idx);
        evicted
    }

    fn evict_lru_one(&mut self, evicted: &mut Vec<CachedSolidArtifact>) -> bool {
        if let Some(oldest) = self.head {
            if let Some(old) = self.remove_slot(oldest) {
                evicted.push(old);
            }
            self.evictions += 1;
            true
        } else {
            false
        }
    }

    fn get(&mut self, key: &str) -> Option<CachedSolidArtifact> {
        if let Some(&idx) = self.index.get(key) {
            self.hits += 1;
            if self.tail != Some(idx) {
                self.unlink(idx);
                self.push_tail(idx);
            }
            self.nodes[idx].val.clone()
        } else {
            self.misses += 1;
            None
        }
    }

    fn get_if_present(&mut self, key: &str) -> Option<CachedSolidArtifact> {
        if let Some(&idx) = self.index.get(key) {
            self.hits += 1;
            if self.tail != Some(idx) {
                self.unlink(idx);
                self.push_tail(idx);
            }
            self.nodes[idx].val.clone()
        } else {
            None
        }
    }

    fn insert(&mut self, key: String, val: CachedSolidArtifact) -> Vec<CachedSolidArtifact> {
        let mut evicted = Vec::new();
        // Never cache errored artifacts in the shared clean cache (FIX-05)
        if val.has_errors {
            evicted.push(val);
            return evicted;
        }
        let item_bytes = val.estimated_bytes.max(1);
        let item_native = val.native_occt_bytes;
        // If a single artifact exceeds the entire cache byte budget, skip caching rather than
        // flushing the cache and overflowing the budget.
        if item_bytes > self.max_bytes {
            evicted.push(val);
            return evicted;
        }
        if let Some(&existing_idx) = self.index.get(&key) {
            if let Some(old) = self.remove_slot(existing_idx) {
                evicted.push(old);
            }
        }
        while self.index.len() >= self.max_entries
            || self.total_bytes.saturating_add(item_bytes) > self.max_bytes
        {
            if !self.evict_lru_one(&mut evicted) {
                break;
            }
        }
        let idx = if let Some(slot) = self.free_slots.pop() {
            self.nodes[slot] = LruNode {
                key: key.clone(),
                val: Some(val),
                prev: None,
                next: None,
                occupied: true,
            };
            slot
        } else {
            let slot = self.nodes.len();
            self.nodes.push(LruNode {
                key: key.clone(),
                val: Some(val),
                prev: None,
                next: None,
                occupied: true,
            });
            slot
        };
        self.total_bytes = self.total_bytes.saturating_add(item_bytes);
        self.total_native_occt_bytes = self.total_native_occt_bytes.saturating_add(item_native);
        self.index.insert(key, idx);
        self.push_tail(idx);
        evicted
    }

    fn set_memory_budget(&mut self, max_bytes: usize) -> Vec<CachedSolidArtifact> {
        self.max_bytes = max_bytes.max(4 * 1024);
        let mut evicted = Vec::new();
        while self.total_bytes > self.max_bytes {
            if !self.evict_lru_one(&mut evicted) {
                break;
            }
        }
        evicted
    }

    fn clear(&mut self) -> Vec<CachedSolidArtifact> {
        let mut evicted = Vec::with_capacity(self.index.len());
        for node in &mut self.nodes {
            if let Some(old) = node.val.take() {
                if Arc::strong_count(&old.solid) > 1 {
                    self.evicted_live_refs
                        .push((Arc::downgrade(&old.solid), old.estimated_bytes.max(1)));
                }
                evicted.push(old);
            }
        }
        self.index.clear();
        self.nodes.clear();
        self.free_slots.clear();
        self.head = None;
        self.tail = None;
        self.total_bytes = 0;
        self.total_native_occt_bytes = 0;
        let _ = self.prune_evicted_refs();
        self.hits = 0;
        self.misses = 0;
        self.evictions = 0;
        self.single_flight_coalesced = 0;
        evicted
    }
}

static GLOBAL_SOLID_CACHE: OnceLock<Mutex<ContentCacheInner>> = OnceLock::new();
static NEXT_CACHE_REVISION: AtomicU64 = AtomicU64::new(1);

fn global_cache() -> &'static Mutex<ContentCacheInner> {
    GLOBAL_SOLID_CACHE.get_or_init(|| {
        Mutex::new(ContentCacheInner::new(
            256,
            DEFAULT_CACHE_MEMORY_BUDGET_BYTES,
        ))
    })
}

enum InFlightState {
    Running,
    Ready(Option<CachedSolidArtifact>),
}

struct InFlightSlot {
    state: Mutex<InFlightState>,
    cv: Condvar,
}

static IN_FLIGHT_BUILDS: OnceLock<Mutex<HashMap<String, Arc<InFlightSlot>>>> = OnceLock::new();

fn in_flight_map() -> &'static Mutex<HashMap<String, Arc<InFlightSlot>>> {
    IN_FLIGHT_BUILDS.get_or_init(|| Mutex::new(HashMap::new()))
}

/// Panic-safe RAII guard ensuring single-flight waiters are always woken even on unwind (FIX-08).
struct InFlightGuard {
    key: String,
    slot: Arc<InFlightSlot>,
    completed: bool,
}

impl InFlightGuard {
    fn finish(mut self, result: Option<CachedSolidArtifact>) {
        if let Ok(mut map) = in_flight_map().lock() {
            map.remove(&self.key);
        }
        if let Ok(mut st) = self.slot.state.lock() {
            *st = InFlightState::Ready(result);
            self.slot.cv.notify_all();
        }
        self.completed = true;
    }
}

impl Drop for InFlightGuard {
    fn drop(&mut self) {
        if !self.completed {
            if let Ok(mut map) = in_flight_map().lock() {
                map.remove(&self.key);
            }
            if let Ok(mut st) = self.slot.state.lock() {
                *st = InFlightState::Ready(None);
                self.slot.cv.notify_all();
            }
        }
    }
}

/// Canonical JSON serializer that preserves non-finite floats (`NaN`, `+Inf`, `-Inf`) as distinct
/// tagged markers instead of collapsing them all to `null` (which `serde_json::to_value` does),
/// and sorts map keys deterministically so `HashMap` fields always produce identical SHA-256 keys.
pub(crate) mod canonical_serde {
    use serde::ser::{
        self, Serialize, SerializeMap, SerializeSeq, SerializeStruct, SerializeStructVariant,
        SerializeTuple, SerializeTupleStruct, SerializeTupleVariant,
    };
    use serde_json::{Map, Number, Value};
    use std::fmt;

    #[derive(Debug)]
    pub struct SerError(String);

    impl fmt::Display for SerError {
        fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
            f.write_str(&self.0)
        }
    }
    impl std::error::Error for SerError {}
    impl ser::Error for SerError {
        fn custom<T: fmt::Display>(msg: T) -> Self {
            Self(msg.to_string())
        }
    }

    pub fn to_canonical_value<T: Serialize + ?Sized>(value: &T) -> Result<Value, SerError> {
        value.serialize(CanonicalSerializer)
    }

    fn nonfinite_marker(ty: &str, v: f64) -> Value {
        let tag = if v.is_nan() {
            "nan"
        } else if v.is_sign_positive() {
            "+inf"
        } else {
            "-inf"
        };
        let mut m = Map::new();
        m.insert(
            "__nonfinite".to_string(),
            Value::String(format!("{ty}:{tag}")),
        );
        Value::Object(m)
    }

    struct CanonicalSerializer;

    impl ser::Serializer for CanonicalSerializer {
        type Ok = Value;
        type Error = SerError;
        type SerializeSeq = SeqSer;
        type SerializeTuple = SeqSer;
        type SerializeTupleStruct = SeqSer;
        type SerializeTupleVariant = TupleVariantSer;
        type SerializeMap = MapSer;
        type SerializeStruct = StructSer;
        type SerializeStructVariant = StructVariantSer;

        fn serialize_bool(self, v: bool) -> Result<Value, SerError> {
            Ok(Value::Bool(v))
        }
        fn serialize_i8(self, v: i8) -> Result<Value, SerError> {
            Ok(Value::Number(v.into()))
        }
        fn serialize_i16(self, v: i16) -> Result<Value, SerError> {
            Ok(Value::Number(v.into()))
        }
        fn serialize_i32(self, v: i32) -> Result<Value, SerError> {
            Ok(Value::Number(v.into()))
        }
        fn serialize_i64(self, v: i64) -> Result<Value, SerError> {
            Ok(Value::Number(v.into()))
        }
        fn serialize_u8(self, v: u8) -> Result<Value, SerError> {
            Ok(Value::Number(v.into()))
        }
        fn serialize_u16(self, v: u16) -> Result<Value, SerError> {
            Ok(Value::Number(v.into()))
        }
        fn serialize_u32(self, v: u32) -> Result<Value, SerError> {
            Ok(Value::Number(v.into()))
        }
        fn serialize_u64(self, v: u64) -> Result<Value, SerError> {
            Ok(Value::Number(v.into()))
        }
        fn serialize_f32(self, v: f32) -> Result<Value, SerError> {
            let v64 = if v == 0.0 { 0.0 } else { f64::from(v) };
            match Number::from_f64(v64) {
                Some(n) => Ok(Value::Number(n)),
                None => Ok(nonfinite_marker("f32", f64::from(v))),
            }
        }
        fn serialize_f64(self, v: f64) -> Result<Value, SerError> {
            let norm = if v == 0.0 { 0.0 } else { v };
            match Number::from_f64(norm) {
                Some(n) => Ok(Value::Number(n)),
                None => Ok(nonfinite_marker("f64", v)),
            }
        }
        fn serialize_char(self, v: char) -> Result<Value, SerError> {
            Ok(Value::String(v.to_string()))
        }
        fn serialize_str(self, v: &str) -> Result<Value, SerError> {
            Ok(Value::String(v.to_string()))
        }
        fn serialize_bytes(self, v: &[u8]) -> Result<Value, SerError> {
            Ok(Value::Array(
                v.iter().map(|&b| Value::Number(b.into())).collect(),
            ))
        }
        fn serialize_none(self) -> Result<Value, SerError> {
            Ok(Value::Null)
        }
        fn serialize_some<T: Serialize + ?Sized>(self, value: &T) -> Result<Value, SerError> {
            value.serialize(self)
        }
        fn serialize_unit(self) -> Result<Value, SerError> {
            Ok(Value::Null)
        }
        fn serialize_unit_struct(self, _name: &'static str) -> Result<Value, SerError> {
            Ok(Value::Null)
        }
        fn serialize_unit_variant(
            self,
            _name: &'static str,
            _idx: u32,
            variant: &'static str,
        ) -> Result<Value, SerError> {
            Ok(Value::String(variant.to_string()))
        }
        fn serialize_newtype_struct<T: Serialize + ?Sized>(
            self,
            _name: &'static str,
            value: &T,
        ) -> Result<Value, SerError> {
            value.serialize(self)
        }
        fn serialize_newtype_variant<T: Serialize + ?Sized>(
            self,
            _name: &'static str,
            _idx: u32,
            variant: &'static str,
            value: &T,
        ) -> Result<Value, SerError> {
            let mut m = Map::new();
            m.insert(variant.to_string(), value.serialize(self)?);
            Ok(Value::Object(m))
        }
        fn serialize_seq(self, len: Option<usize>) -> Result<SeqSer, SerError> {
            Ok(SeqSer(Vec::with_capacity(len.unwrap_or(0))))
        }
        fn serialize_tuple(self, len: usize) -> Result<SeqSer, SerError> {
            Ok(SeqSer(Vec::with_capacity(len)))
        }
        fn serialize_tuple_struct(
            self,
            _name: &'static str,
            len: usize,
        ) -> Result<SeqSer, SerError> {
            Ok(SeqSer(Vec::with_capacity(len)))
        }
        fn serialize_tuple_variant(
            self,
            _name: &'static str,
            _idx: u32,
            variant: &'static str,
            len: usize,
        ) -> Result<TupleVariantSer, SerError> {
            Ok(TupleVariantSer {
                variant: variant.to_string(),
                vec: Vec::with_capacity(len),
            })
        }
        fn serialize_map(self, _len: Option<usize>) -> Result<MapSer, SerError> {
            Ok(MapSer {
                map: Map::new(),
                next_key: None,
            })
        }
        fn serialize_struct(self, _name: &'static str, _len: usize) -> Result<StructSer, SerError> {
            Ok(StructSer(Map::new()))
        }
        fn serialize_struct_variant(
            self,
            _name: &'static str,
            _idx: u32,
            variant: &'static str,
            _len: usize,
        ) -> Result<StructVariantSer, SerError> {
            Ok(StructVariantSer {
                variant: variant.to_string(),
                map: Map::new(),
            })
        }
    }

    struct SeqSer(Vec<Value>);
    impl SerializeSeq for SeqSer {
        type Ok = Value;
        type Error = SerError;
        fn serialize_element<T: Serialize + ?Sized>(&mut self, value: &T) -> Result<(), SerError> {
            self.0.push(value.serialize(CanonicalSerializer)?);
            Ok(())
        }
        fn end(self) -> Result<Value, SerError> {
            Ok(Value::Array(self.0))
        }
    }
    impl SerializeTuple for SeqSer {
        type Ok = Value;
        type Error = SerError;
        fn serialize_element<T: Serialize + ?Sized>(&mut self, value: &T) -> Result<(), SerError> {
            self.0.push(value.serialize(CanonicalSerializer)?);
            Ok(())
        }
        fn end(self) -> Result<Value, SerError> {
            Ok(Value::Array(self.0))
        }
    }
    impl SerializeTupleStruct for SeqSer {
        type Ok = Value;
        type Error = SerError;
        fn serialize_field<T: Serialize + ?Sized>(&mut self, value: &T) -> Result<(), SerError> {
            self.0.push(value.serialize(CanonicalSerializer)?);
            Ok(())
        }
        fn end(self) -> Result<Value, SerError> {
            Ok(Value::Array(self.0))
        }
    }

    struct TupleVariantSer {
        variant: String,
        vec: Vec<Value>,
    }
    impl SerializeTupleVariant for TupleVariantSer {
        type Ok = Value;
        type Error = SerError;
        fn serialize_field<T: Serialize + ?Sized>(&mut self, value: &T) -> Result<(), SerError> {
            self.vec.push(value.serialize(CanonicalSerializer)?);
            Ok(())
        }
        fn end(self) -> Result<Value, SerError> {
            let mut m = Map::new();
            m.insert(self.variant, Value::Array(self.vec));
            Ok(Value::Object(m))
        }
    }

    struct MapSer {
        map: Map<String, Value>,
        next_key: Option<String>,
    }
    impl SerializeMap for MapSer {
        type Ok = Value;
        type Error = SerError;
        fn serialize_key<T: Serialize + ?Sized>(&mut self, key: &T) -> Result<(), SerError> {
            let kv = key.serialize(CanonicalSerializer)?;
            let ks = match kv {
                Value::String(s) => s,
                other => other.to_string(),
            };
            self.next_key = Some(ks);
            Ok(())
        }
        fn serialize_value<T: Serialize + ?Sized>(&mut self, value: &T) -> Result<(), SerError> {
            let k = self
                .next_key
                .take()
                .ok_or_else(|| SerError("map value serialized before key".to_string()))?;
            self.map.insert(k, value.serialize(CanonicalSerializer)?);
            Ok(())
        }
        fn end(self) -> Result<Value, SerError> {
            Ok(Value::Object(self.map))
        }
    }

    struct StructSer(Map<String, Value>);
    impl SerializeStruct for StructSer {
        type Ok = Value;
        type Error = SerError;
        fn serialize_field<T: Serialize + ?Sized>(
            &mut self,
            key: &'static str,
            value: &T,
        ) -> Result<(), SerError> {
            self.0
                .insert(key.to_string(), value.serialize(CanonicalSerializer)?);
            Ok(())
        }
        fn end(self) -> Result<Value, SerError> {
            Ok(Value::Object(self.0))
        }
    }

    struct StructVariantSer {
        variant: String,
        map: Map<String, Value>,
    }
    impl SerializeStructVariant for StructVariantSer {
        type Ok = Value;
        type Error = SerError;
        fn serialize_field<T: Serialize + ?Sized>(
            &mut self,
            key: &'static str,
            value: &T,
        ) -> Result<(), SerError> {
            self.map
                .insert(key.to_string(), value.serialize(CanonicalSerializer)?);
            Ok(())
        }
        fn end(self) -> Result<Value, SerError> {
            let mut outer = Map::new();
            outer.insert(self.variant, Value::Object(self.map));
            Ok(Value::Object(outer))
        }
    }
}

/// Deterministic key-sorted JSON serializer so `HashMap` fields inside `PartDocument`
/// (`tnp_face_refs`, `tnp_edge_refs`, `parameter_overrides`) always produce identical SHA-256 keys.
pub(crate) fn write_canonical_json(val: &serde_json::Value, out: &mut String) {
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
/// Uses key-sorted canonical JSON with distinct non-finite float tags so `HashMap` fields never
/// cause spurious cache misses and `NaN`/`+Inf`/`-Inf` never collide with `null`.
pub fn part_content_key(doc: &PartDocument, deflection_mm: f64) -> String {
    let mut payload = String::with_capacity(1024);
    match canonical_serde::to_canonical_value(doc) {
        Ok(val) => write_canonical_json(&val, &mut payload),
        Err(err) => payload.push_str(&format!("__non_serializable:{err}:{:?}", doc.name)),
    }
    let defl_bits = if deflection_mm.is_finite() {
        format!("{:.6}", deflection_mm)
    } else if deflection_mm.is_nan() {
        "nan".to_string()
    } else if deflection_mm.is_sign_positive() {
        "+inf".to_string()
    } else {
        "-inf".to_string()
    };
    payload.push_str(&format!(
        "|defl:{defl_bits}|eng:{}|occt:{}",
        env!("CARGO_PKG_VERSION"),
        hainbuch_kernel::occt_version()
    ));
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
/// Evicted artifacts are returned out of the mutex and dropped after releasing the lock so
/// `ShapeHandle::~ShapeHandle()` waiting on `g_occt_kernel_mutex` never stalls concurrent readers.
pub fn cache_insert(artifact: CachedSolidArtifact) {
    if artifact.has_errors {
        return;
    }
    let key = artifact.content_key.clone();
    let evicted = {
        if let Ok(mut guard) = global_cache().lock() {
            guard.insert(key, artifact)
        } else {
            Vec::new()
        }
    };
    drop(evicted);
}

/// Returns global cache hit/miss/memory/native-OCCT/RSS/eviction/single-flight statistics.
pub fn cache_stats() -> CacheStats {
    let rss = process_resident_memory_bytes();
    global_cache()
        .lock()
        .map(|mut g| {
            let (evicted_pinned_count, evicted_pinned_bytes) = g.prune_evicted_refs();
            CacheStats {
                hits: g.hits,
                misses: g.misses,
                entries: g.index.len(),
                memory_bytes: g.total_bytes,
                native_occt_bytes: g.total_native_occt_bytes,
                memory_budget_bytes: g.max_bytes,
                evicted_pinned_count,
                evicted_pinned_bytes,
                process_rss_bytes: rss,
                evictions: g.evictions,
                single_flight_coalesced: g.single_flight_coalesced,
            }
        })
        .unwrap_or(CacheStats {
            process_rss_bytes: rss,
            ..Default::default()
        })
}

/// Adjusts the process-wide memory budget (bytes) of the solid cache, immediately evicting
/// least-recently-used entries in O(1) per eviction until usage is within budget (FIX-07).
/// Evicted artifacts are dropped strictly after releasing the global cache mutex.
pub fn cache_set_memory_budget_bytes(max_bytes: usize) {
    let evicted = {
        if let Ok(mut guard) = global_cache().lock() {
            guard.set_memory_budget(max_bytes)
        } else {
            Vec::new()
        }
    };
    drop(evicted);
}

/// Clears all entries and resets hit/miss/eviction counters (useful in deterministic benchmarks/tests).
/// Cleared artifacts are dropped strictly after releasing the global cache mutex.
pub fn cache_clear() {
    let evicted = {
        if let Ok(mut guard) = global_cache().lock() {
            guard.clear()
        } else {
            Vec::new()
        }
    };
    drop(evicted);
}

/// Builds (or retrieves from the SHA-256 content-addressable cache) a `PartDocument`'s
/// B-Rep solid, tessellated mesh, mass properties, and full rebuild diagnostics.
///
/// Guarantees:
/// - **Single-flight deduplication (FIX-08)**: concurrent calls with identical `(doc, deflection)`
///   coalesce onto a single OCCT rebuild instead of computing duplicate geometry.
/// - **Diagnostic preservation (FIX-05)**: `diagnostics` and `has_errors` are always retained on
///   the returned artifact, and builds with feature errors are NEVER inserted into the shared
///   clean cache so subsequent lookups cannot silently lose error diagnostics.
pub fn rebuild_cached(doc: &PartDocument, deflection_mm: f64) -> Option<CachedSolidArtifact> {
    let key = part_content_key(doc, deflection_mm);
    if let Some(hit) = cache_get(&key) {
        return Some(hit);
    }

    // Single-flight coordination: either join an active build for `key` or become the leader.
    let leader_slot = {
        let mut inflight = in_flight_map().lock().ok()?;
        // Double-check cache atomically after acquiring single-flight lock (avoid racing with a leader finishing)
        if let Ok(mut c) = global_cache().lock() {
            if let Some(hit) = c.get_if_present(&key) {
                return Some(hit);
            }
        }
        if let Some(existing_slot) = inflight.get(&key).cloned() {
            drop(inflight);
            let mut st = existing_slot.state.lock().ok()?;
            while let InFlightState::Running = *st {
                st = existing_slot.cv.wait(st).ok()?;
            }
            if let Ok(mut c) = global_cache().lock() {
                c.single_flight_coalesced += 1;
            }
            return match &*st {
                InFlightState::Ready(res) => res.clone(),
                InFlightState::Running => None,
            };
        }
        let slot = Arc::new(InFlightSlot {
            state: Mutex::new(InFlightState::Running),
            cv: Condvar::new(),
        });
        inflight.insert(key.clone(), Arc::clone(&slot));
        slot
    };

    let guard = InFlightGuard {
        key: key.clone(),
        slot: leader_slot,
        completed: false,
    };

    let out = doc.rebuild(deflection_mm);
    let has_errors = out.has_errors();
    let result = out.solid.map(|solid| {
        let (estimated_bytes, native_occt_bytes) =
            measure_artifact_bytes(&solid, &out.mesh, &out.diagnostics);
        let revision = NEXT_CACHE_REVISION.fetch_add(1, Ordering::Relaxed);
        CachedSolidArtifact {
            content_key: key,
            solid: Arc::new(Mutex::new(solid)),
            mesh: Arc::new(out.mesh),
            mass_props: out.mass_props,
            diagnostics: Arc::new(out.diagnostics),
            has_errors,
            estimated_bytes,
            native_occt_bytes,
            revision,
        }
    });

    if let Some(ref artifact) = result {
        if !artifact.has_errors {
            cache_insert(artifact.clone());
        }
    }
    guard.finish(result.clone());
    result
}

/// Strict variant of [`rebuild_cached`] that rejects rebuilds containing feature errors and
/// returns the complete diagnostic list instead of a partial solid (FIX-05).
pub fn rebuild_cached_strict(
    doc: &PartDocument,
    deflection_mm: f64,
) -> Result<CachedSolidArtifact, Vec<FeatureDiagnostic>> {
    match rebuild_cached(doc, deflection_mm) {
        Some(art) if !art.has_errors => Ok(art),
        Some(art) => Err((*art.diagnostics).clone()),
        None => {
            let out = doc.rebuild(deflection_mm);
            Err(out.diagnostics)
        }
    }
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

    #[test]
    fn non_finite_floats_do_not_collide_in_content_key() {
        let mut doc_nan = PartDocument::empty("NonFiniteTest");
        doc_nan.push_feature(
            "Extrude",
            crate::FeatureKind::ExtrudeBoss {
                sketch_id: 1,
                depth_mm: f64::NAN,
                symmetric: false,
                reverse: false,
            },
        );
        let mut doc_pos_inf = PartDocument::empty("NonFiniteTest");
        doc_pos_inf.push_feature(
            "Extrude",
            crate::FeatureKind::ExtrudeBoss {
                sketch_id: 1,
                depth_mm: f64::INFINITY,
                symmetric: false,
                reverse: false,
            },
        );
        let mut doc_neg_inf = PartDocument::empty("NonFiniteTest");
        doc_neg_inf.push_feature(
            "Extrude",
            crate::FeatureKind::ExtrudeBoss {
                sketch_id: 1,
                depth_mm: f64::NEG_INFINITY,
                symmetric: false,
                reverse: false,
            },
        );
        let k_nan = part_content_key(&doc_nan, 0.25);
        let k_pos = part_content_key(&doc_pos_inf, 0.25);
        let k_neg = part_content_key(&doc_neg_inf, 0.25);
        assert_ne!(k_nan, k_pos);
        assert_ne!(k_nan, k_neg);
        assert_ne!(k_pos, k_neg);
        // Also distinct across non-finite deflection values
        assert_ne!(
            part_content_key(&doc_nan, f64::NAN),
            part_content_key(&doc_nan, f64::INFINITY)
        );
    }

    fn make_test_artifact(
        key: &str,
        estimated_bytes: usize,
        native_occt_bytes: usize,
        has_errors: bool,
        revision: u64,
    ) -> CachedSolidArtifact {
        let solid = BrepSolid::make_box([10.0, 10.0, 10.0], [0.0, 0.0, 0.0]).expect("box");
        let mass_props = solid.mass_properties();
        CachedSolidArtifact {
            content_key: key.to_string(),
            solid: Arc::new(Mutex::new(solid)),
            mesh: Arc::new(RenderMesh::default()),
            mass_props,
            diagnostics: Arc::new(Vec::new()),
            has_errors,
            estimated_bytes,
            native_occt_bytes,
            revision,
        }
    }

    #[test]
    fn content_cache_returns_evicted_artifacts_for_drop_outside_mutex() {
        let mut inner = ContentCacheInner::new(8, 128 * 1024);

        let a1 = make_test_artifact("k1", 50 * 1024, 10 * 1024, false, 1);
        let a2 = make_test_artifact("k2", 50 * 1024, 10 * 1024, false, 2);
        assert!(inner.insert("k1".into(), a1).is_empty());
        assert!(inner.insert("k2".into(), a2).is_empty());
        assert_eq!(inner.index.len(), 2);
        assert_eq!(inner.total_bytes, 100 * 1024);
        assert_eq!(inner.total_native_occt_bytes, 20 * 1024);
        assert_eq!(inner.evictions, 0);

        // Inserting k3 exceeds 128 KiB budget and must return evicted k1 still alive
        // (strong_count == 1) so the caller drops its OCCT ShapeHandle outside the mutex.
        let a3 = make_test_artifact("k3", 50 * 1024, 12 * 1024, false, 3);
        let evicted = inner.insert("k3".into(), a3);
        assert_eq!(evicted.len(), 1);
        assert_eq!(evicted[0].content_key, "k1");
        assert_eq!(Arc::strong_count(&evicted[0].solid), 1);
        assert_eq!(inner.index.len(), 2);
        assert_eq!(inner.total_bytes, 100 * 1024);
        assert_eq!(inner.total_native_occt_bytes, 22 * 1024);
        assert_eq!(inner.evictions, 1);
        assert_eq!(inner.prune_evicted_refs(), (0, 0));
        drop(evicted);

        // Replacing an existing key must also return the replaced artifact out of the lock.
        let a2_new = make_test_artifact("k2", 50 * 1024, 11 * 1024, false, 4);
        let replaced = inner.insert("k2".into(), a2_new);
        assert_eq!(replaced.len(), 1);
        assert_eq!(replaced[0].content_key, "k2");
        assert_eq!(replaced[0].revision, 2);
        assert_eq!(Arc::strong_count(&replaced[0].solid), 1);
        drop(replaced);

        // Rejected artifacts (errored or oversized) are also returned to drop outside the lock.
        let err_art = make_test_artifact("k_err", 8 * 1024, 1024, true, 5);
        let rejected_err = inner.insert("k_err".into(), err_art);
        assert_eq!(rejected_err.len(), 1);
        assert_eq!(Arc::strong_count(&rejected_err[0].solid), 1);
        drop(rejected_err);

        let huge_art = make_test_artifact("k_huge", 512 * 1024, 1024, false, 6);
        let rejected_huge = inner.insert("k_huge".into(), huge_art);
        assert_eq!(rejected_huge.len(), 1);
        assert_eq!(Arc::strong_count(&rejected_huge[0].solid), 1);
        drop(rejected_huge);

        // Pin k3 externally before shrinking budget -> set_memory_budget returns evicted items
        // outside lock and tracks externally pinned Weak refs consistently.
        let pinned_k3 = inner.get("k3").expect("k3 present");
        let evicted_budget = inner.set_memory_budget(4 * 1024);
        assert_eq!(evicted_budget.len(), 2);
        assert_eq!(inner.index.len(), 0);
        assert_eq!(inner.total_bytes, 0);
        assert_eq!(inner.total_native_occt_bytes, 0);
        drop(evicted_budget);
        assert_eq!(inner.prune_evicted_refs(), (1, 50 * 1024));
        drop(pinned_k3);
        assert_eq!(inner.prune_evicted_refs(), (0, 0));

        // clear() returns all cached artifacts to drop outside the lock and resets stats.
        let mut inner2 = ContentCacheInner::new(8, 128 * 1024);
        assert!(inner2
            .insert(
                "c1".into(),
                make_test_artifact("c1", 20 * 1024, 4096, false, 10)
            )
            .is_empty());
        assert!(inner2
            .insert(
                "c2".into(),
                make_test_artifact("c2", 20 * 1024, 4096, false, 11)
            )
            .is_empty());
        let cleared = inner2.clear();
        assert_eq!(cleared.len(), 2);
        assert!(cleared.iter().all(|a| Arc::strong_count(&a.solid) == 1));
        assert_eq!(inner2.index.len(), 0);
        assert_eq!(inner2.total_bytes, 0);
        assert_eq!(inner2.total_native_occt_bytes, 0);
        assert_eq!(inner2.hits, 0);
        assert_eq!(inner2.misses, 0);
        assert_eq!(inner2.evictions, 0);
        drop(cleared);
    }

    #[test]
    fn global_cache_replace_and_reject_drop_outside_mutex_and_keep_stats_consistent() {
        let key = "test_global_evict_outside_mutex_unique_key".to_string();
        let first = make_test_artifact(&key, 8 * 1024, 1024, false, 101);
        let second = make_test_artifact(&key, 8 * 1024, 1024, false, 102);

        cache_insert(first);
        cache_insert(second);

        let fetched = cache_get(&key).expect("updated entry present");
        assert_eq!(fetched.revision, 102);
        let stats = cache_stats();
        assert!(stats.entries >= 1);
        assert!(stats.memory_bytes >= 8 * 1024);
    }
}
