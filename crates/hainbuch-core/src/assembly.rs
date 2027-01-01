use crate::{CoreError, MaterialKind, PartDocument};
use hainbuch_kernel::{
    AssemblyStepPart, BrepSolid, CollisionReport, KernelError, KernelErrorCode, MassProperties,
    PlaneFrame, RenderMesh,
};
use serde::{Deserialize, Serialize};
use std::collections::{HashMap, HashSet, VecDeque};
use std::fmt::Write as _;
use std::io::{Read as _, Write as _};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Mutex, OnceLock};
use std::time::Instant;

const MAX_ASSEMBLY_SOLID_CACHE_ENTRIES: usize = 128;
const MAX_ASSEMBLY_COLLISION_CACHE_ENTRIES: usize = 2048;
const MAX_ASSEMBLY_STEP_MATERIAL_CACHE_ENTRIES: usize = 256;
const MAX_MESH_DEFLECTIONS_PER_ENTRY: usize = 4;
const MAX_ASSEMBLY_CAD_FILE_BYTES: u64 = 256 * 1024 * 1024;
const MAX_ASSEMBLY_SIDECAR_BYTES: u64 = 16 * 1024 * 1024;
const UNVERIFIED_MATERIAL_DISPLAY_LABEL: &str =
    "UNASSIGNED / UNBEKANNT (Werkstoff nicht verifiziert)";

/// Two 3D AABBs separated by strictly more than this distance (mm) are provably
/// disjoint and cannot overlap volumetrically.
const INTERFERENCE_AABB_EPS_MM: f64 = 1e-6;

/// Pairs whose AABB gap is within this threshold (mm) always run exact OCCT
/// `BRepExtrema_DistShapeShape`; distant pairs beyond this threshold are pruned
/// via branch-and-bound whenever a closer exact clearance is already known.
const EXACT_CLEARANCE_RADIUS_MM: f64 = 50.0;

fn is_false_flag(b: &bool) -> bool {
    !*b
}

/// Pure-Rust streaming FIPS 180-4 SHA-256 hasher (O(1) RAM regardless of file size).
struct StreamingSha256 {
    h: [u32; 8],
    buf: [u8; 64],
    buf_len: usize,
    total_len: u64,
}

impl StreamingSha256 {
    const K: [u32; 64] = [
        0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4,
        0xab1c5ed5, 0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe,
        0x9bdc06a7, 0xc19bf174, 0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f,
        0x4a7484aa, 0x5cb0a9dc, 0x76f988da, 0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7,
        0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967, 0x27b70a85, 0x2e1b2138, 0x4d2c6dfc,
        0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85, 0xa2bfe8a1, 0xa81a664b,
        0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070, 0x19a4c116,
        0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3,
        0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7,
        0xc67178f2,
    ];

    fn new() -> Self {
        Self {
            h: [
                0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a, 0x510e527f, 0x9b05688c, 0x1f83d9ab,
                0x5be0cd19,
            ],
            buf: [0u8; 64],
            buf_len: 0,
            total_len: 0,
        }
    }

    fn compress(&mut self, block: &[u8; 64]) {
        let mut w = [0u32; 64];
        for i in 0..16 {
            w[i] = u32::from_be_bytes([
                block[4 * i],
                block[4 * i + 1],
                block[4 * i + 2],
                block[4 * i + 3],
            ]);
        }
        for i in 16..64 {
            let s0 = w[i - 15].rotate_right(7) ^ w[i - 15].rotate_right(18) ^ (w[i - 15] >> 3);
            let s1 = w[i - 2].rotate_right(17) ^ w[i - 2].rotate_right(19) ^ (w[i - 2] >> 10);
            w[i] = w[i - 16]
                .wrapping_add(s0)
                .wrapping_add(w[i - 7])
                .wrapping_add(s1);
        }
        let [mut a, mut b, mut c, mut d, mut e, mut f, mut g, mut hh] = self.h;
        for (&k, &wi) in Self::K.iter().zip(w.iter()) {
            let s1 = e.rotate_right(6) ^ e.rotate_right(11) ^ e.rotate_right(25);
            let ch = (e & f) ^ ((!e) & g);
            let t1 = hh
                .wrapping_add(s1)
                .wrapping_add(ch)
                .wrapping_add(k)
                .wrapping_add(wi);
            let s0 = a.rotate_right(2) ^ a.rotate_right(13) ^ a.rotate_right(22);
            let maj = (a & b) ^ (a & c) ^ (b & c);
            let t2 = s0.wrapping_add(maj);
            hh = g;
            g = f;
            f = e;
            e = d.wrapping_add(t1);
            d = c;
            c = b;
            b = a;
            a = t1.wrapping_add(t2);
        }
        self.h[0] = self.h[0].wrapping_add(a);
        self.h[1] = self.h[1].wrapping_add(b);
        self.h[2] = self.h[2].wrapping_add(c);
        self.h[3] = self.h[3].wrapping_add(d);
        self.h[4] = self.h[4].wrapping_add(e);
        self.h[5] = self.h[5].wrapping_add(f);
        self.h[6] = self.h[6].wrapping_add(g);
        self.h[7] = self.h[7].wrapping_add(hh);
    }

    fn update(&mut self, mut data: &[u8]) {
        self.total_len = self.total_len.wrapping_add(data.len() as u64);
        if self.buf_len > 0 {
            let take = (64 - self.buf_len).min(data.len());
            self.buf[self.buf_len..self.buf_len + take].copy_from_slice(&data[..take]);
            self.buf_len += take;
            data = &data[take..];
            if self.buf_len == 64 {
                let blk = self.buf;
                self.compress(&blk);
                self.buf_len = 0;
            }
        }
        let (chunks, rem) = data.as_chunks::<64>();
        for chunk in chunks {
            self.compress(chunk);
        }
        if !rem.is_empty() {
            self.buf[..rem.len()].copy_from_slice(rem);
            self.buf_len = rem.len();
        }
    }

    fn finalize_hex(mut self) -> String {
        let bit_len = self.total_len.wrapping_mul(8);
        self.buf[self.buf_len] = 0x80;
        self.buf_len += 1;
        if self.buf_len > 56 {
            self.buf[self.buf_len..64].fill(0);
            let blk = self.buf;
            self.compress(&blk);
            self.buf_len = 0;
        }
        self.buf[self.buf_len..56].fill(0);
        self.buf[56..64].copy_from_slice(&bit_len.to_be_bytes());
        let blk = self.buf;
        self.compress(&blk);
        let mut out = String::with_capacity(64);
        for word in self.h {
            for b in word.to_be_bytes() {
                let _ = write!(out, "{b:02x}");
            }
        }
        out
    }
}

fn streaming_sha256_regular_file_bounded(path: &Path, max_bytes: u64) -> Result<String, String> {
    if path.as_os_str().is_empty() {
        return Err("empty path".into());
    }
    let meta = std::fs::symlink_metadata(path)
        .map_err(|e| format!("cannot stat '{}': {e}", path.display()))?;
    if meta.file_type().is_symlink() {
        return Err(format!(
            "'{}' rejected: symlink is not allowed for CAD assembly cache/provenance",
            path.display()
        ));
    }
    if !meta.file_type().is_file() {
        return Err(format!("'{}' rejected: not a regular file", path.display()));
    }
    if meta.len() > max_bytes {
        return Err(format!(
            "'{}' exceeds maximum allowed size ({} > {max_bytes} bytes)",
            path.display(),
            meta.len()
        ));
    }
    let mut file =
        std::fs::File::open(path).map_err(|e| format!("cannot open '{}': {e}", path.display()))?;
    let mut hasher = StreamingSha256::new();
    let mut buf = [0u8; 65_536];
    let mut total_read = 0u64;
    loop {
        let n = file
            .read(&mut buf)
            .map_err(|e| format!("cannot read '{}': {e}", path.display()))?;
        if n == 0 {
            break;
        }
        total_read = total_read.saturating_add(n as u64);
        if total_read > max_bytes {
            return Err(format!(
                "'{}' exceeded maximum allowed size ({max_bytes} bytes) while hashing",
                path.display()
            ));
        }
        hasher.update(&buf[..n]);
    }
    Ok(hasher.finalize_hex())
}

#[derive(Debug, Clone)]
struct ExternalSidecarProbe {
    present: bool,
    sha256: Option<String>,
    read_error: Option<String>,
}

fn probe_step_sidecar_streaming(cad_path: &Path) -> ExternalSidecarProbe {
    if !crate::document::is_step_cad_path(cad_path) {
        return ExternalSidecarProbe {
            present: false,
            sha256: None,
            read_error: None,
        };
    }
    let sidecar_path = cad_path.with_extension("pmi.json");
    match std::fs::symlink_metadata(&sidecar_path) {
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => ExternalSidecarProbe {
            present: false,
            sha256: None,
            read_error: None,
        },
        Err(e) => ExternalSidecarProbe {
            present: true,
            sha256: None,
            read_error: Some(format!("sidecar stat failed: {e}")),
        },
        Ok(meta) => {
            if meta.file_type().is_symlink() || !meta.file_type().is_file() {
                ExternalSidecarProbe {
                    present: true,
                    sha256: None,
                    read_error: Some("sidecar rejected: symlink or non-regular file".into()),
                }
            } else {
                match streaming_sha256_regular_file_bounded(
                    &sidecar_path,
                    MAX_ASSEMBLY_SIDECAR_BYTES,
                ) {
                    Ok(sha) => ExternalSidecarProbe {
                        present: true,
                        sha256: Some(sha),
                        read_error: None,
                    },
                    Err(e) => ExternalSidecarProbe {
                        present: true,
                        sha256: None,
                        read_error: Some(e),
                    },
                }
            }
        }
    }
}

struct SidecarBytesSnapshot {
    present: bool,
    bytes: Option<Vec<u8>>,
    sha256: Option<String>,
    read_error: Option<String>,
}

fn read_step_sidecar_snapshot(cad_path: &Path) -> SidecarBytesSnapshot {
    if !crate::document::is_step_cad_path(cad_path) {
        return SidecarBytesSnapshot {
            present: false,
            bytes: None,
            sha256: None,
            read_error: None,
        };
    }
    let sidecar_path = cad_path.with_extension("pmi.json");
    match std::fs::symlink_metadata(&sidecar_path) {
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => SidecarBytesSnapshot {
            present: false,
            bytes: None,
            sha256: None,
            read_error: None,
        },
        Err(e) => SidecarBytesSnapshot {
            present: true,
            bytes: None,
            sha256: None,
            read_error: Some(format!("sidecar stat failed: {e}")),
        },
        Ok(meta) => {
            if meta.file_type().is_symlink() || !meta.file_type().is_file() {
                SidecarBytesSnapshot {
                    present: true,
                    bytes: None,
                    sha256: None,
                    read_error: Some("sidecar rejected: symlink or non-regular file".into()),
                }
            } else {
                match crate::document::read_regular_file_bytes_bounded(
                    &sidecar_path,
                    MAX_ASSEMBLY_SIDECAR_BYTES,
                ) {
                    Ok(bytes) => {
                        let sha = crate::drawing::sha256_hex(&bytes);
                        SidecarBytesSnapshot {
                            present: true,
                            bytes: Some(bytes),
                            sha256: Some(sha),
                            read_error: None,
                        }
                    }
                    Err(e) => SidecarBytesSnapshot {
                        present: true,
                        bytes: None,
                        sha256: None,
                        read_error: Some(e),
                    },
                }
            }
        }
    }
}

struct TempSnapshotFile {
    path: PathBuf,
}

impl Drop for TempSnapshotFile {
    fn drop(&mut self) {
        let _ = std::fs::remove_file(&self.path);
    }
}

fn create_temp_snapshot_file(ext: &str, bytes: &[u8]) -> Result<TempSnapshotFile, String> {
    static SNAP_SEQ: AtomicU64 = AtomicU64::new(1);
    let clean_ext = if ext.is_empty()
        || !ext
            .bytes()
            .all(|b| b.is_ascii_alphanumeric() || b == b'.' || b == b'_')
    {
        "step"
    } else {
        ext
    };
    let tmp_dir = std::env::temp_dir();
    let pid = std::process::id();
    for _ in 0..16 {
        let seq = SNAP_SEQ.fetch_add(1, Ordering::Relaxed);
        let candidate = tmp_dir.join(format!("hainbuch_asm_snap_{pid}_{seq}.{clean_ext}"));
        match std::fs::OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(&candidate)
        {
            Ok(mut file) => {
                if let Err(e) = file.write_all(bytes).and_then(|_| file.flush()) {
                    let _ = std::fs::remove_file(&candidate);
                    return Err(format!(
                        "failed to write immutable CAD snapshot '{}': {e}",
                        candidate.display()
                    ));
                }
                return Ok(TempSnapshotFile { path: candidate });
            }
            Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => continue,
            Err(e) => {
                return Err(format!(
                    "failed to create immutable CAD snapshot '{}': {e}",
                    candidate.display()
                ));
            }
        }
    }
    Err("exhausted unique temporary snapshot filenames for CAD import".into())
}

#[derive(Debug, Clone)]
struct StepFileMaterialInfo {
    material_status: crate::document::MaterialAssignmentStatus,
    verified_material: Option<MaterialKind>,
    provenance_detail: String,
    source_sha256: Option<String>,
    sidecar_sha256: Option<String>,
    sidecar_note: Option<String>,
}

fn resolve_step_file_material_from_snapshot(
    orig_path: &Path,
    raw_bytes: &[u8],
    actual_sha256: &str,
    sidecar: &SidecarBytesSnapshot,
    volume_mm3: f64,
    num_faces: u32,
) -> StepFileMaterialInfo {
    if !crate::document::is_step_cad_path(orig_path) {
        let ext = orig_path
            .extension()
            .and_then(|e| e.to_str())
            .unwrap_or("cad");
        return StepFileMaterialInfo {
            material_status: crate::document::MaterialAssignmentStatus::UnassignedUnknown,
            verified_material: None,
            provenance_detail: format!(
                "UnassignedUnknown: neutral CAD file '{}' (.{ext}) carries no verified material; explicit user assignment required",
                orig_path.display()
            ),
            source_sha256: Some(actual_sha256.to_string()),
            sidecar_sha256: None,
            sidecar_note: None,
        };
    }

    let step_txt = String::from_utf8_lossy(raw_bytes);
    let sem = crate::step_validation::parse_step_semantic_material(&step_txt);

    let sidecar_check = if !sidecar.present {
        crate::step_validation::StepSidecarMaterialCheck::NotPresent
    } else if let Some(ref err) = sidecar.read_error {
        crate::step_validation::StepSidecarMaterialCheck::Rejected {
            reason: err.clone(),
        }
    } else if let Some(ref sc_bytes) = sidecar.bytes {
        match create_temp_snapshot_file("pmi.json", sc_bytes) {
            Ok(snap_sc) => crate::step_validation::verify_step_material_sidecar(
                &snap_sc.path,
                actual_sha256,
                volume_mm3,
                num_faces,
            ),
            Err(e) => crate::step_validation::StepSidecarMaterialCheck::Rejected { reason: e },
        }
    } else {
        crate::step_validation::StepSidecarMaterialCheck::Rejected {
            reason: "sidecar bytes unavailable".into(),
        }
    };

    if let Some(step_mat) = sem.resolved_material {
        let sidecar_note = match sidecar_check {
            crate::step_validation::StepSidecarMaterialCheck::NotPresent => None,
            crate::step_validation::StepSidecarMaterialCheck::Verified {
                material: sc_mat,
                ..
            } => {
                if sc_mat == step_mat {
                    None
                } else {
                    Some(format!(
                        "Sidecar material ({sc_mat:?}) conflicts with verified ISO 10303 STEP semantic material ({step_mat:?}); STEP semantic material retained"
                    ))
                }
            }
            crate::step_validation::StepSidecarMaterialCheck::Rejected { reason } => Some(format!(
                "Sidecar rejected ({reason}); verified ISO 10303 STEP semantic material ({step_mat:?}) retained"
            )),
        };
        let detail = format!(
            "Verified ISO 10303-214/AP242 semantic material '{}' (density: {} g/cm³)",
            sem.primary_material_name
                .as_deref()
                .unwrap_or_else(|| step_mat.step_designation()),
            sem.density_g_cm3
                .map(|d| format!("{d:.4}"))
                .unwrap_or_else(|| format!("{:.2} [from designation]", step_mat.density_g_cm3()))
        );
        return StepFileMaterialInfo {
            material_status:
                crate::document::MaterialAssignmentStatus::ImportedStepSemanticVerified,
            verified_material: Some(step_mat),
            provenance_detail: detail,
            source_sha256: Some(actual_sha256.to_string()),
            sidecar_sha256: sidecar.sha256.clone(),
            sidecar_note,
        };
    }

    match sidecar_check {
        crate::step_validation::StepSidecarMaterialCheck::Verified {
            material: sidecar_mat,
            ..
        } if !sem.found_semantic_entities => StepFileMaterialInfo {
            material_status: crate::document::MaterialAssignmentStatus::ImportedSidecarVerified,
            verified_material: Some(sidecar_mat),
            provenance_detail: format!(
                "Verified cryptographic (step_sha256) + geometric (volume/faces) .pmi.json sidecar material: {}",
                sidecar_mat.name()
            ),
            source_sha256: Some(actual_sha256.to_string()),
            sidecar_sha256: sidecar.sha256.clone(),
            sidecar_note: None,
        },
        crate::step_validation::StepSidecarMaterialCheck::Verified {
            material: sidecar_mat,
            ..
        } => {
            let reason = format!(
                "Sidecar material ({sidecar_mat:?}) rejected because STEP file itself contained unresolved/conflicting ISO 10303 material entities ({})",
                sem.warnings
                    .iter()
                    .chain(sem.unit_errors.iter())
                    .cloned()
                    .collect::<Vec<_>>()
                    .join("; ")
            );
            StepFileMaterialInfo {
                material_status: crate::document::MaterialAssignmentStatus::UnassignedUnknown,
                verified_material: None,
                provenance_detail: format!(
                    "UnassignedUnknown: STEP semantic material could not be verified ({reason})"
                ),
                source_sha256: Some(actual_sha256.to_string()),
                sidecar_sha256: sidecar.sha256.clone(),
                sidecar_note: Some(reason),
            }
        }
        crate::step_validation::StepSidecarMaterialCheck::Rejected { reason } => {
            StepFileMaterialInfo {
                material_status: crate::document::MaterialAssignmentStatus::UnassignedUnknown,
                verified_material: None,
                provenance_detail: format!(
                    "UnassignedUnknown: no verified ISO 10303 STEP semantic material and sidecar rejected ({reason})"
                ),
                source_sha256: Some(actual_sha256.to_string()),
                sidecar_sha256: sidecar.sha256.clone(),
                sidecar_note: Some(reason),
            }
        }
        crate::step_validation::StepSidecarMaterialCheck::NotPresent => {
            let extra = sem
                .warnings
                .iter()
                .chain(sem.unit_errors.iter())
                .cloned()
                .collect::<Vec<_>>()
                .join("; ");
            let detail = if extra.is_empty() {
                "UnassignedUnknown: imported STEP file contains no ISO 10303 semantic material entities and no verified sidecar; explicit user material assignment required".to_string()
            } else {
                format!("UnassignedUnknown: STEP semantic material not verified ({extra})")
            };
            StepFileMaterialInfo {
                material_status: crate::document::MaterialAssignmentStatus::UnassignedUnknown,
                verified_material: None,
                provenance_detail: detail,
                source_sha256: Some(actual_sha256.to_string()),
                sidecar_sha256: sidecar.sha256.clone(),
                sidecar_note: None,
            }
        }
    }
}

/// Concurrent-swap fail-safe CAD import:
/// Reads the external CAD file bytes ONCE into memory (bounded regular-file read), computes the
/// exact SHA-256 of those bytes, writes an immutable temporary snapshot file for OpenCASCADE, and
/// parses ISO 10303 semantic material + verifies any companion `.pmi.json` sidecar against the
/// EXACT SAME bytes and imported geometry (`volume_mm3`, `num_faces`).
fn import_cad_snapshot_and_resolve_material(
    path: &Path,
) -> Result<
    (
        BrepSolid,
        MassProperties,
        SolidCacheKey,
        StepFileMaterialInfo,
    ),
    String,
> {
    let raw_bytes =
        crate::document::read_regular_file_bytes_bounded(path, MAX_ASSEMBLY_CAD_FILE_BYTES)?;
    let actual_sha256 = crate::drawing::sha256_hex(&raw_bytes);
    let sidecar = read_step_sidecar_snapshot(path);
    let ext = path
        .extension()
        .and_then(|e| e.to_str())
        .unwrap_or("step")
        .to_ascii_lowercase();
    let snap = create_temp_snapshot_file(&ext, &raw_bytes)?;
    let solid = crate::import_cad_file(&snap.path).map_err(|e| e.to_string())?;
    let mp = solid.mass_properties();
    let mat_info = resolve_step_file_material_from_snapshot(
        path,
        &raw_bytes,
        &actual_sha256,
        &sidecar,
        mp.volume_mm3,
        mp.num_faces,
    );
    let canonical_path = std::fs::canonicalize(path).unwrap_or_else(|_| path.to_path_buf());
    let key = SolidCacheKey::StepFile {
        canonical_path,
        file_sha256: actual_sha256,
        sidecar_present: sidecar.present,
        sidecar_sha256: sidecar.sha256,
    };
    Ok((solid, mp, key, mat_info))
}

#[derive(Debug, Clone, PartialEq, Eq, Hash)]
enum SolidCacheKey {
    EmbeddedPart {
        sha256: String,
    },
    StepFile {
        canonical_path: PathBuf,
        file_sha256: String,
        sidecar_present: bool,
        sidecar_sha256: Option<String>,
    },
}

#[derive(Debug, Clone, PartialEq, Eq, Hash)]
struct StepMaterialCacheKey {
    canonical_path: PathBuf,
    file_sha256: String,
    sidecar_present: bool,
    sidecar_sha256: Option<String>,
    volume_bits: u64,
    num_faces: u32,
}

struct CachedLocalPart {
    solid: BrepSolid,
    mass_props: MassProperties,
    meshes: Vec<(u64, RenderMesh)>,
    diagnostics: Vec<String>,
    step_material: Option<StepFileMaterialInfo>,
    last_used: u64,
}

struct AssemblySolidCache {
    entries: HashMap<SolidCacheKey, CachedLocalPart>,
    step_materials: HashMap<StepMaterialCacheKey, (StepFileMaterialInfo, u64)>,
    collision_reports: HashMap<String, (CollisionReport, u64)>,
    tick: u64,
    hits: u64,
    misses: u64,
}

impl AssemblySolidCache {
    fn new() -> Self {
        Self {
            entries: HashMap::new(),
            step_materials: HashMap::new(),
            collision_reports: HashMap::new(),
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

    fn insert_step_material_lru(&mut self, key: StepMaterialCacheKey, info: StepFileMaterialInfo) {
        let tick = self.next_tick();
        if !self.step_materials.contains_key(&key)
            && self.step_materials.len() >= MAX_ASSEMBLY_STEP_MATERIAL_CACHE_ENTRIES
        {
            if let Some(oldest_key) = self
                .step_materials
                .iter()
                .min_by_key(|(_, (_, lu))| *lu)
                .map(|(k, _)| k.clone())
            {
                self.step_materials.remove(&oldest_key);
            }
        }
        self.step_materials.insert(key, (info, tick));
    }

    fn insert_collision_lru(&mut self, key: String, rep: CollisionReport) {
        let tick = self.next_tick();
        if !self.collision_reports.contains_key(&key)
            && self.collision_reports.len() >= MAX_ASSEMBLY_COLLISION_CACHE_ENTRIES
        {
            if let Some(oldest_key) = self
                .collision_reports
                .iter()
                .min_by_key(|(_, (_, lu))| *lu)
                .map(|(k, _)| k.clone())
            {
                self.collision_reports.remove(&oldest_key);
            }
        }
        self.collision_reports.insert(key, (rep, tick));
    }
}

fn assembly_solid_cache() -> &'static Mutex<AssemblySolidCache> {
    static CACHE: OnceLock<Mutex<AssemblySolidCache>> = OnceLock::new();
    CACHE.get_or_init(|| Mutex::new(AssemblySolidCache::new()))
}

/// Returns `(cached_entries, cache_hits, cache_misses)` for the global assembly B-Rep cache.
pub fn assembly_solid_cache_stats() -> (usize, u64, u64) {
    match assembly_solid_cache().lock() {
        Ok(guard) => (guard.entries.len(), guard.hits, guard.misses),
        Err(_) => (0, 0, 0),
    }
}

/// Clears all in-memory cached assembly solids, STEP materials, and pairwise collision reports
/// (preserving monotonic hit/miss counters) so subsequent builds exercise persistent disk caches
/// or full cold rebuilds.
pub fn clear_assembly_solid_cache() {
    if let Ok(mut guard) = assembly_solid_cache().lock() {
        guard.entries.clear();
        guard.step_materials.clear();
        guard.collision_reports.clear();
    }
}

fn lookup_cached_collision_in_mem(pair_key: &str) -> Option<CollisionReport> {
    let mut guard = assembly_solid_cache().lock().ok()?;
    let tick = guard.next_tick();
    let entry = guard.collision_reports.get_mut(pair_key)?;
    entry.1 = tick;
    Some(entry.0)
}

fn store_cached_collision_in_mem(pair_key: String, report: CollisionReport) {
    if let Ok(mut guard) = assembly_solid_cache().lock() {
        guard.insert_collision_lru(pair_key, report);
    }
}

fn solid_cache_key_disk_fingerprints(key: &SolidCacheKey) -> (String, String, String) {
    match key {
        SolidCacheKey::EmbeddedPart { sha256 } => (
            format!("emb_brep_v1:{sha256}"),
            format!("emb_sha256:{sha256}"),
            format!("emb:{sha256}"),
        ),
        SolidCacheKey::StepFile { file_sha256, .. } => {
            let key_hash = crate::drawing::sha256_hex(format!("LDR_STEP_V2|{key:?}").as_bytes());
            (
                format!("step_brep_v1:{key_hash}"),
                format!("step_content_v2:{key_hash}"),
                format!("step:{file_sha256}"),
            )
        }
    }
}

fn u64_from_sha256_hex(hex: &str) -> u64 {
    let prefix = if hex.len() >= 16 { &hex[..16] } else { hex };
    let v = u64::from_str_radix(prefix, 16).unwrap_or(1);
    if v == 0 {
        1
    } else {
        v
    }
}

fn step_file_content_tag(path: &Path) -> String {
    let canon = std::fs::canonicalize(path).unwrap_or_else(|_| path.to_path_buf());
    let file_part = match streaming_sha256_regular_file_bounded(path, MAX_ASSEMBLY_CAD_FILE_BYTES) {
        Ok(sha) => format!("SHA256:{sha}"),
        Err(err) => format!("ERR:{err}"),
    };
    let sc = probe_step_sidecar_streaming(path);
    let sc_part = if sc.present {
        match sc.sha256 {
            Some(s) => format!("SC_SHA256:{s}"),
            None => format!(
                "SC_ERR:{}",
                sc.read_error.as_deref().unwrap_or("unreadable")
            ),
        }
    } else {
        "SC_NONE".to_string()
    };
    format!("STEP_CONTENT_V2|{}|{file_part}|{sc_part}", canon.display())
}

/// Computes a deterministic 256-bit SHA-256 content-addressed fingerprint over all
/// geometry-determining fields of a `PartDocument` (features, global parameters,
/// parameter bindings, rollback count, sorted `tnp_face_refs`, sorted `tnp_edge_refs`,
/// and content-bound SHA-256 digests of external `ImportedStep` files + sidecars).
fn embedded_part_geometry_sha256(part: &PartDocument) -> String {
    let mut tnp_faces: Vec<(&crate::FeatureId, &Vec<crate::tnp::TnpFaceKey>)> =
        part.tnp_face_refs.iter().collect();
    tnp_faces.sort_by_key(|(fid, _)| **fid);
    let mut tnp_edges: Vec<(&crate::FeatureId, &Vec<crate::tnp::TnpEdgeKey>)> =
        part.tnp_edge_refs.iter().collect();
    tnp_edges.sort_by_key(|(fid, _)| **fid);

    let mut canonical = String::with_capacity(512);
    match crate::cache::canonical_serde::to_canonical_value(&(
        &part.features,
        &part.parameters,
        &part.parameter_bindings,
        part.rollback_count,
        tnp_faces,
        tnp_edges,
    )) {
        Ok(val) => crate::cache::write_canonical_json(&val, &mut canonical),
        Err(err) => canonical.push_str(&format!(
            "__non_serializable:{err}:{:?}:{:?}",
            part.name, part.features
        )),
    }
    let mut bytes = canonical.into_bytes();
    // Mix content-bound external CAD file SHA-256 + companion sidecar SHA-256 for any unsuppressed
    // ImportedStep features so even same-size, same-mtime replacements invalidate cached solids!
    for feat in &part.features {
        if feat.suppressed {
            continue;
        }
        if let crate::FeatureKind::ImportedStep { path } = &feat.kind {
            bytes.extend_from_slice(b"|STEP_CONTENT:");
            bytes.extend_from_slice(step_file_content_tag(Path::new(path)).as_bytes());
        }
    }
    crate::drawing::sha256_hex(&bytes)
}

fn step_file_geometry_sha256(path: &Path) -> String {
    crate::drawing::sha256_hex(step_file_content_tag(path).as_bytes())
}

fn embedded_part_cache_key(part: &PartDocument) -> Option<SolidCacheKey> {
    Some(SolidCacheKey::EmbeddedPart {
        sha256: embedded_part_geometry_sha256(part),
    })
}

fn step_file_cache_key(path: &Path) -> Option<SolidCacheKey> {
    let file_sha256 =
        streaming_sha256_regular_file_bounded(path, MAX_ASSEMBLY_CAD_FILE_BYTES).ok()?;
    let sc = probe_step_sidecar_streaming(path);
    let canonical_path = std::fs::canonicalize(path).unwrap_or_else(|_| path.to_path_buf());
    Some(SolidCacheKey::StepFile {
        canonical_path,
        file_sha256,
        sidecar_present: sc.present,
        sidecar_sha256: sc.sha256,
    })
}

fn lookup_cached_step_material(
    key: &SolidCacheKey,
    volume_mm3: f64,
    num_faces: u32,
) -> Option<StepFileMaterialInfo> {
    let SolidCacheKey::StepFile {
        canonical_path,
        file_sha256,
        sidecar_present,
        sidecar_sha256,
    } = key
    else {
        return None;
    };
    let mkey = StepMaterialCacheKey {
        canonical_path: canonical_path.clone(),
        file_sha256: file_sha256.clone(),
        sidecar_present: *sidecar_present,
        sidecar_sha256: sidecar_sha256.clone(),
        volume_bits: volume_mm3.to_bits(),
        num_faces,
    };
    let mut guard = assembly_solid_cache().lock().ok()?;
    let tick = guard.next_tick();
    let entry = guard.step_materials.get_mut(&mkey)?;
    entry.1 = tick;
    Some(entry.0.clone())
}

fn store_cached_step_material(
    key: &SolidCacheKey,
    volume_mm3: f64,
    num_faces: u32,
    info: StepFileMaterialInfo,
) {
    let SolidCacheKey::StepFile {
        canonical_path,
        file_sha256,
        sidecar_present,
        sidecar_sha256,
    } = key
    else {
        return;
    };
    let mkey = StepMaterialCacheKey {
        canonical_path: canonical_path.clone(),
        file_sha256: file_sha256.clone(),
        sidecar_present: *sidecar_present,
        sidecar_sha256: sidecar_sha256.clone(),
        volume_bits: volume_mm3.to_bits(),
        num_faces,
    };
    if let Ok(mut guard) = assembly_solid_cache().lock() {
        guard.insert_step_material_lru(mkey, info);
    }
}

/// Resolves STEP material on a warm disk-LDR hit without re-importing OCCT B-Rep geometry.
fn resolve_or_cache_step_material_for_ldr_hit(
    path: &Path,
    probed_key: &SolidCacheKey,
    volume_mm3: f64,
    num_faces: u32,
) -> Option<StepFileMaterialInfo> {
    if let Some(cached) = lookup_cached_step_material(probed_key, volume_mm3, num_faces) {
        return Some(cached);
    }
    let SolidCacheKey::StepFile {
        file_sha256: expected_sha,
        ..
    } = probed_key
    else {
        return None;
    };
    let raw_bytes =
        crate::document::read_regular_file_bytes_bounded(path, MAX_ASSEMBLY_CAD_FILE_BYTES).ok()?;
    let actual_sha = crate::drawing::sha256_hex(&raw_bytes);
    if !actual_sha.eq_ignore_ascii_case(expected_sha) {
        // Concurrent file replacement occurred between disk-cache key probe and material read:
        // caller must fall back to full atomic snapshot import!
        return None;
    }
    let sidecar = read_step_sidecar_snapshot(path);
    let info = resolve_step_file_material_from_snapshot(
        path,
        &raw_bytes,
        &actual_sha,
        &sidecar,
        volume_mm3,
        num_faces,
    );
    store_cached_step_material(probed_key, volume_mm3, num_faces, info.clone());
    Some(info)
}

type CachedPartHit = (
    BrepSolid,
    MassProperties,
    Option<RenderMesh>,
    Vec<String>,
    Option<StepFileMaterialInfo>,
);

fn lookup_cached_part(key: &SolidCacheKey, deflection_bits: u64) -> Option<CachedPartHit> {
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
    let step_mat = entry.step_material.clone();
    guard.hits = guard.hits.wrapping_add(1);
    Some((solid, mp, mesh, diags, step_mat))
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
    step_material: Option<StepFileMaterialInfo>,
) {
    let Ok(solid_copy) = solid.deep_copy() else {
        return;
    };
    let mut meshes = Vec::new();
    if let Some(m) = mesh {
        meshes.push(m);
    }
    if let Some(ref sm) = step_material {
        store_cached_step_material(
            &key,
            mass_props.volume_mm3,
            mass_props.num_faces,
            sm.clone(),
        );
    }
    if let Ok(mut guard) = assembly_solid_cache().lock() {
        guard.insert_lru(
            key,
            CachedLocalPart {
                solid: solid_copy,
                mass_props,
                meshes,
                diagnostics,
                step_material,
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

pub(crate) fn compute_leaf_material_provenance_sha256(
    leaf_id: &str,
    material_status: crate::document::MaterialAssignmentStatus,
    verified_material: Option<MaterialKind>,
    source_sha256: Option<&str>,
    sidecar_sha256: Option<&str>,
    source_drift_detected: bool,
) -> String {
    let mut canonical = String::with_capacity(256);
    let tuple = (
        leaf_id,
        material_status.as_str(),
        verified_material,
        source_sha256,
        sidecar_sha256,
        source_drift_detected,
    );
    match crate::cache::canonical_serde::to_canonical_value(&tuple) {
        Ok(val) => crate::cache::write_canonical_json(&val, &mut canonical),
        Err(_) => canonical.push_str(&format!(
            "{leaf_id}|{}|{verified_material:?}|{source_sha256:?}|{sidecar_sha256:?}|{source_drift_detected}",
            material_status.as_str()
        )),
    }
    crate::drawing::sha256_hex(canonical.as_bytes())
}

#[derive(Debug, Clone)]
struct ResolvedLeafMaterial {
    material_status: crate::document::MaterialAssignmentStatus,
    verified_material: Option<MaterialKind>,
    material_name: String,
    density_g_cm3: Option<f64>,
    provenance_detail: String,
    source_sha256: Option<String>,
    sidecar_sha256: Option<String>,
    source_drift_detected: bool,
    warning: Option<String>,
    extra_diagnostic: Option<String>,
}

fn compute_linked_sources_binding_digest(part: &PartDocument) -> Result<Option<String>, String> {
    let limit = part
        .rollback_count
        .unwrap_or(part.features.len())
        .min(part.features.len());
    let mut shas: Vec<String> = Vec::new();
    for feat in &part.features[..limit] {
        if feat.suppressed {
            continue;
        }
        if let crate::FeatureKind::ImportedStep { path } = &feat.kind {
            let sha = streaming_sha256_regular_file_bounded(
                Path::new(path),
                MAX_ASSEMBLY_CAD_FILE_BYTES,
            )?;
            shas.push(sha);
        }
    }
    match shas.len() {
        0 => Ok(None),
        1 => Ok(shas.into_iter().next()),
        _ => {
            let joined = format!("MULTI_LINKED|{}", shas.join("|"));
            Ok(Some(crate::drawing::sha256_hex(joined.as_bytes())))
        }
    }
}

fn resolve_step_component_material(
    display_name: &str,
    path: &Path,
    comp_material_override: Option<MaterialKind>,
    override_bound_sha256: Option<&str>,
    file_info: &StepFileMaterialInfo,
) -> ResolvedLeafMaterial {
    use crate::document::MaterialAssignmentStatus;

    if let Some(override_mat) = comp_material_override {
        match (override_bound_sha256, file_info.source_sha256.as_deref()) {
            (Some(bound), Some(live)) if bound.eq_ignore_ascii_case(live) => {
                return ResolvedLeafMaterial {
                    material_status: MaterialAssignmentStatus::ExplicitUserAssigned,
                    verified_material: Some(override_mat),
                    material_name: override_mat.name().to_string(),
                    density_g_cm3: Some(override_mat.density_g_cm3()),
                    provenance_detail: format!(
                        "Explicit user component override ({}) bound to external source SHA-256 {}",
                        override_mat.name(),
                        live
                    ),
                    source_sha256: file_info.source_sha256.clone(),
                    sidecar_sha256: file_info.sidecar_sha256.clone(),
                    source_drift_detected: false,
                    warning: None,
                    extra_diagnostic: None,
                };
            }
            (Some(bound), Some(live)) => {
                let detail = format!(
                    "Explicit material override ({override_mat:?}) invalidated: external CAD file '{}' content changed (bound SHA-256 {bound} != live SHA-256 {live}); explicit re-confirmation required",
                    path.display()
                );
                let warn = format!("{display_name}: {detail}");
                return ResolvedLeafMaterial {
                    material_status: MaterialAssignmentStatus::UnassignedUnknown,
                    verified_material: None,
                    material_name: UNVERIFIED_MATERIAL_DISPLAY_LABEL.to_string(),
                    density_g_cm3: None,
                    provenance_detail: detail,
                    source_sha256: file_info.source_sha256.clone(),
                    sidecar_sha256: file_info.sidecar_sha256.clone(),
                    source_drift_detected: true,
                    warning: Some(warn),
                    extra_diagnostic: None,
                };
            }
            (Some(bound), None) => {
                let detail = format!(
                    "Explicit material override ({override_mat:?}) invalidated: external CAD file '{}' unreadable (bound SHA-256 {bound})",
                    path.display()
                );
                let warn = format!("{display_name}: {detail}");
                return ResolvedLeafMaterial {
                    material_status: MaterialAssignmentStatus::UnassignedUnknown,
                    verified_material: None,
                    material_name: UNVERIFIED_MATERIAL_DISPLAY_LABEL.to_string(),
                    density_g_cm3: None,
                    provenance_detail: detail,
                    source_sha256: None,
                    sidecar_sha256: file_info.sidecar_sha256.clone(),
                    source_drift_detected: true,
                    warning: Some(warn),
                    extra_diagnostic: None,
                };
            }
            (None, _) => {
                let detail = format!(
                    "Explicit material override ({override_mat:?}) on external CAD file '{}' lacks cryptographic source SHA-256 binding; call assign_component_material_explicit() to bind to current file bytes",
                    path.display()
                );
                let warn = format!("{display_name}: {detail}");
                return ResolvedLeafMaterial {
                    material_status: MaterialAssignmentStatus::UnassignedUnknown,
                    verified_material: None,
                    material_name: UNVERIFIED_MATERIAL_DISPLAY_LABEL.to_string(),
                    density_g_cm3: None,
                    provenance_detail: detail,
                    source_sha256: file_info.source_sha256.clone(),
                    sidecar_sha256: file_info.sidecar_sha256.clone(),
                    source_drift_detected: true,
                    warning: Some(warn),
                    extra_diagnostic: None,
                };
            }
        }
    }

    if file_info.material_status.is_verified() {
        if let Some(mat) = file_info.verified_material {
            return ResolvedLeafMaterial {
                material_status: file_info.material_status,
                verified_material: Some(mat),
                material_name: mat.name().to_string(),
                density_g_cm3: Some(mat.density_g_cm3()),
                provenance_detail: file_info.provenance_detail.clone(),
                source_sha256: file_info.source_sha256.clone(),
                sidecar_sha256: file_info.sidecar_sha256.clone(),
                source_drift_detected: false,
                warning: None,
                extra_diagnostic: file_info
                    .sidecar_note
                    .as_ref()
                    .map(|n| format!("{display_name}: {n}")),
            };
        }
    }

    let warn = format!(
        "{display_name}: kein verifizierter Werkstoff ({}) — kein stillschweigender Stahl-Fallback; explizite Werkstoffzuweisung erforderlich",
        file_info.provenance_detail
    );
    ResolvedLeafMaterial {
        material_status: MaterialAssignmentStatus::UnassignedUnknown,
        verified_material: None,
        material_name: UNVERIFIED_MATERIAL_DISPLAY_LABEL.to_string(),
        density_g_cm3: None,
        provenance_detail: file_info.provenance_detail.clone(),
        source_sha256: file_info.source_sha256.clone(),
        sidecar_sha256: file_info.sidecar_sha256.clone(),
        source_drift_detected: false,
        warning: Some(warn),
        extra_diagnostic: None,
    }
}

fn resolve_embedded_component_material(
    display_name: &str,
    part: &PartDocument,
    comp_material_override: Option<MaterialKind>,
    override_bound_sha256: Option<&str>,
    rebuild_out_opt: Option<&crate::RebuildOutput>,
    cached_mp_opt: Option<&MassProperties>,
) -> ResolvedLeafMaterial {
    use crate::document::MaterialAssignmentStatus;

    let is_legacy = part.is_legacy_unbound_neutral_import();
    let has_linked = part.has_external_linked_cad_sources();
    let empty_reports: HashMap<
        crate::FeatureId,
        crate::step_validation::StepImportEvaluationReport,
    > = HashMap::new();
    let link_audit = if let Some(out) = rebuild_out_opt {
        part.audit_linked_cad_sources(Some(out))
    } else if let Some(mp) = cached_mp_opt {
        part.audit_linked_cad_sources_from_parts(Some((true, *mp, &empty_reports)))
    } else {
        part.audit_linked_cad_sources(None)
    };

    let source_sha256 = link_audit
        .entries
        .first()
        .and_then(|e| e.live_source_sha256.clone())
        .or_else(|| {
            part.material_provenance
                .as_ref()
                .and_then(|p| p.linked_source_sha256.clone())
        });
    let sidecar_sha256 = link_audit
        .entries
        .first()
        .and_then(|e| e.live_sidecar_sha256.clone())
        .or_else(|| {
            part.material_provenance
                .as_ref()
                .and_then(|p| p.linked_sidecar_sha256.clone())
        });

    if let Some(override_mat) = comp_material_override {
        if !has_linked {
            return ResolvedLeafMaterial {
                material_status: MaterialAssignmentStatus::ExplicitUserAssigned,
                verified_material: Some(override_mat),
                material_name: override_mat.name().to_string(),
                density_g_cm3: Some(override_mat.density_g_cm3()),
                provenance_detail: format!(
                    "Explicit user component material override on native part: {}",
                    override_mat.name()
                ),
                source_sha256: None,
                sidecar_sha256: None,
                source_drift_detected: false,
                warning: None,
                extra_diagnostic: None,
            };
        }

        if let Some(bound_sha) = override_bound_sha256 {
            let live_digest = compute_linked_sources_binding_digest(part);
            match live_digest {
                Ok(Some(live)) if bound_sha.eq_ignore_ascii_case(&live) => {
                    return ResolvedLeafMaterial {
                        material_status: MaterialAssignmentStatus::ExplicitUserAssigned,
                        verified_material: Some(override_mat),
                        material_name: override_mat.name().to_string(),
                        density_g_cm3: Some(override_mat.density_g_cm3()),
                        provenance_detail: format!(
                            "Explicit user component override ({}) bound to linked external CAD SHA-256 {}",
                            override_mat.name(),
                            live
                        ),
                        source_sha256: Some(live),
                        sidecar_sha256,
                        source_drift_detected: false,
                        warning: None,
                        extra_diagnostic: None,
                    };
                }
                Ok(live_opt) => {
                    let detail = format!(
                        "Explicit material override ({override_mat:?}) invalidated: linked external CAD source changed (bound SHA-256 {bound_sha} != live {})",
                        live_opt.as_deref().unwrap_or("missing")
                    );
                    let warn = format!("{display_name}: {detail}");
                    return ResolvedLeafMaterial {
                        material_status: MaterialAssignmentStatus::UnassignedUnknown,
                        verified_material: None,
                        material_name: UNVERIFIED_MATERIAL_DISPLAY_LABEL.to_string(),
                        density_g_cm3: None,
                        provenance_detail: detail,
                        source_sha256: live_opt.or(source_sha256),
                        sidecar_sha256,
                        source_drift_detected: true,
                        warning: Some(warn),
                        extra_diagnostic: None,
                    };
                }
                Err(read_err) => {
                    let detail = format!(
                        "Explicit material override ({override_mat:?}) invalidated: linked external CAD source unreadable ({read_err})"
                    );
                    let warn = format!("{display_name}: {detail}");
                    return ResolvedLeafMaterial {
                        material_status: MaterialAssignmentStatus::UnassignedUnknown,
                        verified_material: None,
                        material_name: UNVERIFIED_MATERIAL_DISPLAY_LABEL.to_string(),
                        density_g_cm3: None,
                        provenance_detail: detail,
                        source_sha256,
                        sidecar_sha256,
                        source_drift_detected: true,
                        warning: Some(warn),
                        extra_diagnostic: None,
                    };
                }
            }
        }

        let detail = format!(
            "Explicit material override ({override_mat:?}) on linked embedded CAD component '{display_name}' lacks cryptographic source SHA-256 binding; call assign_component_material_explicit() to bind to current linked file bytes"
        );
        let warn = format!("{display_name}: {detail}");
        return ResolvedLeafMaterial {
            material_status: MaterialAssignmentStatus::UnassignedUnknown,
            verified_material: None,
            material_name: UNVERIFIED_MATERIAL_DISPLAY_LABEL.to_string(),
            density_g_cm3: None,
            provenance_detail: detail,
            source_sha256,
            sidecar_sha256,
            source_drift_detected: true,
            warning: Some(warn),
            extra_diagnostic: None,
        };
    }

    if is_legacy {
        let eff = part.material_provenance_effective();
        let detail = eff.source_detail;
        let warn = format!(
            "{display_name}: Legacy-Neutral-CAD-Import ohne verifizierten Werkstoffstatus ({detail}) — kein stillschweigender Stahl-Fallback"
        );
        return ResolvedLeafMaterial {
            material_status: MaterialAssignmentStatus::UnassignedUnknown,
            verified_material: None,
            material_name: UNVERIFIED_MATERIAL_DISPLAY_LABEL.to_string(),
            density_g_cm3: None,
            provenance_detail: detail,
            source_sha256,
            sidecar_sha256,
            source_drift_detected: true,
            warning: Some(warn),
            extra_diagnostic: None,
        };
    }

    if link_audit.drift_detected {
        let detail = link_audit.drift_reason.unwrap_or_else(|| {
            "Linked external CAD source drift detected; explicit user re-confirmation required"
                .to_string()
        });
        let warn = format!(
            "{display_name}: verknuepfte externe CAD-Quelle abgewichen ({detail}) — Werkstoff auf UnassignedUnknown zurueckgesetzt"
        );
        return ResolvedLeafMaterial {
            material_status: MaterialAssignmentStatus::UnassignedUnknown,
            verified_material: None,
            material_name: UNVERIFIED_MATERIAL_DISPLAY_LABEL.to_string(),
            density_g_cm3: None,
            provenance_detail: detail,
            source_sha256,
            sidecar_sha256,
            source_drift_detected: true,
            warning: Some(warn),
            extra_diagnostic: None,
        };
    }

    if part.has_verified_material() && link_audit.effective_material_verified {
        if let Some(mat) = part.verified_material() {
            let eff_prov = part.material_provenance_effective();
            return ResolvedLeafMaterial {
                material_status: link_audit.effective_material_status,
                verified_material: Some(mat),
                material_name: mat.name().to_string(),
                density_g_cm3: Some(mat.density_g_cm3()),
                provenance_detail: eff_prov.source_detail,
                source_sha256,
                sidecar_sha256,
                source_drift_detected: false,
                warning: None,
                extra_diagnostic: None,
            };
        }
    }

    let eff_prov = part.material_provenance_effective();
    let detail = eff_prov.source_detail;
    let warn = format!(
        "{display_name}: Bauteilwerkstoff nicht verifiziert (UnassignedUnknown: {detail}) — kein stillschweigender Stahl-Fallback; explizite Werkstoffzuweisung erforderlich"
    );
    ResolvedLeafMaterial {
        material_status: MaterialAssignmentStatus::UnassignedUnknown,
        verified_material: None,
        material_name: UNVERIFIED_MATERIAL_DISPLAY_LABEL.to_string(),
        density_g_cm3: None,
        provenance_detail: detail,
        source_sha256,
        sidecar_sha256,
        source_drift_detected: eff_prov.source_drift_detected,
        warning: Some(warn),
        extra_diagnostic: None,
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
    /// Component depends on free nullspace coordinates in a large coupled cluster (`rem > 64`),
    /// so it is guaranteed NOT fixed, but exact local DOF projection exceeded the sparse basis cap.
    Unverified,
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
    PartiallyRedundant,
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
    /// Number of active scalar constraint equations contributed by this mate.
    #[serde(default)]
    pub active_equation_count: usize,
    /// Number of independent (essential) rank equations contributed by this mate.
    #[serde(default)]
    pub independent_rank_contribution: usize,
    /// Number of redundant scalar equations overlapped with other mates.
    #[serde(default)]
    pub redundant_equation_count: usize,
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

/// Honest, fail-closed verification status of a kinematic motion study.
///
/// Only [`MotionStudyStatus::VerifiedRange`] certifies continuous collision-free coverage across
/// the full requested sweep range; every other state explicitly prevents false-green sign-off.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum MotionStudyStatus {
    Colliding,
    VerifiedRange,
    SampledOnly,
    #[default]
    IncompleteUnverified,
    Cancelled,
    Failed,
}

impl MotionStudyStatus {
    /// Human-readable German status label for Desktop UI & audit reports.
    pub fn label_de(self) -> &'static str {
        match self {
            Self::Colliding => "KOLLISION ERKANNT",
            Self::VerifiedRange => "BEREICH KONSERVATIV GEPRUEFT (KEINE KOLLISION)",
            Self::SampledOnly => "NUR STICHPROBEN GEPRUEFT (ZWISCHENRAEUME UNGEPRUEFT)",
            Self::IncompleteUnverified => "UNVOLLSTAENDIG / NICHT VERIFIZIERT",
            Self::Cancelled => "ABGEBROCHEN",
            Self::Failed => "FEHLGESCHLAGEN",
        }
    }

    /// Returns `true` ONLY when continuous conservative interval certification succeeded across
    /// 100% of the requested motion range with zero collisions, zero invalid frames, and zero
    /// mate/kinematic violations.
    pub fn is_collision_free_verified(self) -> bool {
        matches!(self, Self::VerifiedRange)
    }
}

/// Coverage strategy for kinematic motion studies.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum MotionCoverageMode {
    /// Mathematically conservative Lipschitz interval certification with adaptive bisection.
    #[default]
    ConservativeInterval,
    /// Evaluates only discrete sample frames without certifying the gaps between samples.
    DiscreteSamplesOnly,
}

impl MotionCoverageMode {
    pub fn label_de(self) -> &'static str {
        match self {
            Self::ConservativeInterval => "Konservative Intervallpruefung",
            Self::DiscreteSamplesOnly => "Nur Stichproben",
        }
    }
}

fn default_motion_min_interval_tol() -> f64 {
    0.05
}

fn default_motion_clearance_safety_margin_mm() -> f64 {
    1e-3
}

fn default_motion_max_adaptive_evals() -> usize {
    256
}

fn default_motion_kinematic_lin_tol_mm() -> f64 {
    0.5
}

fn default_motion_kinematic_ang_tol_deg() -> f64 {
    1.0
}

fn default_true_serde() -> bool {
    true
}

/// Complete configuration for [`run_motion_study_with_config`].
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MotionStudyConfig {
    /// Exact unambiguous component ID (preferred over string selector).
    #[serde(default)]
    pub target_component_id: Option<ComponentId>,
    /// Fallback selector (numeric ID, exact leaf path, or unique component name).
    #[serde(default)]
    pub target_component_selector: String,
    pub axis_origin: [f64; 3],
    pub axis_dir: [f64; 3],
    pub kind: MotionKind,
    pub start_val: f64,
    pub end_val: f64,
    pub steps: usize,
    #[serde(default)]
    pub coverage_mode: MotionCoverageMode,
    #[serde(default = "default_motion_min_interval_tol")]
    pub min_interval_tol: f64,
    #[serde(default = "default_motion_clearance_safety_margin_mm")]
    pub clearance_safety_margin_mm: f64,
    #[serde(default = "default_motion_max_adaptive_evals")]
    pub max_adaptive_evals: usize,
    #[serde(default = "default_motion_kinematic_lin_tol_mm")]
    pub kinematic_lin_tol_mm: f64,
    #[serde(default = "default_motion_kinematic_ang_tol_deg")]
    pub kinematic_ang_tol_deg: f64,
    #[serde(default)]
    pub allow_fixed_target: bool,
}

impl Default for MotionStudyConfig {
    fn default() -> Self {
        Self {
            target_component_id: None,
            target_component_selector: String::new(),
            axis_origin: [0.0; 3],
            axis_dir: [0.0, 1.0, 0.0],
            kind: MotionKind::TranslateMm,
            start_val: 0.0,
            end_val: 20.0,
            steps: 9,
            coverage_mode: MotionCoverageMode::ConservativeInterval,
            min_interval_tol: default_motion_min_interval_tol(),
            clearance_safety_margin_mm: default_motion_clearance_safety_margin_mm(),
            max_adaptive_evals: default_motion_max_adaptive_evals(),
            kinematic_lin_tol_mm: default_motion_kinematic_lin_tol_mm(),
            kinematic_ang_tol_deg: default_motion_kinematic_ang_tol_deg(),
            allow_fixed_target: false,
        }
    }
}

impl MotionStudyConfig {
    /// Builds a conservative-interval configuration targeting an exact [`ComponentId`].
    #[allow(clippy::too_many_arguments)]
    pub fn for_component_id(
        target_component_id: ComponentId,
        axis_origin: [f64; 3],
        axis_dir: [f64; 3],
        kind: MotionKind,
        start_val: f64,
        end_val: f64,
        steps: usize,
    ) -> Self {
        Self {
            target_component_id: Some(target_component_id),
            target_component_selector: target_component_id.to_string(),
            axis_origin,
            axis_dir,
            kind,
            start_val,
            end_val,
            steps,
            ..Self::default()
        }
    }

    /// Builds a conservative-interval configuration targeting a string selector.
    #[allow(clippy::too_many_arguments)]
    pub fn for_selector(
        selector: impl Into<String>,
        axis_origin: [f64; 3],
        axis_dir: [f64; 3],
        kind: MotionKind,
        start_val: f64,
        end_val: f64,
        steps: usize,
    ) -> Self {
        Self {
            target_component_id: None,
            target_component_selector: selector.into(),
            axis_origin,
            axis_dir,
            kind,
            start_val,
            end_val,
            steps,
            ..Self::default()
        }
    }

    /// Deterministic SHA-256 fingerprint over all configuration parameters (including non-finite floats).
    pub fn canonical_sha256(&self) -> String {
        fn enc_f64(v: f64) -> String {
            if v.is_finite() {
                let norm = if v == 0.0 { 0.0_f64 } else { v };
                format!("{:016x}", norm.to_bits())
            } else if v.is_nan() {
                "NaN".to_string()
            } else if v.is_sign_positive() {
                "+Inf".to_string()
            } else {
                "-Inf".to_string()
            }
        }
        let kind_tag = match self.kind {
            MotionKind::RotateDeg => "rotate_deg",
            MotionKind::TranslateMm => "translate_mm",
        };
        let mode_tag = match self.coverage_mode {
            MotionCoverageMode::ConservativeInterval => "conservative_interval",
            MotionCoverageMode::DiscreteSamplesOnly => "discrete_samples_only",
        };
        let payload = format!(
            "v1|id:{:?}|sel:{}|orig:{},{},{}|dir:{},{},{}|kind:{}|start:{}|end:{}|steps:{}|mode:{}|tol:{}|margin:{}|budget:{}|klin:{}|kang:{}|allow_fixed:{}",
            self.target_component_id,
            self.target_component_selector,
            enc_f64(self.axis_origin[0]),
            enc_f64(self.axis_origin[1]),
            enc_f64(self.axis_origin[2]),
            enc_f64(self.axis_dir[0]),
            enc_f64(self.axis_dir[1]),
            enc_f64(self.axis_dir[2]),
            kind_tag,
            enc_f64(self.start_val),
            enc_f64(self.end_val),
            self.steps,
            mode_tag,
            enc_f64(self.min_interval_tol),
            enc_f64(self.clearance_safety_margin_mm),
            self.max_adaptive_evals,
            enc_f64(self.kinematic_lin_tol_mm),
            enc_f64(self.kinematic_ang_tol_deg),
            self.allow_fixed_target,
        );
        crate::drawing::sha256_hex(payload.as_bytes())
    }
}

/// Content-addressed request provenance tying a [`MotionStudyReport`] to the exact assembly
/// document, solved baseline geometry/poses, resolved target component, and study parameters.
#[derive(Debug, Clone, PartialEq, Eq, Default, Serialize, Deserialize)]
pub struct MotionStudyRequestIdentity {
    pub assembly_name: String,
    pub assembly_content_hash: String,
    pub base_geometry_pose_sha256: String,
    pub target_component_id: Option<ComponentId>,
    pub target_leaf_path: String,
    pub config_sha256: String,
    pub combined_sha256: String,
}

impl MotionStudyRequestIdentity {
    /// Computes the deterministic provenance identity for `(doc, base_out, cfg)`.
    pub fn compute(
        doc: &AssemblyDocument,
        base_out: Option<&AssemblyBuildOutput>,
        cfg: &MotionStudyConfig,
    ) -> Self {
        let assembly_name = doc.name.clone();
        let assembly_content_hash = compute_motion_assembly_content_hash(doc);
        let base_geometry_pose_sha256 = compute_motion_base_geometry_pose_sha256(doc, base_out);
        let (target_component_id, target_leaf_path) =
            preview_motion_target_identity(doc, base_out, cfg);
        let config_sha256 = cfg.canonical_sha256();
        let combined_payload = format!(
            "motion_req_v1|name:{}|asm:{}|base:{}|tid:{:?}|leaf:{}|cfg:{}",
            assembly_name,
            assembly_content_hash,
            base_geometry_pose_sha256,
            target_component_id,
            target_leaf_path,
            config_sha256,
        );
        let combined_sha256 = crate::drawing::sha256_hex(combined_payload.as_bytes());
        Self {
            assembly_name,
            assembly_content_hash,
            base_geometry_pose_sha256,
            target_component_id,
            target_leaf_path,
            config_sha256,
            combined_sha256,
        }
    }

    /// Returns human-readable German drift reasons comparing `self` (captured) against `live`.
    /// Returns an empty vector iff `self == live`.
    pub fn diff_reasons_de(&self, live: &Self) -> Vec<String> {
        let mut reasons = Vec::new();
        if self.assembly_name != live.assembly_name {
            reasons.push(format!(
                "Baugruppe gewechselt ('{}' -> '{}')",
                self.assembly_name, live.assembly_name
            ));
        }
        if self.assembly_content_hash != live.assembly_content_hash {
            reasons.push(
                "Baugruppen-Dokument geaendert (Komponenten, Positionen, Verknuepfungen oder Undo/Redo)"
                    .to_string(),
            );
        }
        if self.base_geometry_pose_sha256 != live.base_geometry_pose_sha256 {
            reasons.push("Aufgebaute Baugruppen-Geometrie oder Basis-Posen geaendert".to_string());
        }
        if self.target_component_id != live.target_component_id
            || self.target_leaf_path != live.target_leaf_path
        {
            reasons.push(format!(
                "Zielkomponente geaendert ('{}' -> '{}')",
                self.target_leaf_path, live.target_leaf_path
            ));
        }
        if self.config_sha256 != live.config_sha256 {
            reasons.push(
                "Bewegungsstudien-Parameter geaendert (Achse, Bereich, Schritte oder Abdeckungsmodus)"
                    .to_string(),
            );
        }
        if reasons.is_empty() && self.combined_sha256 != live.combined_sha256 {
            reasons.push("Bewegungsstudien-Anfrage-Identitaet geaendert".to_string());
        }
        reasons
    }
}

/// Exact geometric witness for a detected collision during a motion study.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MotionCollisionDetail {
    pub value: f64,
    pub interval: Option<(f64, f64)>,
    pub comp_a_id: ComponentId,
    pub comp_a_name: String,
    pub comp_b_id: ComponentId,
    pub comp_b_name: String,
    pub min_distance_mm: f64,
    pub interference_volume_mm3: f64,
    pub point_a_mm: [f64; 3],
    pub point_b_mm: [f64; 3],
    pub interval_tolerance: f64,
}

/// Honest wall-clock timing split separating baseline rebuild, OCCT kernel mutex wait, and compute.
#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
pub struct MotionTimingBreakdown {
    pub total_elapsed_ms: f64,
    pub base_build_ms: f64,
    pub occt_mutex_wait_ms: f64,
    pub compute_ms: f64,
}

/// Per-frame collision & clearance evaluation produced by [`run_motion_study`] / [`run_motion_study_with_config`].
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MotionFrameResult {
    pub step_index: usize,
    pub value: f64,
    pub has_collision: bool,
    pub collision_count: usize,
    pub max_interference_volume_mm3: f64,
    pub min_clearance_mm: Option<f64>,
    pub colliding_pairs: Vec<(String, String)>,
    #[serde(default = "default_true_serde")]
    pub valid: bool,
    #[serde(default)]
    pub invalid_reason: Option<String>,
    #[serde(default)]
    pub kinematic_lin_residual_mm: Option<f64>,
    #[serde(default)]
    pub kinematic_ang_residual_deg: Option<f64>,
    #[serde(default)]
    pub target_pose_translation_mm: [f64; 3],
    #[serde(default)]
    pub target_pose_rotation_deg: [f64; 3],
    #[serde(default)]
    pub follower_poses: Vec<(ComponentId, [f64; 3], [f64; 3])>,
    #[serde(default)]
    pub min_clearance_pair: Option<(String, String)>,
    #[serde(default)]
    pub min_clearance_points_mm: Option<([f64; 3], [f64; 3])>,
}

/// Full multi-frame kinematic sweep report returned by [`run_motion_study`] / [`run_motion_study_with_config`].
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
    #[serde(default)]
    pub status: MotionStudyStatus,
    #[serde(default)]
    pub coverage_mode: MotionCoverageMode,
    #[serde(default)]
    pub resolved_component_id: Option<ComponentId>,
    #[serde(default)]
    pub target_leaf_path: String,
    #[serde(default)]
    pub request_identity: Option<MotionStudyRequestIdentity>,
    #[serde(default)]
    pub valid_frame_count: usize,
    #[serde(default)]
    pub invalid_frame_count: usize,
    #[serde(default)]
    pub adaptive_eval_count: usize,
    #[serde(default)]
    pub certified_interval_count: usize,
    #[serde(default)]
    pub uncertified_interval_count: usize,
    #[serde(default)]
    pub first_collision_detail: Option<MotionCollisionDetail>,
    #[serde(default)]
    pub coverage_summary_de: String,
    #[serde(default)]
    pub unverified_reasons: Vec<String>,
    #[serde(default)]
    pub timing: MotionTimingBreakdown,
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
    /// Cryptographic SHA-256 bindings keyed by `ComponentId` recording the exact external CAD
    /// source file SHA-256 observed when an explicit component material override (`comp.material`)
    /// was assigned via [`Self::assign_component_material_explicit`]. Invalidated fail-closed if
    /// the external file bytes change on disk.
    #[serde(default, skip_serializing_if = "HashMap::is_empty")]
    pub component_material_source_bindings: HashMap<ComponentId, String>,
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

/// Content-addressed `Weak`-backed deduplication pool for immutable [`PartDocument`] snapshots.
///
/// Allows multi-step Undo/Redo snapshot stacks on large assemblies (`N = 48..256+` instances
/// sharing a few unique parametric parts) to share one `Arc<PartDocument>` per unique part
/// content across all retained snapshots without breaking [`ComponentSource::EmbeddedPart`]
/// ownership or leaking evicted snapshots.
#[derive(Debug, Default)]
pub struct PartInternPool {
    entries: HashMap<String, std::sync::Weak<PartDocument>>,
}

impl PartInternPool {
    pub fn new() -> Self {
        Self::default()
    }

    /// Interns `part` by exact SHA-256 over its complete serialized JSON representation,
    /// returning a shared `Arc<PartDocument>` when an identical live entry already exists.
    pub fn intern(&mut self, part: &PartDocument) -> std::sync::Arc<PartDocument> {
        let Ok(bytes) = serde_json::to_vec(part) else {
            return std::sync::Arc::new(part.clone());
        };
        let key = crate::drawing::sha256_hex(&bytes);
        if let Some(existing) = self.entries.get(&key).and_then(std::sync::Weak::upgrade) {
            return existing;
        }
        if self.entries.len() >= 256 {
            self.entries.retain(|_, w| w.strong_count() > 0);
        }
        let arc = std::sync::Arc::new(part.clone());
        self.entries.insert(key, std::sync::Arc::downgrade(&arc));
        arc
    }

    /// Number of currently live (strongly referenced) deduplicated `PartDocument` entries.
    pub fn live_count(&self) -> usize {
        self.entries
            .values()
            .filter(|w| w.strong_count() > 0)
            .count()
    }

    /// Drops expired weak references from the pool.
    pub fn prune_expired(&mut self) {
        self.entries.retain(|_, w| w.strong_count() > 0);
    }
}

#[derive(Debug, Clone)]
enum CompactComponentSource {
    EmbeddedPart(std::sync::Arc<PartDocument>),
    StepFile { path: PathBuf },
    SubAssembly(std::sync::Arc<CompactAssemblySnapshot>),
}

#[derive(Debug, Clone)]
struct CompactAssemblyComponent {
    id: ComponentId,
    name: String,
    part_number: String,
    source: CompactComponentSource,
    translation_mm: [f64; 3],
    rotation_deg: [f64; 3],
    fixed: bool,
    flexible: bool,
    suppressed: bool,
    color: [f32; 3],
    material: Option<MaterialKind>,
}

/// Lossless, structurally shared Undo/Redo snapshot of an [`AssemblyDocument`].
///
/// Shares identical [`PartDocument`] payloads via `Arc<PartDocument>` across instances and
/// snapshot history while preserving every component, subassembly, mate, pattern, assembly
/// feature, in-context link, configuration, and private monotonic ID counter bit-for-bit.
#[derive(Debug, Clone)]
pub struct CompactAssemblySnapshot {
    schema_version: u32,
    name: String,
    components: Vec<CompactAssemblyComponent>,
    mates: Vec<AssemblyMate>,
    patterns: Vec<AssemblyPattern>,
    assembly_features: Vec<AssemblyFeature>,
    in_context_links: Vec<InContextLink>,
    configurations: Vec<AssemblyConfiguration>,
    active_configuration: Option<String>,
    exploded_factor: f64,
    component_material_source_bindings: HashMap<ComponentId, String>,
    next_comp_id: ComponentId,
    next_mate_id: MateId,
    next_pattern_id: u32,
    next_link_id: u32,
}

impl AssemblyDocument {
    /// Captures a lossless, structurally shared [`CompactAssemblySnapshot`] using `pool`
    /// to deduplicate identical embedded [`PartDocument`] payloads.
    pub fn to_compact_snapshot(&self, pool: &mut PartInternPool) -> CompactAssemblySnapshot {
        let components = self
            .components
            .iter()
            .map(|c| {
                let source = match &c.source {
                    ComponentSource::EmbeddedPart(part) => {
                        CompactComponentSource::EmbeddedPart(pool.intern(part))
                    }
                    ComponentSource::StepFile { path } => {
                        CompactComponentSource::StepFile { path: path.clone() }
                    }
                    ComponentSource::SubAssembly(sub) => CompactComponentSource::SubAssembly(
                        std::sync::Arc::new(sub.to_compact_snapshot(pool)),
                    ),
                };
                CompactAssemblyComponent {
                    id: c.id,
                    name: c.name.clone(),
                    part_number: c.part_number.clone(),
                    source,
                    translation_mm: c.translation_mm,
                    rotation_deg: c.rotation_deg,
                    fixed: c.fixed,
                    flexible: c.flexible,
                    suppressed: c.suppressed,
                    color: c.color,
                    material: c.material,
                }
            })
            .collect();
        CompactAssemblySnapshot {
            schema_version: self.schema_version,
            name: self.name.clone(),
            components,
            mates: self.mates.clone(),
            patterns: self.patterns.clone(),
            assembly_features: self.assembly_features.clone(),
            in_context_links: self.in_context_links.clone(),
            configurations: self.configurations.clone(),
            active_configuration: self.active_configuration.clone(),
            exploded_factor: self.exploded_factor,
            component_material_source_bindings: self.component_material_source_bindings.clone(),
            next_comp_id: self.next_comp_id,
            next_mate_id: self.next_mate_id,
            next_pattern_id: self.next_pattern_id,
            next_link_id: self.next_link_id,
        }
    }
}

impl CompactAssemblySnapshot {
    /// Materializes a full [`AssemblyDocument`] identical to the snapshotted state.
    pub fn to_document(&self) -> AssemblyDocument {
        let components = self
            .components
            .iter()
            .map(|c| {
                let source = match &c.source {
                    CompactComponentSource::EmbeddedPart(part) => {
                        ComponentSource::EmbeddedPart(Box::new((**part).clone()))
                    }
                    CompactComponentSource::StepFile { path } => {
                        ComponentSource::StepFile { path: path.clone() }
                    }
                    CompactComponentSource::SubAssembly(sub) => {
                        ComponentSource::SubAssembly(Box::new(sub.to_document()))
                    }
                };
                AssemblyComponent {
                    id: c.id,
                    name: c.name.clone(),
                    part_number: c.part_number.clone(),
                    source,
                    translation_mm: c.translation_mm,
                    rotation_deg: c.rotation_deg,
                    fixed: c.fixed,
                    flexible: c.flexible,
                    suppressed: c.suppressed,
                    color: c.color,
                    material: c.material,
                }
            })
            .collect();
        AssemblyDocument {
            schema_version: self.schema_version,
            name: self.name.clone(),
            components,
            mates: self.mates.clone(),
            patterns: self.patterns.clone(),
            assembly_features: self.assembly_features.clone(),
            in_context_links: self.in_context_links.clone(),
            configurations: self.configurations.clone(),
            active_configuration: self.active_configuration.clone(),
            exploded_factor: self.exploded_factor,
            component_material_source_bindings: self.component_material_source_bindings.clone(),
            next_comp_id: self.next_comp_id,
            next_mate_id: self.next_mate_id,
            next_pattern_id: self.next_pattern_id,
            next_link_id: self.next_link_id,
        }
    }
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
    #[serde(default)]
    pub material_status: crate::document::MaterialAssignmentStatus,
    #[serde(default)]
    pub mass_verified: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub verified_mass_grams: Option<f64>,
    #[serde(default, skip_serializing_if = "is_false_flag")]
    pub source_drift_detected: bool,
}

impl BomItem {
    /// Returns `true` iff this BOM line has verified material provenance with zero external CAD
    /// source drift and a finite verified mass.
    pub fn is_mass_verified(&self) -> bool {
        self.mass_verified
            && !self.source_drift_detected
            && self.material_status.is_verified()
            && self
                .verified_mass_grams
                .is_some_and(|m| m.is_finite() && m > 0.0)
    }

    /// Canonical BOM total mass display (`"{:.1} g"` when verified, `"UNBEKANNT / N/A"` when
    /// unverified — NEVER silent Steel and NEVER literal `"0.0 g"`).
    pub fn total_mass_display(&self) -> String {
        if self.is_mass_verified() {
            if let Some(m) = self.verified_mass_grams {
                return format!("{m:.1} g");
            }
        }
        "UNBEKANNT / N/A".to_string()
    }

    /// Canonical BOM unit mass display (`"{:.1} g"` when verified, `"UNBEKANNT / N/A"` when
    /// unverified).
    pub fn unit_mass_display(&self) -> String {
        if self.is_mass_verified() && self.quantity > 0 {
            if let Some(m) = self.verified_mass_grams {
                let unit = m / (self.quantity as f64);
                if unit.is_finite() && unit > 0.0 {
                    return format!("{unit:.1} g");
                }
            }
        }
        "UNBEKANNT / N/A".to_string()
    }
}

/// Lossless per-leaf local-frame render & picking instance inside a [`ComponentRenderData`].
///
/// Preserves each leaf part's own floating-origin `local_mesh` (`origin_offset_mm`,
/// `local_positions`, `local_edge_positions`, and exact `f64` `FaceInfo`/`EdgeInfo` metadata)
/// together with its exact composed column-major `f64` 4x4 affine world transform
/// (`world_transform_f64`).
///
/// Retaining per-leaf local frames avoids destroying sub-micron details when sibling children of a
/// nested subassembly span hundreds of meters, while enabling shared BLAS/GPU instancing across
/// translated, rotated, nested, and mirrored instances.
#[derive(Debug, Clone)]
pub struct AssemblyLeafRenderData {
    /// Stable deterministic 64-bit identity derived from owning component, hierarchy path, and leaf order.
    pub leaf_id: u64,
    /// Stable hierarchy path from the owning resolved component down to this leaf part.
    pub component_path: Vec<ComponentId>,
    /// Content-addressed geometry batch/BLAS key shared by identical untransformed local meshes.
    pub geometry_key: u64,
    /// Shared untransformed leaf-local `RenderMesh` carrying its own lossless floating-origin buffers.
    pub local_mesh: std::sync::Arc<RenderMesh>,
    /// Exact column-major 4x4 `f64` affine transform mapping leaf-local coordinates into world space (mm).
    /// Supports rigid SE(3) poses (`det = +1`) as well as exact Householder mirror reflections (`det = -1`).
    pub world_transform_f64: [[f64; 4]; 4],
    /// Face ID offset matching merged `ComponentRenderData::mesh` face IDs (`global_fid = face_id_offset + local_fid`).
    pub face_id_offset: u32,
    /// Edge ID offset matching merged `ComponentRenderData::mesh` edge IDs (`global_eid = edge_id_offset + local_eid`).
    pub edge_id_offset: u32,
    /// `true` when `world_transform_f64` has negative determinant (odd number of mirror reflections).
    pub mirrored: bool,
    /// Exploded display displacement already baked into `world_transform_f64` (mm; `[0; 3]` when not exploded).
    pub exploded_offset_mm: [f64; 3],
    /// `true` when produced by the Lightweight Large-Design-Review (LDR) build path.
    pub is_ldr: bool,
    /// Exact `f64` world-space bounding box minimum of this leaf (mm).
    pub world_bbox_min_f64: [f64; 3],
    /// Exact `f64` world-space bounding box maximum of this leaf (mm).
    pub world_bbox_max_f64: [f64; 3],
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
    /// Deterministic stable unique component/leaf path ID across nested subassemblies, patterns,
    /// and mirrors (e.g. `"root/comp_1#0"`).
    #[serde(default)]
    pub leaf_id: String,
    /// Effective authoritative material provenance status for this component/leaf.
    #[serde(default)]
    pub material_status: crate::document::MaterialAssignmentStatus,
    /// Verified `MaterialKind` (`None` when unverified, drifted, or mixed-material rigid subassembly).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub verified_material: Option<MaterialKind>,
    /// Verified component mass in grams (`None` when unverified or drifted).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub verified_mass_grams: Option<f64>,
    /// `true` iff any linked/bound external CAD source drifted from its cryptographic binding.
    #[serde(default, skip_serializing_if = "is_false_flag")]
    pub source_drift_detected: bool,
    /// Content-addressed geometry batch key shared by identical parts and non-mirrored pattern
    /// instances for 1-draw-call GPU instancing in `hainbuch-app`.
    pub geometry_key: u64,
    /// Shared untransformed part-local mesh for GPU instancing (when rigid-transform instancing applies).
    #[serde(skip)]
    pub local_mesh: Option<std::sync::Arc<RenderMesh>>,
    /// Lossless per-leaf local-frame instances with exact composed `f64` transforms across direct
    /// components, nested subassemblies (including far-separated children), patterns, mirrors, and LDR.
    #[serde(skip)]
    pub leaf_instances: Vec<AssemblyLeafRenderData>,
    pub mesh: RenderMesh,
}

/// Built, world-positioned component solid with its display name, part number, RGB color, and
/// authoritative per-leaf material provenance for flat named + colored AP214 XDE assembly STEP
/// export and per-leaf multi-body FEM binding.
pub struct BuiltAssemblyPart {
    pub name: String,
    pub part_number: String,
    pub color: [f32; 3],
    pub solid: BrepSolid,
    /// Deterministic stable unique component/leaf path ID across nested subassemblies, patterns,
    /// and mirrors (e.g. `"root/comp_1#0"`).
    pub leaf_id: String,
    pub material_status: crate::document::MaterialAssignmentStatus,
    pub verified_material: Option<MaterialKind>,
    pub verified_mass_grams: Option<f64>,
    pub material_provenance_detail: String,
    /// Deterministic canonical SHA-256 of
    /// `(leaf_id, material_status, verified_material, source_sha256, sidecar_sha256, source_drift_detected)`.
    pub material_provenance_sha256: String,
    pub source_sha256: Option<String>,
    pub sidecar_sha256: Option<String>,
    pub source_drift_detected: bool,
}

impl BuiltAssemblyPart {
    /// Returns the authoritative verified material for this leaf solid, failing closed with an
    /// explicit diagnostic naming the component/leaf and reason whenever material is unassigned,
    /// unverified, drifted, or a heterogeneous compound.
    pub fn authoritative_material(&self) -> Result<MaterialKind, String> {
        if self.source_drift_detected {
            return Err(format!(
                "Assembly leaf '{}' ({}): external CAD source drift detected — {}",
                self.leaf_id, self.name, self.material_provenance_detail
            ));
        }
        if !self.material_status.is_verified() {
            return Err(format!(
                "Assembly leaf '{}' ({}): material is unverified ({}) — {}",
                self.leaf_id,
                self.name,
                self.material_status.as_str(),
                self.material_provenance_detail
            ));
        }
        match self.verified_material {
            Some(mat) => Ok(mat),
            None => Err(format!(
                "Assembly leaf '{}' ({}): verified_material is None (status={}) — {}",
                self.leaf_id,
                self.name,
                self.material_status.as_str(),
                self.material_provenance_detail
            )),
        }
    }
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
    /// Active components that failed to build or whose external STEP/IGES/BREP files were missing
    /// or invalid (never silently dropped from mass/BOM/collision results).
    pub missing_components: Vec<String>,
    /// Explicit material provenance warnings (e.g. plain STEP, unassigned embedded part, pre-19B4
    /// legacy neutral import, tampered sidecar, or drifted external CAD source).
    pub material_warnings: Vec<String>,
    /// `true` iff EVERY active/built component/leaf has verified material provenance with zero
    /// external CAD source drift.
    pub all_materials_verified: bool,
    /// Identifiers/reasons of every active component/leaf lacking verified material provenance or
    /// invalidated by external CAD source drift.
    pub unverified_material_components: Vec<String>,
    /// Authoritative total assembly mass in grams (`Some(...)` ONLY when `all_materials_verified`;
    /// `None` whenever ANY active visible/built leaf lacks verified material or drifted).
    pub verified_total_mass_grams: Option<f64>,
    /// Authoritative assembly center of gravity in mm (`Some(...)` ONLY when `all_materials_verified`).
    pub verified_center_of_gravity_mm: Option<[f64; 3]>,
    pub elapsed_ms: f64,
}

impl AssemblyBuildOutput {
    /// Returns `true` when any active component is missing/unbuildable or the mate solver is
    /// geometrically inconsistent — blocking silent release sign-off.
    ///
    /// NOTE: Intentionally does NOT gate on `all_materials_verified` so geometry remains editable
    /// and geometry-only exports (STEP/STL/draft drawing) stay usable while mass/FEM/approval gates
    /// fail closed on unverified materials.
    pub fn has_blocking_errors(&self) -> bool {
        !self.missing_components.is_empty()
            || self.solve_status == AssemblySolveStatus::Inconsistent
    }

    /// Returns `true` iff any built leaf or BOM item carries detected external CAD source drift.
    pub fn has_any_material_source_drift(&self) -> bool {
        self.component_parts.iter().any(|p| p.source_drift_detected)
            || self.components.iter().any(|c| c.source_drift_detected)
            || self.bom.iter().any(|b| b.source_drift_detected)
    }

    /// Returns ordered `(leaf_id, verified_material, material_provenance_sha256)` for EVERY
    /// [`BuiltAssemblyPart`] in `self.component_parts`, failing closed on ANY unverified, unknown,
    /// drifted, or heterogeneous leaf.
    pub fn verified_per_leaf_materials(
        &self,
    ) -> Result<Vec<(String, MaterialKind, String)>, String> {
        if !self.all_materials_verified {
            let detail = if self.unverified_material_components.is_empty() {
                "one or more assembly components lack verified material provenance".to_string()
            } else {
                self.unverified_material_components.join("; ")
            };
            return Err(format!(
                "Assembly materials are not all verified (fail-closed): {detail}"
            ));
        }
        let mut out = Vec::with_capacity(self.component_parts.len());
        for part in &self.component_parts {
            let mat = part.authoritative_material()?;
            out.push((
                part.leaf_id.clone(),
                mat,
                part.material_provenance_sha256.clone(),
            ));
        }
        Ok(out)
    }

    fn require_verified_materials_for_mass_export(&self, export_kind: &str) -> Result<(), String> {
        if !self.all_materials_verified
            || self.has_any_material_source_drift()
            || self.verified_total_mass_grams.is_none()
            || self.bom.iter().any(|b| !b.is_mass_verified())
        {
            let detail = if !self.unverified_material_components.is_empty() {
                self.unverified_material_components.join("; ")
            } else if !self.material_warnings.is_empty() {
                self.material_warnings.join("; ")
            } else {
                "assembly contains unverified or drifted component materials".to_string()
            };
            return Err(format!(
                "Cannot execute mass-dependent {export_kind} (fail-closed): unverified or drifted assembly material provenance — {detail}"
            ));
        }
        Ok(())
    }

    /// Strict fail-closed BOM CSV mass export: rejects BEFORE touching the filesystem whenever
    /// `!self.all_materials_verified` or any BOM item lacks verified mass (`0` bytes written,
    /// pre-existing target file left completely untouched).
    pub fn export_bom_csv_checked(&self, path: &Path) -> Result<usize, String> {
        self.require_verified_materials_for_mass_export("BOM CSV export")?;
        if std::fs::symlink_metadata(path).is_ok_and(|m| m.file_type().is_symlink()) {
            return Err(format!(
                "Cannot export BOM CSV: target path '{}' is a symlink",
                path.display()
            ));
        }
        let csv = bom_to_csv(&self.bom);
        if let Some(parent) = path.parent().filter(|p| !p.as_os_str().is_empty()) {
            std::fs::create_dir_all(parent)
                .map_err(|e| format!("Failed to create BOM CSV parent directory: {e}"))?;
        }
        std::fs::write(path, csv.as_bytes())
            .map_err(|e| format!("Failed to write BOM CSV '{}': {e}", path.display()))?;
        Ok(csv.len())
    }

    /// Strict fail-closed BOM + mass properties JSON export: rejects BEFORE touching the
    /// filesystem whenever `!self.all_materials_verified` or any leaf/BOM item lacks verified
    /// material (`0` bytes written, pre-existing target file left completely untouched).
    pub fn export_bom_json_checked(&self, path: &Path) -> Result<usize, String> {
        self.require_verified_materials_for_mass_export("BOM/mass JSON export")?;
        if std::fs::symlink_metadata(path).is_ok_and(|m| m.file_type().is_symlink()) {
            return Err(format!(
                "Cannot export BOM JSON: target path '{}' is a symlink",
                path.display()
            ));
        }
        let payload = serde_json::json!({
            "all_materials_verified": self.all_materials_verified,
            "verified_total_mass_grams": self.verified_total_mass_grams,
            "verified_center_of_gravity_mm": self.verified_center_of_gravity_mm,
            "bom": self.bom,
            "leaves": self.component_parts.iter().map(|p| {
                serde_json::json!({
                    "leaf_id": p.leaf_id,
                    "name": p.name,
                    "part_number": p.part_number,
                    "material_status": p.material_status,
                    "verified_material": p.verified_material,
                    "verified_mass_grams": p.verified_mass_grams,
                    "material_provenance_sha256": p.material_provenance_sha256,
                    "source_sha256": p.source_sha256,
                    "sidecar_sha256": p.sidecar_sha256,
                    "source_drift_detected": p.source_drift_detected,
                })
            }).collect::<Vec<_>>(),
        });
        let json = serde_json::to_string_pretty(&payload)
            .map_err(|e| format!("Failed to serialize BOM JSON: {e}"))?;
        if let Some(parent) = path.parent().filter(|p| !p.as_os_str().is_empty()) {
            std::fs::create_dir_all(parent)
                .map_err(|e| format!("Failed to create BOM JSON parent directory: {e}"))?;
        }
        std::fs::write(path, json.as_bytes())
            .map_err(|e| format!("Failed to write BOM JSON '{}': {e}", path.display()))?;
        Ok(json.len())
    }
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
        if std::fs::symlink_metadata(urdf_path).is_ok_and(|m| m.file_type().is_symlink()) {
            return Err(format!(
                "Cannot export URDF: target path '{}' is a symlink",
                urdf_path.display()
            ));
        }

        // Always export URDF links & joints from unexploded solved poses
        let unexploded_out_storage;
        let unexploded_asm_storage;
        let (eff_out, eff_asm) = if asm.exploded_factor.abs() > 1e-4 {
            let mut clean_asm = asm.clone();
            clean_asm.exploded_factor = 0.0;
            unexploded_out_storage = clean_asm.solve_and_build(0.35);
            unexploded_asm_storage = clean_asm;
            (&unexploded_out_storage, &unexploded_asm_storage)
        } else {
            (self, asm)
        };

        if eff_out.components.is_empty() || eff_out.component_parts.is_empty() {
            return Err("Cannot export URDF: assembly has no built components".into());
        }
        eff_out.require_verified_materials_for_mass_export("URDF export")?;
        let parent_dir = urdf_path
            .parent()
            .filter(|p| !p.as_os_str().is_empty())
            .unwrap_or_else(|| Path::new("."));
        if parent_dir != Path::new("/tmp")
            && parent_dir != Path::new("/var")
            && std::fs::symlink_metadata(parent_dir).is_ok_and(|m| m.file_type().is_symlink())
        {
            return Err(format!(
                "Cannot export URDF: parent directory '{}' is a symlink",
                parent_dir.display()
            ));
        }
        std::fs::create_dir_all(parent_dir)
            .map_err(|e| format!("Failed to create URDF output dir: {e}"))?;

        let stem = urdf_path
            .file_stem()
            .and_then(|s| s.to_str())
            .unwrap_or("hainbuch_robot");
        let meshes_rel = format!("{}_meshes", sanitize_urdf_ident(stem, "robot"));
        let meshes_dir = parent_dir.join(&meshes_rel);
        if std::fs::symlink_metadata(&meshes_dir).is_ok_and(|m| m.file_type().is_symlink()) {
            return Err(format!(
                "Cannot export URDF: meshes directory '{}' is a symlink",
                meshes_dir.display()
            ));
        }
        std::fs::create_dir_all(&meshes_dir)
            .map_err(|e| format!("Failed to create URDF meshes dir: {e}"))?;

        let robot_name = sanitize_urdf_ident(&eff_asm.name, "hainbuch_robot");
        let n_links = eff_out.components.len().min(eff_out.component_parts.len());

        // Assign unique sanitized link names and solved world poses per component ID
        let mut used_names: std::collections::HashSet<String> = std::collections::HashSet::new();
        let mut comp_id_to_link: HashMap<ComponentId, String> = HashMap::new();
        let mut comp_pose_map: HashMap<ComponentId, ([f64; 3], Quat)> = HashMap::new();
        let mut link_names: Vec<String> = Vec::with_capacity(n_links);
        for comp in eff_out.components.iter().take(n_links) {
            let base = sanitize_urdf_ident(&comp.name, &format!("link_{}", comp.id));
            let mut candidate = base.clone();
            let mut suffix = 2usize;
            while !used_names.insert(candidate.clone()) {
                candidate = format!("{base}_{suffix}");
                suffix += 1;
            }
            comp_id_to_link.insert(comp.id, candidate.clone());
            comp_pose_map.insert(
                comp.id,
                (
                    comp.translation_mm,
                    Quat::from_euler_xyz_deg(comp.rotation_deg),
                ),
            );
            link_names.push(candidate);
        }

        // Flatten flexible sub-assemblies so their internal kinematic joints and remapped top-level
        // mates map directly onto `eff_out.components` IDs!
        let flattened = flatten_assembly_for_solve(eff_asm);

        // Build a valid connected kinematic tree FIRST so every link frame origin sits at its
        // true 3D joint pivot in meters and off-origin revolute/prismatic joints rotate/translate
        // around their solved world anchor rather than orbiting (0, 0, 0).
        let root_id = flattened
            .components
            .iter()
            .find(|c| c.fixed && comp_id_to_link.contains_key(&c.id))
            .map(|c| c.id)
            .unwrap_or(eff_out.components[0].id);
        let mut connected: std::collections::HashSet<ComponentId> =
            std::collections::HashSet::new();
        connected.insert(root_id);
        let mut link_origin_m: HashMap<ComponentId, [f64; 3]> = HashMap::new();
        link_origin_m.insert(root_id, [0.0, 0.0, 0.0]);

        struct PlannedUrdfJoint {
            name: String,
            jtype: &'static str,
            parent_link: String,
            child_link: String,
            origin_xyz_m: [f64; 3],
            axis_opt: Option<[f64; 3]>,
            limits_opt: Option<(f64, f64)>,
        }
        let mut planned_joints: Vec<PlannedUrdfJoint> = Vec::new();
        let mut joint_count = 0usize;

        // Pass 1: translate kinematic mates into tree edges whenever one endpoint is connected
        let mut progress = true;
        while progress {
            progress = false;
            for (_, mate) in &flattened.mates {
                if mate.suppressed {
                    continue;
                }
                let a_in = connected.contains(&mate.comp_a);
                let b_in = connected.contains(&mate.comp_b);
                if a_in == b_in {
                    continue;
                }
                let (parent_id, child_id, child_is_b) = if a_in {
                    (mate.comp_a, mate.comp_b, true)
                } else {
                    (mate.comp_b, mate.comp_a, false)
                };
                let (Some(parent_link), Some(child_link)) = (
                    comp_id_to_link.get(&parent_id).cloned(),
                    comp_id_to_link.get(&child_id).cloned(),
                ) else {
                    continue;
                };
                connected.insert(child_id);
                progress = true;
                joint_count += 1;

                let default_axis = mate_default_axis(&mate.kind);
                let anc_a = mate
                    .anchor_a
                    .unwrap_or_else(|| MateAnchor::new([0.0; 3], default_axis));
                let anc_b = mate
                    .anchor_b
                    .unwrap_or_else(|| MateAnchor::new([0.0; 3], default_axis));
                let (parent_anc, child_anc) = if child_is_b {
                    (anc_a, anc_b)
                } else {
                    (anc_b, anc_a)
                };
                let (_, parent_q) = comp_pose_map
                    .get(&parent_id)
                    .copied()
                    .unwrap_or(([0.0; 3], Quat::IDENTITY));
                let (child_t_mm, child_q) = comp_pose_map
                    .get(&child_id)
                    .copied()
                    .unwrap_or(([0.0; 3], Quat::IDENTITY));
                let pivot_mm = v3_add(child_t_mm, child_q.rot_vec(child_anc.origin_mm));
                let world_axis = v3_norm(parent_q.rot_vec(parent_anc.axis));
                let child_orig_m = [pivot_mm[0] * 1e-3, pivot_mm[1] * 1e-3, pivot_mm[2] * 1e-3];
                let parent_orig_m = link_origin_m.get(&parent_id).copied().unwrap_or([0.0; 3]);
                link_origin_m.insert(child_id, child_orig_m);
                let rel_orig_m = [
                    child_orig_m[0] - parent_orig_m[0],
                    child_orig_m[1] - parent_orig_m[1],
                    child_orig_m[2] - parent_orig_m[2],
                ];

                let jname = sanitize_urdf_ident(&mate.name, &format!("joint_{joint_count}"));
                let jname = format!("{jname}_{joint_count}");
                let (jtype, axis_opt, limits_opt) = match &mate.kind {
                    MateKind::Revolute { .. } => (
                        "revolute",
                        Some(world_axis),
                        Some((-std::f64::consts::PI, std::f64::consts::PI)),
                    ),
                    MateKind::Slider { .. } => ("prismatic", Some(world_axis), Some((-0.25, 0.25))),
                    MateKind::LimitDistance { min_mm, max_mm, .. } => {
                        let (lo_mm, hi_mm) = if min_mm <= max_mm {
                            (*min_mm, *max_mm)
                        } else {
                            (*max_mm, *min_mm)
                        };
                        let (pa_t, pa_q) = comp_pose_map
                            .get(&mate.comp_a)
                            .copied()
                            .unwrap_or(([0.0; 3], Quat::IDENTITY));
                        let (pb_t, pb_q) = comp_pose_map
                            .get(&mate.comp_b)
                            .copied()
                            .unwrap_or(([0.0; 3], Quat::IDENTITY));
                        let wa_p = v3_add(pa_t, pa_q.rot_vec(anc_a.origin_mm));
                        let wb_p = v3_add(pb_t, pb_q.rot_vec(anc_b.origin_mm));
                        let wa_n = v3_norm(pa_q.rot_vec(anc_a.axis));
                        let rel_0 = v3_dot(v3_sub(wb_p, wa_p), wa_n);
                        let urdf_ax = if child_is_b {
                            wa_n
                        } else {
                            [-wa_n[0], -wa_n[1], -wa_n[2]]
                        };
                        (
                            "prismatic",
                            Some(urdf_ax),
                            Some(((lo_mm - rel_0) * 1e-3, (hi_mm - rel_0) * 1e-3)),
                        )
                    }
                    _ => ("fixed", None, None),
                };
                planned_joints.push(PlannedUrdfJoint {
                    name: jname,
                    jtype,
                    parent_link,
                    child_link,
                    origin_xyz_m: rel_orig_m,
                    axis_opt,
                    limits_opt,
                });
            }
        }

        // Pass 2: attach any remaining unmated/pattern links via fixed joints to root_link
        let root_link = comp_id_to_link[&root_id].clone();
        let root_orig_m = link_origin_m.get(&root_id).copied().unwrap_or([0.0; 3]);
        for (i, link_name_i) in link_names.iter().enumerate().take(n_links) {
            let cid = eff_out.components[i].id;
            if connected.insert(cid) {
                joint_count += 1;
                let (child_t_mm, _) = comp_pose_map
                    .get(&cid)
                    .copied()
                    .unwrap_or(([0.0; 3], Quat::IDENTITY));
                let child_orig_m = [
                    child_t_mm[0] * 1e-3,
                    child_t_mm[1] * 1e-3,
                    child_t_mm[2] * 1e-3,
                ];
                link_origin_m.insert(cid, child_orig_m);
                let child_link = link_name_i.clone();
                planned_joints.push(PlannedUrdfJoint {
                    name: format!("fixed_{child_link}_{joint_count}"),
                    jtype: "fixed",
                    parent_link: root_link.clone(),
                    child_link,
                    origin_xyz_m: [
                        child_orig_m[0] - root_orig_m[0],
                        child_orig_m[1] - root_orig_m[1],
                        child_orig_m[2] - root_orig_m[2],
                    ],
                    axis_opt: None,
                    limits_opt: None,
                });
            }
        }

        let mut xml = String::with_capacity(n_links * 1024);
        xml.push_str("<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n");
        xml.push_str(
            "<!-- Generated by Hainbuch CAD URDF Exporter (SI units: meters, kilograms) -->\n",
        );
        xml.push_str(&format!("<robot name=\"{robot_name}\">\n"));

        let mut mesh_files = Vec::with_capacity(n_links);
        let mut total_mass_kg = 0.0_f64;

        let clean_u = |v: f64| if v.abs() < 5e-7 { 0.0 } else { v };
        let clean_v3 = |a: [f64; 3]| [clean_u(a[0]), clean_u(a[1]), clean_u(a[2])];

        for (i, comp) in eff_out.components.iter().take(n_links).enumerate() {
            let part = &eff_out.component_parts[i];
            let link_name = &link_names[i];
            let stl_filename = format!("{link_name}.stl");
            let stl_abs = meshes_dir.join(&stl_filename);
            part.solid
                .export_stl(&stl_abs, 0.25)
                .map_err(|e| format!("Failed to export URDF STL for '{link_name}': {e}"))?;
            mesh_files.push(stl_abs.to_string_lossy().to_string());

            let lo_m = link_origin_m.get(&comp.id).copied().unwrap_or([0.0; 3]);
            let mp = part.solid.mass_properties();
            let mass_kg = (comp.mass_grams * 1e-3).max(1e-6);
            total_mass_kg += mass_kg;
            let cog_rel_m = clean_v3([
                mp.center_of_mass[0] * 1e-3 - lo_m[0],
                mp.center_of_mass[1] * 1e-3 - lo_m[1],
                mp.center_of_mass[2] * 1e-3 - lo_m[2],
            ]);
            let mesh_off_m = clean_v3([-lo_m[0], -lo_m[1], -lo_m[2]]);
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
                 \x20\x20\x20\x20\x20\x20<origin xyz=\"{:.6} {:.6} {:.6}\" rpy=\"0 0 0\"/>\n\
                 \x20\x20\x20\x20\x20\x20<geometry>\n\
                 \x20\x20\x20\x20\x20\x20\x20\x20<mesh filename=\"{rel_mesh_uri}\" scale=\"0.001 0.001 0.001\"/>\n\
                 \x20\x20\x20\x20\x20\x20</geometry>\n\
                 \x20\x20\x20\x20\x20\x20<material name=\"{link_name}_mat\">\n\
                 \x20\x20\x20\x20\x20\x20\x20\x20<color rgba=\"{r:.4} {g:.4} {b:.4} 1.0\"/>\n\
                 \x20\x20\x20\x20\x20\x20</material>\n\
                 \x20\x20\x20\x20</visual>\n\
                 \x20\x20\x20\x20<collision>\n\
                 \x20\x20\x20\x20\x20\x20<origin xyz=\"{:.6} {:.6} {:.6}\" rpy=\"0 0 0\"/>\n\
                 \x20\x20\x20\x20\x20\x20<geometry>\n\
                 \x20\x20\x20\x20\x20\x20\x20\x20<mesh filename=\"{rel_mesh_uri}\" scale=\"0.001 0.001 0.001\"/>\n\
                 \x20\x20\x20\x20\x20\x20</geometry>\n\
                 \x20\x20\x20\x20</collision>\n\
                 \x20\x20</link>\n",
                cog_rel_m[0],
                cog_rel_m[1],
                cog_rel_m[2],
                mass_kg,
                ixx,
                iyy,
                izz,
                mesh_off_m[0],
                mesh_off_m[1],
                mesh_off_m[2],
                mesh_off_m[0],
                mesh_off_m[1],
                mesh_off_m[2],
            ));
        }

        for pj in &planned_joints {
            let orig = clean_v3(pj.origin_xyz_m);
            xml.push_str(&format!(
                "  <joint name=\"{}\" type=\"{}\">\n\
                 \x20\x20\x20\x20<parent link=\"{}\"/>\n\
                 \x20\x20\x20\x20<child link=\"{}\"/>\n\
                 \x20\x20\x20\x20<origin xyz=\"{:.6} {:.6} {:.6}\" rpy=\"0 0 0\"/>\n",
                pj.name, pj.jtype, pj.parent_link, pj.child_link, orig[0], orig[1], orig[2],
            ));
            if let Some(ax_raw) = pj.axis_opt {
                let ax = clean_v3(ax_raw);
                xml.push_str(&format!(
                    "    <axis xyz=\"{:.6} {:.6} {:.6}\"/>\n",
                    ax[0], ax[1], ax[2]
                ));
            }
            if let Some((lo, hi)) = pj.limits_opt {
                xml.push_str(&format!(
                    "    <limit lower=\"{lo:.6}\" upper=\"{hi:.6}\" effort=\"100.0\" velocity=\"2.0\"/>\n"
                ));
            }
            xml.push_str("  </joint>\n");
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

struct SolvedKinematics {
    pos: HashMap<ComponentId, [f64; 3]>,
    rot: HashMap<ComponentId, [f64; 3]>,
    solve_status: AssemblySolveStatus,
    total_remaining_dof: usize,
    dof_status: HashMap<ComponentId, ComponentDofStatus>,
    mate_diagnostics: Vec<MateDiagnostic>,
    mate_residual_mm: f64,
    mate_angular_residual_deg: f64,
    cluster_count: usize,
    worker_threads_used: usize,
    used_sparse_ldlt: bool,
    used_sparse_qr: bool,
    max_lm_iterations: usize,
}

/// Public telemetry and result summary for pure kinematic mate solving without B-Rep tessellation.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct AssemblyKinematicsSummary {
    pub solve_status: AssemblySolveStatus,
    pub total_remaining_dof: usize,
    pub mate_residual_mm: f64,
    pub mate_angular_residual_deg: f64,
    pub cluster_count: usize,
    pub worker_threads_used: usize,
    pub used_sparse_ldlt: bool,
    pub used_sparse_qr: bool,
    #[serde(default)]
    pub max_lm_iterations: usize,
    pub mate_diagnostics: Vec<MateDiagnostic>,
    pub dof_status: HashMap<ComponentId, ComponentDofStatus>,
    pub diagnostics: Vec<String>,
    pub elapsed_ms: f64,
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
            component_material_source_bindings: HashMap::new(),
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
        if let Some(existing) = self
            .configurations
            .iter_mut()
            .find(|c| c.name.eq_ignore_ascii_case(&name))
        {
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

    /// Explicitly assigns a user-chosen component-level material override on component `comp_id`,
    /// cryptographically binding external `StepFile` (or embedded linked CAD) components to the
    /// live file's SHA-256 bytes so any subsequent file modification invalidates the override
    /// fail-closed.
    ///
    /// Keeps `ComponentSource::EmbeddedPart(part)` strictly read-only so the embedded
    /// [`PartDocument`]'s original `material`, `material_status`, and `material_provenance` are
    /// never overwritten and [`Self::clear_component_material_override`] cleanly reverts to them.
    ///
    /// Returns `Ok(Some(bound_sha256))` when bound to an external CAD source, `Ok(None)` for a pure
    /// native embedded part, or `Err` when the component is missing, is a `SubAssembly`, or its
    /// external CAD file is unreadable/symlink.
    pub fn assign_component_material_explicit(
        &mut self,
        comp_id: ComponentId,
        material: MaterialKind,
    ) -> Result<Option<String>, String> {
        let Some(idx) = self.components.iter().position(|c| c.id == comp_id) else {
            return Err(format!(
                "Component ID {comp_id} not found in assembly '{}'",
                self.name
            ));
        };
        let bound_sha = match &self.components[idx].source {
            ComponentSource::StepFile { path } => {
                let sha = streaming_sha256_regular_file_bounded(path, MAX_ASSEMBLY_CAD_FILE_BYTES)?;
                Some(sha)
            }
            ComponentSource::EmbeddedPart(part) => compute_linked_sources_binding_digest(part)?,
            ComponentSource::SubAssembly(_) => {
                return Err(format!(
                    "Cannot assign a single material to SubAssembly component '{}' (ID {comp_id}); assign materials to individual leaf components",
                    self.components[idx].name
                ));
            }
        };
        self.components[idx].material = Some(material);
        match bound_sha {
            Some(ref sha) => {
                self.component_material_source_bindings
                    .insert(comp_id, sha.clone());
            }
            None => {
                self.component_material_source_bindings.remove(&comp_id);
            }
        }
        Ok(bound_sha)
    }

    /// Clears any explicit component-level material override and its external source SHA-256 binding
    /// without mutating the underlying embedded [`PartDocument`], cleanly reverting to the
    /// component's original material provenance.
    pub fn clear_component_material_override(&mut self, comp_id: ComponentId) -> bool {
        if let Some(c) = self.components.iter_mut().find(|c| c.id == comp_id) {
            c.material = None;
            self.component_material_source_bindings.remove(&comp_id);
            true
        } else {
            false
        }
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

    /// Reparents a top-level component (`comp_id`) into an existing top-level SubAssembly
    /// (`target_sub_id`), keeping the component's local `(translation_mm, rotation_deg)` inside
    /// the subassembly frame so its world transform immediately composes as `M_sub * M_child`.
    /// Returns the newly assigned child `ComponentId` inside the target subassembly.
    pub fn reparent_component_into_subassembly(
        &mut self,
        comp_id: ComponentId,
        target_sub_id: ComponentId,
    ) -> Option<ComponentId> {
        if comp_id == target_sub_id {
            return None;
        }
        let target_is_sub = self
            .components
            .iter()
            .any(|c| c.id == target_sub_id && matches!(c.source, ComponentSource::SubAssembly(_)));
        if !target_is_sub {
            return None;
        }
        let src_pos = self.components.iter().position(|c| c.id == comp_id)?;
        let mut moved = self.components.remove(src_pos);
        let moved_mat_binding = self.component_material_source_bindings.remove(&comp_id);
        self.mates
            .retain(|m| m.comp_a != comp_id && m.comp_b != comp_id);
        self.patterns.retain(|p| p.source_component_id() != comp_id);
        self.in_context_links
            .retain(|l| l.source_comp_id != comp_id && l.target_comp_id != comp_id);

        let target_comp = self.components.iter_mut().find(|c| c.id == target_sub_id)?;
        let ComponentSource::SubAssembly(ref mut sub_doc) = target_comp.source else {
            return None;
        };
        let new_child_id = sub_doc.next_comp_id;
        sub_doc.next_comp_id = sub_doc.next_comp_id.saturating_add(1);
        moved.id = new_child_id;
        sub_doc.components.push(moved);
        if let Some(sha) = moved_mat_binding {
            sub_doc
                .component_material_source_bindings
                .insert(new_child_id, sha);
        }
        Some(new_child_id)
    }

    /// Reparents a child component (`child_id`) out of a top-level SubAssembly (`sub_id`) back to
    /// the root assembly component list. Returns the newly assigned top-level `ComponentId`.
    pub fn reparent_component_out_of_subassembly(
        &mut self,
        sub_id: ComponentId,
        child_id: ComponentId,
    ) -> Option<ComponentId> {
        let sub_comp = self.components.iter_mut().find(|c| c.id == sub_id)?;
        let ComponentSource::SubAssembly(ref mut sub_doc) = sub_comp.source else {
            return None;
        };
        let child_pos = sub_doc.components.iter().position(|c| c.id == child_id)?;
        let mut extracted = sub_doc.components.remove(child_pos);
        let moved_mat_binding = sub_doc.component_material_source_bindings.remove(&child_id);
        sub_doc
            .mates
            .retain(|m| m.comp_a != child_id && m.comp_b != child_id);
        sub_doc
            .patterns
            .retain(|p| p.source_component_id() != child_id);
        sub_doc
            .in_context_links
            .retain(|l| l.source_comp_id != child_id && l.target_comp_id != child_id);

        let new_top_id = self.next_comp_id;
        self.next_comp_id = self.next_comp_id.saturating_add(1);
        extracted.id = new_top_id;
        self.components.push(extracted);
        if let Some(sha) = moved_mat_binding {
            self.component_material_source_bindings
                .insert(new_top_id, sha);
        }
        Some(new_top_id)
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
        self.next_mate_id = self.next_mate_id.saturating_add(1);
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

    /// Infers and adds a 3D face-picked mate while verifying both picked component IDs exist as
    /// real editable components in `self.components` (rejecting synthetic pattern/flattened IDs).
    pub fn add_mate_from_picked_faces(
        &mut self,
        comp_a: &ComponentRenderData,
        face_a_id: u32,
        comp_b: &ComponentRenderData,
        face_b_id: u32,
    ) -> Result<MateId, String> {
        if !self.components.iter().any(|c| c.id == comp_a.id) {
            return Err(format!(
                "Komponente '{}' (ID {}) existiert nicht direkt in Baugruppe '{}' (z. B. Muster-/Unterbaugruppen-Instanz)",
                comp_a.name, comp_a.id, self.name
            ));
        }
        if !self.components.iter().any(|c| c.id == comp_b.id) {
            return Err(format!(
                "Komponente '{}' (ID {}) existiert nicht direkt in Baugruppe '{}' (z. B. Muster-/Unterbaugruppen-Instanz)",
                comp_b.name, comp_b.id, self.name
            ));
        }
        let (kind, anc_a, anc_b, label) =
            infer_mate_from_picked_faces(comp_a, face_a_id, comp_b, face_b_id)?;
        Ok(self.add_geometric_mate(label, comp_a.id, comp_b.id, kind, Some(anc_a), Some(anc_b)))
    }

    /// Flips the alignment direction (`anchor_b.axis = -anchor_b.axis`) of a `Coincident`,
    /// `Parallel`, `Concentric`, `Revolute`, or `Slider` mate (`Ausrichtung umkehren`).
    pub fn flip_mate_alignment(&mut self, mate_id: u32) -> bool {
        let Some(mate) = self.mates.iter_mut().find(|m| m.id == mate_id) else {
            return false;
        };
        let default_ax = match &mate.kind {
            MateKind::Coincident { axis, .. }
            | MateKind::Parallel { axis }
            | MateKind::Concentric { axis }
            | MateKind::Revolute { axis, .. }
            | MateKind::Slider { axis, .. } => axis.unit_vec(),
            _ => return false,
        };
        match &mut mate.anchor_b {
            Some(anc) => {
                anc.axis = [-anc.axis[0], -anc.axis[1], -anc.axis[2]];
            }
            None => {
                mate.anchor_b = Some(MateAnchor::new(
                    [0.0; 3],
                    [-default_ax[0], -default_ax[1], -default_ax[2]],
                ));
            }
        }
        true
    }

    /// Atomically and durably saves this `AssemblyDocument` to `path` using the shared `project.rs`
    /// `dirfd`-pinned `create_new` + `fsync` + target-symlink-rejection + durable backup/rollback
    /// pipeline.
    pub fn save_to_file(&self, path: &Path) -> Result<(), CoreError> {
        let mut out = self.clone();
        out.schema_version = ASSEMBLY_SCHEMA_VERSION;
        out.validate()?;
        let json = serde_json::to_string_pretty(&out)?;
        crate::project::save_file_atomic_durable(path, json.as_bytes(), ".hcasm Baugruppe")
    }

    /// Fault-injection seam for deterministic testing of `.hcasm` atomic save, backup, and rollback
    /// under simulated I/O failures. Production callers MUST use [`Self::save_to_file`].
    #[doc(hidden)]
    pub fn save_to_file_with_faults(
        &self,
        path: &Path,
        faults: &crate::project::SaveIoFaultPlan,
    ) -> Result<(), CoreError> {
        let mut out = self.clone();
        out.schema_version = ASSEMBLY_SCHEMA_VERSION;
        out.validate()?;
        let json = serde_json::to_string_pretty(&out)?;
        crate::project::save_file_atomic_durable_with_faults(
            path,
            json.as_bytes(),
            ".hcasm Baugruppe",
            Some(faults),
        )
    }

    /// Loads an `.hcasm` file through the bounded regular-file reader (rejecting symlinks, FIFOs,
    /// directories, devices, oversized files, duplicate JSON keys, and non-finite floats).
    pub fn load_from_file(path: &Path) -> Result<Self, CoreError> {
        let json = crate::project::read_regular_text_bounded(
            path,
            crate::project::MAX_DOCUMENT_JSON_BYTES,
            ".hcasm Baugruppe",
        )?;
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
            if c.id == 0 || c.id == u32::MAX {
                return Err(CoreError::InvalidDocument(format!(
                    "Komponente '{}' besitzt ungültige ID {}.",
                    c.name, c.id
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
            match &c.source {
                ComponentSource::SubAssembly(sub) => sub.validate()?,
                ComponentSource::EmbeddedPart(part) => {
                    if part.features.iter().any(|f| f.id == u32::MAX) {
                        return Err(CoreError::InvalidDocument(format!(
                            "Eingebettetes Bauteil '{}' besitzt ungültige Feature-ID u32::MAX.",
                            c.name
                        )));
                    }
                    part.validate_finite_fields()?;
                }
                ComponentSource::StepFile { .. } => {}
            }
        }

        let mut mate_ids: HashSet<MateId> = HashSet::with_capacity(self.mates.len());
        for m in &self.mates {
            if m.id == u32::MAX {
                return Err(CoreError::InvalidDocument(format!(
                    "Verknüpfung '{}' besitzt ungültige ID u32::MAX.",
                    m.name
                )));
            }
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
                    min_mm.is_finite() && max_mm.is_finite() && *min_mm <= *max_mm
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
            if pid == u32::MAX {
                return Err(CoreError::InvalidDocument(format!(
                    "Muster '{}' besitzt ungültige ID u32::MAX.",
                    pat.name()
                )));
            }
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
        let mut link_ids: HashSet<u32> = HashSet::with_capacity(self.in_context_links.len());
        for link in &self.in_context_links {
            if link.id == u32::MAX {
                return Err(CoreError::InvalidDocument(format!(
                    "In-Context Referenz '{}' besitzt ungültige ID u32::MAX.",
                    link.name
                )));
            }
            if !link_ids.insert(link.id) {
                return Err(CoreError::InvalidDocument(format!(
                    "Doppelte In-Context-Referenz-ID {} in Baugruppe '{}'.",
                    link.id, self.name
                )));
            }
            if !comp_ids.contains(&link.source_comp_id) || !comp_ids.contains(&link.target_comp_id)
            {
                return Err(CoreError::InvalidDocument(format!(
                    "In-Context Referenz '{}' referenziert unbekannte Komponenten-ID ({}, {}).",
                    link.name, link.source_comp_id, link.target_comp_id
                )));
            }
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
        for feat in &self.assembly_features {
            match feat {
                AssemblyFeature::CutHole {
                    name,
                    origin,
                    axis_dir,
                    diameter_mm,
                    depth_mm,
                    ..
                } => {
                    if !origin.iter().all(|v| v.is_finite())
                        || !axis_dir.iter().all(|v| v.is_finite())
                        || v3_dot(*axis_dir, *axis_dir) <= 1e-12
                        || !diameter_mm.is_finite()
                        || *diameter_mm <= 0.1
                        || !depth_mm.is_finite()
                        || *depth_mm <= 0.1
                    {
                        return Err(CoreError::InvalidDocument(format!(
                            "Baugruppen-Feature '{name}': ungültige Bohrungsparameter oder Null-Achse."
                        )));
                    }
                }
            }
        }
        for cfg in &self.configurations {
            if let Some(exp) = cfg.exploded_factor {
                if !exp.is_finite() {
                    return Err(CoreError::InvalidDocument(format!(
                        "Baugruppen-Konfiguration '{}' besitzt nicht-finiten Explosionsfaktor.",
                        cfg.name
                    )));
                }
            }
            for (&mate_id, &val) in &cfg.mate_value_overrides {
                if !val.is_finite() {
                    return Err(CoreError::InvalidDocument(format!(
                        "Baugruppen-Konfiguration '{}' besitzt nicht-finiten Verknuepfungswert fuer Mate #{mate_id}.",
                        cfg.name
                    )));
                }
            }
        }
        crate::project::validate_finite_floats(self, ".hcasm Baugruppe")?;
        Ok(())
    }

    /// Repairs `next_*_id` monotonic counters on this assembly and recursively repairs feature ID
    /// counters inside all `EmbeddedPart` and `SubAssembly` components without overflowing `u32`.
    pub fn repair_ids(&mut self) -> Result<(), CoreError> {
        for c in &mut self.components {
            match &mut c.source {
                ComponentSource::EmbeddedPart(part) => part.repair_ids()?,
                ComponentSource::SubAssembly(sub) => sub.repair_ids()?,
                ComponentSource::StepFile { .. } => {}
            }
        }
        let max_cid = self.components.iter().map(|c| c.id).max().unwrap_or(0);
        if self.next_comp_id <= max_cid {
            self.next_comp_id = max_cid.checked_add(1).ok_or_else(|| {
                CoreError::InvalidDocument("Komponenten-ID Überlauf (u32::MAX)".into())
            })?;
        }
        let max_mid = self.mates.iter().map(|m| m.id).max().unwrap_or(0);
        if self.next_mate_id <= max_mid {
            self.next_mate_id = max_mid.checked_add(1).ok_or_else(|| {
                CoreError::InvalidDocument("Verknüpfungs-ID Überlauf (u32::MAX)".into())
            })?;
        }
        let max_pid = self.patterns.iter().map(|p| p.id()).max().unwrap_or(0);
        if self.next_pattern_id <= max_pid {
            self.next_pattern_id = max_pid.checked_add(1).ok_or_else(|| {
                CoreError::InvalidDocument("Muster-ID Überlauf (u32::MAX)".into())
            })?;
        }
        let max_lid = self
            .in_context_links
            .iter()
            .map(|l| l.id)
            .max()
            .unwrap_or(0);
        if self.next_link_id <= max_lid {
            self.next_link_id = max_lid.checked_add(1).ok_or_else(|| {
                CoreError::InvalidDocument("In-Context-ID Überlauf (u32::MAX)".into())
            })?;
        }
        Ok(())
    }

    pub fn from_json_str(s: &str) -> Result<Self, CoreError> {
        crate::evidence::validate_strict_json_str(
            s,
            crate::project::MAX_DOCUMENT_JSON_BYTES,
            crate::evidence::MAX_STRICT_JSON_DEPTH,
        )
        .map_err(|e| {
            CoreError::InvalidDocument(format!(
                "Ungueltiges .hcasm JSON (RFC 8259 / Duplikat- oder Strukturpruefung): {e}"
            ))
        })?;
        let mut doc: Self = serde_json::from_str(s)?;
        if doc.schema_version == 0 {
            return Err(CoreError::InvalidDocument(
                "Ungueltige .hcasm schema_version 0 (erwartet >= 1)".into(),
            ));
        }
        if doc.schema_version > ASSEMBLY_SCHEMA_VERSION {
            return Err(CoreError::UnsupportedVersion {
                found: doc.schema_version,
                supported: ASSEMBLY_SCHEMA_VERSION,
            });
        }
        doc.validate()?;
        doc.repair_ids()?;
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

    /// Solves the 6-DOF assembly mate kinematics alone (without rebuilding B-Rep geometry)
    /// using connected-component decomposition, block-sparse local Jacobians, RCM Sparse LDLT,
    /// and Sparse Givens QR rank/DOF analysis.
    pub fn solve_kinematics_summary(&self) -> AssemblyKinematicsSummary {
        let t0 = Instant::now();
        let mut diagnostics = Vec::new();
        let flattened = flatten_assembly_for_solve(self);
        let solved = self.solve_flattened_kinematics(&flattened, &mut diagnostics);
        AssemblyKinematicsSummary {
            solve_status: solved.solve_status,
            total_remaining_dof: solved.total_remaining_dof,
            mate_residual_mm: solved.mate_residual_mm,
            mate_angular_residual_deg: solved.mate_angular_residual_deg,
            cluster_count: solved.cluster_count,
            worker_threads_used: solved.worker_threads_used,
            used_sparse_ldlt: solved.used_sparse_ldlt,
            used_sparse_qr: solved.used_sparse_qr,
            max_lm_iterations: solved.max_lm_iterations,
            mate_diagnostics: solved.mate_diagnostics,
            dof_status: solved.dof_status,
            diagnostics,
            elapsed_ms: t0.elapsed().as_secs_f64() * 1000.0,
        }
    }

    fn solve_flattened_kinematics(
        &self,
        flattened: &FlattenedAssembly<'_>,
        diagnostics: &mut Vec<String>,
    ) -> SolvedKinematics {
        let solved_comps = &flattened.components;
        let solved_mates = &flattened.mates;
        let active_ids: std::collections::HashSet<ComponentId> =
            solved_comps.iter().map(|c| c.id).collect();
        let active_mates: Vec<(usize, &AssemblyMate)> = solved_mates
            .iter()
            .filter(|(_, m)| {
                !m.suppressed && active_ids.contains(&m.comp_a) && active_ids.contains(&m.comp_b)
            })
            .map(|(orig_idx, m)| (*orig_idx, m))
            .collect();
        let mut mated_ids: std::collections::HashSet<ComponentId> =
            std::collections::HashSet::with_capacity(active_mates.len() * 2);
        for &(_, m) in &active_mates {
            mated_ids.insert(m.comp_a);
            mated_ids.insert(m.comp_b);
        }

        let mut pos: HashMap<ComponentId, [f64; 3]> = HashMap::with_capacity(solved_comps.len());
        let mut rot: HashMap<ComponentId, [f64; 3]> = HashMap::with_capacity(solved_comps.len());
        let mut fixed_poses: HashMap<ComponentId, Pose3D> = HashMap::new();
        let mut free_comp_map: HashMap<ComponentId, usize> = HashMap::new();
        let mut all_free_ids: Vec<ComponentId> = Vec::new();
        let mut all_free_poses: Vec<Pose3D> = Vec::new();
        let mut unmated_free_ids: std::collections::HashSet<ComponentId> =
            std::collections::HashSet::new();
        for c in solved_comps {
            pos.insert(c.id, c.translation_mm);
            rot.insert(c.id, c.rotation_deg);
            let p3 = Pose3D {
                t: c.translation_mm,
                q: Quat::from_euler_xyz_deg(c.rotation_deg),
            };
            if c.fixed {
                fixed_poses.insert(c.id, p3);
            } else if mated_ids.contains(&c.id) {
                let idx = all_free_ids.len();
                free_comp_map.insert(c.id, idx);
                all_free_ids.push(c.id);
                all_free_poses.push(p3);
            } else {
                unmated_free_ids.insert(c.id);
            }
        }
        let unmated_free_dof = unmated_free_ids.len() * 6;
        let comp_meta: HashMap<ComponentId, (String, bool)> = solved_comps
            .iter()
            .map(|c| (c.id, (c.display_name.clone(), c.fixed)))
            .collect();

        // Partition active free components & mates into independent connected kinematic clusters
        // via Union-Find (DSU) so disjoint sub-mechanisms solve independently (and in parallel).
        let n_free = all_free_ids.len();
        let mut parent: Vec<usize> = (0..n_free).collect();
        fn dsu_find(parent: &mut [usize], mut x: usize) -> usize {
            while parent[x] != x {
                parent[x] = parent[parent[x]];
                x = parent[x];
            }
            x
        }
        for &(_, mate) in &active_mates {
            if let (Some(&ia), Some(&ib)) = (
                free_comp_map.get(&mate.comp_a),
                free_comp_map.get(&mate.comp_b),
            ) {
                let ra = dsu_find(&mut parent, ia);
                let rb = dsu_find(&mut parent, ib);
                if ra != rb {
                    parent[rb] = ra;
                }
            }
        }

        struct ClusterInput<'a> {
            free_ids: Vec<ComponentId>,
            free_poses: Vec<Pose3D>,
            mates: Vec<(usize, &'a AssemblyMate)>,
        }
        let mut root_to_cluster: HashMap<usize, usize> = HashMap::new();
        let mut clusters: Vec<ClusterInput<'_>> = Vec::new();
        for idx in 0..n_free {
            let r = dsu_find(&mut parent, idx);
            let cid = match root_to_cluster.get(&r) {
                Some(&c) => c,
                None => {
                    let c = clusters.len();
                    root_to_cluster.insert(r, c);
                    clusters.push(ClusterInput {
                        free_ids: Vec::new(),
                        free_poses: Vec::new(),
                        mates: Vec::new(),
                    });
                    c
                }
            };
            clusters[cid].free_ids.push(all_free_ids[idx]);
            clusters[cid].free_poses.push(all_free_poses[idx]);
        }

        let mut fixed_only_mates: Vec<(usize, &AssemblyMate)> = Vec::new();
        for &(orig_idx, mate) in &active_mates {
            let cl_opt = free_comp_map
                .get(&mate.comp_a)
                .or_else(|| free_comp_map.get(&mate.comp_b))
                .map(|&fi| {
                    let r = dsu_find(&mut parent, fi);
                    root_to_cluster[&r]
                });
            if let Some(cl_idx) = cl_opt {
                clusters[cl_idx].mates.push((orig_idx, mate));
            } else {
                fixed_only_mates.push((orig_idx, mate));
            }
        }

        type ClusterNullBasis = (HashMap<ComponentId, usize>, Vec<Vec<f64>>);
        type ClusterResidualEval = (Vec<f64>, Vec<f64>, Vec<bool>, Vec<(usize, usize)>);

        struct ClusterOutput {
            solved_poses: Vec<(ComponentId, Pose3D)>,
            mate_diagnostics: Vec<MateDiagnostic>,
            diagnostics: Vec<String>,
            dof_status: HashMap<ComponentId, ComponentDofStatus>,
            null_basis: Option<ClusterNullBasis>,
            remaining_dof: usize,
            mate_residual_mm: f64,
            mate_angular_residual_deg: f64,
            any_conflicting: bool,
            any_redundant: bool,
            used_sparse_ldlt: bool,
            used_sparse_qr: bool,
            lm_iterations: usize,
        }

        let solve_one_cluster = |cl: &ClusterInput<'_>| -> ClusterOutput {
            let mut free_poses = cl.free_poses.clone();
            let free_ids = &cl.free_ids;
            let n_free_cl = free_ids.len();
            let n_vars = n_free_cl * 6;
            let mut free_index: HashMap<ComponentId, usize> = HashMap::with_capacity(n_free_cl);
            for (k, &cid) in free_ids.iter().enumerate() {
                free_index.insert(cid, k);
            }

            // Adaptive characteristic length L_char derived from cluster coordinate/anchor extent.
            let mut bmin = [f64::INFINITY; 3];
            let mut bmax = [f64::NEG_INFINITY; 3];
            let mut extend_pt = |p: [f64; 3]| {
                for a in 0..3 {
                    if p[a].is_finite() {
                        bmin[a] = bmin[a].min(p[a]);
                        bmax[a] = bmax[a].max(p[a]);
                    }
                }
            };
            for p in &free_poses {
                extend_pt(p.t);
            }
            for &(_, mate) in &cl.mates {
                if let Some(fp) = fixed_poses.get(&mate.comp_a) {
                    extend_pt(fp.t);
                }
                if let Some(fp) = fixed_poses.get(&mate.comp_b) {
                    extend_pt(fp.t);
                }
                if let Some(a) = mate.anchor_a {
                    extend_pt(a.origin_mm);
                }
                if let Some(b) = mate.anchor_b {
                    extend_pt(b.origin_mm);
                }
            }
            let span = if bmin[0].is_finite() && bmax[0].is_finite() {
                (bmax[0] - bmin[0])
                    .hypot(bmax[1] - bmin[1])
                    .hypot(bmax[2] - bmin[2])
            } else {
                0.0
            };
            let l_char_mm = if span > 1.0 {
                (span * 0.5).clamp(25.0, 1000.0)
            } else {
                50.0
            };

            let eval_pose = |poses: &[Pose3D], cid: ComponentId| -> Pose3D {
                if let Some(&k) = free_index.get(&cid) {
                    poses[k]
                } else {
                    fixed_poses[&cid]
                }
            };

            let eval_cluster_residuals = |poses: &[Pose3D]| -> ClusterResidualEval {
                let mut buf = MateResidualBuf::with_capacity(cl.mates.len() * 4);
                let mut spans = Vec::with_capacity(cl.mates.len());
                for &(_, mate) in &cl.mates {
                    let start = buf.scaled.len();
                    let pa = eval_pose(poses, mate.comp_a);
                    let pb = eval_pose(poses, mate.comp_b);
                    eval_single_mate_residuals(mate, pa, pb, l_char_mm, None, &mut buf);
                    spans.push((start, buf.scaled.len() - start));
                }
                (buf.scaled, buf.raw, buf.is_ang, spans)
            };

            // O(M) Block-Sparse Local 2-Body Jacobian: each mate perturbs ONLY its 1..2 incident
            // components (6 or 12 local tangent columns), producing <= 12 nonzeros per row.
            let compute_sparse_jacobian =
                |poses: &[Pose3D], spans: &[(usize, usize)]| -> Vec<SparseJacRow> {
                    let m_rows: usize = spans.iter().map(|&(_, c)| c).sum();
                    let mut jac_rows: Vec<SparseJacRow> = (0..m_rows)
                        .map(|_| SparseJacRow {
                            cols: Vec::with_capacity(12),
                        })
                        .collect();
                    if m_rows == 0 || n_vars == 0 {
                        return jac_rows;
                    }
                    let eps = 1e-6_f64;
                    let inv_2eps = 0.5 / eps;
                    let mut buf_p = MateResidualBuf::with_capacity(6);
                    let mut buf_m = MateResidualBuf::with_capacity(6);

                    for (mi, &(_, mate)) in cl.mates.iter().enumerate() {
                        let (row_start, row_cnt) = spans[mi];
                        if row_cnt == 0 {
                            continue;
                        }
                        let pa_base = eval_pose(poses, mate.comp_a);
                        let pb_base = eval_pose(poses, mate.comp_b);
                        let def_ax = mate_default_axis(&mate.kind);
                        let anc_a = mate.anchor_a.unwrap_or(MateAnchor::new([0.0; 3], def_ax));
                        let wa_n = v3_norm(pa_base.q.rot_vec(anc_a.axis));
                        let frozen = ortho_basis(wa_n);

                        let ka = free_index.get(&mate.comp_a).copied();
                        let kb = free_index.get(&mate.comp_b).copied();

                        for (side_idx, free_k_opt) in [(0usize, ka), (1usize, kb)] {
                            let Some(k) = free_k_opt else {
                                continue;
                            };
                            let col_base = 6 * k;
                            for local_d in 0..6 {
                                let (pa_p, pb_p, pa_m, pb_m) = if side_idx == 0 {
                                    (
                                        perturb_pose_tangent(pa_base, local_d, eps, l_char_mm),
                                        pb_base,
                                        perturb_pose_tangent(pa_base, local_d, -eps, l_char_mm),
                                        pb_base,
                                    )
                                } else {
                                    (
                                        pa_base,
                                        perturb_pose_tangent(pb_base, local_d, eps, l_char_mm),
                                        pa_base,
                                        perturb_pose_tangent(pb_base, local_d, -eps, l_char_mm),
                                    )
                                };
                                buf_p.clear();
                                buf_m.clear();
                                eval_single_mate_residuals(
                                    mate,
                                    pa_p,
                                    pb_p,
                                    l_char_mm,
                                    Some(frozen),
                                    &mut buf_p,
                                );
                                eval_single_mate_residuals(
                                    mate,
                                    pa_m,
                                    pb_m,
                                    l_char_mm,
                                    Some(frozen),
                                    &mut buf_m,
                                );
                                let cnt = row_cnt.min(buf_p.scaled.len()).min(buf_m.scaled.len());
                                for r in 0..cnt {
                                    let dv = if buf_p.wrap_diff[r] {
                                        wrap_rad(buf_p.raw[r] - buf_m.raw[r]) * l_char_mm * inv_2eps
                                    } else {
                                        (buf_p.scaled[r] - buf_m.scaled[r]) * inv_2eps
                                    };
                                    if dv.abs() > 1e-14 && dv.is_finite() {
                                        jac_rows[row_start + r].cols.push((col_base + local_d, dv));
                                    }
                                }
                            }
                        }
                        for r in 0..row_cnt {
                            jac_rows[row_start + r]
                                .cols
                                .sort_unstable_by_key(|&(c, _)| c);
                        }
                    }
                    jac_rows
                };

            let apply_tangent_step = |base: &[Pose3D], dx: &[f64]| -> Vec<Pose3D> {
                let mut out = base.to_vec();
                for k in 0..base.len() {
                    out[k].t[0] += dx[6 * k];
                    out[k].t[1] += dx[6 * k + 1];
                    out[k].t[2] += dx[6 * k + 2];
                    let w = [
                        dx[6 * k + 3] / l_char_mm,
                        dx[6 * k + 4] / l_char_mm,
                        dx[6 * k + 5] / l_char_mm,
                    ];
                    out[k].q = Quat::from_rotvec(w).mul(out[k].q).normalized();
                }
                out
            };

            // Deterministic singular-start kick / saddle-point escape for `MateKind::Perpendicular`:
            // at exact parallel/antiparallel start (`|dot(wa_n, wb_n)| > 1 - 1e-8`), central FD of
            // `dot` is identically zero. Pick a canonical deterministic orthogonal axis (preferring
            // any free-DOF axis that strictly reduces cluster cost, with deterministic tie-breaking).
            let try_kick_singular_perpendicular = |poses: &[Pose3D],
                                                   cost_cur: f64,
                                                   allow_non_decreasing: bool,
                                                   axis_slot: usize|
             -> Option<Vec<Pose3D>> {
                let mut working = poses.to_vec();
                let mut working_cost = cost_cur;
                let mut any_kicked = false;
                let kick_rad = if allow_non_decreasing {
                    0.15_f64
                } else {
                    0.2_f64
                };
                let dot_thresh = if allow_non_decreasing {
                    1.0 - 1e-6
                } else {
                    1.0 - 1e-8
                };

                for &(_, mate) in &cl.mates {
                    if !matches!(mate.kind, MateKind::Perpendicular { .. }) {
                        continue;
                    }
                    let pa = eval_pose(&working, mate.comp_a);
                    let pb = eval_pose(&working, mate.comp_b);
                    let def_ax = mate_default_axis(&mate.kind);
                    let anc_a = mate.anchor_a.unwrap_or(MateAnchor::new([0.0; 3], def_ax));
                    let anc_b = mate.anchor_b.unwrap_or(MateAnchor::new([0.0; 3], def_ax));
                    let wa_n = v3_norm(pa.q.rot_vec(anc_a.axis));
                    let wb_n = v3_norm(pb.q.rot_vec(anc_b.axis));
                    if v3_dot(wa_n, wb_n).abs() <= dot_thresh {
                        continue;
                    }
                    let axes = canonical_perp_kick_axes(wa_n);
                    let targets: [(Option<usize>, [f64; 3]); 2] = [
                        (
                            free_index.get(&mate.comp_b).copied(),
                            v3_add(pb.t, pb.q.rot_vec(anc_b.origin_mm)),
                        ),
                        (
                            free_index.get(&mate.comp_a).copied(),
                            v3_add(pa.t, pa.q.rot_vec(anc_a.origin_mm)),
                        ),
                    ];
                    if !allow_non_decreasing {
                        let mut best_cand: Option<(Vec<Pose3D>, f64)> = None;
                        for (free_k_opt, pivot) in targets {
                            let Some(k) = free_k_opt else {
                                continue;
                            };
                            for ax in axes {
                                let mut cand = working.clone();
                                cand[k] =
                                    rotate_pose_about_world_point(working[k], pivot, ax, kick_rad);
                                let (r_c, _, _, _) = eval_cluster_residuals(&cand);
                                let c_val: f64 = r_c.iter().map(|v| v * v).sum();
                                if c_val.is_finite() && c_val < working_cost - 1e-12 {
                                    let is_better = match &best_cand {
                                        None => true,
                                        Some((_, prev_best)) => c_val < *prev_best - 1e-9,
                                    };
                                    if is_better {
                                        best_cand = Some((cand, c_val));
                                    }
                                }
                            }
                        }
                        if let Some((best_p, best_c)) = best_cand {
                            working = best_p;
                            working_cost = best_c;
                            any_kicked = true;
                        }
                    } else {
                        let ax = axes[axis_slot % axes.len()];
                        for (free_k_opt, pivot) in targets {
                            let Some(k) = free_k_opt else {
                                continue;
                            };
                            working[k] =
                                rotate_pose_about_world_point(working[k], pivot, ax, kick_rad);
                            any_kicked = true;
                            break;
                        }
                    }
                }
                any_kicked.then_some(working)
            };

            let mut used_sparse_ldlt = false;
            let mut lm_iterations = 0usize;
            let mut lambda = 1e-4_f64;
            if n_vars > 0 && !cl.mates.is_empty() {
                let (r_init, _, _, _) = eval_cluster_residuals(&free_poses);
                let init_cost: f64 = r_init.iter().map(|v| v * v).sum();
                if init_cost.is_finite() {
                    if let Some(kicked) =
                        try_kick_singular_perpendicular(&free_poses, init_cost, false, 0)
                    {
                        free_poses = kicked;
                    }
                }
                let (r_start, _, _, _) = eval_cluster_residuals(&free_poses);
                let mut best_poses = free_poses.clone();
                let mut best_cost: f64 = r_start.iter().map(|v| v * v).sum();
                let mut saddle_escapes = 0usize;

                for _iter in 0..60 {
                    let (r_cur, _, _, spans) = eval_cluster_residuals(&free_poses);
                    let m = r_cur.len();
                    if m == 0 || r_cur.iter().any(|v| !v.is_finite()) {
                        break;
                    }
                    let cost_cur: f64 = r_cur.iter().map(|v| v * v).sum();
                    if cost_cur.is_finite() && cost_cur < best_cost {
                        best_cost = cost_cur;
                        best_poses = free_poses.clone();
                    }
                    let max_r = r_cur.iter().map(|v| v.abs()).fold(0.0_f64, f64::max);
                    if max_r < 1e-8 {
                        break;
                    }
                    lm_iterations += 1;
                    let jac_rows = compute_sparse_jacobian(&free_poses, &spans);

                    let dq_opt = if n_vars <= 24 {
                        let mut h_mat = vec![0.0_f64; n_vars * n_vars];
                        let mut g_vec = vec![0.0_f64; n_vars];
                        for (row, jrow) in jac_rows.iter().enumerate() {
                            let rv = r_cur[row];
                            let cols = &jrow.cols;
                            for a in 0..cols.len() {
                                let (ca, va) = cols[a];
                                g_vec[ca] -= va * rv;
                                h_mat[ca * n_vars + ca] += va * va;
                                for &(cb, vb) in &cols[(a + 1)..] {
                                    let p = va * vb;
                                    h_mat[ca * n_vars + cb] += p;
                                    h_mat[cb * n_vars + ca] += p;
                                }
                            }
                        }
                        for i in 0..n_vars {
                            h_mat[i * n_vars + i] += lambda;
                        }
                        solve_dense_linear(&mut h_mat, &mut g_vec, n_vars)
                    } else {
                        used_sparse_ldlt = true;
                        let mut g_vec = vec![0.0_f64; n_vars];
                        let mut triplets: Vec<(usize, usize, f64)> =
                            Vec::with_capacity(jac_rows.len() * 24 + n_vars);
                        for (row, jrow) in jac_rows.iter().enumerate() {
                            let rv = r_cur[row];
                            let cols = &jrow.cols;
                            for a in 0..cols.len() {
                                let (ca, va) = cols[a];
                                g_vec[ca] -= va * rv;
                                triplets.push((ca, ca, va * va));
                                for &(cb, vb) in &cols[(a + 1)..] {
                                    triplets.push((ca, cb, va * vb));
                                }
                            }
                        }
                        for i in 0..n_vars {
                            triplets.push((i, i, lambda));
                        }
                        let h_csc =
                            crate::fem_direct::SparseSymCsc::from_triplets(n_vars, &triplets);
                        crate::fem_direct::SparseLdltFactor::factorize(&h_csc)
                            .ok()
                            .and_then(|fac| {
                                let mut sol = fac.solve(&g_vec);
                                let ax = h_csc.matvec(&sol);
                                let res: Vec<f64> =
                                    g_vec.iter().zip(&ax).map(|(b, a)| b - a).collect();
                                let corr = fac.solve(&res);
                                for (s, c) in sol.iter_mut().zip(&corr) {
                                    *s += *c;
                                }
                                sol.iter().all(|v| v.is_finite()).then_some(sol)
                            })
                    };

                    let Some(dq) = dq_opt else {
                        lambda = (lambda * 10.0).min(1e8);
                        continue;
                    };
                    if !dq.iter().all(|v| v.is_finite()) {
                        lambda = (lambda * 10.0).min(1e8);
                        continue;
                    }
                    let max_dq = dq.iter().map(|v| v.abs()).fold(0.0_f64, f64::max);
                    if max_dq < 1e-10 {
                        if saddle_escapes < 2 {
                            if let Some(escaped) = try_kick_singular_perpendicular(
                                &free_poses,
                                cost_cur,
                                true,
                                saddle_escapes,
                            ) {
                                saddle_escapes += 1;
                                free_poses = escaped;
                                lambda = 1e-4;
                                continue;
                            }
                        }
                        break;
                    }

                    let mut dq_clamped = dq;
                    for k in 0..n_free_cl {
                        let w_norm = (dq_clamped[6 * k + 3].powi(2)
                            + dq_clamped[6 * k + 4].powi(2)
                            + dq_clamped[6 * k + 5].powi(2))
                        .sqrt()
                            / l_char_mm;
                        if w_norm > 0.7 {
                            let s = 0.7 / w_norm;
                            dq_clamped[6 * k + 3] *= s;
                            dq_clamped[6 * k + 4] *= s;
                            dq_clamped[6 * k + 5] *= s;
                        }
                    }

                    let poses_try = apply_tangent_step(&free_poses, &dq_clamped);
                    let (r_try, _, _, _) = eval_cluster_residuals(&poses_try);
                    let cost_try: f64 = r_try.iter().map(|v| v * v).sum();
                    if cost_try.is_finite() && cost_try < cost_cur {
                        free_poses = poses_try;
                        if cost_try < best_cost {
                            best_cost = cost_try;
                            best_poses = free_poses.clone();
                        }
                        lambda = (lambda * 0.3).max(1e-10);
                    } else {
                        lambda = (lambda * 5.0).min(1e8);
                    }
                }
                let (r_end, _, _, _) = eval_cluster_residuals(&free_poses);
                let end_cost: f64 = r_end.iter().map(|v| v * v).sum();
                if !end_cost.is_finite() || best_cost < end_cost {
                    free_poses = best_poses;
                }
            }

            let (r_fin_scaled, r_raw_final, is_ang_final, mate_spans) =
                eval_cluster_residuals(&free_poses);
            let m_total = r_raw_final.len();
            let jac_sparse = if m_total > 0 && n_vars > 0 {
                compute_sparse_jacobian(&free_poses, &mate_spans)
            } else {
                Vec::new()
            };

            let mut mate_residual_mm = 0.0_f64;
            let mut mate_angular_residual_deg = 0.0_f64;
            for row in 0..m_total {
                let rv = r_raw_final[row];
                if !rv.is_finite() {
                    if is_ang_final[row] {
                        mate_angular_residual_deg = f64::INFINITY;
                    } else {
                        mate_residual_mm = f64::INFINITY;
                    }
                } else if is_ang_final[row] {
                    mate_angular_residual_deg =
                        mate_angular_residual_deg.max(rv.abs().to_degrees());
                } else {
                    mate_residual_mm = mate_residual_mm.max(rv.abs());
                }
            }

            // Pre-classify residual satisfaction/conflict FIRST so Conflicting and non-finite
            // mate rows are strictly excluded from Jacobian scale, rank, QR, and nullspace!
            struct MatePreEval {
                orig_mate_idx: usize,
                m_lin_mm: f64,
                m_ang_deg: f64,
                is_conflicting: bool,
                active_rows: Vec<usize>,
            }
            let mut mate_pre: Vec<MatePreEval> = Vec::with_capacity(cl.mates.len());
            let mut jac_inf_norm = 0.0_f64;
            for (mi, &(orig_mate_idx, _)) in cl.mates.iter().enumerate() {
                let (start, cnt) = mate_spans[mi];
                let (m_lin_mm, m_ang_deg, m_non_finite) =
                    summarize_mate_span(&r_raw_final, &is_ang_final, start, cnt);
                let scaled_non_finite = r_fin_scaled
                    .iter()
                    .skip(start)
                    .take(cnt)
                    .any(|v| !v.is_finite());
                let is_conflicting =
                    m_non_finite || scaled_non_finite || m_lin_mm > 1e-2 || m_ang_deg > 0.1;
                if !is_conflicting {
                    for jrow in jac_sparse.iter().skip(start).take(cnt) {
                        let row_l1: f64 = jrow.cols.iter().map(|&(_, v)| v.abs()).sum();
                        if row_l1.is_finite() {
                            jac_inf_norm = jac_inf_norm.max(row_l1);
                        }
                    }
                }
                mate_pre.push(MatePreEval {
                    orig_mate_idx,
                    m_lin_mm,
                    m_ang_deg,
                    is_conflicting,
                    active_rows: Vec::new(),
                });
            }
            let jac_scale = jac_inf_norm.max(1.0);
            let rank_tol = 1e-6 * jac_scale;
            let active_row_norm_sq_tol = rank_tol * rank_tol;
            let mut active_row_indices: Vec<usize> = Vec::new();
            for (mi, pre) in mate_pre.iter_mut().enumerate() {
                if pre.is_conflicting {
                    continue;
                }
                let (start, cnt) = mate_spans[mi];
                for (row, jrow) in jac_sparse.iter().enumerate().skip(start).take(cnt) {
                    let rn2: f64 = jrow.cols.iter().map(|&(_, v)| v * v).sum();
                    if rn2.is_finite() && rn2 > active_row_norm_sq_tol {
                        pre.active_rows.push(row);
                        active_row_indices.push(row);
                    }
                }
            }

            let use_sparse_qr = n_vars > 120;
            let (
                jac_rank,
                null_basis_opt,
                mate_diagnostics,
                cl_diags,
                any_conflicting,
                any_redundant,
                dof_status,
            ) = {
                // Compute authoritative rank & nullspace over valid (non-conflicting, finite) rows
                let (rk, nb_opt, d_status) = if !use_sparse_qr {
                    let mut jac_dense = vec![0.0_f64; m_total * n_vars];
                    for (row, jrow) in jac_sparse.iter().enumerate() {
                        for &(c, v) in &jrow.cols {
                            jac_dense[row * n_vars + c] = v;
                        }
                    }
                    let (rk, nb) = if n_vars > 0 && !active_row_indices.is_empty() {
                        dense_nullspace_subset(&jac_dense, n_vars, &active_row_indices, rank_tol)
                    } else {
                        (0usize, Vec::new())
                    };
                    let d_null = nb.len();
                    let no_active = active_row_indices.is_empty();
                    let mut d_status = HashMap::with_capacity(n_free_cl);
                    for (k, &cid) in free_ids.iter().enumerate() {
                        let st = if no_active {
                            ComponentDofStatus::UnderConstrained(6)
                        } else if d_null == 0 {
                            ComponentDofStatus::FullyConstrained
                        } else {
                            let mut sub = vec![0.0_f64; 6 * d_null];
                            for (j, vec_j) in nb.iter().enumerate() {
                                for r in 0..6 {
                                    sub[r * d_null + j] = vec_j[6 * k + r];
                                }
                            }
                            let cd = dense_rank(sub, 6, d_null, 1e-6);
                            if cd == 0 {
                                ComponentDofStatus::FullyConstrained
                            } else {
                                ComponentDofStatus::UnderConstrained(cd.min(6) as u8)
                            }
                        };
                        d_status.insert(cid, st);
                    }
                    let nb_opt = if !no_active && !nb.is_empty() {
                        Some((free_index.clone(), nb))
                    } else {
                        None
                    };
                    (rk, nb_opt, d_status)
                } else {
                    let mut qr = SparseGivensQr::new(n_vars);
                    for &row in &active_row_indices {
                        qr.insert_row(jac_sparse[row].cols.clone(), rank_tol);
                    }
                    let rk = qr.rank;
                    let rem = n_vars.saturating_sub(rk);
                    let mut d_status = HashMap::with_capacity(n_free_cl);
                    let small_nb = if rem > 0 {
                        qr.nullspace_basis_if_small(64)
                    } else {
                        None
                    };
                    if rem == 0 {
                        for &cid in free_ids {
                            d_status.insert(cid, ComponentDofStatus::FullyConstrained);
                        }
                    } else if let Some(ref nb) = small_nb {
                        let d_null = nb.len();
                        for (k, &cid) in free_ids.iter().enumerate() {
                            let mut sub = vec![0.0_f64; 6 * d_null];
                            for (j, vec_j) in nb.iter().enumerate() {
                                for r in 0..6 {
                                    sub[r * d_null + j] = vec_j[6 * k + r];
                                }
                            }
                            let cd = dense_rank(sub, 6, d_null, 1e-6);
                            let st = if cd == 0 {
                                ComponentDofStatus::FullyConstrained
                            } else {
                                ComponentDofStatus::UnderConstrained(cd.min(6) as u8)
                            };
                            d_status.insert(cid, st);
                        }
                    } else {
                        let movable = qr.movable_coordinates();
                        for (k, &cid) in free_ids.iter().enumerate() {
                            let any_movable = (0..6).any(|r| movable[6 * k + r]);
                            let st = if !any_movable {
                                ComponentDofStatus::FullyConstrained
                            } else {
                                ComponentDofStatus::Unverified
                            };
                            d_status.insert(cid, st);
                        }
                    }
                    let nb_opt = small_nb.map(|nb| (free_index.clone(), nb));
                    (rk, nb_opt, d_status)
                };

                // Classify per-mate independence & partial/full redundancy for ANY cluster size (incl. > 64, 128, 256+):
                // - Fast path: when `active_row_indices.len() == rk`, every valid active equation is independent.
                // - When redundant (`active_row_indices.len() > rk`):
                //   1. O(M) bucketed exact duplicate deduplication (preserving `[dup1=Satisfied, dup2=Redundant]`).
                //   2. ONE column-pivoted sparse Givens QR factorization of J_kept yielding an exact orthonormal
                //      basis U in R^{m_kept x k} of the left nullspace ker(J_kept^T) via reverse Givens rotations.
                //   3. Exact permutation-invariant essential rank contribution for every kept mate M_i (row set I_i):
                //        essential_gain(M_i) = rank(J_kept) - rank(J_{kept \ {i}}) = |I_i| - rank(U_{I_i, :}).
                let has_cluster_redundancy = active_row_indices.len() > rk;
                let mut per_mate_indep: Vec<usize> = mate_pre
                    .iter()
                    .map(|p| {
                        if p.is_conflicting {
                            0
                        } else {
                            p.active_rows.len()
                        }
                    })
                    .collect();

                if has_cluster_redundancy {
                    let active_mates_idx: Vec<usize> = mate_pre
                        .iter()
                        .enumerate()
                        .filter_map(|(mi, p)| {
                            (!p.is_conflicting && !p.active_rows.is_empty()).then_some(mi)
                        })
                        .collect();

                    let mut kept: Vec<usize> = Vec::with_capacity(active_mates_idx.len());
                    let mut dup_buckets: HashMap<((usize, usize), usize, usize), Vec<usize>> =
                        HashMap::new();
                    let mut pair_buf: Vec<usize> = Vec::with_capacity(12);
                    let body_tol = rank_tol * 0.1;

                    for &mi in &active_mates_idx {
                        let rows_i = &mate_pre[mi].active_rows;
                        let rk_i = sparse_small_subset_rank(&jac_sparse, rows_i, rank_tol);
                        let mut is_exact_dup = false;
                        let mut b0 = usize::MAX;
                        let mut b1 = usize::MAX;
                        for &r in rows_i {
                            for &(c, v) in &jac_sparse[r].cols {
                                if v.is_finite() && v.abs() > body_tol {
                                    let blk = c / 6;
                                    if b0 == usize::MAX || blk == b0 {
                                        b0 = blk;
                                    } else if b1 == usize::MAX || blk == b1 {
                                        b1 = blk;
                                    }
                                }
                            }
                        }
                        let support_key = if b0 <= b1 { (b0, b1) } else { (b1, b0) };
                        if rk_i > 0 {
                            let bucket_key = (support_key, rows_i.len(), rk_i);
                            if let Some(candidates) = dup_buckets.get(&bucket_key) {
                                for &mj in candidates {
                                    pair_buf.clear();
                                    pair_buf.extend_from_slice(&mate_pre[mj].active_rows);
                                    pair_buf.extend_from_slice(rows_i);
                                    if sparse_small_subset_rank(&jac_sparse, &pair_buf, rank_tol)
                                        == rk_i
                                    {
                                        is_exact_dup = true;
                                        break;
                                    }
                                }
                            }
                            if !is_exact_dup {
                                dup_buckets.entry(bucket_key).or_default().push(mi);
                            }
                        }
                        if is_exact_dup {
                            per_mate_indep[mi] = 0;
                        } else {
                            kept.push(mi);
                        }
                    }

                    let m_kept: usize = kept.iter().map(|&mi| mate_pre[mi].active_rows.len()).sum();
                    if m_kept > rk {
                        let kept_rows: Vec<&[usize]> = kept
                            .iter()
                            .map(|&mi| mate_pre[mi].active_rows.as_slice())
                            .collect();
                        let (kept_indep, _) = classify_kept_mates_left_nullspace_with_loo(
                            &jac_sparse,
                            &kept_rows,
                            n_vars,
                            rk,
                            rank_tol,
                            use_sparse_qr,
                        );
                        for (&mi, indep_i) in kept.iter().zip(kept_indep) {
                            per_mate_indep[mi] = indep_i;
                        }
                    }
                }

                let mut m_diags = Vec::with_capacity(cl.mates.len());
                let mut c_diags = Vec::new();
                let mut conf = false;
                let mut red = has_cluster_redundancy;
                for (mi, &(_, mate)) in cl.mates.iter().enumerate() {
                    let pre = &mate_pre[mi];
                    let (ca_name, ca_fix) = comp_meta
                        .get(&mate.comp_a)
                        .map(|(n, f)| (n.as_str(), *f))
                        .unwrap_or(("Komponente A", false));
                    let (cb_name, cb_fix) = comp_meta
                        .get(&mate.comp_b)
                        .map(|(n, f)| (n.as_str(), *f))
                        .unwrap_or(("Komponente B", false));
                    let active_eqs = pre.active_rows.len();
                    let indep_rk = per_mate_indep[mi];
                    let red_eqs = active_eqs.saturating_sub(indep_rk);

                    let (status, severity, cause_de, suggestion_de) = if pre.is_conflicting {
                        conf = true;
                        c_diags.push(format!(
                            "Konflikt in Verknüpfung '{}': Restfehler {:.3} mm / {:.2}°",
                            mate.name, pre.m_lin_mm, pre.m_ang_deg
                        ));
                        format_mate_conflict(
                            &mate.name,
                            ca_name,
                            ca_fix,
                            cb_name,
                            cb_fix,
                            pre.m_lin_mm,
                            pre.m_ang_deg,
                        )
                    } else if active_eqs > 0 && indep_rk == 0 {
                        red = true;
                        c_diags.push(format!(
                            "Überbestimmt / Redundant: Verknüpfung '{}' fügt 0/{active_eqs} neue unabhängige Zwangsbedingungen hinzu",
                            mate.name
                        ));
                        format_mate_redundant(&mate.name, ca_name, cb_name)
                    } else if active_eqs > 0 && indep_rk < active_eqs {
                        red = true;
                        c_diags.push(format!(
                            "Überbestimmt / Teilweise redundant: Verknüpfung '{}' trägt {indep_rk}/{active_eqs} unabhängige Gleichungen bei ({red_eqs} redundant)",
                            mate.name
                        ));
                        format_mate_partially_redundant(
                            &mate.name, ca_name, cb_name, indep_rk, active_eqs, red_eqs,
                        )
                    } else {
                        (
                            MateStatus::Satisfied,
                            "ok".into(),
                            String::new(),
                            String::new(),
                        )
                    };
                    m_diags.push(MateDiagnostic {
                        mate_id: mate.id,
                        mate_index: pre.orig_mate_idx,
                        name: mate.name.clone(),
                        status,
                        severity,
                        cause_de,
                        suggestion_de,
                        residual_mm: pre.m_lin_mm,
                        angular_residual_deg: pre.m_ang_deg,
                        active_equation_count: active_eqs,
                        independent_rank_contribution: indep_rk,
                        redundant_equation_count: red_eqs,
                    });
                }
                (rk, nb_opt, m_diags, c_diags, conf, red, d_status)
            };

            ClusterOutput {
                solved_poses: free_ids.iter().copied().zip(free_poses).collect(),
                mate_diagnostics,
                diagnostics: cl_diags,
                dof_status,
                null_basis: null_basis_opt,
                remaining_dof: n_vars.saturating_sub(jac_rank),
                mate_residual_mm,
                mate_angular_residual_deg,
                any_conflicting,
                any_redundant,
                used_sparse_ldlt,
                used_sparse_qr: use_sparse_qr,
                lm_iterations,
            }
        };

        // Bounded work-stealing worker pool capped at min(available_parallelism, 16, clusters.len()):
        // eliminates unbounded OS thread creation on large assemblies with hundreds/thousands of clusters.
        let (cluster_outputs, worker_threads_used): (Vec<ClusterOutput>, usize) =
            if clusters.len() >= 4 {
                use std::sync::atomic::{AtomicUsize, Ordering};
                let n_workers = std::thread::available_parallelism()
                    .map(|n| n.get())
                    .unwrap_or(4)
                    .clamp(1, 16)
                    .min(clusters.len());
                let next_idx = AtomicUsize::new(0);
                let chunks: Vec<Vec<(usize, ClusterOutput)>> = std::thread::scope(|s| {
                    let handles: Vec<_> = (0..n_workers)
                        .map(|_| {
                            let next_ref = &next_idx;
                            let clusters_ref = &clusters;
                            let solve_ref = &solve_one_cluster;
                            s.spawn(move || {
                                let mut local = Vec::new();
                                loop {
                                    let idx = next_ref.fetch_add(1, Ordering::Relaxed);
                                    if idx >= clusters_ref.len() {
                                        break;
                                    }
                                    local.push((idx, solve_ref(&clusters_ref[idx])));
                                }
                                local
                            })
                        })
                        .collect();
                    handles.into_iter().filter_map(|h| h.join().ok()).collect()
                });
                let mut ordered: Vec<Option<ClusterOutput>> =
                    (0..clusters.len()).map(|_| None).collect();
                for chunk in chunks {
                    for (idx, out) in chunk {
                        ordered[idx] = Some(out);
                    }
                }
                // If any worker thread failed unexpectedly, deterministically solve any missing cluster inline.
                let outputs: Vec<ClusterOutput> = ordered
                    .into_iter()
                    .enumerate()
                    .map(|(idx, slot)| slot.unwrap_or_else(|| solve_one_cluster(&clusters[idx])))
                    .collect();
                (outputs, n_workers)
            } else {
                (clusters.iter().map(&solve_one_cluster).collect(), 1)
            };

        let cluster_count = clusters.len();
        let mut total_remaining_dof = unmated_free_dof;
        let mut mate_residual_mm = 0.0_f64;
        let mut mate_angular_residual_deg = 0.0_f64;
        let mut any_conflicting = false;
        let mut any_redundant = false;
        let mut used_sparse_ldlt = false;
        let mut used_sparse_qr = false;
        let mut max_lm_iterations = 0usize;
        let mut mate_diagnostics: Vec<MateDiagnostic> = Vec::with_capacity(active_mates.len());
        let mut dof_status: HashMap<ComponentId, ComponentDofStatus> =
            HashMap::with_capacity(solved_comps.len());
        let mut cluster_nullspaces: Vec<ClusterNullBasis> = Vec::new();

        for cl_out in cluster_outputs {
            total_remaining_dof += cl_out.remaining_dof;
            mate_residual_mm = mate_residual_mm.max(cl_out.mate_residual_mm);
            mate_angular_residual_deg =
                mate_angular_residual_deg.max(cl_out.mate_angular_residual_deg);
            any_conflicting |= cl_out.any_conflicting;
            any_redundant |= cl_out.any_redundant;
            used_sparse_ldlt |= cl_out.used_sparse_ldlt;
            used_sparse_qr |= cl_out.used_sparse_qr;
            max_lm_iterations = max_lm_iterations.max(cl_out.lm_iterations);
            for (cid, pose) in cl_out.solved_poses {
                pos.insert(cid, pose.t);
                rot.insert(cid, pose.q.to_euler_xyz_deg());
            }
            diagnostics.extend(cl_out.diagnostics);
            mate_diagnostics.extend(cl_out.mate_diagnostics);
            dof_status.extend(cl_out.dof_status);
            if let Some(nb) = cl_out.null_basis {
                cluster_nullspaces.push(nb);
            }
        }

        for &(orig_mate_idx, mate) in &fixed_only_mates {
            let pa = fixed_poses[&mate.comp_a];
            let pb = fixed_poses[&mate.comp_b];
            let mut buf = MateResidualBuf::with_capacity(6);
            eval_single_mate_residuals(mate, pa, pb, 50.0, None, &mut buf);
            let (m_lin_mm, m_ang_deg, m_non_finite) =
                summarize_mate_span(&buf.raw, &buf.is_ang, 0, buf.raw.len());
            mate_residual_mm = mate_residual_mm.max(m_lin_mm);
            mate_angular_residual_deg = mate_angular_residual_deg.max(m_ang_deg);
            let (ca_name, _) = comp_meta
                .get(&mate.comp_a)
                .map(|(n, f)| (n.as_str(), *f))
                .unwrap_or(("Komponente A", true));
            let (cb_name, _) = comp_meta
                .get(&mate.comp_b)
                .map(|(n, f)| (n.as_str(), *f))
                .unwrap_or(("Komponente B", true));
            let fixed_eq_cnt = buf.raw.len();
            let (status, severity, cause_de, suggestion_de, red_eq_cnt) = if m_non_finite
                || m_lin_mm > 1e-2
                || m_ang_deg > 0.1
            {
                any_conflicting = true;
                diagnostics.push(format!(
                    "Konflikt in Verknüpfung '{}': Restfehler {:.3} mm / {:.2}°",
                    mate.name, m_lin_mm, m_ang_deg
                ));
                let (st, sev, cause, sugg) = format_mate_conflict(
                    &mate.name, ca_name, true, cb_name, true, m_lin_mm, m_ang_deg,
                );
                (st, sev, cause, sugg, 0usize)
            } else {
                any_redundant = true;
                diagnostics.push(format!(
                        "Überbestimmt / Redundant: Verknüpfung '{}' verbindet zwei fixierte Komponenten ('{}' und '{}')",
                        mate.name, ca_name, cb_name
                    ));
                (
                        MateStatus::Redundant,
                        "warning".into(),
                        format!(
                            "Verknüpfung '{}' ({} ↔ {}) ist redundant: beide Komponenten sind bereits fixiert.",
                            mate.name, ca_name, cb_name
                        ),
                        format!(
                            "Fixierung einer Komponente aufheben oder Verknüpfung '{}' entfernen.",
                            mate.name
                        ),
                        fixed_eq_cnt,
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
                active_equation_count: fixed_eq_cnt,
                independent_rank_contribution: 0,
                redundant_equation_count: red_eq_cnt,
            });
        }

        mate_diagnostics.sort_by_key(|d| d.mate_index);

        let solve_status = if any_conflicting {
            AssemblySolveStatus::Inconsistent
        } else if any_redundant {
            AssemblySolveStatus::OverConstrained
        } else if total_remaining_dof == 0 {
            AssemblySolveStatus::FullyConstrained
        } else {
            AssemblySolveStatus::UnderConstrained
        };

        for c in solved_comps {
            dof_status.entry(c.id).or_insert_with(|| {
                if c.fixed {
                    ComponentDofStatus::Fixed
                } else {
                    ComponentDofStatus::UnderConstrained(6)
                }
            });
        }
        for c in &self.components {
            if let Some(child_ids) = flattened.flex_children.get(&c.id) {
                let any_free_child = child_ids.iter().any(|cid| {
                    !matches!(dof_status.get(cid), Some(ComponentDofStatus::Fixed) | None)
                });
                let st = if !any_free_child {
                    ComponentDofStatus::Fixed
                } else {
                    let unmated_child_dof = child_ids
                        .iter()
                        .filter(|cid| unmated_free_ids.contains(cid))
                        .count()
                        * 6;
                    let mut coupled_sub_dof = 0usize;
                    let mut accounted: std::collections::HashSet<ComponentId> =
                        std::collections::HashSet::new();
                    for (cl_idx_map, nb) in &cluster_nullspaces {
                        let ks: Vec<usize> = child_ids
                            .iter()
                            .filter_map(|cid| {
                                cl_idx_map.get(cid).copied().inspect(|_| {
                                    accounted.insert(*cid);
                                })
                            })
                            .collect();
                        if !ks.is_empty() && !nb.is_empty() {
                            let d_null = nb.len();
                            let rows = ks.len() * 6;
                            let mut sub = vec![0.0_f64; rows * d_null];
                            for (ci, &k) in ks.iter().enumerate() {
                                for (j, vec_j) in nb.iter().enumerate() {
                                    for r in 0..6 {
                                        sub[(ci * 6 + r) * d_null + j] = vec_j[6 * k + r];
                                    }
                                }
                            }
                            coupled_sub_dof += dense_rank(sub, rows, d_null, 1e-6);
                        }
                    }
                    let any_child_unverified = child_ids.iter().any(|cid| {
                        matches!(dof_status.get(cid), Some(ComponentDofStatus::Unverified))
                    });
                    for cid in child_ids {
                        if !unmated_free_ids.contains(cid) && !accounted.contains(cid) {
                            if let Some(ComponentDofStatus::UnderConstrained(d)) =
                                dof_status.get(cid)
                            {
                                coupled_sub_dof += *d as usize;
                            }
                        }
                    }
                    let sub_dof = coupled_sub_dof + unmated_child_dof;
                    if any_child_unverified {
                        ComponentDofStatus::Unverified
                    } else if sub_dof == 0 {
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
        SolvedKinematics {
            pos,
            rot,
            solve_status,
            total_remaining_dof,
            dof_status,
            mate_diagnostics,
            mate_residual_mm,
            mate_angular_residual_deg,
            cluster_count,
            worker_threads_used,
            used_sparse_ldlt,
            used_sparse_qr,
            max_lm_iterations,
        }
    }

    pub fn solve_and_build(&self, linear_deflection: f64) -> AssemblyBuildOutput {
        self.solve_and_build_with_disk_cache(linear_deflection, None)
    }

    /// Full B-Rep assembly rebuild with exact OCCT collision & clearance checks backed by the
    /// content-addressed persistent SHA-256 B-Rep disk cache (`crate::disk_cache`).
    ///
    /// Pass `Some(dir)` to isolate persistent B-Rep, companion mesh, and pairwise collision
    /// caches inside a dedicated directory (or `None` to use `default_brep_cache_dir()`).
    pub fn solve_and_build_with_disk_cache(
        &self,
        linear_deflection: f64,
        brep_cache_dir: Option<&Path>,
    ) -> AssemblyBuildOutput {
        let t0 = Instant::now();
        let disk_cache_enabled = !crate::disk_cache::is_disk_cache_disabled();
        let brep_dir = brep_cache_dir
            .map(PathBuf::from)
            .unwrap_or_else(crate::disk_cache::default_brep_cache_dir);
        let mesh_dir = match brep_cache_dir {
            Some(custom) => custom.join("mesh_cache"),
            None => crate::disk_cache::default_disk_cache_dir(),
        };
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
        let SolvedKinematics {
            pos,
            rot,
            solve_status,
            total_remaining_dof,
            dof_status,
            mate_diagnostics,
            mate_residual_mm,
            mate_angular_residual_deg,
            ..
        } = self.solve_flattened_kinematics(&flattened, &mut diagnostics);

        // 3. Build local B-Rep solids (via thread-safe LRU cache) and apply solved + exploded transforms
        // Note: `BrepSolid` is `Send`, and all OCCT C++ FFI entrypoints serialize through
        // `g_occt_kernel_mutex` in `hainbuch-kernel`, so B-Rep evaluation runs cleanly on the
        // calling thread while reusing cached B-Rep solids, mass properties, and local meshes.
        struct BuiltComp {
            id: ComponentId,
            root_comp_id: ComponentId,
            group_tags: Vec<ComponentId>,
            last_pattern_depth: Option<usize>,
            leaf_id: String,
            name: String,
            bom_name: String,
            part_number: String,
            material_name: String,
            density_g_cm3: Option<f64>,
            material_status: crate::document::MaterialAssignmentStatus,
            verified_material: Option<MaterialKind>,
            verified_mass_grams: Option<f64>,
            material_provenance_detail: String,
            source_sha256: Option<String>,
            sidecar_sha256: Option<String>,
            source_drift_detected: bool,
            sub_all_materials_verified: bool,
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
            collision_geom_sha256: Option<String>,
            local_mesh: Option<std::sync::Arc<RenderMesh>>,
            leaf_instances: Vec<AssemblyLeafRenderData>,
            world_mesh_override: Option<RenderMesh>,
        }

        let mut built: Vec<BuiltComp> = Vec::new();
        let mut missing_components: Vec<String> = Vec::new();
        let mut material_warnings: Vec<String> = Vec::new();
        let mut unverified_material_components: Vec<String> = Vec::new();
        let active_count = solved_comps.len();
        let exp_f = active_asm.exploded_factor.clamp(0.0, 2.5);
        let deflection_bits = linear_deflection.to_bits();

        struct SubBuildOverride {
            total_mass_grams: f64,
            verified_total_mass_grams: Option<f64>,
            center_of_gravity_mm: [f64; 3],
            volume_mm3: f64,
            bom: Vec<BomItem>,
            components: Vec<ComponentRenderData>,
            child_offsets: Vec<(u32, u32)>,
            all_materials_verified: bool,
        }

        for (ord, comp) in solved_comps.iter().enumerate() {
            let base_leaf_id = format!("{}#0", comp.leaf_path);
            let (
                local_solid_opt,
                local_mp_opt,
                local_mesh_opt,
                resolved_mat,
                sub_override,
                cache_key,
            ) = match comp.source {
                ComponentSource::EmbeddedPart(part) => {
                    let key_opt = embedded_part_cache_key(part);
                    let (solid_opt, mp_opt, mesh_opt, rebuild_out_opt) = if let Some(ref key) =
                        key_opt
                    {
                        if let Some((solid, mp, mesh, diags, _)) =
                            lookup_cached_part(key, deflection_bits)
                        {
                            for d in diags {
                                diagnostics.push(format!("{}: {}", comp.display_name, d));
                            }
                            (Some(solid), Some(mp), mesh, None)
                        } else {
                            record_cache_miss();
                            let (brep_fp, mesh_fp, _) = solid_cache_key_disk_fingerprints(key);
                            let disk_hit = if disk_cache_enabled {
                                crate::disk_cache::load_cached_brep_entry(&brep_dir, &brep_fp)
                            } else {
                                None
                            };
                            if let Some(hit) = disk_hit {
                                let companion_mesh = crate::disk_cache::load_cached_mesh_entry(
                                    &mesh_dir,
                                    &mesh_fp,
                                    linear_deflection,
                                )
                                .map(|m| m.mesh);
                                for d in &hit.diagnostics {
                                    diagnostics.push(format!("{}: {}", comp.display_name, d));
                                }
                                insert_cached_part(
                                    key.clone(),
                                    &hit.solid,
                                    hit.mass_props,
                                    companion_mesh
                                        .as_ref()
                                        .map(|m| (deflection_bits, m.clone())),
                                    hit.diagnostics,
                                    None,
                                );
                                (Some(hit.solid), Some(hit.mass_props), companion_mesh, None)
                            } else {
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
                                        raw_diags.clone(),
                                        None,
                                    );
                                    if disk_cache_enabled && !out.has_errors() {
                                        let _ = crate::disk_cache::store_cached_brep_entry(
                                            &brep_dir,
                                            &brep_fp,
                                            solid,
                                            out.mass_props,
                                            raw_diags.clone(),
                                        );
                                        if !out.mesh.positions.is_empty() {
                                            let _ = crate::disk_cache::store_cached_mesh_entry_with_diagnostics(
                                                &mesh_dir,
                                                &mesh_fp,
                                                linear_deflection,
                                                out.mass_props,
                                                &out.mesh,
                                                raw_diags,
                                            );
                                        }
                                    }
                                } else {
                                    let msg = format!(
                                                "{} (ID {}): eingebettetes Bauteil erzeugte keinen gueltigen Volumenkoerper",
                                                comp.display_name, comp.id
                                            );
                                    diagnostics.push(msg.clone());
                                    missing_components.push(msg);
                                }
                                let solid = out.solid.as_ref().and_then(|s| s.deep_copy().ok());
                                let mp = out.mass_props;
                                let mesh = out.mesh.clone();
                                (solid, Some(mp), Some(mesh), Some(out))
                            }
                        }
                    } else {
                        let out = part.rebuild(linear_deflection);
                        for d in &out.diagnostics {
                            diagnostics.push(format!("{}: {}", comp.display_name, d.message));
                        }
                        if out.solid.is_none() {
                            let msg = format!(
                                        "{} (ID {}): eingebettetes Bauteil erzeugte keinen gueltigen Volumenkoerper",
                                        comp.display_name, comp.id
                                    );
                            diagnostics.push(msg.clone());
                            missing_components.push(msg);
                        }
                        let solid = out.solid.as_ref().and_then(|s| s.deep_copy().ok());
                        let mp = out.mass_props;
                        let mesh = out.mesh.clone();
                        (solid, Some(mp), Some(mesh), Some(out))
                    };

                    let resolved = resolve_embedded_component_material(
                        &comp.display_name,
                        part,
                        comp.material,
                        comp.material_override_source_sha256.as_deref(),
                        rebuild_out_opt.as_ref(),
                        mp_opt.as_ref(),
                    );
                    if let Some(ref warn) = resolved.warning {
                        material_warnings.push(warn.clone());
                        diagnostics.push(warn.clone());
                        unverified_material_components
                            .push(format!("{} ({base_leaf_id})", comp.display_name));
                    }
                    if let Some(ref note) = resolved.extra_diagnostic {
                        diagnostics.push(note.clone());
                    }
                    (solid_opt, mp_opt, mesh_opt, resolved, None, key_opt)
                }
                ComponentSource::StepFile { path } => {
                    let key_opt = step_file_cache_key(path);
                    let cached_hit = key_opt
                        .as_ref()
                        .and_then(|key| lookup_cached_part(key, deflection_bits))
                        .and_then(|(solid, mp, mesh, _, step_mat_opt)| {
                            let step_info = step_mat_opt.or_else(|| {
                                key_opt.as_ref().and_then(|k| {
                                    resolve_or_cache_step_material_for_ldr_hit(
                                        path,
                                        k,
                                        mp.volume_mm3,
                                        mp.num_faces,
                                    )
                                })
                            })?;
                            Some((solid, mp, mesh, step_info))
                        });

                    if let Some((solid, mp, mesh, step_info)) = cached_hit {
                        let resolved = resolve_step_component_material(
                            &comp.display_name,
                            path,
                            comp.material,
                            comp.material_override_source_sha256.as_deref(),
                            &step_info,
                        );
                        if let Some(ref warn) = resolved.warning {
                            material_warnings.push(warn.clone());
                            diagnostics.push(warn.clone());
                            unverified_material_components
                                .push(format!("{} ({base_leaf_id})", comp.display_name));
                        }
                        if let Some(ref note) = resolved.extra_diagnostic {
                            diagnostics.push(note.clone());
                        }
                        (Some(solid), Some(mp), mesh, resolved, None, key_opt)
                    } else {
                        if key_opt.is_some() {
                            record_cache_miss();
                        }
                        let disk_step_hit = if disk_cache_enabled {
                            key_opt.as_ref().and_then(|key| {
                                let (brep_fp, mesh_fp, _) = solid_cache_key_disk_fingerprints(key);
                                let hit =
                                    crate::disk_cache::load_cached_brep_entry(&brep_dir, &brep_fp)?;
                                let step_info = resolve_or_cache_step_material_for_ldr_hit(
                                    path,
                                    key,
                                    hit.mass_props.volume_mm3,
                                    hit.mass_props.num_faces,
                                )?;
                                let companion_mesh = crate::disk_cache::load_cached_mesh_entry(
                                    &mesh_dir,
                                    &mesh_fp,
                                    linear_deflection,
                                )
                                .map(|m| m.mesh);
                                insert_cached_part(
                                    key.clone(),
                                    &hit.solid,
                                    hit.mass_props,
                                    companion_mesh
                                        .as_ref()
                                        .map(|m| (deflection_bits, m.clone())),
                                    Vec::new(),
                                    Some(step_info.clone()),
                                );
                                Some((hit.solid, hit.mass_props, companion_mesh, step_info))
                            })
                        } else {
                            None
                        };

                        if let Some((solid, mp, mesh, step_info)) = disk_step_hit {
                            let resolved = resolve_step_component_material(
                                &comp.display_name,
                                path,
                                comp.material,
                                comp.material_override_source_sha256.as_deref(),
                                &step_info,
                            );
                            if let Some(ref warn) = resolved.warning {
                                material_warnings.push(warn.clone());
                                diagnostics.push(warn.clone());
                                unverified_material_components
                                    .push(format!("{} ({base_leaf_id})", comp.display_name));
                            }
                            if let Some(ref note) = resolved.extra_diagnostic {
                                diagnostics.push(note.clone());
                            }
                            (Some(solid), Some(mp), mesh, resolved, None, key_opt)
                        } else {
                            match import_cad_snapshot_and_resolve_material(path) {
                                Ok((s, mp, actual_key, step_info)) => {
                                    insert_cached_part(
                                        actual_key.clone(),
                                        &s,
                                        mp,
                                        None,
                                        Vec::new(),
                                        Some(step_info.clone()),
                                    );
                                    if disk_cache_enabled {
                                        let (brep_fp, _, _) =
                                            solid_cache_key_disk_fingerprints(&actual_key);
                                        let _ = crate::disk_cache::store_cached_brep_entry(
                                            &brep_dir,
                                            &brep_fp,
                                            &s,
                                            mp,
                                            Vec::new(),
                                        );
                                    }
                                    let resolved = resolve_step_component_material(
                                        &comp.display_name,
                                        path,
                                        comp.material,
                                        comp.material_override_source_sha256.as_deref(),
                                        &step_info,
                                    );
                                    if let Some(ref warn) = resolved.warning {
                                        material_warnings.push(warn.clone());
                                        diagnostics.push(warn.clone());
                                        unverified_material_components.push(format!(
                                            "{} ({base_leaf_id})",
                                            comp.display_name
                                        ));
                                    }
                                    if let Some(ref note) = resolved.extra_diagnostic {
                                        diagnostics.push(note.clone());
                                    }
                                    (Some(s), Some(mp), None, resolved, None, Some(actual_key))
                                }
                                Err(e) => {
                                    let msg = format!(
                                        "{}: STEP-Import fehlgeschlagen ('{}': {e})",
                                        comp.display_name,
                                        path.display()
                                    );
                                    diagnostics.push(msg.clone());
                                    missing_components.push(msg);
                                    let warn = format!(
                                            "{}: kein verifizierter Werkstoff — externe CAD-Datei '{}' nicht lesbar ({e})",
                                            comp.display_name,
                                            path.display()
                                        );
                                    material_warnings.push(warn.clone());
                                    diagnostics.push(warn);
                                    unverified_material_components
                                        .push(format!("{} ({base_leaf_id})", comp.display_name));
                                    let fail_mat = ResolvedLeafMaterial {
                                        material_status:
                                            crate::document::MaterialAssignmentStatus::UnassignedUnknown,
                                        verified_material: None,
                                        material_name: UNVERIFIED_MATERIAL_DISPLAY_LABEL
                                            .to_string(),
                                        density_g_cm3: None,
                                        provenance_detail: format!(
                                            "External CAD file unreadable: {e}"
                                        ),
                                        source_sha256: None,
                                        sidecar_sha256: None,
                                        source_drift_detected: comp.material.is_some(),
                                        warning: None,
                                        extra_diagnostic: None,
                                    };
                                    (None, None, None, fail_mat, None, None)
                                }
                            }
                        }
                    }
                }
                ComponentSource::SubAssembly(sub) => {
                    let sub_out = if sub.exploded_factor.abs() > 1e-4 {
                        let mut sub_unexploded = (**sub).clone();
                        sub_unexploded.exploded_factor = 0.0;
                        sub_unexploded
                            .solve_and_build_with_disk_cache(linear_deflection, brep_cache_dir)
                    } else {
                        sub.solve_and_build_with_disk_cache(linear_deflection, brep_cache_dir)
                    };
                    let sub_any_drifted = sub_out.has_any_material_source_drift();
                    for d in sub_out.diagnostics {
                        diagnostics.push(format!("{} > {}", comp.display_name, d));
                    }
                    for mc in sub_out.missing_components {
                        missing_components.push(format!("{} > {}", comp.display_name, mc));
                    }
                    for mw in sub_out.material_warnings {
                        material_warnings.push(format!("{} > {}", comp.display_name, mw));
                    }
                    for uv in &sub_out.unverified_material_components {
                        unverified_material_components
                            .push(format!("{} > {}", comp.display_name, uv));
                    }
                    if sub_out.compound_solid.is_none()
                        && sub.components.iter().any(|c| !c.suppressed)
                    {
                        let msg = format!(
                            "{}: Unterbaugruppe erzeugte keinen gueltigen Volumenkoerper",
                            comp.display_name
                        );
                        if !missing_components
                            .iter()
                            .any(|m| m.starts_with(&comp.display_name))
                        {
                            missing_components.push(msg);
                        }
                    }
                    let sub_vol_mm3: f64 = sub_out
                        .bom
                        .iter()
                        .map(|b| b.volume_cm3 * (b.quantity as f64) * 1000.0)
                        .sum();
                    let (sub_merged_mesh, sub_child_offsets) = if !sub_out.components.is_empty() {
                        let (m, offs) = merge_component_meshes_with_offsets(&sub_out.components);
                        (Some(m), offs)
                    } else {
                        (None, Vec::new())
                    };

                    let sub_child_mats: Vec<Option<MaterialKind>> = sub_out
                        .component_parts
                        .iter()
                        .map(|p| p.verified_material)
                        .collect();
                    let uniform_mat = if sub_out.all_materials_verified
                        && !sub_child_mats.is_empty()
                        && sub_child_mats
                            .iter()
                            .all(|m| m.is_some() && *m == sub_child_mats[0])
                    {
                        sub_child_mats[0]
                    } else {
                        None
                    };
                    let sub_status = if !sub_out.all_materials_verified || sub_any_drifted {
                        crate::document::MaterialAssignmentStatus::UnassignedUnknown
                    } else if let Some(first_p) = sub_out.component_parts.first() {
                        if sub_out
                            .component_parts
                            .iter()
                            .all(|p| p.material_status == first_p.material_status)
                        {
                            first_p.material_status
                        } else {
                            crate::document::MaterialAssignmentStatus::NativeDocumentAuthoritative
                        }
                    } else {
                        crate::document::MaterialAssignmentStatus::NativeDocumentAuthoritative
                    };
                    let sub_prov_detail = if !sub_out.all_materials_verified {
                        format!(
                                "UnassignedUnknown: SubAssembly '{}' contains unverified child component(s): {}",
                                comp.display_name,
                                sub_out.unverified_material_components.join(", ")
                            )
                    } else if let Some(um) = uniform_mat {
                        format!(
                            "Verified uniform SubAssembly '{}' material ({}) across {} leaf(s)",
                            comp.display_name,
                            um.name(),
                            sub_out.component_parts.len()
                        )
                    } else {
                        format!(
                                "Rigid SubAssembly '{}' contains heterogeneous verified child materials across {} leaf(s); mark flexible=true for single-material per-leaf FEM",
                                comp.display_name,
                                sub_out.component_parts.len()
                            )
                    };
                    let sub_src_sha = if sub_out.component_parts.is_empty() {
                        None
                    } else {
                        let joined: Vec<&str> = sub_out
                            .component_parts
                            .iter()
                            .map(|p| p.material_provenance_sha256.as_str())
                            .collect();
                        Some(crate::drawing::sha256_hex(
                            format!("SUBASM_LEAVES|{}", joined.join("|")).as_bytes(),
                        ))
                    };
                    let sub_mat_name = if !sub_out.all_materials_verified {
                        UNVERIFIED_MATERIAL_DISPLAY_LABEL.to_string()
                    } else if let Some(um) = uniform_mat {
                        um.name().to_string()
                    } else {
                        "Siehe Stueckliste".to_string()
                    };
                    let resolved_sub = ResolvedLeafMaterial {
                        material_status: sub_status,
                        verified_material: uniform_mat,
                        material_name: sub_mat_name,
                        density_g_cm3: uniform_mat.map(|m| m.density_g_cm3()),
                        provenance_detail: sub_prov_detail,
                        source_sha256: sub_src_sha,
                        sidecar_sha256: None,
                        source_drift_detected: sub_any_drifted,
                        warning: None,
                        extra_diagnostic: None,
                    };
                    let sub_ov = SubBuildOverride {
                        total_mass_grams: sub_out.total_mass_grams,
                        verified_total_mass_grams: sub_out.verified_total_mass_grams,
                        center_of_gravity_mm: sub_out
                            .verified_center_of_gravity_mm
                            .unwrap_or(sub_out.center_of_gravity_mm),
                        volume_mm3: sub_vol_mm3,
                        bom: sub_out.bom,
                        components: sub_out.components,
                        child_offsets: sub_child_offsets,
                        all_materials_verified: sub_out.all_materials_verified,
                    };
                    (
                        sub_out.compound_solid,
                        None,
                        sub_merged_mesh,
                        resolved_sub,
                        Some(sub_ov),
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
            let collision_geom_sha256 = cache_key
                .as_ref()
                .map(|key| solid_cache_key_disk_fingerprints(key).2);
            let local_mesh_arc = match local_mesh_opt {
                Some(m) => Some(std::sync::Arc::new(m)),
                None => {
                    let m = local_solid.tessellate(linear_deflection, 0.25);
                    if let Some(ref key) = cache_key {
                        store_cached_mesh(key, deflection_bits, m.clone());
                        if disk_cache_enabled && !m.positions.is_empty() {
                            if let Some(lmp) = local_mp_opt {
                                let (_, mesh_fp, _) = solid_cache_key_disk_fingerprints(key);
                                let _ = crate::disk_cache::store_cached_mesh_entry(
                                    &mesh_dir,
                                    &mesh_fp,
                                    linear_deflection,
                                    lmp,
                                    &m,
                                );
                            }
                        }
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

            let exploded_offset = v3_sub(display_p, p);
            let display_m = mat4_from_pose_f64(display_p, r);
            let (
                mass_grams,
                verified_mass_grams,
                sub_all_materials_verified,
                volume_mm3,
                center_of_mass,
                sub_bom,
                leaf_instances,
            ) = if let Some(sub_ov) = sub_override {
                let world_cog = if sub_ov.total_mass_grams > 1e-6 {
                    v3_add(
                        p,
                        Quat::from_euler_xyz_deg(r).rot_vec(sub_ov.center_of_gravity_mm),
                    )
                } else {
                    mp.center_of_mass
                };
                let vol = if sub_ov.volume_mm3 > 0.0 {
                    sub_ov.volume_mm3
                } else {
                    mp.volume_mm3
                };
                let leaves = if !sub_ov.components.is_empty() {
                    compose_subassembly_leaves(
                        comp.id,
                        &sub_ov.components,
                        &sub_ov.child_offsets,
                        display_m,
                        exploded_offset,
                        false,
                    )
                } else if let Some(ref lm) = local_mesh_arc {
                    vec![make_single_leaf_instance(
                        comp.id,
                        vec![comp.id],
                        geometry_key,
                        std::sync::Arc::clone(lm),
                        display_m,
                        0,
                        0,
                        false,
                        exploded_offset,
                        false,
                        0,
                    )]
                } else {
                    Vec::new()
                };
                (
                    sub_ov.verified_total_mass_grams.unwrap_or(0.0),
                    sub_ov.verified_total_mass_grams,
                    sub_ov.all_materials_verified,
                    vol,
                    world_cog,
                    Some(sub_ov.bom),
                    leaves,
                )
            } else {
                let vmg = if resolved_mat.material_status.is_verified()
                    && !resolved_mat.source_drift_detected
                {
                    resolved_mat
                        .density_g_cm3
                        .map(|d| (mp.volume_mm3 / 1000.0) * d)
                        .filter(|m| m.is_finite())
                } else {
                    None
                };
                let mg = vmg.unwrap_or(0.0);
                let leaves = local_mesh_arc
                    .as_ref()
                    .map(|lm| {
                        vec![make_single_leaf_instance(
                            comp.id,
                            vec![comp.id],
                            geometry_key,
                            std::sync::Arc::clone(lm),
                            display_m,
                            0,
                            0,
                            false,
                            exploded_offset,
                            false,
                            0,
                        )]
                    })
                    .unwrap_or_default();
                (
                    mg,
                    vmg,
                    vmg.is_some(),
                    mp.volume_mm3,
                    mp.center_of_mass,
                    None,
                    leaves,
                )
            };

            let _ = display_is_identity;

            built.push(BuiltComp {
                id: comp.id,
                root_comp_id: comp.root_comp_id,
                group_tags: comp.group_tags.clone(),
                last_pattern_depth: None,
                leaf_id: base_leaf_id,
                name: comp.display_name.clone(),
                bom_name: comp.bom_name.clone(),
                part_number: comp.part_number.clone(),
                material_name: resolved_mat.material_name,
                density_g_cm3: resolved_mat.density_g_cm3,
                material_status: resolved_mat.material_status,
                verified_material: resolved_mat.verified_material,
                verified_mass_grams,
                material_provenance_detail: resolved_mat.provenance_detail,
                source_sha256: resolved_mat.source_sha256,
                sidecar_sha256: resolved_mat.sidecar_sha256,
                source_drift_detected: resolved_mat.source_drift_detected,
                sub_all_materials_verified,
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
                collision_geom_sha256,
                local_mesh: local_mesh_arc,
                leaf_instances,
                world_mesh_override: None,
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

        let mut staged_patterns: Vec<(usize, AssemblyPattern)> = flattened
            .propagated_patterns
            .into_iter()
            .map(|(pat, anchor_info, p_depth)| {
                let resolved_pat = match anchor_info {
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
                };
                (p_depth, resolved_pat)
            })
            .collect();
        staged_patterns.sort_by_key(|a| std::cmp::Reverse(a.0));
        for pat in &active_asm.patterns {
            staged_patterns.push((0, pat.clone()));
        }

        for (stage_depth, pat) in &staged_patterns {
            let src_id = pat.source_component_id();
            let src_indices: Vec<usize> = built
                .iter()
                .enumerate()
                .filter(|(_, b)| {
                    b.last_pattern_depth.is_none_or(|d| d > *stage_depth)
                        && (b.id == src_id
                            || b.group_tags.contains(&src_id)
                            || (*stage_depth == 0 && b.root_comp_id == src_id))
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
                                let delta_m = mat4_from_translation_f64(offset);
                                let inst_leaves = transform_leaves_by_mat4(
                                    &src.leaf_instances,
                                    id,
                                    delta_m,
                                    false,
                                );
                                let inst_world_override = src
                                    .world_mesh_override
                                    .as_ref()
                                    .map(|wm| transform_render_mesh_pose(wm, offset, [0.0; 3]));
                                let inst_leaf_id =
                                    format!("{}/linpat_{}#{}", src.leaf_id, pat.id(), inst_num - 1);
                                let inst_name = format!("{} [{} #{}]", src.name, name, inst_num);
                                if !src.sub_all_materials_verified
                                    || src.verified_mass_grams.is_none()
                                    || src.source_drift_detected
                                {
                                    unverified_material_components
                                        .push(format!("{inst_name} ({inst_leaf_id})"));
                                }
                                appended.push(BuiltComp {
                                    id,
                                    root_comp_id: src.root_comp_id,
                                    group_tags: src.group_tags.clone(),
                                    last_pattern_depth: Some(*stage_depth),
                                    leaf_id: inst_leaf_id,
                                    name: inst_name,
                                    bom_name: src.bom_name.clone(),
                                    part_number: src.part_number.clone(),
                                    material_name: src.material_name.clone(),
                                    density_g_cm3: src.density_g_cm3,
                                    material_status: src.material_status,
                                    verified_material: src.verified_material,
                                    verified_mass_grams: src.verified_mass_grams,
                                    material_provenance_detail: src
                                        .material_provenance_detail
                                        .clone(),
                                    source_sha256: src.source_sha256.clone(),
                                    sidecar_sha256: src.sidecar_sha256.clone(),
                                    source_drift_detected: src.source_drift_detected,
                                    sub_all_materials_verified: src.sub_all_materials_verified,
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
                                    collision_geom_sha256: None,
                                    local_mesh: src.local_mesh.clone(),
                                    leaf_instances: inst_leaves,
                                    world_mesh_override: inst_world_override,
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
                            let delta_m = mat4_from_pose_f64(delta_t, delta_euler);
                            let inst_leaves =
                                transform_leaves_by_mat4(&src.leaf_instances, id, delta_m, false);
                            let inst_world_override = src
                                .world_mesh_override
                                .as_ref()
                                .map(|wm| transform_render_mesh_pose(wm, delta_t, delta_euler));
                            let inst_leaf_id =
                                format!("{}/circpat_{}#{}", src.leaf_id, pat.id(), i);
                            let inst_name = format!("{} [{} #{}]", src.name, name, i + 1);
                            if !src.sub_all_materials_verified
                                || src.verified_mass_grams.is_none()
                                || src.source_drift_detected
                            {
                                unverified_material_components
                                    .push(format!("{inst_name} ({inst_leaf_id})"));
                            }
                            appended.push(BuiltComp {
                                id,
                                root_comp_id: src.root_comp_id,
                                group_tags: src.group_tags.clone(),
                                last_pattern_depth: Some(*stage_depth),
                                leaf_id: inst_leaf_id,
                                name: inst_name,
                                bom_name: src.bom_name.clone(),
                                part_number: src.part_number.clone(),
                                material_name: src.material_name.clone(),
                                density_g_cm3: src.density_g_cm3,
                                material_status: src.material_status,
                                verified_material: src.verified_material,
                                verified_mass_grams: src.verified_mass_grams,
                                material_provenance_detail: src.material_provenance_detail.clone(),
                                source_sha256: src.source_sha256.clone(),
                                sidecar_sha256: src.sidecar_sha256.clone(),
                                source_drift_detected: src.source_drift_detected,
                                sub_all_materials_verified: src.sub_all_materials_verified,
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
                                collision_geom_sha256: None,
                                local_mesh: src.local_mesh.clone(),
                                leaf_instances: inst_leaves,
                                world_mesh_override: inst_world_override,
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
                        let ref_m = mat4_from_reflection_f64(*plane_origin, n);
                        let inst_leaves =
                            transform_leaves_by_mat4(&src.leaf_instances, id, ref_m, true);
                        let inst_world_override = if let Some(ref wm) = src.world_mesh_override {
                            Some(reflect_render_mesh(wm, *plane_origin, n))
                        } else if let Some(ref lm) = src.local_mesh {
                            let src_world =
                                if is_zero_vec3(src.translation) && is_zero_vec3(src.rotation) {
                                    (**lm).clone()
                                } else {
                                    transform_render_mesh_pose(lm, src.translation, src.rotation)
                                };
                            Some(reflect_render_mesh(&src_world, *plane_origin, n))
                        } else {
                            None
                        };
                        let inst_leaf_id = format!("{}/mirror_{}#1", src.leaf_id, pat.id());
                        let inst_name = format!("{} [{}]", src.name, name);
                        if !src.sub_all_materials_verified
                            || src.verified_mass_grams.is_none()
                            || src.source_drift_detected
                        {
                            unverified_material_components
                                .push(format!("{inst_name} ({inst_leaf_id})"));
                        }
                        appended.push(BuiltComp {
                            id,
                            root_comp_id: src.root_comp_id,
                            group_tags: src.group_tags.clone(),
                            last_pattern_depth: Some(*stage_depth),
                            leaf_id: inst_leaf_id,
                            name: inst_name,
                            bom_name: src.bom_name.clone(),
                            part_number: src.part_number.clone(),
                            material_name: src.material_name.clone(),
                            density_g_cm3: src.density_g_cm3,
                            material_status: src.material_status,
                            verified_material: src.verified_material,
                            verified_mass_grams: src.verified_mass_grams,
                            material_provenance_detail: src.material_provenance_detail.clone(),
                            source_sha256: src.source_sha256.clone(),
                            sidecar_sha256: src.sidecar_sha256.clone(),
                            source_drift_detected: src.source_drift_detected,
                            sub_all_materials_verified: src.sub_all_materials_verified,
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
                            collision_geom_sha256: None,
                            local_mesh: None,
                            leaf_instances: inst_leaves,
                            world_mesh_override: inst_world_override,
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
                        || v3_dot(*axis_dir, *axis_dir) <= 1e-12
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
                                b.verified_mass_grams = if b.sub_bom.is_some() {
                                    b.verified_mass_grams
                                        .map(|m| m * (new_mp.volume_mm3 / old_vol))
                                } else if b.verified_mass_grams.is_some() {
                                    b.density_g_cm3
                                        .map(|d| (new_mp.volume_mm3 / 1000.0) * d)
                                        .filter(|m| m.is_finite())
                                } else {
                                    None
                                };
                                b.mass_grams = b.verified_mass_grams.unwrap_or(0.0);
                                b.center_of_mass = new_mp.center_of_mass;
                                b.bbox_min = new_mp.bbox_min;
                                b.bbox_max = new_mp.bbox_max;
                                b.solid = cut_solid;
                                if b.display_solid.is_some() {
                                    let exp_delta = v3_sub(b.translation, b.assembled_translation);
                                    b.display_solid = b.solid.transformed(exp_delta, [0.0; 3]).ok();
                                }
                                b.local_mesh = None;
                                b.world_mesh_override = None;
                                b.leaf_instances.clear();
                                b.geometry_key = (b.id as u64) ^ 0x517C_C1B7_2722_0A95;
                                b.collision_geom_sha256 = None;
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

        // 4. Exact 3D AABB Pre-Filter & Hierarchical BVH Broad-Phase + Branch-and-Bound Pruning
        struct PairCandidate {
            pair_idx: usize,
            i: usize,
            j: usize,
            aabb_dist: f64,
            pa: [f64; 3],
            pb: [f64; 3],
        }

        let n_built = built.len();
        let mut pair_candidates: Vec<PairCandidate> = if n_built <= 32 {
            let n_pairs = n_built.saturating_mul(n_built.saturating_sub(1)) / 2;
            let mut v = Vec::with_capacity(n_pairs);
            let mut pair_idx = 0usize;
            for i in 0..n_built {
                for j in (i + 1)..n_built {
                    let (aabb_dist, pa, pb) = aabb_closest_points(
                        built[i].bbox_min,
                        built[i].bbox_max,
                        built[j].bbox_min,
                        built[j].bbox_max,
                    );
                    v.push(PairCandidate {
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
            v
        } else {
            // Hierarchical 3D AABB BVH broad-phase avoids O(N^2) pair explosion on large assemblies.
            let aabbs: Vec<([f64; 3], [f64; 3])> =
                built.iter().map(|b| (b.bbox_min, b.bbox_max)).collect();
            let bvh_pairs = query_assembly_broadphase_pairs(&aabbs, EXACT_CLEARANCE_RADIUS_MM);
            bvh_pairs
                .into_iter()
                .enumerate()
                .map(|(pair_idx, (i, j, _))| {
                    let (aabb_dist, pa, pb) = aabb_closest_points(
                        built[i].bbox_min,
                        built[i].bbox_max,
                        built[j].bbox_min,
                        built[j].bbox_max,
                    );
                    PairCandidate {
                        pair_idx,
                        i,
                        j,
                        aabb_dist,
                        pa,
                        pb,
                    }
                })
                .collect()
        };
        let n_pairs = pair_candidates.len();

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

        let exact_pair_collision = |a: &BuiltComp, b: &BuiltComp| -> CollisionReport {
            let pair_key = a
                .collision_geom_sha256
                .as_deref()
                .zip(b.collision_geom_sha256.as_deref())
                .and_then(|(sa, sb)| {
                    crate::disk_cache::compute_collision_pair_cache_key(
                        sa,
                        a.assembled_translation,
                        a.rotation,
                        sb,
                        b.assembled_translation,
                        b.rotation,
                    )
                });
            if let Some(ref key) = pair_key {
                if let Some(hit) = lookup_cached_collision_in_mem(key) {
                    return hit;
                }
                if disk_cache_enabled {
                    if let Some(hit) =
                        crate::disk_cache::load_cached_collision_report(&brep_dir, key)
                    {
                        store_cached_collision_in_mem(key.clone(), hit);
                        return hit;
                    }
                }
            }
            let rep = a.solid.check_collision(&b.solid);
            if let Some(key) = pair_key {
                store_cached_collision_in_mem(key.clone(), rep);
                if disk_cache_enabled {
                    let _ = crate::disk_cache::store_cached_collision_report(&brep_dir, &key, &rep);
                }
            }
            rep
        };

        for cand in pair_candidates {
            let rep = if cand.aabb_dist <= INTERFERENCE_AABB_EPS_MM {
                // Overlapping or touching AABBs: full exact OCCT narrowphase check.
                exact_pair_collision(&built[cand.i], &built[cand.j])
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
                let mut exact = exact_pair_collision(&built[cand.i], &built[cand.j]);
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

        // Ensure mathematically unique deterministic leaf IDs even if corrupted input had dupes.
        {
            let mut seen_leaf_ids: HashMap<String, usize> = HashMap::with_capacity(built.len());
            for b in &mut built {
                let cnt = seen_leaf_ids.entry(b.leaf_id.clone()).or_insert(0);
                if *cnt > 0 {
                    b.leaf_id = format!("{}~{}", b.leaf_id, *cnt);
                }
                *cnt += 1;
            }
        }

        // 5. Build combined assembled STEP compound (non-exploded), exploded compound (when exploded),
        // assembly CoG, clearance & render meshes
        let mut compound_solid: Option<BrepSolid> = None;
        let mut exploded_compound_solid: Option<BrepSolid> = None;
        let any_exploded = exp_f > 1e-4;
        let mut render_components = Vec::with_capacity(built.len());
        let mut verified_mass_accum = 0.0_f64;
        let mut cog_accum = [0.0_f64; 3];
        let mut all_built_verified = true;
        for b in &built {
            if b.sub_all_materials_verified
                && !b.source_drift_detected
                && b.verified_mass_grams.is_some()
            {
                if let Some(vm) = b.verified_mass_grams {
                    verified_mass_accum += vm;
                    cog_accum[0] += b.center_of_mass[0] * vm;
                    cog_accum[1] += b.center_of_mass[1] * vm;
                    cog_accum[2] += b.center_of_mass[2] * vm;
                }
            } else {
                all_built_verified = false;
            }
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
            let mesh = if let Some(ref wm) = b.world_mesh_override {
                wm.clone()
            } else if let Some(ref lm) = b.local_mesh {
                if is_zero_vec3(b.translation) && is_zero_vec3(b.rotation) {
                    (**lm).clone()
                } else {
                    transform_render_mesh_pose(lm, b.translation, b.rotation)
                }
            } else {
                let target_solid = b.display_solid.as_ref().unwrap_or(&b.solid);
                target_solid.tessellate(linear_deflection, 0.25)
            };
            let leaf_instances = if !b.leaf_instances.is_empty() {
                b.leaf_instances.clone()
            } else if !mesh.positions.is_empty() && !mesh.indices.is_empty() {
                vec![make_single_leaf_instance(
                    b.id,
                    vec![b.id],
                    b.geometry_key,
                    std::sync::Arc::new(mesh.clone()),
                    mat4_identity_f64(),
                    0,
                    0,
                    false,
                    v3_sub(b.translation, b.assembled_translation),
                    false,
                    0,
                )]
            } else {
                Vec::new()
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
                leaf_id: b.leaf_id.clone(),
                material_status: b.material_status,
                verified_material: b.verified_material,
                verified_mass_grams: b.verified_mass_grams,
                source_drift_detected: b.source_drift_detected,
                geometry_key: b.geometry_key,
                local_mesh: b.local_mesh.clone(),
                leaf_instances,
                mesh,
            });
        }
        let all_materials_verified =
            all_built_verified && unverified_material_components.is_empty();
        let verified_total_mass_grams = if all_materials_verified {
            Some(verified_mass_accum)
        } else {
            None
        };
        let total_mass_grams = verified_total_mass_grams.unwrap_or(0.0);
        let verified_center_of_gravity_mm = if all_materials_verified {
            if verified_mass_accum > 1e-6 {
                Some([
                    cog_accum[0] / verified_mass_accum,
                    cog_accum[1] / verified_mass_accum,
                    cog_accum[2] / verified_mass_accum,
                ])
            } else {
                Some([0.0; 3])
            }
        } else {
            None
        };
        let center_of_gravity_mm = verified_center_of_gravity_mm.unwrap_or([0.0; 3]);
        let min_clearance_mm = collisions
            .iter()
            .filter(|c| !c.report.interferes)
            .map(|c| c.report.min_distance_mm)
            .reduce(f64::min);

        // 6. Recursive Bill of Materials (BOM): expands SubAssembly children with authoritative
        //    material status and verified masses (never fabricating Steel or verified 0.0 g).
        type BomGroupKey = (
            String,
            String,
            String,
            crate::document::MaterialAssignmentStatus,
            bool,
            bool,
        );
        let mut bom_order: Vec<BomGroupKey> = Vec::new();
        let mut bom_map: HashMap<BomGroupKey, (usize, Option<f64>, f64)> = HashMap::new();
        for b in &built {
            if let Some(ref sub_items) = b.sub_bom {
                for item in sub_items {
                    let item_verified = item.is_mass_verified();
                    let key: BomGroupKey = (
                        item.part_number.clone(),
                        item.name.clone(),
                        item.material.clone(),
                        item.material_status,
                        item_verified,
                        item.source_drift_detected,
                    );
                    if !bom_map.contains_key(&key) {
                        bom_order.push(key.clone());
                    }
                    let entry = bom_map.entry(key).or_insert((
                        0,
                        if item_verified { Some(0.0) } else { None },
                        0.0,
                    ));
                    entry.0 += item.quantity;
                    entry.1 = match (entry.1, item.verified_mass_grams) {
                        (Some(acc), Some(add)) if item_verified => Some(acc + add),
                        _ => None,
                    };
                    entry.2 += item.volume_cm3 * (item.quantity as f64);
                }
            } else {
                let leaf_verified = b.verified_mass_grams.is_some()
                    && b.material_status.is_verified()
                    && !b.source_drift_detected;
                let key: BomGroupKey = (
                    b.part_number.clone(),
                    b.bom_name.clone(),
                    b.material_name.clone(),
                    b.material_status,
                    leaf_verified,
                    b.source_drift_detected,
                );
                if !bom_map.contains_key(&key) {
                    bom_order.push(key.clone());
                }
                let entry = bom_map.entry(key).or_insert((
                    0,
                    if leaf_verified { Some(0.0) } else { None },
                    0.0,
                ));
                entry.0 += 1;
                entry.1 = match (entry.1, b.verified_mass_grams) {
                    (Some(acc), Some(add)) if leaf_verified => Some(acc + add),
                    _ => None,
                };
                entry.2 += b.volume_mm3 / 1000.0;
            }
        }
        let bom: Vec<BomItem> = bom_order
            .into_iter()
            .enumerate()
            .map(|(i, key)| {
                let (qty, sum_verified_mass, sum_vol) = bom_map[&key];
                let qf = (qty.max(1)) as f64;
                let mass_verified = key.4 && sum_verified_mass.is_some();
                let sum_mass = sum_verified_mass.unwrap_or(0.0);
                BomItem {
                    item_no: i + 1,
                    part_number: key.0,
                    name: key.1,
                    material: key.2,
                    quantity: qty,
                    unit_mass_grams: sum_mass / qf,
                    total_mass_grams: sum_mass,
                    volume_cm3: sum_vol / qf,
                    material_status: key.3,
                    mass_verified,
                    verified_mass_grams: if mass_verified {
                        sum_verified_mass
                    } else {
                        None
                    },
                    source_drift_detected: key.5,
                }
            })
            .collect();

        let component_parts: Vec<BuiltAssemblyPart> = built
            .into_iter()
            .map(|b| {
                let material_provenance_sha256 = compute_leaf_material_provenance_sha256(
                    &b.leaf_id,
                    b.material_status,
                    b.verified_material,
                    b.source_sha256.as_deref(),
                    b.sidecar_sha256.as_deref(),
                    b.source_drift_detected,
                );
                BuiltAssemblyPart {
                    name: b.name,
                    part_number: b.part_number,
                    color: b.color,
                    solid: b.solid,
                    leaf_id: b.leaf_id,
                    material_status: b.material_status,
                    verified_material: b.verified_material,
                    verified_mass_grams: b.verified_mass_grams,
                    material_provenance_detail: b.material_provenance_detail,
                    material_provenance_sha256,
                    source_sha256: b.source_sha256,
                    sidecar_sha256: b.sidecar_sha256,
                    source_drift_detected: b.source_drift_detected,
                }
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
            missing_components,
            material_warnings,
            all_materials_verified,
            unverified_material_components,
            verified_total_mass_grams,
            verified_center_of_gravity_mm,
            elapsed_ms: t0.elapsed().as_secs_f64() * 1000.0,
        }
    }

    /// Lightweight Large-Design-Review (LDR) assembly loader backed by the persistent SHA-256
    /// disk mesh cache (`crate::disk_cache`).
    ///
    /// - On **cache hit**, bypasses OCCT B-Rep rebuild, STEP parsing, and tessellation completely,
    ///   loading compressed `RenderMesh` + `MassProperties` directly from disk and expanding
    ///   linear/circular patterns via shared `Arc<RenderMesh>` GPU instances.
    /// - On **cache miss**, builds the component once and atomically persists it for future runs.
    pub fn solve_and_build_lightweight(
        &self,
        linear_deflection: f64,
        cache_dir: Option<&Path>,
    ) -> AssemblyBuildOutput {
        let dir = cache_dir
            .map(PathBuf::from)
            .unwrap_or_else(crate::disk_cache::default_disk_cache_dir);
        self.solve_and_build_lightweight_inner(linear_deflection, &dir)
            .output
    }

    fn solve_and_build_lightweight_inner(
        &self,
        linear_deflection: f64,
        dir: &Path,
    ) -> LwSolveInnerResult {
        if !self.assembly_features.is_empty() {
            let out = self.solve_and_build(linear_deflection);
            let mut bmin = [f64::INFINITY; 3];
            let mut bmax = [f64::NEG_INFINITY; 3];
            for c in &out.components {
                for p in &c.mesh.positions {
                    for k in 0..3 {
                        bmin[k] = bmin[k].min(p[k] as f64);
                        bmax[k] = bmax[k].max(p[k] as f64);
                    }
                }
            }
            if !bmin[0].is_finite() {
                bmin = [0.0; 3];
                bmax = [0.0; 3];
            }
            return LwSolveInnerResult {
                output: out,
                disk_hits: 0,
                disk_misses: 0,
                bbox_min: bmin,
                bbox_max: bmax,
            };
        }
        let t0 = Instant::now();
        let mut diagnostics = Vec::new();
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
        let flattened = flatten_assembly_for_solve(active_asm);
        let solved_comps = &flattened.components;
        let SolvedKinematics {
            pos,
            rot,
            solve_status,
            total_remaining_dof,
            dof_status,
            mate_diagnostics,
            mate_residual_mm,
            mate_angular_residual_deg,
            ..
        } = self.solve_flattened_kinematics(&flattened, &mut diagnostics);

        #[derive(Clone)]
        struct LwBuiltComp {
            id: ComponentId,
            root_comp_id: ComponentId,
            group_tags: Vec<ComponentId>,
            last_pattern_depth: Option<usize>,
            leaf_id: String,
            name: String,
            bom_name: String,
            part_number: String,
            material_name: String,
            material_status: crate::document::MaterialAssignmentStatus,
            verified_material: Option<MaterialKind>,
            verified_mass_grams: Option<f64>,
            source_drift_detected: bool,
            sub_all_materials_verified: bool,
            color: [f32; 3],
            display_translation: [f64; 3],
            assembled_translation: [f64; 3],
            rotation_deg: [f64; 3],
            mass_grams: f64,
            volume_mm3: f64,
            center_of_mass: [f64; 3],
            bbox_min: [f64; 3],
            bbox_max: [f64; 3],
            sub_bom: Option<Vec<BomItem>>,
            geometry_key: u64,
            local_mesh: Option<std::sync::Arc<RenderMesh>>,
            leaf_instances: Vec<AssemblyLeafRenderData>,
            world_mesh: RenderMesh,
        }

        let mut disk_hits = 0usize;
        let mut disk_misses = 0usize;
        let mut built: Vec<LwBuiltComp> = Vec::new();
        let mut missing_components: Vec<String> = Vec::new();
        let mut material_warnings: Vec<String> = Vec::new();
        let mut unverified_material_components: Vec<String> = Vec::new();
        let active_count = solved_comps.len();
        let exp_f = active_asm.exploded_factor.clamp(0.0, 2.5);

        for (ord, comp) in solved_comps.iter().enumerate() {
            let base_leaf_id = format!("{}#0", comp.leaf_path);
            let solved_t = *pos.get(&comp.id).unwrap_or(&comp.translation_mm);
            let solved_r = *rot.get(&comp.id).unwrap_or(&comp.rotation_deg);
            let is_exploded = exp_f > 1e-4 && !comp.fixed;
            let display_t = if is_exploded {
                let sign = if solved_t[1] >= 0.0 { 1.0 } else { -1.0 };
                let rank = if active_count > 1 {
                    (ord as f64) * 28.0
                } else {
                    0.0
                };
                [
                    solved_t[0],
                    solved_t[1] + sign * exp_f * (22.0 + rank),
                    solved_t[2],
                ]
            } else {
                solved_t
            };

            match comp.source {
                ComponentSource::EmbeddedPart(part) => {
                    let sha = embedded_part_geometry_sha256(part);
                    let fp_str = format!("emb_sha256:{sha}");
                    let geom_key = u64_from_sha256_hex(&sha);

                    let (local_mesh, mp, rebuild_out_opt) = if let Some(hit) =
                        crate::disk_cache::load_cached_mesh_entry(dir, &fp_str, linear_deflection)
                    {
                        disk_hits += 1;
                        for msg in &hit.diagnostics {
                            diagnostics.push(format!("{}: {}", comp.display_name, msg));
                        }
                        (std::sync::Arc::new(hit.mesh), hit.mass_props, None)
                    } else {
                        disk_misses += 1;
                        let part_out = part.rebuild(linear_deflection);
                        let part_diags: Vec<String> = part_out
                            .diagnostics
                            .iter()
                            .map(|d| d.message.clone())
                            .collect();
                        for msg in &part_diags {
                            diagnostics.push(format!("{}: {}", comp.display_name, msg));
                        }
                        let cacheable = !part_out.has_errors()
                            && part_out.solid.is_some()
                            && !part_out.mesh.positions.is_empty();
                        if part_out.solid.is_none() || part_out.mesh.positions.is_empty() {
                            let msg = format!(
                                "{} (ID {}): eingebettetes Bauteil erzeugte kein gueltiges Netz",
                                comp.display_name, comp.id
                            );
                            diagnostics.push(msg.clone());
                            missing_components.push(msg);
                            continue;
                        }
                        if cacheable {
                            let _ = crate::disk_cache::store_cached_mesh_entry_with_diagnostics(
                                dir,
                                &fp_str,
                                linear_deflection,
                                part_out.mass_props,
                                &part_out.mesh,
                                part_diags,
                            );
                        }
                        let mesh_arc = std::sync::Arc::new(part_out.mesh.clone());
                        let mp_val = part_out.mass_props;
                        (mesh_arc, mp_val, Some(part_out))
                    };

                    let resolved = resolve_embedded_component_material(
                        &comp.display_name,
                        part,
                        comp.material,
                        comp.material_override_source_sha256.as_deref(),
                        rebuild_out_opt.as_ref(),
                        Some(&mp),
                    );
                    if let Some(ref warn) = resolved.warning {
                        material_warnings.push(warn.clone());
                        diagnostics.push(warn.clone());
                        unverified_material_components
                            .push(format!("{} ({base_leaf_id})", comp.display_name));
                    }
                    if let Some(ref note) = resolved.extra_diagnostic {
                        diagnostics.push(note.clone());
                    }

                    let verified_mass_grams = if resolved.material_status.is_verified()
                        && !resolved.source_drift_detected
                    {
                        resolved
                            .density_g_cm3
                            .map(|d| (mp.volume_mm3 / 1000.0) * d)
                            .filter(|m| m.is_finite())
                    } else {
                        None
                    };
                    let mass_g = verified_mass_grams.unwrap_or(0.0);
                    let world_mesh = transform_render_mesh_pose(&local_mesh, display_t, solved_r);
                    let world_cog = v3_add(
                        solved_t,
                        Quat::from_euler_xyz_deg(solved_r).rot_vec(mp.center_of_mass),
                    );
                    let (w_min, w_max) =
                        transform_aabb(mp.bbox_min, mp.bbox_max, solved_t, solved_r);
                    let display_m = mat4_from_pose_f64(display_t, solved_r);
                    let exploded_offset = v3_sub(display_t, solved_t);
                    let leaf_instances = vec![make_single_leaf_instance(
                        comp.id,
                        vec![comp.id],
                        geom_key,
                        std::sync::Arc::clone(&local_mesh),
                        display_m,
                        0,
                        0,
                        false,
                        exploded_offset,
                        true,
                        0,
                    )];

                    built.push(LwBuiltComp {
                        id: comp.id,
                        root_comp_id: comp.root_comp_id,
                        group_tags: comp.group_tags.clone(),
                        last_pattern_depth: None,
                        leaf_id: base_leaf_id,
                        name: comp.display_name.clone(),
                        bom_name: comp.bom_name.clone(),
                        part_number: comp.part_number.clone(),
                        material_name: resolved.material_name,
                        material_status: resolved.material_status,
                        verified_material: resolved.verified_material,
                        verified_mass_grams,
                        source_drift_detected: resolved.source_drift_detected,
                        sub_all_materials_verified: verified_mass_grams.is_some(),
                        color: comp.color,
                        display_translation: display_t,
                        assembled_translation: solved_t,
                        rotation_deg: solved_r,
                        mass_grams: mass_g,
                        volume_mm3: mp.volume_mm3,
                        center_of_mass: world_cog,
                        bbox_min: w_min,
                        bbox_max: w_max,
                        sub_bom: None,
                        geometry_key: geom_key,
                        local_mesh: Some(local_mesh),
                        leaf_instances,
                        world_mesh,
                    });
                }
                ComponentSource::StepFile { path } => {
                    let probed_key_opt = step_file_cache_key(path);
                    let disk_hit_opt = probed_key_opt.as_ref().and_then(|probed_key| {
                        let key_hash = crate::drawing::sha256_hex(
                            format!("LDR_STEP_V2|{probed_key:?}").as_bytes(),
                        );
                        let fp_str = format!("step_content_v2:{key_hash}");
                        let hit = crate::disk_cache::load_cached_mesh_entry(
                            dir,
                            &fp_str,
                            linear_deflection,
                        )?;
                        let step_info = resolve_or_cache_step_material_for_ldr_hit(
                            path,
                            probed_key,
                            hit.mass_props.volume_mm3,
                            hit.mass_props.num_faces,
                        )?;
                        let geom_key = hash_solid_cache_key(probed_key);
                        Some((
                            std::sync::Arc::new(hit.mesh),
                            hit.mass_props,
                            step_info,
                            geom_key,
                        ))
                    });

                    let (local_mesh, mp, step_info, geom_key) = if let Some((
                        mesh_arc,
                        mp,
                        step_info,
                        geom_key,
                    )) = disk_hit_opt
                    {
                        disk_hits += 1;
                        (mesh_arc, mp, step_info, geom_key)
                    } else {
                        disk_misses += 1;
                        match import_cad_snapshot_and_resolve_material(path) {
                            Ok((s, mp, actual_key, step_info)) => {
                                let m = s.tessellate(linear_deflection, 0.25);
                                if m.positions.is_empty() {
                                    let msg = format!(
                                        "{}: STEP-Datei '{}' erzeugte kein gueltiges Netz",
                                        comp.display_name,
                                        path.display()
                                    );
                                    diagnostics.push(msg.clone());
                                    missing_components.push(msg);
                                    let warn = format!(
                                            "{}: kein verifizierter Werkstoff — STEP-Datei '{}' erzeugte kein gueltiges Netz",
                                            comp.display_name,
                                            path.display()
                                        );
                                    material_warnings.push(warn.clone());
                                    diagnostics.push(warn);
                                    unverified_material_components
                                        .push(format!("{} ({base_leaf_id})", comp.display_name));
                                    continue;
                                }
                                let key_hash = crate::drawing::sha256_hex(
                                    format!("LDR_STEP_V2|{actual_key:?}").as_bytes(),
                                );
                                let fp_str = format!("step_content_v2:{key_hash}");
                                let _ = crate::disk_cache::store_cached_mesh_entry(
                                    dir,
                                    &fp_str,
                                    linear_deflection,
                                    mp,
                                    &m,
                                );
                                store_cached_step_material(
                                    &actual_key,
                                    mp.volume_mm3,
                                    mp.num_faces,
                                    step_info.clone(),
                                );
                                let geom_key = hash_solid_cache_key(&actual_key);
                                (std::sync::Arc::new(m), mp, step_info, geom_key)
                            }
                            Err(e) => {
                                let msg = format!(
                                    "{}: STEP-Fehler ('{}': {e})",
                                    comp.display_name,
                                    path.display()
                                );
                                diagnostics.push(msg.clone());
                                missing_components.push(msg);
                                let warn = format!(
                                        "{}: kein verifizierter Werkstoff — externe CAD-Datei '{}' nicht lesbar ({e})",
                                        comp.display_name,
                                        path.display()
                                    );
                                material_warnings.push(warn.clone());
                                diagnostics.push(warn);
                                unverified_material_components
                                    .push(format!("{} ({base_leaf_id})", comp.display_name));
                                continue;
                            }
                        }
                    };

                    let resolved = resolve_step_component_material(
                        &comp.display_name,
                        path,
                        comp.material,
                        comp.material_override_source_sha256.as_deref(),
                        &step_info,
                    );
                    if let Some(ref warn) = resolved.warning {
                        material_warnings.push(warn.clone());
                        diagnostics.push(warn.clone());
                        unverified_material_components
                            .push(format!("{} ({base_leaf_id})", comp.display_name));
                    }
                    if let Some(ref note) = resolved.extra_diagnostic {
                        diagnostics.push(note.clone());
                    }

                    let verified_mass_grams = if resolved.material_status.is_verified()
                        && !resolved.source_drift_detected
                    {
                        resolved
                            .density_g_cm3
                            .map(|d| (mp.volume_mm3 / 1000.0) * d)
                            .filter(|m| m.is_finite())
                    } else {
                        None
                    };
                    let mass_g = verified_mass_grams.unwrap_or(0.0);
                    let world_mesh = transform_render_mesh_pose(&local_mesh, display_t, solved_r);
                    let world_cog = v3_add(
                        solved_t,
                        Quat::from_euler_xyz_deg(solved_r).rot_vec(mp.center_of_mass),
                    );
                    let (w_min, w_max) =
                        transform_aabb(mp.bbox_min, mp.bbox_max, solved_t, solved_r);
                    let display_m = mat4_from_pose_f64(display_t, solved_r);
                    let exploded_offset = v3_sub(display_t, solved_t);
                    let leaf_instances = vec![make_single_leaf_instance(
                        comp.id,
                        vec![comp.id],
                        geom_key,
                        std::sync::Arc::clone(&local_mesh),
                        display_m,
                        0,
                        0,
                        false,
                        exploded_offset,
                        true,
                        0,
                    )];

                    built.push(LwBuiltComp {
                        id: comp.id,
                        root_comp_id: comp.root_comp_id,
                        group_tags: comp.group_tags.clone(),
                        last_pattern_depth: None,
                        leaf_id: base_leaf_id,
                        name: comp.display_name.clone(),
                        bom_name: comp.bom_name.clone(),
                        part_number: comp.part_number.clone(),
                        material_name: resolved.material_name,
                        material_status: resolved.material_status,
                        verified_material: resolved.verified_material,
                        verified_mass_grams,
                        source_drift_detected: resolved.source_drift_detected,
                        sub_all_materials_verified: verified_mass_grams.is_some(),
                        color: comp.color,
                        display_translation: display_t,
                        assembled_translation: solved_t,
                        rotation_deg: solved_r,
                        mass_grams: mass_g,
                        volume_mm3: mp.volume_mm3,
                        center_of_mass: world_cog,
                        bbox_min: w_min,
                        bbox_max: w_max,
                        sub_bom: None,
                        geometry_key: geom_key,
                        local_mesh: Some(local_mesh),
                        leaf_instances,
                        world_mesh,
                    });
                }
                ComponentSource::SubAssembly(sub) => {
                    let sub_res = if sub.exploded_factor.abs() > 1e-4 {
                        let mut sub_unexploded = (**sub).clone();
                        sub_unexploded.exploded_factor = 0.0;
                        sub_unexploded.solve_and_build_lightweight_inner(linear_deflection, dir)
                    } else {
                        sub.solve_and_build_lightweight_inner(linear_deflection, dir)
                    };
                    let sub_out = sub_res.output;
                    let sub_any_drifted = sub_out.has_any_material_source_drift();
                    disk_hits += sub_res.disk_hits;
                    disk_misses += sub_res.disk_misses;
                    for d in sub_out.diagnostics {
                        if !d.starts_with("Lightweight LDR-Cache:") {
                            diagnostics.push(format!("{} > {}", comp.display_name, d));
                        }
                    }
                    for mc in sub_out.missing_components {
                        missing_components.push(format!("{} > {}", comp.display_name, mc));
                    }
                    for mw in sub_out.material_warnings {
                        material_warnings.push(format!("{} > {}", comp.display_name, mw));
                    }
                    for uv in &sub_out.unverified_material_components {
                        unverified_material_components
                            .push(format!("{} > {}", comp.display_name, uv));
                    }
                    if sub_out.components.is_empty() {
                        continue;
                    }

                    let (merged_local, child_offsets) =
                        merge_component_meshes_with_offsets(&sub_out.components);
                    let local_mesh_arc = std::sync::Arc::new(merged_local);
                    let mut sub_sig = String::from("SUBASM");
                    for sc in &sub_out.components {
                        sub_sig.push_str(&format!(
                            "|{}:{:.6},{:.6},{:.6}:{:.6},{:.6},{:.6}",
                            sc.geometry_key,
                            sc.translation_mm[0],
                            sc.translation_mm[1],
                            sc.translation_mm[2],
                            sc.rotation_deg[0],
                            sc.rotation_deg[1],
                            sc.rotation_deg[2]
                        ));
                    }
                    let geom_key =
                        u64_from_sha256_hex(&crate::drawing::sha256_hex(sub_sig.as_bytes()));

                    let bom_vol_mm3: f64 = sub_out
                        .bom
                        .iter()
                        .map(|b| b.volume_cm3 * (b.quantity as f64) * 1000.0)
                        .sum();
                    let sub_vol_mm3 = if bom_vol_mm3 > 0.0 {
                        bom_vol_mm3
                    } else {
                        sub_out.components.iter().map(|c| c.volume_mm3).sum()
                    };
                    let world_cog = if sub_out.total_mass_grams > 1e-6 {
                        v3_add(
                            solved_t,
                            Quat::from_euler_xyz_deg(solved_r).rot_vec(
                                sub_out
                                    .verified_center_of_gravity_mm
                                    .unwrap_or(sub_out.center_of_gravity_mm),
                            ),
                        )
                    } else {
                        solved_t
                    };
                    let (w_min, w_max) =
                        transform_aabb(sub_res.bbox_min, sub_res.bbox_max, solved_t, solved_r);
                    let world_mesh =
                        transform_render_mesh_pose(&local_mesh_arc, display_t, solved_r);
                    let display_m = mat4_from_pose_f64(display_t, solved_r);
                    let exploded_offset = v3_sub(display_t, solved_t);
                    let leaf_instances = compose_subassembly_leaves(
                        comp.id,
                        &sub_out.components,
                        &child_offsets,
                        display_m,
                        exploded_offset,
                        true,
                    );

                    let child_mats: Vec<Option<MaterialKind>> = sub_out
                        .components
                        .iter()
                        .map(|c| c.verified_material)
                        .collect();
                    let uniform_mat = if sub_out.all_materials_verified
                        && !child_mats.is_empty()
                        && child_mats
                            .iter()
                            .all(|m| m.is_some() && *m == child_mats[0])
                    {
                        child_mats[0]
                    } else {
                        None
                    };
                    let sub_status = if !sub_out.all_materials_verified || sub_any_drifted {
                        crate::document::MaterialAssignmentStatus::UnassignedUnknown
                    } else if let Some(first_c) = sub_out.components.first() {
                        if sub_out
                            .components
                            .iter()
                            .all(|c| c.material_status == first_c.material_status)
                        {
                            first_c.material_status
                        } else {
                            crate::document::MaterialAssignmentStatus::NativeDocumentAuthoritative
                        }
                    } else {
                        crate::document::MaterialAssignmentStatus::NativeDocumentAuthoritative
                    };
                    let sub_mat_name = if !sub_out.all_materials_verified {
                        UNVERIFIED_MATERIAL_DISPLAY_LABEL.to_string()
                    } else if let Some(um) = uniform_mat {
                        um.name().to_string()
                    } else {
                        "Siehe Stueckliste".to_string()
                    };

                    built.push(LwBuiltComp {
                        id: comp.id,
                        root_comp_id: comp.root_comp_id,
                        group_tags: comp.group_tags.clone(),
                        last_pattern_depth: None,
                        leaf_id: base_leaf_id,
                        name: comp.display_name.clone(),
                        bom_name: comp.bom_name.clone(),
                        part_number: comp.part_number.clone(),
                        material_name: sub_mat_name,
                        material_status: sub_status,
                        verified_material: uniform_mat,
                        verified_mass_grams: sub_out.verified_total_mass_grams,
                        source_drift_detected: sub_any_drifted,
                        sub_all_materials_verified: sub_out.all_materials_verified,
                        color: comp.color,
                        display_translation: display_t,
                        assembled_translation: solved_t,
                        rotation_deg: solved_r,
                        mass_grams: sub_out.verified_total_mass_grams.unwrap_or(0.0),
                        volume_mm3: sub_vol_mm3,
                        center_of_mass: world_cog,
                        bbox_min: w_min,
                        bbox_max: w_max,
                        sub_bom: Some(sub_out.bom),
                        geometry_key: geom_key,
                        local_mesh: Some(local_mesh_arc),
                        leaf_instances,
                        world_mesh,
                    });
                }
            }
        }

        // Fast GPU-instanced pattern expansion (Linear, Circular, Mirror) including propagated patterns
        let mut next_pattern_comp_id: ComponentId = built
            .iter()
            .map(|b| b.id)
            .chain(active_asm.components.iter().map(|c| c.id))
            .max()
            .unwrap_or(0)
            .saturating_add(1);

        let mut staged_patterns: Vec<(usize, AssemblyPattern)> = flattened
            .propagated_patterns
            .into_iter()
            .map(|(pat, anchor_info, p_depth)| {
                let resolved_pat = match anchor_info {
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
                };
                (p_depth, resolved_pat)
            })
            .collect();
        staged_patterns.sort_by_key(|a| std::cmp::Reverse(a.0));
        for pat in &active_asm.patterns {
            staged_patterns.push((0, pat.clone()));
        }

        for (stage_depth, pat) in &staged_patterns {
            let src_id = pat.source_component_id();
            let src_indices: Vec<usize> = built
                .iter()
                .enumerate()
                .filter(|(_, b)| {
                    b.last_pattern_depth.is_none_or(|d| d > *stage_depth)
                        && (b.id == src_id
                            || b.group_tags.contains(&src_id)
                            || (*stage_depth == 0 && b.root_comp_id == src_id))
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
                    count_1,
                    step_1_mm,
                    dir_2,
                    count_2,
                    step_2_mm,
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
                    let mut appended: Vec<LwBuiltComp> = Vec::new();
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
                                let id = next_pattern_comp_id;
                                next_pattern_comp_id = next_pattern_comp_id.saturating_add(1);
                                let new_display_t = v3_add(src.display_translation, offset);
                                let new_assembled_t = v3_add(src.assembled_translation, offset);
                                let world_mesh = match &src.local_mesh {
                                    Some(lm) => transform_render_mesh_pose(
                                        lm,
                                        new_display_t,
                                        src.rotation_deg,
                                    ),
                                    None => transform_render_mesh_pose(
                                        &src.world_mesh,
                                        offset,
                                        [0.0; 3],
                                    ),
                                };
                                let delta_m = mat4_from_translation_f64(offset);
                                let inst_leaves = transform_leaves_by_mat4(
                                    &src.leaf_instances,
                                    id,
                                    delta_m,
                                    false,
                                );
                                let inst_leaf_id =
                                    format!("{}/linpat_{}#{}", src.leaf_id, pat.id(), inst_num - 1);
                                let inst_name = format!("{} [{} #{}]", src.name, name, inst_num);
                                if !src.sub_all_materials_verified
                                    || src.verified_mass_grams.is_none()
                                    || src.source_drift_detected
                                {
                                    unverified_material_components
                                        .push(format!("{inst_name} ({inst_leaf_id})"));
                                }
                                appended.push(LwBuiltComp {
                                    id,
                                    root_comp_id: src.root_comp_id,
                                    group_tags: src.group_tags.clone(),
                                    last_pattern_depth: Some(*stage_depth),
                                    leaf_id: inst_leaf_id,
                                    name: inst_name,
                                    bom_name: src.bom_name.clone(),
                                    part_number: src.part_number.clone(),
                                    material_name: src.material_name.clone(),
                                    material_status: src.material_status,
                                    verified_material: src.verified_material,
                                    verified_mass_grams: src.verified_mass_grams,
                                    source_drift_detected: src.source_drift_detected,
                                    sub_all_materials_verified: src.sub_all_materials_verified,
                                    color: src.color,
                                    display_translation: new_display_t,
                                    assembled_translation: new_assembled_t,
                                    rotation_deg: src.rotation_deg,
                                    mass_grams: src.mass_grams,
                                    volume_mm3: src.volume_mm3,
                                    center_of_mass: v3_add(src.center_of_mass, offset),
                                    bbox_min: v3_add(src.bbox_min, offset),
                                    bbox_max: v3_add(src.bbox_max, offset),
                                    sub_bom: src.sub_bom.clone(),
                                    geometry_key: src.geometry_key,
                                    local_mesh: src.local_mesh.clone(),
                                    leaf_instances: inst_leaves,
                                    world_mesh,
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
                    let mut appended: Vec<LwBuiltComp> = Vec::new();
                    for i in 1..cnt {
                        let theta = step_rad * (i as f64);
                        let q_rot =
                            Quat::from_rotvec([ax[0] * theta, ax[1] * theta, ax[2] * theta]);
                        let delta_t = v3_sub(*axis_origin, q_rot.rot_vec(*axis_origin));
                        let delta_euler = q_rot.to_euler_xyz_deg();
                        for &si in &src_indices {
                            let src = &built[si];
                            let id = next_pattern_comp_id;
                            next_pattern_comp_id = next_pattern_comp_id.saturating_add(1);
                            let inst_display_t =
                                v3_add(delta_t, q_rot.rot_vec(src.display_translation));
                            let inst_assembled_t =
                                v3_add(delta_t, q_rot.rot_vec(src.assembled_translation));
                            let inst_rot = q_rot
                                .mul(Quat::from_euler_xyz_deg(src.rotation_deg))
                                .normalized()
                                .to_euler_xyz_deg();
                            let inst_cog = v3_add(delta_t, q_rot.rot_vec(src.center_of_mass));
                            let (w_min, w_max) =
                                transform_aabb(src.bbox_min, src.bbox_max, delta_t, delta_euler);
                            let world_mesh = match &src.local_mesh {
                                Some(lm) => {
                                    transform_render_mesh_pose(lm, inst_display_t, inst_rot)
                                }
                                None => transform_render_mesh_pose(
                                    &src.world_mesh,
                                    delta_t,
                                    delta_euler,
                                ),
                            };
                            let delta_m = mat4_from_pose_f64(delta_t, delta_euler);
                            let inst_leaves =
                                transform_leaves_by_mat4(&src.leaf_instances, id, delta_m, false);
                            let inst_leaf_id =
                                format!("{}/circpat_{}#{}", src.leaf_id, pat.id(), i);
                            let inst_name = format!("{} [{} #{}]", src.name, name, i + 1);
                            if !src.sub_all_materials_verified
                                || src.verified_mass_grams.is_none()
                                || src.source_drift_detected
                            {
                                unverified_material_components
                                    .push(format!("{inst_name} ({inst_leaf_id})"));
                            }
                            appended.push(LwBuiltComp {
                                id,
                                root_comp_id: src.root_comp_id,
                                group_tags: src.group_tags.clone(),
                                last_pattern_depth: Some(*stage_depth),
                                leaf_id: inst_leaf_id,
                                name: inst_name,
                                bom_name: src.bom_name.clone(),
                                part_number: src.part_number.clone(),
                                material_name: src.material_name.clone(),
                                material_status: src.material_status,
                                verified_material: src.verified_material,
                                verified_mass_grams: src.verified_mass_grams,
                                source_drift_detected: src.source_drift_detected,
                                sub_all_materials_verified: src.sub_all_materials_verified,
                                color: src.color,
                                display_translation: inst_display_t,
                                assembled_translation: inst_assembled_t,
                                rotation_deg: inst_rot,
                                mass_grams: src.mass_grams,
                                volume_mm3: src.volume_mm3,
                                center_of_mass: inst_cog,
                                bbox_min: w_min,
                                bbox_max: w_max,
                                sub_bom: src.sub_bom.clone(),
                                geometry_key: src.geometry_key,
                                local_mesh: src.local_mesh.clone(),
                                leaf_instances: inst_leaves,
                                world_mesh,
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
                    let mut appended: Vec<LwBuiltComp> = Vec::new();
                    for &si in &src_indices {
                        let src = &built[si];
                        let id = next_pattern_comp_id;
                        next_pattern_comp_id = next_pattern_comp_id.saturating_add(1);
                        let mir_display_t =
                            reflect_point(src.display_translation, *plane_origin, n);
                        let mir_assembled_t =
                            reflect_point(src.assembled_translation, *plane_origin, n);
                        let mir_cog = reflect_point(src.center_of_mass, *plane_origin, n);
                        let mir_mesh = reflect_render_mesh(&src.world_mesh, *plane_origin, n);
                        let (w_min, w_max) =
                            reflect_aabb(src.bbox_min, src.bbox_max, *plane_origin, n);
                        let ref_m = mat4_from_reflection_f64(*plane_origin, n);
                        let inst_leaves =
                            transform_leaves_by_mat4(&src.leaf_instances, id, ref_m, true);
                        let inst_leaf_id = format!("{}/mirror_{}#1", src.leaf_id, pat.id());
                        let inst_name = format!("{} [{}]", src.name, name);
                        if !src.sub_all_materials_verified
                            || src.verified_mass_grams.is_none()
                            || src.source_drift_detected
                        {
                            unverified_material_components
                                .push(format!("{inst_name} ({inst_leaf_id})"));
                        }
                        appended.push(LwBuiltComp {
                            id,
                            root_comp_id: src.root_comp_id,
                            group_tags: src.group_tags.clone(),
                            last_pattern_depth: Some(*stage_depth),
                            leaf_id: inst_leaf_id,
                            name: inst_name,
                            bom_name: src.bom_name.clone(),
                            part_number: src.part_number.clone(),
                            material_name: src.material_name.clone(),
                            material_status: src.material_status,
                            verified_material: src.verified_material,
                            verified_mass_grams: src.verified_mass_grams,
                            source_drift_detected: src.source_drift_detected,
                            sub_all_materials_verified: src.sub_all_materials_verified,
                            color: src.color,
                            display_translation: mir_display_t,
                            assembled_translation: mir_assembled_t,
                            rotation_deg: src.rotation_deg,
                            mass_grams: src.mass_grams,
                            volume_mm3: src.volume_mm3,
                            center_of_mass: mir_cog,
                            bbox_min: w_min,
                            bbox_max: w_max,
                            sub_bom: src.sub_bom.clone(),
                            geometry_key: (id as u64) ^ 0x9E37_79B9_7F4A_7C15,
                            local_mesh: None,
                            leaf_instances: inst_leaves,
                            world_mesh: mir_mesh,
                        });
                    }
                    built.extend(appended);
                }
            }
        }

        {
            let mut seen_leaf_ids: HashMap<String, usize> = HashMap::with_capacity(built.len());
            for b in &mut built {
                let cnt = seen_leaf_ids.entry(b.leaf_id.clone()).or_insert(0);
                if *cnt > 0 {
                    b.leaf_id = format!("{}~{}", b.leaf_id, *cnt);
                }
                *cnt += 1;
            }
        }

        let mut verified_mass_accum = 0.0_f64;
        let mut weighted_cog = [0.0_f64; 3];
        let mut all_built_verified = true;
        let mut asm_bbox_min = [f64::INFINITY; 3];
        let mut asm_bbox_max = [f64::NEG_INFINITY; 3];
        type LwBomGroupKey = (
            String,
            String,
            String,
            crate::document::MaterialAssignmentStatus,
            bool,
            bool,
        );
        let mut bom_order: Vec<LwBomGroupKey> = Vec::new();
        let mut bom_map: HashMap<LwBomGroupKey, (usize, Option<f64>, f64)> = HashMap::new();
        let mut render_components: Vec<ComponentRenderData> = Vec::with_capacity(built.len());

        for b in built {
            if b.sub_all_materials_verified
                && !b.source_drift_detected
                && b.verified_mass_grams.is_some()
            {
                if let Some(vm) = b.verified_mass_grams {
                    verified_mass_accum += vm;
                    for k in 0..3 {
                        weighted_cog[k] += b.center_of_mass[k] * vm;
                    }
                }
            } else {
                all_built_verified = false;
            }
            for k in 0..3 {
                asm_bbox_min[k] = asm_bbox_min[k].min(b.bbox_min[k]);
                asm_bbox_max[k] = asm_bbox_max[k].max(b.bbox_max[k]);
            }

            if let Some(ref sub_items) = b.sub_bom {
                for item in sub_items {
                    let item_verified = item.is_mass_verified();
                    let key: LwBomGroupKey = (
                        item.part_number.clone(),
                        item.name.clone(),
                        item.material.clone(),
                        item.material_status,
                        item_verified,
                        item.source_drift_detected,
                    );
                    if !bom_map.contains_key(&key) {
                        bom_order.push(key.clone());
                    }
                    let entry = bom_map.entry(key).or_insert((
                        0,
                        if item_verified { Some(0.0) } else { None },
                        0.0,
                    ));
                    entry.0 += item.quantity;
                    entry.1 = match (entry.1, item.verified_mass_grams) {
                        (Some(acc), Some(add)) if item_verified => Some(acc + add),
                        _ => None,
                    };
                    entry.2 += item.volume_cm3 * (item.quantity as f64);
                }
            } else {
                let leaf_verified = b.verified_mass_grams.is_some()
                    && b.material_status.is_verified()
                    && !b.source_drift_detected;
                let key: LwBomGroupKey = (
                    b.part_number.clone(),
                    b.bom_name.clone(),
                    b.material_name.clone(),
                    b.material_status,
                    leaf_verified,
                    b.source_drift_detected,
                );
                if !bom_map.contains_key(&key) {
                    bom_order.push(key.clone());
                }
                let entry = bom_map.entry(key).or_insert((
                    0,
                    if leaf_verified { Some(0.0) } else { None },
                    0.0,
                ));
                entry.0 += 1;
                entry.1 = match (entry.1, b.verified_mass_grams) {
                    (Some(acc), Some(add)) if leaf_verified => Some(acc + add),
                    _ => None,
                };
                entry.2 += b.volume_mm3 / 1000.0;
            }

            render_components.push(ComponentRenderData {
                id: b.id,
                name: b.name,
                part_number: b.part_number,
                mesh: b.world_mesh,
                local_mesh: b.local_mesh,
                leaf_instances: b.leaf_instances,
                geometry_key: b.geometry_key,
                color: b.color,
                translation_mm: b.display_translation,
                rotation_deg: b.rotation_deg,
                mass_grams: b.mass_grams,
                volume_mm3: b.volume_mm3,
                interferes: false,
                leaf_id: b.leaf_id,
                material_status: b.material_status,
                verified_material: b.verified_material,
                verified_mass_grams: b.verified_mass_grams,
                source_drift_detected: b.source_drift_detected,
            });
        }

        if !asm_bbox_min[0].is_finite() {
            asm_bbox_min = [0.0; 3];
            asm_bbox_max = [0.0; 3];
        }

        let all_materials_verified =
            all_built_verified && unverified_material_components.is_empty();
        let verified_total_mass_grams = if all_materials_verified {
            Some(verified_mass_accum)
        } else {
            None
        };
        let total_mass_grams = verified_total_mass_grams.unwrap_or(0.0);
        let verified_center_of_gravity_mm = if all_materials_verified {
            if verified_mass_accum > 1e-6 {
                Some([
                    weighted_cog[0] / verified_mass_accum,
                    weighted_cog[1] / verified_mass_accum,
                    weighted_cog[2] / verified_mass_accum,
                ])
            } else {
                Some([0.0; 3])
            }
        } else {
            None
        };
        let center_of_gravity_mm = verified_center_of_gravity_mm.unwrap_or([0.0; 3]);
        let bom: Vec<BomItem> = bom_order
            .into_iter()
            .enumerate()
            .map(|(i, key)| {
                let (qty, sum_verified_mass, sum_vol) = bom_map[&key];
                let qf = (qty.max(1)) as f64;
                let mass_verified = key.4 && sum_verified_mass.is_some();
                let sum_mass = sum_verified_mass.unwrap_or(0.0);
                BomItem {
                    item_no: i + 1,
                    part_number: key.0,
                    name: key.1,
                    material: key.2,
                    quantity: qty,
                    unit_mass_grams: sum_mass / qf,
                    total_mass_grams: sum_mass,
                    volume_cm3: sum_vol / qf,
                    material_status: key.3,
                    mass_verified,
                    verified_mass_grams: if mass_verified {
                        sum_verified_mass
                    } else {
                        None
                    },
                    source_drift_detected: key.5,
                }
            })
            .collect();

        diagnostics.push(format!(
            "Lightweight LDR-Cache: {disk_hits} Disk-Hits / {disk_misses} Misses ({} Instanzen, BBox [{:.1},{:.1},{:.1}]..[{:.1},{:.1},{:.1}] mm)",
            render_components.len(),
            asm_bbox_min[0],
            asm_bbox_min[1],
            asm_bbox_min[2],
            asm_bbox_max[0],
            asm_bbox_max[1],
            asm_bbox_max[2],
        ));

        LwSolveInnerResult {
            output: AssemblyBuildOutput {
                components: render_components,
                collisions: Vec::new(),
                bom,
                total_mass_grams,
                center_of_gravity_mm,
                min_clearance_mm: None,
                solve_status,
                total_remaining_dof,
                dof_status,
                mate_diagnostics,
                mate_residual_mm,
                mate_angular_residual_deg,
                compound_solid: None,
                exploded_compound_solid: None,
                component_parts: Vec::new(),
                in_context_resolved,
                diagnostics,
                missing_components,
                material_warnings,
                all_materials_verified,
                unverified_material_components,
                verified_total_mass_grams,
                verified_center_of_gravity_mm,
                elapsed_ms: t0.elapsed().as_secs_f64() * 1000.0,
            },
            disk_hits,
            disk_misses,
            bbox_min: asm_bbox_min,
            bbox_max: asm_bbox_max,
        }
    }
}

struct LwSolveInnerResult {
    output: AssemblyBuildOutput,
    disk_hits: usize,
    disk_misses: usize,
    bbox_min: [f64; 3],
    bbox_max: [f64; 3],
}

fn hash_solid_cache_key(key: &SolidCacheKey) -> u64 {
    match key {
        SolidCacheKey::EmbeddedPart { sha256 } => u64_from_sha256_hex(sha256),
        SolidCacheKey::StepFile {
            canonical_path,
            file_sha256,
            sidecar_present,
            sidecar_sha256,
        } => {
            let tag = format!(
                "STEP_CONTENT_V2|{}|{file_sha256}|{sidecar_present}|{}",
                canonical_path.display(),
                sidecar_sha256.as_deref().unwrap_or("NONE")
            );
            u64_from_sha256_hex(&crate::drawing::sha256_hex(tag.as_bytes()))
        }
    }
}

#[inline]
pub fn mat4_identity_f64() -> [[f64; 4]; 4] {
    [
        [1.0, 0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]
}

#[inline]
pub fn mat4_from_translation_f64(t: [f64; 3]) -> [[f64; 4]; 4] {
    [
        [1.0, 0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [t[0], t[1], t[2], 1.0],
    ]
}

/// Exact column-major 4x4 `f64` pose matrix (`M = T * Rz(rz) * Ry(ry) * Rx(rx)`) matching
/// OpenCASCADE `transform_shape` and `Quat::from_euler_xyz_deg`.
#[inline]
pub fn mat4_from_pose_f64(translation_mm: [f64; 3], rotation_deg: [f64; 3]) -> [[f64; 4]; 4] {
    let q = Quat::from_euler_xyz_deg(rotation_deg);
    let c0 = q.rot_vec([1.0, 0.0, 0.0]);
    let c1 = q.rot_vec([0.0, 1.0, 0.0]);
    let c2 = q.rot_vec([0.0, 0.0, 1.0]);
    [
        [c0[0], c0[1], c0[2], 0.0],
        [c1[0], c1[1], c1[2], 0.0],
        [c2[0], c2[1], c2[2], 0.0],
        [translation_mm[0], translation_mm[1], translation_mm[2], 1.0],
    ]
}

/// Exact column-major 4x4 `f64` Householder reflection matrix across plane `(plane_origin, unit_normal)`.
/// Has determinant `-1.0` and satisfies `H * H = I`.
#[inline]
pub fn mat4_from_reflection_f64(plane_origin: [f64; 3], unit_normal: [f64; 3]) -> [[f64; 4]; 4] {
    let n = v3_norm(unit_normal);
    let two_d = 2.0 * v3_dot(plane_origin, n);
    [
        [
            1.0 - 2.0 * n[0] * n[0],
            -2.0 * n[1] * n[0],
            -2.0 * n[2] * n[0],
            0.0,
        ],
        [
            -2.0 * n[0] * n[1],
            1.0 - 2.0 * n[1] * n[1],
            -2.0 * n[2] * n[1],
            0.0,
        ],
        [
            -2.0 * n[0] * n[2],
            -2.0 * n[1] * n[2],
            1.0 - 2.0 * n[2] * n[2],
            0.0,
        ],
        [two_d * n[0], two_d * n[1], two_d * n[2], 1.0],
    ]
}

#[inline]
pub fn mat4_mul_f64(a: [[f64; 4]; 4], b: [[f64; 4]; 4]) -> [[f64; 4]; 4] {
    let mut out = [[0.0_f64; 4]; 4];
    for col in 0..4 {
        for row in 0..4 {
            out[col][row] = a[0][row] * b[col][0]
                + a[1][row] * b[col][1]
                + a[2][row] * b[col][2]
                + a[3][row] * b[col][3];
        }
    }
    out
}

#[inline]
pub fn mat4_transform_point_f64(m: &[[f64; 4]; 4], p: [f64; 3]) -> [f64; 3] {
    [
        m[0][0] * p[0] + m[1][0] * p[1] + m[2][0] * p[2] + m[3][0],
        m[0][1] * p[0] + m[1][1] * p[1] + m[2][1] * p[2] + m[3][1],
        m[0][2] * p[0] + m[1][2] * p[1] + m[2][2] * p[2] + m[3][2],
    ]
}

#[inline]
pub fn mat4_transform_vector_f64(m: &[[f64; 4]; 4], v: [f64; 3]) -> [f64; 3] {
    [
        m[0][0] * v[0] + m[1][0] * v[1] + m[2][0] * v[2],
        m[0][1] * v[0] + m[1][1] * v[1] + m[2][1] * v[2],
        m[0][2] * v[0] + m[1][2] * v[1] + m[2][2] * v[2],
    ]
}

fn local_mesh_bounds_f64(mesh: &RenderMesh) -> ([f64; 3], [f64; 3]) {
    let mut bmin = [f64::INFINITY; 3];
    let mut bmax = [f64::NEG_INFINITY; 3];
    for idx in 0..mesh.positions.len() {
        if let Some(p) = mesh.world_position_f64(idx) {
            if p.iter().all(|v| v.is_finite()) {
                for k in 0..3 {
                    bmin[k] = bmin[k].min(p[k]);
                    bmax[k] = bmax[k].max(p[k]);
                }
            }
        }
    }
    if !bmin[0].is_finite() {
        ([0.0; 3], [0.0; 3])
    } else {
        (bmin, bmax)
    }
}

fn transform_aabb_mat4_f64(
    bbox_min: [f64; 3],
    bbox_max: [f64; 3],
    m: &[[f64; 4]; 4],
) -> ([f64; 3], [f64; 3]) {
    let mut w_min = [f64::INFINITY; 3];
    let mut w_max = [f64::NEG_INFINITY; 3];
    for ix in 0..2 {
        let x = if ix == 0 { bbox_min[0] } else { bbox_max[0] };
        for iy in 0..2 {
            let y = if iy == 0 { bbox_min[1] } else { bbox_max[1] };
            for iz in 0..2 {
                let z = if iz == 0 { bbox_min[2] } else { bbox_max[2] };
                let p = mat4_transform_point_f64(m, [x, y, z]);
                for k in 0..3 {
                    w_min[k] = w_min[k].min(p[k]);
                    w_max[k] = w_max[k].max(p[k]);
                }
            }
        }
    }
    if !w_min[0].is_finite() {
        ([0.0; 3], [0.0; 3])
    } else {
        (w_min, w_max)
    }
}

fn compute_leaf_id(
    owner_comp_id: ComponentId,
    component_path: &[ComponentId],
    leaf_ord: usize,
    face_id_offset: u32,
) -> u64 {
    let mut h: u64 = 0xcbf2_9ce4_8422_2325;
    let mix = |h: &mut u64, v: u64| {
        for b in v.to_le_bytes() {
            *h ^= u64::from(b);
            *h = h.wrapping_mul(0x0000_0100_0000_01b3);
        }
    };
    mix(&mut h, u64::from(owner_comp_id));
    mix(&mut h, component_path.len() as u64);
    for &cid in component_path {
        mix(&mut h, u64::from(cid));
    }
    mix(&mut h, leaf_ord as u64);
    mix(&mut h, u64::from(face_id_offset));
    h
}

#[allow(clippy::too_many_arguments)]
fn make_single_leaf_instance(
    owner_comp_id: ComponentId,
    component_path: Vec<ComponentId>,
    geometry_key: u64,
    local_mesh: std::sync::Arc<RenderMesh>,
    world_transform_f64: [[f64; 4]; 4],
    face_id_offset: u32,
    edge_id_offset: u32,
    mirrored: bool,
    exploded_offset_mm: [f64; 3],
    is_ldr: bool,
    leaf_ord: usize,
) -> AssemblyLeafRenderData {
    let (lmin, lmax) = local_mesh_bounds_f64(&local_mesh);
    let (world_bbox_min_f64, world_bbox_max_f64) =
        transform_aabb_mat4_f64(lmin, lmax, &world_transform_f64);
    let leaf_id = compute_leaf_id(owner_comp_id, &component_path, leaf_ord, face_id_offset);
    AssemblyLeafRenderData {
        leaf_id,
        component_path,
        geometry_key,
        local_mesh,
        world_transform_f64,
        face_id_offset,
        edge_id_offset,
        mirrored,
        exploded_offset_mm,
        is_ldr,
        world_bbox_min_f64,
        world_bbox_max_f64,
    }
}

fn compose_subassembly_leaves(
    parent_comp_id: ComponentId,
    sub_components: &[ComponentRenderData],
    child_offsets: &[(u32, u32)],
    parent_transform_f64: [[f64; 4]; 4],
    parent_exploded_offset_mm: [f64; 3],
    is_ldr: bool,
) -> Vec<AssemblyLeafRenderData> {
    let mut leaves = Vec::new();
    for (idx, sc) in sub_components.iter().enumerate() {
        let (c_face_off, c_edge_off) = child_offsets.get(idx).copied().unwrap_or((0, 0));
        if !sc.leaf_instances.is_empty() {
            for child_leaf in &sc.leaf_instances {
                let composed_m = mat4_mul_f64(parent_transform_f64, child_leaf.world_transform_f64);
                let mut path = Vec::with_capacity(1 + child_leaf.component_path.len());
                path.push(parent_comp_id);
                path.extend_from_slice(&child_leaf.component_path);
                let face_off = c_face_off.saturating_add(child_leaf.face_id_offset);
                let edge_off = c_edge_off.saturating_add(child_leaf.edge_id_offset);
                let ord = leaves.len();
                leaves.push(make_single_leaf_instance(
                    parent_comp_id,
                    path,
                    child_leaf.geometry_key,
                    std::sync::Arc::clone(&child_leaf.local_mesh),
                    composed_m,
                    face_off,
                    edge_off,
                    child_leaf.mirrored,
                    v3_add(parent_exploded_offset_mm, child_leaf.exploded_offset_mm),
                    is_ldr || child_leaf.is_ldr,
                    ord,
                ));
            }
        } else if let Some(ref lm) = sc.local_mesh {
            let child_m = mat4_from_pose_f64(sc.translation_mm, sc.rotation_deg);
            let composed_m = mat4_mul_f64(parent_transform_f64, child_m);
            let ord = leaves.len();
            leaves.push(make_single_leaf_instance(
                parent_comp_id,
                vec![parent_comp_id, sc.id],
                sc.geometry_key,
                std::sync::Arc::clone(lm),
                composed_m,
                c_face_off,
                c_edge_off,
                false,
                parent_exploded_offset_mm,
                is_ldr,
                ord,
            ));
        } else if !sc.mesh.positions.is_empty() && !sc.mesh.indices.is_empty() {
            let ord = leaves.len();
            leaves.push(make_single_leaf_instance(
                parent_comp_id,
                vec![parent_comp_id, sc.id],
                sc.geometry_key,
                std::sync::Arc::new(sc.mesh.clone()),
                parent_transform_f64,
                c_face_off,
                c_edge_off,
                false,
                parent_exploded_offset_mm,
                is_ldr,
                ord,
            ));
        }
    }
    leaves
}

fn transform_leaves_by_mat4(
    src_leaves: &[AssemblyLeafRenderData],
    new_owner_comp_id: ComponentId,
    left_transform_f64: [[f64; 4]; 4],
    flip_mirror_parity: bool,
) -> Vec<AssemblyLeafRenderData> {
    src_leaves
        .iter()
        .enumerate()
        .map(|(ord, leaf)| {
            let composed_m = mat4_mul_f64(left_transform_f64, leaf.world_transform_f64);
            let mut path = leaf.component_path.clone();
            if let Some(first) = path.first_mut() {
                *first = new_owner_comp_id;
            } else {
                path.push(new_owner_comp_id);
            }
            let mirrored = if flip_mirror_parity {
                !leaf.mirrored
            } else {
                leaf.mirrored
            };
            make_single_leaf_instance(
                new_owner_comp_id,
                path,
                leaf.geometry_key,
                std::sync::Arc::clone(&leaf.local_mesh),
                composed_m,
                leaf.face_id_offset,
                leaf.edge_id_offset,
                mirrored,
                leaf.exploded_offset_mm,
                leaf.is_ldr,
                ord,
            )
        })
        .collect()
}

/// Merges child component meshes while preserving `f64` vertex/edge coordinates, recentered
/// floating-origin buffers (`origin_offset_mm`, `local_positions`, `local_edge_positions`),
/// remapped `EdgeInfo` metadata, and returning exact per-child `(face_id_offset, edge_id_offset)`
/// offsets so `AssemblyLeafRenderData` matches merged face/edge IDs 1:1.
///
/// Note: For far-separated children (e.g., spanning hundreds of meters), a single recentered `f32`
/// buffer cannot retain sub-micron fidelity at both extremes; callers needing sub-micron precision
/// across large spans must consume `ComponentRenderData::leaf_instances` directly.
fn merge_component_meshes_with_offsets(
    comps: &[ComponentRenderData],
) -> (RenderMesh, Vec<(u32, u32)>) {
    let mut world_positions_f64: Vec<[f64; 3]> = Vec::new();
    let mut normals = Vec::new();
    let mut vert_face_ids = Vec::new();
    let mut indices = Vec::new();
    let mut world_edge_positions_f64: Vec<[f64; 3]> = Vec::new();
    let mut edge_segment_ids = Vec::new();
    let mut faces = Vec::new();
    let mut edges = Vec::new();
    let mut child_offsets = Vec::with_capacity(comps.len());
    let mut next_face_offset = 0u32;
    let mut next_edge_offset = 0u32;

    let mut bmin = [f64::INFINITY; 3];
    let mut bmax = [f64::NEG_INFINITY; 3];

    for c in comps {
        let m = &c.mesh;
        let v_base = world_positions_f64.len() as u32;
        let max_fid = m
            .faces
            .iter()
            .map(|f| f.id)
            .chain(m.vert_face_ids.iter().copied())
            .max()
            .unwrap_or(0);
        let max_eid = m
            .edges
            .iter()
            .map(|e| e.id)
            .chain(m.edge_segment_ids.iter().copied())
            .max()
            .unwrap_or(0);

        child_offsets.push((next_face_offset, next_edge_offset));

        for idx in 0..m.positions.len() {
            let wp = m.world_position_f64(idx).unwrap_or([
                f64::from(m.positions[idx][0]),
                f64::from(m.positions[idx][1]),
                f64::from(m.positions[idx][2]),
            ]);
            if wp.iter().all(|v| v.is_finite()) {
                for k in 0..3 {
                    bmin[k] = bmin[k].min(wp[k]);
                    bmax[k] = bmax[k].max(wp[k]);
                }
            }
            world_positions_f64.push(wp);
        }
        normals.extend_from_slice(&m.normals);
        if m.vert_face_ids.len() == m.positions.len() {
            vert_face_ids.extend(
                m.vert_face_ids
                    .iter()
                    .map(|&id| id.saturating_add(next_face_offset)),
            );
        } else {
            vert_face_ids.resize(world_positions_f64.len(), 0);
        }
        indices.extend(m.indices.iter().map(|&idx| idx + v_base));

        for idx in 0..m.edge_positions.len() {
            let ep = m.edge_world_position_f64(idx).unwrap_or([
                f64::from(m.edge_positions[idx][0]),
                f64::from(m.edge_positions[idx][1]),
                f64::from(m.edge_positions[idx][2]),
            ]);
            if ep.iter().all(|v| v.is_finite()) {
                for k in 0..3 {
                    bmin[k] = bmin[k].min(ep[k]);
                    bmax[k] = bmax[k].max(ep[k]);
                }
            }
            world_edge_positions_f64.push(ep);
        }
        edge_segment_ids.extend(
            m.edge_segment_ids
                .iter()
                .map(|&id| id.saturating_add(next_edge_offset)),
        );

        for f in &m.faces {
            let mut nf = f.clone();
            nf.id = nf.id.saturating_add(next_face_offset);
            faces.push(nf);
        }
        for e in &m.edges {
            let mut ne = e.clone();
            ne.id = ne.id.saturating_add(next_edge_offset);
            for fid in &mut ne.face_ids {
                *fid = fid.saturating_add(next_face_offset);
            }
            edges.push(ne);
        }

        next_face_offset = next_face_offset.saturating_add(max_fid).saturating_add(1);
        next_edge_offset = next_edge_offset.saturating_add(max_eid).saturating_add(1);
    }

    let origin_offset_mm = if bmin[0].is_finite() && bmax[0].is_finite() {
        [
            0.5 * (bmin[0] + bmax[0]),
            0.5 * (bmin[1] + bmax[1]),
            0.5 * (bmin[2] + bmax[2]),
        ]
    } else {
        [0.0; 3]
    };

    let positions: Vec<[f32; 3]> = world_positions_f64
        .iter()
        .map(|p| [p[0] as f32, p[1] as f32, p[2] as f32])
        .collect();
    let local_positions: Vec<[f32; 3]> = world_positions_f64
        .iter()
        .map(|p| {
            [
                (p[0] - origin_offset_mm[0]) as f32,
                (p[1] - origin_offset_mm[1]) as f32,
                (p[2] - origin_offset_mm[2]) as f32,
            ]
        })
        .collect();
    let edge_positions: Vec<[f32; 3]> = world_edge_positions_f64
        .iter()
        .map(|p| [p[0] as f32, p[1] as f32, p[2] as f32])
        .collect();
    let local_edge_positions: Vec<[f32; 3]> = world_edge_positions_f64
        .iter()
        .map(|p| {
            [
                (p[0] - origin_offset_mm[0]) as f32,
                (p[1] - origin_offset_mm[1]) as f32,
                (p[2] - origin_offset_mm[2]) as f32,
            ]
        })
        .collect();

    (
        RenderMesh {
            positions,
            normals,
            vert_face_ids,
            indices,
            edge_positions,
            edge_segment_ids,
            faces,
            edges,
            origin_offset_mm,
            local_positions,
            local_edge_positions,
        },
        child_offsets,
    )
}

fn reflect_aabb(
    bbox_min: [f64; 3],
    bbox_max: [f64; 3],
    plane_origin: [f64; 3],
    unit_normal: [f64; 3],
) -> ([f64; 3], [f64; 3]) {
    let mut w_min = [f64::INFINITY; 3];
    let mut w_max = [f64::NEG_INFINITY; 3];
    for ix in 0..2 {
        let x = if ix == 0 { bbox_min[0] } else { bbox_max[0] };
        for iy in 0..2 {
            let y = if iy == 0 { bbox_min[1] } else { bbox_max[1] };
            for iz in 0..2 {
                let z = if iz == 0 { bbox_min[2] } else { bbox_max[2] };
                let p = reflect_point([x, y, z], plane_origin, unit_normal);
                for k in 0..3 {
                    w_min[k] = w_min[k].min(p[k]);
                    w_max[k] = w_max[k].max(p[k]);
                }
            }
        }
    }
    (w_min, w_max)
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
    let positions = (0..local.positions.len())
        .map(|idx| {
            let p = local.world_position_f64(idx).unwrap_or([
                f64::from(local.positions[idx][0]),
                f64::from(local.positions[idx][1]),
                f64::from(local.positions[idx][2]),
            ]);
            let v = v3_add(translation_mm, q.rot_vec(p));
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
    let edge_positions = (0..local.edge_positions.len())
        .map(|idx| {
            let p = local.edge_world_position_f64(idx).unwrap_or([
                f64::from(local.edge_positions[idx][0]),
                f64::from(local.edge_positions[idx][1]),
                f64::from(local.edge_positions[idx][2]),
            ]);
            let v = v3_add(translation_mm, q.rot_vec(p));
            [v[0] as f32, v[1] as f32, v[2] as f32]
        })
        .collect();
    let faces = local
        .faces
        .iter()
        .map(|f| {
            let mut nf = f.clone();
            let c = v3_add(translation_mm, q.rot_vec(f.centroid_world_f64()));
            let n = q.rot_vec([f.normal[0] as f64, f.normal[1] as f64, f.normal[2] as f64]);
            let ao = v3_add(translation_mm, q.rot_vec(f.axis_origin_world_f64()));
            let (bmin, bmax) = transform_aabb(
                f.bbox_min_world_f64(),
                f.bbox_max_world_f64(),
                translation_mm,
                rotation_deg,
            );
            nf.centroid = [c[0] as f32, c[1] as f32, c[2] as f32];
            nf.centroid_f64 = f.has_exact_centroid_f64().then_some(c);
            nf.normal = [n[0] as f32, n[1] as f32, n[2] as f32];
            nf.axis_origin = [ao[0] as f32, ao[1] as f32, ao[2] as f32];
            nf.axis_origin_f64 = f.axis_origin_f64.map(|_| ao);
            nf.bbox_min = [bmin[0] as f32, bmin[1] as f32, bmin[2] as f32];
            nf.bbox_max = [bmax[0] as f32, bmax[1] as f32, bmax[2] as f32];
            nf.bbox_min_f64 = f.bbox_min_f64.map(|_| bmin);
            nf.bbox_max_f64 = f.bbox_max_f64.map(|_| bmax);
            nf
        })
        .collect();
    let edges = local
        .edges
        .iter()
        .map(|e| {
            let mut ne = e.clone();
            let m = v3_add(translation_mm, q.rot_vec(e.midpoint_world_f64()));
            let t = q.rot_vec([
                e.tangent[0] as f64,
                e.tangent[1] as f64,
                e.tangent[2] as f64,
            ]);
            let (bmin, bmax) = transform_aabb(
                e.bbox_min_world_f64(),
                e.bbox_max_world_f64(),
                translation_mm,
                rotation_deg,
            );
            ne.midpoint = [m[0] as f32, m[1] as f32, m[2] as f32];
            ne.midpoint_f64 = e.has_exact_midpoint_f64().then_some(m);
            ne.tangent = [t[0] as f32, t[1] as f32, t[2] as f32];
            ne.bbox_min = [bmin[0] as f32, bmin[1] as f32, bmin[2] as f32];
            ne.bbox_max = [bmax[0] as f32, bmax[1] as f32, bmax[2] as f32];
            ne.bbox_min_f64 = e.bbox_min_f64.map(|_| bmin);
            ne.bbox_max_f64 = e.bbox_max_f64.map(|_| bmax);
            ne.adjacent_normals = e
                .adjacent_normals
                .iter()
                .map(|n| {
                    let vn = q.rot_vec([n[0] as f64, n[1] as f64, n[2] as f64]);
                    [vn[0] as f32, vn[1] as f32, vn[2] as f32]
                })
                .collect();
            ne
        })
        .collect();
    let new_origin_offset_mm = v3_add(translation_mm, q.rot_vec(local.origin_offset_mm));
    let local_positions: Vec<[f32; 3]> = if local.has_floating_origin_local() {
        local
            .local_positions
            .iter()
            .map(|p| {
                let v = q.rot_vec([p[0] as f64, p[1] as f64, p[2] as f64]);
                [v[0] as f32, v[1] as f32, v[2] as f32]
            })
            .collect()
    } else {
        Vec::new()
    };
    let local_edge_positions: Vec<[f32; 3]> = if local.has_floating_origin_local_edges() {
        local
            .local_edge_positions
            .iter()
            .map(|p| {
                let v = q.rot_vec([p[0] as f64, p[1] as f64, p[2] as f64]);
                [v[0] as f32, v[1] as f32, v[2] as f32]
            })
            .collect()
    } else {
        Vec::new()
    };
    RenderMesh {
        positions,
        normals,
        vert_face_ids: local.vert_face_ids.clone(),
        indices: local.indices.clone(),
        edge_positions,
        edge_segment_ids: local.edge_segment_ids.clone(),
        faces,
        edges,
        origin_offset_mm: new_origin_offset_mm,
        local_positions,
        local_edge_positions,
    }
}

fn reflect_vec3(v: [f64; 3], unit_normal: [f64; 3]) -> [f64; 3] {
    let two_d = 2.0 * v3_dot(v, unit_normal);
    [
        v[0] - two_d * unit_normal[0],
        v[1] - two_d * unit_normal[1],
        v[2] - two_d * unit_normal[2],
    ]
}

fn reflect_render_mesh(
    world: &RenderMesh,
    plane_origin: [f64; 3],
    unit_normal: [f64; 3],
) -> RenderMesh {
    let positions = (0..world.positions.len())
        .map(|idx| {
            let p = world.world_position_f64(idx).unwrap_or([
                f64::from(world.positions[idx][0]),
                f64::from(world.positions[idx][1]),
                f64::from(world.positions[idx][2]),
            ]);
            let v = reflect_point(p, plane_origin, unit_normal);
            [v[0] as f32, v[1] as f32, v[2] as f32]
        })
        .collect();
    let normals = world
        .normals
        .iter()
        .map(|n| {
            let v = reflect_vec3([n[0] as f64, n[1] as f64, n[2] as f64], unit_normal);
            [v[0] as f32, v[1] as f32, v[2] as f32]
        })
        .collect();
    let mut indices = world.indices.clone();
    for tri in indices.as_chunks_mut::<3>().0 {
        tri.swap(1, 2);
    }
    let edge_positions = (0..world.edge_positions.len())
        .map(|idx| {
            let p = world.edge_world_position_f64(idx).unwrap_or([
                f64::from(world.edge_positions[idx][0]),
                f64::from(world.edge_positions[idx][1]),
                f64::from(world.edge_positions[idx][2]),
            ]);
            let v = reflect_point(p, plane_origin, unit_normal);
            [v[0] as f32, v[1] as f32, v[2] as f32]
        })
        .collect();
    let faces = world
        .faces
        .iter()
        .map(|f| {
            let mut nf = f.clone();
            let c = reflect_point(f.centroid_world_f64(), plane_origin, unit_normal);
            let n = reflect_vec3(
                [f.normal[0] as f64, f.normal[1] as f64, f.normal[2] as f64],
                unit_normal,
            );
            let ao = reflect_point(f.axis_origin_world_f64(), plane_origin, unit_normal);
            let (bmin, bmax) = reflect_aabb(
                f.bbox_min_world_f64(),
                f.bbox_max_world_f64(),
                plane_origin,
                unit_normal,
            );
            nf.centroid = [c[0] as f32, c[1] as f32, c[2] as f32];
            nf.centroid_f64 = f.has_exact_centroid_f64().then_some(c);
            nf.normal = [n[0] as f32, n[1] as f32, n[2] as f32];
            nf.axis_origin = [ao[0] as f32, ao[1] as f32, ao[2] as f32];
            nf.axis_origin_f64 = f.axis_origin_f64.map(|_| ao);
            nf.bbox_min = [bmin[0] as f32, bmin[1] as f32, bmin[2] as f32];
            nf.bbox_max = [bmax[0] as f32, bmax[1] as f32, bmax[2] as f32];
            nf.bbox_min_f64 = f.bbox_min_f64.map(|_| bmin);
            nf.bbox_max_f64 = f.bbox_max_f64.map(|_| bmax);
            nf
        })
        .collect();
    let edges = world
        .edges
        .iter()
        .map(|e| {
            let mut ne = e.clone();
            let m = reflect_point(e.midpoint_world_f64(), plane_origin, unit_normal);
            let t = reflect_vec3(
                [
                    e.tangent[0] as f64,
                    e.tangent[1] as f64,
                    e.tangent[2] as f64,
                ],
                unit_normal,
            );
            let (bmin, bmax) = reflect_aabb(
                e.bbox_min_world_f64(),
                e.bbox_max_world_f64(),
                plane_origin,
                unit_normal,
            );
            ne.midpoint = [m[0] as f32, m[1] as f32, m[2] as f32];
            ne.midpoint_f64 = e.has_exact_midpoint_f64().then_some(m);
            ne.tangent = [t[0] as f32, t[1] as f32, t[2] as f32];
            ne.bbox_min = [bmin[0] as f32, bmin[1] as f32, bmin[2] as f32];
            ne.bbox_max = [bmax[0] as f32, bmax[1] as f32, bmax[2] as f32];
            ne.bbox_min_f64 = e.bbox_min_f64.map(|_| bmin);
            ne.bbox_max_f64 = e.bbox_max_f64.map(|_| bmax);
            ne.adjacent_normals = e
                .adjacent_normals
                .iter()
                .map(|n| {
                    let vn = reflect_vec3([n[0] as f64, n[1] as f64, n[2] as f64], unit_normal);
                    [vn[0] as f32, vn[1] as f32, vn[2] as f32]
                })
                .collect();
            ne
        })
        .collect();
    let new_origin_offset_mm = reflect_point(world.origin_offset_mm, plane_origin, unit_normal);
    let local_positions: Vec<[f32; 3]> = if world.has_floating_origin_local() {
        world
            .local_positions
            .iter()
            .map(|p| {
                let v = reflect_vec3([p[0] as f64, p[1] as f64, p[2] as f64], unit_normal);
                [v[0] as f32, v[1] as f32, v[2] as f32]
            })
            .collect()
    } else {
        Vec::new()
    };
    let local_edge_positions: Vec<[f32; 3]> = if world.has_floating_origin_local_edges() {
        world
            .local_edge_positions
            .iter()
            .map(|p| {
                let v = reflect_vec3([p[0] as f64, p[1] as f64, p[2] as f64], unit_normal);
                [v[0] as f32, v[1] as f32, v[2] as f32]
            })
            .collect()
    } else {
        Vec::new()
    };
    RenderMesh {
        positions,
        normals,
        vert_face_ids: world.vert_face_ids.clone(),
        indices,
        edge_positions,
        edge_segment_ids: world.edge_segment_ids.clone(),
        faces,
        edges,
        origin_offset_mm: new_origin_offset_mm,
        local_positions,
        local_edge_positions,
    }
}

fn transform_aabb(
    bbox_min: [f64; 3],
    bbox_max: [f64; 3],
    translation_mm: [f64; 3],
    rotation_deg: [f64; 3],
) -> ([f64; 3], [f64; 3]) {
    let q = Quat::from_euler_xyz_deg(rotation_deg);
    let mut w_min = [f64::INFINITY; 3];
    let mut w_max = [f64::NEG_INFINITY; 3];
    for ix in 0..2 {
        let x = if ix == 0 { bbox_min[0] } else { bbox_max[0] };
        for iy in 0..2 {
            let y = if iy == 0 { bbox_min[1] } else { bbox_max[1] };
            for iz in 0..2 {
                let z = if iz == 0 { bbox_min[2] } else { bbox_max[2] };
                let p = v3_add(translation_mm, q.rot_vec([x, y, z]));
                for k in 0..3 {
                    w_min[k] = w_min[k].min(p[k]);
                    w_max[k] = w_max[k].max(p[k]);
                }
            }
        }
    }
    (w_min, w_max)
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
    if comp_a.id == 0 || comp_b.id == 0 {
        return Err("Ungueltige Komponenten-ID 0 bei 3D-Flaechenauswahl".into());
    }
    if comp_a.id == comp_b.id {
        return Err(
            "Bitte zwei unterschiedliche Komponenten fuer eine Verknuepfung waehlen".into(),
        );
    }
    let resolve_world_face = |comp: &ComponentRenderData,
                              face_id: u32|
     -> Option<hainbuch_kernel::FaceInfo> {
        // Prefer lossless `leaf_instances` when present so far-separated nested children and
        // pure-LDR instances without materialized `comp.mesh` still resolve exact `f64` face metadata!
        for leaf in &comp.leaf_instances {
            if let Some(local_fid) = face_id.checked_sub(leaf.face_id_offset) {
                if let Some(f) = leaf.local_mesh.faces.iter().find(|f| f.id == local_fid) {
                    let mut wf = f.clone();
                    wf.id = face_id;
                    let c =
                        mat4_transform_point_f64(&leaf.world_transform_f64, f.centroid_world_f64());
                    let n = v3_norm(mat4_transform_vector_f64(
                        &leaf.world_transform_f64,
                        [f.normal[0] as f64, f.normal[1] as f64, f.normal[2] as f64],
                    ));
                    let ao = mat4_transform_point_f64(
                        &leaf.world_transform_f64,
                        f.axis_origin_world_f64(),
                    );
                    let (bmin, bmax) = transform_aabb_mat4_f64(
                        f.bbox_min_world_f64(),
                        f.bbox_max_world_f64(),
                        &leaf.world_transform_f64,
                    );
                    wf.centroid = [c[0] as f32, c[1] as f32, c[2] as f32];
                    wf.centroid_f64 = f.has_exact_centroid_f64().then_some(c);
                    wf.normal = [n[0] as f32, n[1] as f32, n[2] as f32];
                    wf.axis_origin = [ao[0] as f32, ao[1] as f32, ao[2] as f32];
                    wf.axis_origin_f64 = f.axis_origin_f64.map(|_| ao);
                    wf.bbox_min = [bmin[0] as f32, bmin[1] as f32, bmin[2] as f32];
                    wf.bbox_max = [bmax[0] as f32, bmax[1] as f32, bmax[2] as f32];
                    wf.bbox_min_f64 = f.bbox_min_f64.map(|_| bmin);
                    wf.bbox_max_f64 = f.bbox_max_f64.map(|_| bmax);
                    return Some(wf);
                }
            }
        }
        comp.mesh.faces.iter().find(|f| f.id == face_id).cloned()
    };

    let fa = resolve_world_face(comp_a, face_a_id)
        .ok_or_else(|| format!("Flaeche #{face_a_id} auf '{}' nicht gefunden", comp_a.name))?;
    let fb = resolve_world_face(comp_b, face_b_id)
        .ok_or_else(|| format!("Flaeche #{face_b_id} auf '{}' nicht gefunden", comp_b.name))?;
    let (fa, fb) = (&fa, &fb);

    let to_local_anchor =
        |comp: &ComponentRenderData, world_pt: [f64; 3], world_dir: [f32; 3]| -> MateAnchor {
            let q_inv = Quat::from_euler_xyz_deg(comp.rotation_deg).conjugate();
            let rel = v3_sub(world_pt, comp.translation_mm);
            let loc_pt = q_inv.rot_vec(rel);
            let loc_ax = q_inv.rot_vec([
                world_dir[0] as f64,
                world_dir[1] as f64,
                world_dir[2] as f64,
            ]);
            MateAnchor::new(loc_pt, loc_ax)
        };

    // For cylindrical faces, use exact `f64` `axis_origin` (which lies ON the true cylinder
    // centerline, even for partial cylindrical arcs where `centroid` is radially offset from the
    // axis!), falling back to `centroid_world_f64` only for synthetic fixtures with `axis_origin=[0,0,0]`.
    let face_ref_point = |f: &hainbuch_kernel::FaceInfo| -> [f64; 3] {
        let ao = f.axis_origin_world_f64();
        if f.is_cylindrical && ao.iter().all(|v| v.is_finite()) {
            let ao_nonzero = ao.iter().any(|v| v.abs() > 1e-6);
            let c = f.centroid_world_f64();
            let dir = v3_norm([f.normal[0] as f64, f.normal[1] as f64, f.normal[2] as f64]);
            let cr = v3_cross(v3_sub(c, ao), dir);
            let dist_to_ax = v3_dot(cr, cr).sqrt();
            let r_lim = f.radius_mm.abs() + 1.0;
            if ao_nonzero || dist_to_ax <= r_lim {
                return ao;
            }
        }
        f.centroid_world_f64()
    };

    let pt_a = face_ref_point(fa);
    let pt_b = face_ref_point(fb);
    let anchor_a = to_local_anchor(comp_a, pt_a, fa.normal);
    // Planar-to-planar Coincident mates place the two outward normals face-to-face (`wb_n == -fb_outward`),
    // preventing solid-into-solid 180-deg inversion! Use `AssemblyDocument::flip_mate_alignment` to toggle.
    let dir_b = if fa.is_planar && fb.is_planar {
        [-fb.normal[0], -fb.normal[1], -fb.normal[2]]
    } else {
        fb.normal
    };
    let anchor_b = to_local_anchor(comp_b, pt_b, dir_b);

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
        // For a cylinder, `FaceInfo.normal` is the cylinder AXIS; for a plane, it is the plane NORMAL.
        // Aligning the cylinder perpendicular to the plane surface requires `cyl_axis || plane_normal`
        // (i.e., `MateKind::Parallel`), whereas `MateKind::Perpendicular` would lay the cylinder flat on the plane!
        Ok((
            MateKind::Parallel { axis },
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
                let active_len = part
                    .rollback_count
                    .map(|n| n.min(part.features.len()))
                    .unwrap_or(part.features.len());
                let mut feat = part.features[..active_len]
                    .iter()
                    .find(|f| !f.suppressed && f.name.to_ascii_lowercase() == lower)
                    .cloned()
                    .ok_or_else(|| {
                        format!(
                            "Feature '{feature_name}' in Quellkomponente '{}' nicht gefunden",
                            comp.name
                        )
                    })?;
                if !part.parameter_bindings.is_empty() {
                    let (resolved_params, _) = crate::params::resolve_parameters(&part.parameters);
                    for b in &part.parameter_bindings {
                        if b.feature_id == feat.id {
                            if let Ok(val) =
                                crate::params::eval_expression(&b.expr, &resolved_params)
                            {
                                if val.is_finite() {
                                    crate::document::apply_feature_field(
                                        &mut feat.kind,
                                        &b.field,
                                        val,
                                    );
                                }
                            }
                        }
                    }
                }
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
                        if let Some((_, mp, _, _, _)) = lookup_cached_part(&key, deflection_bits) {
                            mp
                        } else {
                            let out = part.rebuild(linear_deflection);
                            let Some(ref solid) = out.solid else {
                                return Err(format!(
                                    "Quellkomponente '{}' erzeugte keinen gültigen Volumenkörper",
                                    comp.name
                                ));
                            };
                            let diags: Vec<String> =
                                out.diagnostics.iter().map(|d| d.message.clone()).collect();
                            insert_cached_part(
                                key,
                                solid,
                                out.mass_props,
                                Some((deflection_bits, out.mesh.clone())),
                                diags,
                                None,
                            );
                            out.mass_props
                        }
                    } else {
                        let out = part.rebuild(linear_deflection);
                        if out.solid.is_none() {
                            return Err(format!(
                                "Quellkomponente '{}' erzeugte keinen gültigen Volumenkörper",
                                comp.name
                            ));
                        }
                        out.mass_props
                    }
                }
                ComponentSource::StepFile { path } => {
                    let deflection_bits = linear_deflection.to_bits();
                    if let Some(key) = step_file_cache_key(path) {
                        if let Some((_, mp, _, _, _)) = lookup_cached_part(&key, deflection_bits) {
                            mp
                        } else {
                            let (solid, mp, actual_key, step_info) =
                                import_cad_snapshot_and_resolve_material(path)
                                    .map_err(|e| format!("STEP-Import '{}': {e}", comp.name))?;
                            insert_cached_part(
                                actual_key,
                                &solid,
                                mp,
                                None,
                                Vec::new(),
                                Some(step_info),
                            );
                            mp
                        }
                    } else {
                        let (_, mp, _, _) = import_cad_snapshot_and_resolve_material(path)
                            .map_err(|e| format!("STEP-Import '{}': {e}", comp.name))?;
                        mp
                    }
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
            match source {
                InContextSource::BboxSizeX => Ok(mp.bbox_max[0] - mp.bbox_min[0]),
                InContextSource::BboxSizeY => Ok(mp.bbox_max[1] - mp.bbox_min[1]),
                InContextSource::BboxSizeZ => Ok(mp.bbox_max[2] - mp.bbox_min[2]),
                InContextSource::BboxMinX => Ok(mp.bbox_min[0]),
                InContextSource::BboxMinY => Ok(mp.bbox_min[1]),
                InContextSource::BboxMinZ => Ok(mp.bbox_min[2]),
                InContextSource::BboxMaxX => Ok(mp.bbox_max[0]),
                InContextSource::BboxMaxY => Ok(mp.bbox_max[1]),
                InContextSource::BboxMaxZ => Ok(mp.bbox_max[2]),
                _ => Err("Ungueltige BBox-InContextSource".into()),
            }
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
#[cfg(test)]
fn solve_kinematic_poses_lm(
    mates: &[&AssemblyMate],
    fixed_poses: &HashMap<ComponentId, Pose3D>,
    free_ids: &[ComponentId],
    init_free_poses: &[Pose3D],
) -> (Vec<Pose3D>, f64, f64) {
    let (poses, lin_res_mm, ang_res_deg, _) =
        solve_kinematic_poses_lm_with_dof(mates, fixed_poses, free_ids, init_free_poses);
    (poses, lin_res_mm, ang_res_deg)
}

fn solve_kinematic_poses_lm_with_dof(
    mates: &[&AssemblyMate],
    fixed_poses: &HashMap<ComponentId, Pose3D>,
    free_ids: &[ComponentId],
    init_free_poses: &[Pose3D],
) -> (Vec<Pose3D>, f64, f64, usize) {
    const L_CHAR_MM: f64 = 50.0;
    let mut free_poses = init_free_poses.to_vec();
    let n_vars = free_ids.len() * 6;
    if n_vars == 0 || mates.is_empty() {
        return (free_poses, 0.0, 0.0, n_vars);
    }
    let free_index: HashMap<ComponentId, usize> = free_ids
        .iter()
        .enumerate()
        .map(|(i, &cid)| (cid, i))
        .collect();

    let eval_pose = |poses: &[Pose3D], cid: ComponentId| -> Pose3D {
        if let Some(&k) = free_index.get(&cid) {
            poses.get(k).copied().unwrap_or(Pose3D {
                t: [0.0; 3],
                q: Quat::IDENTITY,
            })
        } else {
            fixed_poses.get(&cid).copied().unwrap_or(Pose3D {
                t: [0.0; 3],
                q: Quat::IDENTITY,
            })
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
     -> (Vec<f64>, Vec<f64>, Vec<bool>, Vec<bool>) {
        struct StepResBuf {
            scaled: Vec<f64>,
            raw: Vec<f64>,
            is_ang: Vec<bool>,
            wrap_diff: Vec<bool>,
        }
        impl StepResBuf {
            fn lin(&mut self, v: f64) {
                self.scaled.push(v);
                self.raw.push(v);
                self.is_ang.push(false);
                self.wrap_diff.push(false);
            }
            fn ang(&mut self, v: f64) {
                self.scaled.push(v * L_CHAR_MM);
                self.raw.push(v);
                self.is_ang.push(true);
                self.wrap_diff.push(true);
            }
            fn ang_dot(&mut self, dot: f64) {
                self.scaled.push(dot * L_CHAR_MM);
                self.raw.push(dot.clamp(-1.0, 1.0).asin());
                self.is_ang.push(true);
                self.wrap_diff.push(false);
            }
        }
        let mut buf = StepResBuf {
            scaled: Vec::new(),
            raw: Vec::new(),
            is_ang: Vec::new(),
            wrap_diff: Vec::new(),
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
                    buf.ang_dot(v3_dot(wa_n, wb_n));
                }
                MateKind::Angle { angle_deg, .. } => {
                    let rel_rad =
                        twist_between_frames(pa_pose.q, anc_a.axis, pb_pose.q, anc_b.axis);
                    buf.ang(wrap_rad(rel_rad - angle_deg.to_radians()));
                }
                MateKind::LimitDistance { min_mm, max_mm, .. } => {
                    let (lo, hi) = if min_mm <= max_mm {
                        (*min_mm, *max_mm)
                    } else {
                        (*max_mm, *min_mm)
                    };
                    let rel = v3_dot(dp, wa_n);
                    if rel < lo {
                        buf.lin(rel - lo);
                    } else if rel > hi {
                        buf.lin(rel - hi);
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
        (buf.scaled, buf.raw, buf.is_ang, buf.wrap_diff)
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

    let try_kick_singular_perp_lm = |poses: &[Pose3D],
                                     cost_cur: f64,
                                     allow_non_decreasing: bool,
                                     axis_slot: usize|
     -> Option<Vec<Pose3D>> {
        let mut working = poses.to_vec();
        let mut working_cost = cost_cur;
        let mut any_kicked = false;
        let kick_rad = if allow_non_decreasing {
            0.15_f64
        } else {
            0.2_f64
        };
        let dot_thresh = if allow_non_decreasing {
            1.0 - 1e-6
        } else {
            1.0 - 1e-8
        };
        for &mate in mates {
            if !matches!(mate.kind, MateKind::Perpendicular { .. }) {
                continue;
            }
            let pa = eval_pose(&working, mate.comp_a);
            let pb = eval_pose(&working, mate.comp_b);
            let def_ax = mate_default_axis(&mate.kind);
            let anc_a = mate.anchor_a.unwrap_or(MateAnchor::new([0.0; 3], def_ax));
            let anc_b = mate.anchor_b.unwrap_or(MateAnchor::new([0.0; 3], def_ax));
            let wa_n = v3_norm(pa.q.rot_vec(anc_a.axis));
            let wb_n = v3_norm(pb.q.rot_vec(anc_b.axis));
            if v3_dot(wa_n, wb_n).abs() <= dot_thresh {
                continue;
            }
            let axes = canonical_perp_kick_axes(wa_n);
            let targets: [(Option<usize>, [f64; 3]); 2] = [
                (
                    free_index.get(&mate.comp_b).copied(),
                    v3_add(pb.t, pb.q.rot_vec(anc_b.origin_mm)),
                ),
                (
                    free_index.get(&mate.comp_a).copied(),
                    v3_add(pa.t, pa.q.rot_vec(anc_a.origin_mm)),
                ),
            ];
            if !allow_non_decreasing {
                let mut best_cand: Option<(Vec<Pose3D>, f64)> = None;
                for (free_k_opt, pivot) in targets {
                    let Some(k) = free_k_opt else {
                        continue;
                    };
                    for ax in axes {
                        let mut cand = working.clone();
                        cand[k] = rotate_pose_about_world_point(working[k], pivot, ax, kick_rad);
                        let (r_c, _, _, _) = eval_residuals_with_bases(&cand, None);
                        let c_val: f64 = r_c.iter().map(|v| v * v).sum();
                        if c_val.is_finite() && c_val < working_cost - 1e-12 {
                            let is_better = match &best_cand {
                                None => true,
                                Some((_, prev_best)) => c_val < *prev_best - 1e-9,
                            };
                            if is_better {
                                best_cand = Some((cand, c_val));
                            }
                        }
                    }
                }
                if let Some((best_p, best_c)) = best_cand {
                    working = best_p;
                    working_cost = best_c;
                    any_kicked = true;
                }
            } else {
                let ax = axes[axis_slot % axes.len()];
                for (free_k_opt, pivot) in targets {
                    let Some(k) = free_k_opt else {
                        continue;
                    };
                    working[k] = rotate_pose_about_world_point(working[k], pivot, ax, kick_rad);
                    any_kicked = true;
                    break;
                }
            }
        }
        any_kicked.then_some(working)
    };

    let (r_init, _, _, _) = eval_residuals_with_bases(&free_poses, None);
    let init_cost: f64 = r_init.iter().map(|v| v * v).sum();
    if init_cost.is_finite() {
        if let Some(kicked) = try_kick_singular_perp_lm(&free_poses, init_cost, false, 0) {
            free_poses = kicked;
        }
    }
    let (r_start, _, _, _) = eval_residuals_with_bases(&free_poses, None);
    let mut best_poses = free_poses.clone();
    let mut best_cost: f64 = r_start.iter().map(|v| v * v).sum();
    let mut saddle_escapes = 0usize;

    let mut lambda = 1e-4_f64;
    for _iter in 0..45 {
        let (r_cur, _, _, _) = eval_residuals_with_bases(&free_poses, None);
        let m = r_cur.len();
        if m == 0 {
            break;
        }
        if r_cur.iter().any(|v| !v.is_finite()) {
            break;
        }
        let cost_cur: f64 = r_cur.iter().map(|v| v * v).sum();
        if cost_cur.is_finite() && cost_cur < best_cost {
            best_cost = cost_cur;
            best_poses = free_poses.clone();
        }
        let max_r = r_cur.iter().map(|v| v.abs()).fold(0.0_f64, f64::max);
        if max_r < 1e-8 {
            break;
        }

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
            let (rp, rp_raw, _, wrap_p) = eval_residuals_with_bases(&pp, Some(&frozen_bases));
            let (rm, rm_raw, _, _) = eval_residuals_with_bases(&pm, Some(&frozen_bases));
            let inv_2eps = 0.5 / eps;
            for row in 0..m.min(rp.len()).min(rm.len()) {
                jac[row * n_vars + c] = if wrap_p[row] {
                    wrap_rad(rp_raw[row] - rm_raw[row]) * L_CHAR_MM * inv_2eps
                } else {
                    (rp[row] - rm[row]) * inv_2eps
                };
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
        if !dq.iter().all(|v| v.is_finite()) {
            lambda = (lambda * 10.0).min(1e8);
            continue;
        }
        let max_dq = dq.iter().map(|v| v.abs()).fold(0.0_f64, f64::max);
        if max_dq < 1e-10 {
            if saddle_escapes < 2 {
                if let Some(escaped) =
                    try_kick_singular_perp_lm(&free_poses, cost_cur, true, saddle_escapes)
                {
                    saddle_escapes += 1;
                    free_poses = escaped;
                    lambda = 1e-4;
                    continue;
                }
            }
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
        let (r_try, _, _, _) = eval_residuals_with_bases(&poses_try, None);
        let cost_try: f64 = r_try.iter().map(|v| v * v).sum();
        if cost_try.is_finite() && cost_try < cost_cur {
            free_poses = poses_try;
            if cost_try < best_cost {
                best_cost = cost_try;
                best_poses = free_poses.clone();
            }
            lambda = (lambda * 0.3).max(1e-10);
        } else {
            lambda = (lambda * 5.0).min(1e8);
        }
    }
    let (r_end, _, _, _) = eval_residuals_with_bases(&free_poses, None);
    let end_cost: f64 = r_end.iter().map(|v| v * v).sum();
    if !end_cost.is_finite() || best_cost < end_cost {
        free_poses = best_poses;
    }

    let (r_final_scaled, r_raw, is_ang, _) = eval_residuals_with_bases(&free_poses, None);
    let mut lin_res_mm = 0.0_f64;
    let mut ang_res_deg = 0.0_f64;
    for (&v, &ang) in r_raw.iter().zip(is_ang.iter()) {
        if !v.is_finite() {
            if ang {
                ang_res_deg = f64::INFINITY;
            } else {
                lin_res_mm = f64::INFINITY;
            }
        } else if ang {
            ang_res_deg = ang_res_deg.max(v.abs().to_degrees());
        } else {
            lin_res_mm = lin_res_mm.max(v.abs());
        }
    }

    // Check Jacobian rank/nullspace of kinematic followers at the solved pose so under-determined
    // follower DOFs (ambiguous follower configurations) are explicitly detected and never certified.
    let unconstrained_dofs = if n_vars > 120 {
        1
    } else {
        let m_final = r_final_scaled.len();
        if m_final == 0 {
            n_vars
        } else {
            let frozen_final: Vec<([f64; 3], [f64; 3])> = mates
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
            let inv_2eps = 0.5 / eps;
            let mut jac_final = vec![0.0_f64; m_final * n_vars];
            let mut dx = vec![0.0_f64; n_vars];
            for c in 0..n_vars {
                dx[c] = eps;
                let pp = apply_tangent_step(&free_poses, &dx);
                dx[c] = -eps;
                let pm = apply_tangent_step(&free_poses, &dx);
                dx[c] = 0.0;
                let (rp, rp_raw, _, wrap_p) = eval_residuals_with_bases(&pp, Some(&frozen_final));
                let (rm, rm_raw, _, _) = eval_residuals_with_bases(&pm, Some(&frozen_final));
                for row in 0..m_final.min(rp.len()).min(rm.len()) {
                    jac_final[row * n_vars + c] = if wrap_p[row] {
                        wrap_rad(rp_raw[row] - rm_raw[row]) * L_CHAR_MM * inv_2eps
                    } else {
                        (rp[row] - rm[row]) * inv_2eps
                    };
                }
            }
            let all_rows: Vec<usize> = (0..m_final).collect();
            let (rank, _) = dense_nullspace_subset(&jac_final, n_vars, &all_rows, 1e-6);
            n_vars.saturating_sub(rank)
        }
    };

    (free_poses, lin_res_mm, ang_res_deg, unconstrained_dofs)
}

fn collect_step_file_metadata_for_motion_hash(doc: &AssemblyDocument, out: &mut Vec<u8>) {
    for c in &doc.components {
        if c.suppressed {
            continue;
        }
        match &c.source {
            ComponentSource::StepFile { path } => {
                out.extend_from_slice(b"|ASM_STEP:");
                out.extend_from_slice(&c.id.to_le_bytes());
                out.extend_from_slice(step_file_geometry_sha256(path).as_bytes());
            }
            ComponentSource::EmbeddedPart(part) => {
                for feat in &part.features {
                    if feat.suppressed {
                        continue;
                    }
                    if let crate::FeatureKind::ImportedStep { path } = &feat.kind {
                        out.extend_from_slice(b"|EMB_STEP:");
                        out.extend_from_slice(&c.id.to_le_bytes());
                        out.extend_from_slice(
                            step_file_geometry_sha256(Path::new(path)).as_bytes(),
                        );
                    }
                }
            }
            ComponentSource::SubAssembly(sub) => {
                out.extend_from_slice(b"|SUB:");
                out.extend_from_slice(&c.id.to_le_bytes());
                collect_step_file_metadata_for_motion_hash(sub, out);
            }
        }
    }
}

fn compute_motion_assembly_content_hash(doc: &AssemblyDocument) -> String {
    let base_hash = crate::evidence::ContentHash::from_json(doc).0;
    let mut step_meta = Vec::new();
    collect_step_file_metadata_for_motion_hash(doc, &mut step_meta);
    if step_meta.is_empty() {
        base_hash
    } else {
        let mut combined = Vec::with_capacity(base_hash.len() + 1 + step_meta.len());
        combined.extend_from_slice(base_hash.as_bytes());
        combined.push(b'|');
        combined.extend_from_slice(&step_meta);
        crate::drawing::sha256_hex(&combined)
    }
}

fn compute_motion_base_geometry_pose_sha256(
    doc: &AssemblyDocument,
    base_out: Option<&AssemblyBuildOutput>,
) -> String {
    type BuiltPoseTuple<'a> = (ComponentId, &'a str, [f64; 3], [f64; 3], f64, u64);
    type UnbuiltPoseTuple<'a> = (ComponentId, &'a str, [f64; 3], [f64; 3], bool);
    let mut out = String::with_capacity(512);
    if let Some(build) = base_out {
        let comp_tuples: Vec<BuiltPoseTuple<'_>> = build
            .components
            .iter()
            .map(|c| {
                (
                    c.id,
                    c.name.as_str(),
                    c.translation_mm,
                    c.rotation_deg,
                    c.volume_mm3,
                    c.geometry_key,
                )
            })
            .collect();
        let payload = (
            "BUILT_V1",
            build.solve_status,
            &build.missing_components,
            comp_tuples,
        );
        match crate::cache::canonical_serde::to_canonical_value(&payload) {
            Ok(v) => crate::cache::write_canonical_json(&v, &mut out),
            Err(err) => out.push_str(&format!(
                "__non_serializable:{err}:{:?}",
                build.solve_status
            )),
        }
    } else {
        let flat = flatten_assembly_for_solve(doc);
        let comp_tuples: Vec<UnbuiltPoseTuple<'_>> = flat
            .components
            .iter()
            .map(|c| {
                (
                    c.id,
                    c.display_name.as_str(),
                    c.translation_mm,
                    c.rotation_deg,
                    c.fixed,
                )
            })
            .collect();
        let payload = ("UNBUILT_V1", comp_tuples);
        match crate::cache::canonical_serde::to_canonical_value(&payload) {
            Ok(v) => crate::cache::write_canonical_json(&v, &mut out),
            Err(err) => out.push_str(&format!("__non_serializable:{err}:{}", doc.name)),
        }
    }
    crate::drawing::sha256_hex(out.as_bytes())
}

fn preview_motion_target_identity(
    doc: &AssemblyDocument,
    base_out: Option<&AssemblyBuildOutput>,
    cfg: &MotionStudyConfig,
) -> (Option<ComponentId>, String) {
    if let Some(build) = base_out {
        if let Ok(idx) = resolve_motion_target_index(doc, build, cfg) {
            if let Some(c) = build.components.get(idx) {
                return (Some(c.id), c.name.clone());
            }
        }
    }
    let flat = flatten_assembly_for_solve(doc);
    if let Some(req_id) = cfg.target_component_id {
        if let Some(c) = flat.components.iter().find(|c| c.id == req_id) {
            return (Some(c.id), c.display_name.clone());
        }
        return (Some(req_id), format!("#{req_id}"));
    }
    let sel = cfg.target_component_selector.trim();
    if !sel.is_empty() {
        let by_id: Vec<&SolvedCompSpec<'_>> = flat
            .components
            .iter()
            .filter(|c| c.id.to_string() == sel)
            .collect();
        if by_id.len() == 1 {
            return (Some(by_id[0].id), by_id[0].display_name.clone());
        }
        let by_name: Vec<&SolvedCompSpec<'_>> = flat
            .components
            .iter()
            .filter(|c| c.display_name == sel)
            .collect();
        if by_name.len() == 1 {
            return (Some(by_name[0].id), by_name[0].display_name.clone());
        }
    }
    (
        cfg.target_component_id,
        cfg.target_component_selector.clone(),
    )
}

fn resolve_motion_target_index(
    doc: &AssemblyDocument,
    base_out: &AssemblyBuildOutput,
    cfg: &MotionStudyConfig,
) -> Result<usize, String> {
    if let Some(req_id) = cfg.target_component_id {
        let matches: Vec<usize> = base_out
            .components
            .iter()
            .enumerate()
            .filter(|(_, c)| c.id == req_id)
            .map(|(idx, _)| idx)
            .collect();
        if matches.len() == 1 {
            return Ok(matches[0]);
        }
        if matches.len() > 1 {
            return Err(format!(
                "Mehrdeutige Komponenten-ID #{req_id} ({} Treffer in aufgebauter Baugruppe).",
                matches.len()
            ));
        }
        if let Some(raw) = doc.components.iter().find(|c| c.id == req_id) {
            if raw.suppressed {
                return Err(format!(
                    "Zielkomponente #{} ('{}') ist unterdrueckt.",
                    raw.id, raw.name
                ));
            }
            return Err(format!(
                "Zielkomponente #{} ('{}') hat keine gueltige B-Rep-Geometrie.",
                raw.id, raw.name
            ));
        }
        return Err(format!(
            "Zielkomponente #{req_id} wurde in der Baugruppe nicht gefunden."
        ));
    }

    let selector = cfg.target_component_selector.trim();
    if selector.is_empty() {
        return Err("Keine Zielkomponente fuer die Bewegungsstudie angegeben.".to_string());
    }

    let check_unique = |label: &str, idxs: Vec<usize>| -> Option<Result<usize, String>> {
        if idxs.is_empty() {
            None
        } else if idxs.len() == 1 {
            Some(Ok(idxs[0]))
        } else {
            let ids: Vec<ComponentId> = idxs
                .iter()
                .filter_map(|&i| base_out.components.get(i).map(|c| c.id))
                .collect();
            Some(Err(format!(
                "Mehrdeutiger {label} '{selector}': {} Treffer (IDs: {ids:?}) — bitte eindeutige ComponentId angeben.",
                idxs.len()
            )))
        }
    };

    // Tier 1: Exact numeric ComponentId
    let id_matches: Vec<usize> = base_out
        .components
        .iter()
        .enumerate()
        .filter(|(_, c)| c.id.to_string() == selector)
        .map(|(i, _)| i)
        .collect();
    if let Some(res) = check_unique("Komponenten-ID", id_matches) {
        return res;
    }

    // Tier 2: Exact display name / leaf path
    let exact_name_matches: Vec<usize> = base_out
        .components
        .iter()
        .enumerate()
        .filter(|(_, c)| c.name == selector)
        .map(|(i, _)| i)
        .collect();
    if let Some(res) = check_unique("Komponentenname", exact_name_matches) {
        return res;
    }

    // Tier 3: Exact part number
    let pn_matches: Vec<usize> = base_out
        .components
        .iter()
        .enumerate()
        .filter(|(_, c)| !c.part_number.is_empty() && c.part_number == selector)
        .map(|(i, _)| i)
        .collect();
    if let Some(res) = check_unique("Teilenummer", pn_matches) {
        return res;
    }

    // Tier 4: Case-insensitive display name
    let needle = selector.to_lowercase();
    let ci_name_matches: Vec<usize> = base_out
        .components
        .iter()
        .enumerate()
        .filter(|(_, c)| c.name.to_lowercase() == needle)
        .map(|(i, _)| i)
        .collect();
    if let Some(res) = check_unique("Komponentenname", ci_name_matches) {
        return res;
    }

    // Tier 5: Case-insensitive flexible sub-assembly leaf tail
    let tail_matches: Vec<usize> = base_out
        .components
        .iter()
        .enumerate()
        .filter(|(_, c)| {
            c.name
                .rsplit(" / ")
                .next()
                .is_some_and(|tail| tail.to_lowercase() == needle)
        })
        .map(|(i, _)| i)
        .collect();
    if let Some(res) = check_unique("Unterbaugruppen-Komponentenname", tail_matches) {
        return res;
    }

    // Distinguish suppressed / missing-B-Rep raw component for actionable diagnostics
    let raw_matches: Vec<&AssemblyComponent> = doc
        .components
        .iter()
        .filter(|c| {
            c.id.to_string() == selector
                || c.name == selector
                || c.name.to_lowercase() == needle
                || (!c.part_number.is_empty() && c.part_number == selector)
        })
        .collect();
    if raw_matches.len() > 1 {
        let ids: Vec<ComponentId> = raw_matches.iter().map(|c| c.id).collect();
        return Err(format!(
            "Mehrdeutiger Komponentenname '{selector}': {} Treffer (IDs: {ids:?}).",
            raw_matches.len()
        ));
    }
    if let Some(raw) = raw_matches.first() {
        if raw.suppressed {
            return Err(format!(
                "Zielkomponente '{}' (ID #{}) ist unterdrueckt.",
                raw.name, raw.id
            ));
        }
        return Err(format!(
            "Zielkomponente '{}' (ID #{}) hat keine gueltige B-Rep-Geometrie.",
            raw.name, raw.id
        ));
    }

    Err(format!(
        "Komponente '{selector}' wurde in der Baugruppe nicht gefunden (oder ist unterdrueckt)."
    ))
}

fn conservative_rotation_radius_mm(
    bbox_min: [f64; 3],
    bbox_max: [f64; 3],
    axis_origin: [f64; 3],
    axis_unit_dir: [f64; 3],
) -> f64 {
    let xs = [bbox_min[0], bbox_max[0]];
    let ys = [bbox_min[1], bbox_max[1]];
    let zs = [bbox_min[2], bbox_max[2]];
    let mut r_max = 0.0_f64;
    for &x in &xs {
        for &y in &ys {
            for &z in &zs {
                let rel = [x - axis_origin[0], y - axis_origin[1], z - axis_origin[2]];
                let proj = v3_dot(rel, axis_unit_dir);
                let perp = [
                    rel[0] - proj * axis_unit_dir[0],
                    rel[1] - proj * axis_unit_dir[1],
                    rel[2] - proj * axis_unit_dir[2],
                ];
                let r = v3_dot(perp, perp).sqrt();
                if r.is_finite() && r > r_max {
                    r_max = r;
                }
            }
        }
    }
    r_max
}

fn is_earlier_in_sweep(cand: f64, current: f64, start_val: f64) -> bool {
    (cand - start_val).abs() < (current - start_val).abs() - 1e-12
}

fn push_unique_reason(list: &mut Vec<String>, msg: String) {
    if !list.iter().any(|existing| existing == &msg) {
        list.push(msg);
    }
}

fn measure_occt_infallible<R>(occt_mutex_wait_ms: &mut f64, f: impl FnOnce() -> R) -> R {
    let prof_before = hainbuch_kernel::occt_mutex_profile();
    let call_t0 = Instant::now();
    let out = f();
    let call_dt_ms = call_t0.elapsed().as_secs_f64() * 1000.0;
    let prof_after = hainbuch_kernel::occt_mutex_profile();
    let delta_wait_ms = prof_after
        .total_wait_ns
        .saturating_sub(prof_before.total_wait_ns) as f64
        / 1_000_000.0;
    *occt_mutex_wait_ms += delta_wait_ms.min(call_dt_ms);
    out
}

fn measure_occt_fallible<R>(
    occt_mutex_wait_ms: &mut f64,
    cancel: Option<&crate::job::CancellationToken>,
    f: impl FnOnce() -> Result<R, KernelError>,
) -> Result<R, KernelError> {
    let prof_before = hainbuch_kernel::occt_mutex_profile();
    let call_t0 = Instant::now();
    let out = f();
    let call_dt_ms = call_t0.elapsed().as_secs_f64() * 1000.0;
    let prof_after = hainbuch_kernel::occt_mutex_profile();
    let delta_wait_ms = prof_after
        .total_wait_ns
        .saturating_sub(prof_before.total_wait_ns) as f64
        / 1_000_000.0;
    let cancelled_during_wait = matches!(&out, Err(e) if e.code == KernelErrorCode::Cancelled)
        || cancel.is_some_and(crate::job::CancellationToken::is_cancelled);
    if cancelled_during_wait {
        // When `OcctScopedLock` aborts mid-wait on cancellation, the C++ wait counter skips the
        // post-lock add; account for the real blocked wait duration cleanly.
        *occt_mutex_wait_ms += call_dt_ms.max(delta_wait_ms).min(call_dt_ms);
    } else {
        *occt_mutex_wait_ms += delta_wait_ms.min(call_dt_ms);
    }
    out
}

fn finalize_motion_timing(
    t0: Instant,
    base_build_ms: f64,
    raw_occt_mutex_wait_ms: f64,
) -> MotionTimingBreakdown {
    let total_elapsed_ms = t0.elapsed().as_secs_f64() * 1000.0;
    let occt_mutex_wait_ms = raw_occt_mutex_wait_ms.clamp(0.0, total_elapsed_ms);
    let compute_ms = (total_elapsed_ms - occt_mutex_wait_ms).max(0.0);
    MotionTimingBreakdown {
        total_elapsed_ms,
        base_build_ms: base_build_ms.min(total_elapsed_ms),
        occt_mutex_wait_ms,
        compute_ms,
    }
}

#[allow(clippy::too_many_arguments)]
fn build_motion_coverage_summary_de(
    status: MotionStudyStatus,
    kind: MotionKind,
    start_val: f64,
    end_val: f64,
    steps: usize,
    valid_frame_count: usize,
    invalid_frame_count: usize,
    adaptive_eval_count: usize,
    certified_interval_count: usize,
    uncertified_interval_count: usize,
    first_collision_detail: Option<&MotionCollisionDetail>,
    unverified_reasons: &[String],
    warnings: &[String],
) -> String {
    let unit = match kind {
        MotionKind::TranslateMm => "mm",
        MotionKind::RotateDeg => "deg",
    };
    match status {
        MotionStudyStatus::VerifiedRange => format!(
            "Konservativ gepruefter Bereich [{start_val:.2}, {end_val:.2}] {unit}: \
             {valid_frame_count} Basis-Frames, {adaptive_eval_count} adaptive Auswertungen, \
             {certified_interval_count} zertifizierte Intervalle (0 unzertifiziert). \
             Geometrische Vorpruefung — keine reale Maschinenfreigabe."
        ),
        MotionStudyStatus::SampledOnly => format!(
            "Nur {valid_frame_count}/{steps} diskrete Stichproben im Bereich \
             [{start_val:.2}, {end_val:.2}] {unit} geprueft — Zwischenraeume zwischen Stichproben \
             wurden NICHT geprueft."
        ),
        MotionStudyStatus::Colliding => {
            if let Some(det) = first_collision_detail {
                if let Some((lo, hi)) = det.interval {
                    format!(
                        "Kollision erkannt bei {:.3} {unit} (Intervall [{lo:.3}, {hi:.3}], \
                         Toleranz {:.4} {unit}) zwischen '{}' und '{}' (Volumen {:.3} mm^3).",
                        det.value,
                        det.interval_tolerance,
                        det.comp_a_name,
                        det.comp_b_name,
                        det.interference_volume_mm3,
                    )
                } else {
                    format!(
                        "Kollision erkannt bei {:.3} {unit} zwischen '{}' und '{}' (Volumen {:.3} mm^3).",
                        det.value, det.comp_a_name, det.comp_b_name, det.interference_volume_mm3,
                    )
                }
            } else {
                "Kollision waehrend der Bewegungsstudie erkannt.".to_string()
            }
        }
        MotionStudyStatus::IncompleteUnverified => {
            let reason = unverified_reasons
                .first()
                .or_else(|| warnings.first())
                .map(String::as_str)
                .unwrap_or("Unvollstaendige Abdeckung");
            format!(
                "Unvollstaendig / nicht verifiziert ({valid_frame_count} gueltige Frames, \
                 {invalid_frame_count} ungueltige Frames, {uncertified_interval_count} \
                 unzertifizierte Intervalle): {reason}"
            )
        }
        MotionStudyStatus::Cancelled => {
            "Bewegungsstudie kooperativ abgebrochen — kein Kollisionsfrei-Nachweis.".to_string()
        }
        MotionStudyStatus::Failed => {
            let reason = unverified_reasons
                .first()
                .or_else(|| warnings.first())
                .map(String::as_str)
                .unwrap_or("Ungueltige Eingabe oder fehlende Geometrie");
            format!("Bewegungsstudie fehlgeschlagen: {reason}")
        }
    }
}

struct MotionEarlyReturn<'a> {
    cfg: &'a MotionStudyConfig,
    component_id: String,
    component_name: String,
    resolved_component_id: Option<ComponentId>,
    target_leaf_path: String,
    request_identity: Option<MotionStudyRequestIdentity>,
    status: MotionStudyStatus,
    warnings: Vec<String>,
    unverified_reasons: Vec<String>,
    t0: Instant,
    base_build_ms: f64,
    occt_mutex_wait_ms: f64,
}

fn make_early_motion_report(args: MotionEarlyReturn<'_>) -> MotionStudyReport {
    let timing = finalize_motion_timing(args.t0, args.base_build_ms, args.occt_mutex_wait_ms);
    let coverage_summary_de = build_motion_coverage_summary_de(
        args.status,
        args.cfg.kind,
        args.cfg.start_val,
        args.cfg.end_val,
        args.cfg.steps,
        0,
        0,
        0,
        0,
        0,
        None,
        &args.unverified_reasons,
        &args.warnings,
    );
    MotionStudyReport {
        component_id: args.component_id,
        component_name: args.component_name,
        kind: args.cfg.kind,
        start_val: args.cfg.start_val,
        end_val: args.cfg.end_val,
        steps: args.cfg.steps,
        frames: Vec::new(),
        any_collision: false,
        first_collision_value: None,
        overall_min_clearance_mm: None,
        elapsed_ms: timing.total_elapsed_ms,
        warnings: args.warnings,
        status: args.status,
        coverage_mode: args.cfg.coverage_mode,
        resolved_component_id: args.resolved_component_id,
        target_leaf_path: args.target_leaf_path,
        request_identity: args.request_identity,
        valid_frame_count: 0,
        invalid_frame_count: 0,
        adaptive_eval_count: 0,
        certified_interval_count: 0,
        uncertified_interval_count: 0,
        first_collision_detail: None,
        coverage_summary_de,
        unverified_reasons: args.unverified_reasons,
        timing,
    }
}

/// Runs a fail-closed, cooperatively cancellable kinematic motion study with explicit provenance
/// identity and optional mathematically conservative Lipschitz interval certification.
pub fn run_motion_study_with_config(
    doc: &AssemblyDocument,
    cfg: &MotionStudyConfig,
    cancel: Option<&crate::job::CancellationToken>,
) -> MotionStudyReport {
    const MAX_MOTION_STEPS: usize = 360;
    let t0 = Instant::now();
    let _occt_cancel_guard =
        cancel.map(|tok| hainbuch_kernel::ScopedOcctCancelGuard::bind(tok.kernel_flag()));
    let is_cancelled = || cancel.is_some_and(crate::job::CancellationToken::is_cancelled);

    let selector_label = if !cfg.target_component_selector.is_empty() {
        cfg.target_component_selector.clone()
    } else if let Some(id) = cfg.target_component_id {
        id.to_string()
    } else {
        String::new()
    };

    let mut warnings = Vec::new();
    let mut unverified_reasons = Vec::new();
    let mut occt_mutex_wait_ms = 0.0_f64;

    if is_cancelled() {
        let msg = "Bewegungsstudie vor Start abgebrochen.".to_string();
        warnings.push(msg.clone());
        unverified_reasons.push(msg);
        return make_early_motion_report(MotionEarlyReturn {
            cfg,
            component_id: selector_label.clone(),
            component_name: String::new(),
            resolved_component_id: cfg.target_component_id,
            target_leaf_path: selector_label,
            request_identity: Some(MotionStudyRequestIdentity::compute(doc, None, cfg)),
            status: MotionStudyStatus::Cancelled,
            warnings,
            unverified_reasons,
            t0,
            base_build_ms: 0.0,
            occt_mutex_wait_ms,
        });
    }

    // 1. Fail-closed parameter validation
    let mut input_errors: Vec<String> = Vec::new();
    if cfg.steps == 0 || cfg.steps > MAX_MOTION_STEPS {
        input_errors.push(format!(
            "Ungueltige Schrittzahl {} (erlaubt: 1..={MAX_MOTION_STEPS}).",
            cfg.steps
        ));
    }
    if !cfg.start_val.is_finite() || !cfg.end_val.is_finite() {
        input_errors.push("Start- und Endwert muessen endlich (finit) sein.".to_string());
    }
    if cfg.axis_origin.iter().any(|v| !v.is_finite()) {
        input_errors.push("Achsenursprung enthaelt nicht-finite Werte.".to_string());
    }
    if cfg.axis_dir.iter().any(|v| !v.is_finite()) || v3_dot(cfg.axis_dir, cfg.axis_dir) <= 1e-12 {
        input_errors
            .push("Bewegungsachse muss ein endlicher Vektor ungleich Null sein.".to_string());
    }
    if !cfg.min_interval_tol.is_finite() || cfg.min_interval_tol <= 0.0 {
        input_errors.push("min_interval_tol muss endlich und > 0 sein.".to_string());
    }
    if !cfg.clearance_safety_margin_mm.is_finite() || cfg.clearance_safety_margin_mm < 0.0 {
        input_errors.push("clearance_safety_margin_mm muss endlich und >= 0 sein.".to_string());
    }
    if !cfg.kinematic_lin_tol_mm.is_finite()
        || cfg.kinematic_lin_tol_mm <= 0.0
        || !cfg.kinematic_ang_tol_deg.is_finite()
        || cfg.kinematic_ang_tol_deg <= 0.0
    {
        input_errors.push("Kinematik-Toleranzen muessen endlich und > 0 sein.".to_string());
    }
    if let Err(err) = doc.validate() {
        input_errors.push(format!("Baugruppen-Validierung fehlgeschlagen: {err}"));
    }

    if !input_errors.is_empty() {
        for e in input_errors {
            warnings.push(e.clone());
            push_unique_reason(&mut unverified_reasons, e);
        }
        return make_early_motion_report(MotionEarlyReturn {
            cfg,
            component_id: selector_label.clone(),
            component_name: String::new(),
            resolved_component_id: cfg.target_component_id,
            target_leaf_path: selector_label,
            request_identity: Some(MotionStudyRequestIdentity::compute(doc, None, cfg)),
            status: MotionStudyStatus::Failed,
            warnings,
            unverified_reasons,
            t0,
            base_build_ms: 0.0,
            occt_mutex_wait_ms,
        });
    }

    // 2. Build baseline solved assembly once (non-exploded)
    let mut base_doc = doc.clone();
    base_doc.exploded_factor = 0.0;
    let base_t0 = Instant::now();
    let base_out =
        measure_occt_infallible(&mut occt_mutex_wait_ms, || base_doc.solve_and_build(0.4));
    let base_build_ms = base_t0.elapsed().as_secs_f64() * 1000.0;

    if is_cancelled() {
        let msg = "Bewegungsstudie waehrend Basis-Neuaufbau abgebrochen.".to_string();
        warnings.push(msg.clone());
        push_unique_reason(&mut unverified_reasons, msg);
        return make_early_motion_report(MotionEarlyReturn {
            cfg,
            component_id: selector_label.clone(),
            component_name: String::new(),
            resolved_component_id: cfg.target_component_id,
            target_leaf_path: selector_label,
            request_identity: Some(MotionStudyRequestIdentity::compute(
                doc,
                Some(&base_out),
                cfg,
            )),
            status: MotionStudyStatus::Cancelled,
            warnings,
            unverified_reasons,
            t0,
            base_build_ms,
            occt_mutex_wait_ms,
        });
    }

    let request_identity = Some(MotionStudyRequestIdentity::compute(
        doc,
        Some(&base_out),
        cfg,
    ));

    if base_out.solve_status == AssemblySolveStatus::Inconsistent {
        let msg =
            "Basis-Baugruppe ist geometrisch inkonsistent (Verknuepfungskonflikt).".to_string();
        warnings.push(msg.clone());
        push_unique_reason(&mut unverified_reasons, msg);
        return make_early_motion_report(MotionEarlyReturn {
            cfg,
            component_id: selector_label.clone(),
            component_name: String::new(),
            resolved_component_id: cfg.target_component_id,
            target_leaf_path: selector_label,
            request_identity,
            status: MotionStudyStatus::Failed,
            warnings,
            unverified_reasons,
            t0,
            base_build_ms,
            occt_mutex_wait_ms,
        });
    }

    // 3. Unambiguous target resolution (fails closed on missing, suppressed, no-B-Rep, or duplicate names)
    let target_idx = match resolve_motion_target_index(doc, &base_out, cfg) {
        Ok(idx) => idx,
        Err(reason) => {
            warnings.push(reason.clone());
            push_unique_reason(&mut unverified_reasons, reason);
            return make_early_motion_report(MotionEarlyReturn {
                cfg,
                component_id: selector_label.clone(),
                component_name: String::new(),
                resolved_component_id: cfg.target_component_id,
                target_leaf_path: selector_label,
                request_identity,
                status: MotionStudyStatus::Failed,
                warnings,
                unverified_reasons,
                t0,
                base_build_ms,
                occt_mutex_wait_ms,
            });
        }
    };

    let (Some(target_comp_render), Some(target_part_built)) = (
        base_out.components.get(target_idx),
        base_out.component_parts.get(target_idx),
    ) else {
        let msg = "Keine B-Rep-Geometrie fuer Zielkomponente verfuegbar.".to_string();
        warnings.push(msg.clone());
        push_unique_reason(&mut unverified_reasons, msg);
        return make_early_motion_report(MotionEarlyReturn {
            cfg,
            component_id: selector_label.clone(),
            component_name: base_out
                .components
                .get(target_idx)
                .map(|c| c.name.clone())
                .unwrap_or_default(),
            resolved_component_id: base_out.components.get(target_idx).map(|c| c.id),
            target_leaf_path: base_out
                .components
                .get(target_idx)
                .map(|c| c.name.clone())
                .unwrap_or(selector_label),
            request_identity,
            status: MotionStudyStatus::Failed,
            warnings,
            unverified_reasons,
            t0,
            base_build_ms,
            occt_mutex_wait_ms,
        });
    };

    let comp_name = target_comp_render.name.clone();
    let target_comp_id = target_comp_render.id;
    let target_leaf_path = comp_name.clone();
    let base_solid = &target_part_built.solid;
    let target_base_mp =
        measure_occt_infallible(&mut occt_mutex_wait_ms, || base_solid.mass_properties());
    if !target_base_mp.volume_mm3.is_finite() || target_base_mp.volume_mm3 <= 1e-9 {
        let msg = format!(
            "Zielkomponente '#{target_comp_id} {comp_name}' besitzt keinen gueltigen Volumenkoerper (Volumen={:.3} mm^3).",
            target_base_mp.volume_mm3
        );
        warnings.push(msg.clone());
        push_unique_reason(&mut unverified_reasons, msg);
        return make_early_motion_report(MotionEarlyReturn {
            cfg,
            component_id: selector_label,
            component_name: comp_name,
            resolved_component_id: Some(target_comp_id),
            target_leaf_path,
            request_identity,
            status: MotionStudyStatus::Failed,
            warnings,
            unverified_reasons,
            t0,
            base_build_ms,
            occt_mutex_wait_ms,
        });
    }

    if !base_out.missing_components.is_empty() {
        let msg = format!(
            "Basis-Baugruppe unvollstaendig ({} Komponente(n) ohne gueltige B-Rep-Geometrie: {}).",
            base_out.missing_components.len(),
            base_out.missing_components.join("; ")
        );
        warnings.push(msg.clone());
        push_unique_reason(&mut unverified_reasons, msg);
    }

    let dir = v3_norm(cfg.axis_dir);
    let flattened_motion = flatten_assembly_for_solve(&base_doc);
    let flat_motion_mates: Vec<&AssemblyMate> =
        flattened_motion.mates.iter().map(|(_, m)| m).collect();

    let comp_id_to_idx: HashMap<ComponentId, usize> = base_out
        .components
        .iter()
        .enumerate()
        .map(|(i, c)| (c.id, i))
        .collect();
    let comp_fixed_map: HashMap<ComponentId, bool> = flattened_motion
        .components
        .iter()
        .map(|c| (c.id, c.fixed))
        .collect();

    // 4. Enforce Fix-mate integrity
    let target_is_fixed = *comp_fixed_map.get(&target_comp_id).unwrap_or(&false);
    if target_is_fixed {
        if !cfg.allow_fixed_target {
            let msg = format!(
                "Fix-Verletzung: Zielkomponente '#{target_comp_id} {comp_name}' ist fixiert (fixed=true) und darf ohne explizite Freikoerper-Vorschau nicht bewegt werden."
            );
            warnings.push(msg.clone());
            push_unique_reason(&mut unverified_reasons, msg);
            return make_early_motion_report(MotionEarlyReturn {
                cfg,
                component_id: selector_label,
                component_name: comp_name,
                resolved_component_id: Some(target_comp_id),
                target_leaf_path,
                request_identity,
                status: MotionStudyStatus::IncompleteUnverified,
                warnings,
                unverified_reasons,
                t0,
                base_build_ms,
                occt_mutex_wait_ms,
            });
        }
        let msg = format!(
            "Freikoerper-Vorschau: Zielkomponente '#{target_comp_id} {comp_name}' ist fixiert (fixed=true) — Fixierung wurde uebersteuert (kein verifizierter Bereich)."
        );
        warnings.push(msg.clone());
        push_unique_reason(&mut unverified_reasons, msg);
    }

    // 5. Discover GearRatio-coupled followers & non-gear LM kinematic followers
    struct CoupledGearFollower {
        comp_idx: usize,
        comp_id: ComponentId,
        world_origin: [f64; 3],
        world_axis: [f64; 3],
        driver_local_axis: [f64; 3],
        total_ratio: f64,
    }
    let mut coupled_gears: Vec<CoupledGearFollower> = Vec::new();
    if cfg.kind == MotionKind::RotateDeg {
        let mut visited_ids: HashSet<ComponentId> = HashSet::new();
        visited_ids.insert(target_comp_id);
        type GearBfsNode = (ComponentId, [f64; 3], Option<[f64; 3]>, f64);
        let mut q_bfs: VecDeque<GearBfsNode> = VecDeque::new();
        q_bfs.push_back((target_comp_id, [0.0; 3], None, 1.0));
        while let Some((cur_id, root_local_ax, prev_in_ax_opt, cur_ratio)) = q_bfs.pop_front() {
            for &mate in &flat_motion_mates {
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
                let (driver_ax, align_sign) = if cur_id == target_comp_id {
                    (cur_local_ax, 1.0)
                } else {
                    let sign = prev_in_ax_opt
                        .map(|prev_ax| {
                            if v3_dot(prev_ax, cur_local_ax) < 0.0 {
                                -1.0
                            } else {
                                1.0
                            }
                        })
                        .unwrap_or(1.0);
                    (root_local_ax, sign)
                };
                let Some(nbr_comp) = base_out.components.get(nbr_idx) else {
                    continue;
                };
                let q_nbr0 = Quat::from_euler_xyz_deg(nbr_comp.rotation_deg);
                let world_origin = v3_add(
                    nbr_comp.translation_mm,
                    q_nbr0.rot_vec(nbr_anchor.origin_mm),
                );
                let world_axis = v3_norm(q_nbr0.rot_vec(nbr_anchor.axis));
                let nbr_in_local_ax = v3_norm(nbr_anchor.axis);
                let next_ratio = cur_ratio * edge_ratio * align_sign;
                coupled_gears.push(CoupledGearFollower {
                    comp_idx: nbr_idx,
                    comp_id: nbr_id,
                    world_origin,
                    world_axis,
                    driver_local_axis: driver_ax,
                    total_ratio: next_ratio,
                });
                q_bfs.push_back((nbr_id, driver_ax, Some(nbr_in_local_ax), next_ratio));
            }
        }
    }

    let mut driver_and_gear_ids: HashSet<ComponentId> = HashSet::new();
    driver_and_gear_ids.insert(target_comp_id);
    for g in &coupled_gears {
        driver_and_gear_ids.insert(g.comp_id);
    }

    let mut moving_comp_ids: HashSet<ComponentId> = driver_and_gear_ids.clone();
    let mut kinematic_follower_ids: Vec<ComponentId> = Vec::new();
    {
        let mut kin_visited: HashSet<ComponentId> = moving_comp_ids.clone();
        let mut q_kin: VecDeque<ComponentId> = moving_comp_ids.iter().copied().collect();
        while let Some(cur_id) = q_kin.pop_front() {
            for &mate in &flat_motion_mates {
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
    let kinematic_mates: Vec<&AssemblyMate> = flat_motion_mates
        .iter()
        .copied()
        .filter(|m| {
            !m.suppressed
                && !matches!(m.kind, MateKind::GearRatio { .. })
                && active_comp_set.contains(&m.comp_a)
                && active_comp_set.contains(&m.comp_b)
                && (kinematic_follower_set.contains(&m.comp_a)
                    || kinematic_follower_set.contains(&m.comp_b))
        })
        .collect();

    // Non-gear mates constraining the driver / coupled gears against stationary parts (plus ALL
    // LimitDistance mates involving any moving body) — checked at every frame so violations fail closed!
    let direct_limit_and_constraint_mates: Vec<&AssemblyMate> = flat_motion_mates
        .iter()
        .copied()
        .filter(|m| {
            if m.suppressed
                || matches!(m.kind, MateKind::GearRatio { .. })
                || !active_comp_set.contains(&m.comp_a)
                || !active_comp_set.contains(&m.comp_b)
            {
                return false;
            }
            let a_mov = moving_comp_ids.contains(&m.comp_a);
            let b_mov = moving_comp_ids.contains(&m.comp_b);
            if !a_mov && !b_mov {
                return false;
            }
            if matches!(m.kind, MateKind::LimitDistance { .. }) {
                return true;
            }
            // Mates involving kinematic followers are checked via LM residual.
            if kinematic_follower_set.contains(&m.comp_a)
                || kinematic_follower_set.contains(&m.comp_b)
            {
                return false;
            }
            // Moving <-> stationary mates must hold at every frame.
            a_mov != b_mov
        })
        .collect();

    // Non-gear mates between driver and coupled gear followers (e.g. a Revolute mate anchored on the
    // driver instead of a stationary housing): warn & block `VerifiedRange` if residual rises.
    let driver_gear_cross_mates: Vec<&AssemblyMate> = flat_motion_mates
        .iter()
        .copied()
        .filter(|m| {
            !m.suppressed
                && !matches!(
                    m.kind,
                    MateKind::GearRatio { .. } | MateKind::LimitDistance { .. }
                )
                && driver_and_gear_ids.contains(&m.comp_a)
                && driver_and_gear_ids.contains(&m.comp_b)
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

    // Precompute static component bounding boxes & baseline static-vs-static collisions
    let n_parts = base_out
        .component_parts
        .len()
        .min(base_out.components.len());
    let mut static_bboxes: Vec<([f64; 3], [f64; 3])> = Vec::with_capacity(n_parts);
    for (idx, p) in base_out.component_parts.iter().take(n_parts).enumerate() {
        if idx == target_idx {
            static_bboxes.push((target_base_mp.bbox_min, target_base_mp.bbox_max));
        } else {
            let mp = measure_occt_infallible(&mut occt_mutex_wait_ms, || p.solid.mass_properties());
            static_bboxes.push((mp.bbox_min, mp.bbox_max));
        }
    }

    let mut static_collisions: Vec<MotionCollisionDetail> = Vec::new();
    let mut static_min_clearance: Option<f64> = None;
    let mut static_min_pair: Option<(String, String)> = None;
    let mut static_min_pts: Option<([f64; 3], [f64; 3])> = None;
    for col in &base_out.collisions {
        if moving_comp_ids.contains(&col.comp_a_id) || moving_comp_ids.contains(&col.comp_b_id) {
            continue;
        }
        if col.report.interferes {
            static_collisions.push(MotionCollisionDetail {
                value: cfg.start_val,
                interval: None,
                comp_a_id: col.comp_a_id,
                comp_a_name: col.comp_a_name.clone(),
                comp_b_id: col.comp_b_id,
                comp_b_name: col.comp_b_name.clone(),
                min_distance_mm: col.report.min_distance_mm,
                interference_volume_mm3: col.report.interference_volume_mm3,
                point_a_mm: col.report.point_a,
                point_b_mm: col.report.point_b,
                interval_tolerance: 0.0,
            });
        } else if col.report.min_distance_mm.is_finite() {
            let better = static_min_clearance.is_none_or(|prev| col.report.min_distance_mm < prev);
            if better {
                static_min_clearance = Some(col.report.min_distance_mm);
                static_min_pair = Some((col.comp_a_name.clone(), col.comp_b_name.clone()));
                static_min_pts = Some((col.report.point_a, col.report.point_b));
            }
        }
    }

    // 6. Compute exact conservative Lipschitz displacement bounds L_i (mm per sweep unit)
    let q_driver0 = Quat::from_euler_xyz_deg(target_comp_render.rotation_deg);
    let mut lipschitz_bounds: Vec<f64> = vec![0.0_f64; n_parts];
    let mut lipschitz_uncertifiable_reason: Option<String> = None;

    if target_idx < n_parts {
        lipschitz_bounds[target_idx] = match cfg.kind {
            MotionKind::TranslateMm => 1.0,
            MotionKind::RotateDeg => {
                let (bmin, bmax) = static_bboxes[target_idx];
                let r_max = conservative_rotation_radius_mm(bmin, bmax, cfg.axis_origin, dir);
                r_max * (std::f64::consts::PI / 180.0)
            }
        };
    }

    for g in &coupled_gears {
        if g.comp_idx >= n_parts {
            continue;
        }
        let w_shaft = v3_norm(q_driver0.rot_vec(g.driver_local_axis));
        if v3_dot(dir, w_shaft).abs() < 1.0 - 1e-6 {
            lipschitz_uncertifiable_reason = Some(format!(
                "Schraege Antriebsachse fuer gekoppeltes Zahnrad '#{}': keine lineare Lipschitz-Schranke fuer kontinuierliche Intervall-Zertifizierung.",
                g.comp_id
            ));
        } else {
            let (bmin, bmax) = static_bboxes[g.comp_idx];
            let r_max_g = conservative_rotation_radius_mm(bmin, bmax, g.world_origin, g.world_axis);
            lipschitz_bounds[g.comp_idx] =
                r_max_g * g.total_ratio.abs() * (std::f64::consts::PI / 180.0);
        }
    }

    if !kinematic_follower_ids.is_empty() {
        lipschitz_uncertifiable_reason = Some(
            "Kinematik-Folgeteile (LM-Solver) besitzen zwischen Stichproben keine analytische Lipschitz-Schranke — kontinuierliche Intervall-Zertifizierung nicht moeglich."
                .to_string(),
        );
    }

    let moving_indices: HashSet<usize> = moving_comp_ids
        .iter()
        .filter_map(|cid| comp_id_to_idx.get(cid).copied())
        .filter(|&idx| idx < n_parts)
        .collect();

    struct EvaluatedSample {
        frame: MotionFrameResult,
        first_collision: Option<MotionCollisionDetail>,
        pair_clearances: HashMap<(usize, usize), f64>,
        underdetermined_follower_dofs: usize,
        cross_mate_warnings: Vec<String>,
    }

    enum SampleOutcome {
        Cancelled,
        Evaluated(Box<EvaluatedSample>),
    }

    let base_driver_pose = base_poses.get(&target_comp_id).copied().unwrap_or(Pose3D {
        t: [0.0; 3],
        q: Quat::IDENTITY,
    });

    let eval_sample = |value: f64,
                       step_index: usize,
                       kin_seed: &mut Vec<Pose3D>,
                       wait_ms_acc: &mut f64|
     -> SampleOutcome {
        if is_cancelled() {
            return SampleOutcome::Cancelled;
        }
        let make_invalid_frame = |reason: String,
                                  lin_res: Option<f64>,
                                  ang_res: Option<f64>,
                                  t_pose: [f64; 3],
                                  r_pose: [f64; 3],
                                  f_poses: Vec<(ComponentId, [f64; 3], [f64; 3])>|
         -> SampleOutcome {
            SampleOutcome::Evaluated(Box::new(EvaluatedSample {
                frame: MotionFrameResult {
                    step_index,
                    value,
                    has_collision: false,
                    collision_count: 0,
                    max_interference_volume_mm3: 0.0,
                    min_clearance_mm: None,
                    colliding_pairs: Vec::new(),
                    valid: false,
                    invalid_reason: Some(reason),
                    kinematic_lin_residual_mm: lin_res,
                    kinematic_ang_residual_deg: ang_res,
                    target_pose_translation_mm: t_pose,
                    target_pose_rotation_deg: r_pose,
                    follower_poses: f_poses,
                    min_clearance_pair: None,
                    min_clearance_points_mm: None,
                },
                first_collision: None,
                pair_clearances: HashMap::new(),
                underdetermined_follower_dofs: 0,
                cross_mate_warnings: Vec::new(),
            }))
        };

        let zero_disp = value.abs() < 1e-12;
        let (swept_res, driver_step_pose, target_t_out, target_r_out) = match cfg.kind {
            MotionKind::TranslateMm => {
                let delta = [dir[0] * value, dir[1] * value, dir[2] * value];
                let step_pose = Pose3D {
                    t: v3_add(base_driver_pose.t, delta),
                    q: base_driver_pose.q,
                };
                let (t_out, r_out) = if zero_disp {
                    (
                        target_comp_render.translation_mm,
                        target_comp_render.rotation_deg,
                    )
                } else {
                    (step_pose.t, target_comp_render.rotation_deg)
                };
                let res = if is_zero_vec3(delta) {
                    measure_occt_fallible(wait_ms_acc, cancel, || base_solid.deep_copy())
                } else {
                    measure_occt_fallible(wait_ms_acc, cancel, || {
                        base_solid.transformed(delta, [0.0; 3])
                    })
                };
                (res, step_pose, t_out, r_out)
            }
            MotionKind::RotateDeg => {
                if value.abs() < 1e-9 {
                    let res = measure_occt_fallible(wait_ms_acc, cancel, || base_solid.deep_copy());
                    (
                        res,
                        base_driver_pose,
                        target_comp_render.translation_mm,
                        target_comp_render.rotation_deg,
                    )
                } else {
                    let rad = value.to_radians();
                    let q_rot = Quat::from_rotvec([dir[0] * rad, dir[1] * rad, dir[2] * rad]);
                    let euler = q_rot.to_euler_xyz_deg();
                    let t = v3_sub(cfg.axis_origin, q_rot.rot_vec(cfg.axis_origin));
                    let step_pose = Pose3D {
                        t: v3_add(t, q_rot.rot_vec(base_driver_pose.t)),
                        q: q_rot.mul(base_driver_pose.q).normalized(),
                    };
                    let res = measure_occt_fallible(wait_ms_acc, cancel, || {
                        base_solid.transformed(t, euler)
                    });
                    (res, step_pose, step_pose.t, step_pose.q.to_euler_xyz_deg())
                }
            }
        };

        let swept_solid = match swept_res {
            Ok(s) => s,
            Err(e) => {
                if e.code == KernelErrorCode::Cancelled || is_cancelled() {
                    return SampleOutcome::Cancelled;
                }
                return make_invalid_frame(
                    format!(
                        "Schritt {step_index} (Wert={value:.3}): Zielkomponenten-Transformation fehlgeschlagen ({e})"
                    ),
                    None,
                    None,
                    target_t_out,
                    target_r_out,
                    Vec::new(),
                );
            }
        };
        if is_cancelled() {
            return SampleOutcome::Cancelled;
        }
        let swept_mp = measure_occt_infallible(wait_ms_acc, || swept_solid.mass_properties());

        type MovingSolidEntry = (BrepSolid, ([f64; 3], [f64; 3]), String, ComponentId);
        let mut moving_map: HashMap<usize, MovingSolidEntry> =
            HashMap::with_capacity(1 + coupled_gears.len() + kinematic_follower_ids.len());
        moving_map.insert(
            target_idx,
            (
                swept_solid,
                (swept_mp.bbox_min, swept_mp.bbox_max),
                comp_name.clone(),
                target_comp_id,
            ),
        );

        let mut all_poses_step = base_poses.clone();
        all_poses_step.insert(target_comp_id, driver_step_pose);
        let mut follower_poses_out: Vec<(ComponentId, [f64; 3], [f64; 3])> = Vec::new();

        // Coupled GearRatio followers
        if cfg.kind == MotionKind::RotateDeg && !coupled_gears.is_empty() {
            let rad_total = value.to_radians();
            let n_sub = ((rad_total.abs() / std::f64::consts::FRAC_PI_4).ceil() as usize).max(1);
            for g in &coupled_gears {
                if is_cancelled() {
                    return SampleOutcome::Cancelled;
                }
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
                let (Some(g_part), Some(g_comp_render)) = (
                    base_out.component_parts.get(g.comp_idx),
                    base_out.components.get(g.comp_idx),
                ) else {
                    return make_invalid_frame(
                        format!(
                            "Schritt {step_index} (Wert={value:.3}): Gekoppeltes Zahnrad #{} nicht im B-Rep-Aufbau vorhanden.",
                            g.comp_id
                        ),
                        None,
                        None,
                        target_t_out,
                        target_r_out,
                        follower_poses_out,
                    );
                };
                let g_base = &g_part.solid;
                let g_pose0 = base_poses.get(&g.comp_id).copied().unwrap_or(Pose3D {
                    t: [0.0; 3],
                    q: Quat::IDENTITY,
                });
                let (g_res, g_step_pose, gt_out, gr_out) = if theta_g.abs() < 1e-9 {
                    let res = measure_occt_fallible(wait_ms_acc, cancel, || g_base.deep_copy());
                    (
                        res,
                        g_pose0,
                        g_comp_render.translation_mm,
                        g_comp_render.rotation_deg,
                    )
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
                    let res = measure_occt_fallible(wait_ms_acc, cancel, || {
                        g_base.transformed(t_g, euler_g)
                    });
                    (res, step_pose, step_pose.t, step_pose.q.to_euler_xyz_deg())
                };
                all_poses_step.insert(g.comp_id, g_step_pose);
                follower_poses_out.push((g.comp_id, gt_out, gr_out));
                match g_res {
                    Ok(g_solid) => {
                        let g_mp =
                            measure_occt_infallible(wait_ms_acc, || g_solid.mass_properties());
                        moving_map.insert(
                            g.comp_idx,
                            (
                                g_solid,
                                (g_mp.bbox_min, g_mp.bbox_max),
                                g_part.name.clone(),
                                g.comp_id,
                            ),
                        );
                    }
                    Err(e) => {
                        if e.code == KernelErrorCode::Cancelled || is_cancelled() {
                            return SampleOutcome::Cancelled;
                        }
                        // Fail closed: NEVER fall back to stale static solid!
                        return make_invalid_frame(
                            format!(
                                "Schritt {step_index} (Wert={value:.3}): Gekoppeltes Zahnrad '{}' Transformation fehlgeschlagen ({e})",
                                g_part.name
                            ),
                            None,
                            None,
                            target_t_out,
                            target_r_out,
                            follower_poses_out,
                        );
                    }
                }
            }
        }

        // Solve non-gear LM kinematic followers
        let mut kin_lin_res_opt: Option<f64> = None;
        let mut kin_ang_res_opt: Option<f64> = None;
        let mut underdetermined_dofs = 0usize;
        if !kinematic_follower_ids.is_empty() && !kinematic_mates.is_empty() {
            let (solved_kin, lin_res_mm, ang_res_deg, free_dofs) =
                solve_kinematic_poses_lm_with_dof(
                    &kinematic_mates,
                    &all_poses_step,
                    &kinematic_follower_ids,
                    kin_seed,
                );
            kin_lin_res_opt = Some(lin_res_mm);
            kin_ang_res_opt = Some(ang_res_deg);
            underdetermined_dofs = free_dofs;

            let poses_finite = solved_kin.iter().all(|p| {
                p.t.iter().all(|v| v.is_finite())
                    && p.q.w.is_finite()
                    && p.q.x.is_finite()
                    && p.q.y.is_finite()
                    && p.q.z.is_finite()
            });
            if !poses_finite
                || !lin_res_mm.is_finite()
                || !ang_res_deg.is_finite()
                || lin_res_mm > cfg.kinematic_lin_tol_mm
                || ang_res_deg > cfg.kinematic_ang_tol_deg
            {
                // Fail closed: DO NOT evaluate collisions against stale or violated follower poses!
                return make_invalid_frame(
                    format!(
                        "Schritt {step_index} (Wert={value:.3}): Kinematik-Verknuepfungen nicht erfuellt (lin={lin_res_mm:.3} mm > {:.3} mm oder ang={ang_res_deg:.3} deg > {:.3} deg).",
                        cfg.kinematic_lin_tol_mm, cfg.kinematic_ang_tol_deg
                    ),
                    Some(lin_res_mm),
                    Some(ang_res_deg),
                    target_t_out,
                    target_r_out,
                    follower_poses_out,
                );
            }

            *kin_seed = solved_kin.clone();
            for (k, &fid) in kinematic_follower_ids.iter().enumerate() {
                if is_cancelled() {
                    return SampleOutcome::Cancelled;
                }
                let Some(&f_idx) = comp_id_to_idx.get(&fid) else {
                    continue;
                };
                let (Some(f_part), Some(f_comp_render), Some(&p_step)) = (
                    base_out.component_parts.get(f_idx),
                    base_out.components.get(f_idx),
                    solved_kin.get(k),
                ) else {
                    return make_invalid_frame(
                        format!(
                            "Schritt {step_index} (Wert={value:.3}): Kinematik-Folgeteil #{fid} fehlt im B-Rep-Aufbau."
                        ),
                        kin_lin_res_opt,
                        kin_ang_res_opt,
                        target_t_out,
                        target_r_out,
                        follower_poses_out,
                    );
                };
                let p_base = base_poses.get(&fid).copied().unwrap_or(Pose3D {
                    t: [0.0; 3],
                    q: Quat::IDENTITY,
                });
                let delta_q = p_step.q.mul(p_base.q.conjugate()).normalized();
                let delta_t = v3_sub(p_step.t, delta_q.rot_vec(p_base.t));
                let delta_euler = delta_q.to_euler_xyz_deg();
                let (ft_out, fr_out) = if is_zero_vec3(delta_t) && is_zero_vec3(delta_euler) {
                    (f_comp_render.translation_mm, f_comp_render.rotation_deg)
                } else {
                    (p_step.t, p_step.q.to_euler_xyz_deg())
                };
                all_poses_step.insert(fid, p_step);
                follower_poses_out.push((fid, ft_out, fr_out));

                let f_base_solid = &f_part.solid;
                let f_res = if is_zero_vec3(delta_t) && is_zero_vec3(delta_euler) {
                    measure_occt_fallible(wait_ms_acc, cancel, || f_base_solid.deep_copy())
                } else {
                    measure_occt_fallible(wait_ms_acc, cancel, || {
                        f_base_solid.transformed(delta_t, delta_euler)
                    })
                };
                match f_res {
                    Ok(f_solid) => {
                        let f_mp =
                            measure_occt_infallible(wait_ms_acc, || f_solid.mass_properties());
                        moving_map.insert(
                            f_idx,
                            (
                                f_solid,
                                (f_mp.bbox_min, f_mp.bbox_max),
                                f_part.name.clone(),
                                fid,
                            ),
                        );
                    }
                    Err(e) => {
                        if e.code == KernelErrorCode::Cancelled || is_cancelled() {
                            return SampleOutcome::Cancelled;
                        }
                        // Fail closed: NEVER fall back to stale static solid!
                        return make_invalid_frame(
                            format!(
                                "Schritt {step_index} (Wert={value:.3}): Kinematik-Folgeteil '{}' Transformation fehlgeschlagen ({e})",
                                f_part.name
                            ),
                            kin_lin_res_opt,
                            kin_ang_res_opt,
                            target_t_out,
                            target_r_out,
                            follower_poses_out,
                        );
                    }
                }
            }
        }

        // Verify direct LimitDistance & moving-vs-stationary mates at solved step poses!
        let mut mate_buf = MateResidualBuf::with_capacity(8);
        let limit_lin_tol_mm = 1e-3_f64.min(cfg.kinematic_lin_tol_mm);
        for &mate in &direct_limit_and_constraint_mates {
            let (Some(&pa_pose), Some(&pb_pose)) = (
                all_poses_step.get(&mate.comp_a),
                all_poses_step.get(&mate.comp_b),
            ) else {
                continue;
            };
            mate_buf.clear();
            eval_single_mate_residuals(mate, pa_pose, pb_pose, 50.0, None, &mut mate_buf);
            let (m_lin_mm, m_ang_deg, m_non_finite) =
                summarize_mate_span(&mate_buf.raw, &mate_buf.is_ang, 0, mate_buf.raw.len());
            let is_limit = matches!(mate.kind, MateKind::LimitDistance { .. });
            let eff_lin_tol = if is_limit {
                limit_lin_tol_mm
            } else {
                cfg.kinematic_lin_tol_mm
            };
            if m_non_finite || m_lin_mm > eff_lin_tol || m_ang_deg > cfg.kinematic_ang_tol_deg {
                let kind_lbl = if is_limit {
                    "LimitDistance-Verletzung"
                } else {
                    "Verknuepfungsverletzung"
                };
                return make_invalid_frame(
                    format!(
                        "Schritt {step_index} (Wert={value:.3}): {kind_lbl} in '{}' (Mate #{}) — lin={m_lin_mm:.3} mm, ang={m_ang_deg:.3} deg.",
                        mate.name, mate.id
                    ),
                    Some(kin_lin_res_opt.map_or(m_lin_mm, |prev| prev.max(m_lin_mm))),
                    Some(kin_ang_res_opt.map_or(m_ang_deg, |prev| prev.max(m_ang_deg))),
                    target_t_out,
                    target_r_out,
                    follower_poses_out,
                );
            }
        }

        // Check cross-mates between driver and coupled gear followers (block VerifiedRange if mismatched)
        let mut cross_mate_warnings = Vec::new();
        for &mate in &driver_gear_cross_mates {
            let (Some(&pa_pose), Some(&pb_pose)) = (
                all_poses_step.get(&mate.comp_a),
                all_poses_step.get(&mate.comp_b),
            ) else {
                continue;
            };
            mate_buf.clear();
            eval_single_mate_residuals(mate, pa_pose, pb_pose, 50.0, None, &mut mate_buf);
            let (m_lin_mm, m_ang_deg, m_non_finite) =
                summarize_mate_span(&mate_buf.raw, &mate_buf.is_ang, 0, mate_buf.raw.len());
            if m_non_finite
                || m_lin_mm > cfg.kinematic_lin_tol_mm
                || m_ang_deg > cfg.kinematic_ang_tol_deg
            {
                cross_mate_warnings.push(format!(
                    "Zahnrad-Koppelverknuepfung '{}' (Mate #{}) weicht bei Wert={value:.3} ab (lin={m_lin_mm:.2} mm, ang={m_ang_deg:.2} deg).",
                    mate.name, mate.id
                ));
            }
        }

        // Verify EVERY expected moving component was actually transformed (no stale static fallback!)
        for &mov_idx in &moving_indices {
            if !moving_map.contains_key(&mov_idx) {
                let nm = base_out
                    .components
                    .get(mov_idx)
                    .map(|c| c.name.as_str())
                    .unwrap_or("?");
                return make_invalid_frame(
                    format!(
                        "Schritt {step_index} (Wert={value:.3}): Bewegte Komponente '{nm}' fehlt nach Transformation (kein statischer Rueckfall erlaubt)."
                    ),
                    kin_lin_res_opt,
                    kin_ang_res_opt,
                    target_t_out,
                    target_r_out,
                    follower_poses_out,
                );
            }
        }

        follower_poses_out.sort_by_key(|(cid, _, _)| *cid);

        // Pairwise collision & conservative clearance evaluation
        let mut frame_collisions: Vec<(String, String)> = static_collisions
            .iter()
            .map(|c| (c.comp_a_name.clone(), c.comp_b_name.clone()))
            .collect();
        let mut max_vol: f64 = static_collisions
            .iter()
            .map(|c| c.interference_volume_mm3)
            .fold(0.0_f64, f64::max);
        let mut frame_first_collision: Option<MotionCollisionDetail> =
            static_collisions.first().cloned().map(|mut det| {
                det.value = value;
                det
            });
        let mut frame_min_clearance = static_min_clearance;
        let mut frame_min_pair = static_min_pair.clone();
        let mut frame_min_pts = static_min_pts;
        let mut pair_clearances: HashMap<(usize, usize), f64> = HashMap::new();

        for i in 0..n_parts {
            for j in (i + 1)..n_parts {
                if is_cancelled() {
                    return SampleOutcome::Cancelled;
                }
                let i_mov = moving_map.contains_key(&i);
                let j_mov = moving_map.contains_key(&j);
                if !i_mov && !j_mov {
                    continue;
                }
                let (solid_i, (bi_min, bi_max), name_i, id_i) =
                    if let Some((s, bb, nm, cid)) = moving_map.get(&i) {
                        (s, *bb, nm.as_str(), *cid)
                    } else if let (Some(p), Some(c), Some(&bb)) = (
                        base_out.component_parts.get(i),
                        base_out.components.get(i),
                        static_bboxes.get(i),
                    ) {
                        (&p.solid, bb, p.name.as_str(), c.id)
                    } else {
                        continue;
                    };
                let (solid_j, (bj_min, bj_max), name_j, id_j) =
                    if let Some((s, bb, nm, cid)) = moving_map.get(&j) {
                        (s, *bb, nm.as_str(), *cid)
                    } else if let (Some(p), Some(c), Some(&bb)) = (
                        base_out.component_parts.get(j),
                        base_out.components.get(j),
                        static_bboxes.get(j),
                    ) {
                        (&p.solid, bb, p.name.as_str(), c.id)
                    } else {
                        continue;
                    };

                let (aabb_dist, aabb_pa, aabb_pb) =
                    aabb_closest_points(bi_min, bi_max, bj_min, bj_max);

                let rep = if aabb_dist <= INTERFERENCE_AABB_EPS_MM {
                    measure_occt_infallible(wait_ms_acc, || solid_i.check_collision(solid_j))
                } else if should_prune_exact_distance(aabb_dist, frame_min_clearance) {
                    CollisionReport {
                        min_distance_mm: aabb_dist,
                        interferes: false,
                        interference_volume_mm3: 0.0,
                        point_a: aabb_pa,
                        point_b: aabb_pb,
                    }
                } else {
                    let mut exact =
                        measure_occt_infallible(wait_ms_acc, || solid_i.check_collision(solid_j));
                    exact.interferes = false;
                    exact.interference_volume_mm3 = 0.0;
                    if exact.min_distance_mm.is_finite() && exact.min_distance_mm < 1e8 {
                        exact.min_distance_mm = exact.min_distance_mm.max(aabb_dist);
                    }
                    exact
                };

                if is_cancelled() {
                    return SampleOutcome::Cancelled;
                }

                // Detect failed OCCT distance evaluation (fallback sentinel 1e9 or non-finite)
                if !rep.interferes
                    && (!rep.min_distance_mm.is_finite()
                        || (aabb_dist < 1e7 && rep.min_distance_mm >= 1e8))
                {
                    return make_invalid_frame(
                        format!(
                            "Schritt {step_index} (Wert={value:.3}): OCCT-Abstandspruefung fuer Paar ('{name_i}', '{name_j}') fehlgeschlagen."
                        ),
                        kin_lin_res_opt,
                        kin_ang_res_opt,
                        target_t_out,
                        target_r_out,
                        follower_poses_out,
                    );
                }

                if rep.interferes {
                    frame_collisions.push((name_i.to_string(), name_j.to_string()));
                    max_vol = max_vol.max(rep.interference_volume_mm3);
                    pair_clearances.insert((i, j), 0.0);
                    let detail = MotionCollisionDetail {
                        value,
                        interval: None,
                        comp_a_id: id_i,
                        comp_a_name: name_i.to_string(),
                        comp_b_id: id_j,
                        comp_b_name: name_j.to_string(),
                        min_distance_mm: rep.min_distance_mm.max(0.0),
                        interference_volume_mm3: rep.interference_volume_mm3,
                        point_a_mm: rep.point_a,
                        point_b_mm: rep.point_b,
                        interval_tolerance: 0.0,
                    };
                    if frame_first_collision.is_none() {
                        frame_first_collision = Some(detail);
                    }
                } else {
                    let d_lb = rep.min_distance_mm.max(0.0);
                    pair_clearances.insert((i, j), d_lb);
                    let is_closer = frame_min_clearance.is_none_or(|prev| d_lb < prev);
                    if is_closer {
                        frame_min_clearance = Some(d_lb);
                        frame_min_pair = Some((name_i.to_string(), name_j.to_string()));
                        frame_min_pts = Some((rep.point_a, rep.point_b));
                    }
                }
            }
        }

        let has_collision = !frame_collisions.is_empty();
        SampleOutcome::Evaluated(Box::new(EvaluatedSample {
            frame: MotionFrameResult {
                step_index,
                value,
                has_collision,
                collision_count: frame_collisions.len(),
                max_interference_volume_mm3: max_vol,
                min_clearance_mm: frame_min_clearance,
                colliding_pairs: frame_collisions,
                valid: true,
                invalid_reason: None,
                kinematic_lin_residual_mm: kin_lin_res_opt,
                kinematic_ang_residual_deg: kin_ang_res_opt,
                target_pose_translation_mm: target_t_out,
                target_pose_rotation_deg: target_r_out,
                follower_poses: follower_poses_out,
                min_clearance_pair: frame_min_pair,
                min_clearance_points_mm: frame_min_pts,
            },
            first_collision: frame_first_collision,
            pair_clearances,
            underdetermined_follower_dofs: underdetermined_dofs,
            cross_mate_warnings,
        }))
    };

    // 7. Evaluate initial discrete samples across [start_val, end_val]
    let n_steps = cfg.steps;
    let mut prev_kin_poses: Vec<Pose3D> = kinematic_follower_ids
        .iter()
        .map(|cid| {
            base_poses.get(cid).copied().unwrap_or(Pose3D {
                t: [0.0; 3],
                q: Quat::IDENTITY,
            })
        })
        .collect();
    let mut discrete_samples: Vec<std::sync::Arc<EvaluatedSample>> = Vec::with_capacity(n_steps);
    let mut frames: Vec<MotionFrameResult> = Vec::with_capacity(n_steps);
    let mut valid_frame_count = 0usize;
    let mut invalid_frame_count = 0usize;
    let mut any_collision = false;
    let mut first_collision_value: Option<f64> = None;
    let mut first_collision_detail: Option<MotionCollisionDetail> = None;
    let mut overall_min_clearance_mm: Option<f64> = None;
    let mut cancelled = false;

    for step_index in 0..n_steps {
        let frac = if n_steps <= 1 {
            0.0
        } else {
            step_index as f64 / (n_steps - 1) as f64
        };
        let value = cfg.start_val + (cfg.end_val - cfg.start_val) * frac;
        match eval_sample(
            value,
            step_index,
            &mut prev_kin_poses,
            &mut occt_mutex_wait_ms,
        ) {
            SampleOutcome::Cancelled => {
                cancelled = true;
                break;
            }
            SampleOutcome::Evaluated(sample) => {
                let sample = *sample;
                for cw in &sample.cross_mate_warnings {
                    warnings.push(cw.clone());
                    push_unique_reason(&mut unverified_reasons, cw.clone());
                }
                if sample.underdetermined_follower_dofs > 0 {
                    let msg = format!(
                        "Unterbestimmte Kinematik-Folgeteile ({} freie(r) Freiheitsgrad(e)): Folgeteil-Posen sind mehrdeutig.",
                        sample.underdetermined_follower_dofs
                    );
                    push_unique_reason(&mut warnings, msg.clone());
                    push_unique_reason(&mut unverified_reasons, msg);
                }
                if sample.frame.valid {
                    valid_frame_count += 1;
                    if let Some(c) = sample.frame.min_clearance_mm {
                        overall_min_clearance_mm = Some(match overall_min_clearance_mm {
                            Some(prev) => prev.min(c),
                            None => c,
                        });
                    }
                    if sample.frame.has_collision {
                        any_collision = true;
                        let is_earlier = first_collision_value
                            .is_none_or(|prev| is_earlier_in_sweep(value, prev, cfg.start_val));
                        if is_earlier {
                            first_collision_value = Some(value);
                            if let Some(mut det) = sample.first_collision.clone() {
                                if step_index > 0 {
                                    if let Some(prev_s) = discrete_samples.get(step_index - 1) {
                                        if prev_s.frame.valid && !prev_s.frame.has_collision {
                                            let va = prev_s.frame.value;
                                            det.interval = Some((va.min(value), va.max(value)));
                                            det.interval_tolerance = (value - va).abs();
                                        }
                                    }
                                }
                                first_collision_detail = Some(det);
                            }
                        }
                    }
                } else {
                    invalid_frame_count += 1;
                    if let Some(ref r) = sample.frame.invalid_reason {
                        warnings.push(r.clone());
                        push_unique_reason(&mut unverified_reasons, r.clone());
                    }
                }
                frames.push(sample.frame.clone());
                discrete_samples.push(std::sync::Arc::new(sample));
            }
        }
    }

    // 8. Mathematically Conservative Adaptive Interval Certification (Priority 2)
    let mut adaptive_eval_count = 0usize;
    let mut certified_interval_count = 0usize;
    let mut uncertified_interval_count = 0usize;

    if !cancelled && cfg.coverage_mode == MotionCoverageMode::ConservativeInterval {
        let eps = cfg.clearance_safety_margin_mm;
        let moving_pairs: Vec<(usize, usize, f64)> = {
            let mut pairs = Vec::new();
            for i in 0..n_parts {
                for j in (i + 1)..n_parts {
                    if moving_indices.contains(&i) || moving_indices.contains(&j) {
                        let l_ij = lipschitz_bounds[i] + lipschitz_bounds[j];
                        pairs.push((i, j, l_ij));
                    }
                }
            }
            pairs
        };

        let interval_deficit = |ea: &EvaluatedSample, eb: &EvaluatedSample| -> (bool, f64, f64) {
            let dt = (eb.frame.value - ea.frame.value).abs();
            let mut worst_deficit = f64::NEG_INFINITY;
            let mut min_pair_d = f64::INFINITY;
            let mut all_certified = true;
            for &(i, j, l_ij) in &moving_pairs {
                let (Some(&da), Some(&db)) = (
                    ea.pair_clearances.get(&(i, j)),
                    eb.pair_clearances.get(&(i, j)),
                ) else {
                    return (false, f64::INFINITY, 0.0);
                };
                min_pair_d = min_pair_d.min(da).min(db);
                let required = l_ij * dt + 2.0 * eps;
                let margin = (da + db) - required;
                if !(da > eps && db > eps && margin > 0.0) {
                    all_certified = false;
                    let deficit = (required - (da + db)).max(eps - da).max(eps - db).max(0.0);
                    if deficit > worst_deficit {
                        worst_deficit = deficit;
                    }
                }
            }
            if !min_pair_d.is_finite() {
                min_pair_d = 0.0;
            }
            (all_certified, worst_deficit.max(0.0), min_pair_d)
        };

        let midpoint_certifies =
            |ea: &EvaluatedSample, em: &EvaluatedSample, eb: &EvaluatedSample| -> bool {
                let dt = (eb.frame.value - ea.frame.value).abs();
                for &(i, j, l_ij) in &moving_pairs {
                    let (Some(&da), Some(&dm), Some(&db)) = (
                        ea.pair_clearances.get(&(i, j)),
                        em.pair_clearances.get(&(i, j)),
                        eb.pair_clearances.get(&(i, j)),
                    ) else {
                        return false;
                    };
                    if !(da > eps && dm > eps && db > eps && dm > 0.5 * l_ij * dt + eps) {
                        return false;
                    }
                }
                true
            };

        if let Some(ref reason) = lipschitz_uncertifiable_reason {
            push_unique_reason(&mut warnings, reason.clone());
            push_unique_reason(&mut unverified_reasons, reason.clone());
            uncertified_interval_count = n_steps.saturating_sub(1).max(1);
        } else if n_steps <= 1 {
            if (cfg.end_val - cfg.start_val).abs() > 1e-12 {
                uncertified_interval_count += 1;
                push_unique_reason(
                    &mut unverified_reasons,
                    "Mindestens 2 Schritte erforderlich, um einen nicht-leeren Bereich zu ueberdecken."
                        .to_string(),
                );
            } else if let Some(s0) = discrete_samples.first() {
                if s0.frame.valid && !s0.frame.has_collision {
                    let (ok, _, _) = interval_deficit(s0, s0);
                    if ok {
                        certified_interval_count = 1;
                    } else {
                        uncertified_interval_count = 1;
                        push_unique_reason(
                            &mut unverified_reasons,
                            format!(
                                "Abstand am Punkt {:.4} liegt innerhalb der Sicherheitsmarge ({:.4} mm).",
                                s0.frame.value, eps
                            ),
                        );
                    }
                } else {
                    uncertified_interval_count = 1;
                }
            }
        } else {
            struct IntervalTask {
                ea: std::sync::Arc<EvaluatedSample>,
                eb: std::sync::Arc<EvaluatedSample>,
                deficit: f64,
                min_pair_d: f64,
                sweep_rank: f64,
            }
            let mut worklist: Vec<IntervalTask> = Vec::new();
            for k in 0..(n_steps - 1) {
                let (Some(ea), Some(eb)) = (discrete_samples.get(k), discrete_samples.get(k + 1))
                else {
                    uncertified_interval_count += 1;
                    continue;
                };
                if !ea.frame.valid || !eb.frame.valid {
                    uncertified_interval_count += 1;
                    continue;
                }
                if ea.frame.has_collision || eb.frame.has_collision {
                    // Already known colliding at a discrete endpoint; do not certify collision-free.
                    continue;
                }
                let (ok, deficit, min_pair_d) = interval_deficit(ea, eb);
                if ok {
                    certified_interval_count += 1;
                } else {
                    worklist.push(IntervalTask {
                        ea: std::sync::Arc::clone(ea),
                        eb: std::sync::Arc::clone(eb),
                        deficit,
                        min_pair_d,
                        sweep_rank: (ea.frame.value - cfg.start_val).abs(),
                    });
                }
            }

            let mut mid_kin_seed = prev_kin_poses.clone();
            while !worklist.is_empty() {
                if is_cancelled() {
                    cancelled = true;
                    break;
                }
                // Pop highest-deficit (or earliest sweep_rank on tie) deterministically
                let mut best_idx = 0usize;
                for idx in 1..worklist.len() {
                    let cand = &worklist[idx];
                    let best = &worklist[best_idx];
                    let better = cand.deficit > best.deficit + 1e-12
                        || ((cand.deficit - best.deficit).abs() <= 1e-12
                            && cand.sweep_rank < best.sweep_rank);
                    if better {
                        best_idx = idx;
                    }
                }
                let task = worklist.swap_remove(best_idx);
                let va = task.ea.frame.value;
                let vb = task.eb.frame.value;
                let dt = (vb - va).abs();

                if dt <= cfg.min_interval_tol {
                    uncertified_interval_count += 1;
                    push_unique_reason(
                        &mut unverified_reasons,
                        format!(
                            "Intervall [{:.4}, {:.4}] unterschreitet min_interval_tol={:.4} ohne Sicherheitsabstand-Nachweis (Restabstand {:.4} mm).",
                            va.min(vb),
                            va.max(vb),
                            cfg.min_interval_tol,
                            task.min_pair_d
                        ),
                    );
                    continue;
                }

                if adaptive_eval_count >= cfg.max_adaptive_evals {
                    uncertified_interval_count += 1 + worklist.len();
                    worklist.clear();
                    push_unique_reason(
                        &mut unverified_reasons,
                        format!(
                            "Adaptives Auswertungsbudget (max_adaptive_evals={}) erschoepft — verbleibende Intervalle nicht zertifiziert.",
                            cfg.max_adaptive_evals
                        ),
                    );
                    break;
                }

                let mid = 0.5 * (va + vb);
                adaptive_eval_count += 1;
                let mid_step_idx = n_steps + adaptive_eval_count;
                match eval_sample(
                    mid,
                    mid_step_idx,
                    &mut mid_kin_seed,
                    &mut occt_mutex_wait_ms,
                ) {
                    SampleOutcome::Cancelled => {
                        cancelled = true;
                        break;
                    }
                    SampleOutcome::Evaluated(em_raw) => {
                        let em = std::sync::Arc::new(*em_raw);
                        for cw in &em.cross_mate_warnings {
                            warnings.push(cw.clone());
                            push_unique_reason(&mut unverified_reasons, cw.clone());
                        }
                        if !em.frame.valid {
                            invalid_frame_count += 1;
                            uncertified_interval_count += 1;
                            if let Some(ref r) = em.frame.invalid_reason {
                                warnings.push(r.clone());
                                push_unique_reason(&mut unverified_reasons, r.clone());
                            }
                            continue;
                        }
                        if let Some(c) = em.frame.min_clearance_mm {
                            overall_min_clearance_mm = Some(match overall_min_clearance_mm {
                                Some(prev) => prev.min(c),
                                None => c,
                            });
                        }
                        if em.frame.has_collision {
                            any_collision = true;
                            let is_earlier = first_collision_value
                                .is_none_or(|prev| is_earlier_in_sweep(mid, prev, cfg.start_val));
                            if is_earlier {
                                first_collision_value = Some(mid);
                                if let Some(mut det) = em.first_collision.clone() {
                                    det.value = mid;
                                    det.interval = Some((va.min(vb), va.max(vb)));
                                    det.interval_tolerance = dt;
                                    first_collision_detail = Some(det);
                                }
                            }
                            // Collision witness found inside [va, vb] with exact bracketing tolerance!
                            // Stop further bisection of non-earlier sub-intervals.
                            break;
                        }

                        if midpoint_certifies(&task.ea, &em, &task.eb) {
                            certified_interval_count += 1;
                            continue;
                        }

                        // Subdivide into [va, mid] and [mid, vb]
                        let (ok_l, def_l, min_l) = interval_deficit(&task.ea, &em);
                        if ok_l {
                            certified_interval_count += 1;
                        } else {
                            worklist.push(IntervalTask {
                                ea: std::sync::Arc::clone(&task.ea),
                                eb: std::sync::Arc::clone(&em),
                                deficit: def_l,
                                min_pair_d: min_l,
                                sweep_rank: (va - cfg.start_val).abs(),
                            });
                        }

                        let (ok_r, def_r, min_r) = interval_deficit(&em, &task.eb);
                        if ok_r {
                            certified_interval_count += 1;
                        } else {
                            worklist.push(IntervalTask {
                                ea: em,
                                eb: task.eb,
                                deficit: def_r,
                                min_pair_d: min_r,
                                sweep_rank: (mid - cfg.start_val).abs(),
                            });
                        }
                    }
                }
            }
        }
    }

    // 9. Fail-closed final status determination
    let status = if cancelled || is_cancelled() {
        let msg = "Bewegungsstudie kooperativ abgebrochen.".to_string();
        push_unique_reason(&mut warnings, msg.clone());
        push_unique_reason(&mut unverified_reasons, msg);
        MotionStudyStatus::Cancelled
    } else if any_collision {
        MotionStudyStatus::Colliding
    } else if valid_frame_count == 0 || invalid_frame_count > 0 || !unverified_reasons.is_empty() {
        MotionStudyStatus::IncompleteUnverified
    } else {
        match cfg.coverage_mode {
            MotionCoverageMode::ConservativeInterval => {
                if uncertified_interval_count == 0
                    && certified_interval_count >= 1
                    && warnings.is_empty()
                {
                    MotionStudyStatus::VerifiedRange
                } else {
                    MotionStudyStatus::IncompleteUnverified
                }
            }
            MotionCoverageMode::DiscreteSamplesOnly => {
                if valid_frame_count == n_steps && warnings.is_empty() {
                    MotionStudyStatus::SampledOnly
                } else {
                    MotionStudyStatus::IncompleteUnverified
                }
            }
        }
    };

    let timing = finalize_motion_timing(t0, base_build_ms, occt_mutex_wait_ms);
    let coverage_summary_de = build_motion_coverage_summary_de(
        status,
        cfg.kind,
        cfg.start_val,
        cfg.end_val,
        n_steps,
        valid_frame_count,
        invalid_frame_count,
        adaptive_eval_count,
        certified_interval_count,
        uncertified_interval_count,
        first_collision_detail.as_ref(),
        &unverified_reasons,
        &warnings,
    );

    MotionStudyReport {
        component_id: selector_label,
        component_name: comp_name,
        kind: cfg.kind,
        start_val: cfg.start_val,
        end_val: cfg.end_val,
        steps: n_steps,
        frames,
        any_collision,
        first_collision_value,
        overall_min_clearance_mm,
        elapsed_ms: timing.total_elapsed_ms,
        warnings,
        status,
        coverage_mode: cfg.coverage_mode,
        resolved_component_id: Some(target_comp_id),
        target_leaf_path,
        request_identity,
        valid_frame_count,
        invalid_frame_count,
        adaptive_eval_count,
        certified_interval_count,
        uncertified_interval_count,
        first_collision_detail,
        coverage_summary_de,
        unverified_reasons,
        timing,
    }
}

/// Applies the solved target and follower poses from a valid frame of `report` onto an off-live
/// clone of `doc`, validates document integrity and rebuilds without errors before returning the
/// staged [`AssemblyDocument`]. Never mutates `doc` on error.
pub fn apply_motion_frame_pose_validated(
    doc: &AssemblyDocument,
    report: &MotionStudyReport,
    frame_index: usize,
) -> Result<AssemblyDocument, String> {
    if matches!(
        report.status,
        MotionStudyStatus::Failed | MotionStudyStatus::Cancelled
    ) {
        return Err(format!(
            "Pose-Uebernahme verweigert: Bewegungsstudien-Status ist '{}'.",
            report.status.label_de()
        ));
    }
    let Some(frame) = report.frames.get(frame_index) else {
        return Err(format!(
            "Frame-Index {frame_index} ausserhalb des gueltigen Bereichs (0..{}).",
            report.frames.len()
        ));
    };
    if !frame.valid {
        return Err(format!(
            "Frame {frame_index} ist ungueltig: {}",
            frame
                .invalid_reason
                .as_deref()
                .unwrap_or("Kinematik- oder Geometriefehler")
        ));
    }
    let Some(target_id) = report.resolved_component_id else {
        return Err(
            "Pose-Uebernahme verweigert: Bericht enthaelt keine eindeutige Zielkomponenten-ID."
                .to_string(),
        );
    };
    if !frame
        .target_pose_translation_mm
        .iter()
        .all(|v| v.is_finite())
        || !frame.target_pose_rotation_deg.iter().all(|v| v.is_finite())
    {
        return Err(
            "Pose-Uebernahme verweigert: Zielpose enthaelt nicht-finite Werte.".to_string(),
        );
    }
    for (fid, ft, fr) in &frame.follower_poses {
        if !ft.iter().all(|v| v.is_finite()) || !fr.iter().all(|v| v.is_finite()) {
            return Err(format!(
                "Pose-Uebernahme verweigert: Folgeteil-Pose #{fid} enthaelt nicht-finite Werte."
            ));
        }
    }

    if let Some(ref req_id) = report.request_identity {
        let live_asm_hash = compute_motion_assembly_content_hash(doc);
        if req_id.assembly_content_hash != live_asm_hash {
            return Err(
                "Pose-Uebernahme verweigert: Baugruppe wurde seit der Bewegungsstudie geaendert (veralteter Bericht)."
                    .to_string(),
            );
        }
    }

    let mut staged = doc.clone();
    let Some(target_comp) = staged
        .components
        .iter_mut()
        .find(|c| c.id == target_id && !c.suppressed)
    else {
        return Err(format!(
            "Zielkomponente #{target_id} ist nicht als aktive Top-Level-Komponente vorhanden."
        ));
    };

    let delta_t = v3_sub(frame.target_pose_translation_mm, target_comp.translation_mm);
    let delta_r = v3_sub(frame.target_pose_rotation_deg, target_comp.rotation_deg);
    let target_moves = !is_zero_vec3(delta_t) || !is_zero_vec3(delta_r);
    if target_comp.fixed && target_moves {
        return Err(format!(
            "Zielkomponente #{} ('{}') ist fixiert (fixed=true) — Pose kann nicht uebernommen werden.",
            target_comp.id, target_comp.name
        ));
    }

    target_comp.translation_mm = frame.target_pose_translation_mm;
    target_comp.rotation_deg = frame.target_pose_rotation_deg;

    for &(fid, ft, fr) in &frame.follower_poses {
        if let Some(fc) = staged
            .components
            .iter_mut()
            .find(|c| c.id == fid && !c.suppressed && !c.fixed)
        {
            fc.translation_mm = ft;
            fc.rotation_deg = fr;
        }
    }

    staged
        .validate()
        .map_err(|e| format!("Validierung nach Pose-Uebernahme fehlgeschlagen: {e}"))?;

    let mut check_doc = staged.clone();
    check_doc.exploded_factor = 0.0;
    let build_out = check_doc.solve_and_build(0.4);
    if build_out.has_blocking_errors() {
        return Err(format!(
            "Baugruppen-Neuaufbau nach Pose-Uebernahme fehlgeschlagen (Status={:?}, fehlende Teile={}).",
            build_out.solve_status,
            build_out.missing_components.len()
        ));
    }
    if !build_out.mate_residual_mm.is_finite()
        || !build_out.mate_angular_residual_deg.is_finite()
        || build_out.mate_residual_mm > 0.5
        || build_out.mate_angular_residual_deg > 1.0
    {
        return Err(format!(
            "Verknuepfungen nach Pose-Uebernahme nicht erfuellt (lin={:.3} mm, ang={:.3} deg).",
            build_out.mate_residual_mm, build_out.mate_angular_residual_deg
        ));
    }

    Ok(staged)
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
    let mut cfg = MotionStudyConfig::for_selector(
        component_id,
        axis_origin,
        axis_dir,
        kind,
        start_val,
        end_val,
        steps,
    );
    // Preserve backwards compatibility for legacy callers that sweep grounded components,
    // while still surfacing explicit Fix-mate warnings and preventing false `VerifiedRange`.
    cfg.allow_fixed_target = true;
    run_motion_study_with_config(doc, &cfg, None)
}

struct SolvedCompSpec<'a> {
    id: ComponentId,
    root_comp_id: ComponentId,
    group_tags: Vec<ComponentId>,
    leaf_path: String,
    display_name: String,
    bom_name: String,
    part_number: String,
    source: &'a ComponentSource,
    translation_mm: [f64; 3],
    rotation_deg: [f64; 3],
    fixed: bool,
    color: [f32; 3],
    material: Option<MaterialKind>,
    material_override_source_sha256: Option<String>,
}

type PropagatedPatternSpec = (AssemblyPattern, Option<(ComponentId, Pose3D)>, usize);

struct FlattenedAssembly<'a> {
    components: Vec<SolvedCompSpec<'a>>,
    mates: Vec<(usize, AssemblyMate)>,
    flex_children: HashMap<ComponentId, Vec<ComponentId>>,
    propagated_patterns: Vec<PropagatedPatternSpec>,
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
    propagated_patterns: Vec<PropagatedPatternSpec>,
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
    leaf_path_prefix: &str,
    root_comp_id: ComponentId,
    ancestor_tags: &[ComponentId],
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

    // Maps original inner component ID -> (flattened ID, local pose inside `sub`, was_inner_fixed, pattern_tag_id, optional nested anchor local pose inside the nested sub-assembly)
    let mut local_map: HashMap<
        ComponentId,
        (ComponentId, Pose3D, bool, ComponentId, Option<Pose3D>),
    > = HashMap::new();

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
        let child_leaf_path = format!("{leaf_path_prefix}/comp_{}", inner.id);

        if inner.flexible {
            if let ComponentSource::SubAssembly(nested_sub) = &inner.source {
                let nested_tag = ctx.next_comp_id;
                ctx.next_comp_id = ctx.next_comp_id.saturating_add(1);
                let mut child_tags = ancestor_tags.to_vec();
                child_tags.push(nested_tag);
                if let Some((nested_anc_id, nested_anc_local)) = flatten_flexible_sub(
                    nested_sub,
                    world_pose,
                    eff_fixed,
                    &child_prefix,
                    &child_leaf_path,
                    root_comp_id,
                    &child_tags,
                    depth + 1,
                    ctx,
                    collected_children,
                ) {
                    let combined_local = Pose3D {
                        t: v3_add(inner_local.t, inner_local.q.rot_vec(nested_anc_local.t)),
                        q: inner_local.q.mul(nested_anc_local.q).normalized(),
                    };
                    local_map.insert(
                        inner.id,
                        (
                            nested_anc_id,
                            combined_local,
                            inner.fixed,
                            nested_tag,
                            Some(nested_anc_local),
                        ),
                    );
                }
                continue;
            }
        }

        let flat_id = ctx.next_comp_id;
        ctx.next_comp_id = ctx.next_comp_id.saturating_add(1);
        ctx.components.push(SolvedCompSpec {
            id: flat_id,
            root_comp_id,
            group_tags: ancestor_tags.to_vec(),
            leaf_path: child_leaf_path,
            display_name: child_prefix,
            bom_name: inner.name.clone(),
            part_number: inner.part_number.clone(),
            source: &inner.source,
            translation_mm: world_pose.t,
            rotation_deg: world_pose.q.to_euler_xyz_deg(),
            fixed: eff_fixed,
            color: inner.color,
            material: inner.material,
            material_override_source_sha256: sub
                .component_material_source_bindings
                .get(&inner.id)
                .cloned(),
        });
        collected_children.push(flat_id);
        local_map.insert(inner.id, (flat_id, inner_local, inner.fixed, flat_id, None));
    }

    let (anchor_flat_id, anchor_local_pose, _, _, _) = *local_map.get(&anchor_orig_id)?;
    let anchor_world_pose = Pose3D {
        t: v3_add(parent_pose.t, parent_pose.q.rot_vec(anchor_local_pose.t)),
        q: parent_pose.q.mul(anchor_local_pose.q).normalized(),
    };

    // When the flexible sub-assembly is NOT fixed in the parent, keep any multiple internal
    // grounded (`inner.fixed`) parts locked rigidly to the sub-assembly anchor WITH their true
    // relative 3D orientation `q_rel0 = anchor_local_pose.q^-1 * local_pose.q`!
    if !parent_fixed {
        for (&orig_id, &(flat_id, local_pose, was_fixed, _, _)) in &local_map {
            if was_fixed && orig_id != anchor_orig_id {
                let rel_offset = anchor_local_pose
                    .q
                    .conjugate()
                    .rot_vec(v3_sub(local_pose.t, anchor_local_pose.t));
                let q_rel0 = anchor_local_pose
                    .q
                    .conjugate()
                    .mul(local_pose.q)
                    .normalized();
                let rv0 = q_rel0.to_rotvec();
                let rv0_norm = v3_dot(rv0, rv0).sqrt();
                if rv0_norm < 1e-8 {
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
                } else {
                    // Exact 6-DOF rigid lock preserving non-identity relative rotation `q_rel0`
                    // (and mapping to `<joint type="fixed">` in URDF!):
                    // Concentric (4 DOF: 2 transverse + 2 tilt) + Distance (1 axial DOF) + Angle (1 twist DOF).
                    let ax_b = [0.0, 1.0, 0.0];
                    let ax_a = v3_norm(q_rel0.rot_vec(ax_b));
                    let anc_a = MateAnchor::new(rel_offset, ax_a);
                    let anc_b = MateAnchor::new([0.0, 0.0, 0.0], ax_b);
                    let theta_0_deg =
                        twist_between_frames(Quat::IDENTITY, ax_a, q_rel0, ax_b).to_degrees();
                    for (suffix, kind) in [
                        (
                            "Grundrahmen-Achse",
                            MateKind::Concentric { axis: MateAxis::Y },
                        ),
                        (
                            "Grundrahmen-Abstand",
                            MateKind::Distance {
                                axis: MateAxis::Y,
                                distance_mm: 0.0,
                            },
                        ),
                        (
                            "Grundrahmen-Winkel",
                            MateKind::Angle {
                                axis: MateAxis::Y,
                                angle_deg: theta_0_deg,
                            },
                        ),
                    ] {
                        let mate_id = ctx.next_mate_id;
                        ctx.next_mate_id = ctx.next_mate_id.saturating_add(1);
                        let mate_idx = ctx.next_mate_idx;
                        ctx.next_mate_idx += 1;
                        ctx.mates.push((
                            mate_idx,
                            AssemblyMate {
                                id: mate_id,
                                name: format!("{name_prefix} / {suffix}"),
                                comp_a: anchor_flat_id,
                                comp_b: flat_id,
                                kind,
                                anchor_a: Some(anc_a),
                                anchor_b: Some(anc_b),
                                suppressed: false,
                            },
                        ));
                    }
                }
            }
        }
    }

    // Propagate internal mates into the parent constraint solver (remapping anchor frames for nested flexible sub-assemblies)
    for m in &sub.mates {
        if m.suppressed {
            continue;
        }
        let (Some(&(flat_a, _, _, _, nested_anc_a)), Some(&(flat_b, _, _, _, nested_anc_b))) =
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
        let default_ax = mate_default_axis(&remapped.kind);
        remapped.comp_a = flat_a;
        if let Some(anc_pose_a) = nested_anc_a {
            remapped.anchor_a = Some(remap_anchor_to_local(
                remapped.anchor_a,
                default_ax,
                anc_pose_a,
            ));
        }
        remapped.comp_b = flat_b;
        if let Some(anc_pose_b) = nested_anc_b {
            remapped.anchor_b = Some(remap_anchor_to_local(
                remapped.anchor_b,
                default_ax,
                anc_pose_b,
            ));
        }
        ctx.mates.push((mate_idx, remapped));
    }

    // Propagate internal patterns of the flexible sub-assembly (tagged with `depth + 1` so child
    // patterns execute BEFORE parent patterns, multiplying patterned instances cleanly!)
    for pat in &sub.patterns {
        if let Some(&(_, _, _, pat_tag_src, _)) = local_map.get(&pat.source_component_id()) {
            let remapped = remap_pattern_source(pat, pat_tag_src);
            let world_pat = transform_pattern_world(&remapped, parent_pose);
            ctx.propagated_patterns.push((
                world_pat,
                Some((anchor_flat_id, anchor_world_pose)),
                depth + 1,
            ));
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
        let comp_leaf_path = format!("root/comp_{}", c.id);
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
                    &comp_leaf_path,
                    c.id,
                    &[c.id],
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
            group_tags: vec![c.id],
            leaf_path: comp_leaf_path,
            display_name: c.name.clone(),
            bom_name: c.name.clone(),
            part_number: c.part_number.clone(),
            source: &c.source,
            translation_mm: c.translation_mm,
            rotation_deg: c.rotation_deg,
            fixed: c.fixed,
            color: c.color,
            material: c.material,
            material_override_source_sha256: doc
                .component_material_source_bindings
                .get(&c.id)
                .cloned(),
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
        // Exact first-order limit `theta / sin(theta) -> 1` as `sin_t -> 0` (avoids FD dead-zone
        // when `eps / l_char_mm < 1e-8` on assemblies with `l_char_mm > 100 mm`).
        [v3_dot(c, ua), v3_dot(c, va)]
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

/// Exact Swing-Twist decomposition returning the signed spin angle (radians in `(-pi, pi]`)
/// around the shaft's true local axis `local_axis` with smooth `atan2` transition across 180°
/// (no hard `1e-18` branch jump!).
fn shaft_spin_angle(q: Quat, local_axis: [f64; 3]) -> f64 {
    let qn = q.normalized();
    let ax = v3_norm(local_axis);
    let v = [qn.x, qn.y, qn.z];
    let proj = v3_dot(v, ax);
    let r1 = (qn.w * qn.w + proj * proj).sqrt();
    if r1 >= 1e-4 {
        wrap_rad(2.0 * proj.atan2(qn.w))
    } else {
        // Smooth C^1 blend into the consistent antipodal chart `(-v · u_ref, -v · v_ref)`
        // within 0.011° of an exact 180° shaft inversion so finite-difference Jacobians
        // never suffer a discontinuous jump at `r1 == 0`.
        let (u_ref, v_ref) = ortho_basis(ax);
        let c_inv = -v3_dot(v, v_ref);
        let s_inv = -v3_dot(v, u_ref);
        let u = (r1 / 1e-4).clamp(0.0, 1.0);
        let w_inv = (1.0 - u) * (1.0 - u) * (1.0 + 2.0 * u);
        let w_pri = 1.0 - w_inv;
        let c = w_pri * qn.w + w_inv * c_inv;
        let s = w_pri * proj + w_inv * s_inv;
        wrap_rad(2.0 * s.atan2(c))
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
        if !max_val.is_finite() || max_val < 1e-14 {
            return None;
        }
        if pivot_row != col {
            for k in col..n {
                a.swap(col * n + k, pivot_row * n + k);
            }
            b.swap(col, pivot_row);
        }
        let piv = a[col * n + col];
        if !piv.is_finite() || piv.abs() < 1e-14 {
            return None;
        }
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
    if !x.iter().all(|v| v.is_finite()) {
        return None;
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

/// Exact numerical rank of a small sparse row subset projected onto ONLY its active nonzero columns.
/// For 1–2 mates (<= 12 rows, <= 12 columns), executes in O(1) time regardless of `n_vars`.
fn sparse_small_subset_rank(jac_sparse: &[SparseJacRow], rows: &[usize], tol: f64) -> usize {
    if rows.is_empty() {
        return 0;
    }
    let mut cols: Vec<usize> = Vec::with_capacity(12);
    for &r in rows {
        if let Some(jrow) = jac_sparse.get(r) {
            for &(c, v) in &jrow.cols {
                if v.is_finite() && v.abs() > 1e-15 && !cols.contains(&c) {
                    cols.push(c);
                }
            }
        }
    }
    if cols.is_empty() {
        return 0;
    }
    cols.sort_unstable();
    let nc = cols.len();
    let nr = rows.len();
    let mut dense = vec![0.0_f64; nr * nc];
    for (ri, &r) in rows.iter().enumerate() {
        if let Some(jrow) = jac_sparse.get(r) {
            for &(c, v) in &jrow.cols {
                if let Ok(ci) = cols.binary_search(&c) {
                    dense[ri * nc + ci] = v;
                }
            }
        }
    }
    dense_rank(dense, nr, nc, tol)
}

#[derive(Debug, Clone, Copy)]
struct LeftNullspaceBlockAnalysis {
    rank: usize,
    ambiguous: bool,
}

/// Row-pivoted Householder LQ decomposition of a small `p x k` submatrix (`p <= 6`) extracted from
/// an orthonormal left-nullspace basis `U` (`U^T U = I_k`).
///
/// Uses cancellation-free Householder reflections (unconditionally backward-orthogonal to machine
/// precision even on nearly collinear blocks) and flags `ambiguous = true` whenever:
/// - any accepted pivot falls at or below `hi_band` (near-singular or scale-mismatched risk of
///   false redundancy relative to the cluster's `rank_tol`), or
/// - any rejected pivot exceeds `lo_band` (`1/sqrt(m)` or mixed lever-ratio attenuated nullspace
///   component risk of false independence).
fn analyze_left_nullspace_block(
    sub: &mut [f64],
    p: usize,
    k: usize,
    tol: f64,
    lo_band: f64,
    hi_band: f64,
) -> LeftNullspaceBlockAnalysis {
    if p == 0 || k == 0 || sub.len() < p.saturating_mul(k) {
        return LeftNullspaceBlockAnalysis {
            rank: 0,
            ambiguous: false,
        };
    }
    let mut rank = 0usize;
    let mut ambiguous = false;
    let limit = p.min(k);
    for step in 0..limit {
        let mut best_r = step;
        let mut best_n2 = 0.0_f64;
        for r in step..p {
            let row_tail = &sub[r * k + step..(r + 1) * k];
            let n2: f64 = row_tail.iter().map(|&v| v * v).sum();
            if n2 > best_n2 {
                best_n2 = n2;
                best_r = r;
            }
        }
        if !best_n2.is_finite() {
            ambiguous = true;
            break;
        }
        let pivot = best_n2.sqrt();
        if pivot <= tol {
            if pivot > lo_band {
                ambiguous = true;
            }
            break;
        }
        if pivot <= hi_band {
            ambiguous = true;
        }
        if best_r != step {
            for c in step..k {
                sub.swap(step * k + c, best_r * k + c);
            }
        }
        if step + 1 < p {
            let mut tail_n2 = 0.0_f64;
            for c in (step + 1)..k {
                let vc = sub[step * k + c];
                tail_n2 += vc * vc;
            }
            if tail_n2 > 0.0 {
                let x0 = sub[step * k + step];
                let alpha = if x0 >= 0.0 { -pivot } else { pivot };
                let v0 = x0 - alpha;
                let v_n2 = v0 * v0 + tail_n2;
                if v_n2 > 0.0 && v_n2.is_finite() {
                    sub[step * k + step] = v0;
                    let beta = 2.0 / v_n2;
                    for r in (step + 1)..p {
                        let mut dot = 0.0_f64;
                        for c in step..k {
                            dot += sub[r * k + c] * sub[step * k + c];
                        }
                        let factor = beta * dot;
                        if factor.abs() > 1e-18 {
                            for c in step..k {
                                sub[r * k + c] -= factor * sub[step * k + c];
                            }
                        }
                    }
                }
            }
        }
        rank += 1;
    }
    LeftNullspaceBlockAnalysis { rank, ambiguous }
}

/// Exact numerical rank of a small `p x k` submatrix (`p <= 6`) extracted from an orthonormal
/// left-nullspace basis `U` (`U^T U = I_k`) using row-pivoted Householder LQ decomposition.
#[cfg_attr(not(test), allow(dead_code))]
fn left_nullspace_block_rank(sub: &mut [f64], p: usize, k: usize, tol: f64) -> usize {
    analyze_left_nullspace_block(sub, p, k, tol, 0.0, 0.0).rank
}

/// Classifies per-mate independent rank contributions `rank(J_kept) - rank(J_{kept \ {i}})` via
/// one sparse Givens QR left-nullspace extraction + Householder LQ block analysis, escalating ONLY
/// ambiguous / mixed-scale / near-singular mate blocks (or `L_inf` vs `L_2` cluster rank
/// mismatches) to exact leave-one-out disambiguation under the cluster's authoritative rank engine
/// and consistent `rank_tol`.
///
/// Returns `(per_kept_mate_indep_ranks, loo_disambiguation_count)`.
fn classify_kept_mates_left_nullspace_with_loo(
    jac_sparse: &[SparseJacRow],
    kept_rows: &[&[usize]],
    n_vars: usize,
    rk_authoritative: usize,
    rank_tol: f64,
    use_sparse_qr: bool,
) -> (Vec<usize>, usize) {
    let mut indep: Vec<usize> = kept_rows.iter().map(|rows| rows.len()).collect();
    let m_kept: usize = kept_rows.iter().map(|rows| rows.len()).sum();
    if m_kept <= rk_authoritative || kept_rows.is_empty() || n_vars == 0 {
        return (indep, 0);
    }

    let mut qr_left = SparseGivensQr::new_with_left_nullspace(n_vars, m_kept);
    let mut kept_spans: Vec<(usize, usize, f64)> = Vec::with_capacity(kept_rows.len());
    let mut row_cursor = 0usize;
    for &rows_i in kept_rows {
        let start = row_cursor;
        let mut r_min_norm = f64::INFINITY;
        for &r in rows_i {
            if let Some(jrow) = jac_sparse.get(r) {
                let rn2: f64 = jrow.cols.iter().map(|&(_, v)| v * v).sum();
                if rn2.is_finite() {
                    r_min_norm = r_min_norm.min(rn2.sqrt());
                }
                qr_left.insert_row(jrow.cols.clone(), rank_tol);
                row_cursor += 1;
            }
        }
        let p = row_cursor.saturating_sub(start);
        if !r_min_norm.is_finite() {
            r_min_norm = rank_tol;
        }
        kept_spans.push((start, p, r_min_norm));
    }

    let (k_null, u_mat) = qr_left.extract_left_nullspace_matrix();
    let cluster_rank_mismatch = k_null == 0 || qr_left.rank != rk_authoritative;

    let auth_rank_without = |skip_idx: Option<usize>| -> usize {
        if !use_sparse_qr {
            let nr: usize = kept_rows
                .iter()
                .enumerate()
                .filter(|&(idx, _)| Some(idx) != skip_idx)
                .map(|(_, rows)| rows.len())
                .sum();
            if nr == 0 {
                return 0;
            }
            let mut dense = vec![0.0_f64; nr * n_vars];
            let mut dst = 0usize;
            for (idx, rows) in kept_rows.iter().enumerate() {
                if Some(idx) == skip_idx {
                    continue;
                }
                for &r in *rows {
                    if let Some(jrow) = jac_sparse.get(r) {
                        for &(c, v) in &jrow.cols {
                            if c < n_vars {
                                dense[dst * n_vars + c] = v;
                            }
                        }
                    }
                    dst += 1;
                }
            }
            dense_rank(dense, nr, n_vars, rank_tol)
        } else {
            let mut qr = SparseGivensQr::new(n_vars);
            for (idx, rows) in kept_rows.iter().enumerate() {
                if Some(idx) == skip_idx {
                    continue;
                }
                for &r in *rows {
                    if let Some(jrow) = jac_sparse.get(r) {
                        qr.insert_row(jrow.cols.clone(), rank_tol);
                    }
                }
            }
            qr.rank
        }
    };

    let mut sub_u: Vec<f64> = Vec::with_capacity(6 * k_null);
    let mut rk_kept_auth_cached: Option<usize> = None;
    let mut loo_count = 0usize;
    const LO_AMBIG_BAND: f64 = 1e-12;
    const BLOCK_TOL: f64 = 1e-6;

    for (idx, &(start, p, r_min_norm)) in kept_spans.iter().enumerate() {
        if p == 0 {
            indep[idx] = 0;
            continue;
        }
        if !cluster_rank_mismatch {
            sub_u.clear();
            let slice_start = start * k_null;
            let slice_end = (start + p) * k_null;
            if let Some(u_slice) = u_mat.get(slice_start..slice_end) {
                sub_u.extend_from_slice(u_slice);
                let hi_band = (16.0 * rank_tol / r_min_norm.max(rank_tol)).max(1e-3);
                let analysis = analyze_left_nullspace_block(
                    &mut sub_u,
                    p,
                    k_null,
                    BLOCK_TOL,
                    LO_AMBIG_BAND,
                    hi_band,
                );
                if !analysis.ambiguous {
                    indep[idx] = p.saturating_sub(analysis.rank);
                    continue;
                }
            }
        }
        let rk_all = *rk_kept_auth_cached.get_or_insert_with(|| auth_rank_without(None));
        let rk_wo = auth_rank_without(Some(idx));
        indep[idx] = rk_all.saturating_sub(rk_wo).min(p);
        loo_count += 1;
    }

    (indep, loo_count)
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

fn canonical_perp_kick_axes(wa_n: [f64; 3]) -> [[f64; 3]; 4] {
    let (u, v) = ortho_basis(wa_n);
    let d1 = v3_norm(v3_add(u, v));
    let d2 = v3_norm(v3_sub(u, v));
    [u, v, d1, d2]
}

fn rotate_pose_about_world_point(
    pose: Pose3D,
    world_pivot: [f64; 3],
    axis_unit: [f64; 3],
    angle_rad: f64,
) -> Pose3D {
    let dq = Quat::from_rotvec([
        axis_unit[0] * angle_rad,
        axis_unit[1] * angle_rad,
        axis_unit[2] * angle_rad,
    ]);
    let rel = v3_sub(pose.t, world_pivot);
    Pose3D {
        t: v3_add(world_pivot, dq.rot_vec(rel)),
        q: dq.mul(pose.q).normalized(),
    }
}

/// Two-pass Modified Gram-Schmidt orthonormalization of a nullspace basis so every basis vector
/// has unit L2 norm (`||v_j||_2 == 1`) and per-component DOF projections are invariant to basis order.
fn orthonormalize_nullspace_basis(basis: &mut Vec<Vec<f64>>) {
    let mut ortho: Vec<Vec<f64>> = Vec::with_capacity(basis.len());
    for mut v in basis.drain(..) {
        for _pass in 0..2 {
            for q in &ortho {
                let dot: f64 = v.iter().zip(q.iter()).map(|(a, b)| a * b).sum();
                for (vi, qi) in v.iter_mut().zip(q.iter()) {
                    *vi -= dot * *qi;
                }
            }
        }
        let norm = v.iter().map(|x| x * x).sum::<f64>().sqrt();
        if norm > 1e-12 && norm.is_finite() {
            for x in &mut v {
                *x /= norm;
            }
            ortho.push(v);
        }
    }
    *basis = ortho;
}

/// Computes `(rank, null_basis)` of a row-subset of `jac` via Gauss-Jordan RREF with complete pivoting.
/// Each vector in `null_basis` has length `n_cols`, unit L2 norm (orthonormalized), and satisfies `J_sub * v = 0`.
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
    orthonormalize_nullspace_basis(&mut basis);
    (rank, basis)
}

struct MateResidualBuf {
    scaled: Vec<f64>,
    raw: Vec<f64>,
    is_ang: Vec<bool>,
    wrap_diff: Vec<bool>,
}

impl MateResidualBuf {
    fn with_capacity(cap: usize) -> Self {
        Self {
            scaled: Vec::with_capacity(cap),
            raw: Vec::with_capacity(cap),
            is_ang: Vec::with_capacity(cap),
            wrap_diff: Vec::with_capacity(cap),
        }
    }
    fn clear(&mut self) {
        self.scaled.clear();
        self.raw.clear();
        self.is_ang.clear();
        self.wrap_diff.clear();
    }
    fn lin(&mut self, v_mm: f64) {
        self.scaled.push(v_mm);
        self.raw.push(v_mm);
        self.is_ang.push(false);
        self.wrap_diff.push(false);
    }
    fn ang(&mut self, v_rad: f64, l_char_mm: f64) {
        self.scaled.push(v_rad * l_char_mm);
        self.raw.push(v_rad);
        self.is_ang.push(true);
        self.wrap_diff.push(true);
    }
    fn ang_dot(&mut self, dot: f64, l_char_mm: f64) {
        self.scaled.push(dot * l_char_mm);
        self.raw.push(dot.clamp(-1.0, 1.0).asin());
        self.is_ang.push(true);
        self.wrap_diff.push(false);
    }
}

struct SparseJacRow {
    cols: Vec<(usize, f64)>,
}

fn perturb_pose_tangent(base: Pose3D, local_d: usize, eps: f64, l_char_mm: f64) -> Pose3D {
    let mut p = base;
    if local_d < 3 {
        p.t[local_d] += eps;
    } else {
        let mut w = [0.0_f64; 3];
        w[local_d - 3] = eps / l_char_mm;
        p.q = Quat::from_rotvec(w).mul(p.q).normalized();
    }
    p
}

fn eval_single_mate_residuals(
    mate: &AssemblyMate,
    pa_pose: Pose3D,
    pb_pose: Pose3D,
    l_char_mm: f64,
    frozen_basis: Option<([f64; 3], [f64; 3])>,
    buf: &mut MateResidualBuf,
) {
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
    let (ua, va) = if let Some((u0, _)) = frozen_basis {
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
                buf.ang(r, l_char_mm);
            }
        }
        MateKind::Coincident { offset_mm, .. } => {
            buf.lin(v3_dot(dp, wa_n) - *offset_mm);
            let [ea, eb] = axis_align_err(wa_n, wb_n, ua, va);
            buf.ang(ea, l_char_mm);
            buf.ang(eb, l_char_mm);
        }
        MateKind::Concentric { .. } => {
            buf.lin(v3_dot(dp, ua));
            buf.lin(v3_dot(dp, va));
            let [ea, eb] = axis_align_err(wa_n, wb_n, ua, va);
            buf.ang(ea, l_char_mm);
            buf.ang(eb, l_char_mm);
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
            buf.ang(ea, l_char_mm);
            buf.ang(eb, l_char_mm);
        }
        MateKind::Slider { angle_deg, .. } => {
            buf.lin(v3_dot(dp, ua));
            buf.lin(v3_dot(dp, va));
            let [ea, eb] = axis_align_err(wa_n, wb_n, ua, va);
            buf.ang(ea, l_char_mm);
            buf.ang(eb, l_char_mm);
            let rel_rad = twist_between_frames(pa_pose.q, anc_a.axis, pb_pose.q, anc_b.axis);
            buf.ang(wrap_rad(rel_rad - angle_deg.to_radians()), l_char_mm);
        }
        MateKind::Parallel { .. } => {
            let [ea, eb] = axis_align_err(wa_n, wb_n, ua, va);
            buf.ang(ea, l_char_mm);
            buf.ang(eb, l_char_mm);
        }
        MateKind::Perpendicular { .. } => {
            buf.ang_dot(v3_dot(wa_n, wb_n), l_char_mm);
        }
        MateKind::Angle { angle_deg, .. } => {
            let rel_rad = twist_between_frames(pa_pose.q, anc_a.axis, pb_pose.q, anc_b.axis);
            buf.ang(wrap_rad(rel_rad - angle_deg.to_radians()), l_char_mm);
        }
        MateKind::LimitDistance { min_mm, max_mm, .. } => {
            let (lo, hi) = if min_mm <= max_mm {
                (*min_mm, *max_mm)
            } else {
                (*max_mm, *min_mm)
            };
            let rel = v3_dot(dp, wa_n);
            if rel < lo {
                buf.lin(rel - lo);
            } else if rel > hi {
                buf.lin(rel - hi);
            } else {
                buf.lin(0.0);
            }
        }
        MateKind::GearRatio { ratio, .. } => {
            let ta = shaft_spin_angle(pa_pose.q, anc_a.axis);
            let tb = shaft_spin_angle(pb_pose.q, anc_b.axis);
            buf.ang(wrap_rad(tb + ta * (*ratio)), l_char_mm);
        }
    }
}

fn summarize_mate_span(
    r_raw: &[f64],
    is_ang: &[bool],
    start: usize,
    cnt: usize,
) -> (f64, f64, bool) {
    let mut m_lin_mm = 0.0_f64;
    let mut m_ang_deg = 0.0_f64;
    let mut m_non_finite = false;
    for idx in start..start + cnt {
        let rv = r_raw[idx];
        if !rv.is_finite() {
            m_non_finite = true;
            if is_ang[idx] {
                m_ang_deg = f64::INFINITY;
            } else {
                m_lin_mm = f64::INFINITY;
            }
        } else if is_ang[idx] {
            m_ang_deg = m_ang_deg.max(rv.abs().to_degrees());
        } else {
            m_lin_mm = m_lin_mm.max(rv.abs());
        }
    }
    (m_lin_mm, m_ang_deg, m_non_finite)
}

fn format_mate_conflict(
    mate_name: &str,
    comp_a_name: &str,
    comp_a_fixed: bool,
    comp_b_name: &str,
    comp_b_fixed: bool,
    m_lin_mm: f64,
    m_ang_deg: f64,
) -> (MateStatus, String, String, String) {
    let (cause, sugg) = if comp_a_fixed && comp_b_fixed {
        (
            format!(
                "Konflikt in Verknüpfung '{mate_name}': Beide Komponenten ('{comp_a_name}' und '{comp_b_name}') sind fixiert (Restfehler {m_lin_mm:.3} mm / {m_ang_deg:.2}°)."
            ),
            format!(
                "Fixierung von '{comp_b_name}' aufheben oder Zielwert der Verknüpfung '{mate_name}' anpassen."
            ),
        )
    } else {
        (
            format!(
                "Konflikt in Verknüpfung '{mate_name}' ({comp_a_name} ↔ {comp_b_name}): Restfehler {m_lin_mm:.3} mm / {m_ang_deg:.2}° widerspricht bestehenden Verknüpfungen."
            ),
            format!(
                "Zielwert der Verknüpfung '{mate_name}' prüfen oder eine konkurrierende Verknüpfung unterdrücken."
            ),
        )
    };
    (MateStatus::Conflicting, "error".to_string(), cause, sugg)
}

fn format_mate_redundant(
    mate_name: &str,
    comp_a_name: &str,
    comp_b_name: &str,
) -> (MateStatus, String, String, String) {
    (
        MateStatus::Redundant,
        "warning".to_string(),
        format!(
            "Verknüpfung '{mate_name}' ({comp_a_name} ↔ {comp_b_name}) ist redundant / überbestimmt durch bereits definierte Verknüpfungen."
        ),
        format!(
            "Verknüpfung '{mate_name}' unterdrücken oder entfernen, um Überbestimmung zu beseitigen."
        ),
    )
}

fn format_mate_partially_redundant(
    mate_name: &str,
    comp_a_name: &str,
    comp_b_name: &str,
    independent_rank: usize,
    active_rows: usize,
    redundant_rows: usize,
) -> (MateStatus, String, String, String) {
    (
        MateStatus::PartiallyRedundant,
        "warning".to_string(),
        format!(
            "Verknüpfung '{mate_name}' ({comp_a_name} ↔ {comp_b_name}) ist teilweise redundant / überbestimmt: {independent_rank}/{active_rows} unabhängige Gleichungen ({redundant_rows} redundant überlappend)."
        ),
        format!(
            "Überlappende Freiheitsgrade von '{mate_name}' prüfen oder durch eine minimal bestimmende Verknüpfung ersetzen."
        ),
    )
}

/// Incremental column-pivoted row-sparse Givens QR factorization for large kinematic clusters (`> 120` DOFs)
/// and exact order-invariant left-nullspace (`ker(J^T)`) extraction for redundant clusters of ANY size.
/// Eliminates previously pivoted columns in strict pivot-rank order via Givens rotations, checks the exact
/// orthogonal residual L2 norm against the scale-relative tolerance `tol`, and pivots on `argmax |v|` among
/// remaining unpivoted columns so weak couplings are preserved intact and diagonal pivots stay well-conditioned.
struct SparseGivensQr {
    n_cols: usize,
    pivot_rank: Vec<Option<usize>>,
    r_rows: Vec<(usize, Vec<(usize, f64)>)>,
    rank: usize,
    track_left_nullspace: bool,
    next_row_slot: usize,
    r_row_slots: Vec<usize>,
    dependent_slots: Vec<usize>,
    givens_log: Vec<(usize, usize, f64, f64)>,
}

impl SparseGivensQr {
    fn new(n_cols: usize) -> Self {
        Self {
            n_cols,
            pivot_rank: vec![None; n_cols],
            r_rows: Vec::new(),
            rank: 0,
            track_left_nullspace: false,
            next_row_slot: 0,
            r_row_slots: Vec::new(),
            dependent_slots: Vec::new(),
            givens_log: Vec::new(),
        }
    }

    fn new_with_left_nullspace(n_cols: usize, m_hint: usize) -> Self {
        Self {
            n_cols,
            pivot_rank: vec![None; n_cols],
            r_rows: Vec::with_capacity(m_hint.min(n_cols)),
            rank: 0,
            track_left_nullspace: true,
            next_row_slot: 0,
            r_row_slots: Vec::with_capacity(m_hint.min(n_cols)),
            dependent_slots: Vec::new(),
            givens_log: Vec::with_capacity(m_hint.saturating_mul(4)),
        }
    }

    fn insert_row(&mut self, mut row: Vec<(usize, f64)>, tol: f64) -> bool {
        let slot_j = self.next_row_slot;
        self.next_row_slot = self.next_row_slot.saturating_add(1);
        let drop_tol = (tol * 1e-8).max(1e-15);
        row.retain(|&(c, v)| c < self.n_cols && v.is_finite() && v.abs() > drop_tol);
        row.sort_unstable_by_key(|&(c, _)| c);

        loop {
            let mut min_piv: Option<(usize, usize, f64)> = None;
            for &(c, v) in &row {
                if let Some(t) = self.pivot_rank[c] {
                    if min_piv.is_none_or(|(best_t, _, _)| t < best_t) {
                        min_piv = Some((t, c, v));
                    }
                }
            }
            let Some((t, piv_col, x_piv)) = min_piv else {
                break;
            };
            if x_piv.abs() <= drop_tol {
                row.retain(|&(c, _)| c != piv_col);
                continue;
            }
            let r_old = &self.r_rows[t].1;
            let r_piv = r_old
                .binary_search_by_key(&piv_col, |&(c, _)| c)
                .ok()
                .map_or(0.0, |idx| r_old[idx].1);
            let hyp = r_piv.hypot(x_piv);
            if hyp <= 1e-18 {
                row.retain(|&(c, _)| c != piv_col);
                continue;
            }
            let c_rot = r_piv / hyp;
            let s_rot = x_piv / hyp;
            if self.track_left_nullspace {
                if let Some(&slot_t) = self.r_row_slots.get(t) {
                    self.givens_log.push((slot_t, slot_j, c_rot, s_rot));
                }
            }
            let mut new_r = Vec::with_capacity(r_old.len() + row.len());
            let mut new_x = Vec::with_capacity(r_old.len() + row.len());
            let mut ir = 0usize;
            let mut ix = 0usize;
            while ir < r_old.len() || ix < row.len() {
                let (col, rv, xv) = match (r_old.get(ir), row.get(ix)) {
                    (Some(&(cr, vr)), Some(&(cx, vx))) if cr == cx => {
                        ir += 1;
                        ix += 1;
                        (cr, vr, vx)
                    }
                    (Some(&(cr, vr)), Some(&(cx, _))) if cr < cx => {
                        ir += 1;
                        (cr, vr, 0.0)
                    }
                    (Some(&(cr, vr)), None) => {
                        ir += 1;
                        (cr, vr, 0.0)
                    }
                    (_, Some(&(cx, vx))) => {
                        ix += 1;
                        (cx, 0.0, vx)
                    }
                    (None, None) => break,
                };
                if col == piv_col {
                    new_r.push((col, hyp));
                } else {
                    let nr = c_rot * rv + s_rot * xv;
                    let nx = -s_rot * rv + c_rot * xv;
                    if nr.abs() > drop_tol {
                        new_r.push((col, nr));
                    }
                    if nx.abs() > drop_tol {
                        new_x.push((col, nx));
                    }
                }
            }
            self.r_rows[t].1 = new_r;
            row = new_x;
        }

        let norm2: f64 = row.iter().map(|&(_, v)| v * v).sum();
        if !norm2.is_finite() || norm2.sqrt() <= tol {
            if self.track_left_nullspace {
                self.dependent_slots.push(slot_j);
            }
            return false;
        }
        let mut best_col = 0usize;
        let mut best_abs = -1.0_f64;
        for &(c, v) in &row {
            let av = v.abs();
            if av > best_abs {
                best_abs = av;
                best_col = c;
            }
        }
        if best_abs <= 0.0 {
            if self.track_left_nullspace {
                self.dependent_slots.push(slot_j);
            }
            return false;
        }
        let t = self.rank;
        self.pivot_rank[best_col] = Some(t);
        self.r_rows.push((best_col, row));
        if self.track_left_nullspace {
            self.r_row_slots.push(slot_j);
        }
        self.rank += 1;
        true
    }

    /// Extracts an exact orthonormal basis `U in R^{m x k}` (row-major, `U^T U = I_k`, `U^T J = 0`)
    /// of the left nullspace `ker(J^T)` by reverse-applying the orthogonal Givens rotation log to
    /// the unit vectors `{e_d : d in dependent_slots}` without ever materializing `Q in R^{m x m}`.
    fn extract_left_nullspace_matrix(&self) -> (usize, Vec<f64>) {
        let m = self.next_row_slot;
        let k = self.dependent_slots.len();
        if !self.track_left_nullspace || m == 0 || k == 0 {
            return (0, Vec::new());
        }
        let mut u_mat = vec![0.0_f64; m.saturating_mul(k)];
        let mut row_active = vec![false; m];
        for (col, &slot_d) in self.dependent_slots.iter().enumerate() {
            if slot_d < m {
                u_mat[slot_d * k + col] = 1.0;
                row_active[slot_d] = true;
            }
        }
        for &(slot_t, slot_j, c, s) in self.givens_log.iter().rev() {
            if slot_t >= m || slot_j >= m || (!row_active[slot_t] && !row_active[slot_j]) {
                continue;
            }
            row_active[slot_t] = true;
            row_active[slot_j] = true;
            let t_off = slot_t * k;
            let j_off = slot_j * k;
            for col in 0..k {
                let ut = u_mat[t_off + col];
                let uj = u_mat[j_off + col];
                u_mat[t_off + col] = c * ut - s * uj;
                u_mat[j_off + col] = s * ut + c * uj;
            }
        }
        (k, u_mat)
    }

    /// `O(nnz(R))` algebraic nullspace support detection through upper-triangular `R`.
    ///
    /// First computes exact symbolic reachability from free columns (`pivot_rank[c].is_none()`)
    /// so unreachable pivot columns are skipped in O(1). For symbolically reachable pivot columns,
    /// runs `8` deterministic independent back-substitutions `v^(k) in ker(R)` (`R v^(k) = 0`)
    /// using SplitMix64 continuous-mantissa free-coordinate probes so orthogonal Givens fill-in
    /// that algebraically cancels to zero (e.g. a genuinely grounded/locked subset coupled to a
    /// `rem > 64` floating chain) is NOT falsely marked movable (`Unverified`), while every free
    /// coordinate, weak uncancelled coupling, or ill-conditioned/non-finite pivot remains strictly
    /// marked movable (never falsely `FullyConstrained`).
    fn movable_coordinates(&self) -> Vec<bool> {
        let mut sym_movable = vec![false; self.n_cols];
        let mut free_cols = Vec::new();
        for c in 0..self.n_cols {
            if self.pivot_rank[c].is_none() {
                sym_movable[c] = true;
                free_cols.push(c);
            }
        }
        if free_cols.is_empty() {
            return sym_movable;
        }
        for &(piv_col, ref cols) in self.r_rows.iter().rev() {
            let diag_abs = cols
                .binary_search_by_key(&piv_col, |&(c, _)| c)
                .ok()
                .map_or(0.0, |idx| cols[idx].1.abs());
            let coup_tol = (diag_abs * 1e-12).max(1e-15);
            if cols
                .iter()
                .any(|&(c, v)| c != piv_col && v.abs() > coup_tol && sym_movable[c])
            {
                sym_movable[piv_col] = true;
            }
        }

        let mut movable = vec![false; self.n_cols];
        for &fc in &free_cols {
            movable[fc] = true;
        }

        const N_PROBES: usize = 8;
        let mut v = vec![0.0_f64; self.n_cols];
        for probe_idx in 0..N_PROBES {
            v.fill(0.0);
            for (fi, &fc) in free_cols.iter().enumerate() {
                let mut z = ((probe_idx as u64).wrapping_add(1))
                    .wrapping_mul(0x9E37_79B9_7F4A_7C15)
                    ^ ((fi as u64).wrapping_add(0x517C_C1B7_2722_0A95))
                        .wrapping_mul(0xBF58_476D_1CE4_E5B9)
                    ^ (fc as u64).wrapping_mul(0x94D0_49BB_1331_11EB);
                z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
                z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
                z ^= z >> 31;
                let sign = if (z & 1) == 0 { 1.0 } else { -1.0 };
                let frac = ((z >> 11) as f64) * (1.0 / ((1u64 << 53) as f64));
                v[fc] = sign * (0.25 + 0.75 * frac);
            }
            for &(piv_col, ref cols) in self.r_rows.iter().rev() {
                if !sym_movable[piv_col] {
                    continue;
                }
                let diag = cols
                    .binary_search_by_key(&piv_col, |&(c, _)| c)
                    .ok()
                    .map_or(0.0, |idx| cols[idx].1);
                if !diag.is_finite() || diag.abs() <= 1e-15 {
                    movable[piv_col] = true;
                    continue;
                }
                let mut sum = 0.0_f64;
                let mut abs_sum = 0.0_f64;
                for &(col, val) in cols {
                    if col != piv_col {
                        let term = val * v[col];
                        sum += term;
                        abs_sum += term.abs();
                    }
                }
                let inv_diag = 1.0 / diag;
                let v_piv = -sum * inv_diag;
                let row_scale = abs_sum * inv_diag.abs();
                if !v_piv.is_finite() || !row_scale.is_finite() {
                    movable[piv_col] = true;
                    v[piv_col] = 0.0;
                    continue;
                }
                v[piv_col] = v_piv;
                let cancel_tol = (row_scale * 1e-10).max(1e-12);
                if v_piv.abs() > cancel_tol {
                    movable[piv_col] = true;
                }
            }
        }
        movable
    }

    fn nullspace_basis_if_small(&self, max_dim: usize) -> Option<Vec<Vec<f64>>> {
        let null_dim = self.n_cols.saturating_sub(self.rank);
        if null_dim == 0 || null_dim > max_dim {
            return None;
        }
        let free_cols: Vec<usize> = (0..self.n_cols)
            .filter(|&c| self.pivot_rank[c].is_none())
            .collect();
        if free_cols.len() != null_dim {
            return None;
        }
        let mut basis = Vec::with_capacity(null_dim);
        for &fc in &free_cols {
            let mut v = vec![0.0_f64; self.n_cols];
            v[fc] = 1.0;
            for &(piv_col, ref cols) in self.r_rows.iter().rev() {
                let diag = cols
                    .binary_search_by_key(&piv_col, |&(c, _)| c)
                    .ok()
                    .map_or(0.0, |idx| cols[idx].1);
                if diag.abs() <= 1e-15 {
                    continue;
                }
                let mut sum = 0.0_f64;
                for &(col, val) in cols {
                    if col != piv_col {
                        sum += val * v[col];
                    }
                }
                v[piv_col] = -sum / diag;
            }
            basis.push(v);
        }
        orthonormalize_nullspace_basis(&mut basis);
        Some(basis)
    }
}

struct AssemblyBvhNode {
    bmin: [f64; 3],
    bmax: [f64; 3],
    left: usize,
    right: usize,
    start: usize,
    count: usize,
}

fn aabb_min_dist_sq(a_min: [f64; 3], a_max: [f64; 3], b_min: [f64; 3], b_max: [f64; 3]) -> f64 {
    let mut d2 = 0.0_f64;
    for k in 0..3 {
        let gap = if a_max[k] < b_min[k] {
            b_min[k] - a_max[k]
        } else if b_max[k] < a_min[k] {
            a_min[k] - b_max[k]
        } else {
            0.0
        };
        d2 += gap * gap;
    }
    d2
}

/// Hierarchical 3D AABB BVH broad-phase query returning all component index pairs `(i, j, dist_mm)`
/// (`i < j`) whose AABB minimum separation is `<= max_dist_mm` in `O(N log N + K)` time.
pub fn query_assembly_broadphase_pairs(
    aabbs: &[([f64; 3], [f64; 3])],
    max_dist_mm: f64,
) -> Vec<(usize, usize, f64)> {
    let n = aabbs.len();
    if n < 2 || !max_dist_mm.is_finite() || max_dist_mm < 0.0 {
        return Vec::new();
    }
    let mut indices: Vec<usize> = (0..n).collect();
    let mut nodes: Vec<AssemblyBvhNode> = Vec::with_capacity(2 * n);

    fn build_node(
        aabbs: &[([f64; 3], [f64; 3])],
        indices: &mut [usize],
        nodes: &mut Vec<AssemblyBvhNode>,
        start: usize,
        end: usize,
    ) -> usize {
        let mut bmin = [f64::INFINITY; 3];
        let mut bmax = [f64::NEG_INFINITY; 3];
        let mut cmin = [f64::INFINITY; 3];
        let mut cmax = [f64::NEG_INFINITY; 3];
        for &idx in &indices[start..end] {
            let (mn, mx) = aabbs[idx];
            for k in 0..3 {
                bmin[k] = bmin[k].min(mn[k]);
                bmax[k] = bmax[k].max(mx[k]);
                let c = 0.5 * (mn[k] + mx[k]);
                cmin[k] = cmin[k].min(c);
                cmax[k] = cmax[k].max(c);
            }
        }
        let count = end - start;
        let my_idx = nodes.len();
        nodes.push(AssemblyBvhNode {
            bmin,
            bmax,
            left: usize::MAX,
            right: usize::MAX,
            start,
            count,
        });
        if count <= 4 {
            return my_idx;
        }
        let ext = [cmax[0] - cmin[0], cmax[1] - cmin[1], cmax[2] - cmin[2]];
        let axis = if ext[0] >= ext[1] && ext[0] >= ext[2] {
            0
        } else if ext[1] >= ext[2] {
            1
        } else {
            2
        };
        let mid = start + count / 2;
        indices[start..end].select_nth_unstable_by(mid - start, |&ia, &ib| {
            let ca = 0.5 * (aabbs[ia].0[axis] + aabbs[ia].1[axis]);
            let cb = 0.5 * (aabbs[ib].0[axis] + aabbs[ib].1[axis]);
            ca.total_cmp(&cb).then_with(|| ia.cmp(&ib))
        });
        let left = build_node(aabbs, indices, nodes, start, mid);
        let right = build_node(aabbs, indices, nodes, mid, end);
        nodes[my_idx].left = left;
        nodes[my_idx].right = right;
        my_idx
    }

    let root = build_node(aabbs, &mut indices, &mut nodes, 0, n);
    let max_d2 = max_dist_mm * max_dist_mm + 1e-12;
    let mut pairs: Vec<(usize, usize, f64)> = Vec::new();

    fn query_pair(
        nodes: &[AssemblyBvhNode],
        indices: &[usize],
        aabbs: &[([f64; 3], [f64; 3])],
        na: usize,
        nb: usize,
        max_d2: f64,
        out: &mut Vec<(usize, usize, f64)>,
    ) {
        let a = &nodes[na];
        let b = &nodes[nb];
        if aabb_min_dist_sq(a.bmin, a.bmax, b.bmin, b.bmax) > max_d2 {
            return;
        }
        let a_leaf = a.left == usize::MAX;
        let b_leaf = b.left == usize::MAX;
        if a_leaf && b_leaf {
            if na == nb {
                for p in a.start..(a.start + a.count) {
                    let i = indices[p];
                    for &j in &indices[(p + 1)..(a.start + a.count)] {
                        let d2 = aabb_min_dist_sq(aabbs[i].0, aabbs[i].1, aabbs[j].0, aabbs[j].1);
                        if d2 <= max_d2 {
                            let (lo, hi) = if i < j { (i, j) } else { (j, i) };
                            out.push((lo, hi, d2.sqrt()));
                        }
                    }
                }
            } else {
                for &i in &indices[a.start..(a.start + a.count)] {
                    for &j in &indices[b.start..(b.start + b.count)] {
                        let d2 = aabb_min_dist_sq(aabbs[i].0, aabbs[i].1, aabbs[j].0, aabbs[j].1);
                        if d2 <= max_d2 {
                            let (lo, hi) = if i < j { (i, j) } else { (j, i) };
                            out.push((lo, hi, d2.sqrt()));
                        }
                    }
                }
            }
            return;
        }
        if na == nb {
            query_pair(nodes, indices, aabbs, a.left, a.left, max_d2, out);
            query_pair(nodes, indices, aabbs, a.right, a.right, max_d2, out);
            query_pair(nodes, indices, aabbs, a.left, a.right, max_d2, out);
        } else if a_leaf || (!b_leaf && b.count > a.count) {
            query_pair(nodes, indices, aabbs, na, b.left, max_d2, out);
            query_pair(nodes, indices, aabbs, na, b.right, max_d2, out);
        } else {
            query_pair(nodes, indices, aabbs, a.left, nb, max_d2, out);
            query_pair(nodes, indices, aabbs, a.right, nb, max_d2, out);
        }
    }

    query_pair(&nodes, &indices, aabbs, root, root, max_d2, &mut pairs);
    pairs.sort_unstable_by_key(|&(i, j, _)| (i, j));
    pairs
}

pub fn bom_to_csv(bom: &[BomItem]) -> String {
    let mut out = String::from(
        "Pos;Artikelnummer;Benennung;Werkstoff;Menge;Einzelmasse_g;Gesamtmasse_g;Volumen_cm3\n",
    );
    for row in bom {
        let (unit_str, total_str) = if row.is_mass_verified() {
            let total = row.verified_mass_grams.unwrap_or(row.total_mass_grams);
            let unit = total / (row.quantity.max(1) as f64);
            (format!("{unit:.1}"), format!("{total:.1}"))
        } else {
            ("UNBEKANNT / N/A".to_string(), "UNBEKANNT / N/A".to_string())
        };
        out.push_str(&format!(
            "{};{};{};{};{};{};{};{:.2}\n",
            row.item_no,
            row.part_number,
            row.name,
            row.material,
            row.quantity,
            unit_str,
            total_str,
            row.volume_cm3
        ));
    }
    out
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
    #[serde(default)]
    pub leaf_id: String,
    #[serde(default)]
    pub material_status: crate::document::MaterialAssignmentStatus,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub verified_material: Option<MaterialKind>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub verified_mass_grams: Option<f64>,
    #[serde(default, skip_serializing_if = "is_false_flag")]
    pub source_drift_detected: bool,
}

/// Result of opening/building an assembly in Lightweight Mode (SHA-256 deduplicated meshes +
/// bounding boxes ready for 1-draw-call GPU Instancing; B-Rep hydrated lazily on demand).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct LightweightAssemblySummary {
    pub assembly_name: String,
    pub instances: Vec<LightweightInstanceDesc>,
    pub unique_mesh_keys: usize,
    pub total_mass_grams: f64,
    #[serde(default)]
    pub missing_components: Vec<String>,
    #[serde(default)]
    pub material_warnings: Vec<String>,
    #[serde(default)]
    pub all_materials_verified: bool,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub unverified_material_components: Vec<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub verified_total_mass_grams: Option<f64>,
    pub elapsed_ms: f64,
}

impl AssemblyDocument {
    /// Builds a lightweight GPU-instancing manifest using the SHA-256 content-addressable cache
    /// so duplicate standard parts (e.g. 48× DIN 912 bolts) build & tessellate **once**!
    pub fn build_lightweight(&self, deflection_mm: f64) -> LightweightAssemblySummary {
        let t0 = Instant::now();
        if !self.assembly_features.is_empty() {
            let out = self.solve_and_build(deflection_mm);
            let mut instances = Vec::with_capacity(out.components.len());
            let mut unique_keys = std::collections::HashSet::new();
            for (idx, c) in out.components.iter().enumerate() {
                let key_str = format!("geom:{:016x}", c.geometry_key);
                unique_keys.insert(key_str.clone());
                let (bmin, bmax) = if idx < out.component_parts.len() {
                    let mp = out.component_parts[idx].solid.mass_properties();
                    (mp.bbox_min, mp.bbox_max)
                } else {
                    ([0.0; 3], [0.0; 3])
                };
                instances.push(LightweightInstanceDesc {
                    component_id: c.id,
                    name: c.name.clone(),
                    content_key: key_str,
                    translation_mm: c.translation_mm,
                    rotation_deg: c.rotation_deg,
                    bbox_min: bmin,
                    bbox_max: bmax,
                    mass_grams: c.mass_grams,
                    leaf_id: c.leaf_id.clone(),
                    material_status: c.material_status,
                    verified_material: c.verified_material,
                    verified_mass_grams: c.verified_mass_grams,
                    source_drift_detected: c.source_drift_detected,
                });
            }
            return LightweightAssemblySummary {
                assembly_name: self.name.clone(),
                instances,
                unique_mesh_keys: unique_keys.len(),
                total_mass_grams: out.total_mass_grams,
                missing_components: out.missing_components,
                material_warnings: out.material_warnings,
                all_materials_verified: out.all_materials_verified,
                unverified_material_components: out.unverified_material_components,
                verified_total_mass_grams: out.verified_total_mass_grams,
                elapsed_ms: t0.elapsed().as_secs_f64() * 1000.0,
            };
        }

        let mut diagnostics = Vec::new();
        let mut working_asm_owned: Option<AssemblyDocument> = None;
        if !self.in_context_links.is_empty() {
            let mut cloned = self.clone();
            let _ = resolve_in_context_links(&mut cloned, deflection_mm, &mut diagnostics);
            working_asm_owned = Some(cloned);
        }
        let active_asm: &AssemblyDocument = working_asm_owned.as_ref().unwrap_or(self);
        let flattened = flatten_assembly_for_solve(active_asm);
        let SolvedKinematics { pos, rot, .. } =
            self.solve_flattened_kinematics(&flattened, &mut diagnostics);

        #[derive(Clone)]
        struct LwInstSeed {
            id: ComponentId,
            root_comp_id: ComponentId,
            group_tags: Vec<ComponentId>,
            last_pattern_depth: Option<usize>,
            desc: LightweightInstanceDesc,
        }

        let deflection_bits = deflection_mm.to_bits();
        let mut seeds: Vec<LwInstSeed> = Vec::new();
        let mut missing_components: Vec<String> = Vec::new();
        let mut material_warnings: Vec<String> = Vec::new();
        let mut unverified_material_components: Vec<String> = Vec::new();
        for comp in &flattened.components {
            let base_leaf_id = format!("{}#0", comp.leaf_path);
            let solved_t = *pos.get(&comp.id).unwrap_or(&comp.translation_mm);
            let solved_r = *rot.get(&comp.id).unwrap_or(&comp.rotation_deg);
            match comp.source {
                ComponentSource::EmbeddedPart(doc) => {
                    // Use content-bound assembly cache whenever the embedded part has external
                    // linked CAD sources so same-size + same-mtime replacements invalidate cleanly!
                    let emb_result: Option<(String, MassProperties, Option<crate::RebuildOutput>)> =
                        if doc.has_external_linked_cad_sources() {
                            let sha = embedded_part_geometry_sha256(doc);
                            let key = SolidCacheKey::EmbeddedPart {
                                sha256: sha.clone(),
                            };
                            let key_str = format!("emb_content_v2:{sha}:{:.6}", deflection_mm);
                            if let Some((_, mp, _, _, _)) =
                                lookup_cached_part(&key, deflection_bits)
                            {
                                Some((key_str, mp, None))
                            } else {
                                record_cache_miss();
                                let out = doc.rebuild(deflection_mm);
                                if let Some(ref s) = out.solid {
                                    let raw_diags: Vec<String> =
                                        out.diagnostics.iter().map(|d| d.message.clone()).collect();
                                    insert_cached_part(
                                        key,
                                        s,
                                        out.mass_props,
                                        Some((deflection_bits, out.mesh.clone())),
                                        raw_diags,
                                        None,
                                    );
                                    let mp = out.mass_props;
                                    Some((key_str, mp, Some(out)))
                                } else {
                                    None
                                }
                            }
                        } else {
                            crate::cache::rebuild_cached(doc, deflection_mm).map(|art| {
                                if art.has_errors {
                                    for fd in art.diagnostics.iter() {
                                        diagnostics.push(format!(
                                            "Komponente '{}': Feature #{} ({:?}): {}",
                                            comp.display_name,
                                            fd.feature_id,
                                            fd.severity,
                                            fd.message
                                        ));
                                    }
                                }
                                (art.content_key, art.mass_props, None)
                            })
                        };

                    if let Some((content_key, mp, rebuild_out_opt)) = emb_result {
                        let resolved = resolve_embedded_component_material(
                            &comp.display_name,
                            doc,
                            comp.material,
                            comp.material_override_source_sha256.as_deref(),
                            rebuild_out_opt.as_ref(),
                            Some(&mp),
                        );
                        if let Some(ref warn) = resolved.warning {
                            material_warnings.push(warn.clone());
                            unverified_material_components
                                .push(format!("{} ({base_leaf_id})", comp.display_name));
                        }
                        let verified_mass_grams = if resolved.material_status.is_verified()
                            && !resolved.source_drift_detected
                        {
                            resolved
                                .density_g_cm3
                                .map(|d| mp.volume_mm3 * 1e-3 * d)
                                .filter(|m| m.is_finite())
                        } else {
                            None
                        };
                        let mass_g = verified_mass_grams.unwrap_or(0.0);
                        let (w_min, w_max) =
                            transform_aabb(mp.bbox_min, mp.bbox_max, solved_t, solved_r);
                        seeds.push(LwInstSeed {
                            id: comp.id,
                            root_comp_id: comp.root_comp_id,
                            group_tags: comp.group_tags.clone(),
                            last_pattern_depth: None,
                            desc: LightweightInstanceDesc {
                                component_id: comp.id,
                                name: comp.display_name.clone(),
                                content_key,
                                translation_mm: solved_t,
                                rotation_deg: solved_r,
                                bbox_min: w_min,
                                bbox_max: w_max,
                                mass_grams: mass_g,
                                leaf_id: base_leaf_id,
                                material_status: resolved.material_status,
                                verified_material: resolved.verified_material,
                                verified_mass_grams,
                                source_drift_detected: resolved.source_drift_detected,
                            },
                        });
                    } else {
                        missing_components.push(format!(
                            "{} (ID {}): eingebettetes Bauteil erzeugte keinen gueltigen Volumenkoerper",
                            comp.display_name, comp.id
                        ));
                    }
                }
                ComponentSource::StepFile { path } => {
                    let key_opt = step_file_cache_key(path);
                    let cached_hit = key_opt
                        .as_ref()
                        .and_then(|key| lookup_cached_part(key, deflection_bits))
                        .and_then(|(_, mp, _, _, step_mat_opt)| {
                            let step_info = step_mat_opt.or_else(|| {
                                key_opt.as_ref().and_then(|k| {
                                    resolve_or_cache_step_material_for_ldr_hit(
                                        path,
                                        k,
                                        mp.volume_mm3,
                                        mp.num_faces,
                                    )
                                })
                            })?;
                            let key_str = format!(
                                "step_content_v2:{:016x}:{:.6}",
                                hash_solid_cache_key(key_opt.as_ref()?),
                                deflection_mm
                            );
                            Some((mp, step_info, key_str))
                        });

                    let loaded = if let Some(hit) = cached_hit {
                        Ok(hit)
                    } else {
                        if key_opt.is_some() {
                            record_cache_miss();
                        }
                        import_cad_snapshot_and_resolve_material(path).map(
                            |(s, mp, actual_key, step_info)| {
                                insert_cached_part(
                                    actual_key.clone(),
                                    &s,
                                    mp,
                                    None,
                                    Vec::new(),
                                    Some(step_info.clone()),
                                );
                                let key_str = format!(
                                    "step_content_v2:{:016x}:{:.6}",
                                    hash_solid_cache_key(&actual_key),
                                    deflection_mm
                                );
                                (mp, step_info, key_str)
                            },
                        )
                    };

                    match loaded {
                        Ok((mp, step_info, key_str)) => {
                            let resolved = resolve_step_component_material(
                                &comp.display_name,
                                path,
                                comp.material,
                                comp.material_override_source_sha256.as_deref(),
                                &step_info,
                            );
                            if let Some(ref warn) = resolved.warning {
                                material_warnings.push(warn.clone());
                                unverified_material_components
                                    .push(format!("{} ({base_leaf_id})", comp.display_name));
                            }
                            let verified_mass_grams = if resolved.material_status.is_verified()
                                && !resolved.source_drift_detected
                            {
                                resolved
                                    .density_g_cm3
                                    .map(|d| mp.volume_mm3 * 1e-3 * d)
                                    .filter(|m| m.is_finite())
                            } else {
                                None
                            };
                            let mass_g = verified_mass_grams.unwrap_or(0.0);
                            let (w_min, w_max) =
                                transform_aabb(mp.bbox_min, mp.bbox_max, solved_t, solved_r);
                            seeds.push(LwInstSeed {
                                id: comp.id,
                                root_comp_id: comp.root_comp_id,
                                group_tags: comp.group_tags.clone(),
                                last_pattern_depth: None,
                                desc: LightweightInstanceDesc {
                                    component_id: comp.id,
                                    name: comp.display_name.clone(),
                                    content_key: key_str,
                                    translation_mm: solved_t,
                                    rotation_deg: solved_r,
                                    bbox_min: w_min,
                                    bbox_max: w_max,
                                    mass_grams: mass_g,
                                    leaf_id: base_leaf_id,
                                    material_status: resolved.material_status,
                                    verified_material: resolved.verified_material,
                                    verified_mass_grams,
                                    source_drift_detected: resolved.source_drift_detected,
                                },
                            });
                        }
                        Err(e) => {
                            missing_components.push(format!(
                                "{}: STEP-Import fehlgeschlagen ('{}': {e})",
                                comp.display_name,
                                path.display()
                            ));
                            material_warnings.push(format!(
                                "{}: kein verifizierter Werkstoff — externe CAD-Datei '{}' nicht lesbar ({e})",
                                comp.display_name,
                                path.display()
                            ));
                            unverified_material_components
                                .push(format!("{} ({base_leaf_id})", comp.display_name));
                        }
                    }
                }
                ComponentSource::SubAssembly(sub) => {
                    let sub_lw = sub.build_lightweight(deflection_mm);
                    for mc in sub_lw.missing_components {
                        missing_components.push(format!("{} > {}", comp.display_name, mc));
                    }
                    for mw in sub_lw.material_warnings {
                        material_warnings.push(format!("{} > {}", comp.display_name, mw));
                    }
                    for uv in sub_lw.unverified_material_components {
                        unverified_material_components
                            .push(format!("{} > {}", comp.display_name, uv));
                    }
                    let q_parent = Quat::from_euler_xyz_deg(solved_r);
                    for inst in sub_lw.instances {
                        let child_t = v3_add(solved_t, q_parent.rot_vec(inst.translation_mm));
                        let child_rot = q_parent
                            .mul(Quat::from_euler_xyz_deg(inst.rotation_deg))
                            .normalized()
                            .to_euler_xyz_deg();
                        let (w_min, w_max) =
                            transform_aabb(inst.bbox_min, inst.bbox_max, solved_t, solved_r);
                        let nested_leaf_id = format!("{}/{}", comp.leaf_path, inst.leaf_id);
                        seeds.push(LwInstSeed {
                            id: comp.id,
                            root_comp_id: comp.root_comp_id,
                            group_tags: comp.group_tags.clone(),
                            last_pattern_depth: None,
                            desc: LightweightInstanceDesc {
                                component_id: comp.id,
                                name: format!("{} > {}", comp.display_name, inst.name),
                                content_key: inst.content_key,
                                translation_mm: child_t,
                                rotation_deg: child_rot,
                                bbox_min: w_min,
                                bbox_max: w_max,
                                mass_grams: inst.mass_grams,
                                leaf_id: nested_leaf_id,
                                material_status: inst.material_status,
                                verified_material: inst.verified_material,
                                verified_mass_grams: inst.verified_mass_grams,
                                source_drift_detected: inst.source_drift_detected,
                            },
                        });
                    }
                }
            }
        }

        let mut next_pattern_comp_id: ComponentId = seeds
            .iter()
            .map(|s| s.id)
            .chain(active_asm.components.iter().map(|c| c.id))
            .max()
            .unwrap_or(0)
            .saturating_add(1);
        let mut staged_patterns: Vec<(usize, AssemblyPattern)> = flattened
            .propagated_patterns
            .into_iter()
            .map(|(pat, anchor_info, p_depth)| {
                let resolved_pat = match anchor_info {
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
                };
                (p_depth, resolved_pat)
            })
            .collect();
        staged_patterns.sort_by_key(|a| std::cmp::Reverse(a.0));
        for pat in &active_asm.patterns {
            staged_patterns.push((0, pat.clone()));
        }

        for (stage_depth, pat) in &staged_patterns {
            let src_id = pat.source_component_id();
            let src_indices: Vec<usize> = seeds
                .iter()
                .enumerate()
                .filter(|(_, s)| {
                    s.last_pattern_depth.is_none_or(|d| d > *stage_depth)
                        && (s.id == src_id
                            || s.group_tags.contains(&src_id)
                            || (*stage_depth == 0 && s.root_comp_id == src_id))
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
                        continue;
                    }
                    let c1 = (*count_1).clamp(1, 128);
                    let c2 = (*count_2).clamp(1, 128);
                    if c1.saturating_mul(c2) > 128 {
                        continue;
                    }
                    let d1 = v3_norm(*dir_1);
                    let d2 = if c2 > 1 { v3_norm(*dir_2) } else { [0.0; 3] };
                    let mut inst_num = 1usize;
                    let mut appended = Vec::new();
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
                                let src = &seeds[si];
                                let id = next_pattern_comp_id;
                                next_pattern_comp_id = next_pattern_comp_id.saturating_add(1);
                                let inst_leaf_id = format!(
                                    "{}/linpat_{}#{}",
                                    src.desc.leaf_id,
                                    pat.id(),
                                    inst_num - 1
                                );
                                let inst_name =
                                    format!("{} [{} #{}]", src.desc.name, name, inst_num);
                                if src.desc.verified_mass_grams.is_none()
                                    || src.desc.source_drift_detected
                                    || !src.desc.material_status.is_verified()
                                {
                                    unverified_material_components
                                        .push(format!("{inst_name} ({inst_leaf_id})"));
                                }
                                appended.push(LwInstSeed {
                                    id,
                                    root_comp_id: src.root_comp_id,
                                    group_tags: src.group_tags.clone(),
                                    last_pattern_depth: Some(*stage_depth),
                                    desc: LightweightInstanceDesc {
                                        component_id: id,
                                        name: inst_name,
                                        content_key: src.desc.content_key.clone(),
                                        translation_mm: v3_add(src.desc.translation_mm, offset),
                                        rotation_deg: src.desc.rotation_deg,
                                        bbox_min: v3_add(src.desc.bbox_min, offset),
                                        bbox_max: v3_add(src.desc.bbox_max, offset),
                                        mass_grams: src.desc.mass_grams,
                                        leaf_id: inst_leaf_id,
                                        material_status: src.desc.material_status,
                                        verified_material: src.desc.verified_material,
                                        verified_mass_grams: src.desc.verified_mass_grams,
                                        source_drift_detected: src.desc.source_drift_detected,
                                    },
                                });
                            }
                        }
                    }
                    seeds.extend(appended);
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
                    let mut appended = Vec::new();
                    for i in 1..cnt {
                        let theta = step_rad * (i as f64);
                        let q_rot =
                            Quat::from_rotvec([ax[0] * theta, ax[1] * theta, ax[2] * theta]);
                        let delta_t = v3_sub(*axis_origin, q_rot.rot_vec(*axis_origin));
                        let delta_euler = q_rot.to_euler_xyz_deg();
                        for &si in &src_indices {
                            let src = &seeds[si];
                            let id = next_pattern_comp_id;
                            next_pattern_comp_id = next_pattern_comp_id.saturating_add(1);
                            let (w_min, w_max) = transform_aabb(
                                src.desc.bbox_min,
                                src.desc.bbox_max,
                                delta_t,
                                delta_euler,
                            );
                            let inst_rot = q_rot
                                .mul(Quat::from_euler_xyz_deg(src.desc.rotation_deg))
                                .normalized()
                                .to_euler_xyz_deg();
                            let inst_leaf_id =
                                format!("{}/circpat_{}#{}", src.desc.leaf_id, pat.id(), i);
                            let inst_name = format!("{} [{} #{}]", src.desc.name, name, i + 1);
                            if src.desc.verified_mass_grams.is_none()
                                || src.desc.source_drift_detected
                                || !src.desc.material_status.is_verified()
                            {
                                unverified_material_components
                                    .push(format!("{inst_name} ({inst_leaf_id})"));
                            }
                            appended.push(LwInstSeed {
                                id,
                                root_comp_id: src.root_comp_id,
                                group_tags: src.group_tags.clone(),
                                last_pattern_depth: Some(*stage_depth),
                                desc: LightweightInstanceDesc {
                                    component_id: id,
                                    name: inst_name,
                                    content_key: src.desc.content_key.clone(),
                                    translation_mm: v3_add(
                                        delta_t,
                                        q_rot.rot_vec(src.desc.translation_mm),
                                    ),
                                    rotation_deg: inst_rot,
                                    bbox_min: w_min,
                                    bbox_max: w_max,
                                    mass_grams: src.desc.mass_grams,
                                    leaf_id: inst_leaf_id,
                                    material_status: src.desc.material_status,
                                    verified_material: src.desc.verified_material,
                                    verified_mass_grams: src.desc.verified_mass_grams,
                                    source_drift_detected: src.desc.source_drift_detected,
                                },
                            });
                        }
                    }
                    seeds.extend(appended);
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
                        continue;
                    }
                    let n = v3_norm(*plane_normal);
                    let mut appended = Vec::new();
                    for &si in &src_indices {
                        let src = &seeds[si];
                        let id = next_pattern_comp_id;
                        next_pattern_comp_id = next_pattern_comp_id.saturating_add(1);
                        let (w_min, w_max) =
                            reflect_aabb(src.desc.bbox_min, src.desc.bbox_max, *plane_origin, n);
                        let inst_leaf_id = format!("{}/mirror_{}#1", src.desc.leaf_id, pat.id());
                        let inst_name = format!("{} [{}]", src.desc.name, name);
                        if src.desc.verified_mass_grams.is_none()
                            || src.desc.source_drift_detected
                            || !src.desc.material_status.is_verified()
                        {
                            unverified_material_components
                                .push(format!("{inst_name} ({inst_leaf_id})"));
                        }
                        appended.push(LwInstSeed {
                            id,
                            root_comp_id: src.root_comp_id,
                            group_tags: src.group_tags.clone(),
                            last_pattern_depth: Some(*stage_depth),
                            desc: LightweightInstanceDesc {
                                component_id: id,
                                name: inst_name,
                                content_key: format!("mirror:{}", src.desc.content_key),
                                translation_mm: reflect_point(
                                    src.desc.translation_mm,
                                    *plane_origin,
                                    n,
                                ),
                                rotation_deg: src.desc.rotation_deg,
                                bbox_min: w_min,
                                bbox_max: w_max,
                                mass_grams: src.desc.mass_grams,
                                leaf_id: inst_leaf_id,
                                material_status: src.desc.material_status,
                                verified_material: src.desc.verified_material,
                                verified_mass_grams: src.desc.verified_mass_grams,
                                source_drift_detected: src.desc.source_drift_detected,
                            },
                        });
                    }
                    seeds.extend(appended);
                }
            }
        }

        let mut instances = Vec::with_capacity(seeds.len());
        let mut unique_keys = std::collections::HashSet::new();
        let mut verified_mass_sum = 0.0_f64;
        let mut all_inst_verified = true;
        for s in seeds {
            if s.desc.material_status.is_verified()
                && !s.desc.source_drift_detected
                && s.desc.verified_mass_grams.is_some()
            {
                if let Some(vm) = s.desc.verified_mass_grams {
                    verified_mass_sum += vm;
                }
            } else {
                all_inst_verified = false;
            }
            unique_keys.insert(s.desc.content_key.clone());
            instances.push(s.desc);
        }
        let all_materials_verified = all_inst_verified && unverified_material_components.is_empty();
        let verified_total_mass_grams = if all_materials_verified {
            Some(verified_mass_sum)
        } else {
            None
        };
        let total_mass = verified_total_mass_grams.unwrap_or(0.0);
        LightweightAssemblySummary {
            assembly_name: self.name.clone(),
            instances,
            unique_mesh_keys: unique_keys.len(),
            total_mass_grams: total_mass,
            missing_components,
            material_warnings,
            all_materials_verified,
            unverified_material_components,
            verified_total_mass_grams,
            elapsed_ms: t0.elapsed().as_secs_f64() * 1000.0,
        }
    }
}

#[cfg(test)]
#[path = "assembly_tests.rs"]
mod tests;
