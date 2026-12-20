//! Portable `.hcproj` CAD Project Package (standard PKWARE ZIP container with SHA-256 integrity).
//!
//! Layout inside `<name>.hcproj`:
//! - `manifest.json`         – project metadata, format version, embedded STEP mapping & SHA-256 inventory
//! - `parts/<name>.hcad`     – parametric PartDocument with portable relative `imports/...` paths
//! - `imports/<step_file>`   – embedded copy of EVERY external STEP file referenced by `ImportedStep`
//! - `drawings/drawing.hcdrw`– technical drawing configuration, manual dimensions & audit history
//! - `assembly/assembly.hcasm` – optional 6-DOF assembly document
//! - `history/revisions.json`– consolidated revision audit trail

use crate::assembly::{AssemblyDocument, ComponentSource};
use crate::drawing::{sha256_hex, DrawingDocument, DrawingRevisionEntry};
use crate::{CoreError, FeatureKind, PartDocument};
use flate2::read::DeflateDecoder;
use flate2::write::DeflateEncoder;
use flate2::Compression;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::io::{Read, Write as _};
use std::path::{Path, PathBuf};

pub const PROJECT_PACKAGE_VERSION: u32 = 1;
/// Maximum total uncompressed payload allowed across all entries in a `.hcproj` ZIP archive (128 MiB).
pub const MAX_TOTAL_UNCOMPRESSED_BYTES: usize = 128 * 1024 * 1024;
/// Maximum uncompressed size allowed for a single entry in a `.hcproj` ZIP archive (128 MiB).
pub const MAX_ENTRY_BYTES: usize = 128 * 1024 * 1024;

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ProjectManifest {
    pub schema_version: u32,
    pub project_name: String,
    pub created_utc_epoch_s: u64,
    pub active_part_entry: String,
    pub drawing_entry: Option<String>,
    pub assembly_entry: Option<String>,
    /// Map of archive path (e.g. `"imports/flansch.step"`) -> SHA-256 hex digest.
    pub sha256_inventory: BTreeMap<String, String>,
}

#[derive(Debug, Clone)]
pub struct ProjectPackage {
    pub project_name: String,
    pub part: PartDocument,
    pub drawing: Option<DrawingDocument>,
    pub assembly: Option<AssemblyDocument>,
    pub revisions: Vec<DrawingRevisionEntry>,
    /// Workspace directory where embedded external imports were extracted (if opened from `.hcproj`).
    pub extracted_dir: Option<PathBuf>,
}

impl ProjectPackage {
    pub fn from_part(
        part: PartDocument,
        drawing: Option<DrawingDocument>,
        assembly: Option<AssemblyDocument>,
    ) -> Self {
        let revisions = drawing
            .as_ref()
            .map(|d| d.revision_history.clone())
            .unwrap_or_default();
        Self {
            project_name: part.name.clone(),
            part,
            drawing,
            assembly,
            revisions,
            extracted_dir: None,
        }
    }

    /// Saves a self-contained portable `.hcproj` ZIP archive, embedding raw bytes of every
    /// referenced `ImportedStep` file under `imports/` so moving/deleting source files or opening
    /// on another Windows/macOS/Linux PC never breaks external geometry references.
    pub fn save_hcproj(&self, path: &Path) -> Result<ProjectManifest, CoreError> {
        let mut entries: Vec<(String, Vec<u8>)> = Vec::new();
        let mut inventory: BTreeMap<String, String> = BTreeMap::new();

        let mut portable_part = self.part.clone();
        let mut used_import_names: BTreeMap<String, usize> = BTreeMap::new();

        embed_part_steps(
            &mut portable_part,
            &mut used_import_names,
            &mut inventory,
            &mut entries,
        )?;

        let safe_part_name: String = self
            .project_name
            .chars()
            .map(|c| {
                if c.is_ascii_alphanumeric() || c == '_' || c == '-' {
                    c
                } else {
                    '_'
                }
            })
            .collect();
        let part_entry = format!(
            "parts/{}.hcad",
            if safe_part_name.is_empty() {
                "Part1"
            } else {
                &safe_part_name
            }
        );
        let part_bytes = serde_json::to_vec_pretty(&portable_part)?;
        inventory.insert(part_entry.clone(), sha256_hex(&part_bytes));
        entries.push((part_entry.clone(), part_bytes));

        let drawing_entry = if let Some(ref drw) = self.drawing {
            let e = "drawings/drawing.hcdrw".to_string();
            let bytes = serde_json::to_vec_pretty(drw)?;
            inventory.insert(e.clone(), sha256_hex(&bytes));
            entries.push((e.clone(), bytes));
            Some(e)
        } else {
            None
        };

        let assembly_entry = if let Some(ref asm) = self.assembly {
            let mut portable_asm = asm.clone();
            embed_assembly_steps(
                &mut portable_asm,
                &mut used_import_names,
                &mut inventory,
                &mut entries,
            )?;
            let e = "assembly/assembly.hcasm".to_string();
            let bytes = serde_json::to_vec_pretty(&portable_asm)?;
            inventory.insert(e.clone(), sha256_hex(&bytes));
            entries.push((e.clone(), bytes));
            Some(e)
        } else {
            None
        };

        let rev_entry = "history/revisions.json".to_string();
        let rev_bytes = serde_json::to_vec_pretty(&self.revisions)?;
        inventory.insert(rev_entry.clone(), sha256_hex(&rev_bytes));
        entries.push((rev_entry, rev_bytes));

        let now_s = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map(|d| d.as_secs())
            .unwrap_or(0);
        let manifest = ProjectManifest {
            schema_version: PROJECT_PACKAGE_VERSION,
            project_name: self.project_name.clone(),
            created_utc_epoch_s: now_s,
            active_part_entry: part_entry,
            drawing_entry,
            assembly_entry,
            sha256_inventory: inventory,
        };
        let manifest_bytes = serde_json::to_vec_pretty(&manifest)?;

        let mut all_entries = Vec::with_capacity(entries.len() + 1);
        all_entries.push(("manifest.json".to_string(), manifest_bytes));
        all_entries.extend(entries);

        let mut total_uncompressed: usize = 0;
        for (ename, edata) in &all_entries {
            if edata.len() > MAX_ENTRY_BYTES {
                return Err(CoreError::InvalidDocument(format!(
                    ".hcproj Eintrag '{ename}' ueberschreitet maximale Groesse ({} > {MAX_ENTRY_BYTES} Bytes)",
                    edata.len()
                )));
            }
            total_uncompressed = total_uncompressed
                .checked_add(edata.len())
                .filter(|&tot| tot <= MAX_TOTAL_UNCOMPRESSED_BYTES)
                .ok_or_else(|| {
                    CoreError::InvalidDocument(format!(
                        ".hcproj Gesamtdatenmenge ueberschreitet Limit ({MAX_TOTAL_UNCOMPRESSED_BYTES} Bytes)"
                    ))
                })?;
        }

        let zip_bytes = write_zip_deflate(&all_entries)?;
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
            .unwrap_or("project");
        let tmp_path = path.with_file_name(format!(".{stem}.{}.{seq}.tmp", std::process::id()));
        std::fs::write(&tmp_path, &zip_bytes)?;
        if let Err(e) = std::fs::rename(&tmp_path, path) {
            let _ = std::fs::remove_file(&tmp_path);
            return Err(e.into());
        }
        Ok(manifest)
    }

    /// Opens a `.hcproj` archive, verifies every file's SHA-256 digest against `manifest.json`,
    /// extracts embedded STEP imports into `extract_dir`, and remaps `ImportedStep` paths so the
    /// project rebuilds cleanly with zero dependency on the original author's filesystem.
    pub fn open_hcproj(path: &Path, extract_dir: &Path) -> Result<Self, CoreError> {
        let meta = std::fs::metadata(path)?;
        if meta.len() > (MAX_TOTAL_UNCOMPRESSED_BYTES as u64).saturating_add(16 * 1024 * 1024) {
            return Err(CoreError::InvalidDocument(format!(
                ".hcproj Archiv ueberschreitet die zulaessige Dateigroesse ({} Bytes)",
                meta.len()
            )));
        }
        let raw = std::fs::read(path)?;
        let files = read_zip_archive(&raw).map_err(CoreError::InvalidDocument)?;

        let manifest_bytes = files.get("manifest.json").ok_or_else(|| {
            CoreError::InvalidDocument("manifest.json fehlt im .hcproj Paket".into())
        })?;
        let manifest: ProjectManifest = serde_json::from_slice(manifest_bytes)?;
        if manifest.schema_version > PROJECT_PACKAGE_VERSION {
            return Err(CoreError::UnsupportedVersion {
                found: manifest.schema_version,
                supported: PROJECT_PACKAGE_VERSION,
            });
        }

        // Require primary manifest entries to be covered by the SHA-256 inventory
        if !manifest
            .sha256_inventory
            .contains_key(&manifest.active_part_entry)
        {
            return Err(CoreError::InvalidDocument(format!(
                "Aktives Teil '{}' fehlt im SHA-256-Inventar",
                manifest.active_part_entry
            )));
        }
        if let Some(ref d_entry) = manifest.drawing_entry {
            if !manifest.sha256_inventory.contains_key(d_entry) {
                return Err(CoreError::InvalidDocument(format!(
                    "Zeichnung '{d_entry}' fehlt im SHA-256-Inventar"
                )));
            }
        }
        if let Some(ref a_entry) = manifest.assembly_entry {
            if !manifest.sha256_inventory.contains_key(a_entry) {
                return Err(CoreError::InvalidDocument(format!(
                    "Baugruppe '{a_entry}' fehlt im SHA-256-Inventar"
                )));
            }
        }
        if files.contains_key("history/revisions.json")
            && !manifest
                .sha256_inventory
                .contains_key("history/revisions.json")
        {
            return Err(CoreError::InvalidDocument(
                "Unverifizierter Revisionsverlauf 'history/revisions.json' fehlt im SHA-256-Inventar"
                    .into(),
            ));
        }

        // Verify SHA-256 integrity of every archived asset
        for (entry_name, expected_sha) in &manifest.sha256_inventory {
            let bytes = files.get(entry_name).ok_or_else(|| {
                CoreError::InvalidDocument(format!("Fehlender Paket-Eintrag: {entry_name}"))
            })?;
            let actual_sha = sha256_hex(bytes);
            if actual_sha != *expected_sha {
                return Err(CoreError::InvalidDocument(format!(
                    "SHA-256 Pruefsummenfehler fuer '{entry_name}' (erwartet {expected_sha}, erhalten {actual_sha})"
                )));
            }
        }

        // Extract ONLY verified embedded imports safely (preventing path traversal & unverified drops)
        std::fs::create_dir_all(extract_dir)?;
        for (entry_name, bytes) in &files {
            if let Some(fname) = entry_name.strip_prefix("imports/") {
                if !manifest.sha256_inventory.contains_key(entry_name) {
                    return Err(CoreError::InvalidDocument(format!(
                        "Unverifizierter Import-Eintrag nicht im SHA-256-Inventar: {entry_name}"
                    )));
                }
                if !is_safe_import_filename(fname) {
                    return Err(CoreError::InvalidDocument(format!(
                        "Ungueltiger Import-Pfad im Paket: {entry_name}"
                    )));
                }
                let imp_dir = extract_dir.join("imports");
                std::fs::create_dir_all(&imp_dir)?;
                std::fs::write(imp_dir.join(fname), bytes)?;
            }
        }

        let part_bytes = files.get(&manifest.active_part_entry).ok_or_else(|| {
            CoreError::InvalidDocument(format!(
                "Aktives Teil '{}' fehlt im Paket",
                manifest.active_part_entry
            ))
        })?;
        let mut part = PartDocument::from_json_str(
            std::str::from_utf8(part_bytes)
                .map_err(|e| CoreError::InvalidDocument(format!("Ungueltiges UTF-8: {e}")))?,
        )?;

        // Remap portable `imports/<file>` references to extracted local paths (rejecting traversal/host paths)
        remap_part_steps(&mut part, extract_dir, &manifest.sha256_inventory)?;

        let drawing = if let Some(ref d_entry) = manifest.drawing_entry {
            if let Some(b) = files.get(d_entry) {
                let s = std::str::from_utf8(b)
                    .map_err(|e| CoreError::InvalidDocument(format!("Drawing UTF-8: {e}")))?;
                Some(DrawingDocument::from_json_str(s)?)
            } else {
                None
            }
        } else {
            None
        };

        let assembly = if let Some(ref a_entry) = manifest.assembly_entry {
            if let Some(b) = files.get(a_entry) {
                let s = std::str::from_utf8(b)
                    .map_err(|e| CoreError::InvalidDocument(format!("Assembly UTF-8: {e}")))?;
                let mut asm = AssemblyDocument::from_json_str(s)?;
                remap_assembly_steps(&mut asm, extract_dir, &manifest.sha256_inventory)?;
                Some(asm)
            } else {
                None
            }
        } else {
            None
        };

        let revisions = if let Some(b) = files.get("history/revisions.json") {
            serde_json::from_slice::<Vec<DrawingRevisionEntry>>(b).map_err(|e| {
                CoreError::InvalidDocument(format!(
                    "Ungueltiger Revisionsverlauf 'history/revisions.json': {e}"
                ))
            })?
        } else {
            Vec::new()
        };

        Ok(Self {
            project_name: manifest.project_name,
            part,
            drawing,
            assembly,
            revisions,
            extracted_dir: Some(extract_dir.to_path_buf()),
        })
    }
}

fn sanitize_import_filename(raw: &str, fallback: &str) -> String {
    let mut s: String = raw
        .chars()
        .map(|c| {
            if c.is_ascii_alphanumeric() || matches!(c, '_' | '-' | '.') {
                c
            } else {
                '_'
            }
        })
        .collect();
    while s.contains("..") {
        s = s.replace("..", "_");
    }
    let trimmed = s.trim_matches(|c| c == '.' || c == '_');
    if !trimmed.is_empty() && is_safe_import_filename(trimmed) {
        trimmed.to_string()
    } else {
        fallback.to_string()
    }
}

fn embed_step_file(
    src_path: &mut PathBuf,
    fallback_name: String,
    used_import_names: &mut BTreeMap<String, usize>,
    inventory: &mut BTreeMap<String, String>,
    entries: &mut Vec<(String, Vec<u8>)>,
) -> Result<(), CoreError> {
    let raw_bytes = std::fs::read(&*src_path).map_err(|e| {
        CoreError::InvalidDocument(format!(
            "Externes STEP '{}' konnte fuer Projektpaket nicht gelesen werden: {e}",
            src_path.display()
        ))
    })?;
    let raw_base = src_path
        .file_name()
        .map(|s| s.to_string_lossy().to_string())
        .unwrap_or_default();
    let safe_fallback = sanitize_import_filename(&fallback_name, "import.step");
    let base_name = sanitize_import_filename(&raw_base, &safe_fallback);

    let key_lower = base_name.to_ascii_lowercase();
    let mut idx = *used_import_names.get(&key_lower).unwrap_or(&0);
    let unique_name = loop {
        let candidate = if idx == 0 {
            base_name.clone()
        } else {
            format!("{idx}_{base_name}")
        };
        let rel_candidate_lower = format!("imports/{candidate}").to_ascii_lowercase();
        let collides = inventory
            .keys()
            .any(|k| k.to_ascii_lowercase() == rel_candidate_lower)
            || entries
                .iter()
                .any(|(k, _)| k.to_ascii_lowercase() == rel_candidate_lower);
        idx += 1;
        if !collides && is_safe_import_filename(&candidate) {
            break candidate;
        }
    };
    used_import_names.insert(key_lower, idx);

    let rel_entry = format!("imports/{unique_name}");
    inventory.insert(rel_entry.clone(), sha256_hex(&raw_bytes));
    entries.push((rel_entry.clone(), raw_bytes));
    *src_path = PathBuf::from(rel_entry);
    Ok(())
}

fn embed_part_steps(
    part: &mut PartDocument,
    used_import_names: &mut BTreeMap<String, usize>,
    inventory: &mut BTreeMap<String, String>,
    entries: &mut Vec<(String, Vec<u8>)>,
) -> Result<(), CoreError> {
    for feat in &mut part.features {
        if let FeatureKind::ImportedStep { path: src_path } = &mut feat.kind {
            embed_step_file(
                src_path,
                format!("import_{}.step", feat.id),
                used_import_names,
                inventory,
                entries,
            )?;
        }
    }
    Ok(())
}

fn embed_assembly_steps(
    asm: &mut AssemblyDocument,
    used_import_names: &mut BTreeMap<String, usize>,
    inventory: &mut BTreeMap<String, String>,
    entries: &mut Vec<(String, Vec<u8>)>,
) -> Result<(), CoreError> {
    for comp in &mut asm.components {
        match &mut comp.source {
            ComponentSource::StepFile { path: src_path } => {
                embed_step_file(
                    src_path,
                    format!("asm_comp_{}.step", comp.id),
                    used_import_names,
                    inventory,
                    entries,
                )?;
            }
            ComponentSource::EmbeddedPart(part) => {
                embed_part_steps(part, used_import_names, inventory, entries)?;
            }
            ComponentSource::SubAssembly(sub) => {
                embed_assembly_steps(sub, used_import_names, inventory, entries)?;
            }
        }
    }
    Ok(())
}

fn is_safe_import_filename(fname: &str) -> bool {
    !fname.is_empty()
        && fname != "."
        && fname != ".."
        && !fname.contains("..")
        && !fname.contains('/')
        && !fname.contains('\\')
        && !fname.contains('\0')
        && !fname.contains(':')
        && !Path::new(fname).is_absolute()
}

fn remap_step_path(
    step_path: &mut PathBuf,
    extract_dir: &Path,
    inventory: &BTreeMap<String, String>,
) -> Result<(), CoreError> {
    let raw = step_path.to_string_lossy();
    if step_path.is_absolute() || raw.contains('\\') || raw.contains('\0') {
        return Err(CoreError::InvalidDocument(format!(
            "Unsicherer STEP-Pfad im .hcproj Paket abgelehnt: '{}'",
            step_path.display()
        )));
    }
    let Some(fname) = raw.strip_prefix("imports/") else {
        return Err(CoreError::InvalidDocument(format!(
            "Externer STEP-Pfad ausserhalb von imports/ im .hcproj Paket abgelehnt: '{}'",
            step_path.display()
        )));
    };
    if !is_safe_import_filename(fname) {
        return Err(CoreError::InvalidDocument(format!(
            "Path-Traversal im STEP-Pfad abgelehnt: '{}'",
            step_path.display()
        )));
    }
    let canonical_key = format!("imports/{fname}");
    if !inventory.contains_key(&canonical_key) {
        return Err(CoreError::InvalidDocument(format!(
            "Referenzierter STEP-Import '{canonical_key}' fehlt im SHA-256-Inventar"
        )));
    }
    *step_path = extract_dir.join("imports").join(fname);
    Ok(())
}

fn remap_part_steps(
    part: &mut PartDocument,
    extract_dir: &Path,
    inventory: &BTreeMap<String, String>,
) -> Result<(), CoreError> {
    for feat in &mut part.features {
        if let FeatureKind::ImportedStep { path: step_path } = &mut feat.kind {
            remap_step_path(step_path, extract_dir, inventory)?;
        }
    }
    Ok(())
}

fn remap_assembly_steps(
    asm: &mut AssemblyDocument,
    extract_dir: &Path,
    inventory: &BTreeMap<String, String>,
) -> Result<(), CoreError> {
    for comp in &mut asm.components {
        match &mut comp.source {
            ComponentSource::StepFile { path: step_path } => {
                remap_step_path(step_path, extract_dir, inventory)?;
            }
            ComponentSource::EmbeddedPart(part) => {
                remap_part_steps(part, extract_dir, inventory)?;
            }
            ComponentSource::SubAssembly(sub) => {
                remap_assembly_steps(sub, extract_dir, inventory)?;
            }
        }
    }
    Ok(())
}

/// Standard IEEE 802.3 CRC-32 for PKWARE ZIP archive compatibility.
fn crc32_ieee(data: &[u8]) -> u32 {
    let mut crc = 0xFFFF_FFFFu32;
    for &b in data {
        crc ^= b as u32;
        for _ in 0..8 {
            if (crc & 1) != 0 {
                crc = (crc >> 1) ^ 0xEDB8_8320;
            } else {
                crc >>= 1;
            }
        }
    }
    !crc
}

/// Writes a standard PKWARE ZIP archive compressing compressible entries via DEFLATE (method 8)
/// and storing incompressible/tiny entries via STORE (method 0), while enforcing `MAX_ENTRY_BYTES`
/// and `MAX_TOTAL_UNCOMPRESSED_BYTES`.
fn write_zip_deflate(entries: &[(String, Vec<u8>)]) -> Result<Vec<u8>, CoreError> {
    let count = u16::try_from(entries.len()).map_err(|_| {
        CoreError::InvalidDocument("Zu viele Eintraege fuer Standard-ZIP (max 65535)".into())
    })?;
    let mut total_uncompressed: usize = 0;
    let mut out = Vec::new();
    let mut central = Vec::new();

    for (name, data) in entries {
        if data.len() > MAX_ENTRY_BYTES {
            return Err(CoreError::InvalidDocument(format!(
                ".hcproj Eintrag '{name}' ueberschreitet maximale Groesse ({} > {MAX_ENTRY_BYTES} Bytes)",
                data.len()
            )));
        }
        total_uncompressed = total_uncompressed
            .checked_add(data.len())
            .filter(|&tot| tot <= MAX_TOTAL_UNCOMPRESSED_BYTES)
            .ok_or_else(|| {
                CoreError::InvalidDocument(format!(
                    ".hcproj Gesamtdatenmenge ueberschreitet Limit ({MAX_TOTAL_UNCOMPRESSED_BYTES} Bytes)"
                ))
            })?;

        let name_b = name.as_bytes();
        let name_len = u16::try_from(name_b.len())
            .map_err(|_| CoreError::InvalidDocument(format!("ZIP-Dateiname zu lang: '{name}'")))?;
        let uncomp_size = u32::try_from(data.len()).map_err(|_| {
            CoreError::InvalidDocument(format!("ZIP-Eintrag '{name}' ueberschreitet 4 GiB"))
        })?;
        let local_offset = u32::try_from(out.len())
            .map_err(|_| CoreError::InvalidDocument("ZIP-Archiv ueberschreitet 4 GiB".into()))?;
        let crc = crc32_ieee(data);

        let deflated_opt = if data.len() >= 128 {
            let mut enc = DeflateEncoder::new(Vec::new(), Compression::default());
            if enc.write_all(data).is_ok() {
                enc.finish().ok().filter(|comp| comp.len() < data.len())
            } else {
                None
            }
        } else {
            None
        };
        let (method, payload): (u16, &[u8]) = match &deflated_opt {
            Some(comp) => (8u16, comp.as_slice()),
            None => (0u16, data.as_slice()),
        };
        let comp_size = u32::try_from(payload.len()).map_err(|_| {
            CoreError::InvalidDocument(format!("ZIP-Eintrag '{name}' ueberschreitet 4 GiB"))
        })?;

        // Local file header (PK\x03\x04)
        out.extend_from_slice(&0x0403_4B50u32.to_le_bytes());
        out.extend_from_slice(&20u16.to_le_bytes()); // version needed (2.0 supports DEFLATE)
        out.extend_from_slice(&0x0800u16.to_le_bytes()); // UTF-8 filename flag
        out.extend_from_slice(&method.to_le_bytes());
        out.extend_from_slice(&0u16.to_le_bytes()); // mod time
        out.extend_from_slice(&0x5421u16.to_le_bytes()); // mod date
        out.extend_from_slice(&crc.to_le_bytes());
        out.extend_from_slice(&comp_size.to_le_bytes());
        out.extend_from_slice(&uncomp_size.to_le_bytes());
        out.extend_from_slice(&name_len.to_le_bytes());
        out.extend_from_slice(&0u16.to_le_bytes()); // extra len
        out.extend_from_slice(name_b);
        out.extend_from_slice(payload);

        // Central directory header (PK\x01\x02)
        central.extend_from_slice(&0x0201_4B50u32.to_le_bytes());
        central.extend_from_slice(&20u16.to_le_bytes());
        central.extend_from_slice(&20u16.to_le_bytes());
        central.extend_from_slice(&0x0800u16.to_le_bytes());
        central.extend_from_slice(&method.to_le_bytes());
        central.extend_from_slice(&0u16.to_le_bytes());
        central.extend_from_slice(&0x5421u16.to_le_bytes());
        central.extend_from_slice(&crc.to_le_bytes());
        central.extend_from_slice(&comp_size.to_le_bytes());
        central.extend_from_slice(&uncomp_size.to_le_bytes());
        central.extend_from_slice(&name_len.to_le_bytes());
        central.extend_from_slice(&0u16.to_le_bytes());
        central.extend_from_slice(&0u16.to_le_bytes());
        central.extend_from_slice(&0u16.to_le_bytes());
        central.extend_from_slice(&0u16.to_le_bytes());
        central.extend_from_slice(&0u32.to_le_bytes());
        central.extend_from_slice(&local_offset.to_le_bytes());
        central.extend_from_slice(name_b);
    }

    let cd_offset = u32::try_from(out.len()).map_err(|_| {
        CoreError::InvalidDocument("ZIP Central-Directory Offset ueberschreitet 4 GiB".into())
    })?;
    let cd_size = u32::try_from(central.len()).map_err(|_| {
        CoreError::InvalidDocument("ZIP Central-Directory Groesse ueberschreitet 4 GiB".into())
    })?;
    out.extend_from_slice(&central);

    out.extend_from_slice(&0x0605_4B50u32.to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes());
    out.extend_from_slice(&count.to_le_bytes());
    out.extend_from_slice(&count.to_le_bytes());
    out.extend_from_slice(&cd_size.to_le_bytes());
    out.extend_from_slice(&cd_offset.to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes());
    Ok(out)
}

/// Writes a valid standard PKWARE ZIP (STORE, version 2.0) archive readable by OS tools & ZIP libraries.
#[cfg_attr(not(test), allow(dead_code))]
fn write_zip_store(entries: &[(String, Vec<u8>)]) -> Result<Vec<u8>, CoreError> {
    let count = u16::try_from(entries.len()).map_err(|_| {
        CoreError::InvalidDocument("Zu viele Eintraege fuer Standard-ZIP (max 65535)".into())
    })?;
    let mut out = Vec::new();
    let mut central = Vec::new();

    for (name, data) in entries {
        let name_b = name.as_bytes();
        let name_len = u16::try_from(name_b.len())
            .map_err(|_| CoreError::InvalidDocument(format!("ZIP-Dateiname zu lang: '{name}'")))?;
        let size = u32::try_from(data.len()).map_err(|_| {
            CoreError::InvalidDocument(format!("ZIP-Eintrag '{name}' ueberschreitet 4 GiB"))
        })?;
        let local_offset = u32::try_from(out.len())
            .map_err(|_| CoreError::InvalidDocument("ZIP-Archiv ueberschreitet 4 GiB".into()))?;
        let crc = crc32_ieee(data);

        // Local file header (PK\x03\x04)
        out.extend_from_slice(&0x0403_4B50u32.to_le_bytes());
        out.extend_from_slice(&20u16.to_le_bytes()); // version needed
        out.extend_from_slice(&0x0800u16.to_le_bytes()); // UTF-8 filename flag
        out.extend_from_slice(&0u16.to_le_bytes()); // method: STORE
        out.extend_from_slice(&0u16.to_le_bytes()); // mod time
        out.extend_from_slice(&0x5421u16.to_le_bytes()); // mod date
        out.extend_from_slice(&crc.to_le_bytes());
        out.extend_from_slice(&size.to_le_bytes());
        out.extend_from_slice(&size.to_le_bytes());
        out.extend_from_slice(&name_len.to_le_bytes());
        out.extend_from_slice(&0u16.to_le_bytes()); // extra len
        out.extend_from_slice(name_b);
        out.extend_from_slice(data);

        // Central directory header (PK\x01\x02)
        central.extend_from_slice(&0x0201_4B50u32.to_le_bytes());
        central.extend_from_slice(&20u16.to_le_bytes()); // version made by
        central.extend_from_slice(&20u16.to_le_bytes()); // version needed
        central.extend_from_slice(&0x0800u16.to_le_bytes()); // UTF-8 flag
        central.extend_from_slice(&0u16.to_le_bytes()); // method: STORE
        central.extend_from_slice(&0u16.to_le_bytes());
        central.extend_from_slice(&0x5421u16.to_le_bytes());
        central.extend_from_slice(&crc.to_le_bytes());
        central.extend_from_slice(&size.to_le_bytes());
        central.extend_from_slice(&size.to_le_bytes());
        central.extend_from_slice(&name_len.to_le_bytes());
        central.extend_from_slice(&0u16.to_le_bytes()); // extra len
        central.extend_from_slice(&0u16.to_le_bytes()); // comment len
        central.extend_from_slice(&0u16.to_le_bytes()); // disk start
        central.extend_from_slice(&0u16.to_le_bytes()); // internal attrs
        central.extend_from_slice(&0u32.to_le_bytes()); // external attrs
        central.extend_from_slice(&local_offset.to_le_bytes());
        central.extend_from_slice(name_b);
    }

    let cd_offset = u32::try_from(out.len()).map_err(|_| {
        CoreError::InvalidDocument("ZIP Central-Directory Offset ueberschreitet 4 GiB".into())
    })?;
    let cd_size = u32::try_from(central.len()).map_err(|_| {
        CoreError::InvalidDocument("ZIP Central-Directory Groesse ueberschreitet 4 GiB".into())
    })?;
    out.extend_from_slice(&central);

    // End of central directory record (PK\x05\x06)
    out.extend_from_slice(&0x0605_4B50u32.to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes());
    out.extend_from_slice(&count.to_le_bytes());
    out.extend_from_slice(&count.to_le_bytes());
    out.extend_from_slice(&cd_size.to_le_bytes());
    out.extend_from_slice(&cd_offset.to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes());
    Ok(out)
}

fn read_u16_le(b: &[u8], off: usize) -> Result<u16, String> {
    let end = off
        .checked_add(2)
        .ok_or_else(|| "Offset-Ueberlauf im ZIP-Header".to_string())?;
    let slice = b
        .get(off..end)
        .ok_or_else(|| "Unerwartetes Dateiende im ZIP-Header".to_string())?;
    Ok(u16::from_le_bytes([slice[0], slice[1]]))
}

fn read_u32_le(b: &[u8], off: usize) -> Result<u32, String> {
    let end = off
        .checked_add(4)
        .ok_or_else(|| "Offset-Ueberlauf im ZIP-Header".to_string())?;
    let slice = b
        .get(off..end)
        .ok_or_else(|| "Unerwartetes Dateiende im ZIP-Header".to_string())?;
    Ok(u32::from_le_bytes([slice[0], slice[1], slice[2], slice[3]]))
}

/// Reads a PKWARE ZIP archive supporting both STORE (method 0) and DEFLATE (method 8),
/// enforcing strict ZIP-bomb total/per-entry uncompressed byte limits and CRC-32 verification.
fn read_zip_archive(raw: &[u8]) -> Result<BTreeMap<String, Vec<u8>>, String> {
    read_zip_archive_with_limits(raw, MAX_ENTRY_BYTES, MAX_TOTAL_UNCOMPRESSED_BYTES)
}

fn read_zip_archive_with_limits(
    raw: &[u8],
    max_entry_bytes: usize,
    max_total_bytes: usize,
) -> Result<BTreeMap<String, Vec<u8>>, String> {
    const MAX_ZIP_ENTRIES: usize = 16_384;
    if raw.len() < 22 {
        return Err("Datei ist zu kurz fuer ein .hcproj ZIP-Archiv".into());
    }
    // Locate EOCD signature 0x06054B50
    let search_start = raw.len().saturating_sub(65_557);
    let mut eocd_off = None;
    for i in (search_start..=raw.len() - 22).rev() {
        if read_u32_le(raw, i).ok() == Some(0x0605_4B50) {
            eocd_off = Some(i);
            break;
        }
    }
    let eocd =
        eocd_off.ok_or_else(|| "Kein gueltiger ZIP EOCD-Header in .hcproj gefunden".to_string())?;
    let total_entries = read_u16_le(raw, eocd + 10)? as usize;
    if total_entries > MAX_ZIP_ENTRIES {
        return Err(format!(
            "Zu viele ZIP-Eintraege ({total_entries} > {MAX_ZIP_ENTRIES})"
        ));
    }
    let cd_size = read_u32_le(raw, eocd + 12)? as usize;
    let cd_offset = read_u32_le(raw, eocd + 16)? as usize;
    let cd_end = cd_offset
        .checked_add(cd_size)
        .ok_or_else(|| "Central-Directory Offset-Ueberlauf".to_string())?;
    if cd_end > eocd {
        return Err("Central Directory ueberlappt oder ueberschreitet EOCD".into());
    }

    let mut out = BTreeMap::new();
    let mut total_uncompressed: usize = 0;
    let mut pos = cd_offset;
    for _ in 0..total_entries {
        if pos >= cd_end {
            return Err("Unerwartetes Ende des Central Directory".into());
        }
        if read_u32_le(raw, pos)? != 0x0201_4B50 {
            return Err("Ungueltige Central-Directory-Signatur".into());
        }
        let method = read_u16_le(raw, pos.checked_add(10).ok_or("Offset-Ueberlauf")?)?;
        if method != 0 && method != 8 {
            return Err(format!(
                "Nicht unterstuetzte ZIP-Kompressionsmethode {method} (unterstuetzt: STORE=0, DEFLATE=8)"
            ));
        }
        let expected_crc = read_u32_le(raw, pos.checked_add(16).ok_or("Offset-Ueberlauf")?)?;
        let comp_size = read_u32_le(raw, pos.checked_add(20).ok_or("Offset-Ueberlauf")?)? as usize;
        let uncomp_size =
            read_u32_le(raw, pos.checked_add(24).ok_or("Offset-Ueberlauf")?)? as usize;
        if method == 0 && comp_size != uncomp_size {
            return Err(format!(
                "STORE ZIP-Eintrag hat abweichende Groessen (comp={comp_size}, uncomp={uncomp_size})"
            ));
        }
        if uncomp_size > max_entry_bytes {
            return Err(format!(
                "ZIP-Bomb-Schutz: Eintrag ueberschreitet maximale entpackte Groesse ({uncomp_size} > {max_entry_bytes} Bytes)"
            ));
        }
        let projected_total = total_uncompressed.checked_add(uncomp_size).ok_or_else(|| {
            "ZIP-Bomb-Schutz: Groessenueberlauf bei entpackter Gesamtgroesse".to_string()
        })?;
        if projected_total > max_total_bytes {
            return Err(format!(
                "ZIP-Bomb-Schutz: Entpackte Gesamtgroesse ueberschreitet Limit ({projected_total} > {max_total_bytes} Bytes)"
            ));
        }

        let name_len = read_u16_le(raw, pos.checked_add(28).ok_or("Offset-Ueberlauf")?)? as usize;
        let extra_len = read_u16_le(raw, pos.checked_add(30).ok_or("Offset-Ueberlauf")?)? as usize;
        let comment_len =
            read_u16_le(raw, pos.checked_add(32).ok_or("Offset-Ueberlauf")?)? as usize;
        let local_off = read_u32_le(raw, pos.checked_add(42).ok_or("Offset-Ueberlauf")?)? as usize;

        let name_start = pos.checked_add(46).ok_or("Offset-Ueberlauf")?;
        let name_end = name_start.checked_add(name_len).ok_or("Offset-Ueberlauf")?;
        let name_bytes = raw
            .get(name_start..name_end)
            .ok_or_else(|| "Ungueltige Dateinamenlaenge".to_string())?;
        let name = std::str::from_utf8(name_bytes)
            .map_err(|e| format!("Ungueltiger UTF-8 Dateiname im Archiv: {e}"))?
            .to_string();

        if out.contains_key(&name) {
            return Err(format!("Doppelter ZIP-Eintrag '{name}' abgelehnt"));
        }

        if read_u32_le(raw, local_off)? != 0x0403_4B50 {
            return Err(format!("Ungueltiger Local-Header fuer '{name}'"));
        }
        let local_method = read_u16_le(raw, local_off.checked_add(8).ok_or("Offset-Ueberlauf")?)?;
        if local_method != method {
            return Err(format!(
                "Abweichende Kompressionsmethode im Local-Header fuer '{name}' ({local_method} != {method})"
            ));
        }
        let l_name_len =
            read_u16_le(raw, local_off.checked_add(26).ok_or("Offset-Ueberlauf")?)? as usize;
        let l_extra_len =
            read_u16_le(raw, local_off.checked_add(28).ok_or("Offset-Ueberlauf")?)? as usize;
        let data_start = local_off
            .checked_add(30)
            .and_then(|v| v.checked_add(l_name_len))
            .and_then(|v| v.checked_add(l_extra_len))
            .ok_or_else(|| "Offset-Ueberlauf im Local-Header".to_string())?;
        let data_end = data_start
            .checked_add(comp_size)
            .ok_or_else(|| "Groessenueberlauf im ZIP-Archiv".to_string())?;
        let data = raw
            .get(data_start..data_end)
            .ok_or_else(|| format!("Abgeschnittene Daten fuer '{name}'"))?;

        let remaining_budget = max_total_bytes.saturating_sub(total_uncompressed);
        let entry_budget = max_entry_bytes.min(remaining_budget);

        let uncompressed = match method {
            0 => {
                if data.len() > entry_budget {
                    return Err(format!(
                        "ZIP-Bomb-Schutz: STORE-Eintrag '{name}' ueberschreitet Limit ({} > {entry_budget} Bytes)",
                        data.len()
                    ));
                }
                data.to_vec()
            }
            8 => {
                let mut decoder =
                    DeflateDecoder::new(data).take((entry_budget as u64).saturating_add(1));
                let mut buf = Vec::with_capacity(uncomp_size.min(1024 * 1024));
                decoder.read_to_end(&mut buf).map_err(|e| {
                    format!("DEFLATE-Dekompression fehlgeschlagen fuer '{name}': {e}")
                })?;
                if buf.len() > entry_budget {
                    return Err(format!(
                        "ZIP-Bomb-Schutz: DEFLATE-Eintrag '{name}' ueberschreitet Limit ({entry_budget} Bytes)"
                    ));
                }
                if buf.len() != uncomp_size {
                    return Err(format!(
                        "DEFLATE-Eintrag '{name}' hat abweichende entpackte Groesse (erwartet {uncomp_size}, erhalten {})",
                        buf.len()
                    ));
                }
                buf
            }
            _ => unreachable!("method validated above"),
        };

        total_uncompressed = total_uncompressed
            .checked_add(uncompressed.len())
            .ok_or_else(|| "ZIP-Bomb-Schutz: Ueberlauf bei entpackter Gesamtgroesse".to_string())?;
        if total_uncompressed > max_total_bytes {
            return Err(format!(
                "ZIP-Bomb-Schutz: Entpackte Gesamtgroesse ueberschreitet Limit ({total_uncompressed} > {max_total_bytes} Bytes)"
            ));
        }

        let actual_crc = crc32_ieee(&uncompressed);
        if actual_crc != expected_crc {
            return Err(format!("CRC-32 Fehler fuer '{name}'"));
        }

        // Skip empty directory records created by OS archive tools (e.g. "parts/", "imports/")
        if !(name.ends_with('/') && uncompressed.is_empty()) {
            out.insert(name, uncompressed);
        }

        pos = name_end
            .checked_add(extra_len)
            .and_then(|v| v.checked_add(comment_len))
            .ok_or_else(|| "Central-Directory Zeigerueberlauf".to_string())?;
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use hainbuch_kernel::BrepSolid;

    #[test]
    fn hcproj_bundles_imported_step_and_rebuilds_after_source_deleted() {
        let tmp_root = std::env::temp_dir().join("hainbuch_hcproj_roundtrip_test");
        let _ = std::fs::remove_dir_all(&tmp_root);
        std::fs::create_dir_all(&tmp_root).unwrap();

        // 1. Create an external STEP file on disk
        let ext_step = tmp_root.join("lieferant_flansch.step");
        let solid = BrepSolid::make_box([60.0, 20.0, 40.0], [0.0, 0.0, 0.0]).unwrap();
        solid.export_step(&ext_step).unwrap();
        let orig_vol = solid.mass_properties().volume_mm3;

        // 2. Build a PartDocument referencing that external STEP file
        let mut doc = PartDocument::empty("Projekt_Spannflansch");
        doc.push_feature(
            "Lieferantenteil.step",
            FeatureKind::ImportedStep {
                path: ext_step.clone(),
            },
        );
        let drw = DrawingDocument::for_part(&doc);
        let pkg = ProjectPackage::from_part(doc, Some(drw), None);

        // 3. Save portable .hcproj archive
        let hcproj_path = tmp_root.join("Projekt_Spannflansch.hcproj");
        let manifest = pkg.save_hcproj(&hcproj_path).expect("save .hcproj");
        assert!(manifest
            .sha256_inventory
            .contains_key("imports/lieferant_flansch.step"));
        assert!(hcproj_path.exists());

        // 4. DELETE original external STEP file completely!
        std::fs::remove_file(&ext_step).unwrap();
        assert!(!ext_step.exists());

        // 5. Open .hcproj into a fresh directory and rebuild geometry -> must match 100%!
        let extract_dir = tmp_root.join("extracted_pc2");
        let loaded = ProjectPackage::open_hcproj(&hcproj_path, &extract_dir).expect("open .hcproj");
        assert_eq!(loaded.project_name, "Projekt_Spannflansch");
        assert!(loaded.drawing.is_some());

        let out = loaded.part.rebuild(0.2);
        assert!(out.diagnostics.is_empty(), "diags: {:?}", out.diagnostics);
        assert!(
            (out.mass_props.volume_mm3 - orig_vol).abs() < 1.0,
            "volume mismatch after opening portable .hcproj without original STEP: {} vs {}",
            out.mass_props.volume_mm3,
            orig_vol
        );

        let _ = std::fs::remove_dir_all(&tmp_root);
    }

    #[test]
    fn hcproj_embeds_assembly_step_files_and_rebuilds_after_source_deleted() {
        let tmp_root = std::env::temp_dir().join("hainbuch_hcproj_asm_step_test");
        let _ = std::fs::remove_dir_all(&tmp_root);
        std::fs::create_dir_all(&tmp_root).unwrap();

        let asm_step = tmp_root.join("normteil_bolzen.step");
        let bolt = BrepSolid::make_box([12.0, 30.0, 12.0], [0.0, 0.0, 0.0]).unwrap();
        bolt.export_step(&asm_step).unwrap();
        let bolt_vol = bolt.mass_properties().volume_mm3;

        let part = PartDocument::empty("EmptyPart");
        let mut asm = AssemblyDocument::empty("BoltAsm");
        asm.add_step_component(
            "Bolzen",
            "DIN-912",
            asm_step.clone(),
            [0.0; 3],
            [0.0; 3],
            true,
            [0.6, 0.6, 0.65],
        );

        let pkg = ProjectPackage::from_part(part, None, Some(asm));
        let hcproj_path = tmp_root.join("BoltAsm.hcproj");
        let manifest = pkg.save_hcproj(&hcproj_path).expect("save .hcproj");
        assert!(manifest
            .sha256_inventory
            .contains_key("imports/normteil_bolzen.step"));

        // Delete original external STEP file
        std::fs::remove_file(&asm_step).unwrap();
        assert!(!asm_step.exists());

        let extract_dir = tmp_root.join("extracted");
        let loaded = ProjectPackage::open_hcproj(&hcproj_path, &extract_dir).expect("open .hcproj");
        let loaded_asm = loaded.assembly.expect("assembly present");
        let out = loaded_asm.solve_and_build(0.3);
        assert_eq!(out.components.len(), 1);
        assert!((out.components[0].volume_mm3 - bolt_vol).abs() < 2.0);

        let _ = std::fs::remove_dir_all(&tmp_root);
    }

    #[test]
    fn hcproj_rejects_zip_slip_external_host_paths_and_unverified_imports() {
        let tmp_root = std::env::temp_dir().join("hainbuch_hcproj_zipslip_security_test");
        let _ = std::fs::remove_dir_all(&tmp_root);
        std::fs::create_dir_all(&tmp_root).unwrap();

        // Helper to pack a crafted .hcproj with valid manifest SHA-256 for the part JSON
        let write_crafted =
            |name: &str, part: &PartDocument, extra_entries: Vec<(String, Vec<u8>)>| -> PathBuf {
                let part_entry = "parts/Evil.hcad".to_string();
                let part_bytes = serde_json::to_vec_pretty(part).unwrap();
                let mut inv = BTreeMap::new();
                inv.insert(part_entry.clone(), sha256_hex(&part_bytes));
                let manifest = ProjectManifest {
                    schema_version: PROJECT_PACKAGE_VERSION,
                    project_name: "Evil".into(),
                    created_utc_epoch_s: 0,
                    active_part_entry: part_entry.clone(),
                    drawing_entry: None,
                    assembly_entry: None,
                    sha256_inventory: inv,
                };
                let manifest_bytes = serde_json::to_vec_pretty(&manifest).unwrap();
                let mut entries = vec![
                    ("manifest.json".to_string(), manifest_bytes),
                    (part_entry, part_bytes),
                ];
                entries.extend(extra_entries);
                let zip = write_zip_store(&entries).unwrap();
                let p = tmp_root.join(name);
                std::fs::write(&p, zip).unwrap();
                p
            };

        // Case 1: Zip-Slip traversal in PartDocument ImportedStep ("imports/../../etc/passwd")
        let mut p_trav = PartDocument::empty("EvilTrav");
        p_trav.push_feature(
            "Traversal",
            FeatureKind::ImportedStep {
                path: PathBuf::from("imports/../../etc/passwd"),
            },
        );
        let z1 = write_crafted("trav.hcproj", &p_trav, vec![]);
        assert!(
            ProjectPackage::open_hcproj(&z1, &tmp_root.join("out1")).is_err(),
            "must reject imports/.. traversal path"
        );

        // Case 2: Absolute host path in PartDocument ImportedStep ("/etc/passwd")
        let mut p_abs = PartDocument::empty("EvilAbs");
        p_abs.push_feature(
            "AbsHost",
            FeatureKind::ImportedStep {
                path: PathBuf::from("/etc/passwd"),
            },
        );
        let z2 = write_crafted("abs.hcproj", &p_abs, vec![]);
        assert!(
            ProjectPackage::open_hcproj(&z2, &tmp_root.join("out2")).is_err(),
            "must reject absolute host path in .hcproj"
        );

        // Case 3: Unverified extra imports/* file not present in manifest.sha256_inventory
        let p_clean = PartDocument::empty("Clean");
        let z3 = write_crafted(
            "unverified.hcproj",
            &p_clean,
            vec![("imports/sneaky.step".to_string(), b"FAKE".to_vec())],
        );
        assert!(
            ProjectPackage::open_hcproj(&z3, &tmp_root.join("out3")).is_err(),
            "must reject unverified imports/* entry absent from sha256_inventory"
        );

        // Case 4: Mismatched comp_size vs uncomp_size in STORE ZIP header
        let mut zip_bad = write_zip_store(&[("a.txt".to_string(), b"hello".to_vec())]).unwrap();
        // Find central directory header PK\x01\x02 and corrupt uncomp_size at +24
        let cd_pos = zip_bad
            .windows(4)
            .position(|w| w == [0x50, 0x4B, 0x01, 0x02])
            .unwrap();
        zip_bad[cd_pos + 24..cd_pos + 28].copy_from_slice(&999u32.to_le_bytes());
        assert!(
            read_zip_archive(&zip_bad).is_err(),
            "must reject STORE entry with comp_size != uncomp_size"
        );

        let _ = std::fs::remove_dir_all(&tmp_root);
    }

    /// Helper to build a real DEFLATE-compressed (method 8) PKWARE ZIP archive for testing.
    fn write_zip_deflate(
        entries: &[(String, Vec<u8>)],
        spoofed_uncomp_size: Option<u32>,
    ) -> Vec<u8> {
        use flate2::write::DeflateEncoder;
        use flate2::Compression;
        use std::io::Write;

        let count = entries.len() as u16;
        let mut out = Vec::new();
        let mut central = Vec::new();

        for (name, data) in entries {
            let mut encoder = DeflateEncoder::new(Vec::new(), Compression::fast());
            encoder.write_all(data).unwrap();
            let compressed = encoder.finish().unwrap();

            let name_b = name.as_bytes();
            let name_len = name_b.len() as u16;
            let comp_size = compressed.len() as u32;
            let uncomp_size = spoofed_uncomp_size.unwrap_or(data.len() as u32);
            let local_offset = out.len() as u32;
            let crc = crc32_ieee(data);

            // Local file header (PK\x03\x04) with method 8 (DEFLATE)
            out.extend_from_slice(&0x0403_4B50u32.to_le_bytes());
            out.extend_from_slice(&20u16.to_le_bytes());
            out.extend_from_slice(&0x0800u16.to_le_bytes());
            out.extend_from_slice(&8u16.to_le_bytes());
            out.extend_from_slice(&0u16.to_le_bytes());
            out.extend_from_slice(&0x5421u16.to_le_bytes());
            out.extend_from_slice(&crc.to_le_bytes());
            out.extend_from_slice(&comp_size.to_le_bytes());
            out.extend_from_slice(&uncomp_size.to_le_bytes());
            out.extend_from_slice(&name_len.to_le_bytes());
            out.extend_from_slice(&0u16.to_le_bytes());
            out.extend_from_slice(name_b);
            out.extend_from_slice(&compressed);

            // Central directory header (PK\x01\x02) with method 8 (DEFLATE)
            central.extend_from_slice(&0x0201_4B50u32.to_le_bytes());
            central.extend_from_slice(&20u16.to_le_bytes());
            central.extend_from_slice(&20u16.to_le_bytes());
            central.extend_from_slice(&0x0800u16.to_le_bytes());
            central.extend_from_slice(&8u16.to_le_bytes());
            central.extend_from_slice(&0u16.to_le_bytes());
            central.extend_from_slice(&0x5421u16.to_le_bytes());
            central.extend_from_slice(&crc.to_le_bytes());
            central.extend_from_slice(&comp_size.to_le_bytes());
            central.extend_from_slice(&uncomp_size.to_le_bytes());
            central.extend_from_slice(&name_len.to_le_bytes());
            central.extend_from_slice(&0u16.to_le_bytes());
            central.extend_from_slice(&0u16.to_le_bytes());
            central.extend_from_slice(&0u16.to_le_bytes());
            central.extend_from_slice(&0u16.to_le_bytes());
            central.extend_from_slice(&0u32.to_le_bytes());
            central.extend_from_slice(&local_offset.to_le_bytes());
            central.extend_from_slice(name_b);
        }

        let cd_offset = out.len() as u32;
        let cd_size = central.len() as u32;
        out.extend_from_slice(&central);

        // End of central directory record (PK\x05\x06)
        out.extend_from_slice(&0x0605_4B50u32.to_le_bytes());
        out.extend_from_slice(&0u16.to_le_bytes());
        out.extend_from_slice(&0u16.to_le_bytes());
        out.extend_from_slice(&count.to_le_bytes());
        out.extend_from_slice(&count.to_le_bytes());
        out.extend_from_slice(&cd_size.to_le_bytes());
        out.extend_from_slice(&cd_offset.to_le_bytes());
        out.extend_from_slice(&0u16.to_le_bytes());
        out
    }

    #[test]
    fn hcproj_roundtrips_deflate_compressed_archive() {
        let tmp_root = std::env::temp_dir().join("hainbuch_hcproj_deflate_roundtrip_test");
        let _ = std::fs::remove_dir_all(&tmp_root);
        std::fs::create_dir_all(&tmp_root).unwrap();

        let ext_step = tmp_root.join("repacked_flansch.step");
        let solid = BrepSolid::make_box([40.0, 25.0, 30.0], [0.0, 0.0, 0.0]).unwrap();
        solid.export_step(&ext_step).unwrap();
        let orig_vol = solid.mass_properties().volume_mm3;

        let mut doc = PartDocument::empty("Deflate_Flansch");
        doc.push_feature(
            "RepackedStep",
            FeatureKind::ImportedStep {
                path: ext_step.clone(),
            },
        );
        let drw = DrawingDocument::for_part(&doc);
        let pkg = ProjectPackage::from_part(doc, Some(drw), None);

        // Save STORE .hcproj first, then re-pack every entry using real DEFLATE (method 8)
        // plus OS-style directory entries ("parts/", "imports/") as 7-Zip/macOS Archive Utility do.
        let store_path = tmp_root.join("orig_store.hcproj");
        pkg.save_hcproj(&store_path).expect("save store .hcproj");
        let orig_entries = read_zip_archive(&std::fs::read(&store_path).unwrap()).unwrap();
        let mut deflate_entries: Vec<(String, Vec<u8>)> = vec![
            ("parts/".to_string(), Vec::new()),
            ("imports/".to_string(), Vec::new()),
        ];
        deflate_entries.extend(orig_entries);

        let deflate_zip = write_zip_deflate(&deflate_entries, None);
        let deflate_path = tmp_root.join("repacked_deflate.hcproj");
        std::fs::write(&deflate_path, &deflate_zip).unwrap();

        // Remove original STEP so rebuild proves DEFLATE extraction succeeded
        std::fs::remove_file(&ext_step).unwrap();

        let extract_dir = tmp_root.join("extracted_deflate");
        let loaded =
            ProjectPackage::open_hcproj(&deflate_path, &extract_dir).expect("open DEFLATE .hcproj");
        assert_eq!(loaded.project_name, "Deflate_Flansch");
        assert!(loaded.drawing.is_some());
        let out = loaded.part.rebuild(0.2);
        assert!(out.diagnostics.is_empty(), "diags: {:?}", out.diagnostics);
        assert!(
            (out.mass_props.volume_mm3 - orig_vol).abs() < 1.0,
            "volume mismatch after DEFLATE roundtrip: {} vs {}",
            out.mass_props.volume_mm3,
            orig_vol
        );

        let _ = std::fs::remove_dir_all(&tmp_root);
    }

    #[test]
    fn hcproj_rejects_oversized_uncompressed_zip_bomb_entries() {
        // 1. Spoofed small header with DEFLATE payload expanding past per-entry limit (bounded `take()`)
        let bomb_payload = vec![0u8; 512 * 1024]; // 512 KiB of zeros -> compresses to ~500 bytes
        let spoofed_bomb = write_zip_deflate(
            &[("bomb.txt".to_string(), bomb_payload)],
            Some(1024), // lies in header claiming 1 KiB
        );
        let err = read_zip_archive_with_limits(&spoofed_bomb, 64 * 1024, 128 * 1024)
            .expect_err("must reject spoofed DEFLATE zip bomb exceeding per-entry limit");
        assert!(
            err.contains("ZIP-Bomb-Schutz"),
            "expected zip-bomb error, got: {err}"
        );

        // 2. Declared uncompressed size exceeding default 128 MiB limit is rejected before allocating
        let declared_oversize = write_zip_deflate(
            &[("huge.bin".to_string(), b"tiny".to_vec())],
            Some((MAX_TOTAL_UNCOMPRESSED_BYTES + 1) as u32),
        );
        let err_declared = read_zip_archive(&declared_oversize)
            .expect_err("must reject entry claiming > 128 MiB uncompressed");
        assert!(
            err_declared.contains("ZIP-Bomb-Schutz"),
            "expected zip-bomb error, got: {err_declared}"
        );

        // 3. Multiple smaller entries whose aggregate exceeds total archive budget
        let chunk = vec![b'A'; 40 * 1024];
        let multi = write_zip_deflate(
            &[
                ("a.bin".to_string(), chunk.clone()),
                ("b.bin".to_string(), chunk.clone()),
                ("c.bin".to_string(), chunk),
            ],
            None,
        );
        let err_total = read_zip_archive_with_limits(&multi, 64 * 1024, 100 * 1024)
            .expect_err("must reject archive whose total uncompressed bytes exceed limit");
        assert!(
            err_total.contains("ZIP-Bomb-Schutz"),
            "expected zip-bomb total error, got: {err_total}"
        );
    }

    #[test]
    fn wave4_hcproj_verifies_history_revisions_integrity() {
        let tmp_root = std::env::temp_dir().join(format!(
            "hainbuch_hcproj_rev_integrity_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&tmp_root);
        std::fs::create_dir_all(&tmp_root).unwrap();

        let part = PartDocument::empty("RevCheckPart");
        let part_entry = "parts/RevCheckPart.hcad".to_string();
        let part_bytes = serde_json::to_vec_pretty(&part).unwrap();

        // Case 1: history/revisions.json present in ZIP but omitted from sha256_inventory -> rejected!
        let mut inv1 = BTreeMap::new();
        inv1.insert(part_entry.clone(), sha256_hex(&part_bytes));
        let m1 = ProjectManifest {
            schema_version: PROJECT_PACKAGE_VERSION,
            project_name: "RevCheck".into(),
            created_utc_epoch_s: 0,
            active_part_entry: part_entry.clone(),
            drawing_entry: None,
            assembly_entry: None,
            sha256_inventory: inv1,
        };
        let z1 = write_zip_store(&[
            (
                "manifest.json".to_string(),
                serde_json::to_vec_pretty(&m1).unwrap(),
            ),
            (part_entry.clone(), part_bytes.clone()),
            ("history/revisions.json".to_string(), b"[]".to_vec()),
        ])
        .unwrap();
        let p1 = tmp_root.join("unverified_rev.hcproj");
        std::fs::write(&p1, z1).unwrap();
        assert!(
            ProjectPackage::open_hcproj(&p1, &tmp_root.join("out1")).is_err(),
            "must reject history/revisions.json absent from sha256_inventory"
        );

        // Case 2: history/revisions.json in sha256_inventory but malformed JSON -> rejected!
        let bad_rev = b"{not valid json".to_vec();
        let mut inv2 = BTreeMap::new();
        inv2.insert(part_entry.clone(), sha256_hex(&part_bytes));
        inv2.insert("history/revisions.json".to_string(), sha256_hex(&bad_rev));
        let m2 = ProjectManifest {
            schema_version: PROJECT_PACKAGE_VERSION,
            project_name: "RevCheckBadJson".into(),
            created_utc_epoch_s: 0,
            active_part_entry: part_entry.clone(),
            drawing_entry: None,
            assembly_entry: None,
            sha256_inventory: inv2,
        };
        let z2 = write_zip_store(&[
            (
                "manifest.json".to_string(),
                serde_json::to_vec_pretty(&m2).unwrap(),
            ),
            (part_entry, part_bytes),
            ("history/revisions.json".to_string(), bad_rev),
        ])
        .unwrap();
        let p2 = tmp_root.join("corrupt_rev.hcproj");
        std::fs::write(&p2, z2).unwrap();
        assert!(
            ProjectPackage::open_hcproj(&p2, &tmp_root.join("out2")).is_err(),
            "must reject malformed history/revisions.json instead of silently defaulting"
        );

        let _ = std::fs::remove_dir_all(&tmp_root);
    }

    #[test]
    fn v481_embed_step_file_sanitizes_and_deduplicates_colliding_basenames() {
        let tmp_root =
            std::env::temp_dir().join(format!("hainbuch_step_dedup_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&tmp_root);
        let dir_a = tmp_root.join("dir_a");
        let dir_b = tmp_root.join("dir_b");
        let dir_c = tmp_root.join("dir_c");
        std::fs::create_dir_all(&dir_a).unwrap();
        std::fs::create_dir_all(&dir_b).unwrap();
        std::fs::create_dir_all(&dir_c).unwrap();

        let f1 = dir_a.join("1_part.step");
        let f2 = dir_b.join("part.step");
        let f3 = dir_c.join("part.step");
        let f4 = dir_c.join("bad..name with spaces.step");
        std::fs::write(&f1, b"STEP_A").unwrap();
        std::fs::write(&f2, b"STEP_B").unwrap();
        std::fs::write(&f3, b"STEP_C").unwrap();
        std::fs::write(&f4, b"STEP_D").unwrap();

        let mut used = BTreeMap::new();
        let mut inv = BTreeMap::new();
        let mut entries = Vec::new();
        let mut p1 = f1;
        let mut p2 = f2;
        let mut p3 = f3;
        let mut p4 = f4;
        embed_step_file(&mut p1, "f1.step".into(), &mut used, &mut inv, &mut entries).unwrap();
        embed_step_file(&mut p2, "f2.step".into(), &mut used, &mut inv, &mut entries).unwrap();
        embed_step_file(&mut p3, "f3.step".into(), &mut used, &mut inv, &mut entries).unwrap();
        embed_step_file(&mut p4, "f4.step".into(), &mut used, &mut inv, &mut entries).unwrap();

        assert_eq!(entries.len(), 4);
        assert_eq!(
            inv.len(),
            4,
            "all 4 embedded STEP entries must have unique ZIP paths (no collision on 1_part.step): {inv:?}"
        );
        for (entry_name, _) in &entries {
            let fname = entry_name
                .strip_prefix("imports/")
                .expect("imports/ prefix");
            assert!(
                is_safe_import_filename(fname),
                "sanitized ZIP entry must pass is_safe_import_filename: {entry_name}"
            );
        }

        let _ = std::fs::remove_dir_all(&tmp_root);
    }
}
