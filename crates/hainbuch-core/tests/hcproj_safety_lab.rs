use flate2::write::DeflateEncoder;
use flate2::Compression;
use hainbuch_core::assembly::AssemblyDocument;
use hainbuch_core::drawing::{sha256_hex, DrawingDocument};
use hainbuch_core::project::{
    extract_hcproj_with_step_hook, ExtractStepEvent, ProjectManifest, ProjectPackage,
    ProjectRecoverySource, SaveIoFaultPlan, PROJECT_PACKAGE_VERSION,
};
use hainbuch_core::{FeatureKind, PartDocument};
use hainbuch_kernel::BrepSolid;
use std::collections::BTreeMap;
use std::io::Write;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};

static LAB_COUNTER: AtomicU64 = AtomicU64::new(0);

fn fresh_lab_dir(tag: &str) -> PathBuf {
    let n = LAB_COUNTER.fetch_add(1, Ordering::Relaxed);
    let dir = std::env::temp_dir().join(format!(
        "hainbuch_hcproj_safety_lab_{tag}_{}_{}",
        std::process::id(),
        n
    ));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).expect("create lab dir");
    dir
}

struct CleanupDir(PathBuf);

impl Drop for CleanupDir {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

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

#[derive(Clone)]
struct CustomZipEntry {
    name: String,
    data: Vec<u8>,
    method: u16,
    version_made_by: u16,
    external_attr: u32,
    override_crc: Option<u32>,
    local_name_override: Option<String>,
}

impl CustomZipEntry {
    fn store(name: impl Into<String>, data: Vec<u8>) -> Self {
        Self {
            name: name.into(),
            data,
            method: 0,
            version_made_by: 20,
            external_attr: 0,
            override_crc: None,
            local_name_override: None,
        }
    }

    fn deflate(name: impl Into<String>, data: Vec<u8>) -> Self {
        Self {
            name: name.into(),
            data,
            method: 8,
            version_made_by: 20,
            external_attr: 0,
            override_crc: None,
            local_name_override: None,
        }
    }

    fn with_unix_mode(mut self, mode: u16) -> Self {
        self.version_made_by = (3u16 << 8) | 20u16; // Unix host OS = 3
        self.external_attr = (mode as u32) << 16;
        self
    }

    fn with_windows_attr(mut self, win_attr: u32) -> Self {
        self.version_made_by = (10u16 << 8) | 20u16; // NTFS host OS = 10
        self.external_attr = win_attr;
        self
    }

    fn with_bad_crc(mut self, crc: u32) -> Self {
        self.override_crc = Some(crc);
        self
    }

    fn with_local_name(mut self, local_name: impl Into<String>) -> Self {
        self.local_name_override = Some(local_name.into());
        self
    }
}

fn build_custom_zip(entries: &[CustomZipEntry]) -> Vec<u8> {
    let count = entries.len() as u16;
    let mut out = Vec::new();
    let mut central = Vec::new();

    for entry in entries {
        let payload = if entry.method == 8 {
            let mut enc = DeflateEncoder::new(Vec::new(), Compression::fast());
            enc.write_all(&entry.data).expect("deflate write");
            enc.finish().expect("deflate finish")
        } else {
            entry.data.clone()
        };

        let name_b = entry.name.as_bytes();
        let local_name_b = entry
            .local_name_override
            .as_deref()
            .map(str::as_bytes)
            .unwrap_or(name_b);
        let crc = entry
            .override_crc
            .unwrap_or_else(|| crc32_ieee(&entry.data));
        let comp_size = payload.len() as u32;
        let uncomp_size = entry.data.len() as u32;
        let local_offset = out.len() as u32;

        // Local file header (PK\x03\x04)
        out.extend_from_slice(&0x0403_4B50u32.to_le_bytes());
        out.extend_from_slice(&20u16.to_le_bytes());
        out.extend_from_slice(&0x0800u16.to_le_bytes());
        out.extend_from_slice(&entry.method.to_le_bytes());
        out.extend_from_slice(&0u16.to_le_bytes());
        out.extend_from_slice(&0x5421u16.to_le_bytes());
        out.extend_from_slice(&crc.to_le_bytes());
        out.extend_from_slice(&comp_size.to_le_bytes());
        out.extend_from_slice(&uncomp_size.to_le_bytes());
        out.extend_from_slice(&(local_name_b.len() as u16).to_le_bytes());
        out.extend_from_slice(&0u16.to_le_bytes());
        out.extend_from_slice(local_name_b);
        out.extend_from_slice(&payload);

        // Central directory header (PK\x01\x02)
        central.extend_from_slice(&0x0201_4B50u32.to_le_bytes());
        central.extend_from_slice(&entry.version_made_by.to_le_bytes());
        central.extend_from_slice(&20u16.to_le_bytes());
        central.extend_from_slice(&0x0800u16.to_le_bytes());
        central.extend_from_slice(&entry.method.to_le_bytes());
        central.extend_from_slice(&0u16.to_le_bytes());
        central.extend_from_slice(&0x5421u16.to_le_bytes());
        central.extend_from_slice(&crc.to_le_bytes());
        central.extend_from_slice(&comp_size.to_le_bytes());
        central.extend_from_slice(&uncomp_size.to_le_bytes());
        central.extend_from_slice(&(name_b.len() as u16).to_le_bytes());
        central.extend_from_slice(&0u16.to_le_bytes());
        central.extend_from_slice(&0u16.to_le_bytes());
        central.extend_from_slice(&0u16.to_le_bytes());
        central.extend_from_slice(&0u16.to_le_bytes());
        central.extend_from_slice(&entry.external_attr.to_le_bytes());
        central.extend_from_slice(&local_offset.to_le_bytes());
        central.extend_from_slice(name_b);
    }

    let cd_offset = out.len() as u32;
    let cd_size = central.len() as u32;
    out.extend_from_slice(&central);

    // EOCD (PK\x05\x06)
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

#[allow(clippy::too_many_arguments)]
fn build_manifest_zip(
    part_entry: &str,
    part_bytes: Vec<u8>,
    schema_version: u32,
    extra_verified: Vec<CustomZipEntry>,
    extra_unverified: Vec<CustomZipEntry>,
    drawing_entry: Option<(&str, Vec<u8>)>,
    assembly_entry: Option<(&str, Vec<u8>)>,
    revisions_bytes: Option<Vec<u8>>,
) -> Vec<u8> {
    let mut inv = BTreeMap::new();
    inv.insert(part_entry.to_string(), sha256_hex(&part_bytes));

    let mut entries = Vec::new();
    entries.push(CustomZipEntry::store(part_entry, part_bytes));

    let drw_name = drawing_entry.map(|(name, bytes)| {
        inv.insert(name.to_string(), sha256_hex(&bytes));
        entries.push(CustomZipEntry::store(name, bytes));
        name.to_string()
    });
    let asm_name = assembly_entry.map(|(name, bytes)| {
        inv.insert(name.to_string(), sha256_hex(&bytes));
        entries.push(CustomZipEntry::store(name, bytes));
        name.to_string()
    });
    if let Some(rev) = revisions_bytes {
        inv.insert("history/revisions.json".to_string(), sha256_hex(&rev));
        entries.push(CustomZipEntry::store("history/revisions.json", rev));
    }

    for e in extra_verified {
        inv.insert(e.name.clone(), sha256_hex(&e.data));
        entries.push(e);
    }
    for e in extra_unverified {
        entries.push(e);
    }

    let manifest = ProjectManifest {
        schema_version,
        project_name: "Hainbuch_Spannflansch_DN110".to_string(),
        created_utc_epoch_s: 1_700_000_000,
        active_part_entry: part_entry.to_string(),
        drawing_entry: drw_name,
        assembly_entry: asm_name,
        sha256_inventory: inv,
    };
    let manifest_bytes = serde_json::to_vec_pretty(&manifest).expect("serialize manifest");

    let mut all = Vec::with_capacity(entries.len() + 1);
    all.push(CustomZipEntry::store("manifest.json", manifest_bytes));
    all.extend(entries);
    build_custom_zip(&all)
}

fn export_sample_step(path: &Path, dims: [f64; 3]) -> (Vec<u8>, f64) {
    let solid = BrepSolid::make_box(dims, [0.0, 0.0, 0.0]).expect("make box");
    let vol = solid.mass_properties().volume_mm3;
    solid.export_step(path).expect("export step");
    let bytes = std::fs::read(path).expect("read step");
    (bytes, vol)
}

fn assert_dir_untouched(dir: &Path, existed_before: bool) {
    if !existed_before {
        assert!(
            !dir.exists() && std::fs::symlink_metadata(dir).is_err(),
            "extract_dir {} must NOT be created when validation fails",
            dir.display()
        );
    } else {
        let count = std::fs::read_dir(dir)
            .expect("read pre-existing empty extract_dir")
            .count();
        assert_eq!(
            count,
            0,
            "pre-existing extract_dir {} must remain completely empty on failed open",
            dir.display()
        );
    }
}

#[test]
fn backwards_compat_hainbuch_flange_store_deflate_and_unicode_roundtrip() {
    let root = CleanupDir(fresh_lab_dir("compat"));
    let step_path = root.0.join("Spannhuelse_SK65.step");
    let (step_bytes, _step_vol) = export_sample_step(&step_path, [35.0, 22.0, 35.0]);

    // 1. Standard save_hcproj + open_hcproj with Hainbuch_Spannflansch_DN110 + drawing + assembly STEP
    let flange = PartDocument::sample_hainbuch_flange();
    let base_out = flange.rebuild(0.5);
    assert!(
        base_out.diagnostics.is_empty(),
        "sample flange diags: {:?}",
        base_out.diagnostics
    );
    let flange_vol = base_out.mass_props.volume_mm3;

    let drw = DrawingDocument::for_part(&flange);
    let mut asm = AssemblyDocument::empty("Hainbuch_Spannflansch_Baugruppe");
    asm.add_step_component(
        "Spannhuelse_SK65",
        "HB-SK65",
        step_path.clone(),
        [0.0; 3],
        [0.0; 3],
        true,
        [0.5, 0.5, 0.55],
    );

    let pkg = ProjectPackage::from_part(flange.clone(), Some(drw.clone()), Some(asm));
    let hcproj_path = root.0.join("Hainbuch_Spannflansch_DN110.hcproj");
    let manifest = pkg.save_hcproj(&hcproj_path).expect("save hcproj");
    assert_eq!(manifest.schema_version, PROJECT_PACKAGE_VERSION);
    assert!(manifest
        .sha256_inventory
        .contains_key("imports/Spannhuelse_SK65.step"));

    std::fs::remove_file(&step_path).expect("delete original step");

    let extract_dir = root.0.join("extract_deflate");
    let opened =
        ProjectPackage::open_hcproj(&hcproj_path, &extract_dir).expect("open saved hcproj");
    assert_eq!(opened.project_name, "Hainbuch_Spannflansch_DN110");
    assert!(opened.drawing.is_some());
    assert!(opened.assembly.is_some());
    let reb = opened.part.rebuild(0.5);
    assert!(reb.diagnostics.is_empty());
    assert!((reb.mass_props.volume_mm3 - flange_vol).abs() < 2.0);

    // 2. Pure v1 STORE archive with OS directory records and single valid Unicode German umlaut filename
    let mut uni_part = PartDocument::empty("Hainbuch_Spannhuelse");
    uni_part.push_feature(
        "Spannhülse",
        FeatureKind::ImportedStep {
            path: PathBuf::from("imports/Spannh\u{00FC}lse.step"),
        },
    );
    let part_bytes = serde_json::to_vec_pretty(&uni_part).expect("serialize part");
    let drw_bytes = serde_json::to_vec_pretty(&drw).expect("serialize drawing");
    let part_entry = "parts/Hainbuch_Spannhuelse.hcad";
    let drw_entry = "drawings/drawing.hcdrw";
    let import_entry = "imports/Spannh\u{00FC}lse.step";

    let mut inv = BTreeMap::new();
    inv.insert(part_entry.to_string(), sha256_hex(&part_bytes));
    inv.insert(drw_entry.to_string(), sha256_hex(&drw_bytes));
    inv.insert(import_entry.to_string(), sha256_hex(&step_bytes));
    let uni_manifest = ProjectManifest {
        schema_version: 1,
        project_name: "Hainbuch_Spannhuelse".to_string(),
        created_utc_epoch_s: 1_700_000_000,
        active_part_entry: part_entry.to_string(),
        drawing_entry: Some(drw_entry.to_string()),
        assembly_entry: None,
        sha256_inventory: inv,
    };
    let manifest_bytes = serde_json::to_vec_pretty(&uni_manifest).expect("manifest json");
    let store_zip = build_custom_zip(&[
        CustomZipEntry::store("parts/", Vec::new()).with_unix_mode(0o040755),
        CustomZipEntry::store("imports/", Vec::new()).with_unix_mode(0o040755),
        CustomZipEntry::store("manifest.json", manifest_bytes).with_unix_mode(0o100644),
        CustomZipEntry::store(part_entry, part_bytes).with_unix_mode(0o100644),
        CustomZipEntry::deflate(drw_entry, drw_bytes).with_unix_mode(0o100644),
        CustomZipEntry::deflate(import_entry, step_bytes).with_unix_mode(0o100644),
    ]);
    let store_hcproj = root.0.join("v1_store_unicode.hcproj");
    std::fs::write(&store_hcproj, &store_zip).expect("write store zip");

    let extract_uni = root.0.join("extract_unicode");
    let loaded_uni =
        ProjectPackage::open_hcproj(&store_hcproj, &extract_uni).expect("open valid unicode zip");
    assert_eq!(loaded_uni.project_name, "Hainbuch_Spannhuelse");
    assert!(extract_uni
        .join("imports")
        .join("Spannh\u{00FC}lse.step")
        .exists());
}

#[test]
fn rejects_case_folding_collision_even_with_valid_sha256() {
    let root = CleanupDir(fresh_lab_dir("case_collision"));
    let mut part = PartDocument::sample_hainbuch_flange();
    part.push_feature(
        "ChuckImport",
        FeatureKind::ImportedStep {
            path: PathBuf::from("imports/CHUCK.STEP"),
        },
    );
    let part_bytes = serde_json::to_vec_pretty(&part).expect("part json");

    let zip = build_manifest_zip(
        "parts/Hainbuch_Spannflansch_DN110.hcad",
        part_bytes,
        PROJECT_PACKAGE_VERSION,
        vec![
            CustomZipEntry::store("imports/CHUCK.STEP", b"ISO-10303-21;LEGIT_UPPER;".to_vec()),
            CustomZipEntry::store(
                "imports/chuck.step",
                b"ISO-10303-21;HOSTILE_LOWER;".to_vec(),
            ),
        ],
        vec![],
        None,
        None,
        None,
    );
    let archive = root.0.join("case_collision.hcproj");
    std::fs::write(&archive, &zip).expect("write archive");

    let extract_dir = root.0.join("extract_none");
    let res = ProjectPackage::open_hcproj(&archive, &extract_dir);
    assert!(
        res.is_err(),
        "must reject case-folding collision imports/CHUCK.STEP vs imports/chuck.step"
    );
    assert_dir_untouched(&extract_dir, false);
}

#[test]
fn rejects_unicode_nfc_vs_nfd_and_combined_case_collisions() {
    let root = CleanupDir(fresh_lab_dir("unicode_collision"));
    let part = PartDocument::empty("UnicodeCollisionPart");
    let part_bytes = serde_json::to_vec_pretty(&part).expect("part json");

    let collision_pairs: &[(&str, &str, &str)] = &[
        (
            "nfc_vs_nfd",
            "imports/Spannh\u{00FC}lse.step",
            "imports/Spannhu\u{0308}lse.step",
        ),
        (
            "case_plus_unicode",
            "imports/SPANNH\u{00DC}LSE.STEP",
            "imports/Spannhu\u{0308}lse.step",
        ),
        (
            "combining_mark_order",
            "imports/e\u{0301}\u{0323}.step",
            "imports/e\u{0323}\u{0301}.step",
        ),
        (
            "non_import_case_collision",
            "parts/Secondary.hcad",
            "parts/secondary.hcad",
        ),
    ];

    for (label, entry_a, entry_b) in collision_pairs {
        let zip = build_manifest_zip(
            "parts/UnicodeCollisionPart.hcad",
            part_bytes.clone(),
            PROJECT_PACKAGE_VERSION,
            vec![
                CustomZipEntry::store(*entry_a, b"PAYLOAD_A".to_vec()),
                CustomZipEntry::store(*entry_b, b"PAYLOAD_B".to_vec()),
            ],
            vec![],
            None,
            None,
            None,
        );
        let archive = root.0.join(format!("{label}.hcproj"));
        std::fs::write(&archive, &zip).expect("write archive");

        let extract_dir = root.0.join(format!("extract_{label}"));
        let res = ProjectPackage::open_hcproj(&archive, &extract_dir);
        assert!(
            res.is_err(),
            "case '{label}' must reject canonical collision '{entry_a}' vs '{entry_b}'"
        );
        assert_dir_untouched(&extract_dir, false);
    }
}

#[test]
fn rejects_windows_reserved_names_trailing_dots_spaces_and_control_bidi_chars() {
    let root = CleanupDir(fresh_lab_dir("hostile_names"));
    let part = PartDocument::empty("HostileNamePart");
    let part_bytes = serde_json::to_vec_pretty(&part).expect("part json");

    let hostile_entries: &[(&str, &str)] = &[
        ("win_con", "imports/CON"),
        ("win_nul_ext", "imports/NUL.step"),
        ("win_com1", "imports/COM1.STEP"),
        ("win_lpt9", "imports/lpt9.stp"),
        ("win_aux_multi_ext", "imports/aux.tar.step"),
        ("win_prn_dir_seg", "PRN/flange.step"),
        ("trailing_dot", "imports/flange.step."),
        ("trailing_space", "imports/flange.step "),
        ("dir_trailing_dot", "imports./flange.step"),
        ("bidi_rlo", "imports/flange\u{202E}pets.step"),
        ("zwsp", "imports/flange\u{200B}.step"),
        ("ascii_ctrl", "imports/flange\u{0007}.step"),
        ("nul_char", "imports/flange\0.step"),
        ("backslash", "imports\\flange.step"),
        ("drive_prefix", "C:/Windows/flange.step"),
        ("leading_slash", "/imports/flange.step"),
        ("dotdot_non_import", "parts/../evil.hcad"),
    ];

    for (label, bad_name) in hostile_entries {
        let zip = build_manifest_zip(
            "parts/HostileNamePart.hcad",
            part_bytes.clone(),
            PROJECT_PACKAGE_VERSION,
            vec![
                CustomZipEntry::store("imports/valid_neighbor.step", b"VALID".to_vec()),
                CustomZipEntry::store(*bad_name, b"HOSTILE".to_vec()),
            ],
            vec![],
            None,
            None,
            None,
        );
        let archive = root.0.join(format!("{label}.hcproj"));
        std::fs::write(&archive, &zip).expect("write archive");

        let extract_dir = root.0.join(format!("extract_{label}"));
        let res = ProjectPackage::open_hcproj(&archive, &extract_dir);
        assert!(
            res.is_err(),
            "case '{label}' must reject hostile ZIP entry '{bad_name}'"
        );
        assert_dir_untouched(&extract_dir, false);
    }
}

#[test]
fn rejects_zip_symlink_and_special_file_modes_before_extraction() {
    let root = CleanupDir(fresh_lab_dir("zip_special_modes"));
    let part = PartDocument::empty("SpecialModePart");
    let part_bytes = serde_json::to_vec_pretty(&part).expect("part json");

    let cases: &[(&str, CustomZipEntry)] = &[
        (
            "unix_symlink",
            CustomZipEntry::store("imports/link.step", b"/etc/passwd".to_vec())
                .with_unix_mode(0o120777),
        ),
        (
            "unix_fifo",
            CustomZipEntry::store("imports/pipe.step", Vec::new()).with_unix_mode(0o010644),
        ),
        (
            "unix_chr",
            CustomZipEntry::store("imports/chr.step", Vec::new()).with_unix_mode(0o020600),
        ),
        (
            "unix_blk",
            CustomZipEntry::store("imports/blk.step", Vec::new()).with_unix_mode(0o060600),
        ),
        (
            "unix_sock",
            CustomZipEntry::store("imports/sock.step", Vec::new()).with_unix_mode(0o140755),
        ),
        (
            "windows_reparse_point",
            CustomZipEntry::store("imports/ntfs_link.step", b"target".to_vec())
                .with_windows_attr(0x0400),
        ),
    ];

    for (label, evil_entry) in cases {
        let zip = build_manifest_zip(
            "parts/SpecialModePart.hcad",
            part_bytes.clone(),
            PROJECT_PACKAGE_VERSION,
            vec![
                CustomZipEntry::store("imports/good_before.step", b"GOOD".to_vec()),
                evil_entry.clone(),
            ],
            vec![],
            None,
            None,
            None,
        );
        let archive = root.0.join(format!("{label}.hcproj"));
        std::fs::write(&archive, &zip).expect("write archive");

        let extract_dir = root.0.join(format!("extract_{label}"));
        let res = ProjectPackage::open_hcproj(&archive, &extract_dir);
        assert!(
            res.is_err(),
            "case '{label}' must reject special ZIP file mode before extraction"
        );
        assert_dir_untouched(&extract_dir, false);
    }
}

#[cfg(unix)]
#[test]
fn rejects_preexisting_host_symlinks_in_extract_dir_without_overwriting_targets() {
    use std::os::unix::fs::symlink;

    let root = CleanupDir(fresh_lab_dir("host_symlinks"));
    let step_path = root.0.join("spannhuelse.step");
    let _ = export_sample_step(&step_path, [20.0, 20.0, 20.0]);

    let mut part = PartDocument::sample_hainbuch_flange();
    part.push_feature(
        "Imported",
        FeatureKind::ImportedStep {
            path: step_path.clone(),
        },
    );
    let pkg = ProjectPackage::from_part(part, None, None);
    let archive = root.0.join("valid_flange.hcproj");
    pkg.save_hcproj(&archive).expect("save valid archive");

    // Case A: extract_dir/imports is a symlink to victim_dir
    let victim_dir_a = root.0.join("victim_dir_a");
    std::fs::create_dir_all(&victim_dir_a).expect("mkdir victim_dir_a");
    let extract_a = root.0.join("extract_a");
    std::fs::create_dir_all(&extract_a).expect("mkdir extract_a");
    symlink(&victim_dir_a, extract_a.join("imports")).expect("symlink imports");

    assert!(
        ProjectPackage::open_hcproj(&archive, &extract_a).is_err(),
        "must reject pre-existing symlink at extract_dir/imports"
    );
    assert_eq!(
        std::fs::read_dir(&victim_dir_a)
            .expect("read victim_dir_a")
            .count(),
        0,
        "victim_dir_a must remain untouched"
    );

    // Case B: extract_dir/imports/spannhuelse.step is a symlink to victim_file
    let victim_file = root.0.join("victim_file.txt");
    std::fs::write(&victim_file, b"VICTIM_ORIGINAL_BYTES").expect("write victim_file");
    let extract_b = root.0.join("extract_b");
    std::fs::create_dir_all(extract_b.join("imports")).expect("mkdir extract_b/imports");
    symlink(
        &victim_file,
        extract_b.join("imports").join("spannhuelse.step"),
    )
    .expect("symlink import file");

    assert!(
        ProjectPackage::open_hcproj(&archive, &extract_b).is_err(),
        "must reject pre-existing symlink at extract_dir/imports/<file>"
    );
    assert_eq!(
        std::fs::read(&victim_file).expect("read victim_file"),
        b"VICTIM_ORIGINAL_BYTES",
        "symlink target file must NOT be overwritten"
    );

    // Case C: extract_dir itself is a symlink to victim_dir_c
    let victim_dir_c = root.0.join("victim_dir_c");
    std::fs::create_dir_all(&victim_dir_c).expect("mkdir victim_dir_c");
    let extract_c = root.0.join("extract_c_link");
    symlink(&victim_dir_c, &extract_c).expect("symlink extract_dir");

    assert!(
        ProjectPackage::open_hcproj(&archive, &extract_c).is_err(),
        "must reject symlink extract_dir"
    );
    assert_eq!(
        std::fs::read_dir(&victim_dir_c)
            .expect("read victim_dir_c")
            .count(),
        0,
        "victim_dir_c must remain untouched"
    );
}

#[test]
fn pre_extraction_validation_leaves_extract_dir_100_percent_untouched_on_any_failure() {
    let root = CleanupDir(fresh_lab_dir("pre_extract_atomicity"));
    let valid_part = PartDocument::sample_hainbuch_flange();
    let valid_part_bytes = serde_json::to_vec_pretty(&valid_part).expect("part json");

    let valid_import =
        || CustomZipEntry::store("imports/flange_bushing.step", b"ISO-10303-21;".to_vec());

    let mut bad_step_ref_part = PartDocument::empty("BadRefPart");
    bad_step_ref_part.push_feature(
        "MissingImport",
        FeatureKind::ImportedStep {
            path: PathBuf::from("imports/not_in_inventory.step"),
        },
    );
    let bad_step_ref_bytes = serde_json::to_vec_pretty(&bad_step_ref_part).expect("bad ref json");

    let full_valid_zip = build_manifest_zip(
        "parts/Hainbuch_Spannflansch_DN110.hcad",
        valid_part_bytes.clone(),
        PROJECT_PACKAGE_VERSION,
        vec![valid_import()],
        vec![],
        None,
        None,
        Some(b"[]".to_vec()),
    );
    let truncated_zip = full_valid_zip[..full_valid_zip.len() / 2].to_vec();

    // Local vs Central Directory filename differential
    let local_mismatch_zip =
        build_custom_zip(&[
            CustomZipEntry::store("manifest.json", b"{}".to_vec()).with_local_name("other.json")
        ]);

    let failure_archives: Vec<(&str, Vec<u8>)> = vec![
        (
            "corrupt_part_json",
            build_manifest_zip(
                "parts/Hainbuch_Spannflansch_DN110.hcad",
                b"{not valid part json".to_vec(),
                PROJECT_PACKAGE_VERSION,
                vec![valid_import()],
                vec![],
                None,
                None,
                None,
            ),
        ),
        (
            "corrupt_drawing_json",
            build_manifest_zip(
                "parts/Hainbuch_Spannflansch_DN110.hcad",
                valid_part_bytes.clone(),
                PROJECT_PACKAGE_VERSION,
                vec![valid_import()],
                vec![],
                Some(("drawings/drawing.hcdrw", b"{bad drawing".to_vec())),
                None,
                None,
            ),
        ),
        (
            "corrupt_assembly_json",
            build_manifest_zip(
                "parts/Hainbuch_Spannflansch_DN110.hcad",
                valid_part_bytes.clone(),
                PROJECT_PACKAGE_VERSION,
                vec![valid_import()],
                vec![],
                None,
                Some(("assembly/assembly.hcasm", b"{bad assembly".to_vec())),
                None,
            ),
        ),
        (
            "corrupt_revisions_json",
            build_manifest_zip(
                "parts/Hainbuch_Spannflansch_DN110.hcad",
                valid_part_bytes.clone(),
                PROJECT_PACKAGE_VERSION,
                vec![valid_import()],
                vec![],
                None,
                None,
                Some(b"{bad revisions".to_vec()),
            ),
        ),
        (
            "schema_version_zero",
            build_manifest_zip(
                "parts/Hainbuch_Spannflansch_DN110.hcad",
                valid_part_bytes.clone(),
                0,
                vec![valid_import()],
                vec![],
                None,
                None,
                None,
            ),
        ),
        (
            "schema_version_future",
            build_manifest_zip(
                "parts/Hainbuch_Spannflansch_DN110.hcad",
                valid_part_bytes.clone(),
                PROJECT_PACKAGE_VERSION + 10,
                vec![valid_import()],
                vec![],
                None,
                None,
                None,
            ),
        ),
        (
            "bad_crc_on_import",
            build_manifest_zip(
                "parts/Hainbuch_Spannflansch_DN110.hcad",
                valid_part_bytes.clone(),
                PROJECT_PACKAGE_VERSION,
                vec![valid_import().with_bad_crc(0xDEAD_BEEF)],
                vec![],
                None,
                None,
                None,
            ),
        ),
        ("truncated_zip", truncated_zip),
        (
            "unverified_extra_zip_entry",
            build_manifest_zip(
                "parts/Hainbuch_Spannflansch_DN110.hcad",
                valid_part_bytes.clone(),
                PROJECT_PACKAGE_VERSION,
                vec![valid_import()],
                vec![CustomZipEntry::store(
                    "extra/unverified.bin",
                    b"SNEAKY".to_vec(),
                )],
                None,
                None,
                None,
            ),
        ),
        (
            "part_missing_import_ref",
            build_manifest_zip(
                "parts/BadRefPart.hcad",
                bad_step_ref_bytes,
                PROJECT_PACKAGE_VERSION,
                vec![valid_import()],
                vec![],
                None,
                None,
                None,
            ),
        ),
        ("local_vs_cd_name_mismatch", local_mismatch_zip),
    ];

    for (label, bytes) in failure_archives {
        let archive = root.0.join(format!("{label}.hcproj"));
        std::fs::write(&archive, &bytes).expect("write archive");

        // 1. Non-existent extract_dir must remain non-existent
        let fresh_extract = root.0.join(format!("fresh_{label}"));
        assert!(
            ProjectPackage::open_hcproj(&archive, &fresh_extract).is_err(),
            "case '{label}' must fail open_hcproj"
        );
        assert_dir_untouched(&fresh_extract, false);

        // 2. Pre-existing empty extract_dir must remain completely empty
        let empty_extract = root.0.join(format!("empty_{label}"));
        std::fs::create_dir_all(&empty_extract).expect("mkdir empty_extract");
        assert!(
            ProjectPackage::open_hcproj(&archive, &empty_extract).is_err(),
            "case '{label}' must fail open_hcproj (pre-existing empty dir)"
        );
        assert_dir_untouched(&empty_extract, true);
    }
}

#[cfg(unix)]
#[test]
fn rejects_symlinks_and_fifos_on_open_and_embed_step_without_blocking() {
    use std::os::unix::fs::symlink;
    use std::process::Command;
    use std::sync::mpsc;
    use std::time::Duration;

    let root = CleanupDir(fresh_lab_dir("toctou_fifo"));
    let real_step = root.0.join("real.step");
    let _ = export_sample_step(&real_step, [10.0, 10.0, 10.0]);

    let valid_pkg = ProjectPackage::from_part(PartDocument::sample_hainbuch_flange(), None, None);
    let real_hcproj = root.0.join("real.hcproj");
    valid_pkg.save_hcproj(&real_hcproj).expect("save real");

    // 1. Symlink .hcproj rejected
    let link_hcproj = root.0.join("link.hcproj");
    symlink(&real_hcproj, &link_hcproj).expect("symlink hcproj");
    let ext_link = root.0.join("ext_link");
    assert!(
        ProjectPackage::open_hcproj(&link_hcproj, &ext_link).is_err(),
        "open_hcproj must reject symlink archive path"
    );
    assert_dir_untouched(&ext_link, false);

    // 2. Symlink STEP file rejected during save_hcproj
    let link_step = root.0.join("link.step");
    symlink(&real_step, &link_step).expect("symlink step");
    let mut part_with_link = PartDocument::empty("SymlinkStepPart");
    part_with_link.push_feature(
        "LinkStep",
        FeatureKind::ImportedStep {
            path: link_step.clone(),
        },
    );
    let pkg_link = ProjectPackage::from_part(part_with_link, None, None);
    assert!(
        pkg_link
            .save_hcproj(&root.0.join("from_link.hcproj"))
            .is_err(),
        "save_hcproj must reject symlink STEP source"
    );

    // 3. FIFO at .hcproj path must fail immediately without blocking
    let fifo_hcproj = root.0.join("evil_fifo.hcproj");
    let status = Command::new("mkfifo")
        .arg(&fifo_hcproj)
        .status()
        .expect("run mkfifo");
    assert!(status.success(), "mkfifo failed");

    let fifo_clone = fifo_hcproj.clone();
    let ext_fifo = root.0.join("ext_fifo");
    let ext_fifo_clone = ext_fifo.clone();
    let (tx, rx) = mpsc::channel();
    let handle = std::thread::spawn(move || {
        let res = ProjectPackage::open_hcproj(&fifo_clone, &ext_fifo_clone);
        let _ = tx.send(res.is_err());
    });

    match rx.recv_timeout(Duration::from_secs(2)) {
        Ok(is_err) => {
            let _ = handle.join();
            assert!(is_err, "open_hcproj must reject FIFO");
            assert_dir_untouched(&ext_fifo, false);
        }
        Err(_) => {
            // Unblock the hung open() on the FIFO so test runner exits cleanly
            let _ = std::fs::OpenOptions::new().write(true).open(&fifo_hcproj);
            let _ = handle.join();
            panic!(
                "open_hcproj hung/blocked on FIFO instead of failing closed via regular-file check"
            );
        }
    }
}

#[cfg(unix)]
#[test]
fn atomic_save_resists_preplanted_tmp_symlinks_and_preserves_existing_archive_on_error() {
    use std::os::unix::fs::symlink;

    let root = CleanupDir(fresh_lab_dir("atomic_save"));
    let hcproj_path = root.0.join("Hainbuch_Spannflansch_DN110.hcproj");

    // Save initial v1 archive
    let part_v1 = PartDocument::sample_hainbuch_flange();
    let pkg_v1 = ProjectPackage::from_part(part_v1, None, None);
    pkg_v1.save_hcproj(&hcproj_path).expect("save v1");
    let v1_bytes = std::fs::read(&hcproj_path).expect("read v1");

    // Plant predictable .tmp symlinks targeting a victim sentinel file
    let victim = root.0.join("victim_sentinel.txt");
    std::fs::write(&victim, b"UNTOUCHED_SENTINEL").expect("write victim");
    let pid = std::process::id();
    let stem = "Hainbuch_Spannflansch_DN110.hcproj";
    symlink(&victim, root.0.join(format!(".{stem}.tmp"))).expect("symlink generic tmp");
    for seq in 0..64u64 {
        let planted = root.0.join(format!(".{stem}.{pid}.{seq}.tmp"));
        let _ = symlink(&victim, &planted);
    }

    // Save updated v2 archive over existing target
    let mut part_v2 = PartDocument::sample_hainbuch_flange();
    part_v2.name = "Hainbuch_Spannflansch_DN110_Rev2".to_string();
    let pkg_v2 = ProjectPackage::from_part(part_v2, None, None);
    pkg_v2.save_hcproj(&hcproj_path).expect("save v2");

    assert_eq!(
        std::fs::read(&victim).expect("read victim"),
        b"UNTOUCHED_SENTINEL",
        "save_hcproj MUST NEVER follow or overwrite pre-planted .tmp symlinks"
    );
    let target_meta = std::fs::symlink_metadata(&hcproj_path).expect("lstat target");
    assert!(
        !target_meta.file_type().is_symlink() && target_meta.file_type().is_file(),
        "saved .hcproj target must be a regular non-symlink file"
    );
    let opened_v2 =
        ProjectPackage::open_hcproj(&hcproj_path, &root.0.join("ext_v2")).expect("open v2");
    assert_eq!(opened_v2.project_name, "Hainbuch_Spannflansch_DN110_Rev2");
    let v2_bytes = std::fs::read(&hcproj_path).expect("read v2");
    assert_ne!(v1_bytes, v2_bytes);

    // Failed save (missing external STEP) must leave v2 archive 100% intact
    let mut bad_v3 = PartDocument::empty("Broken_Rev3");
    bad_v3.push_feature(
        "MissingStep",
        FeatureKind::ImportedStep {
            path: root.0.join("does_not_exist.step"),
        },
    );
    let pkg_v3 = ProjectPackage::from_part(bad_v3, None, None);
    assert!(
        pkg_v3.save_hcproj(&hcproj_path).is_err(),
        "failed save must return Err"
    );
    assert_eq!(
        std::fs::read(&hcproj_path).expect("read v2 after failed v3"),
        v2_bytes,
        "failed save MUST preserve existing valid .hcproj byte-for-byte"
    );
}

#[test]
fn crash_recovery_restores_valid_backup_and_cleans_orphaned_temps_without_masking_tampering() {
    let root = CleanupDir(fresh_lab_dir("crash_recovery"));
    let step_path = root.0.join("Spannzange_SK65.step");
    let (_, _) = export_sample_step(&step_path, [28.0, 16.0, 28.0]);

    let mut flange = PartDocument::sample_hainbuch_flange();
    let expected_vol = flange.rebuild(0.5).mass_props.volume_mm3;
    flange.push_feature(
        "Spannzange",
        FeatureKind::ImportedStep {
            path: step_path.clone(),
        },
    );
    let drw = DrawingDocument::for_part(&flange);
    let pkg = ProjectPackage::from_part(flange, Some(drw), None);

    let hcproj_path = root.0.join("Hainbuch_Spannflansch_DN110.hcproj");
    pkg.save_hcproj(&hcproj_path).expect("save primary");
    let valid_bytes = std::fs::read(&hcproj_path).expect("read valid primary");
    std::fs::remove_file(&step_path).expect("remove source step");

    // 1. Mid-write crash left orphaned incomplete .tmp sibling alongside valid primary
    let orphan_tmp = root
        .0
        .join(".Hainbuch_Spannflansch_DN110.hcproj.99999.deadbeef.tmp");
    std::fs::write(&orphan_tmp, &valid_bytes[..32]).expect("write orphan tmp");
    let ext_1 = root.0.join("ext_primary_cleanup");
    let (opened_1, report_1) =
        ProjectPackage::recover_and_open_hcproj(&hcproj_path, &ext_1).expect("recover primary");
    assert_eq!(report_1.source, ProjectRecoverySource::Primary);
    assert!(report_1.recovered_from.is_none());
    assert!(
        report_1.cleaned_temp_files.contains(&orphan_tmp),
        "expected orphaned tmp cleanup, got: {:?}",
        report_1.cleaned_temp_files
    );
    assert!(!orphan_tmp.exists(), "orphaned tmp file must be deleted");
    assert_eq!(opened_1.project_name, "Hainbuch_Spannflansch_DN110");

    // 2. Simulated mid-replace crash: primary missing, valid sibling .bak + incomplete .tmp present
    let backup_path = ProjectPackage::backup_path_for(&hcproj_path);
    std::fs::write(&backup_path, &valid_bytes).expect("plant valid backup");
    std::fs::remove_file(&hcproj_path).expect("simulate missing primary");
    let orphan_tmp_2 = root
        .0
        .join(".Hainbuch_Spannflansch_DN110.hcproj.99999.cafebabe.tmp");
    std::fs::write(&orphan_tmp_2, b"PK\x03\x04partial").expect("write partial tmp");

    // Strict open_hcproj MUST NOT silently hide missing primary
    let ext_strict_missing = root.0.join("ext_strict_missing");
    assert!(ProjectPackage::open_hcproj(&hcproj_path, &ext_strict_missing).is_err());
    assert_dir_untouched(&ext_strict_missing, false);

    // Explicit crash recovery restores .bak -> primary atomically and cleans up .bak & .tmp
    let ext_2 = root.0.join("ext_restored_missing");
    let (opened_2, report_2) = ProjectPackage::recover_and_open_hcproj(&hcproj_path, &ext_2)
        .expect("recover missing primary from backup");
    assert_eq!(report_2.source, ProjectRecoverySource::RestoredFromBackup);
    assert_eq!(
        report_2.recovered_from.as_deref(),
        Some(backup_path.as_path())
    );
    assert!(report_2.removed_stale_backup);
    assert!(!backup_path.exists(), "backup removed after atomic restore");
    assert!(!orphan_tmp_2.exists(), "orphan tmp removed after restore");
    assert_eq!(
        std::fs::read(&hcproj_path).expect("read restored primary"),
        valid_bytes
    );
    assert!(opened_2.drawing.is_some());
    assert!(ext_2.join("imports").join("Spannzange_SK65.step").exists());

    // Re-opening restored primary via strict open_hcproj succeeds and rebuilds cleanly
    let ext_reopen = root.0.join("ext_reopen_after_restore");
    let reopened =
        ProjectPackage::open_hcproj(&hcproj_path, &ext_reopen).expect("open restored primary");
    assert_eq!(reopened.project_name, "Hainbuch_Spannflansch_DN110");
    assert!(expected_vol > 0.0);

    // 3. Simulated crash leaving 0-byte primary + valid .bak -> restores from .bak
    std::fs::write(&backup_path, &valid_bytes).expect("plant backup for 0-byte");
    std::fs::write(&hcproj_path, b"").expect("truncate primary to 0 bytes");
    assert!(ProjectPackage::open_hcproj(&hcproj_path, &root.0.join("ext_0b_strict")).is_err());
    let ext_3 = root.0.join("ext_restored_0b");
    let (_, report_3) = ProjectPackage::recover_and_open_hcproj(&hcproj_path, &ext_3)
        .expect("recover 0-byte primary");
    assert_eq!(report_3.source, ProjectRecoverySource::RestoredFromBackup);
    assert_eq!(std::fs::read(&hcproj_path).expect("restored"), valid_bytes);

    // 4. Simulated crash leaving mid-ZIP truncated primary (PK\x03\x04 prefix, cut in half) + valid .bak
    std::fs::write(&backup_path, &valid_bytes).expect("plant backup for truncated zip");
    std::fs::write(&hcproj_path, &valid_bytes[..valid_bytes.len() / 2])
        .expect("write half-written zip");
    assert!(ProjectPackage::open_hcproj(&hcproj_path, &root.0.join("ext_trunc_strict")).is_err());
    let ext_4 = root.0.join("ext_restored_trunc");
    let (_, report_4) = ProjectPackage::recover_and_open_hcproj(&hcproj_path, &ext_4)
        .expect("recover mid-write truncated zip");
    assert_eq!(report_4.source, ProjectRecoverySource::RestoredFromBackup);
    assert_eq!(std::fs::read(&hcproj_path).expect("restored"), valid_bytes);

    // 5. CRITICAL: Tampered complete ZIP (SHA-256 mismatch) alongside valid .bak MUST FAIL CLOSED!
    let mut tampered_inv = BTreeMap::new();
    let p_bytes = serde_json::to_vec_pretty(&PartDocument::empty("Tampered")).expect("json");
    tampered_inv.insert(
        "parts/Tampered.hcad".to_string(),
        "0".repeat(64), // wrong SHA-256!
    );
    let tampered_manifest = ProjectManifest {
        schema_version: PROJECT_PACKAGE_VERSION,
        project_name: "Tampered".to_string(),
        created_utc_epoch_s: 1_700_000_000,
        active_part_entry: "parts/Tampered.hcad".to_string(),
        drawing_entry: None,
        assembly_entry: None,
        sha256_inventory: tampered_inv,
    };
    let tampered_zip = build_custom_zip(&[
        CustomZipEntry::store(
            "manifest.json",
            serde_json::to_vec_pretty(&tampered_manifest).expect("manifest"),
        ),
        CustomZipEntry::store("parts/Tampered.hcad", p_bytes),
    ]);
    std::fs::write(&backup_path, &valid_bytes).expect("plant valid backup alongside tampered");
    std::fs::write(&hcproj_path, &tampered_zip).expect("write tampered primary");
    let ext_tampered = root.0.join("ext_tampered");
    assert!(
        ProjectPackage::recover_and_open_hcproj(&hcproj_path, &ext_tampered).is_err(),
        "recover_and_open_hcproj MUST NEVER silently mask a SHA-256 tampered primary using .bak"
    );
    assert_dir_untouched(&ext_tampered, false);
    assert_eq!(
        std::fs::read(&hcproj_path).expect("tampered primary unchanged"),
        tampered_zip,
        "failed recovery on tampered archive must not overwrite primary"
    );

    // 6. Non-ZIP garbage overwrite alongside valid .bak MUST FAIL CLOSED!
    std::fs::write(&hcproj_path, b"MALICIOUS_NON_ZIP_OVERWRITE").expect("write non-zip");
    let ext_garbage = root.0.join("ext_garbage");
    assert!(
        ProjectPackage::recover_and_open_hcproj(&hcproj_path, &ext_garbage).is_err(),
        "recover_and_open_hcproj MUST reject non-ZIP overwrite even when .bak exists"
    );
    assert_dir_untouched(&ext_garbage, false);
}

#[cfg(unix)]
#[test]
fn recovery_and_save_reject_symlinked_backup_and_target_paths_and_fifo_step() {
    use std::os::unix::fs::symlink;
    use std::process::Command;
    use std::sync::mpsc;
    use std::time::Duration;

    let root = CleanupDir(fresh_lab_dir("recovery_symlink_fifo"));
    let hcproj_path = root.0.join("flange.hcproj");
    let pkg = ProjectPackage::from_part(PartDocument::sample_hainbuch_flange(), None, None);
    pkg.save_hcproj(&hcproj_path).expect("save baseline");
    let valid_bytes = std::fs::read(&hcproj_path).expect("read baseline");

    // 1. Pre-planted symlink at .bak rejected by save_hcproj without overwriting victim
    let victim = root.0.join("bak_victim.txt");
    std::fs::write(&victim, b"BAK_VICTIM_INTACT").expect("write victim");
    let backup_path = ProjectPackage::backup_path_for(&hcproj_path);
    symlink(&victim, &backup_path).expect("symlink .bak");
    assert!(
        pkg.save_hcproj(&hcproj_path).is_err(),
        "save_hcproj must reject pre-existing symlink at .bak path"
    );
    assert_eq!(
        std::fs::read(&victim).expect("read victim"),
        b"BAK_VICTIM_INTACT"
    );

    // 2. Symlinked .bak rejected by recover_and_open_hcproj when primary is missing
    std::fs::remove_file(&hcproj_path).expect("remove primary");
    let real_bak = root.0.join("outside_real.hcproj");
    std::fs::write(&real_bak, &valid_bytes).expect("write outside");
    std::fs::remove_file(&backup_path).expect("remove old bak link");
    symlink(&real_bak, &backup_path).expect("symlink .bak to outside");
    let ext_bak_link = root.0.join("ext_bak_link");
    assert!(
        ProjectPackage::recover_and_open_hcproj(&hcproj_path, &ext_bak_link).is_err(),
        "recover_and_open_hcproj must reject symlinked .bak file"
    );
    assert_dir_untouched(&ext_bak_link, false);

    // 3. save_hcproj rejects pre-existing symlink at target .hcproj path
    let target_victim = root.0.join("target_victim.txt");
    std::fs::write(&target_victim, b"TARGET_VICTIM_INTACT").expect("write target victim");
    let symlink_target = root.0.join("symlink_target.hcproj");
    symlink(&target_victim, &symlink_target).expect("symlink target");
    assert!(
        pkg.save_hcproj(&symlink_target).is_err(),
        "save_hcproj must reject pre-existing symlink target"
    );
    assert_eq!(
        std::fs::read(&target_victim).expect("read target victim"),
        b"TARGET_VICTIM_INTACT"
    );

    // 4. save_hcproj rejects FIFO STEP source immediately without blocking
    let fifo_step = root.0.join("evil_step.step");
    let status = Command::new("mkfifo")
        .arg(&fifo_step)
        .status()
        .expect("run mkfifo");
    assert!(status.success(), "mkfifo failed");

    let mut part_fifo = PartDocument::empty("FifoStepPart");
    part_fifo.push_feature(
        "FifoImport",
        FeatureKind::ImportedStep {
            path: fifo_step.clone(),
        },
    );
    let pkg_fifo = ProjectPackage::from_part(part_fifo, None, None);
    let out_fifo = root.0.join("from_fifo.hcproj");
    let (tx, rx) = mpsc::channel();
    let handle = std::thread::spawn(move || {
        let res = pkg_fifo.save_hcproj(&out_fifo);
        let _ = tx.send(res.is_err());
    });
    match rx.recv_timeout(Duration::from_secs(2)) {
        Ok(is_err) => {
            let _ = handle.join();
            assert!(is_err, "save_hcproj must reject FIFO STEP input");
        }
        Err(_) => {
            let _ = std::fs::OpenOptions::new().write(true).open(&fifo_step);
            let _ = handle.join();
            panic!("save_hcproj hung/blocked on FIFO STEP input");
        }
    }
}

#[test]
fn rejects_extended_unicode_collisions_and_structural_zip_anomalies() {
    let root = CleanupDir(fresh_lab_dir("unicode_and_zip_struct"));
    let part = PartDocument::empty("ExtendedChecks");
    let part_bytes = serde_json::to_vec_pretty(&part).expect("part json");

    // 1. Extended Unicode NFC/NFD & full case-folding collisions
    let extra_collisions: &[(&str, &str, &str)] = &[
        (
            "hangul_nfc_nfd",
            "imports/\u{AC00}.step",
            "imports/\u{1100}\u{1161}.step",
        ),
        (
            "kana_dakuten",
            "imports/\u{304C}.step",
            "imports/\u{304B}\u{3099}.step",
        ),
        (
            "german_eszett",
            "imports/Ma\u{00DF}.step",
            "imports/MASS.step",
        ),
        (
            "angstrom_ring",
            "imports/\u{212B}.step",
            "imports/a\u{030A}.step",
        ),
        (
            "parent_dir_vs_file",
            "imports/sub",
            "imports/SUB/nested.step",
        ),
    ];
    for (label, a, b) in extra_collisions {
        let zip = build_manifest_zip(
            "parts/ExtendedChecks.hcad",
            part_bytes.clone(),
            PROJECT_PACKAGE_VERSION,
            vec![
                CustomZipEntry::store(*a, b"A".to_vec()),
                CustomZipEntry::store(*b, b"B".to_vec()),
            ],
            vec![],
            None,
            None,
            None,
        );
        let archive = root.0.join(format!("{label}.hcproj"));
        std::fs::write(&archive, &zip).expect("write archive");
        let ext = root.0.join(format!("ext_{label}"));
        assert!(
            ProjectPackage::open_hcproj(&archive, &ext).is_err(),
            "must reject extended collision '{label}' ({a} vs {b})"
        );
        assert_dir_untouched(&ext, false);
    }

    // 2. Entry count exceeding MAX_ZIP_ENTRIES (16385 declared in EOCD)
    let mut eocd_many = Vec::new();
    eocd_many.extend_from_slice(&0x0605_4B50u32.to_le_bytes());
    eocd_many.extend_from_slice(&0u16.to_le_bytes());
    eocd_many.extend_from_slice(&0u16.to_le_bytes());
    eocd_many.extend_from_slice(&16_385u16.to_le_bytes());
    eocd_many.extend_from_slice(&16_385u16.to_le_bytes());
    eocd_many.extend_from_slice(&0u32.to_le_bytes());
    eocd_many.extend_from_slice(&0u32.to_le_bytes());
    eocd_many.extend_from_slice(&0u16.to_le_bytes());
    let many_path = root.0.join("too_many_entries.hcproj");
    std::fs::write(&many_path, &eocd_many).expect("write many entries");
    let ext_many = root.0.join("ext_many");
    assert!(ProjectPackage::open_hcproj(&many_path, &ext_many).is_err());
    assert_dir_untouched(&ext_many, false);

    // 3. Multi-disk EOCD rejected
    let mut multidisk = build_manifest_zip(
        "parts/ExtendedChecks.hcad",
        part_bytes.clone(),
        PROJECT_PACKAGE_VERSION,
        vec![],
        vec![],
        None,
        None,
        None,
    );
    let eocd_pos = multidisk.len() - 22;
    multidisk[eocd_pos + 4..eocd_pos + 6].copy_from_slice(&1u16.to_le_bytes());
    let md_path = root.0.join("multidisk.hcproj");
    std::fs::write(&md_path, &multidisk).expect("write multidisk");
    let ext_md = root.0.join("ext_md");
    assert!(ProjectPackage::open_hcproj(&md_path, &ext_md).is_err());
    assert_dir_untouched(&ext_md, false);

    // 4. Encrypted ZIP entry (gp_flags bit 0) rejected
    let mut encrypted = build_manifest_zip(
        "parts/ExtendedChecks.hcad",
        part_bytes.clone(),
        PROJECT_PACKAGE_VERSION,
        vec![],
        vec![],
        None,
        None,
        None,
    );
    let cd_pos = encrypted
        .windows(4)
        .position(|w| w == [0x50, 0x4B, 0x01, 0x02])
        .expect("find CD");
    encrypted[cd_pos + 8] |= 0x01;
    let enc_path = root.0.join("encrypted.hcproj");
    std::fs::write(&enc_path, &encrypted).expect("write encrypted");
    let ext_enc = root.0.join("ext_enc");
    assert!(ProjectPackage::open_hcproj(&enc_path, &ext_enc).is_err());
    assert_dir_untouched(&ext_enc, false);

    // 5. Non-empty directory record ("imports/" carrying bytes) rejected
    let non_empty_dir = build_custom_zip(&[CustomZipEntry::store(
        "imports/",
        b"SMUGGLED_DIR_PAYLOAD".to_vec(),
    )]);
    let ned_path = root.0.join("non_empty_dir.hcproj");
    std::fs::write(&ned_path, &non_empty_dir).expect("write non-empty dir");
    let ext_ned = root.0.join("ext_ned");
    assert!(ProjectPackage::open_hcproj(&ned_path, &ext_ned).is_err());
    assert_dir_untouched(&ext_ned, false);

    // 6. Directory vs File case collision ("imports/foo/" vs "imports/FOO") rejected
    let dir_file_col = build_custom_zip(&[
        CustomZipEntry::store("imports/foo/", Vec::new()),
        CustomZipEntry::store("imports/FOO", b"FILE".to_vec()),
    ]);
    let dfc_path = root.0.join("dir_file_col.hcproj");
    std::fs::write(&dfc_path, &dir_file_col).expect("write dir_file_col");
    let ext_dfc = root.0.join("ext_dfc");
    assert!(ProjectPackage::open_hcproj(&dfc_path, &ext_dfc).is_err());
    assert_dir_untouched(&ext_dfc, false);
}

#[test]
fn save_hcproj_sanitizes_windows_reserved_project_and_step_names_cleanly() {
    let root = CleanupDir(fresh_lab_dir("sanitize_reserved"));
    let mut part = PartDocument::empty("CON");

    #[cfg(unix)]
    {
        let reserved_step = root.0.join("NUL.step");
        let _ = export_sample_step(&reserved_step, [15.0, 15.0, 15.0]);
        part.push_feature(
            "ReservedImport",
            FeatureKind::ImportedStep {
                path: reserved_step,
            },
        );
    }

    let pkg = ProjectPackage::from_part(part, None, None);
    let archive = root.0.join("reserved_safe.hcproj");
    let manifest = pkg
        .save_hcproj(&archive)
        .expect("save project with reserved project/step name");
    assert_eq!(manifest.active_part_entry, "parts/Part_CON.hcad");
    #[cfg(unix)]
    assert!(
        manifest
            .sha256_inventory
            .contains_key("imports/imp_NUL.step"),
        "expected sanitized reserved step name, got: {:?}",
        manifest.sha256_inventory.keys().collect::<Vec<_>>()
    );

    let ext = root.0.join("ext_reserved_safe");
    let opened = ProjectPackage::open_hcproj(&archive, &ext)
        .expect("reopen sanitized reserved project archive");
    assert_eq!(opened.project_name, "CON");
}

#[test]
fn rejects_unverified_unicode_blocks_and_cyrillic_ccc_collisions_while_accepting_verified_scripts()
{
    let root = CleanupDir(fresh_lab_dir("unicode_domain_completeness"));
    let part = PartDocument::empty("UnicodeDomainPart");
    let part_bytes = serde_json::to_vec_pretty(&part).expect("part json");

    // 1. Adversarial entries outside the UCD-16-verified 34,157-scalar archive domain MUST fail
    //    closed BEFORE creating extract_dir or writing a single byte to disk.
    let out_of_domain_cases: &[(&str, &str)] = &[
        ("greek_extended_1f00", "imports/\u{1F00}lpha.step"),
        ("greek_extended_1f80", "imports/\u{1F80}mega.step"),
        ("cjk_compat_f900", "imports/\u{F900}.step"),
        ("cjk_compat_supp_2f800", "imports/\u{2F800}.step"),
        ("hebrew_combining", "imports/\u{05D0}\u{05B0}.step"),
        ("arabic_combining", "imports/\u{0627}\u{0653}.step"),
        ("devanagari_script", "imports/\u{0915}\u{093C}.step"),
        ("rare_combining_1ab0", "imports/part\u{1AB0}.step"),
        ("rare_combining_1dc0", "imports/part\u{1DC0}.step"),
        ("rare_combining_fe20", "imports/part\u{FE20}.step"),
        ("compat_ligature_fb01", "imports/\u{FB01}lange.step"),
        ("fullwidth_ff21", "imports/\u{FF21}bc.step"),
    ];

    for (label, entry_name) in out_of_domain_cases {
        let zip = build_manifest_zip(
            "parts/UnicodeDomainPart.hcad",
            part_bytes.clone(),
            PROJECT_PACKAGE_VERSION,
            vec![CustomZipEntry::store(*entry_name, b"STEP_DATA".to_vec())],
            vec![],
            None,
            None,
            None,
        );
        let archive = root.0.join(format!("{label}.hcproj"));
        std::fs::write(&archive, &zip).expect("write out-of-domain archive");
        let ext = root.0.join(format!("ext_{label}"));
        assert!(
            ProjectPackage::open_hcproj(&archive, &ext).is_err(),
            "case '{label}' must fail closed on out-of-domain Unicode entry '{entry_name}'"
        );
        assert_dir_untouched(&ext, false);
    }

    // 2. Cyrillic combining marks U+0483..=U+0487 (CCC=230) vs U+0323 (CCC=220) collision MUST
    //    be caught and rejected fail-closed.
    let cyr_col_zip = build_manifest_zip(
        "parts/UnicodeDomainPart.hcad",
        part_bytes.clone(),
        PROJECT_PACKAGE_VERSION,
        vec![
            CustomZipEntry::store("imports/\u{0430}\u{0483}\u{0323}.step", b"CYR_A".to_vec()),
            CustomZipEntry::store("imports/\u{0430}\u{0323}\u{0483}.step", b"CYR_B".to_vec()),
        ],
        vec![],
        None,
        None,
        None,
    );
    let cyr_col_path = root.0.join("cyrillic_ccc_collision.hcproj");
    std::fs::write(&cyr_col_path, &cyr_col_zip).expect("write cyrillic collision");
    let ext_cyr_col = root.0.join("ext_cyr_col");
    assert!(
        ProjectPackage::open_hcproj(&cyr_col_path, &ext_cyr_col).is_err(),
        "must reject Cyrillic CCC=230 vs CCC=220 combining-order collision"
    );
    assert_dir_untouched(&ext_cyr_col, false);

    // 3. Legitimate international filenames across ALL verified blocks remain 100% supported.
    let verified_entries = [
        "imports/Spannh\u{00FC}lse_Ma\u{00DF}.step",
        "imports/Pi\u{00E8}ce_\u{00E9}talon.step",
        "imports/\u{03A6}\u{03BB}\u{03AC}\u{03BD}\u{03C4}\u{03B6}\u{03B1}.step",
        "imports/\u{0412}\u{0442}\u{0443}\u{043B}\u{043A}\u{0430}_65.step",
        "imports/\u{30AF}\u{30E9}\u{30F3}\u{30D7}_\u{30AC}.step",
        "imports/\u{CC99}_\u{AC00}\u{ACF5}.step",
        "imports/\u{5939}\u{5177}_65.step",
    ];
    let zip_ok = build_manifest_zip(
        "parts/UnicodeDomainPart.hcad",
        part_bytes,
        PROJECT_PACKAGE_VERSION,
        verified_entries
            .iter()
            .map(|name| CustomZipEntry::store(*name, b"ISO-10303-21;".to_vec()))
            .collect(),
        vec![],
        None,
        None,
        None,
    );
    let ok_path = root.0.join("verified_international.hcproj");
    std::fs::write(&ok_path, &zip_ok).expect("write verified international archive");
    let ext_ok = root.0.join("ext_verified_international");
    let loaded = ProjectPackage::open_hcproj(&ok_path, &ext_ok)
        .expect("verified international archive must open cleanly");
    assert_eq!(loaded.project_name, "Hainbuch_Spannflansch_DN110");
    for entry in verified_entries {
        let fname = entry.strip_prefix("imports/").expect("imports prefix");
        assert!(
            ext_ok.join("imports").join(fname).exists(),
            "expected extracted file '{fname}'"
        );
    }
}

#[cfg(unix)]
#[test]
fn rejects_deep_grandparent_symlink_and_nondir_ancestors_without_touching_victim() {
    use std::os::unix::fs::symlink;

    let root = CleanupDir(fresh_lab_dir("deep_ancestor_symlink"));
    let step_path = root.0.join("bushing.step");
    let _ = export_sample_step(&step_path, [18.0, 12.0, 18.0]);

    let mut part = PartDocument::sample_hainbuch_flange();
    part.push_feature(
        "Bushing",
        FeatureKind::ImportedStep {
            path: step_path.clone(),
        },
    );
    let archive = root.0.join("flange_deep.hcproj");
    ProjectPackage::from_part(part, None, None)
        .save_hcproj(&archive)
        .expect("save archive");

    let victim = root.0.join("victim_root");
    let victim_child = victim.join("existing_child");
    std::fs::create_dir_all(&victim_child).expect("mkdir victim_child");

    let link_gp = root.0.join("link_gp");
    symlink(&victim, &link_gp).expect("symlink grandparent");

    // 1. Grandparent symlink with existing immediate parent directory inside victim
    let ext_gp = link_gp.join("existing_child").join("out");
    assert!(
        ProjectPackage::open_hcproj(&archive, &ext_gp).is_err(),
        "must reject grandparent symlink even when immediate parent exists"
    );
    assert!(
        !victim_child.join("out").exists(),
        "victim_child/out must NOT be created"
    );

    // 2. Great-grandparent symlink with existing child + non-existent intermediate parent
    let ext_ggp = link_gp.join("existing_child").join("new_mid").join("out");
    assert!(
        ProjectPackage::open_hcproj(&archive, &ext_ggp).is_err(),
        "must reject great-grandparent symlink before creating intermediate directories"
    );
    assert!(
        !victim_child.join("new_mid").exists(),
        "victim_child/new_mid must NOT be created"
    );

    // 3. Regular file ancestor component
    let blocker = root.0.join("file_ancestor");
    std::fs::write(&blocker, b"NOT_A_DIR").expect("write blocker");
    assert!(
        ProjectPackage::open_hcproj(&archive, &blocker.join("mid").join("out")).is_err(),
        "must reject non-directory ancestor component"
    );
}

#[cfg(unix)]
fn snapshot_dir_tree(root: &Path) -> BTreeMap<PathBuf, Option<Vec<u8>>> {
    fn walk(base: &Path, dir: &Path, out: &mut BTreeMap<PathBuf, Option<Vec<u8>>>) {
        let mut entries: Vec<_> = std::fs::read_dir(dir)
            .expect("read dir for snapshot")
            .map(|e| e.expect("dir entry"))
            .collect();
        entries.sort_by_key(|e| e.file_name());
        for ent in entries {
            let p = ent.path();
            let rel = p.strip_prefix(base).expect("strip prefix").to_path_buf();
            let meta = std::fs::symlink_metadata(&p).expect("lstat snapshot entry");
            if meta.file_type().is_dir() {
                out.insert(rel, None);
                walk(base, &p, out);
            } else {
                let bytes = std::fs::read(&p).expect("read snapshot file");
                out.insert(rel, Some(bytes));
            }
        }
    }
    let mut out = BTreeMap::new();
    walk(root, root, &mut out);
    out
}

#[cfg(unix)]
fn count_tmp_files_recursive(dir: &Path) -> usize {
    let mut count = 0usize;
    let Ok(rd) = std::fs::read_dir(dir) else {
        return 0;
    };
    for ent in rd.flatten() {
        let p = ent.path();
        if let Ok(meta) = std::fs::symlink_metadata(&p) {
            if meta.file_type().is_dir() {
                count += count_tmp_files_recursive(&p);
            } else if ent
                .file_name()
                .to_str()
                .is_some_and(|n| n.ends_with(".tmp"))
            {
                count += 1;
            }
        }
    }
    count
}

#[cfg(unix)]
#[test]
fn adversarial_dir_swap_before_subdir_enter_fails_closed_with_zero_victim_writes() {
    use std::os::unix::fs::symlink;

    let root = CleanupDir(fresh_lab_dir("dirfd_swap_case_a"));

    // --- Case (a1): Swap `dest/assets` -> symlink to `<external_victim_dir>` RIGHT between
    //     pinning `root_fd` and creating/entering `assets/sub`. ---
    {
        let victim_dir = root.0.join("victim_a1");
        std::fs::create_dir_all(victim_dir.join("sub")).expect("mkdir victim_a1/sub");
        std::fs::write(victim_dir.join("canary.txt"), b"VICTIM_CANARY_A1_INTACT")
            .expect("write canary");
        std::fs::write(
            victim_dir.join("sub").join("member.step"),
            b"VICTIM_MEMBER_CANARY_A1",
        )
        .expect("write member canary");
        let victim_before = snapshot_dir_tree(&victim_dir);

        let dest = root.0.join("dest_a1");
        std::fs::create_dir_all(dest.join("assets")).expect("mkdir dest_a1/assets");
        let displaced = root.0.join("dest_a1_assets_moved");

        let mut swapped = false;
        let dest_clone = dest.clone();
        let victim_clone = victim_dir.clone();
        let displaced_clone = displaced.clone();
        let res = extract_hcproj_with_step_hook(
            &dest,
            &[(
                "assets/sub/member.step".to_string(),
                b"EXTRACTED_MEMBER_BYTES".to_vec(),
            )],
            |ev| {
                if ev == ExtractStepEvent::AfterPinRoot {
                    // Adversary renames `dest/assets` aside and plants symlink -> victim_dir!
                    std::fs::rename(dest_clone.join("assets"), &displaced_clone)
                        .expect("adversary rename assets");
                    symlink(&victim_clone, dest_clone.join("assets"))
                        .expect("adversary symlink assets -> victim");
                    swapped = true;
                }
            },
        );
        assert!(swapped, "AfterPinRoot hook must have executed");
        let err = res.expect_err(
            "Case (a1): openat(root_fd, \"assets\", O_DIRECTORY | O_NOFOLLOW) MUST fail closed with ELOOP",
        );
        assert!(
            format!("{err}").contains("Symlink") || format!("{err}").contains("ELOOP"),
            "expected symlink/ELOOP rejection, got: {err}"
        );
        // PROVE: ZERO modifications to <external_victim_dir> and all canary files!
        assert_eq!(
            snapshot_dir_tree(&victim_dir),
            victim_before,
            "victim_dir_a1 MUST be 100% untouched (byte-identical canaries, zero new files)"
        );
        assert_eq!(
            std::fs::read_dir(&displaced)
                .expect("read displaced")
                .count(),
            0,
            "failed openat MUST abort before writing a single byte"
        );
        assert_eq!(count_tmp_files_recursive(&dest), 0);
    }

    // --- Case (a2): Swap nested child `dest/assets/sub` -> symlink to `<external_victim_dir>`
    //     right before `BeforeEnterSubdir { relative_dir: "assets/sub" }`. ---
    {
        let victim_dir = root.0.join("victim_a2");
        std::fs::create_dir_all(&victim_dir).expect("mkdir victim_a2");
        std::fs::write(victim_dir.join("canary.txt"), b"VICTIM_CANARY_A2_INTACT")
            .expect("write canary");
        std::fs::write(victim_dir.join("member.step"), b"VICTIM_SUB_MEMBER_A2")
            .expect("write member canary");
        let victim_before = snapshot_dir_tree(&victim_dir);

        let dest = root.0.join("dest_a2");
        std::fs::create_dir_all(dest.join("assets").join("sub")).expect("mkdir dest_a2/assets/sub");
        let displaced = root.0.join("dest_a2_sub_moved");

        let mut swapped = false;
        let dest_clone = dest.clone();
        let victim_clone = victim_dir.clone();
        let displaced_clone = displaced.clone();
        let res = extract_hcproj_with_step_hook(
            &dest,
            &[(
                "assets/sub/member.step".to_string(),
                b"EXTRACTED_NESTED_BYTES".to_vec(),
            )],
            |ev| {
                if ev
                    == (ExtractStepEvent::BeforeEnterSubdir {
                        relative_dir: "assets/sub",
                    })
                {
                    std::fs::rename(dest_clone.join("assets").join("sub"), &displaced_clone)
                        .expect("adversary rename sub");
                    symlink(&victim_clone, dest_clone.join("assets").join("sub"))
                        .expect("adversary symlink sub -> victim");
                    swapped = true;
                }
            },
        );
        assert!(swapped, "BeforeEnterSubdir(\"assets/sub\") hook must fire");
        let err = res.expect_err(
            "Case (a2): openat(assets_fd, \"sub\", O_DIRECTORY | O_NOFOLLOW) MUST fail closed with ELOOP",
        );
        assert!(
            format!("{err}").contains("Symlink") || format!("{err}").contains("ELOOP"),
            "expected symlink/ELOOP rejection, got: {err}"
        );
        assert_eq!(
            snapshot_dir_tree(&victim_dir),
            victim_before,
            "victim_dir_a2 MUST remain 100% untouched"
        );
        assert_eq!(
            std::fs::read_dir(&displaced)
                .expect("read displaced")
                .count(),
            0
        );
    }

    // --- Case (a3): Full end-to-end `ProjectPackage::open_hcproj_with_step_hook` on a real
    //     Hainbuch flange `.hcproj`, swapping `dest/imports` -> symlink on `AfterPinRoot`. ---
    {
        let step_src = root.0.join("flansch_swap_a3.step");
        let _ = export_sample_step(&step_src, [22.0, 14.0, 22.0]);
        let mut part = PartDocument::sample_hainbuch_flange();
        part.push_feature(
            "FlanschImport",
            FeatureKind::ImportedStep {
                path: step_src.clone(),
            },
        );
        let archive = root.0.join("swap_a3.hcproj");
        ProjectPackage::from_part(part, None, None)
            .save_hcproj(&archive)
            .expect("save archive");

        let victim_dir = root.0.join("victim_a3");
        std::fs::create_dir_all(&victim_dir).expect("mkdir victim_a3");
        std::fs::write(
            victim_dir.join("flansch_swap_a3.step"),
            b"VICTIM_STEP_CANARY_A3",
        )
        .expect("write victim step canary");
        let victim_before = snapshot_dir_tree(&victim_dir);

        let dest = root.0.join("dest_a3");
        std::fs::create_dir_all(dest.join("imports")).expect("mkdir dest_a3/imports");
        let displaced = root.0.join("dest_a3_imports_moved");

        let mut swapped = false;
        let dest_clone = dest.clone();
        let victim_clone = victim_dir.clone();
        let displaced_clone = displaced.clone();
        let res = ProjectPackage::open_hcproj_with_step_hook(&archive, &dest, |ev| {
            if ev == ExtractStepEvent::AfterPinRoot {
                std::fs::rename(dest_clone.join("imports"), &displaced_clone)
                    .expect("adversary rename imports");
                symlink(&victim_clone, dest_clone.join("imports"))
                    .expect("adversary symlink imports -> victim");
                swapped = true;
            }
        });
        assert!(swapped);
        let err = res.expect_err("open_hcproj MUST reject mid-extract symlink at dest/imports");
        assert!(
            format!("{err}").contains("Symlink") || format!("{err}").contains("ELOOP"),
            "got: {err}"
        );
        assert_eq!(snapshot_dir_tree(&victim_dir), victim_before);
    }
}

#[cfg(unix)]
#[test]
fn adversarial_dir_swap_after_pin_subdir_and_before_rename_stays_confined_to_pinned_inode() {
    use std::os::unix::fs::symlink;

    let root = CleanupDir(fresh_lab_dir("dirfd_swap_case_b"));

    // --- Case (b1): Swap `dest/assets` -> symlink to `<external_victim_dir>` right AFTER
    //     `assets` and `assets/sub` dirfds are pinned (`AfterPinSubdir`), BEFORE temp write! ---
    // Proves: temp file creation + write + fsync execute strictly inside pinned `sub_dirfd`
    // (zero writes touch `<external_victim_dir>`), pre-commit chain verification catches `ELOOP`,
    // and `unlinkat(sub_dirfd, tmp_name, 0)` cleans up all staged temp files!
    {
        let victim_dir = root.0.join("victim_b1");
        std::fs::create_dir_all(victim_dir.join("sub")).expect("mkdir victim_b1/sub");
        std::fs::write(victim_dir.join("canary.txt"), b"VICTIM_CANARY_B1_INTACT")
            .expect("write canary");
        std::fs::write(
            victim_dir.join("sub").join("member.step"),
            b"VICTIM_SUB_MEMBER_B1",
        )
        .expect("write member canary");
        let victim_before = snapshot_dir_tree(&victim_dir);

        let dest = root.0.join("dest_b1");
        std::fs::create_dir_all(&dest).expect("mkdir dest_b1");
        let displaced = root.0.join("dest_b1_assets_displaced");

        let mut swapped = false;
        let dest_clone = dest.clone();
        let victim_clone = victim_dir.clone();
        let displaced_clone = displaced.clone();
        let res = extract_hcproj_with_step_hook(
            &dest,
            &[(
                "assets/sub/member.step".to_string(),
                b"PINNED_INODE_TEMP_WRITE_B1".to_vec(),
            )],
            |ev| {
                if ev
                    == (ExtractStepEvent::AfterPinSubdir {
                        relative_dir: "assets/sub",
                    })
                {
                    std::fs::rename(dest_clone.join("assets"), &displaced_clone)
                        .expect("adversary displace assets after pin");
                    symlink(&victim_clone, dest_clone.join("assets"))
                        .expect("adversary plant symlink assets -> victim");
                    swapped = true;
                }
            },
        );
        assert!(swapped, "AfterPinSubdir(\"assets/sub\") hook must fire");
        let err = res.expect_err(
            "Case (b1): pre-commit dirfd chain verification MUST detect mid-write directory swap",
        );
        assert!(
            format!("{err}").contains("Symlink") || format!("{err}").contains("ausgetauscht"),
            "expected swap/symlink rejection, got: {err}"
        );
        // PROVE: ZERO writes escaped into <external_victim_dir>!
        assert_eq!(
            snapshot_dir_tree(&victim_dir),
            victim_before,
            "victim_dir_b1 MUST have zero modifications and zero new files"
        );
        // PROVE: Staged temp file in displaced original inode was cleanly unlinked via `unlinkat`!
        assert_eq!(
            count_tmp_files_recursive(&displaced),
            0,
            "all staged temp files MUST be cleaned up via pinned dirfd unlinkat"
        );
        assert!(
            !displaced.join("sub").join("member.step").exists(),
            "member.step must NOT be committed when pre-commit chain verification fails"
        );
    }

    // --- Case (b2): Swap `dest/assets` -> symlink to `<external_victim_dir>` RIGHT BEFORE
    //     `renameat` executes (`BeforeCommitFile`), with two archive members! ---
    // Proves: `renameat(sub_dirfd, tmp, sub_dirfd, name)` executes while `dest/assets` is a LIVE
    // symlink pointing to `<external_victim_dir>`, stays strictly confined to the pinned inode
    // (`displaced/sub/*`), writes ZERO bytes to `<external_victim_dir>`, leaves ZERO `.tmp` files,
    // and post-commit invariant verification catches the swap and fails closed!
    {
        let victim_dir = root.0.join("victim_b2");
        std::fs::create_dir_all(victim_dir.join("sub")).expect("mkdir victim_b2/sub");
        std::fs::write(victim_dir.join("canary.txt"), b"VICTIM_CANARY_B2_INTACT")
            .expect("write canary");
        std::fs::write(
            victim_dir.join("sub").join("first.step"),
            b"VICTIM_FIRST_CANARY_B2",
        )
        .expect("write first canary");
        std::fs::write(
            victim_dir.join("sub").join("second.step"),
            b"VICTIM_SECOND_CANARY_B2",
        )
        .expect("write second canary");
        let victim_before = snapshot_dir_tree(&victim_dir);

        let dest = root.0.join("dest_b2");
        std::fs::create_dir_all(&dest).expect("mkdir dest_b2");
        let displaced = root.0.join("dest_b2_assets_displaced");

        let mut swapped = false;
        let dest_clone = dest.clone();
        let victim_clone = victim_dir.clone();
        let displaced_clone = displaced.clone();
        let res = extract_hcproj_with_step_hook(
            &dest,
            &[
                (
                    "assets/sub/first.step".to_string(),
                    b"PINNED_RENAMEAT_FIRST_B2".to_vec(),
                ),
                (
                    "assets/sub/second.step".to_string(),
                    b"PINNED_RENAMEAT_SECOND_B2".to_vec(),
                ),
            ],
            |ev| {
                if ev
                    == (ExtractStepEvent::BeforeCommitFile {
                        relative_path: "assets/sub/first.step",
                    })
                {
                    // Swap right BEFORE `renameat` executes!
                    std::fs::rename(dest_clone.join("assets"), &displaced_clone)
                        .expect("adversary displace assets before renameat");
                    symlink(&victim_clone, dest_clone.join("assets"))
                        .expect("adversary plant symlink assets -> victim");
                    swapped = true;
                }
            },
        );
        assert!(swapped, "BeforeCommitFile hook must fire");
        let err = res.expect_err(
            "Case (b2): post-commit dirfd invariant verification MUST fail closed on live swap",
        );
        assert!(
            format!("{err}").contains("Symlink") || format!("{err}").contains("ausgetauscht"),
            "expected post-commit swap/symlink rejection, got: {err}"
        );
        // PROVE: ZERO writes or renames escaped into <external_victim_dir>!
        assert_eq!(
            snapshot_dir_tree(&victim_dir),
            victim_before,
            "victim_dir_b2 MUST remain 100% byte-identical with zero new files"
        );
        // PROVE: `renameat` targeted ONLY the already-pinned inode (`displaced/sub/*`)!
        assert_eq!(
            std::fs::read(displaced.join("sub").join("first.step"))
                .expect("first.step landed in pinned inode"),
            b"PINNED_RENAMEAT_FIRST_B2"
        );
        assert_eq!(
            std::fs::read(displaced.join("sub").join("second.step"))
                .expect("second.step landed in pinned inode"),
            b"PINNED_RENAMEAT_SECOND_B2"
        );
        // PROVE: Zero orphaned `.tmp` files remain anywhere.
        assert_eq!(count_tmp_files_recursive(&displaced), 0);
        assert_eq!(count_tmp_files_recursive(&victim_dir), 0);
    }

    // --- Case (b3): End-to-end `ProjectPackage::open_hcproj_with_step_hook` swapping
    //     `dest/imports` -> `<external_victim_dir>` after pinning `imports` dirfd AND before rename! ---
    {
        let step_src = root.0.join("spannzange_b3.step");
        let _ = export_sample_step(&step_src, [26.0, 14.0, 26.0]);
        let mut part = PartDocument::sample_hainbuch_flange();
        part.push_feature(
            "SpannzangeB3",
            FeatureKind::ImportedStep {
                path: step_src.clone(),
            },
        );
        let archive = root.0.join("swap_b3.hcproj");
        ProjectPackage::from_part(part, None, None)
            .save_hcproj(&archive)
            .expect("save archive");

        for (tag, trigger_on_commit) in [("after_pin", false), ("before_rename", true)] {
            let victim_dir = root.0.join(format!("victim_b3_{tag}"));
            std::fs::create_dir_all(&victim_dir).expect("mkdir victim_b3");
            std::fs::write(
                victim_dir.join("spannzange_b3.step"),
                b"VICTIM_CANARY_B3_STEP",
            )
            .expect("write canary");
            let victim_before = snapshot_dir_tree(&victim_dir);

            let dest = root.0.join(format!("dest_b3_{tag}"));
            let displaced = root.0.join(format!("displaced_b3_{tag}"));
            let mut swapped = false;
            let dest_clone = dest.clone();
            let victim_clone = victim_dir.clone();
            let displaced_clone = displaced.clone();

            let res = ProjectPackage::open_hcproj_with_step_hook(&archive, &dest, |ev| {
                let fire = if trigger_on_commit {
                    ev == (ExtractStepEvent::BeforeCommitFile {
                        relative_path: "imports/spannzange_b3.step",
                    })
                } else {
                    ev == (ExtractStepEvent::AfterPinSubdir {
                        relative_dir: "imports",
                    })
                };
                if fire {
                    std::fs::rename(dest_clone.join("imports"), &displaced_clone)
                        .expect("displace imports");
                    symlink(&victim_clone, dest_clone.join("imports"))
                        .expect("symlink imports -> victim");
                    swapped = true;
                }
            });
            assert!(swapped, "hook must fire for {tag}");
            assert!(
                res.is_err(),
                "open_hcproj_with_step_hook must fail closed on mid-extract swap ({tag})"
            );
            assert_eq!(
                snapshot_dir_tree(&victim_dir),
                victim_before,
                "victim_dir MUST remain 100% untouched ({tag})"
            );
            assert_eq!(count_tmp_files_recursive(&displaced), 0);
        }
    }
}

#[test]
fn save_rollback_and_recovery_preserve_backup_and_exact_geometry_under_io_faults() {
    let root = CleanupDir(fresh_lab_dir("io_fault_recovery"));

    // Build a real Hainbuch_Spannflansch_DN110 + embedded STEP + DrawingDocument v1 archive.
    let step_src = root.0.join("Spannhuelse_IOFault.step");
    let (_, _) = export_sample_step(&step_src, [25.0, 18.0, 25.0]);
    let mut flange_v1 = PartDocument::sample_hainbuch_flange();
    flange_v1.push_feature(
        "Spannhuelse",
        FeatureKind::ImportedStep {
            path: step_src.clone(),
        },
    );
    let baseline_reb = flange_v1.rebuild(0.5);
    assert!(
        baseline_reb.diagnostics.is_empty(),
        "baseline diags: {:?}",
        baseline_reb.diagnostics
    );
    let expected_vol = baseline_reb.mass_props.volume_mm3;
    let drw_v1 = DrawingDocument::for_part(&flange_v1);
    let pkg_v1 = ProjectPackage::from_part(flange_v1, Some(drw_v1), None);

    let master_v1 = root.0.join("master_v1.hcproj");
    pkg_v1.save_hcproj(&master_v1).expect("save master v1");
    let v1_bytes = std::fs::read(&master_v1).expect("read master v1");
    // Delete original STEP so recovery proves embedded STEP geometry survived intact.
    std::fs::remove_file(&step_src).expect("delete source step");

    // Updated v2 package to attempt saving over v1 under injected I/O faults.
    let mut part_v2 = PartDocument::sample_hainbuch_flange();
    part_v2.name = "Hainbuch_Spannflansch_DN110_Rev2".to_string();
    let pkg_v2 = ProjectPackage::from_part(part_v2, None, None);

    let assert_recovers_exact_geometry = |dest: &Path, ext_dir: &Path, expected_source| {
        let (recovered, report) = ProjectPackage::recover_and_open_hcproj(dest, ext_dir)
            .expect("recover_and_open_hcproj must restore preserved archive");
        assert_eq!(report.source, expected_source);
        assert_eq!(recovered.project_name, "Hainbuch_Spannflansch_DN110");
        assert!(recovered.drawing.is_some());
        assert!(ext_dir
            .join("imports")
            .join("Spannhuelse_IOFault.step")
            .exists());
        let reb = recovered.part.rebuild(0.5);
        assert!(reb.diagnostics.is_empty(), "diags: {:?}", reb.diagnostics);
        assert!(
            (reb.mass_props.volume_mm3 - expected_vol).abs() < 2.0,
            "recovered volume mismatch: {} vs {}",
            reb.mass_props.volume_mm3,
            expected_vol
        );
    };

    // 1. Simulated READ I/O error while reading existing primary to stage `.bak`
    {
        let dir = root.0.join("f1_backup_read_err");
        std::fs::create_dir_all(&dir).expect("mkdir");
        let dest = dir.join("flange.hcproj");
        let bak = ProjectPackage::backup_path_for(&dest);
        std::fs::write(&dest, &v1_bytes).expect("write v1");
        std::fs::write(&bak, &v1_bytes).expect("plant preexisting bak");

        let faults = SaveIoFaultPlan {
            fail_backup_read: Some(std::io::ErrorKind::Other),
            ..Default::default()
        };
        assert!(pkg_v2.save_hcproj_with_fault_plan(&dest, &faults).is_err());
        assert_eq!(std::fs::read(&dest).expect("read dest"), v1_bytes);
        assert_eq!(
            std::fs::read(&bak).expect("preexisting bak must NOT be deleted"),
            v1_bytes
        );
        assert_recovers_exact_geometry(&dest, &dir.join("ext"), ProjectRecoverySource::Primary);
    }

    // 2. Simulated `fstat` metadata error during temp staging
    {
        let dir = root.0.join("f2_stage_fstat_err");
        std::fs::create_dir_all(&dir).expect("mkdir");
        let dest = dir.join("flange.hcproj");
        let bak = ProjectPackage::backup_path_for(&dest);
        std::fs::write(&dest, &v1_bytes).expect("write v1");
        std::fs::write(&bak, &v1_bytes).expect("plant bak");

        let faults = SaveIoFaultPlan {
            fail_stage_fstat: Some(std::io::ErrorKind::Other),
            ..Default::default()
        };
        assert!(pkg_v2.save_hcproj_with_fault_plan(&dest, &faults).is_err());
        assert_eq!(std::fs::read(&dest).expect("read dest"), v1_bytes);
        assert_eq!(std::fs::read(&bak).expect("bak preserved"), v1_bytes);
        assert_recovers_exact_geometry(&dest, &dir.join("ext"), ProjectRecoverySource::Primary);
    }

    // 3. Simulated file `fsync` error during temp staging
    {
        let dir = root.0.join("f3_stage_fsync_err");
        std::fs::create_dir_all(&dir).expect("mkdir");
        let dest = dir.join("flange.hcproj");
        let bak = ProjectPackage::backup_path_for(&dest);
        std::fs::write(&dest, &v1_bytes).expect("write v1");
        std::fs::write(&bak, &v1_bytes).expect("plant bak");

        let faults = SaveIoFaultPlan {
            fail_stage_fsync: Some(std::io::ErrorKind::Other),
            ..Default::default()
        };
        assert!(pkg_v2.save_hcproj_with_fault_plan(&dest, &faults).is_err());
        assert_eq!(std::fs::read(&dest).expect("read dest"), v1_bytes);
        assert_eq!(std::fs::read(&bak).expect("bak preserved"), v1_bytes);
        assert_recovers_exact_geometry(&dest, &dir.join("ext"), ProjectRecoverySource::Primary);
    }

    // 4. Simulated parent directory `fsync` error AFTER rename -> durability uncertain -> `.bak`
    //    MUST NEVER BE DELETED! Simulate power-loss truncation of primary and prove exact recovery.
    {
        let dir = root.0.join("f4_dir_fsync_err");
        std::fs::create_dir_all(&dir).expect("mkdir");
        let dest = dir.join("flange.hcproj");
        let bak = ProjectPackage::backup_path_for(&dest);
        std::fs::write(&dest, &v1_bytes).expect("write v1");

        let faults = SaveIoFaultPlan {
            fail_dir_fsync: Some(std::io::ErrorKind::Other),
            ..Default::default()
        };
        let err = pkg_v2
            .save_hcproj_with_fault_plan(&dest, &faults)
            .expect_err("dir fsync failure must return Err and preserve .bak");
        assert!(
            format!("{err}").contains(&bak.display().to_string()),
            "error must name preserved .bak path, got: {err}"
        );
        assert_eq!(
            std::fs::read(&bak).expect(".bak MUST be preserved on dir fsync error"),
            v1_bytes
        );

        // Simulate power-loss truncated primary -> recover_and_open_hcproj restores exact v1!
        std::fs::write(&dest, &v1_bytes[..32]).expect("simulate power-loss truncation");
        assert_recovers_exact_geometry(
            &dest,
            &dir.join("ext_rec"),
            ProjectRecoverySource::RestoredFromBackup,
        );
        assert_eq!(std::fs::read(&dest).expect("restored primary"), v1_bytes);
    }

    // 5. Simulated `stat`/`fstatat` metadata probe error on Unix rename failure -> `.bak` NEVER deleted!
    {
        let dir = root.0.join("f5_unix_stat_probe_err");
        std::fs::create_dir_all(&dir).expect("mkdir");
        let dest = dir.join("flange.hcproj");
        let bak = ProjectPackage::backup_path_for(&dest);
        std::fs::write(&dest, &v1_bytes).expect("write v1");

        let faults = SaveIoFaultPlan {
            rename_failures: vec![Some(std::io::ErrorKind::PermissionDenied)],
            stat_probe_failures: vec![Some(std::io::ErrorKind::Other)],
            ..Default::default()
        };
        let err = pkg_v2
            .save_hcproj_with_fault_plan(&dest, &faults)
            .expect_err("uncertain stat probe must preserve .bak");
        assert!(format!("{err}").contains(&bak.display().to_string()));
        assert_eq!(
            std::fs::read(&bak).expect(".bak MUST survive uncertain stat/fstatat error"),
            v1_bytes
        );

        std::fs::remove_file(&dest).expect("simulate lost primary");
        assert_recovers_exact_geometry(
            &dest,
            &dir.join("ext_rec"),
            ProjectRecoverySource::RestoredFromBackup,
        );
    }

    // 6. Simulated Windows delete-before-rename + 2nd rename failure + rollback rename failure
    //    (deterministic FileReplaceOps simulation on macOS/Linux; native Windows awaits CI).
    {
        let dir = root.0.join("f6_sim_win_rollback_fail");
        std::fs::create_dir_all(&dir).expect("mkdir");
        let dest = dir.join("flange.hcproj");
        let bak = ProjectPackage::backup_path_for(&dest);
        std::fs::write(&dest, &v1_bytes).expect("write v1");

        let faults = SaveIoFaultPlan {
            simulate_windows_delete_before_rename: true,
            rename_failures: vec![
                Some(std::io::ErrorKind::AlreadyExists),
                Some(std::io::ErrorKind::PermissionDenied),
                Some(std::io::ErrorKind::PermissionDenied),
            ],
            ..Default::default()
        };
        let err = pkg_v2
            .save_hcproj_with_fault_plan(&dest, &faults)
            .expect_err("failed rollback must preserve .bak");
        assert!(format!("{err}").contains(&bak.display().to_string()));
        assert!(!dest.exists(), "primary was deleted before 2nd rename");
        assert_eq!(
            std::fs::read(&bak).expect(".bak MUST survive rollback rename failure"),
            v1_bytes
        );

        assert_recovers_exact_geometry(
            &dest,
            &dir.join("ext_rec"),
            ProjectRecoverySource::RestoredFromBackup,
        );
        assert_eq!(std::fs::read(&dest).expect("restored primary"), v1_bytes);
    }

    // 7. Real Unix read permission I/O error (`chmod 0o000`) during `recover_and_open_hcproj`
    //    must fail closed WITHOUT deleting `.bak`, allowing clean subsequent recovery.
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        let dir = root.0.join("f7_real_read_io_err");
        std::fs::create_dir_all(&dir).expect("mkdir");
        let dest = dir.join("flange.hcproj");
        let bak = ProjectPackage::backup_path_for(&dest);
        std::fs::write(&dest, &v1_bytes).expect("write v1");
        std::fs::write(&bak, &v1_bytes).expect("plant bak");

        std::fs::set_permissions(&dest, std::fs::Permissions::from_mode(0o000)).expect("chmod 000");
        // Verify non-root enforces EACCES before asserting EACCES behavior.
        let read_blocked = std::fs::File::open(&dest).is_err();
        if read_blocked {
            let ext_fail = dir.join("ext_fail");
            assert!(
                ProjectPackage::recover_and_open_hcproj(&dest, &ext_fail).is_err(),
                "unreadable primary must fail closed rather than deleting .bak"
            );
            assert_dir_untouched(&ext_fail, false);
            assert_eq!(
                std::fs::read(&bak).expect(".bak MUST remain untouched after read I/O error"),
                v1_bytes
            );
        }
        std::fs::set_permissions(&dest, std::fs::Permissions::from_mode(0o600))
            .expect("restore perms");
        std::fs::remove_file(&dest).expect("remove primary for backup recovery");
        assert_recovers_exact_geometry(
            &dest,
            &dir.join("ext_rec"),
            ProjectRecoverySource::RestoredFromBackup,
        );
    }
}

#[test]
fn unicode_nfc_nfd_international_roundtrip_collision_rejection_and_fail_closed_boundary() {
    let root = CleanupDir(fresh_lab_dir("unicode_compat_full"));
    let step_src = root.0.join("geometry_source.step");
    let (step_bytes, expected_step_vol) = export_sample_step(&step_src, [30.0, 20.0, 15.0]);

    // 1. Full NFC AND NFD round-trip with real STEP geometry rebuild across ALL allowed script
    //    families inside the UCD-16-verified 34,157-scalar archive domain.
    let roundtrip_cases: &[(&str, &str)] = &[
        (
            "latin_german_nfc",
            "imports/Spannh\u{00FC}lse_Ma\u{00DF}.step",
        ),
        ("latin_german_nfd", "imports/Spannhu\u{0308}lse_Mass.step"),
        (
            "latin_french_nfc",
            "imports/Pi\u{00E8}ce_\u{00E9}talon.step",
        ),
        (
            "latin_french_nfd",
            "imports/Pie\u{0300}ce_e\u{0301}talon.step",
        ),
        (
            "greek_nfc",
            "imports/\u{03A6}\u{03BB}\u{03AC}\u{03BD}\u{03C4}\u{03B6}\u{03B1}.step",
        ),
        (
            "greek_nfd",
            "imports/\u{03A6}\u{03BB}\u{03B1}\u{0301}\u{03BD}\u{03C4}\u{03B6}\u{03B1}.step",
        ),
        (
            "cyrillic_nfc",
            "imports/\u{0412}\u{0442}\u{0443}\u{043B}\u{043A}\u{0430}_\u{0451}.step",
        ),
        (
            "cyrillic_nfd",
            "imports/\u{0412}\u{0442}\u{0443}\u{043B}\u{043A}\u{0430}_\u{0435}\u{0308}.step",
        ),
        ("cjk_unified", "imports/\u{5939}\u{5177}_65.step"),
        ("hangul_nfc", "imports/\u{CC99}_\u{AC00}\u{ACF5}.step"),
        (
            "hangul_nfd",
            "imports/\u{CC99}_\u{1100}\u{1161}\u{ACF5}.step",
        ),
    ];

    for (label, import_entry) in roundtrip_cases {
        let mut part = PartDocument::empty(format!("UniPart_{label}"));
        part.push_feature(
            "UnicodeStep",
            FeatureKind::ImportedStep {
                path: PathBuf::from(import_entry),
            },
        );
        let part_bytes = serde_json::to_vec_pretty(&part).expect("serialize part");
        let zip = build_manifest_zip(
            &format!("parts/UniPart_{label}.hcad"),
            part_bytes,
            PROJECT_PACKAGE_VERSION,
            vec![CustomZipEntry::deflate(*import_entry, step_bytes.clone())],
            vec![],
            None,
            None,
            None,
        );
        let archive = root.0.join(format!("rt_{label}.hcproj"));
        std::fs::write(&archive, &zip).expect("write archive");
        let ext = root.0.join(format!("ext_rt_{label}"));
        let loaded = ProjectPackage::open_hcproj(&archive, &ext)
            .unwrap_or_else(|e| panic!("round-trip '{label}' ({import_entry}) failed: {e}"));
        let out = loaded.part.rebuild(0.3);
        assert!(
            out.diagnostics.is_empty(),
            "round-trip '{label}' diagnostics: {:?}",
            out.diagnostics
        );
        assert!(
            (out.mass_props.volume_mm3 - expected_step_vol).abs() < 1.0,
            "round-trip '{label}' volume mismatch: {} vs {expected_step_vol}",
            out.mass_props.volume_mm3
        );
    }

    // 2. Paired NFC vs NFD collision rejection across every allowed script family.
    let part_empty = serde_json::to_vec_pretty(&PartDocument::empty("ColPart")).expect("json");
    let collision_pairs: &[(&str, &str, &str)] = &[
        (
            "german_nfc_nfd",
            "imports/Spannh\u{00FC}lse.step",
            "imports/Spannhu\u{0308}lse.step",
        ),
        (
            "french_nfc_nfd",
            "imports/Pi\u{00E8}ce.step",
            "imports/Pie\u{0300}ce.step",
        ),
        (
            "greek_nfc_nfd",
            "imports/\u{03A6}\u{03BB}\u{03AC}\u{03BD}\u{03C4}\u{03B6}\u{03B1}.step",
            "imports/\u{03A6}\u{03BB}\u{03B1}\u{0301}\u{03BD}\u{03C4}\u{03B6}\u{03B1}.step",
        ),
        (
            "cyrillic_nfc_nfd",
            "imports/\u{0412}\u{0442}\u{0443}\u{043B}\u{043A}\u{0430}_\u{0451}.step",
            "imports/\u{0412}\u{0442}\u{0443}\u{043B}\u{043A}\u{0430}_\u{0435}\u{0308}.step",
        ),
        (
            "hangul_nfc_nfd",
            "imports/\u{CC99}_\u{AC00}\u{ACF5}.step",
            "imports/\u{CC99}_\u{1100}\u{1161}\u{ACF5}.step",
        ),
        (
            "kana_nfc_nfd",
            "imports/\u{30AF}\u{30E9}\u{30F3}\u{30D7}_\u{30AC}.step",
            "imports/\u{30AF}\u{30E9}\u{30F3}\u{30D7}_\u{30AB}\u{3099}.step",
        ),
    ];
    for (label, nfc, nfd) in collision_pairs {
        let zip = build_manifest_zip(
            "parts/ColPart.hcad",
            part_empty.clone(),
            PROJECT_PACKAGE_VERSION,
            vec![
                CustomZipEntry::store(*nfc, b"NFC".to_vec()),
                CustomZipEntry::store(*nfd, b"NFD".to_vec()),
            ],
            vec![],
            None,
            None,
            None,
        );
        let archive = root.0.join(format!("col_{label}.hcproj"));
        std::fs::write(&archive, &zip).expect("write collision archive");
        let ext = root.0.join(format!("ext_col_{label}"));
        assert!(
            ProjectPackage::open_hcproj(&archive, &ext).is_err(),
            "must reject NFC/NFD collision for '{label}' ({nfc} vs {nfd})"
        );
        assert_dir_untouched(&ext, false);
    }

    // 3. Conservative fail-closed boundary: Unicode blocks outside the UCD-16-verified 34,157-scalar
    //    domain (polytonic Greek Extended, Hebrew, Arabic, Devanagari, Tibetan, CJK Compatibility
    //    Ideographs, rare combining blocks, and NFKD presentation forms) are explicitly NOT promised
    //    and MUST fail closed before touching `extract_dir`.
    let conservative_rejected: &[(&str, &str)] = &[
        ("polytonic_greek", "imports/\u{1F00}lpha.step"),
        ("hebrew", "imports/\u{05D0}\u{05B0}.step"),
        ("arabic", "imports/\u{0627}\u{0653}.step"),
        ("devanagari", "imports/\u{0915}\u{093C}.step"),
        ("tibetan", "imports/\u{0F40}.step"),
        ("cjk_compat", "imports/\u{F900}.step"),
        ("combining_ext", "imports/p\u{1AB0}.step"),
        ("fullwidth_nfkd", "imports/\u{FF21}.step"),
    ];
    for (label, entry) in conservative_rejected {
        let zip = build_manifest_zip(
            "parts/ColPart.hcad",
            part_empty.clone(),
            PROJECT_PACKAGE_VERSION,
            vec![CustomZipEntry::store(*entry, b"OUT_OF_DOMAIN".to_vec())],
            vec![],
            None,
            None,
            None,
        );
        let archive = root.0.join(format!("ood_{label}.hcproj"));
        std::fs::write(&archive, &zip).expect("write out-of-domain archive");
        let ext = root.0.join(format!("ext_ood_{label}"));
        assert!(
            ProjectPackage::open_hcproj(&archive, &ext).is_err(),
            "conservative boundary MUST reject unhandled Unicode block '{label}' ({entry})"
        );
        assert_dir_untouched(&ext, false);
    }
}
