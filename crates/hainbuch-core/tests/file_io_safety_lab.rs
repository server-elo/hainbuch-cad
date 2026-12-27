//! Cycle 13 Priority 2 — Durable Atomic File I/O & Bounded Load Safety Lab for `.hcad`, `.hcasm`,
//! and unified `project.rs` primitives.
//!
//! Verifies:
//! 1. Pre-planted predictable `.tmp` file/symlink collisions and write errors never corrupt an
//!    existing valid `.hcad` or `.hcasm` file and leave zero stray `.tmp` files.
//! 2. Unix symlinks on save/load (target, parent dir, symlink-before-`..`) are rejected fail-closed
//!    without modifying symlink targets.
//! 3. Unix FIFOs (`mkfifo`) on load and save fail closed immediately without blocking/hanging.
//! 4. Directory targets and oversized files (both custom cap and sparse `> 128 MiB` files) fail
//!    closed without unbounded allocation / OOM.
//! 5. Concurrent parallel saves from multiple threads to the exact same `.hcad` / `.hcasm` path
//!    never corrupt disk state, never collide on temp names, and leave zero stray `.tmp`/`.bak`.
//! 6. Deterministic `SaveIoFaultPlan` fault injection (stage fsync/fstat, backup read, rename,
//!    dir fsync, and simulated Windows delete-before-rename + double-rename rollback — explicitly
//!    labeled as simulated on macOS/Linux) always preserves either the byte-identical primary or
//!    an explicit verified `.bak` recovery file.
//! 7. Direct v2 0-ULP `f32`/`f64` round-trip (`7.038531e-26_f32`), strict RFC 8259 duplicate-key
//!    rejection, schema version checks, and finite-float validation (incl. `3.5e38` `f32` overflow).

use hainbuch_core::assembly::{AssemblyConfiguration, AssemblyDocument};
use hainbuch_core::project::{
    backup_path_for_file, cleanup_stale_sibling_temps, inspect_preserved_backup_file,
    read_regular_file_bounded_checked, read_regular_text_bounded, save_file_atomic_durable,
    ProjectPackage, SaveIoFaultPlan, MAX_DOCUMENT_JSON_BYTES,
};
use hainbuch_core::{
    BasePlane, CoreError, FeatureKind, GlobalParameter, PartDocument, PlaneRef, SavedCameraView,
    CURRENT_SCHEMA_VERSION,
};
use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};

static LAB_SEQ: AtomicU64 = AtomicU64::new(0);

fn fresh_lab_dir(tag: &str) -> PathBuf {
    let n = LAB_SEQ.fetch_add(1, Ordering::Relaxed);
    let dir = std::env::temp_dir().join(format!(
        "hainbuch_file_io_safety_lab_{tag}_{}_{}",
        std::process::id(),
        n
    ));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).expect("create isolated lab dir");
    dir
}

struct CleanupDir(PathBuf);

impl Drop for CleanupDir {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

fn count_files_ending_with(dir: &Path, suffix: &str) -> usize {
    std::fs::read_dir(dir)
        .expect("read dir")
        .filter_map(|e| e.ok())
        .filter(|e| e.file_name().to_string_lossy().ends_with(suffix))
        .count()
}

fn sample_part_with_view(tag: &str, depth_mm: f64, yaw_f32: f32) -> PartDocument {
    let mut doc = PartDocument::sample_hainbuch_flange();
    doc.name = format!("Hainbuch_Flansch_{tag}");
    doc.set_parameter("Flansch_H", format!("{depth_mm}"), "mm", "Testtiefe");
    doc.saved_views.push(SavedCameraView {
        name: format!("View_{tag}"),
        target: [1.25_f32, -2.5_f32, yaw_f32],
        yaw: yaw_f32,
        pitch: 0.35_f32,
        distance: 180.0_f32,
        orthographic: false,
    });
    doc
}

fn sample_assembly_with_color(tag: &str, x_offset: f64, color_r: f32) -> AssemblyDocument {
    let mut asm = AssemblyDocument::empty(format!("Hainbuch_Baugruppe_{tag}"));
    let part = PartDocument::empty(format!("Komponente_{tag}"));
    asm.add_part_component(
        format!("Flansch_{tag}"),
        format!("HB-{tag}"),
        part,
        [x_offset, 0.0, 0.0],
        [0.0, 0.0, 0.0],
        true,
        [color_r, 0.5_f32, 0.25_f32],
    );
    asm
}

/// Reproduces the two concrete baseline vulnerabilities fixed in Cycle 13 Priority 2:
/// 1. Baseline `serde_json::Value` intermediary double-rounds `f32` (`7.038531e-26_f32`:
///    `0x15ae43fd` -> `0x15ae43fe`), whereas direct v2 `PartDocument::from_json_str`,
///    `AssemblyDocument::from_json_str`, and `.hcproj` preserve exact 0-ULP `f32` bits.
/// 2. Baseline predictable `.{stem}.{pid}.{seq}.tmp` written via `std::fs::write` followed
///    pre-planted temp symlinks, whereas unified `save_file_atomic_durable` uses `O_CREAT |
///    O_EXCL | O_NOFOLLOW` with SplitMix64 nonces and leaves pre-planted temp files/symlinks
///    and their targets 100% untouched.
#[test]
fn baseline_predictable_tmp_collision_and_value_f32_drift_hardening() {
    let root = CleanupDir(fresh_lab_dir("baseline_hardening"));

    // 1. Concrete f32 double-rounding witness: 7.038531e-26_f32
    let witness_f32: f32 = "7.038531e-26".parse().expect("parse f32 witness");
    assert_eq!(witness_f32.to_bits(), 0x15ae_43fd);

    // Prove the baseline `serde_json::Value` route double-rounds this exact f32 by 1 ULP!
    let as_val: serde_json::Value =
        serde_json::from_str(&serde_json::to_string(&witness_f32).expect("ser f32"))
            .expect("parse via Value");
    let via_value_f32: f32 = serde_json::from_value(as_val).expect("f32 from Value");
    assert_eq!(
        via_value_f32.to_bits(),
        0x15ae_43fe,
        "baseline serde_json::Value intermediary double-rounds 7.038531e-26 by +1 ULP"
    );
    assert_ne!(via_value_f32.to_bits(), witness_f32.to_bits());

    // Now verify our hardened direct v2 .hcad, .hcasm, and .hcproj round-trips preserve 0 ULP!
    let part = sample_part_with_view("ZeroUlp", 18.0, witness_f32);
    let hcad_path = root.0.join("zero_ulp.hcad");
    part.save_to_file(&hcad_path).expect("save .hcad");
    let reloaded_part = PartDocument::load_from_file(&hcad_path).expect("load .hcad");
    assert_eq!(
        reloaded_part.saved_views[0].yaw.to_bits(),
        witness_f32.to_bits(),
        "direct v2 PartDocument::from_json_str must preserve exact 0-ULP f32 bits"
    );
    assert_eq!(
        reloaded_part.saved_views[0].target[2].to_bits(),
        witness_f32.to_bits()
    );

    let asm = sample_assembly_with_color("ZeroUlpAsm", 12.5, witness_f32);
    let hcasm_path = root.0.join("zero_ulp.hcasm");
    asm.save_to_file(&hcasm_path).expect("save .hcasm");
    let reloaded_asm = AssemblyDocument::load_from_file(&hcasm_path).expect("load .hcasm");
    assert_eq!(
        reloaded_asm.components[0].color[0].to_bits(),
        witness_f32.to_bits(),
        "AssemblyDocument::from_json_str must preserve exact 0-ULP f32 bits"
    );

    let hcproj_path = root.0.join("zero_ulp.hcproj");
    ProjectPackage::from_part(part.clone(), None, Some(asm.clone()))
        .save_hcproj(&hcproj_path)
        .expect("save .hcproj");
    let opened_proj =
        ProjectPackage::open_hcproj(&hcproj_path, &root.0.join("ext_ulp")).expect("open .hcproj");
    assert_eq!(
        opened_proj.part.saved_views[0].yaw.to_bits(),
        witness_f32.to_bits(),
        ".hcproj open must preserve exact 0-ULP f32 bits in part.hcad"
    );
    assert_eq!(
        opened_proj
            .assembly
            .as_ref()
            .expect("assembly present")
            .components[0]
            .color[0]
            .to_bits(),
        witness_f32.to_bits(),
        ".hcproj open must preserve exact 0-ULP f32 bits in assembly.hcasm"
    );

    // 2. Plant colliding predictable `.{stem}.{pid}.{0..16}.tmp` files (and symlinks on Unix)
    //    before saving `.hcad` and `.hcasm` over existing valid files.
    let pid = std::process::id();
    let victim = root.0.join("external_victim.txt");
    std::fs::write(&victim, b"EXTERNAL_VICTIM_SENTINEL").expect("write victim");

    let planted_dir = root.0.join("planted_tmp_case");
    std::fs::create_dir_all(&planted_dir).expect("mkdir planted");
    let target_hcad = planted_dir.join("flange.hcad");
    let target_hcasm = planted_dir.join("chuck.hcasm");
    part.save_to_file(&target_hcad).expect("seed hcad");
    asm.save_to_file(&target_hcasm).expect("seed hcasm");

    for seq in 0..8u64 {
        let regular_trap = planted_dir.join(format!(".flange.hcad.{pid}.{seq}.tmp"));
        std::fs::write(&regular_trap, b"PREEXISTING_REGULAR_TMP").expect("plant regular trap");
        let asm_trap = planted_dir.join(format!(".chuck.hcasm.{pid}.{seq}.tmp"));
        #[cfg(unix)]
        {
            std::os::unix::fs::symlink(&victim, &asm_trap).expect("plant symlink trap");
        }
        #[cfg(not(unix))]
        {
            std::fs::write(&asm_trap, b"PREEXISTING_ASM_TMP").expect("plant asm trap");
        }
    }

    let updated_part = sample_part_with_view("Updated", 22.0, 0.5_f32);
    let updated_asm = sample_assembly_with_color("UpdatedAsm", 44.0, 0.8_f32);
    updated_part
        .save_to_file(&target_hcad)
        .expect("save hcad despite colliding predictable tmp files");
    updated_asm
        .save_to_file(&target_hcasm)
        .expect("save hcasm despite colliding predictable tmp symlinks");

    assert_eq!(
        std::fs::read(&victim).expect("read victim"),
        b"EXTERNAL_VICTIM_SENTINEL",
        "pre-planted symlink temp trap MUST NEVER be followed or overwritten"
    );
    assert_eq!(
        PartDocument::load_from_file(&target_hcad)
            .expect("reload updated hcad")
            .name,
        "Hainbuch_Flansch_Updated"
    );
    assert_eq!(
        AssemblyDocument::load_from_file(&target_hcasm)
            .expect("reload updated hcasm")
            .name,
        "Hainbuch_Baugruppe_UpdatedAsm"
    );

    // Cleanup helper removes regular `.tmp` orphans while never deleting/following symlinks!
    let cleaned_hcad = cleanup_stale_sibling_temps(&target_hcad);
    assert_eq!(cleaned_hcad.len(), 8);
    assert_eq!(count_files_ending_with(&planted_dir, ".flange.hcad"), 0);
    #[cfg(unix)]
    {
        let cleaned_asm = cleanup_stale_sibling_temps(&target_hcasm);
        assert!(
            cleaned_asm.is_empty(),
            "cleanup_stale_sibling_temps must never unlink planted .tmp symlinks"
        );
        assert_eq!(
            std::fs::read(&victim).expect("victim intact after cleanup"),
            b"EXTERNAL_VICTIM_SENTINEL"
        );
    }
}

#[cfg(unix)]
#[test]
fn rejects_unix_symlinks_on_save_and_load_for_hcad_and_hcasm() {
    use std::os::unix::fs::symlink;

    let root = CleanupDir(fresh_lab_dir("unix_symlinks"));
    let victim_dir = root.0.join("victim");
    std::fs::create_dir_all(&victim_dir).expect("mkdir victim");

    let valid_hcad = victim_dir.join("real.hcad");
    let valid_hcasm = victim_dir.join("real.hcasm");
    let part = sample_part_with_view("SymlinkBase", 18.0, 0.25_f32);
    let asm = sample_assembly_with_color("SymlinkAsm", 5.0, 0.7_f32);
    part.save_to_file(&valid_hcad).expect("seed valid hcad");
    asm.save_to_file(&valid_hcasm).expect("seed valid hcasm");
    let hcad_sentinel = std::fs::read(&valid_hcad).expect("read sentinel hcad");
    let hcasm_sentinel = std::fs::read(&valid_hcasm).expect("read sentinel hcasm");

    let work = root.0.join("work");
    std::fs::create_dir_all(&work).expect("mkdir work");

    // 1. Target symlink on save & load (.hcad)
    let link_hcad = work.join("link.hcad");
    symlink(&valid_hcad, &link_hcad).expect("symlink hcad");
    let other_part = sample_part_with_view("Overwriter", 30.0, 0.9_f32);
    let save_err = other_part
        .save_to_file(&link_hcad)
        .expect_err("save_to_file(.hcad) MUST reject symlink target fail-closed");
    assert!(
        format!("{save_err}").contains("Symlink"),
        "expected symlink error, got: {save_err}"
    );
    assert_eq!(
        std::fs::read(&valid_hcad).expect("victim hcad untouched"),
        hcad_sentinel,
        "target behind symlink MUST remain 100% untouched on rejected .hcad save"
    );
    assert_eq!(count_files_ending_with(&work, ".tmp"), 0);

    let load_err = PartDocument::load_from_file(&link_hcad)
        .expect_err("load_from_file(.hcad) MUST reject symlink");
    assert!(format!("{load_err}").contains("Symlink"), "got: {load_err}");
    let load_ev_err = PartDocument::load_from_file_with_evidence(&link_hcad)
        .expect_err("load_from_file_with_evidence(.hcad) MUST reject symlink");
    assert!(
        format!("{load_ev_err}").contains("Symlink"),
        "got: {load_ev_err}"
    );

    // 2. Target symlink on save & load (.hcasm)
    let link_hcasm = work.join("link.hcasm");
    symlink(&valid_hcasm, &link_hcasm).expect("symlink hcasm");
    let other_asm = sample_assembly_with_color("OverwriterAsm", 99.0, 0.1_f32);
    let asm_save_err = other_asm
        .save_to_file(&link_hcasm)
        .expect_err("save_to_file(.hcasm) MUST reject symlink target fail-closed");
    assert!(
        format!("{asm_save_err}").contains("Symlink"),
        "got: {asm_save_err}"
    );
    assert_eq!(
        std::fs::read(&valid_hcasm).expect("victim hcasm untouched"),
        hcasm_sentinel,
        "target behind symlink MUST remain 100% untouched on rejected .hcasm save"
    );
    assert_eq!(count_files_ending_with(&work, ".tmp"), 0);

    let asm_load_err = AssemblyDocument::load_from_file(&link_hcasm)
        .expect_err("load_from_file(.hcasm) MUST reject symlink");
    assert!(
        format!("{asm_load_err}").contains("Symlink"),
        "got: {asm_load_err}"
    );

    // 3. Symlink parent directory rejected on save & load (O_NOFOLLOW ELOOP)
    let link_dir = work.join("linked_parent");
    symlink(&victim_dir, &link_dir).expect("symlink parent dir");
    assert!(
        other_part
            .save_to_file(&link_dir.join("escape.hcad"))
            .is_err(),
        "save through symlinked parent directory MUST fail closed"
    );
    assert!(
        !victim_dir.join("escape.hcad").exists(),
        "zero bytes may escape through symlinked parent dir"
    );
    assert!(
        PartDocument::load_from_file(&link_dir.join("real.hcad")).is_err(),
        "load through symlinked parent directory MUST fail closed"
    );
    assert!(
        AssemblyDocument::load_from_file(&link_dir.join("real.hcasm")).is_err(),
        "assembly load through symlinked parent directory MUST fail closed"
    );

    // 4. Symlink-before-`..` MUST still fail closed with ELOOP, while real-dir-`..` works cleanly!
    let real_sub = victim_dir.join("real_sub");
    std::fs::create_dir_all(&real_sub).expect("mkdir real_sub");
    let via_real_dotdot = real_sub.join("..").join("real.hcad");
    let loaded_dotdot = PartDocument::load_from_file(&via_real_dotdot)
        .expect("real non-symlink dir + '..' traversal must work cleanly");
    assert_eq!(loaded_dotdot.name, part.name);

    let via_symlink_dotdot = link_dir.join("..").join("work");
    assert!(
        PartDocument::load_from_file(&via_symlink_dotdot.join("real.hcad")).is_err(),
        "symlink/../path MUST fail closed with ELOOP before stepping '..'"
    );
}

#[cfg(unix)]
#[test]
fn rejects_unix_fifo_on_load_and_save_without_blocking() {
    use std::process::Command;
    use std::sync::mpsc;
    use std::time::Duration;

    let root = CleanupDir(fresh_lab_dir("unix_fifo"));
    let fifo_hcad = root.0.join("pipe_trap.hcad");
    let fifo_hcasm = root.0.join("pipe_trap.hcasm");

    for fifo in [&fifo_hcad, &fifo_hcasm] {
        let st = Command::new("mkfifo")
            .arg(fifo)
            .status()
            .expect("invoke mkfifo");
        assert!(st.success(), "mkfifo failed for {}", fifo.display());
    }

    let run_bounded =
        |fifo: PathBuf,
         label: &'static str,
         op: Box<dyn FnOnce(PathBuf) -> Result<(), CoreError> + Send>| {
            let fifo_unblock = fifo.clone();
            let (tx, rx) = mpsc::channel();
            let handle = std::thread::spawn(move || {
                let res = op(fifo);
                let _ = tx.send(res);
            });
            match rx.recv_timeout(Duration::from_secs(2)) {
                Ok(res) => {
                    let _ = handle.join();
                    let err = res.expect_err(&format!("{label} MUST reject Unix FIFO fail-closed"));
                    assert!(
                        format!("{err}").contains("regulaere Datei"),
                        "{label}: expected non-regular file rejection, got: {err}"
                    );
                }
                Err(_) => {
                    let _ = std::fs::OpenOptions::new().write(true).open(&fifo_unblock);
                    let _ = handle.join();
                    panic!(
                        "{label} hung/blocked on Unix FIFO instead of failing closed immediately!"
                    );
                }
            }
        };

    run_bounded(
        fifo_hcad.clone(),
        "PartDocument::load_from_file(FIFO)",
        Box::new(|p| PartDocument::load_from_file(&p).map(|_| ())),
    );
    run_bounded(
        fifo_hcad.clone(),
        "PartDocument::load_from_file_with_evidence(FIFO)",
        Box::new(|p| PartDocument::load_from_file_with_evidence(&p).map(|_| ())),
    );
    run_bounded(
        fifo_hcasm.clone(),
        "AssemblyDocument::load_from_file(FIFO)",
        Box::new(|p| AssemblyDocument::load_from_file(&p).map(|_| ())),
    );
    run_bounded(
        fifo_hcad.clone(),
        "PartDocument::save_to_file(FIFO)",
        Box::new(|p| PartDocument::empty("FifoSave").save_to_file(&p)),
    );
    run_bounded(
        fifo_hcasm.clone(),
        "AssemblyDocument::save_to_file(FIFO)",
        Box::new(|p| AssemblyDocument::empty("FifoAsmSave").save_to_file(&p)),
    );
}

#[test]
fn rejects_directory_target_oversized_files_and_invalid_utf8_without_oom() {
    let root = CleanupDir(fresh_lab_dir("dir_and_oversize"));

    // 1. Directory target on save and load
    let dir_target = root.0.join("directory_as_file.hcad");
    std::fs::create_dir_all(&dir_target).expect("mkdir target dir");
    let part = PartDocument::empty("DirTest");
    let asm = AssemblyDocument::empty("DirAsmTest");

    assert!(
        part.save_to_file(&dir_target).is_err(),
        "save_to_file(.hcad) MUST reject directory target"
    );
    assert!(
        asm.save_to_file(&dir_target).is_err(),
        "save_to_file(.hcasm) MUST reject directory target"
    );
    assert!(
        PartDocument::load_from_file(&dir_target).is_err(),
        "load_from_file(.hcad) MUST reject directory"
    );
    assert!(
        AssemblyDocument::load_from_file(&dir_target).is_err(),
        "load_from_file(.hcasm) MUST reject directory"
    );
    assert_eq!(count_files_ending_with(&root.0, ".tmp"), 0);
    assert!(dir_target.is_dir());

    // 2. Custom size cap rejection (4096 bytes)
    let small_over = root.0.join("custom_cap.hcad");
    std::fs::write(&small_over, vec![b' '; 4097]).expect("write 4097 bytes");
    let cap_err = read_regular_file_bounded_checked(&small_over, 4096, ".hcad Test")
        .expect_err("must reject file > custom max_bytes");
    assert!(
        format!("{cap_err}").contains("Dateigroesse"),
        "got: {cap_err}"
    );
    let txt_cap_err = read_regular_text_bounded(&small_over, 4096, ".hcad Test")
        .expect_err("read_regular_text_bounded must reject file > custom max_bytes");
    assert!(
        format!("{txt_cap_err}").contains("Dateigroesse"),
        "got: {txt_cap_err}"
    );

    // 3. Sparse oversized file (> MAX_DOCUMENT_JSON_BYTES = 128 MiB) rejected BEFORE allocation!
    let sparse_huge = root.0.join("sparse_128mib_plus_1.hcad");
    {
        let f = std::fs::File::create(&sparse_huge).expect("create sparse file");
        f.set_len((MAX_DOCUMENT_JSON_BYTES as u64) + 1)
            .expect("set sparse len");
    }
    let part_huge_err = PartDocument::load_from_file(&sparse_huge)
        .expect_err("PartDocument::load_from_file must reject > 128 MiB file immediately");
    assert!(
        format!("{part_huge_err}").contains("Dateigroesse"),
        "got: {part_huge_err}"
    );
    let part_ev_huge_err = PartDocument::load_from_file_with_evidence(&sparse_huge)
        .expect_err("load_from_file_with_evidence must reject > 128 MiB file immediately");
    assert!(
        format!("{part_ev_huge_err}").contains("Dateigroesse"),
        "got: {part_ev_huge_err}"
    );
    let asm_huge_err = AssemblyDocument::load_from_file(&sparse_huge)
        .expect_err("AssemblyDocument::load_from_file must reject > 128 MiB file immediately");
    assert!(
        format!("{asm_huge_err}").contains("Dateigroesse"),
        "got: {asm_huge_err}"
    );

    // 4. Invalid UTF-8 rejected cleanly
    let bad_utf8 = root.0.join("bad_utf8.hcad");
    std::fs::write(&bad_utf8, [0xFF, 0xFE, 0x80, 0x00]).expect("write invalid utf8");
    let utf8_err = PartDocument::load_from_file(&bad_utf8)
        .expect_err("load_from_file must reject invalid UTF-8");
    assert!(format!("{utf8_err}").contains("UTF-8"), "got: {utf8_err}");
    let asm_utf8_err = AssemblyDocument::load_from_file(&bad_utf8)
        .expect_err("AssemblyDocument::load_from_file must reject invalid UTF-8");
    assert!(
        format!("{asm_utf8_err}").contains("UTF-8"),
        "got: {asm_utf8_err}"
    );
}

#[test]
fn concurrent_parallel_saves_to_same_hcad_and_hcasm_never_corrupt_or_leak_tmp() {
    use std::sync::{Arc, Barrier};

    let root = CleanupDir(fresh_lab_dir("concurrent_saves"));
    let shared_hcad = Arc::new(root.0.join("concurrent_part.hcad"));
    let shared_hcasm = Arc::new(root.0.join("concurrent_asm.hcasm"));

    // Seed initial valid files so every thread exercises the full backup+replace+cleanup path.
    sample_part_with_view("Seed", 18.0, 0.25_f32)
        .save_to_file(&shared_hcad)
        .expect("seed hcad");
    sample_assembly_with_color("Seed", 0.0, 0.5_f32)
        .save_to_file(&shared_hcasm)
        .expect("seed hcasm");

    const THREADS: usize = 8;
    const PART_ITERS: usize = 6;
    const ASM_ITERS: usize = 5;

    // 1. Concurrent parallel `.hcad` saves to the exact same path
    let barrier = Arc::new(Barrier::new(THREADS));
    let mut handles = Vec::with_capacity(THREADS);
    for tid in 0..THREADS {
        let p = Arc::clone(&shared_hcad);
        let b = Arc::clone(&barrier);
        handles.push(std::thread::spawn(move || {
            let docs: Vec<PartDocument> = (0..PART_ITERS)
                .map(|i| {
                    sample_part_with_view(
                        &format!("T{tid}_I{i}"),
                        18.0 + (tid as f64) + 0.1 * (i as f64),
                        0.1_f32 + (tid as f32) * 0.05_f32,
                    )
                })
                .collect();
            b.wait();
            for doc in &docs {
                doc.save_to_file(&p).unwrap_or_else(|e| {
                    panic!("concurrent .hcad save failed on thread {tid}: {e}")
                });
            }
        }));
    }
    for h in handles {
        h.join().expect("join .hcad writer thread");
    }

    assert_eq!(
        count_files_ending_with(&root.0, ".tmp"),
        0,
        "concurrent .hcad saves must leave ZERO stray .tmp files"
    );
    assert_eq!(
        count_files_ending_with(&root.0, ".bak"),
        0,
        "successful concurrent .hcad saves must leave ZERO stray .bak files"
    );
    let final_part =
        PartDocument::load_from_file(&shared_hcad).expect("final .hcad must parse cleanly");
    assert!(
        final_part.name.starts_with("Hainbuch_Flansch_T"),
        "unexpected final part name: {}",
        final_part.name
    );

    // 2. Concurrent parallel `.hcasm` saves to the exact same path
    let barrier_asm = Arc::new(Barrier::new(THREADS));
    let mut asm_handles = Vec::with_capacity(THREADS);
    for tid in 0..THREADS {
        let p = Arc::clone(&shared_hcasm);
        let b = Arc::clone(&barrier_asm);
        asm_handles.push(std::thread::spawn(move || {
            let docs: Vec<AssemblyDocument> = (0..ASM_ITERS)
                .map(|i| {
                    sample_assembly_with_color(
                        &format!("T{tid}_I{i}"),
                        (tid as f64) * 10.0 + (i as f64),
                        0.2_f32 + (tid as f32) * 0.05_f32,
                    )
                })
                .collect();
            b.wait();
            for doc in &docs {
                doc.save_to_file(&p).unwrap_or_else(|e| {
                    panic!("concurrent .hcasm save failed on thread {tid}: {e}")
                });
            }
        }));
    }
    for h in asm_handles {
        h.join().expect("join .hcasm writer thread");
    }

    assert_eq!(
        count_files_ending_with(&root.0, ".tmp"),
        0,
        "concurrent .hcasm saves must leave ZERO stray .tmp files"
    );
    assert_eq!(
        count_files_ending_with(&root.0, ".bak"),
        0,
        "successful concurrent .hcasm saves must leave ZERO stray .bak files"
    );
    let final_asm =
        AssemblyDocument::load_from_file(&shared_hcasm).expect("final .hcasm must parse cleanly");
    assert!(
        final_asm.name.starts_with("Hainbuch_Baugruppe_T"),
        "unexpected final assembly name: {}",
        final_asm.name
    );
}

/// Deterministic `SaveIoFaultPlan` verification for `.hcad` and `.hcasm` atomic saves.
///
/// NOTE: `simulate_windows_delete_before_rename: true` deterministically exercises the Windows
/// delete-before-rename + double-rename rollback state machine on macOS/Linux via `FileReplaceOps`
/// fault injection; native Windows runtime execution remains outside local macOS verification.
#[test]
fn atomic_save_fault_injection_preserves_hcad_and_hcasm_or_backup() {
    let root = CleanupDir(fresh_lab_dir("io_fault_hcad_hcasm"));

    let part_v1 = sample_part_with_view("Rev1", 18.0, 0.25_f32);
    let part_v2 = sample_part_with_view("Rev2", 24.0, 0.75_f32);
    let asm_v1 = sample_assembly_with_color("AsmRev1", 0.0, 0.4_f32);
    let asm_v2 = sample_assembly_with_color("AsmRev2", 50.0, 0.9_f32);

    // Master baseline bytes
    let master_hcad = root.0.join("master_v1.hcad");
    let master_hcasm = root.0.join("master_v1.hcasm");
    part_v1.save_to_file(&master_hcad).expect("save master v1");
    asm_v1.save_to_file(&master_hcasm).expect("save master asm");
    let hcad_v1_bytes = std::fs::read(&master_hcad).expect("read hcad v1");
    let hcasm_v1_bytes = std::fs::read(&master_hcasm).expect("read hcasm v1");

    // Helper closure running the full fault matrix for both `.hcad` and `.hcasm`.
    for is_asm in [false, true] {
        let ext = if is_asm { "hcasm" } else { "hcad" };
        let v1_bytes = if is_asm {
            &hcasm_v1_bytes
        } else {
            &hcad_v1_bytes
        };
        let run_save = |dest: &Path, plan: &SaveIoFaultPlan| -> Result<(), CoreError> {
            if is_asm {
                asm_v2.save_to_file_with_faults(dest, plan)
            } else {
                part_v2.save_to_file_with_evidence_and_faults(dest, None, plan)
            }
        };

        // 1. Stage fsync failure -> primary byte-identical, zero stray `.tmp`
        {
            let dir = root.0.join(format!("{ext}_stage_fsync"));
            std::fs::create_dir_all(&dir).expect("mkdir");
            let dest = dir.join(format!("doc.{ext}"));
            std::fs::write(&dest, v1_bytes).expect("seed v1");
            let plan = SaveIoFaultPlan {
                fail_stage_fsync: Some(std::io::ErrorKind::Other),
                ..Default::default()
            };
            assert!(run_save(&dest, &plan).is_err());
            assert_eq!(std::fs::read(&dest).expect("read dest"), *v1_bytes);
            assert_eq!(count_files_ending_with(&dir, ".tmp"), 0);
        }

        // 2. Stage fstat failure -> primary byte-identical, zero stray `.tmp`
        {
            let dir = root.0.join(format!("{ext}_stage_fstat"));
            std::fs::create_dir_all(&dir).expect("mkdir");
            let dest = dir.join(format!("doc.{ext}"));
            std::fs::write(&dest, v1_bytes).expect("seed v1");
            let plan = SaveIoFaultPlan {
                fail_stage_fstat: Some(std::io::ErrorKind::Other),
                ..Default::default()
            };
            assert!(run_save(&dest, &plan).is_err());
            assert_eq!(std::fs::read(&dest).expect("read dest"), *v1_bytes);
            assert_eq!(count_files_ending_with(&dir, ".tmp"), 0);
        }

        // 3. Backup copy read error -> primary byte-identical, zero stray `.tmp`
        {
            let dir = root.0.join(format!("{ext}_backup_read"));
            std::fs::create_dir_all(&dir).expect("mkdir");
            let dest = dir.join(format!("doc.{ext}"));
            std::fs::write(&dest, v1_bytes).expect("seed v1");
            let plan = SaveIoFaultPlan {
                fail_backup_read: Some(std::io::ErrorKind::Other),
                ..Default::default()
            };
            assert!(run_save(&dest, &plan).is_err());
            assert_eq!(std::fs::read(&dest).expect("read dest"), *v1_bytes);
            assert_eq!(count_files_ending_with(&dir, ".tmp"), 0);
        }

        // 4. Unix rename failure -> primary byte-identical, transient `.bak` cleaned, zero `.tmp`
        {
            let dir = root.0.join(format!("{ext}_unix_rename_fail"));
            std::fs::create_dir_all(&dir).expect("mkdir");
            let dest = dir.join(format!("doc.{ext}"));
            let bak = backup_path_for_file(&dest);
            std::fs::write(&dest, v1_bytes).expect("seed v1");
            let plan = SaveIoFaultPlan {
                rename_failures: vec![Some(std::io::ErrorKind::PermissionDenied)],
                ..Default::default()
            };
            assert!(run_save(&dest, &plan).is_err());
            assert_eq!(std::fs::read(&dest).expect("read dest"), *v1_bytes);
            assert!(!bak.exists(), "transient .bak cleaned after primary intact");
            assert_eq!(count_files_ending_with(&dir, ".tmp"), 0);
        }

        // 5. Parent directory fsync failure -> durability uncertain -> `.bak` MUST be preserved!
        {
            let dir = root.0.join(format!("{ext}_dir_fsync_fail"));
            std::fs::create_dir_all(&dir).expect("mkdir");
            let dest = dir.join(format!("doc.{ext}"));
            let bak = backup_path_for_file(&dest);
            std::fs::write(&dest, v1_bytes).expect("seed v1");
            let plan = SaveIoFaultPlan {
                fail_dir_fsync: Some(std::io::ErrorKind::Other),
                ..Default::default()
            };
            let err = run_save(&dest, &plan).expect_err("dir fsync failure must return Err");
            assert!(
                format!("{err}").contains(&bak.display().to_string()),
                "error must name preserved .bak path '{}', got: {err}",
                bak.display()
            );
            assert_eq!(
                std::fs::read(&bak).expect("preserved .bak"),
                *v1_bytes,
                "preserved .bak must be byte-identical to previous valid {ext}"
            );
            assert_eq!(
                inspect_preserved_backup_file(&dest, ext).expect("inspect backup"),
                Some(bak)
            );
        }

        // 6. Simulated Windows delete-before-rename + successful rollback (simulated on macOS/Linux)
        {
            let dir = root.0.join(format!("{ext}_sim_win_rollback_ok"));
            std::fs::create_dir_all(&dir).expect("mkdir");
            let dest = dir.join(format!("doc.{ext}"));
            std::fs::write(&dest, v1_bytes).expect("seed v1");
            let plan = SaveIoFaultPlan {
                simulate_windows_delete_before_rename: true,
                rename_failures: vec![
                    Some(std::io::ErrorKind::AlreadyExists),
                    Some(std::io::ErrorKind::PermissionDenied),
                    None, // rollback rename(bak -> dest) succeeds
                ],
                ..Default::default()
            };
            assert!(run_save(&dest, &plan).is_err());
            assert_eq!(
                std::fs::read(&dest).expect("restored primary"),
                *v1_bytes,
                "simulated Windows rollback must restore byte-identical previous {ext}"
            );
            assert_eq!(count_files_ending_with(&dir, ".tmp"), 0);
        }

        // 7. Simulated Windows delete-before-rename + double-rename rollback failure
        //    (simulated on macOS/Linux): `.bak` MUST survive byte-identical with explicit path!
        {
            let dir = root.0.join(format!("{ext}_sim_win_double_fail"));
            std::fs::create_dir_all(&dir).expect("mkdir");
            let dest = dir.join(format!("doc.{ext}"));
            let bak = backup_path_for_file(&dest);
            std::fs::write(&dest, v1_bytes).expect("seed v1");
            let plan = SaveIoFaultPlan {
                simulate_windows_delete_before_rename: true,
                rename_failures: vec![
                    Some(std::io::ErrorKind::AlreadyExists),
                    Some(std::io::ErrorKind::PermissionDenied),
                    Some(std::io::ErrorKind::PermissionDenied),
                ],
                ..Default::default()
            };
            let err = run_save(&dest, &plan).expect_err("double-rename failure must return Err");
            assert!(
                format!("{err}").contains(&bak.display().to_string()),
                "error must name preserved .bak path '{}', got: {err}",
                bak.display()
            );
            assert!(!dest.exists(), "primary was deleted before 2nd rename");
            assert_eq!(count_files_ending_with(&dir, ".tmp"), 0);
            assert_eq!(
                inspect_preserved_backup_file(&dest, ext).expect("inspect preserved backup"),
                Some(bak.clone())
            );
            assert_eq!(std::fs::read(&bak).expect("read preserved bak"), *v1_bytes);

            // Prove preserved `.bak` loads back cleanly as the exact previous valid document!
            if is_asm {
                let rec = AssemblyDocument::load_from_file(&bak).expect("load preserved asm bak");
                assert_eq!(rec.name, asm_v1.name);
            } else {
                let rec = PartDocument::load_from_file(&bak).expect("load preserved hcad bak");
                assert_eq!(rec.name, part_v1.name);
            }
        }
    }

    // 8. Symlinked `.bak` rejected fail-closed by `inspect_preserved_backup_file` & save
    #[cfg(unix)]
    {
        let dir = root.0.join("symlink_bak_guard");
        std::fs::create_dir_all(&dir).expect("mkdir");
        let dest = dir.join("doc.hcad");
        let bak = backup_path_for_file(&dest);
        let victim = dir.join("bak_victim.txt");
        std::fs::write(&victim, b"BAK_VICTIM_INTACT").expect("write victim");
        std::fs::write(&dest, &hcad_v1_bytes).expect("seed dest");
        std::os::unix::fs::symlink(&victim, &bak).expect("symlink .bak -> victim");

        assert!(
            inspect_preserved_backup_file(&dest, ".hcad").is_err(),
            "inspect_preserved_backup_file must reject symlinked .bak"
        );
        assert!(
            save_file_atomic_durable(&dest, b"{\"x\":1}", ".hcad").is_err(),
            "save_file_atomic_durable must reject symlinked .bak without touching victim"
        );
        assert_eq!(
            std::fs::read(&victim).expect("read victim"),
            b"BAK_VICTIM_INTACT"
        );
        assert_eq!(std::fs::read(&dest).expect("dest untouched"), hcad_v1_bytes);
    }
}

#[test]
fn strict_json_duplicate_keys_schema_versions_and_non_finite_floats_rejected() {
    let root = CleanupDir(fresh_lab_dir("strict_json_and_floats"));

    // 1. Duplicate keys rejected recursively in `.hcad` (plain, escaped, nested)
    let base_part = sample_part_with_view("StrictBase", 18.0, 0.25_f32);
    let base_hcad_json = base_part
        .to_json_string_with_evidence(None)
        .expect("serialize part");

    let dup_schema_hcad = base_hcad_json.replacen(
        "\"schema_version\": 2,",
        "\"schema_version\": 2,\n  \"schema_version\": 2,",
        1,
    );
    assert!(
        PartDocument::from_json_str(&dup_schema_hcad).is_err(),
        "duplicate schema_version in .hcad must be rejected"
    );
    assert!(
        PartDocument::from_json_slice(dup_schema_hcad.as_bytes()).is_err(),
        "duplicate schema_version in from_json_slice must be rejected"
    );

    let escaped_dup_hcad = base_hcad_json.replacen(
        "\"schema_version\": 2,",
        "\"schema_version\": 2,\n  \"schema_\\u0076ersion\": 2,",
        1,
    );
    assert!(
        PartDocument::from_json_str(&escaped_dup_hcad).is_err(),
        "escaped-equivalent duplicate key in .hcad must be rejected"
    );

    // 2. Duplicate keys rejected in `.hcasm` (including BTreeMap `mate_value_overrides`!)
    let mut base_asm = sample_assembly_with_color("StrictAsm", 10.0, 0.6_f32);
    let mut overrides = BTreeMap::new();
    overrides.insert(1u32, 12.5);
    base_asm.configurations.push(AssemblyConfiguration {
        name: "CfgA".into(),
        description: String::new(),
        suppressed_components: Vec::new(),
        suppressed_mates: Vec::new(),
        mate_value_overrides: overrides,
        exploded_factor: Some(0.0),
    });
    let base_asm_json = serde_json::to_string_pretty(&base_asm).expect("serialize asm");
    let dup_btreemap_asm =
        base_asm_json.replacen("\"1\": 12.5", "\"1\": 999.0,\n        \"1\": 12.5", 1);
    assert!(
        AssemblyDocument::from_json_str(&dup_btreemap_asm).is_err(),
        "duplicate BTreeMap key in .hcasm mate_value_overrides must be rejected"
    );

    // 3. `f32` overflow (`3.5e38`) rejected on `.hcad` AND `.hcasm` load!
    let overflow_hcad = base_hcad_json.replacen("\"yaw\": 0.25", "\"yaw\": 3.5e38", 1);
    assert_ne!(overflow_hcad, base_hcad_json);
    let f32_err = PartDocument::from_json_str(&overflow_hcad)
        .expect_err("f32 overflow 3.5e38 in PartDocument saved_views.yaw MUST fail closed");
    assert!(
        matches!(f32_err, CoreError::InvalidDocument(_) | CoreError::Serde(_)),
        "got: {f32_err}"
    );

    let overflow_hcasm = base_asm_json.replacen("0.6,", "3.5e38,", 1);
    assert_ne!(overflow_hcasm, base_asm_json);
    let asm_f32_err = AssemblyDocument::from_json_str(&overflow_hcasm)
        .expect_err("f32 overflow 3.5e38 in AssemblyComponent.color MUST fail closed");
    assert!(
        matches!(
            asm_f32_err,
            CoreError::InvalidDocument(_) | CoreError::Serde(_)
        ),
        "got: {asm_f32_err}"
    );

    // 4. In-memory NaN / Infinity rejected on save (existing valid disk file stays untouched!)
    let guarded_hcad = root.0.join("guarded.hcad");
    base_part.save_to_file(&guarded_hcad).expect("seed guarded");
    let guarded_bytes = std::fs::read(&guarded_hcad).expect("read guarded");

    let mut nan_part = base_part.clone();
    nan_part.push_feature(
        "BadHole",
        FeatureKind::HoleWizard {
            plane: PlaneRef::new(BasePlane::Top, f64::NAN),
            x_mm: 0.0,
            y_mm: 0.0,
            diameter_mm: 6.0,
            depth_mm: 10.0,
            through_all: false,
            counterbore_dia_mm: 0.0,
            counterbore_depth_mm: 0.0,
            thread_designation: None,
            countersink_dia_mm: 0.0,
            countersink_angle_deg: 90.0,
            modeled_thread_3d: false,
        },
    );
    assert!(
        nan_part.save_to_file(&guarded_hcad).is_err(),
        "saving NaN feature must fail closed before writing"
    );
    assert_eq!(
        std::fs::read(&guarded_hcad).expect("guarded file untouched"),
        guarded_bytes
    );

    // Non-finite parameter expression (`1e309`) rejected on load & save
    let mut inf_param_part = PartDocument::empty("InfParam");
    inf_param_part
        .parameters
        .push(GlobalParameter::new("Huge", "1e309"));
    assert!(
        inf_param_part.validate_finite_fields().is_err(),
        "1e309 parameter expression must fail finite validation"
    );
    let raw_inf_param_json = serde_json::to_string(&inf_param_part).expect("raw ser");
    assert!(
        PartDocument::from_json_str(&raw_inf_param_json).is_err(),
        "PartDocument with 1e309 parameter must be rejected on load"
    );

    // Non-finite AssemblyConfiguration override rejected by `AssemblyDocument::validate()`
    let mut bad_cfg_asm = base_asm.clone();
    bad_cfg_asm.configurations[0]
        .mate_value_overrides
        .insert(1, f64::INFINITY);
    assert!(
        bad_cfg_asm.validate().is_err(),
        "non-finite AssemblyConfiguration mate override must fail validate()"
    );
    let mut bad_exp_asm = base_asm.clone();
    bad_exp_asm.configurations[0].exploded_factor = Some(f64::NAN);
    assert!(
        bad_exp_asm.validate().is_err(),
        "non-finite AssemblyConfiguration exploded_factor must fail validate()"
    );

    // 5. Schema versions: 0 rejected, 999 -> UnsupportedVersion, legacy v1 migrates cleanly to v2
    let hcad_v0 = base_hcad_json.replacen("\"schema_version\": 2,", "\"schema_version\": 0,", 1);
    assert!(matches!(
        PartDocument::from_json_str(&hcad_v0),
        Err(CoreError::InvalidDocument(_))
    ));
    let hcad_v999 =
        base_hcad_json.replacen("\"schema_version\": 2,", "\"schema_version\": 999,", 1);
    assert!(matches!(
        PartDocument::from_json_str(&hcad_v999),
        Err(CoreError::UnsupportedVersion {
            found: 999,
            supported: CURRENT_SCHEMA_VERSION
        })
    ));

    let mut v1_val: serde_json::Value = serde_json::from_str(&base_hcad_json).expect("val");
    v1_val
        .as_object_mut()
        .expect("object")
        .remove("schema_version");
    let v1_json = serde_json::to_string(&v1_val).expect("v1 json");
    let migrated = PartDocument::from_json_str(&v1_json).expect("legacy v1 must migrate");
    assert_eq!(migrated.schema_version, CURRENT_SCHEMA_VERSION);

    let hcasm_v0 = base_asm_json.replacen("\"schema_version\": 1,", "\"schema_version\": 0,", 1);
    assert!(matches!(
        AssemblyDocument::from_json_str(&hcasm_v0),
        Err(CoreError::InvalidDocument(_))
    ));
    let hcasm_v99 = base_asm_json.replacen("\"schema_version\": 1,", "\"schema_version\": 99,", 1);
    assert!(matches!(
        AssemblyDocument::from_json_str(&hcasm_v99),
        Err(CoreError::UnsupportedVersion {
            found: 99,
            supported: 1
        })
    ));
}
