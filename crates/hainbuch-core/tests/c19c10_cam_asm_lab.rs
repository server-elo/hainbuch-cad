//! Cycle 19C10 (`v19.25.15`-Kandidat) CAM Toolpath Safety & Persistent B-Rep Assembly Cache Lab.
//!
//! Covers:
//! 1. Bug #6 positive regression: `examples/haltewinkel_m8.hcad` (plus sharp stepped L-bracket and
//!    other `examples/*.hcad`) passes full CAM safety verification (0 rapid collisions, 0 unremoved
//!    stock violations, 0 gouges, 0 modal/syntax errors, `export_allowed == true`) and exports
//!    non-empty NC programs across ALL 3 controllers (`IsoFanuc` incl. `G98`, `Siemens840D`,
//!    `HeidenhainTnc`).
//! 2. Zero regression on `examples/spannflansch_dn110.hcad` across all 3 controllers.
//! 3. Negative CAM safety control: intentionally unsafe rapid plunge into remaining stock AND
//!    unroughed deep finishing cut MUST STILL fail closed (proving verifier gates were NOT weakened).
//! 4. Bug #8 persistent content-addressed SHA-256 B-Rep + MassProperties + Collision disk cache:
//!    roundtrip, `.brep` corruption resilience (clean fail-open fallback to full rebuild + cache
//!    repopulation), and cold vs warm-disk-cache parity & dramatic speedup on
//!    `examples/hainbuch_toplus_mini_65_ap140_10000747.hcasm`.
//! 5. Assembly collision reporting: collision-free (`sample_hainbuch_chuck_assembly`) AND
//!    intentional `Distance` mate overlap accurately report colliding pair names & interference volume.

use hainbuch_core::assembly::{clear_assembly_solid_cache, AssemblyDocument, MateAxis, MateKind};
use hainbuch_core::cam::{
    default_tool_library, generate_cam_program_with_identity, validate_toolpath_safety,
    write_verified_cam_gcode_file, CamConfig, CamExportStatus, MachineEnvelope, PostProcessor,
    ToolpathSegment,
};
use hainbuch_core::disk_cache::{
    brep_disk_cache_stats, collision_disk_cache_stats, load_cached_brep_entry,
    store_cached_brep_entry,
};
use hainbuch_core::{BasePlane, FeatureKind, MaterialKind, PartDocument, PlaneRef};
use std::path::PathBuf;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::Mutex;
use std::time::Instant;

static LAB_DIR_SEQ: AtomicU64 = AtomicU64::new(1);
static ASSEMBLY_CACHE_TEST_LOCK: Mutex<()> = Mutex::new(());

struct TempDirGuard {
    path: PathBuf,
}

impl TempDirGuard {
    fn new(tag: &str) -> Self {
        let seq = LAB_DIR_SEQ.fetch_add(1, Ordering::Relaxed);
        let dir = std::env::temp_dir().join(format!(
            "hainbuch_c19c10_cam_asm_{tag}_{}_{}",
            std::process::id(),
            seq
        ));
        std::fs::create_dir_all(&dir).expect("create temp dir");
        Self { path: dir }
    }
}

impl Drop for TempDirGuard {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.path);
    }
}

fn examples_dir() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../examples")
}

fn assert_cam_passes_all_3_controllers(
    label: &str,
    doc: &PartDocument,
    out: &hainbuch_core::RebuildOutput,
    expect_g98_drilling: bool,
    tmp_dir: &std::path::Path,
) {
    for post in [
        PostProcessor::IsoFanuc,
        PostProcessor::Siemens840D,
        PostProcessor::HeidenhainTnc,
    ] {
        let cfg = CamConfig {
            post_processor: post,
            ..CamConfig::default()
        };
        let res = generate_cam_program_with_identity(
            doc,
            out.solid.as_ref(),
            &out.mesh,
            &out.mass_props,
            &cfg,
            1,
        );
        assert!(
            res.safety.rapid_collisions.is_empty(),
            "{label} [{post:?}] must have 0 rapid collisions, got: {:?}",
            res.safety.rapid_collisions
        );
        assert!(
            res.safety.unremoved_stock_violations.is_empty()
                && res.unremoved_stock_violations.is_empty(),
            "{label} [{post:?}] must have 0 unremoved stock violations, got: {:?}",
            res.safety.unremoved_stock_violations
        );
        assert!(
            res.safety.gouge_warnings.is_empty(),
            "{label} [{post:?}] must have 0 gouges, got: {:?}",
            res.safety.gouge_warnings
        );
        assert!(
            res.safety.holder_collisions.is_empty(),
            "{label} [{post:?}] must have 0 holder collisions, got: {:?}",
            res.safety.holder_collisions
        );
        assert!(
            res.safety.travel_violations.is_empty(),
            "{label} [{post:?}] must have 0 travel violations, got: {:?}",
            res.safety.travel_violations
        );
        assert!(
            res.safety.controller_modal_errors.is_empty() && res.controller_modal_errors.is_empty(),
            "{label} [{post:?}] must have 0 controller modal errors, got: {:?}",
            res.safety.controller_modal_errors
        );
        assert!(
            res.safety.postprocessor_warnings.is_empty(),
            "{label} [{post:?}] must have 0 postprocessor warnings, got: {:?}",
            res.safety.postprocessor_warnings
        );
        assert!(
            res.safety.nc_syntax_errors.is_empty(),
            "{label} [{post:?}] must have 0 NC syntax errors, got: {:?}",
            res.safety.nc_syntax_errors
        );
        assert!(
            res.safety.envelope_checks_passed,
            "{label} [{post:?}] envelope_checks_passed must be true: {:?}",
            res.safety
        );
        assert!(
            res.export_safety.export_allowed,
            "{label} [{post:?}] export_allowed must be true, blocked: {:?}",
            res.export_safety.blocking_reasons
        );
        assert_eq!(
            res.export_safety.status,
            CamExportStatus::SafeDraftExportable,
            "{label} [{post:?}] expected SafeDraftExportable"
        );
        assert!(
            !res.gcode.trim().is_empty(),
            "{label} [{post:?}] generated NC code must be non-empty"
        );

        match post {
            PostProcessor::IsoFanuc => {
                assert!(
                    res.gcode.contains("G90 G17"),
                    "{label} Fanuc header missing"
                );
                assert!(res.gcode.contains("M30"), "{label} Fanuc M30 missing");
                if expect_g98_drilling {
                    assert!(
                        res.gcode.contains("G98"),
                        "{label} Fanuc drilling cycle must include G98"
                    );
                }
            }
            PostProcessor::Siemens840D => {
                assert!(
                    res.gcode.contains("SINUMERIK 840D"),
                    "{label} Siemens header missing"
                );
                assert!(res.gcode.contains("M30"), "{label} Siemens M30 missing");
                assert!(
                    !res.gcode.contains("G98") && !res.gcode.contains("G53.1"),
                    "{label} Siemens must not leak Fanuc G98/G53.1"
                );
            }
            PostProcessor::HeidenhainTnc => {
                assert!(
                    res.gcode.contains("BEGIN PGM "),
                    "{label} Heidenhain BEGIN PGM missing"
                );
                assert!(
                    res.gcode.contains("END PGM "),
                    "{label} Heidenhain END PGM missing"
                );
                assert!(
                    !res.gcode.contains("G98") && !res.gcode.contains("G53.1"),
                    "{label} Heidenhain must not leak Fanuc G98/G53.1"
                );
            }
        }

        let nc_out = tmp_dir.join(format!("{label}_{post:?}.{}", post.file_ext()));
        let written_bytes =
            write_verified_cam_gcode_file(&nc_out, &res, res.build_identity.as_ref())
                .unwrap_or_else(|e| panic!("{label} [{post:?}] verified NC write failed: {e}"));
        assert!(nc_out.is_file());
        let bytes = std::fs::read(&nc_out).expect("read written NC");
        assert_eq!(written_bytes, bytes.len());
        assert!(
            bytes.len() > 256,
            "{label} [{post:?}] expected non-trivial NC output, got {} bytes",
            bytes.len()
        );
    }
}

#[test]
fn c19c10_cam_haltewinkel_m8_and_stepped_brackets_pass_all_3_controllers() {
    let tmp = TempDirGuard::new("cam_haltewinkel");
    let dir = examples_dir();

    // 1. Real Bug #6 reproducer: examples/haltewinkel_m8.hcad
    let haltewinkel =
        PartDocument::load_from_file(&dir.join("haltewinkel_m8.hcad")).expect("load haltewinkel");
    let hw_out = haltewinkel.rebuild(0.25);
    assert!(
        !hw_out.has_errors() && hw_out.solid.is_some(),
        "haltewinkel rebuild failed: {:?}",
        hw_out.diagnostics
    );
    assert_cam_passes_all_3_controllers("haltewinkel_m8", &haltewinkel, &hw_out, true, &tmp.path);

    // 2. Additional example parts (zero regressions on bracket/plate/elastomer parts)
    for (fname, expect_g98) in [
        ("anschlagscheibe_toplus_65_bg_m12.hcad", true),
        ("vulkanisationsgummi_topg_65.hcad", false),
    ] {
        let doc = PartDocument::load_from_file(&dir.join(fname)).expect("load example");
        let out = doc.rebuild(0.25);
        assert!(out.solid.is_some(), "{fname} missing solid");
        assert_cam_passes_all_3_controllers(fname, &doc, &out, expect_g98, &tmp.path);
    }

    // 3. Sharp 90-deg stepped L-bracket (NO fillet, tall 50 mm vertical leg above 10 mm shelf)
    let mut sharp = PartDocument::empty("SharpSteppedLBracket");
    sharp.material = MaterialKind::Aluminum6061;
    let mut sk1 = hainbuch_sketch::Sketch2D::new();
    sk1.add_rectangle(0.0, 0.0, 70.0, 50.0, false);
    let sid1 = sharp.push_feature(
        "BaseSk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk1,
        },
    );
    sharp.push_feature(
        "Base10",
        FeatureKind::ExtrudeBoss {
            sketch_id: sid1,
            depth_mm: 10.0,
            symmetric: false,
            reverse: false,
        },
    );
    let mut sk2 = hainbuch_sketch::Sketch2D::new();
    sk2.add_rectangle(0.0, -18.0, 70.0, 14.0, false);
    let sid2 = sharp.push_feature(
        "LegSk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk2,
        },
    );
    sharp.push_feature(
        "Leg50",
        FeatureKind::ExtrudeBoss {
            sketch_id: sid2,
            depth_mm: 50.0,
            symmetric: false,
            reverse: false,
        },
    );
    let sharp_out = sharp.rebuild(0.25);
    assert!(sharp_out.solid.is_some());
    assert_cam_passes_all_3_controllers("sharp_l_bracket", &sharp, &sharp_out, false, &tmp.path);
}

#[test]
fn c19c10_cam_spannflansch_dn110_zero_regression_all_3_controllers() {
    let tmp = TempDirGuard::new("cam_spannflansch");
    let doc = PartDocument::load_from_file(&examples_dir().join("spannflansch_dn110.hcad"))
        .expect("load spannflansch_dn110");
    let out = doc.rebuild(0.25);
    assert!(
        !out.has_errors() && out.solid.is_some(),
        "spannflansch rebuild failed: {:?}",
        out.diagnostics
    );
    assert_cam_passes_all_3_controllers("spannflansch_dn110", &doc, &out, true, &tmp.path);
}

#[test]
fn c19c10_cam_negative_safety_controls_still_reject_unsafe_toolpaths_fail_closed() {
    let tmp = TempDirGuard::new("cam_negative");
    let tools = default_tool_library(MaterialKind::Aluminum6061);
    let stock_min = [-42.0, 0.0, -27.0];
    let stock_max = [42.0, 57.0, 27.0];
    let env = MachineEnvelope::default();

    // 1. Direct rapid plunge into unremoved stock (Z=72 -> Z=20 while stock_top=57) MUST be blocked
    let unsafe_rapid = vec![ToolpathSegment {
        from_cad: [0.0, 72.0, 0.0],
        to_cad: [0.0, 20.0, 0.0],
        rapid: true,
        op_index: 2,
    }];
    let rep_rapid = validate_toolpath_safety(&unsafe_rapid, &tools, stock_min, stock_max, env, &[]);
    assert!(
        !rep_rapid.rapid_collisions.is_empty(),
        "rapid plunge into unremoved stock MUST trigger rapid_collisions"
    );
    assert!(
        !rep_rapid.envelope_checks_passed,
        "rapid plunge into unremoved stock MUST fail envelope_checks_passed"
    );

    // 2. Direct deep unremoved-stock finishing pass (45 mm depth with Ø6 ball mill) MUST be blocked
    let unsafe_deep_cut = vec![
        ToolpathSegment {
            from_cad: [-30.0, 72.0, 0.0],
            to_cad: [-30.0, 12.0, 0.0],
            rapid: false,
            op_index: 4,
        },
        ToolpathSegment {
            from_cad: [-30.0, 12.0, 0.0],
            to_cad: [30.0, 12.0, 0.0],
            rapid: false,
            op_index: 4,
        },
    ];
    let rep_deep =
        validate_toolpath_safety(&unsafe_deep_cut, &tools, stock_min, stock_max, env, &[]);
    assert!(
        !rep_deep.unremoved_stock_violations.is_empty(),
        "45 mm unroughed finishing cut MUST trigger unremoved_stock_violations"
    );
    assert!(
        !rep_deep.envelope_checks_passed,
        "45 mm unroughed finishing cut MUST fail envelope_checks_passed"
    );

    // 3. End-to-end: haltewinkel_m8 with roughing disabled -> OP4 hits unremoved stock -> BlockedUnremovedStock
    let haltewinkel = PartDocument::load_from_file(&examples_dir().join("haltewinkel_m8.hcad"))
        .expect("load haltewinkel");
    let hw_out = haltewinkel.rebuild(0.25);
    let cfg_no_rough = CamConfig {
        enable_facing: false,
        enable_contour_25d: false,
        enable_drilling: false,
        enable_3axis_surface: true,
        enable_5axis_indexed: false,
        ..CamConfig::default()
    };
    let cam_unsafe = generate_cam_program_with_identity(
        &haltewinkel,
        hw_out.solid.as_ref(),
        &hw_out.mesh,
        &hw_out.mass_props,
        &cfg_no_rough,
        1,
    );
    assert!(
        !cam_unsafe.safety.unremoved_stock_violations.is_empty(),
        "OP4 without OP2 roughing on haltewinkel_m8 MUST still report unremoved_stock_violations"
    );
    assert!(!cam_unsafe.safety.envelope_checks_passed);
    assert!(!cam_unsafe.export_safety.export_allowed);
    assert_eq!(
        cam_unsafe.export_safety.status,
        CamExportStatus::BlockedUnremovedStock
    );
    let blocked_path = tmp.path.join("must_not_export.nc");
    assert!(write_verified_cam_gcode_file(
        &blocked_path,
        &cam_unsafe,
        cam_unsafe.build_identity.as_ref()
    )
    .is_err());
    assert!(!blocked_path.exists());
}

#[test]
fn c19c10_brep_disk_cache_roundtrip_corruption_resilience_and_10000747_warm_parity() {
    let _guard = ASSEMBLY_CACHE_TEST_LOCK
        .lock()
        .unwrap_or_else(|e| e.into_inner());
    let tmp = TempDirGuard::new("brep_disk_cache");
    let unit_dir = tmp.path.join("unit_brep");
    let chuck_dir = tmp.path.join("chuck_corrupt");
    let asm_dir = tmp.path.join("toplus_10000747");

    // 1. Direct B-Rep disk cache roundtrip + `.brep` corruption purge
    let flange = PartDocument::sample_hainbuch_flange();
    let f_out = flange.rebuild(0.25);
    let f_solid = f_out.solid.as_ref().expect("flange solid");
    let saved_brep = store_cached_brep_entry(
        &unit_dir,
        "flange_roundtrip_test",
        f_solid,
        f_out.mass_props,
        Vec::new(),
    )
    .expect("store brep entry");
    assert!(saved_brep.is_file());

    let loaded = load_cached_brep_entry(&unit_dir, "flange_roundtrip_test").expect("brep hit");
    let reimp_mp = loaded.solid.mass_properties();
    assert!((reimp_mp.volume_mm3 - f_out.mass_props.volume_mm3).abs() < 1e-2);
    assert_eq!(reimp_mp.num_faces, f_out.mass_props.num_faces);

    // Corrupt `.brep` payload -> load MUST fail SHA-256 verification, purge pair, and return None
    std::fs::write(&saved_brep, b"TRUNCATED_CORRUPT_BREP_BYTES").expect("corrupt brep");
    assert!(
        load_cached_brep_entry(&unit_dir, "flange_roundtrip_test").is_none(),
        "corrupt .brep must return None"
    );
    assert!(
        !saved_brep.exists(),
        "corrupt .brep must be automatically purged"
    );

    // 2. Assembly corruption resilience: corrupting a cached `.brep` on disk falls back cleanly to full rebuild
    let chuck = AssemblyDocument::sample_hainbuch_chuck_assembly();
    clear_assembly_solid_cache();
    let chuck_cold = chuck.solve_and_build_with_disk_cache(0.35, Some(&chuck_dir));
    let mut brep_files: Vec<PathBuf> = std::fs::read_dir(&chuck_dir)
        .expect("read chuck cache dir")
        .flatten()
        .map(|e| e.path())
        .filter(|p| p.extension().and_then(|e| e.to_str()) == Some("brep"))
        .collect();
    brep_files.sort();
    assert!(
        brep_files.len() >= 4,
        "expected >=4 cached .brep entries for 4 chuck parts, got {}",
        brep_files.len()
    );
    // Corrupt the first cached `.brep` file AND clear in-memory cache
    std::fs::write(&brep_files[0], b"BROKEN_OCCT_BREP_HEADER").expect("corrupt chuck brep");
    clear_assembly_solid_cache();
    let chuck_recovered = chuck.solve_and_build_with_disk_cache(0.35, Some(&chuck_dir));
    assert!(
        chuck_recovered.diagnostics.is_empty(),
        "corrupt .brep fallback must rebuild cleanly with 0 diagnostics: {:?}",
        chuck_recovered.diagnostics
    );
    assert!(
        (chuck_recovered.total_mass_grams - chuck_cold.total_mass_grams).abs() < 1e-6,
        "corrupt .brep fallback mass mismatch: {} vs {}",
        chuck_recovered.total_mass_grams,
        chuck_cold.total_mass_grams
    );
    assert!(
        brep_files[0].is_file() && std::fs::metadata(&brep_files[0]).unwrap().len() > 100,
        "fallback rebuild must repopulate a valid .brep cache file"
    );

    // 3. Real industrial benchmark: `hainbuch_toplus_mini_65_ap140_10000747.hcasm` cold vs warm disk cache
    let asm_path = examples_dir().join("hainbuch_toplus_mini_65_ap140_10000747.hcasm");
    let asm = AssemblyDocument::load_from_file(&asm_path).expect("load 10000747.hcasm");

    clear_assembly_solid_cache();
    let t_cold = Instant::now();
    let out_cold = asm.solve_and_build_with_disk_cache(0.35, Some(&asm_dir));
    let cold_ms = t_cold.elapsed().as_secs_f64() * 1000.0;

    let brep_stats_after_cold = brep_disk_cache_stats(&asm_dir);
    let coll_stats_after_cold = collision_disk_cache_stats(&asm_dir);
    assert!(
        brep_stats_after_cold.entry_count >= 5,
        "expected >=5 unique cached .brep solids (5 unique parts across 7 comps), got {}",
        brep_stats_after_cold.entry_count
    );
    assert!(
        coll_stats_after_cold.entry_count >= 15,
        "expected persisted pairwise collision reports, got {}",
        coll_stats_after_cold.entry_count
    );

    // Wipe in-memory cache completely (simulating brand-new process warm disk-cache reload!)
    clear_assembly_solid_cache();
    let brep_hits_before = brep_disk_cache_stats(&asm_dir).hits;
    let coll_hits_before = collision_disk_cache_stats(&asm_dir).hits;
    let t_warm = Instant::now();
    let out_warm = asm.solve_and_build_with_disk_cache(0.35, Some(&asm_dir));
    let warm_ms = t_warm.elapsed().as_secs_f64() * 1000.0;
    let brep_hits_after = brep_disk_cache_stats(&asm_dir).hits;
    let coll_hits_after = collision_disk_cache_stats(&asm_dir).hits;

    eprintln!(
        "[C19C10 10000747 DISK CACHE] cold={cold_ms:.1} ms -> warm_disk={warm_ms:.1} ms (speedup={:.1}x), brep_hits=+{}, coll_hits=+{}, mass={:.4} g",
        cold_ms / warm_ms.max(0.1),
        brep_hits_after.saturating_sub(brep_hits_before),
        coll_hits_after.saturating_sub(coll_hits_before),
        out_warm.total_mass_grams
    );

    assert!(
        brep_hits_after >= brep_hits_before + 5,
        "expected >=5 persistent B-Rep disk cache hits on warm reload ({brep_hits_before} -> {brep_hits_after})"
    );
    assert!(
        coll_hits_after >= coll_hits_before + 15,
        "expected >=15 persistent collision cache hits on warm reload ({coll_hits_before} -> {coll_hits_after})"
    );
    assert!(
        warm_ms < 5_000.0,
        "warm disk-cached rebuild of 10000747.hcasm must finish in < 5 s, took {warm_ms:.1} ms"
    );
    assert!(
        warm_ms * 5.0 < cold_ms,
        "warm disk-cached rebuild must deliver >5x speedup (cold={cold_ms:.1} ms, warm={warm_ms:.1} ms)"
    );

    // Exact numerical & structural parity between cold and warm disk-cached rebuild
    assert!(out_cold.diagnostics.is_empty());
    assert!(out_warm.diagnostics.is_empty());
    assert_eq!(out_cold.components.len(), out_warm.components.len());
    assert_eq!(out_cold.total_remaining_dof, out_warm.total_remaining_dof);
    assert_eq!(
        out_cold.all_materials_verified,
        out_warm.all_materials_verified
    );
    assert!(
        (out_cold.total_mass_grams - out_warm.total_mass_grams).abs() < 1e-6,
        "total_mass_grams drift: {} vs {}",
        out_cold.total_mass_grams,
        out_warm.total_mass_grams
    );
    assert_eq!(
        out_cold
            .verified_total_mass_grams
            .map(|m| (m * 1e6).round()),
        out_warm
            .verified_total_mass_grams
            .map(|m| (m * 1e6).round()),
        "verified_total_mass_grams mismatch"
    );
    for k in 0..3 {
        assert!(
            (out_cold.center_of_gravity_mm[k] - out_warm.center_of_gravity_mm[k]).abs() < 1e-6,
            "CoG[{k}] mismatch: {} vs {}",
            out_cold.center_of_gravity_mm[k],
            out_warm.center_of_gravity_mm[k]
        );
    }
    assert_eq!(out_cold.bom.len(), out_warm.bom.len());
    for (bc, bw) in out_cold.bom.iter().zip(out_warm.bom.iter()) {
        assert_eq!(bc.name, bw.name);
        assert_eq!(bc.part_number, bw.part_number);
        assert_eq!(bc.material, bw.material);
        assert_eq!(bc.quantity, bw.quantity);
        assert_eq!(bc.mass_verified, bw.mass_verified);
        assert!((bc.total_mass_grams - bw.total_mass_grams).abs() < 1e-6);
    }
    assert_eq!(out_cold.collisions.len(), out_warm.collisions.len());
    for (cc, cw) in out_cold.collisions.iter().zip(out_warm.collisions.iter()) {
        assert_eq!(cc.comp_a_name, cw.comp_a_name);
        assert_eq!(cc.comp_b_name, cw.comp_b_name);
        assert_eq!(cc.report.interferes, cw.report.interferes);
        assert!(
            (cc.report.min_distance_mm - cw.report.min_distance_mm).abs() < 1e-9,
            "pair ({} <-> {}) min_distance_mm mismatch: {} vs {}",
            cc.comp_a_name,
            cc.comp_b_name,
            cc.report.min_distance_mm,
            cw.report.min_distance_mm
        );
        assert!(
            (cc.report.interference_volume_mm3 - cw.report.interference_volume_mm3).abs() < 1e-9
        );
    }

    // Direct OCCT narrowphase check on disk-imported B-Rep solids (bypassing collision cache!)
    // proves the persisted `.brep` solids preserve exact OCCT cone clearance (~0.148895 mm).
    let direct_cone_rep = out_warm.component_parts[0]
        .solid
        .check_collision(&out_warm.component_parts[1].solid);
    assert!(!direct_cone_rep.interferes);
    assert!(
        (direct_cone_rep.min_distance_mm - out_cold.min_clearance_mm.unwrap()).abs() < 1e-5,
        "direct OCCT check_collision on imported .brep solids mismatch: {} vs {:?}",
        direct_cone_rep.min_distance_mm,
        out_cold.min_clearance_mm
    );
}

#[test]
fn c19c10_assembly_collision_reporting_free_and_intentional_distance_overlap() {
    let _guard = ASSEMBLY_CACHE_TEST_LOCK
        .lock()
        .unwrap_or_else(|e| e.into_inner());
    let tmp = TempDirGuard::new("asm_collision_report");

    // 1. Collision-free baseline (`sample_hainbuch_chuck_assembly`)
    let mut asm = AssemblyDocument::sample_hainbuch_chuck_assembly();
    let free_out = asm.solve_and_build_with_disk_cache(0.35, Some(&tmp.path));
    assert_eq!(free_out.components.len(), 4);
    assert!(
        free_out.collisions.iter().all(|c| !c.report.interferes),
        "baseline chuck assembly must have 0 collisions: {:?}",
        free_out
            .collisions
            .iter()
            .filter(|c| c.report.interferes)
            .collect::<Vec<_>>()
    );
    assert!(
        free_out.components.iter().all(|c| !c.interferes),
        "baseline chuck components must all have interferes == false"
    );
    assert!(
        (free_out.min_clearance_mm.expect("min clearance") - 0.5).abs() < 1e-3,
        "expected exact 0.500 mm clearance, got {:?}",
        free_out.min_clearance_mm
    );

    // 2. Intentional overlap: push `Auflage Flansch–Spannkopf` Distance mate from 46.5 mm -> 30.0 mm
    //    driving `Spannkopf SK65` 16.0 mm straight into `Spannflansch DN110`!
    //    Even with warm disk cache populated, the changed pose MUST invalidate the collision key
    //    and invoke exact OCCT narrowphase interference detection!
    let mut updated = false;
    for m in &mut asm.mates {
        if let MateKind::Distance {
            axis: MateAxis::Y,
            distance_mm,
        } = &mut m.kind
        {
            if (*distance_mm - 46.5).abs() < 1e-3 {
                *distance_mm = 30.0;
                updated = true;
            }
        }
    }
    assert!(updated, "must locate 46.5 mm flange-collet Distance mate");

    let hit_out = asm.solve_and_build_with_disk_cache(0.35, Some(&tmp.path));
    let colliding: Vec<_> = hit_out
        .collisions
        .iter()
        .filter(|c| c.report.interferes)
        .collect();
    assert!(
        !colliding.is_empty(),
        "pushed Distance mate must report physical interference"
    );
    let flange_collet_hit = colliding.iter().find(|c| {
        (c.comp_a_name == "Spannflansch DN110" && c.comp_b_name == "Spannkopf SK65")
            || (c.comp_a_name == "Spannkopf SK65" && c.comp_b_name == "Spannflansch DN110")
    });
    let hit = flange_collet_hit.unwrap_or_else(|| {
        panic!("expected colliding pair Spannflansch DN110 <-> Spannkopf SK65, got: {colliding:?}")
    });
    assert!(
        hit.report.interference_volume_mm3 > 100.0,
        "expected substantial interference volume (>100 mm3), got {:.3} mm3",
        hit.report.interference_volume_mm3
    );
    assert!(
        hit.report.min_distance_mm <= 1e-6,
        "colliding pair must have min_distance_mm == 0, got {}",
        hit.report.min_distance_mm
    );
    for expected_name in ["Spannflansch DN110", "Spannkopf SK65"] {
        let comp = hit_out
            .components
            .iter()
            .find(|c| c.name == expected_name)
            .expect("component present");
        assert!(
            comp.interferes,
            "component '{expected_name}' must be flagged interferes == true"
        );
    }
}
