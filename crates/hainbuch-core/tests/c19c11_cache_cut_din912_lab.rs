//! Cycle 19C11 (`v19.25.16`-Kandidat) Regression Lab:
//! 1. Persistent SHA-256 `PartRebuild` disk cache on `futterkoerper_toplus_mini_65_ap140_10000747.hcad`
//!    (cold -> warm speedup `< 3.0 s`, bit-exact / `< 1e-9` parity, incremental & cancellable fast
//!    paths, pre-cancelled token guard, parameter-mutation invalidation, and corrupt-file recovery).
//! 2. Air-cut fail-closed guard (`ExtrudeCut` offset outside solid, reversed away from solid, and
//!    `HoleWizard` in thin air -> `FeatureDiagnostic::error`, `has_errors() == true`, unchanged
//!    base volume; positive controls pass with exact volume reduction).
//! 3. Authoritative ISO threads on Toolbox `DIN 912`, `DIN 933`, and `DIN 934` fasteners
//!    (`0` diagnostics, exact `M{size}`, pitch `P`, thread length `b`, `is_internal`, and 2D
//!    drawing thread callout verification).

use hainbuch_core::disk_cache::{
    default_part_rebuild_cache_dir, part_rebuild_cache_file_paths, part_rebuild_disk_cache_stats,
};
use hainbuch_core::drawing::{generate_drawing, render_drawing_svg, DrawingDocument};
use hainbuch_core::fem::FemSolveSnapshot;
use hainbuch_core::job::CancellationToken;
use hainbuch_core::toolbox::{
    din912_thread_length_mm, generate_toolbox_part_document, lookup_din912, lookup_din934,
    ToolboxSpec,
};
use hainbuch_core::{BasePlane, FeatureKind, PartDocument, PlaneRef, RebuildCache};
use hainbuch_sketch::Sketch2D;
use std::path::PathBuf;
use std::time::Instant;

fn purge_key_files(cache_dir: &std::path::Path, key: &str) {
    let (brep_path, mesh_path, meta_path) = part_rebuild_cache_file_paths(cache_dir, key);
    let _ = std::fs::remove_file(&brep_path);
    let _ = std::fs::remove_file(&mesh_path);
    let _ = std::fs::remove_file(&meta_path);
}

#[test]
fn c19c11_futterkoerper_persistent_part_disk_cache_speedup_parity_and_corruption_recovery() {
    let futter_path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../examples/futterkoerper_toplus_mini_65_ap140_10000747.hcad");
    let doc = PartDocument::load_from_file(&futter_path).expect("load futterkoerper .hcad");
    let deflection = 0.35;
    let cache_dir = default_part_rebuild_cache_dir();
    let key = doc
        .part_rebuild_cache_key(deflection)
        .expect("futterkoerper cache key");

    // 1. Ensure genuine cold build by purging any pre-existing cache entry for this key
    purge_key_files(&cache_dir, &key);
    let (brep_path, mesh_path, meta_path) = part_rebuild_cache_file_paths(&cache_dir, &key);
    assert!(!meta_path.exists());

    let t_cold = Instant::now();
    let cold = doc.rebuild(deflection);
    let cold_s = t_cold.elapsed().as_secs_f64();
    assert!(
        !cold.has_errors() && cold.solid.is_some() && !cold.cancelled,
        "futterkoerper cold rebuild must succeed cleanly: {:?}",
        cold.diagnostics
    );
    assert!(
        brep_path.is_file() && mesh_path.is_file() && meta_path.is_file(),
        "cold rebuild must atomically persist .pbrep, .pmesh.gz, and .pmeta.json"
    );

    // 2. Warm standalone rebuild (fresh process / no RebuildCache): must hit disk cache in < 3.0 s
    let hits_before = part_rebuild_disk_cache_stats(&cache_dir).hits;
    let t_warm = Instant::now();
    let warm = doc.rebuild(deflection);
    let warm_s = t_warm.elapsed().as_secs_f64();
    let hits_after = part_rebuild_disk_cache_stats(&cache_dir).hits;
    assert!(
        hits_after > hits_before,
        "warm standalone rebuild must increment PartRebuild disk cache hit counter"
    );
    assert!(
        !warm.has_errors() && warm.solid.is_some() && !warm.cancelled,
        "warm rebuild must succeed cleanly: {:?}",
        warm.diagnostics
    );
    assert!(
        warm_s < 3.0,
        "warm futterkoerper rebuild must finish in < 3.0 s (cold={cold_s:.2}s, warm={warm_s:.3}s)"
    );

    // Exact / < 1e-9 parity across mass_props, threads, knurls, TNP, mesh counts, diagnostics
    assert!(
        (warm.mass_props.volume_mm3 - cold.mass_props.volume_mm3).abs() < 1e-9,
        "volume mismatch: warm={} cold={}",
        warm.mass_props.volume_mm3,
        cold.mass_props.volume_mm3
    );
    assert!(
        (warm.mass_props.surface_area_mm2 - cold.mass_props.surface_area_mm2).abs() < 1e-9,
        "surface area mismatch"
    );
    for axis in 0..3 {
        assert!(
            (warm.mass_props.center_of_mass[axis] - cold.mass_props.center_of_mass[axis]).abs()
                < 1e-9,
            "CoM[{axis}] mismatch"
        );
        assert!(
            (warm.mass_props.bbox_min[axis] - cold.mass_props.bbox_min[axis]).abs() < 1e-9,
            "bbox_min[{axis}] mismatch"
        );
        assert!(
            (warm.mass_props.bbox_max[axis] - cold.mass_props.bbox_max[axis]).abs() < 1e-9,
            "bbox_max[{axis}] mismatch"
        );
    }
    assert!(
        (warm.mass_grams - cold.mass_grams).abs() < 1e-9,
        "mass_grams mismatch"
    );
    assert_eq!(warm.mesh.positions.len(), cold.mesh.positions.len());
    assert_eq!(warm.mesh.indices.len(), cold.mesh.indices.len());
    assert_eq!(warm.mesh.faces.len(), cold.mesh.faces.len());
    assert_eq!(
        warm.authoritative_threads().len(),
        cold.authoritative_threads().len()
    );
    assert_eq!(warm.detected_threads.len(), cold.detected_threads.len());
    for (wt, ct) in warm
        .authoritative_threads()
        .iter()
        .zip(cold.authoritative_threads().iter())
    {
        assert_eq!(wt.designation, ct.designation);
        assert_eq!(wt.is_internal, ct.is_internal);
        assert!((wt.pitch_mm - ct.pitch_mm).abs() < 1e-9);
        assert!((wt.length_mm - ct.length_mm).abs() < 1e-9);
    }
    assert_eq!(warm.detected_knurls.len(), cold.detected_knurls.len());
    assert_eq!(
        warm.tnp_registry.face_id_to_key,
        cold.tnp_registry.face_id_to_key
    );
    assert_eq!(
        warm.tnp_registry.edge_id_to_key,
        cold.tnp_registry.edge_id_to_key
    );
    assert_eq!(
        warm.tnp_registry.face_fingerprints.len(),
        cold.tnp_registry.face_fingerprints.len()
    );
    assert_eq!(warm.diagnostics, cold.diagnostics);
    assert_eq!(warm.resolved_planes.len(), cold.resolved_planes.len());
    assert_eq!(
        warm.solid
            .as_ref()
            .expect("warm solid")
            .canonical_brep_sha256()
            .expect("warm brep sha"),
        cold.solid
            .as_ref()
            .expect("cold solid")
            .canonical_brep_sha256()
            .expect("cold brep sha"),
        "cold and warm PartRebuild disk-cache builds must share bit-exact canonical_brep_sha256"
    );

    // Authoritative in-process tessellation provenance MUST hold on BOTH cold and warm disk-cache builds
    let cold_prov = cold
        .solid
        .as_ref()
        .expect("cold solid")
        .verify_mesh_provenance(&cold.mesh, &cold.mass_props)
        .expect("cold authoritative provenance");
    assert!(
        cold_prov.used_authoritative_provenance,
        "cold PartRebuild build must preserve authoritative tessellation provenance"
    );
    let warm_prov = warm
        .solid
        .as_ref()
        .expect("warm solid")
        .verify_mesh_provenance(&warm.mesh, &warm.mass_props)
        .expect("warm authoritative provenance");
    assert!(
        warm_prov.used_authoritative_provenance,
        "warm PartRebuild disk-cache hit must mint live authoritative tessellation provenance"
    );
    let warm_snap = FemSolveSnapshot::capture(&doc, &warm)
        .expect("FEM snapshot capture on warm disk-cache hit");
    assert!(
        warm_snap.tessellation_provenance().is_some(),
        "FemSolveSnapshot on warm disk-cache hit must carry authoritative tessellation provenance"
    );

    // 3. Warm GUI-open paths (`rebuild_incremental` & `rebuild_incremental_cancellable`) on fresh
    //    `RebuildCache` MUST also hit the disk cache in < 3.0 s AND obey pre-cancellation!
    let mut fresh_inc_cache = RebuildCache::default();
    let t_inc = Instant::now();
    let warm_inc = doc.rebuild_incremental(&mut fresh_inc_cache, deflection);
    let warm_inc_s = t_inc.elapsed().as_secs_f64();
    assert!(!warm_inc.has_errors() && warm_inc.solid.is_some());
    assert!(
        warm_inc_s < 3.0,
        "warm incremental futterkoerper open must finish in < 3.0 s (got {warm_inc_s:.3}s)"
    );
    assert!((warm_inc.mass_props.volume_mm3 - cold.mass_props.volume_mm3).abs() < 1e-9);

    let mut fresh_cancel_cache = RebuildCache::default();
    let pre_cancelled = CancellationToken::new();
    pre_cancelled.cancel();
    let aborted = doc.rebuild_incremental_cancellable(
        &mut fresh_cancel_cache,
        deflection,
        Some(&pre_cancelled),
    );
    assert!(
        aborted.cancelled && aborted.solid.is_none() && aborted.evaluated_features == 0,
        "pre-cancelled token MUST return cancelled=true immediately before disk cache load"
    );

    let live_tok = CancellationToken::new();
    let t_cinc = Instant::now();
    let warm_cinc =
        doc.rebuild_incremental_cancellable(&mut fresh_cancel_cache, deflection, Some(&live_tok));
    let warm_cinc_s = t_cinc.elapsed().as_secs_f64();
    assert!(!warm_cinc.cancelled && !warm_cinc.has_errors() && warm_cinc.solid.is_some());
    assert!(
        warm_cinc_s < 3.0,
        "warm cancellable futterkoerper open must finish in < 3.0 s (got {warm_cinc_s:.3}s)"
    );
    assert!((warm_cinc.mass_props.volume_mm3 - cold.mass_props.volume_mm3).abs() < 1e-9);

    // 4. Parameter mutation on `futterkoerper` deterministically changes cache key
    let mut mutated_futter = doc.clone();
    mutated_futter.set_parameter("C19C11_Probe", "42.5", "mm", "Cache-Invalidierungstest");
    let mutated_key = mutated_futter
        .part_rebuild_cache_key(deflection)
        .expect("mutated futter key");
    assert_ne!(
        mutated_key, key,
        "modifying any parameter MUST invalidate the PartRebuild cache key"
    );

    // 5. Parameter-mutation invalidation + corrupt `.pbrep` / `.pmesh.gz` / `.pmeta.json`
    //    auto-purge & fail-open rebuild recovery on an 11-solid-op parametric multi-bore block
    let mut pdoc = PartDocument::empty("C19C11_CacheRecoveryPart");
    pdoc.set_parameter("H", "20", "mm", "Blockhoehe");
    let mut sk = Sketch2D::new();
    sk.add_rectangle(0.0, 0.0, 80.0, 60.0, false);
    let sk_id = pdoc.push_feature(
        "SkizzeBasis",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    let boss_id = pdoc.push_feature(
        "BasisBlock",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_id,
            depth_mm: 20.0,
            symmetric: false,
            reverse: false,
        },
    );
    pdoc.bind_parameter(boss_id, "depth_mm", "H");
    // 10 through bores (r = 2 mm) -> 11 active solid ops total (disk-cache eligible)
    for row in 0..2 {
        for col in 0..5 {
            let x = -24.0 + (col as f64) * 12.0;
            let y = if row == 0 { -12.0 } else { 12.0 };
            pdoc.push_feature(
                format!("Bohrung_{row}_{col}"),
                FeatureKind::HoleWizard {
                    plane: PlaneRef::new(BasePlane::Top, 0.0),
                    x_mm: x,
                    y_mm: y,
                    diameter_mm: 4.0,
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
        }
    }
    let hole_area = 10.0 * std::f64::consts::PI * 2.0 * 2.0;
    let expected_vol_h20 = (80.0 * 60.0 - hole_area) * 20.0;
    let expected_vol_h35 = (80.0 * 60.0 - hole_area) * 35.0;

    let pkey1 = pdoc.part_rebuild_cache_key(0.25).expect("pkey1");
    purge_key_files(&cache_dir, &pkey1);
    let p_cold = pdoc.rebuild(0.25);
    assert!(!p_cold.has_errors(), "{:?}", p_cold.diagnostics);
    assert!((p_cold.mass_props.volume_mm3 - expected_vol_h20).abs() < 2.0);

    // Parameter edit H = 20 -> 35 must invalidate cache and rebuild exact new volume
    let mut pdoc2 = pdoc.clone();
    pdoc2.set_parameter("H", "35", "mm", "Blockhoehe");
    let pkey2 = pdoc2.part_rebuild_cache_key(0.25).expect("pkey2");
    assert_ne!(pkey1, pkey2);
    purge_key_files(&cache_dir, &pkey2);
    let p_mod = pdoc2.rebuild(0.25);
    assert!(!p_mod.has_errors(), "{:?}", p_mod.diagnostics);
    assert!((p_mod.mass_props.volume_mm3 - expected_vol_h35).abs() < 2.0);
    purge_key_files(&cache_dir, &pkey2);

    // Corrupt `.pbrep`, `.pmesh.gz`, and `.pmeta.json` one by one -> each MUST auto-purge,
    // recover transparently via fresh OCCT rebuild, and re-populate a valid cache entry!
    let (p_brep, p_mesh, p_meta) = part_rebuild_cache_file_paths(&cache_dir, &pkey1);
    assert!(p_brep.is_file() && p_mesh.is_file() && p_meta.is_file());
    for (label, target) in [
        ("corrupt_pbrep", &p_brep),
        ("corrupt_pmesh", &p_mesh),
        ("corrupt_pmeta", &p_meta),
    ] {
        std::fs::write(target, b"CORRUPTED_CACHE_BYTES_19C11").expect("corrupt cache file");
        let misses_before = part_rebuild_disk_cache_stats(&cache_dir).misses;
        let recovered = pdoc.rebuild(0.25);
        let misses_after = part_rebuild_disk_cache_stats(&cache_dir).misses;
        assert!(
            misses_after > misses_before,
            "{label}: corrupt entry must record a cache miss and purge"
        );
        assert!(
            !recovered.has_errors() && recovered.solid.is_some(),
            "{label}: must transparently fall back to fresh OCCT rebuild"
        );
        assert!(
            (recovered.mass_props.volume_mm3 - expected_vol_h20).abs() < 2.0,
            "{label}: recovered volume mismatch: {}",
            recovered.mass_props.volume_mm3
        );
        // Subsequent rebuild must hit the freshly re-populated cache entry cleanly
        let hits_b = part_rebuild_disk_cache_stats(&cache_dir).hits;
        let warm_after = pdoc.rebuild(0.25);
        assert!(part_rebuild_disk_cache_stats(&cache_dir).hits > hits_b);
        assert!((warm_after.mass_props.volume_mm3 - expected_vol_h20).abs() < 2.0);
    }
    purge_key_files(&cache_dir, &pkey1);

    eprintln!(
        "C19C11_PART_CACHE_LAB: PASS futterkoerper_cold={:.2}s warm={:.3}s warm_inc={:.3}s warm_cinc={:.3}s speedup={:.1}x vol={:.3}mm3",
        cold_s,
        warm_s,
        warm_inc_s,
        warm_cinc_s,
        cold_s / warm_s.max(1e-6),
        warm.mass_props.volume_mm3,
    );
}

fn make_base_box_doc(name: &str) -> PartDocument {
    let mut doc = PartDocument::empty(name);
    let mut sk = Sketch2D::new();
    sk.add_rectangle(0.0, 0.0, 40.0, 40.0, false);
    let sk_id = doc.push_feature(
        "SkizzeBasis",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    doc.push_feature(
        "BasisBox",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_id,
            depth_mm: 20.0,
            symmetric: false,
            reverse: false,
        },
    );
    doc
}

#[test]
fn c19c11_air_cut_extrude_cut_and_hole_wizard_fail_closed() {
    let base_vol = 40.0 * 40.0 * 20.0; // 32,000 mm³

    // 1A. NEGATIVE: Sketch ExtrudeCut positioned completely outside the solid (in thin air)
    let mut doc_outside = make_base_box_doc("C19C11_AirCut_Outside");
    let mut sk_air = Sketch2D::new();
    sk_air.add_circle(120.0, 120.0, 5.0, false);
    let sk_air_id = doc_outside.push_feature(
        "SkizzeLuft",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 20.0),
            plane_feature_id: None,
            sketch: sk_air,
        },
    );
    doc_outside.push_feature(
        "SchnittInLuft",
        FeatureKind::ExtrudeCut {
            sketch_id: sk_air_id,
            depth_mm: 15.0,
            through_all: false,
            symmetric: false,
            reverse: true,
        },
    );
    let out_outside = doc_outside.rebuild(0.25);
    assert!(
        out_outside.has_errors(),
        "ExtrudeCut positioned outside box MUST fail closed with error diagnostic"
    );
    assert!(
        out_outside
            .diagnostics
            .iter()
            .any(|d| d.is_error() && d.message.contains("0,00 mm³")),
        "Expected zero-material air-cut diagnostic, got {:?}",
        out_outside.diagnostics
    );
    assert!(
        (out_outside.mass_props.volume_mm3 - base_vol).abs() < 1.0,
        "Original solid volume must remain unchanged on rejected air-cut: got {}",
        out_outside.mass_props.volume_mm3
    );

    // 1B. NEGATIVE: Sketch ExtrudeCut on top face (y=20) reversed UPWARD (+Y) away from box [0..20]
    let mut doc_rev = make_base_box_doc("C19C11_AirCut_ReversedAway");
    let mut sk_top = Sketch2D::new();
    sk_top.add_circle(0.0, 0.0, 5.0, false);
    let sk_top_id = doc_rev.push_feature(
        "SkizzeOben",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 20.0),
            plane_feature_id: None,
            sketch: sk_top,
        },
    );
    doc_rev.push_feature(
        "SchnittFalschherum",
        FeatureKind::ExtrudeCut {
            sketch_id: sk_top_id,
            depth_mm: 10.0,
            through_all: false,
            symmetric: false,
            reverse: false, // +Y from y=20 goes into thin air [20..30]
        },
    );
    let out_rev = doc_rev.rebuild(0.25);
    assert!(
        out_rev.has_errors(),
        "ExtrudeCut directed away from box MUST fail closed with error diagnostic"
    );
    assert!(
        out_rev
            .diagnostics
            .iter()
            .any(|d| d.is_error() && d.message.contains("0,00 mm³")),
        "Expected zero-material air-cut diagnostic, got {:?}",
        out_rev.diagnostics
    );
    assert!((out_rev.mass_props.volume_mm3 - base_vol).abs() < 1.0);

    // 1C. POSITIVE CONTROL: Same sketch cutting INTO the box (reverse: true, [10..20])
    let mut doc_ok = make_base_box_doc("C19C11_ValidCut");
    let mut sk_ok = Sketch2D::new();
    // `add_rectangle(0.0, 0.0, 40.0, 40.0, false)` is centered at (0, 0), spanning [-20..20]^2.
    sk_ok.add_circle(0.0, 0.0, 5.0, false);
    let sk_ok_id = doc_ok.push_feature(
        "SkizzeLoch",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 20.0),
            plane_feature_id: None,
            sketch: sk_ok,
        },
    );
    doc_ok.push_feature(
        "TascheOk",
        FeatureKind::ExtrudeCut {
            sketch_id: sk_ok_id,
            depth_mm: 10.0,
            through_all: false,
            symmetric: false,
            reverse: true,
        },
    );
    let out_ok = doc_ok.rebuild(0.25);
    assert!(
        !out_ok.has_errors(),
        "Valid ExtrudeCut into box must succeed with 0 errors: {:?}",
        out_ok.diagnostics
    );
    let expected_hole_vol = std::f64::consts::PI * 5.0 * 5.0 * 10.0;
    assert!(
        (out_ok.mass_props.volume_mm3 - (base_vol - expected_hole_vol)).abs() < 2.0,
        "Expected exact volume reduction: got {}, expected {}",
        out_ok.mass_props.volume_mm3,
        base_vol - expected_hole_vol
    );

    // 2A. NEGATIVE: HoleWizard positioned in thin air outside box (even with thread_designation!)
    let mut doc_hw_air = make_base_box_doc("C19C11_HoleWizard_Air");
    doc_hw_air.push_feature(
        "BohrungInLuft",
        FeatureKind::HoleWizard {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            x_mm: 150.0,
            y_mm: 150.0,
            diameter_mm: 8.0,
            depth_mm: 15.0,
            through_all: true,
            counterbore_dia_mm: 0.0,
            counterbore_depth_mm: 0.0,
            thread_designation: Some("M8".to_string()),
            countersink_dia_mm: 0.0,
            countersink_angle_deg: 90.0,
            modeled_thread_3d: false,
        },
    );
    let out_hw_air = doc_hw_air.rebuild(0.25);
    assert!(
        out_hw_air.has_errors(),
        "HoleWizard in thin air MUST fail closed with error diagnostic"
    );
    assert!(
        out_hw_air.authoritative_threads().is_empty(),
        "Rejected air-cut HoleWizard MUST NOT emit a phantom authoritative thread"
    );
    assert!((out_hw_air.mass_props.volume_mm3 - base_vol).abs() < 1.0);

    // 2B. POSITIVE CONTROL: HoleWizard inside box
    let mut doc_hw_ok = make_base_box_doc("C19C11_HoleWizard_Ok");
    doc_hw_ok.push_feature(
        "BohrungOk",
        FeatureKind::HoleWizard {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            x_mm: 0.0,
            y_mm: 0.0,
            diameter_mm: 8.0,
            depth_mm: 20.0,
            through_all: true,
            counterbore_dia_mm: 0.0,
            counterbore_depth_mm: 0.0,
            thread_designation: Some("M8".to_string()),
            countersink_dia_mm: 0.0,
            countersink_angle_deg: 90.0,
            modeled_thread_3d: false,
        },
    );
    let out_hw_ok = doc_hw_ok.rebuild(0.25);
    assert!(
        !out_hw_ok.has_errors(),
        "Valid HoleWizard must succeed with 0 errors: {:?}",
        out_hw_ok.diagnostics
    );
    assert_eq!(out_hw_ok.authoritative_threads().len(), 1);
    assert!(out_hw_ok.mass_props.volume_mm3 < base_vol - 500.0);
}

#[test]
fn c19c11_din912_din933_din934_authoritative_threads_and_drawing() {
    let din912_cases: [(u32, f64, f64, f64); 3] = [
        (6, 20.0, 1.0, 20.0),   // 2*6 + 12 = 24 -> min(20) = 20
        (10, 30.0, 1.5, 30.0),  // 2*10 + 12 = 32 -> min(30) = 30
        (12, 50.0, 1.75, 36.0), // 2*12 + 12 = 36 -> partial thread b = 36
    ];

    for (metric_size, length_mm, expected_pitch, expected_b) in din912_cases {
        let dims = lookup_din912(metric_size).expect("din912 dims");
        assert!((din912_thread_length_mm(dims.d, length_mm) - expected_b).abs() < 1e-9);

        let spec = ToolboxSpec::Din912SocketScrew {
            metric_size,
            length_mm,
        };
        let doc = generate_toolbox_part_document(&spec).expect("generate DIN 912 doc");
        let out = doc.rebuild(0.35);
        assert!(
            out.diagnostics.is_empty(),
            "DIN 912 M{metric_size}x{length_mm} must rebuild with 0 diagnostics, got {:?}",
            out.diagnostics
        );
        let solid = out.solid.as_ref().expect("DIN 912 solid");
        let auth = out.authoritative_threads();
        assert_eq!(
            auth.len(),
            1,
            "DIN 912 M{metric_size}x{length_mm} must have 1 authoritative thread"
        );
        let th = auth[0];
        let expected_desig = format!("M{metric_size}");
        assert_eq!(th.designation, expected_desig);
        assert!(th.is_authoritative && th.verified && !th.inferred);
        assert!(!th.is_internal);
        assert!((th.pitch_mm - expected_pitch).abs() < 1e-9);
        assert!((th.length_mm - expected_b).abs() < 1e-9);
        assert!(
            (th.axis_origin[1] - (-length_mm + 0.5 * expected_b)).abs() < 1e-6,
            "DIN 912 thread midpoint Y must lie centered on [-L, -L+b]: got {:?}",
            th.axis_origin
        );

        let cfg = DrawingDocument::for_part(&doc);
        let drw = generate_drawing(
            &doc,
            solid,
            &out.mesh,
            &out.mass_props,
            out.mass_grams,
            &cfg,
        );
        assert!(
            drw.detected_threads
                .iter()
                .any(|t| t.designation == expected_desig && t.is_authoritative && !t.is_internal),
            "Drawing for DIN 912 {expected_desig} must contain authoritative thread"
        );
        let svg = render_drawing_svg(&drw);
        assert!(
            svg.contains(&expected_desig),
            "Drawing SVG for DIN 912 must render thread designation {expected_desig}"
        );
    }

    // DIN 933 M10x30 (Gewinde bis Kopf: b == L == 30.0 mm, P = 1.5 mm, external)
    let din933 = generate_toolbox_part_document(&ToolboxSpec::Din933HexBolt {
        metric_size: 10,
        length_mm: 30.0,
    })
    .expect("generate DIN 933 doc");
    let out933 = din933.rebuild(0.35);
    assert!(
        out933.diagnostics.is_empty(),
        "DIN 933 M10x30 diagnostics: {:?}",
        out933.diagnostics
    );
    let auth933 = out933.authoritative_threads();
    assert_eq!(auth933.len(), 1);
    assert_eq!(auth933[0].designation, "M10");
    assert!(auth933[0].is_authoritative && !auth933[0].is_internal);
    assert!((auth933[0].pitch_mm - 1.5).abs() < 1e-9);
    assert!((auth933[0].length_mm - 30.0).abs() < 1e-9);
    let drw933 = generate_drawing(
        &din933,
        out933.solid.as_ref().expect("DIN 933 solid"),
        &out933.mesh,
        &out933.mass_props,
        out933.mass_grams,
        &DrawingDocument::for_part(&din933),
    );
    assert!(drw933
        .detected_threads
        .iter()
        .any(|t| t.designation == "M10" && t.is_authoritative && !t.is_internal));
    assert!(render_drawing_svg(&drw933).contains("M10"));

    // DIN 934 M10 (through internal thread: b == m == 8.0 mm, P = 1.5 mm, internal)
    let din934 = generate_toolbox_part_document(&ToolboxSpec::Din934HexNut { metric_size: 10 })
        .expect("generate DIN 934 doc");
    let out934 = din934.rebuild(0.35);
    assert!(
        out934.diagnostics.is_empty(),
        "DIN 934 M10 diagnostics: {:?}",
        out934.diagnostics
    );
    let dims934 = lookup_din934(10).expect("din934 M10");
    let auth934 = out934.authoritative_threads();
    assert_eq!(auth934.len(), 1);
    assert_eq!(auth934[0].designation, "M10");
    assert!(auth934[0].is_authoritative && auth934[0].is_internal);
    assert!((auth934[0].pitch_mm - 1.5).abs() < 1e-9);
    assert!((auth934[0].length_mm - dims934.m).abs() < 1e-3);
    let drw934 = generate_drawing(
        &din934,
        out934.solid.as_ref().expect("DIN 934 solid"),
        &out934.mesh,
        &out934.mass_props,
        out934.mass_grams,
        &DrawingDocument::for_part(&din934),
    );
    assert!(drw934
        .detected_threads
        .iter()
        .any(|t| t.designation == "M10" && t.is_authoritative && t.is_internal));
    assert!(render_drawing_svg(&drw934).contains("M10"));
}
