//! Randomized STEP Round-Trip Fuzzing & Performance Benchmark Gates (`hainbuch-core`).
//!
//! Verifies:
//! 1. 12 randomized parametric parts survive STEP export -> STEP import round-trip with
//!    `< 0.5%` volume deviation, `< 0.05 mm` bounding-box fidelity, and valid OCCT B-Rep audit.
//! 2. Performance benchmark gates for full rebuild, incremental `RebuildCache`, and
//!    48-instance SHA-256 cached Lightweight Assembly builds.

use hainbuch_core::assembly::AssemblyDocument;
use hainbuch_core::toolbox::{generate_toolbox_part_document, ToolboxSpec};
use hainbuch_core::{BasePlane, FeatureKind, PartDocument, PlaneRef, RebuildCache};
use hainbuch_kernel::BrepSolid;
use hainbuch_sketch::Sketch2D;
use std::time::Instant;

struct XorShift64(u64);
impl XorShift64 {
    fn next_u64(&mut self) -> u64 {
        let mut x = self.0;
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        self.0 = x;
        x
    }
    fn range(&mut self, lo: f64, hi: f64) -> f64 {
        lo + ((self.next_u64() as f64) / (u64::MAX as f64)) * (hi - lo)
    }
}

#[test]
fn property_randomized_step_roundtrip_preserves_exact_volume_and_bbox() {
    let mut rng = XorShift64(0xC0DE_57E9_2026_1219);
    let step_path = std::env::temp_dir().join(format!(
        "hainbuch_v52_prop_step_roundtrip_{}.step",
        std::process::id()
    ));

    for case in 0..12 {
        let w = rng.range(25.0, 120.0);
        let d = rng.range(25.0, 120.0);
        let h = rng.range(10.0, 60.0);
        let hole_dia = rng.range(4.0, (w.min(d) * 0.35).max(5.0));

        let mut doc = PartDocument::empty(format!("StepFuzz_{case}"));
        let mut sk = Sketch2D::new();
        sk.add_constrained_rect(-0.5 * w, -0.5 * d, w, d);
        let sk_id = doc.push_feature(
            "Skizze",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        doc.push_feature(
            "Block",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_id,
                depth_mm: h,
                symmetric: false,
                reverse: false,
            },
        );
        doc.push_feature(
            "Zentralbohrung",
            FeatureKind::HoleWizard {
                plane: PlaneRef::new(BasePlane::Top, h),
                x_mm: 0.0,
                y_mm: 0.0,
                diameter_mm: hole_dia,
                depth_mm: h,
                through_all: true,
                counterbore_dia_mm: 0.0,
                counterbore_depth_mm: 0.0,
                countersink_dia_mm: 0.0,
                countersink_angle_deg: 90.0,
                thread_designation: None,
                modeled_thread_3d: false,
            },
        );

        let out = doc.rebuild(0.3);
        assert!(
            !out.has_errors(),
            "case {case} rebuild failed: {:?}",
            out.diagnostics
        );
        let solid = out.solid.as_ref().expect("solid");
        let orig_mp = out.mass_props;

        solid.export_step(&step_path).expect("export step");
        let reimported = BrepSolid::import_step(&step_path).expect("reimport step");
        let imp_mp = reimported.mass_properties();
        let audit = reimported.validate_geometry_report();
        assert!(audit.is_valid, "case {case} reimported STEP invalid");

        let vol_err = (imp_mp.volume_mm3 - orig_mp.volume_mm3).abs() / orig_mp.volume_mm3.max(1e-6);
        assert!(
            vol_err < 0.005,
            "case {case}: STEP roundtrip volume error {:.4}% (orig={}, imp={})",
            vol_err * 100.0,
            orig_mp.volume_mm3,
            imp_mp.volume_mm3
        );
        for axis in 0..3 {
            assert!(
                (imp_mp.bbox_min[axis] - orig_mp.bbox_min[axis]).abs() < 0.05
                    && (imp_mp.bbox_max[axis] - orig_mp.bbox_max[axis]).abs() < 0.05,
                "case {case}: STEP bbox drift on axis {axis}"
            );
        }
    }
    let _ = std::fs::remove_file(&step_path);
}

#[test]
fn perf_benchmark_gates_rebuild_incremental_cache_and_48_fastener_assembly() {
    // 1. Sample Spannflansch DN110 full rebuild + incremental cache hit
    let doc = PartDocument::sample_hainbuch_flange();
    let mut cache = RebuildCache::default();
    let t0 = Instant::now();
    let out1 = doc.rebuild_incremental(&mut cache, 0.25);
    let cold_ms = t0.elapsed().as_secs_f64() * 1000.0;
    assert!(!out1.has_errors());
    assert!(
        cold_ms < 5000.0,
        "Spannflansch cold rebuild too slow: {cold_ms:.1} ms"
    );

    let t1 = Instant::now();
    let out2 = doc.rebuild_incremental(&mut cache, 0.25);
    let warm_ms = t1.elapsed().as_secs_f64() * 1000.0;
    assert_eq!(out2.reused_features, doc.features.len());
    assert!(
        warm_ms < cold_ms.max(100.0),
        "Warm cache rebuild ({warm_ms:.1} ms) should beat cold rebuild ({cold_ms:.1} ms)"
    );

    // 2. 48x identical DIN 912 M8x25 bolts via SHA-256 content-addressable cache
    let mut asm = AssemblyDocument::empty("PerfGate_48Bolts");
    let bolt_doc = generate_toolbox_part_document(&ToolboxSpec::Din912SocketScrew {
        metric_size: 8,
        length_mm: 25.0,
    })
    .expect("DIN 912");
    for i in 0..48 {
        let ang = 2.0 * std::f64::consts::PI * (i as f64) / 48.0;
        asm.add_part_component(
            format!("M8_{}", i + 1),
            "DIN912-M8x25",
            bolt_doc.clone(),
            [120.0 * ang.cos(), 0.0, 120.0 * ang.sin()],
            [0.0, 0.0, 0.0],
            false,
            [0.65, 0.68, 0.72],
        );
    }
    let t_asm = Instant::now();
    let lw = asm.build_lightweight(0.35);
    let asm_ms = t_asm.elapsed().as_secs_f64() * 1000.0;
    assert_eq!(lw.instances.len(), 48);
    assert_eq!(lw.unique_mesh_keys, 1);
    assert!(
        asm_ms < 4000.0,
        "48-bolt lightweight cached build too slow: {asm_ms:.1} ms"
    );
}

#[test]
fn perf_v17_5_reproducible_benchmark_suite_1000_parts_sketch_cmm_and_rss() {
    use hainbuch_core::cache::cache_stats;
    use hainbuch_core::metrology::{inspect_cmm_point_cloud_with_options, CmmAlignmentMode};
    use hainbuch_sketch::SketchConstraint;

    let rss_start = cache_stats().process_rss_bytes.unwrap_or(0);

    // 1. Single-part flange cold vs warm incremental rebuild
    let flange = PartDocument::sample_hainbuch_flange();
    let mut cache = RebuildCache::default();
    let t0 = Instant::now();
    let out_cold = flange.rebuild_incremental(&mut cache, 0.25);
    let flange_cold_ms = t0.elapsed().as_secs_f64() * 1000.0;
    assert!(!out_cold.has_errors());

    let t1 = Instant::now();
    let out_warm = flange.rebuild_incremental(&mut cache, 0.25);
    let flange_warm_ms = t1.elapsed().as_secs_f64() * 1000.0;
    assert_eq!(out_warm.reused_features, flange.features.len());

    // 2. Complex Hainbuch workholding chuck body rebuild + tessellation
    let t2 = Instant::now();
    let toplus = hainbuch_core::workholding::build_workholding_part_document(
        &hainbuch_core::workholding::WorkholdingCandidateParams {
            candidate_id: "BENCH_TOPLUS_65".into(),
            outer_diameter_mm: 92.0,
            body_length_mm: 52.0,
            bore_diameter_mm: 42.0,
            wedge_angle_deg: 15.0,
            axial_draw_force_kn: 40.0,
            overhang_mm: 44.0,
            bolt_circle_dia_mm: 68.0,
            bolt_circle_hole_count: 6,
            bolt_hole_dia_mm: 8.4,
        },
        hainbuch_core::MaterialKind::AlloySteel42CrMo4,
    );
    let toplus_out = toplus.rebuild(0.2);
    let toplus_ms = t2.elapsed().as_secs_f64() * 1000.0;
    assert!(!toplus_out.has_errors());
    let toplus_tris = toplus_out.mesh.indices.len() / 3;
    let toplus_faces = toplus_out.mesh.faces.len();

    // 3. 1,000-instance assembly build + SHA-256 content-addressable deduplication + live OS RSS
    let mut asm_1000 = AssemblyDocument::empty("Benchmark_1000_Fasteners");
    let bolt_doc = generate_toolbox_part_document(&ToolboxSpec::Din912SocketScrew {
        metric_size: 8,
        length_mm: 25.0,
    })
    .expect("DIN 912 M8x25");
    for i in 0..1000 {
        let row = (i / 25) as f64;
        let col = (i % 25) as f64;
        asm_1000.add_part_component(
            format!("M8_{:04}", i + 1),
            "DIN912-M8x25",
            bolt_doc.clone(),
            [col * 20.0, 0.0, row * 20.0],
            [0.0, 0.0, 0.0],
            i == 0,
            [0.65, 0.68, 0.72],
        );
    }
    let rss_before_1000 = cache_stats().process_rss_bytes.unwrap_or(0);
    let t3 = Instant::now();
    let lw_1000 = asm_1000.build_lightweight(0.35);
    let asm_1000_ms = t3.elapsed().as_secs_f64() * 1000.0;
    let stats_after_1000 = cache_stats();
    let rss_after_1000 = stats_after_1000.process_rss_bytes.unwrap_or(0);
    assert_eq!(lw_1000.instances.len(), 1000);
    assert_eq!(lw_1000.unique_mesh_keys, 1);
    assert!(lw_1000.missing_components.is_empty());
    assert!(
        asm_1000_ms < 15_000.0,
        "1,000-instance lightweight assembly build exceeded 15s budget: {asm_1000_ms:.1} ms"
    );

    // 4. 1,000 CMM BVH spatial nearest-surface queries on TOPlus chuck mesh
    let step_idx = (toplus_out.mesh.positions.len() / 1000).max(1);
    let cmm_pts: Vec<[f64; 3]> = toplus_out
        .mesh
        .positions
        .iter()
        .step_by(step_idx)
        .take(1000)
        .map(|p| [f64::from(p[0]), f64::from(p[1]), f64::from(p[2])])
        .collect();
    let t4 = Instant::now();
    let cmm_rep = inspect_cmm_point_cloud_with_options(
        &toplus_out.mesh,
        &cmm_pts,
        0.05,
        &CmmAlignmentMode::FixedNominal,
        0,
        2.0,
    );
    let cmm_ms = t4.elapsed().as_secs_f64() * 1000.0;
    let cmm_us_per_pt = (cmm_ms * 1000.0) / (cmm_pts.len().max(1) as f64);
    assert_eq!(cmm_rep.point_count, cmm_pts.len());

    // 5. Large 2D Sketch benchmark: 50 constrained chains (~150 entities, 150 constraints)
    let mut big_sk = Sketch2D::new();
    let mut prev = big_sk.add_point(0.0, 0.0, true);
    let mut cid = 1u32;
    for k in 1..=75 {
        let p = big_sk.add_point((k as f64) * 12.0 + 0.3, 0.25 * ((k % 3) as f64), false);
        big_sk.add_line(prev, p, false);
        big_sk.add_constraint(SketchConstraint::Horizontal {
            id: cid,
            a: prev,
            b: p,
        });
        cid += 1;
        big_sk.add_constraint(SketchConstraint::Distance {
            id: cid,
            a: prev,
            b: p,
            value: 12.0,
        });
        cid += 1;
        prev = p;
    }
    let t5 = Instant::now();
    let sk_rep = big_sk.solve();
    let sk_ms = t5.elapsed().as_secs_f64() * 1000.0;
    assert!(sk_rep.max_residual < 1e-6);
    assert!(sk_rep.branch_preserved);
    assert!(
        sk_ms < 2500.0,
        "150-constraint sketch solve too slow: {sk_ms:.1} ms"
    );

    let rss_delta_mb = (rss_after_1000.saturating_sub(rss_before_1000)) as f64 / (1024.0 * 1024.0);
    let rss_total_mb = rss_after_1000 as f64 / (1024.0 * 1024.0);
    let rss_start_mb = rss_start as f64 / (1024.0 * 1024.0);
    let occt_mb = stats_after_1000.native_occt_bytes as f64 / (1024.0 * 1024.0);
    println!(
        "=== HAINBUCH CAD V17.5 BENCHMARK RESULTS ===\n\
         Flange cold rebuild:       {flange_cold_ms:.2} ms\n\
         Flange warm cache rebuild: {flange_warm_ms:.3} ms\n\
         TOPlus mini 65 rebuild:    {toplus_ms:.2} ms ({toplus_faces} faces, {toplus_tris} tris)\n\
         1,000-instance assembly:   {asm_1000_ms:.2} ms (unique_mesh_keys={}, mass={:.1} g)\n\
         CMM BVH ({} pts):          {cmm_ms:.2} ms ({cmm_us_per_pt:.1} us/pt)\n\
         2D Sketch ({} ents / {} c): {sk_ms:.2} ms (res={:.2e}, iters={})\n\
         OS RSS start/after/delta:  {rss_start_mb:.1} / {rss_total_mb:.1} / +{rss_delta_mb:.2} MiB (native OCCT cache: {occt_mb:.2} MiB)",
        lw_1000.unique_mesh_keys,
        lw_1000.total_mass_grams,
        cmm_pts.len(),
        big_sk.entities.len(),
        big_sk.constraints.len(),
        sk_rep.max_residual,
        sk_rep.iterations,
    );
}
