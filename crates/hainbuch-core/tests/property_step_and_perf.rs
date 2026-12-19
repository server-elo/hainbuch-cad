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
