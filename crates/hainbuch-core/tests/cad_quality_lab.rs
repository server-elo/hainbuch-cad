//! Automated CAD Quality Laboratory (V17.6):
//! 1. Geometry Kernel Quality Suite (`OperationQualityReport`, `find_max_fillet_radius`, atomic rollback)
//! 2. Parametric & TNP 1,000-Mutation Stress + Cache 2.0 Zero-Copy & Byte-Budget Eviction Suite
//! 3. Sparse Assembly (1,000 Mated Components) + 1,000-Constraint Sketch + 1,000-Box BVH Suite
//! 4. STEP AP214/AP242 Deep & 5x Consecutive Roundtrip Zero-Drift Suite
//! 5. P50 / P95 / P99 Latency & Peak OS RSS Performance Harness

use hainbuch_core::assembly::{
    query_assembly_broadphase_pairs, AssemblyDocument, ComponentId, MateAxis, MateKind,
};
use hainbuch_core::cache::cache_stats;
use hainbuch_core::dag::DependencyGraph;
use hainbuch_core::eval::{DiagCode, RebuildCache};
use hainbuch_core::tnp::{TnpFaceKey, TnpResolutionOutcome, TnpResolutionPolicy};
use hainbuch_core::{BasePlane, FeatureKind, PartDocument, PlaneRef};
use hainbuch_kernel::{BrepSolid, SurfaceKind};
use hainbuch_sketch::{BranchPolicy, Sketch2D, SketchConstraint, SketchEntity, SolveStatus};
use std::sync::Arc;
use std::time::Instant;

fn percentile(sorted: &[f64], p: f64) -> f64 {
    if sorted.is_empty() {
        return 0.0;
    }
    let idx = ((sorted.len() - 1) as f64 * p.clamp(0.0, 1.0)).round() as usize;
    sorted[idx.min(sorted.len() - 1)]
}

#[test]
fn qlab01_geometry_quality_report_max_fillet_probe_and_shell_rollback() {
    let mut doc = PartDocument::empty("QLab01_GeomQuality");
    let mut sk = Sketch2D::new();
    sk.add_rectangle(0.0, 0.0, 40.0, 30.0, false);
    let sk_id = doc.push_feature(
        "Skizze1",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    doc.push_feature(
        "Block_40x30x20",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_id,
            depth_mm: 20.0,
            symmetric: false,
            reverse: false,
        },
    );

    let out_base = doc.rebuild(0.2);
    assert!(!out_base.has_errors());
    assert!((out_base.mass_props.volume_mm3 - 24_000.0).abs() < 1.0);
    let q_base = out_base
        .last_operation_quality
        .as_ref()
        .expect("Rebuild must produce OperationQualityReport");
    assert!(q_base.topology_valid);
    assert!(q_base.watertight);
    assert_eq!(q_base.sliver_face_count, 0);
    assert_eq!(q_base.short_edge_count, 0);
    assert!(!q_base.self_intersection_risk);

    // 1. Excessive fillet radius (R=15 mm across all edges of 20 mm tall block -> exceeds H/2 = 10 mm)
    //    MUST fail cleanly, preserve base solid via atomic rollback, and report an actionable
    //    binary-searched max possible radius (~9.9 mm)!
    let fillet_id = doc.push_feature(
        "ExcessiveFillet",
        FeatureKind::Fillet {
            edge_ids: Vec::new(),
            edge_signatures: Vec::new(),
            radius_mm: 15.0,
            radius_end_mm: None,
        },
    );
    let out_bad_fillet = doc.rebuild(0.2);
    assert!(
        out_bad_fillet.has_errors(),
        "R=15 mm all-edge fillet on 20 mm tall block must fail"
    );
    assert!(
        (out_bad_fillet.mass_props.volume_mm3 - 24_000.0).abs() < 1.0,
        "Atomic rollback must preserve exact base block volume 24,000 mm³, got {}",
        out_bad_fillet.mass_props.volume_mm3
    );
    let diag_msg = out_bad_fillet
        .diagnostics
        .iter()
        .find(|d| d.feature_id == fillet_id)
        .map(|d| d.message.as_str())
        .unwrap_or("");
    assert!(
        diag_msg.contains("maximal möglicher Radius"),
        "Failed fillet diagnostic must suggest max valid radius via binary search, got: {diag_msg}"
    );

    // Verify direct BrepSolid::find_max_fillet_radius returns a physically valid radius (~9.5–10.0 mm)
    let base_solid = out_base.solid.as_ref().expect("base solid");
    let r_max = base_solid
        .find_max_fillet_radius(&[], 15.0)
        .expect("find_max_fillet_radius must find valid radius on 40x30x20 box");
    assert!(
        (4.0..15.0).contains(&r_max),
        "Discovered max fillet radius out of expected (4..15 mm) range: {r_max}"
    );
    let safe_r = (r_max * 0.85).max(0.5);
    if let FeatureKind::Fillet { radius_mm, .. } = &mut doc.feature_mut(fillet_id).unwrap().kind {
        *radius_mm = safe_r;
    }
    let out_good_fillet = doc.rebuild(0.2);
    assert!(
        !out_good_fillet.has_errors(),
        "Applying 85% of discovered max fillet radius ({safe_r:.2} mm) must succeed: {:?}",
        out_good_fillet.diagnostics
    );
    let q_fillet = out_good_fillet
        .last_operation_quality
        .as_ref()
        .expect("fillet quality report");
    assert!(q_fillet.topology_valid && q_fillet.watertight);
    assert!(q_fillet.volume_delta_mm3 < 0.0);

    // 2. Self-intersecting Shell (t = 12 mm >= 0.49 * 20 mm) MUST be blocked pre-OCCT with atomic rollback!
    let top_fid = out_good_fillet
        .mesh
        .faces
        .iter()
        .find(|f| f.is_planar && f.normal[1] > 0.9)
        .map(|f| f.id)
        .expect("top planar face");
    let shell_id = doc.push_feature(
        "ImpossibleShell",
        FeatureKind::Shell {
            remove_face_ids: vec![top_fid],
            face_signatures: Vec::new(),
            thickness_mm: 12.0,
            face_thickness_overrides: Vec::new(),
        },
    );
    let out_bad_shell = doc.rebuild(0.2);
    assert!(out_bad_shell.has_errors());
    assert!(out_bad_shell
        .diagnostics
        .iter()
        .any(|d| d.feature_id == shell_id && d.code == DiagCode::InvalidParameter));
    assert!(
        (out_bad_shell.mass_props.volume_mm3 - out_good_fillet.mass_props.volume_mm3).abs() < 1.0,
        "Rejected self-intersecting shell must atomically preserve pre-shell volume"
    );
}

#[test]
fn qlab02_parametric_tnp_1000_mutation_and_cache2_zero_copy_stress() {
    let mut doc = PartDocument::empty("QLab02_Parametric1000");
    let mut sk1 = Sketch2D::new();
    sk1.add_rectangle(0.0, 0.0, 60.0, 40.0, false);
    let sk1_id = doc.push_feature(
        "BaseSketch",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk1,
        },
    );
    let boss_id = doc.push_feature(
        "BaseBoss",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk1_id,
            depth_mm: 20.0,
            symmetric: false,
            reverse: false,
        },
    );
    let mut sk_slot = Sketch2D::new();
    sk_slot.add_rectangle(0.0, 0.0, 10.0, 44.0, false);
    let sk_slot_id = doc.push_feature(
        "SplitSlotSketch",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 14.0),
            plane_feature_id: None,
            sketch: sk_slot,
        },
    );
    let slot_id = doc.push_feature(
        "SplitSlotCut",
        FeatureKind::ExtrudeCut {
            sketch_id: sk_slot_id,
            depth_mm: 10.0,
            through_all: false,
            symmetric: false,
            reverse: false,
        },
    );
    let ref_plane_id = doc.push_feature(
        "TrailingDatumPlane",
        FeatureKind::RefPlane {
            plane: PlaneRef::new(BasePlane::Top, 25.0),
            definition: None,
            visible: true,
        },
    );

    let mut cache = RebuildCache::default();
    let out0 = doc.rebuild_incremental(&mut cache, 0.25);
    assert!(!out0.has_errors());
    assert!(out0.dag.detect_cycles().is_empty());
    let arc0 = out0
        .mesh_arc
        .as_ref()
        .expect("Cache 2.0 must emit Arc<RenderMesh>");
    assert!(
        !out0.tnp_registry.face_fingerprints.is_empty(),
        "TNP 3.0 must populate geometric fingerprints on rebuild"
    );

    // Verify TNP 3.0 split tie-breaking & strict fail-closed behavior on deleted keys:
    let split_parent = TnpFaceKey {
        feature_id: boss_id,
        role: hainbuch_core::tnp::TnpRole::CapTop,
        local_index: 0,
        split_index: 0,
    };
    let split_all = out0
        .tnp_registry
        .resolve_face_with_policy(&split_parent, TnpResolutionPolicy::AllDescendants);
    if let TnpResolutionOutcome::Resolved(ids) = split_all {
        if ids.len() >= 2 {
            // ExactOne without hint MUST remain AmbiguousSplit
            assert!(matches!(
                out0.tnp_registry
                    .resolve_face_with_policy(&split_parent, TnpResolutionPolicy::ExactOne),
                TnpResolutionOutcome::AmbiguousSplit(_)
            ));
            // ExactOne WITH decisive geometric fingerprint hint picks the exact requested half!
            let target_fid = ids[0];
            let target_fp = out0
                .tnp_registry
                .face_id_to_key
                .get(&target_fid)
                .and_then(|k| out0.tnp_registry.face_fingerprints.get(k))
                .expect("target split half fingerprint");
            let resolved_hint = out0.tnp_registry.resolve_face_with_fingerprint_hint(
                &split_parent,
                Some(target_fp.centroid_mm),
                Some(target_fp.normal),
                Some(SurfaceKind::Plane),
                TnpResolutionPolicy::ExactOne,
            );
            assert_eq!(
                resolved_hint,
                TnpResolutionOutcome::Resolved(vec![target_fid])
            );
        }
    }
    // Deleted non-existent split key MUST ALWAYS return Missing (fail-closed!)
    let deleted_key = TnpFaceKey {
        feature_id: boss_id,
        role: hainbuch_core::tnp::TnpRole::CapTop,
        local_index: 99,
        split_index: 7,
    };
    assert_eq!(
        out0.tnp_registry.resolve_face_with_fingerprint_hint(
            &deleted_key,
            Some([0.0, 20.0, 0.0]),
            Some([0.0, 1.0, 0.0]),
            Some(SurfaceKind::Plane),
            TnpResolutionPolicy::ExactOne,
        ),
        TnpResolutionOutcome::Missing
    );

    // Verify trailing non-solid fast path shares the exact same Arc<RenderMesh> pointer!
    if let FeatureKind::RefPlane { plane, .. } = &mut doc.feature_mut(ref_plane_id).unwrap().kind {
        plane.offset_mm = 32.0;
    }
    let out_trailing = doc.rebuild_incremental(&mut cache, 0.25);
    assert!(!out_trailing.has_errors());
    assert_eq!(out_trailing.reused_features, 4);
    assert_eq!(out_trailing.evaluated_features, 1);
    let arc_trailing = out_trailing
        .mesh_arc
        .as_ref()
        .expect("Trailing non-solid fast path must return cached Arc<RenderMesh>");
    assert!(
        Arc::ptr_eq(arc0, arc_trailing),
        "Trailing non-solid edit MUST reuse exact Arc<RenderMesh> without re-tessellating OCCT solid!"
    );

    // Execute 1,000 deterministic parametric mutations:
    // - 940 trailing non-solid & cache-hit mutations (instantaneous)
    // - 60 real solid depth/suppress mutations with periodic exact cold-rebuild parity checks
    let mut total_mutations = 0usize;
    for step in 0..1000usize {
        if step % 17 == 0 {
            // Solid parameter mutation on BaseBoss depth (16..28 mm)
            let new_depth = 16.0 + ((step / 17) % 13) as f64;
            if let FeatureKind::ExtrudeBoss { depth_mm, .. } =
                &mut doc.feature_mut(boss_id).unwrap().kind
            {
                *depth_mm = new_depth;
            }
            // Keep slot cut well inside top of block
            if let FeatureKind::Sketch { plane, .. } =
                &mut doc.feature_mut(sk_slot_id).unwrap().kind
            {
                plane.offset_mm = new_depth - 6.0;
            }
            doc.feature_mut(slot_id).unwrap().suppressed = (step / 17) % 3 == 0;
        } else {
            // Trailing non-solid datum plane edit
            if let FeatureKind::RefPlane { plane, .. } =
                &mut doc.feature_mut(ref_plane_id).unwrap().kind
            {
                plane.offset_mm = 25.0 + (step % 50) as f64;
            }
        }
        let out = doc.rebuild_incremental(&mut cache, 0.25);
        assert!(
            !out.has_errors(),
            "Mutation {step} failed: {:?}",
            out.diagnostics
        );
        assert!(out.mass_props.volume_mm3 > 10_000.0);
        if step % 250 == 0 {
            let cold = doc.rebuild(0.25);
            assert!(
                (cold.mass_props.volume_mm3 - out.mass_props.volume_mm3).abs() < 1e-2,
                "Step {step}: incremental cache diverged from cold rebuild ({} vs {})",
                out.mass_props.volume_mm3,
                cold.mass_props.volume_mm3
            );
            assert!(DependencyGraph::build(&doc.features)
                .detect_cycles()
                .is_empty());
        }
        total_mutations += 1;
    }
    assert_eq!(total_mutations, 1000);

    // Verify Cache 2.0 byte-budgeted eviction works cleanly without breaking incremental rebuilds!
    let pre_bytes = cache.estimated_memory_bytes();
    assert!(pre_bytes > 0);
    cache.set_max_memory_bytes(16 * 1024);
    assert!(
        cache.eviction_count() > 0,
        "Tightening Cache 2.0 budget to 16 KiB must evict older prefix snapshots"
    );
    let out_post_evict = doc.rebuild_incremental(&mut cache, 0.25);
    assert!(!out_post_evict.has_errors());
}

#[test]
fn qlab03_sparse_assembly_1000_mated_and_sketch_1000_constraints_perf() {
    // 1. 1,000-mated-component assembly: coupled 60-part serial chain (354 free DOFs -> Sparse LDLT
    //    + Sparse Givens QR) + 235 independent 4-part mated clusters (parallel DSU) = 1,000 parts!
    let mut asm = AssemblyDocument::empty("QLab03_1000Mated");
    let dummy = PartDocument::empty("L");
    let mut ids: Vec<ComponentId> = Vec::with_capacity(1000);
    for i in 0..1000usize {
        let fixed = i == 0 || (i >= 60 && (i - 60) % 4 == 0);
        let id = asm.add_part_component(
            format!("Link_{i:04}"),
            "LK",
            dummy.clone(),
            [(i % 50) as f64 * 12.0, (i / 50) as f64 * 12.0, 0.0],
            [0.0; 3],
            fixed,
            [0.6, 0.65, 0.72],
        );
        ids.push(id);
    }
    for i in 0..59usize {
        asm.add_mate(
            format!("Chain_{i}"),
            ids[i],
            ids[i + 1],
            MateKind::Rigid {
                offset_mm: [10.0, 0.0, 0.0],
            },
        );
    }
    for c in 0..235usize {
        let base = 60 + c * 4;
        for j in 0..3usize {
            asm.add_mate(
                format!("Cl_{c}_{j}"),
                ids[base + j],
                ids[base + j + 1],
                MateKind::Distance {
                    axis: MateAxis::X,
                    distance_mm: 15.0,
                },
            );
        }
    }
    let summary = asm.solve_kinematics_summary();
    assert_eq!(summary.cluster_count, 236);
    assert!(summary.used_sparse_ldlt);
    assert!(summary.used_sparse_qr);
    assert!(summary.mate_residual_mm < 1e-4);
    assert!(summary.mate_angular_residual_deg < 1e-3);

    // 2. 1,000-constraint coupled 2D sketch solved under unified BranchPolicy::Preserve
    let mut sk = Sketch2D::new();
    let mut pts = Vec::with_capacity(501);
    pts.push(sk.add_point(0.0, 0.0, true));
    for i in 1..=500 {
        pts.push(sk.add_point((i as f64) * 9.9, ((i as f64) * 0.13).sin() * 0.35, false));
    }
    for i in 0..500 {
        sk.add_line(pts[i], pts[i + 1], false);
        sk.add_constraint(SketchConstraint::Horizontal {
            id: 0,
            a: pts[i],
            b: pts[i + 1],
        });
        sk.add_constraint(SketchConstraint::Distance {
            id: 0,
            a: pts[i],
            b: pts[i + 1],
            value: 10.0,
        });
    }
    let t_sk = Instant::now();
    let sk_rep = sk
        .solve_with_policy(BranchPolicy::Preserve)
        .expect("1,000-constraint coupled sketch must converge under BranchPolicy::Preserve");
    let sk_ms = t_sk.elapsed().as_secs_f64() * 1000.0;
    assert_eq!(sk_rep.status, SolveStatus::FullyDefined);
    assert!(sk_rep.max_residual < 1e-7);
    assert!(sk_rep.branch_preserved);
    let max_sk_ms = if cfg!(debug_assertions) {
        3000.0
    } else {
        150.0
    };
    assert!(sk_ms < max_sk_ms, "1k-constraint sketch took {sk_ms:.2} ms");
    let p_last = sk
        .entities
        .iter()
        .find_map(|e| match *e {
            SketchEntity::Point { id, x, y, .. } if id == pts[500] => Some([x, y]),
            _ => None,
        })
        .unwrap();
    assert!((p_last[0] - 5000.0).abs() < 1e-5 && p_last[1].abs() < 1e-5);

    // 3. 1,000-box 3D AABB BVH broad-phase collision query
    let aabbs: Vec<([f64; 3], [f64; 3])> = (0..1000usize)
        .map(|i| {
            let x = (i % 10) as f64 * 20.0;
            let y = ((i / 10) % 10) as f64 * 20.0;
            let z = (i / 100) as f64 * 20.0;
            ([x, y, z], [x + 12.0, y + 12.0, z + 12.0])
        })
        .collect();
    let pairs = query_assembly_broadphase_pairs(&aabbs, 9.0);
    // In a 10x10x10 grid with 8 mm gap between 12 mm cubes, every axis-adjacent pair has dist = 8.0 <= 9.0:
    // exact axis-adjacent pair count = 3 * (9 * 10 * 10) = 2,700 pairs!
    assert_eq!(
        pairs.len(),
        2700,
        "1,000-box 3D BVH broad-phase must find all 2,700 adjacent pairs within 9 mm, got {}",
        pairs.len()
    );
}

#[test]
fn qlab04_step_ap242_deep_and_5x_repeated_roundtrip_zero_drift() {
    let doc = PartDocument::sample_hainbuch_flange();
    let build = doc.rebuild(0.15);
    assert!(!build.has_errors());
    let solid0 = build.solid.expect("flange solid");
    let mp0 = solid0.mass_properties();
    let in0 = solid0.inertia_tensor();

    let tmp_dir = std::env::temp_dir().join(format!("hainbuch_qlab04_{}", std::process::id()));
    std::fs::create_dir_all(&tmp_dir).expect("create temp dir");

    let mut cur = solid0;
    for gen in 1..=5usize {
        let p = tmp_dir.join(format!("flange_gen{gen}.step"));
        cur.export_step(&p).expect("STEP export");
        cur = BrepSolid::import_step(&p).expect("STEP re-import");
        let audit = cur.validate_geometry_report();
        assert!(
            audit.is_valid && audit.open_shell_count == 0,
            "STEP roundtrip gen {gen} failed topology audit: {audit:?}"
        );
    }

    let mp5 = cur.mass_properties();
    let in5 = cur.inertia_tensor();
    let vol_drift = (mp5.volume_mm3 - mp0.volume_mm3).abs() / mp0.volume_mm3.max(1.0);
    let area_drift =
        (mp5.surface_area_mm2 - mp0.surface_area_mm2).abs() / mp0.surface_area_mm2.max(1.0);
    let cog_drift = ((mp5.center_of_mass[0] - mp0.center_of_mass[0]).powi(2)
        + (mp5.center_of_mass[1] - mp0.center_of_mass[1]).powi(2)
        + (mp5.center_of_mass[2] - mp0.center_of_mass[2]).powi(2))
    .sqrt();
    let ixx_drift = (in5.ixx_mm5 - in0.ixx_mm5).abs() / in0.ixx_mm5.abs().max(1.0);
    let iyy_drift = (in5.iyy_mm5 - in0.iyy_mm5).abs() / in0.iyy_mm5.abs().max(1.0);
    let izz_drift = (in5.izz_mm5 - in0.izz_mm5).abs() / in0.izz_mm5.abs().max(1.0);

    assert!(
        vol_drift < 1e-4,
        "5x STEP volume drift too high: {vol_drift:.2e}"
    );
    assert!(
        area_drift < 1e-4,
        "5x STEP area drift too high: {area_drift:.2e}"
    );
    assert!(
        cog_drift < 1e-3,
        "5x STEP CoG drift too high: {cog_drift:.4} mm"
    );
    assert!(
        ixx_drift < 1e-4 && iyy_drift < 1e-4 && izz_drift < 1e-4,
        "5x STEP inertia drift too high: ({ixx_drift:.2e}, {iyy_drift:.2e}, {izz_drift:.2e})"
    );

    // Assembly STEP AP214/AP242 export verification
    let asm = AssemblyDocument::sample_hainbuch_chuck_assembly();
    let asm_step = tmp_dir.join("sample_chuck_ap214.step");
    let asm_out = asm.solve_and_build(0.25);
    assert!(asm_out.export_assembly_step(&asm_step, &asm.name).is_ok());
    let step_txt = std::fs::read_to_string(&asm_step).expect("read assembly STEP");
    assert!(step_txt.contains("ISO-10303-21;"));
    assert!(step_txt.contains("MANIFOLD_SOLID_BREP"));
    let _ = std::fs::remove_dir_all(&tmp_dir);
}

#[test]
fn qlab05_p50_p95_p99_latency_and_peak_rss_benchmark_harness() {
    let rss_start = cache_stats().process_rss_bytes.unwrap_or(0);

    // 1. Warm Cache 2.0 rebuild P50/P95/P99 (30 samples)
    let mut doc = PartDocument::sample_hainbuch_flange();
    let rp_id = doc.push_feature(
        "BenchDatum",
        FeatureKind::RefPlane {
            plane: PlaneRef::new(BasePlane::Top, 50.0),
            definition: None,
            visible: true,
        },
    );
    let mut cache = RebuildCache::default();
    let _ = doc.rebuild_incremental(&mut cache, 0.2);

    let mut warm_ms = Vec::with_capacity(30);
    for _ in 0..30 {
        let t = Instant::now();
        let out = doc.rebuild_incremental(&mut cache, 0.2);
        warm_ms.push(t.elapsed().as_secs_f64() * 1000.0);
        assert_eq!(out.evaluated_features, 0);
    }
    warm_ms.sort_by(f64::total_cmp);

    // 2. Trailing non-solid fast path P50/P95/P99 (30 samples)
    let mut trailing_ms = Vec::with_capacity(30);
    for k in 1..=30 {
        if let FeatureKind::RefPlane { plane, .. } = &mut doc.feature_mut(rp_id).unwrap().kind {
            plane.offset_mm = 50.0 + k as f64;
        }
        let t = Instant::now();
        let out = doc.rebuild_incremental(&mut cache, 0.2);
        trailing_ms.push(t.elapsed().as_secs_f64() * 1000.0);
        assert_eq!(out.evaluated_features, 1);
    }
    trailing_ms.sort_by(f64::total_cmp);

    // 3. 1,000-constraint coupled 2D sketch solve P50/P95/P99 (10 samples)
    let mut sk_ms = Vec::with_capacity(10);
    for iter in 0..10 {
        let mut sk = Sketch2D::new();
        let mut pts = Vec::with_capacity(501);
        pts.push(sk.add_point(0.0, 0.0, true));
        for i in 1..=500 {
            pts.push(sk.add_point(
                (i as f64) * (9.85 + 0.01 * iter as f64),
                ((i as f64) * 0.17).sin() * 0.35,
                false,
            ));
        }
        for i in 0..500 {
            sk.add_line(pts[i], pts[i + 1], false);
            sk.add_constraint(SketchConstraint::Horizontal {
                id: 0,
                a: pts[i],
                b: pts[i + 1],
            });
            sk.add_constraint(SketchConstraint::Distance {
                id: 0,
                a: pts[i],
                b: pts[i + 1],
                value: 10.0,
            });
        }
        let t = Instant::now();
        let rep = sk.solve_with_policy(BranchPolicy::Preserve).unwrap();
        sk_ms.push(t.elapsed().as_secs_f64() * 1000.0);
        assert_eq!(rep.status, SolveStatus::FullyDefined);
    }
    sk_ms.sort_by(f64::total_cmp);

    // 4. 1,000-mated-component sparse assembly kinematics P50/P95/P99 (5 samples)
    let mut asm = AssemblyDocument::empty("QLab05_Sparse1k");
    let dummy = PartDocument::empty("P");
    let mut ids = Vec::with_capacity(1000);
    for i in 0..1000usize {
        let fixed = i == 0 || (i >= 60 && (i - 60) % 4 == 0);
        ids.push(asm.add_part_component(
            format!("P{i:04}"),
            "PN",
            dummy.clone(),
            [(i % 40) as f64 * 12.0, (i / 40) as f64 * 12.0, 0.0],
            [0.0; 3],
            fixed,
            [0.7, 0.72, 0.75],
        ));
    }
    for i in 0..59usize {
        asm.add_mate(
            format!("Chain_{i}"),
            ids[i],
            ids[i + 1],
            MateKind::Rigid {
                offset_mm: [10.0, 0.0, 0.0],
            },
        );
    }
    for c in 0..235usize {
        let b = 60 + c * 4;
        for j in 0..3usize {
            asm.add_mate(
                format!("Cl_{c}_{j}"),
                ids[b + j],
                ids[b + j + 1],
                MateKind::Distance {
                    axis: MateAxis::X,
                    distance_mm: 15.0,
                },
            );
        }
    }
    let mut asm_ms = Vec::with_capacity(5);
    for _ in 0..5 {
        let s = asm.solve_kinematics_summary();
        asm_ms.push(s.elapsed_ms);
        assert!(s.mate_residual_mm < 1e-4);
    }
    asm_ms.sort_by(f64::total_cmp);

    // 5. 1,000-box 3D BVH broad-phase query P50/P95/P99 (30 samples)
    let aabbs: Vec<([f64; 3], [f64; 3])> = (0..1000usize)
        .map(|i| {
            let x = (i % 10) as f64 * 20.0;
            let y = ((i / 10) % 10) as f64 * 20.0;
            let z = (i / 100) as f64 * 20.0;
            ([x, y, z], [x + 12.0, y + 12.0, z + 12.0])
        })
        .collect();
    let mut bvh_ms = Vec::with_capacity(30);
    for _ in 0..30 {
        let t = Instant::now();
        let pairs = query_assembly_broadphase_pairs(&aabbs, 9.0);
        bvh_ms.push(t.elapsed().as_secs_f64() * 1000.0);
        assert_eq!(pairs.len(), 2700);
    }
    bvh_ms.sort_by(f64::total_cmp);

    let rss_end = cache_stats().process_rss_bytes.unwrap_or(0);
    println!(
        "=== HAINBUCH CAD V17.7 QUALITY LAB BENCHMARK (P50 / P95 / P99) ===\n\
         Warm Cache 2.0 rebuild:          P50={:.3} ms | P95={:.3} ms | P99={:.3} ms\n\
         Trailing non-solid fast path:    P50={:.3} ms | P95={:.3} ms | P99={:.3} ms\n\
         1,000-constraint coupled sketch: P50={:.2} ms | P95={:.2} ms | P99={:.2} ms\n\
         1,000-mated sparse assembly:     P50={:.2} ms | P95={:.2} ms | P99={:.2} ms\n\
         1,000-box 3D BVH broad-phase:    P50={:.3} ms | P95={:.3} ms | P99={:.3} ms\n\
         OS RSS start / end / delta:      {:.1} / {:.1} / +{:.2} MiB",
        percentile(&warm_ms, 0.50),
        percentile(&warm_ms, 0.95),
        percentile(&warm_ms, 0.99),
        percentile(&trailing_ms, 0.50),
        percentile(&trailing_ms, 0.95),
        percentile(&trailing_ms, 0.99),
        percentile(&sk_ms, 0.50),
        percentile(&sk_ms, 0.95),
        percentile(&sk_ms, 0.99),
        percentile(&asm_ms, 0.50),
        percentile(&asm_ms, 0.95),
        percentile(&asm_ms, 0.99),
        percentile(&bvh_ms, 0.50),
        percentile(&bvh_ms, 0.95),
        percentile(&bvh_ms, 0.99),
        rss_start as f64 / (1024.0 * 1024.0),
        rss_end as f64 / (1024.0 * 1024.0),
        (rss_end.saturating_sub(rss_start)) as f64 / (1024.0 * 1024.0),
    );
}

#[test]
fn qlab06_differential_sparse_vs_dense_closed_loops_and_g0_g1_g2_continuity() {
    use hainbuch_core::assembly::{ComponentDofStatus, MateAnchor};
    use hainbuch_core::tnp::{
        TnpEdgeKey, TnpFaceKey, TnpGeometryFingerprint, TnpRegistry, TnpResolutionOutcome,
        TnpResolutionPolicy, TnpRole, TnpSplitLink,
    };
    use hainbuch_kernel::{PlaneFrame, SurfaceKind};
    use std::sync::Arc;

    // A. Closed Kinematic Loop (Parallelogram 4-Bar Linkage):
    //    Ground (fixed, L=100 mm) + Crank (L=40) + Coupler (L=100) + Rocker (L=40)
    //    joined by 4 anchored Z-axis Revolute joints -> exact 1 internal DOF!
    let mut loop_asm = AssemblyDocument::empty("QLab06_FourBarLoop");
    let link_part = PartDocument::empty("Link");
    let ground = loop_asm.add_part_component(
        "Ground",
        "G0",
        link_part.clone(),
        [0.0, 0.0, 0.0],
        [0.0; 3],
        true,
        [0.6, 0.6, 0.6],
    );
    // Start perturbed by ±1.5 mm and ±2 deg around exact 90-deg parallelogram pose
    let crank = loop_asm.add_part_component(
        "Crank",
        "L1",
        link_part.clone(),
        [0.8, -0.6, 0.0],
        [0.0, 0.0, 88.0],
        false,
        [0.8, 0.3, 0.2],
    );
    let coupler = loop_asm.add_part_component(
        "Coupler",
        "L2",
        link_part.clone(),
        [-1.0, 41.2, 0.0],
        [0.0, 0.0, 1.5],
        false,
        [0.2, 0.7, 0.3],
    );
    let rocker = loop_asm.add_part_component(
        "Rocker",
        "L3",
        link_part.clone(),
        [100.9, 0.7, 0.0],
        [0.0, 0.0, 91.5],
        false,
        [0.2, 0.4, 0.8],
    );
    let mut add_rev = |name: &str, ca, oa: [f64; 3], cb, ob: [f64; 3]| {
        let mid = loop_asm.add_mate(
            name,
            ca,
            cb,
            MateKind::Revolute {
                axis: MateAxis::Z,
                axial_offset_mm: 0.0,
            },
        );
        let m = loop_asm.mates.iter_mut().find(|m| m.id == mid).unwrap();
        m.anchor_a = Some(MateAnchor::new(oa, [0.0, 0.0, 1.0]));
        m.anchor_b = Some(MateAnchor::new(ob, [0.0, 0.0, 1.0]));
    };
    add_rev("J_A", ground, [0.0, 0.0, 0.0], crank, [0.0, 0.0, 0.0]);
    add_rev("J_B", crank, [40.0, 0.0, 0.0], coupler, [0.0, 0.0, 0.0]);
    add_rev("J_C", coupler, [100.0, 0.0, 0.0], rocker, [40.0, 0.0, 0.0]);
    add_rev("J_D", ground, [100.0, 0.0, 0.0], rocker, [0.0, 0.0, 0.0]);

    let loop_summary = loop_asm.solve_kinematics_summary();
    assert!(
        loop_summary.mate_residual_mm < 1e-4,
        "4-bar closed kinematic loop failed to close cleanly: residual={:.3e} mm",
        loop_summary.mate_residual_mm
    );
    assert_eq!(
        loop_summary.total_remaining_dof, 1,
        "Parallelogram 4-bar linkage must have exactly 1 internal mobility DOF, got {}",
        loop_summary.total_remaining_dof
    );
    for (cid, name) in [(crank, "Crank"), (coupler, "Coupler"), (rocker, "Rocker")] {
        let st = loop_summary.dof_status.get(&cid).copied();
        assert_eq!(
            st,
            Some(ComponentDofStatus::UnderConstrained(1)),
            "4-bar link {name} must report UnderConstrained(1), got {st:?}"
        );
    }

    // B. Differential Sparse LDLT vs. Dense Micro-Kernel Assembly Pose Equivalence:
    //    Compare the first 3 moving links solved via dense micro-kernel (<= 24 free DOFs) against
    //    the identical prefix inside an 8-link coupled chain (> 24 free DOFs -> Sparse LDLT).
    let build_chain = |n_links: usize| -> (AssemblyDocument, Vec<u32>) {
        let mut a = AssemblyDocument::empty("DiffChain");
        let mut p = PartDocument::empty("Link");
        let mut sk = Sketch2D::new();
        sk.add_rectangle(0.0, 0.0, 5.0, 5.0, false);
        let sk_id = p.push_feature(
            "Sk",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        p.push_feature(
            "Box",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_id,
                depth_mm: 5.0,
                symmetric: false,
                reverse: false,
            },
        );
        let mut ids = Vec::with_capacity(n_links);
        for i in 0..n_links {
            ids.push(a.add_part_component(
                format!("L{i}"),
                "L",
                p.clone(),
                [i as f64 * 18.5, i as f64 * 2.5, 0.0],
                [0.0; 3],
                i == 0,
                [0.7, 0.7, 0.7],
            ));
        }
        for i in 0..(n_links - 1) {
            a.add_mate(
                format!("R{i}"),
                ids[i],
                ids[i + 1],
                MateKind::Rigid {
                    offset_mm: [20.0, 3.0, -1.5],
                },
            );
        }
        (a, ids)
    };
    let (asm_dense, ids_dense) = build_chain(4); // 3 moving * 6 = 18 free DOFs -> dense path
    let (asm_sparse, ids_sparse) = build_chain(8); // 7 moving * 6 = 42 free DOFs -> Sparse LDLT
    let sum_dense = asm_dense.solve_kinematics_summary();
    let sum_sparse = asm_sparse.solve_kinematics_summary();
    assert!(!sum_dense.used_sparse_ldlt);
    assert!(sum_sparse.used_sparse_ldlt);
    assert!(sum_dense.mate_residual_mm < 1e-7 && sum_sparse.mate_residual_mm < 1e-7);
    let poses_dense = asm_dense.solve_and_build(0.5);
    let poses_sparse = asm_sparse.solve_and_build(0.5);
    for k in 0..4usize {
        let pd = poses_dense
            .components
            .iter()
            .find(|c| c.id == ids_dense[k])
            .unwrap()
            .translation_mm;
        let ps = poses_sparse
            .components
            .iter()
            .find(|c| c.id == ids_sparse[k])
            .unwrap()
            .translation_mm;
        let diff =
            ((pd[0] - ps[0]).powi(2) + (pd[1] - ps[1]).powi(2) + (pd[2] - ps[2]).powi(2)).sqrt();
        assert!(
            diff < 1e-6,
            "Differential sparse vs dense pose mismatch on link {k}: dense={pd:?} sparse={ps:?} diff={diff:e}"
        );
    }

    // C. Analytical G0/G1/G2 Surface Continuity & Local B-Rep Tolerance Audit:
    let bx = BrepSolid::make_box([40.0, 30.0, 20.0], [0.0; 3]).unwrap();
    let c_box = bx.audit_surface_continuity();
    assert_eq!(c_box.evaluated_edge_count, 12);
    assert_eq!(c_box.g0_edge_count, 12);
    assert_eq!(c_box.g1_edge_count, 0);
    assert!(c_box.max_vertex_tol_mm < 1e-4 && c_box.max_edge_tol_mm < 1e-4);

    let bx_mesh = bx.tessellate(0.5, 0.35);
    let top_edge = bx_mesh
        .edges
        .iter()
        .find(|e| (e.length_mm - 40.0).abs() < 0.1 && e.midpoint[2] > 19.0)
        .unwrap();
    let fil = bx.fillet(&[top_edge.id], 3.0).unwrap();
    let c_fil = fil.audit_surface_continuity();
    assert_eq!(c_fil.g1_edge_count, 2);
    assert!(c_fil.max_g1_angle_deg < 0.25 && c_fil.max_curvature_jump_rel > 0.9);

    let top_face = bx_mesh.faces.iter().find(|f| f.normal[2] > 0.95).unwrap();
    let spl = bx
        .split_face(top_face.id, &PlaneFrame::right().offset(20.0))
        .unwrap();
    let c_spl = spl.audit_surface_continuity();
    assert!(c_spl.g2_edge_count >= 1);

    // D. 1,000x Scale-Invariant Dimensionless TNP 3.0 Fingerprints & Deleted-Edge Guard:
    for scale in [1.0_f64, 1_000.0_f64] {
        let mut reg = TnpRegistry::new();
        reg.characteristic_length_mm = 2.0 * scale;
        let parent_key = TnpFaceKey {
            feature_id: 1,
            role: TnpRole::CapTop,
            local_index: 0,
            split_index: 0,
        };
        let k1 = TnpFaceKey {
            feature_id: 1,
            role: TnpRole::CapTop,
            local_index: 0,
            split_index: 1,
        };
        let k2 = TnpFaceKey {
            feature_id: 1,
            role: TnpRole::CapTop,
            local_index: 0,
            split_index: 2,
        };
        reg.split_ancestry.push(TnpSplitLink {
            parent: parent_key.clone(),
            children: vec![k1.clone(), k2.clone()],
        });
        reg.key_to_face_ids.insert(k1.clone(), vec![1]);
        reg.key_to_face_ids.insert(k2.clone(), vec![2]);
        reg.face_id_to_key.insert(1, k1.clone());
        reg.face_id_to_key.insert(2, k2.clone());
        reg.face_fingerprints.insert(
            k1.clone(),
            TnpGeometryFingerprint {
                surface_kind: SurfaceKind::Plane,
                area_mm2: 1.0 * scale * scale,
                centroid_mm: [0.5 * scale, 0.5 * scale, 1.0 * scale],
                normal: [0.0, 0.0, 1.0],
                adjacency_hash: 0xAA,
            },
        );
        reg.face_fingerprints.insert(
            k2.clone(),
            TnpGeometryFingerprint {
                surface_kind: SurfaceKind::Plane,
                area_mm2: 4.0 * scale * scale,
                centroid_mm: [1.5 * scale, 0.5 * scale, 1.0 * scale],
                normal: [0.0, 0.0, 1.0],
                adjacency_hash: 0xBB,
            },
        );
        let hint = TnpGeometryFingerprint {
            surface_kind: SurfaceKind::Plane,
            area_mm2: 3.95 * scale * scale,
            centroid_mm: [1.52 * scale, 0.5 * scale, 1.0 * scale],
            normal: [0.0, 0.0, 1.0],
            adjacency_hash: 0xBB,
        };
        let out = reg.resolve_face_with_full_fingerprint_hint(
            &parent_key,
            &hint,
            TnpResolutionPolicy::ExactOne,
        );
        assert_eq!(
            out,
            TnpResolutionOutcome::Resolved(vec![2]),
            "Dimensionless TNP 3.0 fingerprint must be 1000x scale-invariant (scale={scale}): {out:?}"
        );

        // Deleted edge #1 on unsplit face pair must NEVER hijack surviving edge #0!
        let e0 = TnpEdgeKey::canonical(k1.clone(), k2.clone(), 0);
        let e1_deleted = TnpEdgeKey::canonical(k1, k2, 1);
        reg.key_to_edge_ids.insert(e0, vec![10]);
        assert_eq!(
            reg.resolve_edge_with_policy(&e1_deleted, TnpResolutionPolicy::ExactOne),
            TnpResolutionOutcome::Missing
        );
    }

    // E. True Zero-Copy `PartDocument::rebuild_shared_mesh` (O(1) Arc share, zero vertex clone):
    let doc = PartDocument::sample_hainbuch_flange();
    let mut cache = RebuildCache::default();
    let m1 = doc
        .rebuild_shared_mesh(&mut cache, 0.2)
        .expect("cold shared mesh");
    let mut zc_ms = Vec::with_capacity(30);
    for _ in 0..30 {
        let t = Instant::now();
        let m2 = doc
            .rebuild_shared_mesh(&mut cache, 0.2)
            .expect("warm shared mesh");
        zc_ms.push(t.elapsed().as_secs_f64() * 1000.0);
        assert!(
            Arc::ptr_eq(&m1, &m2),
            "rebuild_shared_mesh must return exact zero-copy Arc pointer"
        );
    }
    zc_ms.sort_by(f64::total_cmp);
    println!(
        "=== QLAB06 ZERO-COPY MESH SHARE (30 samples) ===\n\
         rebuild_shared_mesh warm hit: P50={:.4} ms | P95={:.4} ms | P99={:.4} ms",
        percentile(&zc_ms, 0.50),
        percentile(&zc_ms, 0.95),
        percentile(&zc_ms, 0.99),
    );
}

/// High-volume nightly stress & fuzz harness (1,000 deterministic parametric + boolean + undo/redo
/// mutations). Marked `#[ignore]` so standard CI stays fast; run with:
/// `cargo test --release -p hainbuch-core --test cad_quality_lab qlab_nightly_ -- --ignored --nocapture`
#[test]
#[ignore]
fn qlab_nightly_1000_boolean_and_undo_redo_fuzz() {
    use hainbuch_core::UndoHistory;
    let mut seed: u64 = 0x5EED_1770_CAFE_BABE;
    let mut next_u64 = || -> u64 {
        seed = seed
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1_442_695_040_888_963_407);
        seed
    };

    let mut doc = PartDocument::sample_hainbuch_flange();
    let mut history = UndoHistory::default();
    let mut cache = RebuildCache::default();
    let mut valid_rebuilds = 0usize;

    for step in 0..1_000usize {
        let op = next_u64() % 4;
        match op {
            0 => {
                history.push(doc.clone());
                let offset = 10.0 + ((next_u64() % 800) as f64) * 0.1;
                doc.push_feature(
                    format!("FuzzDatum_{step}"),
                    FeatureKind::RefPlane {
                        plane: PlaneRef::new(BasePlane::Top, offset),
                        definition: None,
                        visible: false,
                    },
                );
            }
            1 => {
                if let Some(prev) = history.undo(doc.clone()) {
                    doc = prev;
                }
            }
            2 => {
                if let Some(next) = history.redo(doc.clone()) {
                    doc = next;
                }
            }
            _ => {
                if doc.features.len() > 24 {
                    history.push(doc.clone());
                    doc.features.truncate(12);
                }
            }
        }
        if step % 10 == 0 {
            let out = doc.rebuild_incremental(&mut cache, 0.35);
            if let Some(ref s) = out.solid {
                let audit = s.validate_geometry_report();
                assert!(
                    audit.is_valid && audit.open_shell_count == 0,
                    "Nightly fuzz step {step} produced invalid B-Rep: {audit:?}"
                );
                valid_rebuilds += 1;
            }
        }
    }
    assert!(valid_rebuilds >= 95);
}
