//! Cycle 18B (`v19.24.1`-Kandidat) — Core Warm-Cache Integrity, 16-Thread Mixed Core Stress,
//! Exact Serial Parity, Cooperative Cancellation & Per-Thread OCCT Telemetry Lab.
//!
//! Verifies:
//! 1. Positive & negative stale-safety of `PartDocument::rebuild_shared_mesh` after `rebuild.rs`
//!    `final_artifacts.chain_hash` fix (0 OCCT locks on clean trailing `RefPlane` edit for both
//!    `rebuild_incremental` and staged `rebuild_incremental_cancellable`, mandatory cache miss on
//!    real geometric edit, failing trailing feature, broken parameter binding, and unbound invalid
//!    global parameter).
//! 2. Deterministic 16-thread mixed core stress across parametric B-Rep + upstream TNP edit,
//!    STEP AP214/242 roundtrip, C18 surfacing (`BoundaryPatchG2` + `FreeC0Plate`), 2D sketch
//!    solver, conformal Tet10 FEM pipeline, and simultaneous cooperative `CancellationToken`
//!    aborts — with 100% exact parity against 1-thread serial references and `pending_count == 0`
//!    after `drain_retired_occt_resources()`.
//! 3. Strict thread-local isolation of `occt_thread_mutex_profile()` vs. process-wide
//!    `occt_mutex_profile()` / `occt_global_mutex_profile()`, including exact accounting of
//!    cancelled lock waits under concurrent `PartDocument` rebuild contention.

use hainbuch_core::drawing::sha256_hex;
use hainbuch_core::fem::{run_fem_analysis, BoundarySide, FemConfig, FemMesherKind, FemStatus};
use hainbuch_core::job::CancellationToken;
use hainbuch_core::tnp::{TnpEdgeKey, TnpFaceKey, TnpRole};
use hainbuch_core::{
    BasePlane, BoundaryPatchMode, FaceSignature, FeatureKind, MaterialKind, PartDocument, PlaneRef,
    RebuildCache, SeamContinuityLevel, SeamContinuityTolerances, SurfaceProfileRef,
};
use hainbuch_kernel::{
    drain_retired_occt_resources, occt_global_mutex_profile, occt_mutex_profile,
    occt_retirement_telemetry, occt_thread_mutex_profile, reset_occt_mutex_profile,
    reset_occt_thread_mutex_profile, BrepSolid, RenderMesh, ScopedOcctCancelGuard, SurfaceKind,
    SurfaceSeamContinuityReport,
};
use hainbuch_sketch::{BranchPolicy, Sketch2D, SketchConstraint, SketchEntity, SolveStatus};
use std::collections::BTreeMap;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::{Arc, Barrier, Mutex, MutexGuard};
use std::thread;
use std::time::{Duration, Instant};

static LAB_GLOBAL_STATE_LOCK: Mutex<()> = Mutex::new(());

fn lock_lab_global_state() -> MutexGuard<'static, ()> {
    LAB_GLOBAL_STATE_LOCK
        .lock()
        .unwrap_or_else(|e| e.into_inner())
}

fn render_mesh_sha256(mesh: &RenderMesh) -> String {
    let mut buf = Vec::with_capacity(
        64 + mesh.positions.len() * 12 + mesh.indices.len() * 4 + mesh.faces.len() * 16,
    );
    buf.extend_from_slice(&(mesh.positions.len() as u64).to_le_bytes());
    for p in &mesh.positions {
        for &c in p {
            let norm = if c == 0.0 { 0.0_f32 } else { c };
            buf.extend_from_slice(&norm.to_bits().to_le_bytes());
        }
    }
    buf.extend_from_slice(&(mesh.indices.len() as u64).to_le_bytes());
    for &idx in &mesh.indices {
        buf.extend_from_slice(&idx.to_le_bytes());
    }
    buf.extend_from_slice(&(mesh.faces.len() as u64).to_le_bytes());
    for f in &mesh.faces {
        buf.extend_from_slice(&f.id.to_le_bytes());
        for &n in &f.normal {
            let norm = if n == 0.0 { 0.0_f32 } else { n };
            buf.extend_from_slice(&norm.to_bits().to_le_bytes());
        }
    }
    sha256_hex(&buf)
}

fn build_multi_feature_with_trailing_ref_plane() -> (PartDocument, u32, u32) {
    let mut doc = PartDocument::sample_hainbuch_flange();
    let mut last_boss_id = 0u32;
    for i in 0..2usize {
        let z = 18.0 + (i as f64) * 4.0;
        let mut sk = Sketch2D::new();
        sk.add_circle(0.0, 0.0, 40.0 - (i as f64) * 3.0, false);
        let sk_id = doc.push_feature(
            format!("BossSk_{i}"),
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, z),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        last_boss_id = doc.push_feature(
            format!("Boss_{i}"),
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_id,
                depth_mm: 4.0,
                symmetric: false,
                reverse: false,
            },
        );
    }
    let trailing_ref_id = doc.push_feature(
        "InspectDatum_Trailing",
        FeatureKind::RefPlane {
            plane: PlaneRef::new(BasePlane::Top, 42.0),
            definition: None,
            visible: false,
        },
    );
    (doc, last_boss_id, trailing_ref_id)
}

fn build_heavy_hole_plate_doc(name: &str) -> PartDocument {
    let mut doc = PartDocument::empty(name);
    let mut sk = Sketch2D::new();
    // Centered at origin [-30, 30]^2 so the 8 bolt-circle holes at R=18 mm cut the plate
    sk.add_rectangle(0.0, 0.0, 60.0, 60.0, false);
    let sk_id = doc.push_feature(
        "BaseSk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    doc.push_feature(
        "BaseBlock",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_id,
            depth_mm: 20.0,
            symmetric: false,
            reverse: false,
        },
    );
    for i in 0..8 {
        let mut hsk = Sketch2D::new();
        let angle = (i as f64) * std::f64::consts::TAU / 8.0;
        hsk.add_circle(18.0 * angle.cos(), 18.0 * angle.sin(), 3.2, false);
        let h_id = doc.push_feature(
            format!("HoleSk_{i}"),
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 20.0),
                plane_feature_id: None,
                sketch: hsk,
            },
        );
        doc.push_feature(
            format!("HoleCut_{i}"),
            FeatureKind::ExtrudeCut {
                sketch_id: h_id,
                depth_mm: 20.0,
                through_all: true,
                symmetric: false,
                reverse: true,
            },
        );
    }
    doc
}

// ============================================================================
// TEST 1: `rebuild.rs` Warm-Cache `chain_hash` Positive + Negative Stale-Safety
// ============================================================================

#[test]
fn warm_cache_trailing_ref_plane_zero_occt_locks_and_stale_safety() {
    let _lab_guard = lock_lab_global_state();

    // 1A. POSITIVE (`rebuild_incremental`): trailing RefPlane edit -> 0 OCCT locks on 10x rebuild_shared_mesh
    let (mut doc, last_boss_id, trailing_ref_id) = build_multi_feature_with_trailing_ref_plane();
    let mut cache = RebuildCache::default();
    let cold = doc.rebuild_incremental(&mut cache, 0.25);
    assert!(cold.solid.is_some() && !cold.has_errors());
    let cold_mesh_arc = cold.mesh_arc.as_ref().expect("cold mesh_arc").clone();
    let cold_mesh_hash = render_mesh_sha256(&cold_mesh_arc);
    let cold_vol = cold.mass_props.volume_mm3;

    if let Some(node) = doc.feature_mut(trailing_ref_id) {
        if let FeatureKind::RefPlane { plane, .. } = &mut node.kind {
            plane.offset_mm += 2.5;
        }
    }
    let inc = doc.rebuild_incremental(&mut cache, 0.25);
    assert_eq!(inc.evaluated_features, 1);
    assert!(inc.solid.is_some() && !inc.has_errors());
    let inc_mesh_arc = inc.mesh_arc.as_ref().expect("inc mesh_arc").clone();
    assert!(
        Arc::ptr_eq(&cold_mesh_arc, &inc_mesh_arc),
        "non-geometric trailing RefPlane edit must reuse exact Arc<RenderMesh>"
    );
    let _ = drain_retired_occt_resources();

    reset_occt_thread_mutex_profile();
    let t0 = Instant::now();
    let mut last_inc_mesh = None;
    for _ in 0..10 {
        let m = doc
            .rebuild_shared_mesh(&mut cache, 0.25)
            .expect("warm shared mesh after trailing RefPlane");
        assert!(
            Arc::ptr_eq(&cold_mesh_arc, &m),
            "warm rebuild_shared_mesh must share exact zero-copy Arc<RenderMesh>"
        );
        last_inc_mesh = Some(m);
    }
    let warm_inc_us = t0.elapsed().as_secs_f64() * 1e6 / 10.0;
    let prof_inc = occt_thread_mutex_profile();
    assert_eq!(
        render_mesh_sha256(last_inc_mesh.as_ref().expect("last warm mesh")),
        cold_mesh_hash
    );
    assert_eq!(
        prof_inc.acquisitions, 0,
        "10x rebuild_shared_mesh after clean trailing RefPlane edit MUST perform 0 OCCT locks (got {})",
        prof_inc.acquisitions
    );
    assert_eq!(prof_inc.total_hold_ns, 0);

    // 1B. POSITIVE (`rebuild_incremental_cancellable` staged commit): 0 OCCT locks + cancel preserves cache
    let (mut doc_s, _boss_s, trailing_ref_s) = build_multi_feature_with_trailing_ref_plane();
    let mut cache_s = RebuildCache::default();
    let tok_ok = CancellationToken::new();
    let cold_s = doc_s.rebuild_incremental_cancellable(&mut cache_s, 0.25, Some(&tok_ok));
    assert!(cold_s.solid.is_some() && !cold_s.has_errors() && !cold_s.cancelled);
    let cold_s_arc = cold_s.mesh_arc.as_ref().expect("staged cold mesh").clone();
    let cold_s_hash = render_mesh_sha256(&cold_s_arc);

    if let Some(node) = doc_s.feature_mut(trailing_ref_s) {
        if let FeatureKind::RefPlane { plane, .. } = &mut node.kind {
            plane.offset_mm += 3.5;
        }
    }
    // Pre-cancelled staged rebuild must NOT mutate `cache_s`
    let tok_abort = CancellationToken::new();
    tok_abort.cancel();
    let aborted = doc_s.rebuild_incremental_cancellable(&mut cache_s, 0.25, Some(&tok_abort));
    assert!(aborted.cancelled);

    let inc_s = doc_s.rebuild_incremental_cancellable(&mut cache_s, 0.25, Some(&tok_ok));
    assert!(!inc_s.cancelled && !inc_s.has_errors() && inc_s.evaluated_features == 1);
    let _ = drain_retired_occt_resources();

    reset_occt_thread_mutex_profile();
    let t1 = Instant::now();
    let mut last_staged_mesh = None;
    for _ in 0..10 {
        let m = doc_s
            .rebuild_shared_mesh(&mut cache_s, 0.25)
            .expect("staged warm shared mesh");
        assert!(Arc::ptr_eq(&cold_s_arc, &m));
        last_staged_mesh = Some(m);
    }
    let warm_staged_us = t1.elapsed().as_secs_f64() * 1e6 / 10.0;
    let prof_staged = occt_thread_mutex_profile();
    assert_eq!(
        render_mesh_sha256(last_staged_mesh.as_ref().expect("last staged warm mesh")),
        cold_s_hash
    );
    assert_eq!(
        prof_staged.acquisitions, 0,
        "staged rebuild_incremental_cancellable + 10x rebuild_shared_mesh MUST perform 0 OCCT locks (got {})",
        prof_staged.acquisitions
    );
    assert_eq!(prof_staged.total_hold_ns, 0);

    // 1C. NEGATIVE A — Real geometric edit MUST cache-miss and NEVER return stale mesh
    if let Some(node) = doc.feature_mut(last_boss_id) {
        if let FeatureKind::ExtrudeBoss { depth_mm, .. } = &mut node.kind {
            *depth_mm += 8.0;
        }
    }
    let _ = drain_retired_occt_resources();
    reset_occt_thread_mutex_profile();
    let geom_mesh = doc
        .rebuild_shared_mesh(&mut cache, 0.25)
        .expect("rebuilt geometric mesh");
    let prof_geom = occt_thread_mutex_profile();
    assert!(
        prof_geom.acquisitions > 0,
        "real geometric edit MUST cache-miss and acquire OCCT locks"
    );
    assert!(
        !Arc::ptr_eq(&cold_mesh_arc, &geom_mesh),
        "real geometric edit MUST NOT return stale cached Arc<RenderMesh>"
    );
    let geom_mesh_hash = render_mesh_sha256(&geom_mesh);
    assert_ne!(
        geom_mesh_hash, cold_mesh_hash,
        "real geometric edit MUST produce updated mesh hash"
    );
    let geom_out = doc.rebuild_incremental(&mut cache, 0.25);
    assert!(!geom_out.has_errors());
    let fresh_uncached = doc.rebuild(0.25);
    assert!(!fresh_uncached.has_errors());
    let actual_dv = geom_out.mass_props.volume_mm3 - cold_vol;
    assert!(
        actual_dv > 10_000.0,
        "geometric boss depth edit (+8 mm) must increase volume significantly, got {actual_dv:.3} mm^3"
    );
    assert!(
        (geom_out.mass_props.volume_mm3 - fresh_uncached.mass_props.volume_mm3).abs() <= 1e-9,
        "cached geometric rebuild must match fresh uncached rebuild within 1e-9 mm^3 ({} vs {})",
        geom_out.mass_props.volume_mm3,
        fresh_uncached.mass_props.volume_mm3
    );
    assert_eq!(
        geom_mesh_hash,
        render_mesh_sha256(&fresh_uncached.mesh),
        "rebuild_shared_mesh after geometric edit must match fresh uncached mesh hash bit-for-bit"
    );
    // Subsequent warm lookup after the clean geometric rebuild locks onto the NEW mesh with 0 OCCT locks
    let _ = drain_retired_occt_resources();
    reset_occt_thread_mutex_profile();
    let warm_after_geom = doc
        .rebuild_shared_mesh(&mut cache, 0.25)
        .expect("warm after geometric edit");
    assert_eq!(occt_thread_mutex_profile().acquisitions, 0);
    assert_eq!(render_mesh_sha256(&warm_after_geom), geom_mesh_hash);

    // 1D. NEGATIVE B — Failing trailing feature (Severity::Error, unchanged solid_generation)
    //     MUST NOT advance `final_artifacts.chain_hash` (MUST cache-miss in `rebuild_shared_mesh`)
    let bad_edge_id = geom_out.mesh.edges[0].id;
    let bad_fillet_id = doc.push_feature(
        "ImpossibleTrailingFillet",
        FeatureKind::Fillet {
            edge_ids: vec![bad_edge_id],
            edge_signatures: Vec::new(),
            radius_mm: 500.0,
            radius_end_mm: None,
        },
    );
    let fail_out = doc.rebuild_incremental(&mut cache, 0.25);
    assert!(
        fail_out.has_errors(),
        "R=500 mm fillet must fail with Severity::Error diagnostic"
    );
    let _ = drain_retired_occt_resources();
    reset_occt_thread_mutex_profile();
    let _ = doc.rebuild_shared_mesh(&mut cache, 0.25);
    let prof_err_warm = occt_thread_mutex_profile();
    assert!(
        prof_err_warm.acquisitions > 0,
        "errored trailing feature MUST cache-miss in rebuild_shared_mesh (must not poison final_artifacts.chain_hash)"
    );

    // Cold build of an errored document must ALSO never populate a clean fast-path cache entry
    let mut cold_err_cache = RebuildCache::default();
    let cold_fail = doc.rebuild_incremental(&mut cold_err_cache, 0.25);
    assert!(cold_fail.has_errors());
    let _ = drain_retired_occt_resources();
    reset_occt_thread_mutex_profile();
    let _ = doc.rebuild_shared_mesh(&mut cold_err_cache, 0.25);
    let prof_err_cold = occt_thread_mutex_profile();
    assert!(
        prof_err_cold.acquisitions > 0,
        "cold build with error diagnostics MUST NOT create an O(1) warm-cache hit"
    );

    // Removing the failing trailing feature restores clean 0-lock warm cache on the prior prefix!
    doc.features.retain(|f| f.id != bad_fillet_id);
    let _ = drain_retired_occt_resources();
    reset_occt_thread_mutex_profile();
    let recovered = doc
        .rebuild_shared_mesh(&mut cache, 0.25)
        .expect("recovered warm mesh");
    assert_eq!(
        occt_thread_mutex_profile().acquisitions,
        0,
        "reverting failing trailing feature must cleanly hit preserved pre-error warm artifact"
    );
    assert_eq!(render_mesh_sha256(&recovered), geom_mesh_hash);

    // 1E. NEGATIVE C — Broken parameter binding (`geometry_stale == true`) AND unbound invalid
    //     global parameter (`has_pre_errors == true`, `geometry_stale == false`) MUST cache-miss!
    let mut doc_stale = doc.clone();
    let mut cache_stale = RebuildCache::default();
    let base_ok = doc_stale.rebuild_incremental(&mut cache_stale, 0.25);
    assert!(!base_ok.has_errors());
    // Unbound broken parameter expression -> `geometry_stale == false`, `pre_diagnostics` has Error
    doc_stale.set_parameter("BROKEN_UNBOUND", "1 / 0", "mm", "negative stale test");
    let _ = drain_retired_occt_resources();
    reset_occt_thread_mutex_profile();
    let _ = doc_stale.rebuild_shared_mesh(&mut cache_stale, 0.25);
    let prof_unbound_err = occt_thread_mutex_profile();
    assert!(
        prof_unbound_err.acquisitions > 0,
        "unbound invalid global parameter MUST bypass O(1) warm cache"
    );

    // Broken parameter binding -> `geometry_stale == true`
    doc_stale.parameters.retain(|p| p.name != "BROKEN_UNBOUND");
    let clean_again = doc_stale.rebuild_incremental(&mut cache_stale, 0.25);
    assert!(
        !clean_again.has_errors(),
        "clean_again diagnostics: {:?}",
        clean_again.diagnostics
    );
    doc_stale.bind_parameter(last_boss_id, "depth_mm", "UNKNOWN_PARAM + 5");
    let _ = drain_retired_occt_resources();
    reset_occt_thread_mutex_profile();
    let _ = doc_stale.rebuild_shared_mesh(&mut cache_stale, 0.25);
    let prof_binding_err = occt_thread_mutex_profile();
    assert!(
        prof_binding_err.acquisitions > 0,
        "invalid parameter binding (`geometry_stale`) MUST bypass O(1) warm cache"
    );

    let _ = drain_retired_occt_resources();
    assert_eq!(occt_retirement_telemetry().pending_count, 0);

    eprintln!(
        "WARM_CACHE_AFTER_FIX: inc_acquisitions={} inc_avg_us={:.2} staged_acquisitions={} staged_avg_us={:.2} geom_miss_acq={} err_warm_miss_acq={} err_cold_miss_acq={} unbound_err_miss_acq={} binding_err_miss_acq={}",
        prof_inc.acquisitions,
        warm_inc_us,
        prof_staged.acquisitions,
        warm_staged_us,
        prof_geom.acquisitions,
        prof_err_warm.acquisitions,
        prof_err_cold.acquisitions,
        prof_unbound_err.acquisitions,
        prof_binding_err.acquisitions,
    );
}

// ============================================================================
// TEST 2: 16-Thread Mixed Core Stress + 100% Exact Serial Parity
// ============================================================================

#[derive(Debug, Clone)]
struct TnpPartParityResult {
    volume_mm3: f64,
    surface_area_mm2: f64,
    canonical_brep_sha256: String,
    face_map: BTreeMap<u32, TnpFaceKey>,
    edge_map: BTreeMap<u32, TnpEdgeKey>,
}

fn run_parametric_tnp_edit_workload() -> TnpPartParityResult {
    let mut doc = PartDocument::empty("C18B_TnpParity");
    let make_rect = |w: f64, h: f64| {
        let mut sk = Sketch2D::new();
        sk.add_constrained_rect(-0.5 * w, -0.5 * h, w, h);
        sk
    };
    let sk_id = doc.push_feature(
        "BaseSk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: make_rect(40.0, 40.0),
        },
    );
    let ext_id = doc.push_feature(
        "BaseBlock",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_id,
            depth_mm: 20.0,
            symmetric: false,
            reverse: false,
        },
    );
    let base_out = doc.rebuild(0.25);
    assert!(!base_out.has_errors());

    let top_key = base_out
        .tnp_registry
        .face_id_to_key
        .values()
        .find(|k| k.feature_id == ext_id && k.role == TnpRole::CapTop)
        .cloned()
        .expect("CapTop TNP key");
    let side0_key = base_out
        .tnp_registry
        .face_id_to_key
        .values()
        .find(|k| k.feature_id == ext_id && k.role == TnpRole::Side && k.local_index == 0)
        .cloned()
        .expect("Side(0) TNP key");
    let target_edge_key = base_out
        .tnp_registry
        .edge_id_to_key
        .values()
        .find(|ek| {
            (ek.face_a == top_key && ek.face_b == side0_key)
                || (ek.face_b == top_key && ek.face_a == side0_key)
        })
        .cloned()
        .expect("CapTop/Side(0) TNP edge key");

    // Bind Fillet with intentionally stale raw edge ID (999) + exact TNP edge key
    let fil_id = doc.push_feature(
        "TnpFillet",
        FeatureKind::Fillet {
            edge_ids: vec![999],
            edge_signatures: Vec::new(),
            radius_mm: 2.5,
            radius_end_mm: None,
        },
    );
    doc.bind_tnp_edges(fil_id, vec![target_edge_key]);

    // Add a datum RefPlane and through-hole cut
    let mut hsk = Sketch2D::new();
    hsk.add_circle(0.0, 0.0, 6.0, false);
    let hsk_id = doc.push_feature(
        "CenterHoleSk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: hsk,
        },
    );
    doc.push_feature(
        "CenterHole",
        FeatureKind::ExtrudeCut {
            sketch_id: hsk_id,
            depth_mm: 80.0,
            through_all: true,
            symmetric: true,
            reverse: false,
        },
    );

    let mut cache = RebuildCache::default();
    let out1 = doc.rebuild_incremental(&mut cache, 0.25);
    assert!(
        !out1.has_errors(),
        "pre-edit TNP rebuild: {:?}",
        out1.diagnostics
    );

    // Upstream parametric resize (40x40x20 -> 70x55x32)
    if let Some(f) = doc.feature_mut(sk_id) {
        if let FeatureKind::Sketch { sketch, .. } = &mut f.kind {
            *sketch = make_rect(70.0, 55.0);
        }
    }
    if let Some(f) = doc.feature_mut(ext_id) {
        if let FeatureKind::ExtrudeBoss { depth_mm, .. } = &mut f.kind {
            *depth_mm = 32.0;
        }
    }

    let out2 = doc.rebuild_incremental(&mut cache, 0.25);
    assert!(
        !out2.has_errors(),
        "post-edit TNP rebuild: {:?}",
        out2.diagnostics
    );
    let solid = out2.solid.as_ref().expect("post-edit solid");
    let sha = solid
        .canonical_brep_sha256()
        .expect("canonical_brep_sha256");

    TnpPartParityResult {
        volume_mm3: out2.mass_props.volume_mm3,
        surface_area_mm2: out2.mass_props.surface_area_mm2,
        canonical_brep_sha256: sha,
        face_map: out2
            .tnp_registry
            .face_id_to_key
            .iter()
            .map(|(&k, v)| (k, v.clone()))
            .collect(),
        edge_map: out2
            .tnp_registry
            .edge_id_to_key
            .iter()
            .map(|(&k, v)| (k, v.clone()))
            .collect(),
    }
}

#[derive(Debug, Clone)]
struct StepRoundtripParityResult {
    exported_sha256: String,
    reimported_sha256: String,
    volume_mm3: f64,
    surface_area_mm2: f64,
    num_faces: u32,
    num_edges: u32,
}

fn run_step_roundtrip_workload(tag: &str) -> StepRoundtripParityResult {
    let base = BrepSolid::make_box([64.0, 48.0, 24.0], [0.0, 0.0, 0.0]).expect("box");
    let bore =
        BrepSolid::make_cylinder(12.0, 34.0, [32.0, 24.0, -5.0], [0.0, 0.0, 1.0]).expect("bore");
    let cut = base.cut(&bore).expect("cut");
    let mesh = cut.tessellate(0.25, 0.5);
    let eids: Vec<u32> = mesh.edges.iter().take(4).map(|e| e.id).collect();
    let solid = cut.fillet(&eids, 1.5).expect("fillet");
    let exported_sha256 = solid.canonical_brep_sha256().expect("exported sha");

    let path = std::env::temp_dir().join(format!(
        "hainbuch_c18b_core_step_{}_{}.step",
        std::process::id(),
        tag
    ));
    solid.export_step(&path).expect("export_step");
    let reimp = BrepSolid::import_step(&path).expect("import_step");
    let _ = std::fs::remove_file(&path);

    assert!(reimp.validate_geometry_report().is_valid);
    let mp = reimp.mass_properties();
    let reimported_sha256 = reimp.canonical_brep_sha256().expect("reimported sha");

    StepRoundtripParityResult {
        exported_sha256,
        reimported_sha256,
        volume_mm3: mp.volume_mm3,
        surface_area_mm2: mp.surface_area_mm2,
        num_faces: mp.num_faces,
        num_edges: mp.num_edges,
    }
}

#[derive(Debug, Clone)]
struct SurfacingParityResult {
    g1_volume_mm3: f64,
    g1_sha256: String,
    g1_report: SurfaceSeamContinuityReport,
    g2_volume_mm3: f64,
    g2_sha256: String,
    g2_report: SurfaceSeamContinuityReport,
    free_c0_volume_mm3: f64,
    free_c0_sha256: String,
    free_c0_report: SurfaceSeamContinuityReport,
}

fn run_c18_surfacing_workload() -> SurfacingParityResult {
    // 1. Curved R=30 cylinder + BoundaryPatchG2 in SupportedG1Tangent mode
    let mut doc_g1 = PartDocument::empty("C18B_SurfG1");
    let mut sk = Sketch2D::new();
    sk.add_circle(0.0, 0.0, 30.0, false);
    let sk_id = doc_g1.push_feature(
        "CylSk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    doc_g1.push_feature(
        "CylBody",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_id,
            depth_mm: 60.0,
            symmetric: false,
            reverse: false,
        },
    );
    let base_out = doc_g1.rebuild(0.25);
    assert!(!base_out.has_errors());
    let cyl_face = base_out
        .mesh
        .faces
        .iter()
        .find(|f| f.surface_type == SurfaceKind::Cylinder)
        .expect("cylindrical support face");
    let cyl_fid = cyl_face.id;
    let cyl_sig = FaceSignature::from(cyl_face);

    let th = 20.0_f64.to_radians();
    let cyl_boundary = vec![
        [30.0 * (-th).cos(), 15.0, 30.0 * (-th).sin()],
        [30.0 * th.cos(), 15.0, 30.0 * th.sin()],
        [30.0 * th.cos(), 45.0, 30.0 * th.sin()],
        [30.0 * (-th).cos(), 45.0, 30.0 * (-th).sin()],
    ];
    let g1_patch_id = doc_g1.push_feature(
        "G1Blister",
        FeatureKind::BoundaryPatchG2 {
            boundary_3d: Vec::new(),
            boundary_ref: Some(SurfaceProfileRef::ManualPoints3D {
                points_3d: cyl_boundary,
                flip_orientation: false,
            }),
            interior_guides_3d: vec![[33.5, 30.0, 0.0]],
            thickness_mm: 2.0,
            support_face_id: Some(cyl_fid),
            support_face_signature: Some(cyl_sig),
            continuity_mode: Some(BoundaryPatchMode::SupportedG1Tangent),
        },
    );
    doc_g1.auto_bind_tnp_for_feature(g1_patch_id, &base_out.tnp_registry);
    let g1_out = doc_g1.rebuild(0.25);
    assert!(
        !g1_out.has_errors(),
        "G1 surfacing: {:?}",
        g1_out.diagnostics
    );
    let g1_report = g1_out
        .surface_continuity_reports
        .get(&g1_patch_id)
        .expect("G1 continuity report")
        .clone();
    assert!(g1_report.meets_requested);
    assert_eq!(
        g1_report.achieved_continuity,
        SeamContinuityLevel::G1Tangent
    );
    assert_eq!(g1_report.qualified_seam_count, 4);
    let g1_sha256 = g1_out
        .solid
        .as_ref()
        .expect("g1 solid")
        .canonical_brep_sha256()
        .expect("g1 sha");

    // 2. Planar SupportedG2Curvature patch
    let bx = BrepSolid::make_box([40.0, 20.0, 40.0], [0.0, 0.0, 0.0]).expect("box");
    let top_fid = bx
        .tessellate(0.25, 0.25)
        .faces
        .iter()
        .find(|f| f.is_planar && f.normal[1] > 0.99)
        .expect("top face")
        .id;
    let planar_boundary = [
        [8.0, 20.0, 8.0],
        [32.0, 20.0, 8.0],
        [32.0, 20.0, 32.0],
        [8.0, 20.0, 32.0],
    ];
    let (g2_solid, g2_report) = bx
        .make_supported_boundary_patch_with_report(
            top_fid,
            &planar_boundary,
            &[],
            2.0,
            SeamContinuityLevel::G2Curvature,
            SeamContinuityTolerances::default(),
        )
        .expect("G2 planar patch");
    assert!(g2_report.meets_requested);
    assert_eq!(
        g2_report.achieved_continuity,
        SeamContinuityLevel::G2Curvature
    );
    let g2_mp = g2_solid.mass_properties();
    let g2_sha256 = g2_solid.canonical_brep_sha256().expect("g2 sha");

    // 3. FreeC0Plate honesty mode inside PartDocument
    let mut doc_c0 = PartDocument::empty("C18B_FreeC0");
    let c0_patch_id = doc_c0.push_feature(
        "FreePlate",
        FeatureKind::BoundaryPatchG2 {
            boundary_3d: vec![
                [0.0, 0.0, 0.0],
                [30.0, 0.0, 0.0],
                [30.0, 0.0, 24.0],
                [0.0, 0.0, 24.0],
            ],
            boundary_ref: None,
            interior_guides_3d: vec![[15.0, 2.5, 12.0]],
            thickness_mm: 2.0,
            support_face_id: None,
            support_face_signature: None,
            continuity_mode: Some(BoundaryPatchMode::FreeC0Plate),
        },
    );
    let c0_out = doc_c0.rebuild(0.25);
    assert!(
        !c0_out.has_errors(),
        "FreeC0Plate: {:?}",
        c0_out.diagnostics
    );
    let free_c0_report = c0_out
        .surface_continuity_reports
        .get(&c0_patch_id)
        .expect("FreeC0 continuity report")
        .clone();
    assert_eq!(
        free_c0_report.requested_continuity,
        SeamContinuityLevel::G0Position
    );
    assert_eq!(free_c0_report.qualified_seam_count, 0);
    let free_c0_sha256 = c0_out
        .solid
        .as_ref()
        .expect("free_c0 solid")
        .canonical_brep_sha256()
        .expect("free_c0 sha");

    SurfacingParityResult {
        g1_volume_mm3: g1_out.mass_props.volume_mm3,
        g1_sha256,
        g1_report,
        g2_volume_mm3: g2_mp.volume_mm3,
        g2_sha256,
        g2_report,
        free_c0_volume_mm3: c0_out.mass_props.volume_mm3,
        free_c0_sha256,
        free_c0_report,
    }
}

fn assert_surface_report_exact_parity(
    label: &str,
    got: &SurfaceSeamContinuityReport,
    expected: &SurfaceSeamContinuityReport,
) {
    assert_eq!(
        got.requested_continuity, expected.requested_continuity,
        "{label}: requested_continuity mismatch"
    );
    assert_eq!(
        got.achieved_continuity, expected.achieved_continuity,
        "{label}: achieved_continuity mismatch"
    );
    assert_eq!(
        got.qualified_seam_count, expected.qualified_seam_count,
        "{label}: qualified_seam_count mismatch"
    );
    assert_eq!(
        got.total_boundary_edge_count, expected.total_boundary_edge_count,
        "{label}: total_boundary_edge_count mismatch"
    );
    assert_eq!(
        got.meets_requested, expected.meets_requested,
        "{label}: meets_requested mismatch"
    );
    assert!(
        (got.max_position_gap_mm - expected.max_position_gap_mm).abs() <= 1e-12,
        "{label}: max_position_gap_mm mismatch ({} vs {})",
        got.max_position_gap_mm,
        expected.max_position_gap_mm
    );
    match (got.max_normal_angle_deg, expected.max_normal_angle_deg) {
        (Some(a), Some(b)) => assert!(
            (a - b).abs() <= 1e-12,
            "{label}: max_normal_angle_deg mismatch ({a} vs {b})"
        ),
        (None, None) => {}
        (a, b) => panic!("{label}: max_normal_angle_deg presence mismatch ({a:?} vs {b:?})"),
    }
    match (
        got.max_curvature_diff_inv_mm,
        expected.max_curvature_diff_inv_mm,
    ) {
        (Some(a), Some(b)) => assert!(
            (a - b).abs() <= 1e-12,
            "{label}: max_curvature_diff_inv_mm mismatch ({a} vs {b})"
        ),
        (None, None) => {}
        (a, b) => panic!("{label}: max_curvature_diff_inv_mm presence mismatch ({a:?} vs {b:?})"),
    }
    assert_eq!(got.seam_edges.len(), expected.seam_edges.len());
    for (g, e) in got.seam_edges.iter().zip(expected.seam_edges.iter()) {
        assert_eq!(g.boundary_edge_index, e.boundary_edge_index);
        assert_eq!(g.qualified_on_support, e.qualified_on_support);
        assert_eq!(g.achieved_continuity, e.achieved_continuity);
        assert_eq!(g.valid_normal_samples, e.valid_normal_samples);
        assert_eq!(g.valid_curvature_samples, e.valid_curvature_samples);
    }
}

#[derive(Debug, Clone)]
struct SketchParityResult {
    status: SolveStatus,
    degrees_of_freedom: i32,
    max_residual: f64,
    points: Vec<(u32, f64, f64)>,
}

fn run_sketch_solver_workload() -> SketchParityResult {
    let mut sk = Sketch2D::new();
    let mut pts = Vec::with_capacity(61);
    pts.push(sk.add_point(0.0, 0.0, true));
    for i in 1..=60 {
        pts.push(sk.add_point((i as f64) * 9.85, ((i as f64) * 0.21).sin() * 0.45, false));
    }
    for i in 0..60 {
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
    let rep = sk
        .solve_with_policy(BranchPolicy::Preserve)
        .expect("2D sketch solve");
    assert_eq!(rep.status, SolveStatus::FullyDefined);

    let mut points = Vec::new();
    for ent in &sk.entities {
        if let SketchEntity::Point { id, x, y, .. } = *ent {
            points.push((id, x, y));
        }
    }
    points.sort_by_key(|(id, _, _)| *id);

    SketchParityResult {
        status: rep.status,
        degrees_of_freedom: rep.degrees_of_freedom,
        max_residual: rep.max_residual,
        points,
    }
}

#[derive(Debug, Clone)]
struct FemParityResult {
    volume_mm3: f64,
    canonical_brep_sha256: String,
    num_elements: usize,
    num_nodes: usize,
    num_dofs: usize,
    max_displacement_mm: f64,
    max_von_mises_mpa: f64,
    strain_energy_mj: f64,
}

fn run_fem_pipeline_workload() -> FemParityResult {
    let bar = BrepSolid::make_box([20.0, 80.0, 20.0], [0.0, 0.0, 0.0]).expect("fem bar");
    let mesh = bar.tessellate(0.25, 0.5);
    let mp = bar.mass_properties();
    let sha = bar.canonical_brep_sha256().expect("fem bar sha");
    let cfg = FemConfig {
        material: MaterialKind::AlloySteel42CrMo4,
        mesher: FemMesherKind::ConformalTet10Gmsh,
        grid_resolution: 8,
        fixed_side: BoundarySide::BottomY,
        load_side: BoundarySide::TopY,
        force_n: [0.0, 0.0, -400.0],
        ..Default::default()
    };
    let res = run_fem_analysis(&bar, &mesh, &mp, &cfg);
    assert_eq!(
        res.status,
        FemStatus::Valid,
        "FEM solve must succeed: {:?}",
        res.errors
    );
    assert!(
        res.verify_integrity(),
        "FemIntegrityCertificate must verify"
    );

    FemParityResult {
        volume_mm3: mp.volume_mm3,
        canonical_brep_sha256: sha,
        num_elements: res.num_elements,
        num_nodes: res.num_nodes,
        num_dofs: res.num_dofs,
        max_displacement_mm: res.max_displacement_mm,
        max_von_mises_mpa: res.max_von_mises_mpa,
        strain_energy_mj: res.strain_energy_mj,
    }
}

#[test]
fn sixteen_thread_mixed_core_stress_and_exact_serial_parity() {
    let _lab_guard = lock_lab_global_state();
    let _ = drain_retired_occt_resources();
    reset_occt_mutex_profile();

    // 1. Compute 1-thread serial ground-truth references
    let ref_tnp = run_parametric_tnp_edit_workload();
    let ref_step = run_step_roundtrip_workload("serial_ref");
    let ref_surf = run_c18_surfacing_workload();
    let ref_sketch = run_sketch_solver_workload();
    let ref_fem = run_fem_pipeline_workload();
    let cancel_doc_ref = build_heavy_hole_plate_doc("C18B_CancelRef");
    let cancel_out_ref = cancel_doc_ref.rebuild(0.20);
    assert!(!cancel_out_ref.has_errors());
    let cancel_ref_vol = cancel_out_ref.mass_props.volume_mm3;
    let cancel_ref_sha = cancel_out_ref
        .solid
        .as_ref()
        .expect("cancel ref solid")
        .canonical_brep_sha256()
        .expect("cancel ref sha");
    let _ = drain_retired_occt_resources();

    // 2. Launch 16 concurrent threads simultaneously across all 6 workloads:
    //    - 3x Parametric B-Rep + Upstream TNP Edit
    //    - 2x STEP AP214/242 Export/Import Roundtrip
    //    - 3x C18 Surfacing (`BoundaryPatchG2` SupportedG1/G2 + `FreeC0Plate`)
    //    - 2x 2D Sketch Solver (`hainbuch-sketch`)
    //    - 2x Conformal Tet10 FEM Pipeline (BRep mass + SHA + Gmsh Tet10 solve)
    //    - 4x Cooperative `CancellationToken` parallel abort + post-cancel cache integrity
    const TOTAL_THREADS: usize = 16;
    let barrier = Arc::new(Barrier::new(TOTAL_THREADS));
    let cancel_hits = Arc::new(AtomicUsize::new(0));
    let cancel_wait_events = Arc::new(AtomicUsize::new(0));
    let t_stress = Instant::now();

    let mut handles: Vec<thread::JoinHandle<()>> = Vec::with_capacity(TOTAL_THREADS);

    // 3x TNP Parametric Part Edit threads (0..3)
    for idx in 0..3usize {
        let b = Arc::clone(&barrier);
        let expected = ref_tnp.clone();
        handles.push(thread::spawn(move || {
            reset_occt_thread_mutex_profile();
            b.wait();
            for _ in 0..2 {
                let got = run_parametric_tnp_edit_workload();
                assert!(
                    (got.volume_mm3 - expected.volume_mm3).abs() <= 1e-9,
                    "TNP thread {idx}: volume mismatch {} vs {}",
                    got.volume_mm3,
                    expected.volume_mm3
                );
                assert!(
                    (got.surface_area_mm2 - expected.surface_area_mm2).abs() <= 1e-9,
                    "TNP thread {idx}: area mismatch {} vs {}",
                    got.surface_area_mm2,
                    expected.surface_area_mm2
                );
                assert_eq!(
                    got.canonical_brep_sha256, expected.canonical_brep_sha256,
                    "TNP thread {idx}: canonical_brep_sha256 mismatch"
                );
                assert_eq!(
                    got.face_map, expected.face_map,
                    "TNP thread {idx}: TNP face ID/key map mismatch"
                );
                assert_eq!(
                    got.edge_map, expected.edge_map,
                    "TNP thread {idx}: TNP edge ID/key map mismatch"
                );
            }
            assert_eq!(ScopedOcctCancelGuard::current_thread_stack_depth(), 0);
        }));
    }

    // 2x STEP Roundtrip threads (3..5)
    for idx in 0..2usize {
        let b = Arc::clone(&barrier);
        let expected = ref_step.clone();
        handles.push(thread::spawn(move || {
            reset_occt_thread_mutex_profile();
            b.wait();
            for iter in 0..2 {
                let got = run_step_roundtrip_workload(&format!("t{idx}_i{iter}"));
                assert!(
                    (got.volume_mm3 - expected.volume_mm3).abs() <= 1e-9,
                    "STEP thread {idx}: volume mismatch {} vs {}",
                    got.volume_mm3,
                    expected.volume_mm3
                );
                assert!(
                    (got.surface_area_mm2 - expected.surface_area_mm2).abs() <= 1e-9,
                    "STEP thread {idx}: area mismatch {} vs {}",
                    got.surface_area_mm2,
                    expected.surface_area_mm2
                );
                assert_eq!(got.num_faces, expected.num_faces);
                assert_eq!(got.num_edges, expected.num_edges);
                assert_eq!(got.exported_sha256, expected.exported_sha256);
                assert_eq!(got.reimported_sha256, expected.reimported_sha256);
            }
            assert_eq!(ScopedOcctCancelGuard::current_thread_stack_depth(), 0);
        }));
    }

    // 3x C18 Surfacing threads (5..8)
    for idx in 0..3usize {
        let b = Arc::clone(&barrier);
        let expected = ref_surf.clone();
        handles.push(thread::spawn(move || {
            reset_occt_thread_mutex_profile();
            b.wait();
            let got = run_c18_surfacing_workload();
            assert!(
                (got.g1_volume_mm3 - expected.g1_volume_mm3).abs() <= 1e-9,
                "Surf thread {idx}: G1 volume mismatch"
            );
            assert_eq!(got.g1_sha256, expected.g1_sha256);
            assert_surface_report_exact_parity(
                &format!("surf_t{idx}_g1"),
                &got.g1_report,
                &expected.g1_report,
            );
            assert!(
                (got.g2_volume_mm3 - expected.g2_volume_mm3).abs() <= 1e-9,
                "Surf thread {idx}: G2 volume mismatch"
            );
            assert_eq!(got.g2_sha256, expected.g2_sha256);
            assert_surface_report_exact_parity(
                &format!("surf_t{idx}_g2"),
                &got.g2_report,
                &expected.g2_report,
            );
            assert!(
                (got.free_c0_volume_mm3 - expected.free_c0_volume_mm3).abs() <= 1e-9,
                "Surf thread {idx}: FreeC0 volume mismatch"
            );
            assert_eq!(got.free_c0_sha256, expected.free_c0_sha256);
            assert_surface_report_exact_parity(
                &format!("surf_t{idx}_c0"),
                &got.free_c0_report,
                &expected.free_c0_report,
            );
            assert_eq!(ScopedOcctCancelGuard::current_thread_stack_depth(), 0);
        }));
    }

    // 2x 2D Sketch Solver threads (8..10)
    for idx in 0..2usize {
        let b = Arc::clone(&barrier);
        let expected = ref_sketch.clone();
        handles.push(thread::spawn(move || {
            reset_occt_thread_mutex_profile();
            b.wait();
            for _ in 0..10 {
                let got = run_sketch_solver_workload();
                assert_eq!(got.status, expected.status);
                assert_eq!(got.degrees_of_freedom, expected.degrees_of_freedom);
                assert!((got.max_residual - expected.max_residual).abs() <= 1e-12);
                assert_eq!(got.points.len(), expected.points.len());
                for ((gid, gx, gy), (eid, ex, ey)) in got.points.iter().zip(expected.points.iter())
                {
                    assert_eq!(gid, eid);
                    assert!(
                        (gx - ex).abs() <= 1e-12 && (gy - ey).abs() <= 1e-12,
                        "Sketch thread {idx}: point {gid} mismatch ({gx},{gy}) vs ({ex},{ey})"
                    );
                }
            }
            // Pure-Rust sketch solver must acquire ZERO OCCT locks even while 14 peers hammer OCCT
            let tp = occt_thread_mutex_profile();
            assert_eq!(
                tp.acquisitions, 0,
                "Sketch thread {idx} must observe 0 thread-local OCCT acquisitions"
            );
            assert_eq!(tp.total_wait_ns, 0);
        }));
    }

    // 2x Conformal Tet10 FEM Pipeline threads (10..12)
    for idx in 0..2usize {
        let b = Arc::clone(&barrier);
        let expected = ref_fem.clone();
        handles.push(thread::spawn(move || {
            reset_occt_thread_mutex_profile();
            b.wait();
            let got = run_fem_pipeline_workload();
            assert!(
                (got.volume_mm3 - expected.volume_mm3).abs() <= 1e-9,
                "FEM thread {idx}: volume mismatch"
            );
            assert_eq!(got.canonical_brep_sha256, expected.canonical_brep_sha256);
            assert_eq!(got.num_elements, expected.num_elements);
            assert_eq!(got.num_nodes, expected.num_nodes);
            assert_eq!(got.num_dofs, expected.num_dofs);
            assert!(
                (got.max_displacement_mm - expected.max_displacement_mm).abs() <= 1e-9,
                "FEM thread {idx}: displacement mismatch {} vs {}",
                got.max_displacement_mm,
                expected.max_displacement_mm
            );
            assert!(
                (got.max_von_mises_mpa - expected.max_von_mises_mpa).abs() <= 1e-9,
                "FEM thread {idx}: von Mises mismatch {} vs {}",
                got.max_von_mises_mpa,
                expected.max_von_mises_mpa
            );
            assert!(
                (got.strain_energy_mj - expected.strain_energy_mj).abs() <= 1e-9,
                "FEM thread {idx}: strain energy mismatch {} vs {}",
                got.strain_energy_mj,
                expected.strain_energy_mj
            );
            assert_eq!(ScopedOcctCancelGuard::current_thread_stack_depth(), 0);
        }));
    }

    // 4x Cooperative CancellationToken parallel abort threads (12..16)
    for idx in 0..4usize {
        let b = Arc::clone(&barrier);
        let c_hits = Arc::clone(&cancel_hits);
        let c_waits = Arc::clone(&cancel_wait_events);
        let doc_template = cancel_doc_ref.clone();
        let expected_sha = cancel_ref_sha.clone();
        handles.push(thread::spawn(move || {
            reset_occt_thread_mutex_profile();
            let mut cache = RebuildCache::default();
            b.wait();
            for round in 0..4usize {
                let tok = CancellationToken::new();
                let tok_trip = tok.clone();
                let delay_ms = 2 + ((idx + round) % 4) as u64 * 2;
                let tripper = thread::spawn(move || {
                    thread::sleep(Duration::from_millis(delay_ms));
                    tok_trip.cancel();
                });
                let out =
                    doc_template.rebuild_incremental_cancellable(&mut cache, 0.20, Some(&tok));
                tripper.join().expect("cancel tripper join");
                if out.cancelled {
                    c_hits.fetch_add(1, Ordering::Relaxed);
                } else {
                    assert!(!out.has_errors());
                    let s = out.solid.as_ref().expect("completed solid");
                    assert_eq!(s.canonical_brep_sha256().expect("sha"), expected_sha);
                }
            }
            let tp = occt_thread_mutex_profile();
            c_waits.fetch_add(tp.cancelled_waits as usize, Ordering::Relaxed);
            // Post-cancel clean rebuild on the SAME `cache` MUST match serial reference bit-for-bit!
            let clean_tok = CancellationToken::new();
            let final_out =
                doc_template.rebuild_incremental_cancellable(&mut cache, 0.20, Some(&clean_tok));
            assert!(!final_out.cancelled && !final_out.has_errors());
            assert!(
                (final_out.mass_props.volume_mm3 - cancel_ref_vol).abs() <= 1e-9,
                "Cancel thread {idx}: post-cancel volume mismatch"
            );
            assert_eq!(
                final_out
                    .solid
                    .as_ref()
                    .expect("post-cancel solid")
                    .canonical_brep_sha256()
                    .expect("post-cancel sha"),
                expected_sha
            );
            assert_eq!(ScopedOcctCancelGuard::current_thread_stack_depth(), 0);
        }));
    }

    for (idx, h) in handles.into_iter().enumerate() {
        h.join()
            .unwrap_or_else(|e| panic!("16-thread stress worker {idx} panicked: {e:?}"));
    }

    let elapsed_s = t_stress.elapsed().as_secs_f64();
    let drained = drain_retired_occt_resources();
    let ret = occt_retirement_telemetry();
    let gprof = occt_global_mutex_profile();

    assert_eq!(
        ret.pending_count, 0,
        "drain_retired_occt_resources() must leave pending_count == 0 (got {})",
        ret.pending_count
    );
    assert_eq!(
        ret.pending_bytes, 0,
        "drain_retired_occt_resources() must leave pending_bytes == 0 (got {})",
        ret.pending_bytes
    );
    assert!(
        cancel_hits.load(Ordering::Relaxed) >= 1,
        "16-thread stress must observe at least 1 real mid-flight cooperative cancellation"
    );

    eprintln!(
        "MIXED_16T_CORE_PARITY: PASS wall={:.2}s cancel_hits={} cancel_wait_events={} global_acq={} global_contended={} global_cancel_waits={} global_max_wait_ms={:.2} drained={} deferred_total={} pending={}",
        elapsed_s,
        cancel_hits.load(Ordering::Relaxed),
        cancel_wait_events.load(Ordering::Relaxed),
        gprof.acquisitions,
        gprof.contended,
        gprof.cancelled_waits,
        gprof.max_wait_ns as f64 / 1_000_000.0,
        drained,
        ret.deferred_total,
        ret.pending_count,
    );
}

// ============================================================================
// TEST 3: `occt_thread_mutex_profile()` vs. `occt_mutex_profile()` Isolation
//         & Cancelled Lock-Wait Accounting under Core Rebuilds
// ============================================================================

#[test]
fn per_thread_vs_global_occt_mutex_profile_and_cancelled_wait_accounting() {
    let _lab_guard = lock_lab_global_state();
    let _ = drain_retired_occt_resources();

    // Prepare a deterministic heavy multi-hole solid whose fine tessellation holds OCCT lock ~200-350 ms
    let holder_plate =
        BrepSolid::make_box([120.0, 120.0, 16.0], [0.0, 0.0, 0.0]).expect("holder plate");
    let mut holes = Vec::new();
    for ix in 0..4 {
        for iy in 0..4 {
            let x = 20.0 + (ix as f64) * 26.0;
            let y = 20.0 + (iy as f64) * 26.0;
            holes.push(
                BrepSolid::make_cylinder(5.5, 22.0, [x, y, -3.0], [0.0, 0.0, 1.0])
                    .expect("holder hole"),
            );
        }
    }
    let hole_refs: Vec<&BrepSolid> = holes.iter().collect();
    let holder_solid = holder_plate.cut_many(&hole_refs).expect("holder cut_many");
    let victim_doc = build_heavy_hole_plate_doc("C18B_TelemetryVictim");

    let _ = drain_retired_occt_resources();
    reset_occt_mutex_profile();

    let holder_entered = Arc::new(AtomicBool::new(false));
    let victim_queued_tok = CancellationToken::new();

    // Thread 1: Pure-Rust 2D Sketch thread running concurrently (must stay 0 OCCT acquisitions/wait!)
    let sketch_entered = Arc::clone(&holder_entered);
    let sketch_handle = thread::spawn(move || {
        reset_occt_thread_mutex_profile();
        while !sketch_entered.load(Ordering::Acquire) {
            thread::yield_now();
        }
        for _ in 0..15 {
            let r = run_sketch_solver_workload();
            assert_eq!(r.status, SolveStatus::FullyDefined);
        }
        occt_thread_mutex_profile()
    });

    // Thread 2: Long OCCT lock holder
    let h_flag = Arc::clone(&holder_entered);
    let holder_handle = thread::spawn(move || {
        reset_occt_thread_mutex_profile();
        h_flag.store(true, Ordering::Release);
        let m = holder_solid.tessellate(0.008, 0.03);
        assert!(!m.indices.is_empty());
        occt_thread_mutex_profile()
    });

    // Wait until holder is definitely inside `tessellate(0.008, 0.03)` holding `g_occt_kernel_mutex`
    while !holder_entered.load(Ordering::Acquire) {
        thread::yield_now();
    }
    thread::sleep(Duration::from_millis(20));

    // Thread 3: Cancellable PartDocument rebuild that queues behind the holder, then gets cancelled
    let v_tok = victim_queued_tok.clone();
    let victim_entered = Arc::new(AtomicBool::new(false));
    let v_flag = Arc::clone(&victim_entered);
    let victim_handle = thread::spawn(move || {
        reset_occt_thread_mutex_profile();
        let mut cache = RebuildCache::default();
        v_flag.store(true, Ordering::Release);
        let out = victim_doc.rebuild_incremental_cancellable(&mut cache, 0.15, Some(&v_tok));
        let done_at = Instant::now();
        (out.cancelled, done_at, occt_thread_mutex_profile())
    });

    while !victim_entered.load(Ordering::Acquire) {
        thread::yield_now();
    }
    // Let victim queue on `FairOcctMutex` for ~35 ms before cancelling
    thread::sleep(Duration::from_millis(35));
    let t_cancel = Instant::now();
    victim_queued_tok.cancel();

    let (was_cancelled, victim_done_at, victim_prof) = victim_handle.join().expect("victim join");
    let cancel_reaction_ms = victim_done_at
        .saturating_duration_since(t_cancel)
        .as_secs_f64()
        * 1000.0;
    let sketch_prof = sketch_handle.join().expect("sketch join");
    let holder_prof = holder_handle.join().expect("holder join");
    let global_legacy = occt_mutex_profile();
    let global_full = occt_global_mutex_profile();

    let _ = drain_retired_occt_resources();
    assert_eq!(occt_retirement_telemetry().pending_count, 0);

    // 1. Thread-local separation: pure-Rust thread has ZERO OCCT mutex stats despite global contention
    assert_eq!(sketch_prof.acquisitions, 0);
    assert_eq!(sketch_prof.contended, 0);
    assert_eq!(sketch_prof.total_wait_ns, 0);
    assert_eq!(sketch_prof.cancelled_waits, 0);
    assert_eq!(sketch_prof.total_hold_ns, 0);

    // 2. Holder recorded real hold duration cleanly
    assert!(holder_prof.acquisitions >= 1);
    assert!(holder_prof.total_hold_ns > 10_000_000); // > 10 ms

    // 3. Victim cancelled rapidly while queued & recorded exact cancelled wait in BOTH TLS and global!
    assert!(
        was_cancelled,
        "victim queued behind long holder must cancel cleanly"
    );
    assert!(
        cancel_reaction_ms < 100.0,
        "event-driven queued cancel reaction must be fast, got {cancel_reaction_ms:.2} ms"
    );
    assert!(
        victim_prof.cancelled_waits >= 1,
        "victim TLS profile must count cancelled_waits >= 1 (got {:?})",
        victim_prof
    );
    assert!(
        victim_prof.cancelled_wait_ns >= 10_000_000,
        "victim TLS profile must record >= 10 ms cancelled_wait_ns (got {:?})",
        victim_prof
    );
    assert!(victim_prof.total_wait_ns >= victim_prof.cancelled_wait_ns);
    assert!(victim_prof.contended >= victim_prof.cancelled_waits);

    // 4. Global profile & backward-compatible `occt_mutex_profile()` include the cancelled wait (0 blind spot!)
    assert!(global_full.cancelled_waits >= victim_prof.cancelled_waits);
    assert!(global_full.cancelled_wait_ns >= victim_prof.cancelled_wait_ns);
    assert!(global_full.total_wait_ns >= victim_prof.total_wait_ns);
    assert!(global_legacy.contended >= victim_prof.cancelled_waits);
    assert!(global_legacy.total_wait_ns >= victim_prof.cancelled_wait_ns);
    assert!(global_legacy.max_wait_ns >= victim_prof.cancelled_wait_ns);

    eprintln!(
        "TELEMETRY_ISOLATION_AND_CANCEL_WAIT: PASS reaction_ms={:.3} sketch_acq={} holder_hold_ms={:.2} victim_cancel_waits={} victim_cancel_wait_ms={:.2} global_wait_ms={:.2} global_cancel_wait_ms={:.2}",
        cancel_reaction_ms,
        sketch_prof.acquisitions,
        holder_prof.total_hold_ns as f64 / 1_000_000.0,
        victim_prof.cancelled_waits,
        victim_prof.cancelled_wait_ns as f64 / 1_000_000.0,
        global_legacy.total_wait_ns as f64 / 1_000_000.0,
        global_full.cancelled_wait_ns as f64 / 1_000_000.0,
    );
}
