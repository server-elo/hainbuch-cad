//! Cycle 9 Deep Adversarial 3D B-Rep Edit-Sequence & TNP Audit Laboratory (`v19.15`).
//!
//! Strictly deeper and distinct from Cycle 6's `boolean_3d_fuzz_lab.rs`:
//! exercises full multi-step parametric `PartDocument` edit chains (`rebuild`, `RebuildCache`,
//! `TnpRegistry`, `UndoHistory`, `.hcad` + `.hcproj` Save/Reopen, and post-reopen parameter edits)
//! across four genuinely tough B-Rep / TNP failure regimes:
//!
//! - **Regime A (`regime_a_*`)**: Tangential (`gap = 0`) & near-coincident (`+1e-2`, `+1e-3`,
//!   `-1e-3 mm`) cylindrical-to-planar boolean edit sweeps, coaxial equal-radius fuse/cut transitions,
//!   and grazing boss-on-cylinder intersections verified against exact analytical volumes and
//!   independent direct OCCT construction.
//! - **Regime B (`regime_b_*`)**: Ultra-thin residual workholding webs (`0.50 -> 0.25 -> 0.15 ->
//!   0.25 -> 0.50 mm` radial & axial webs between counterbored holes, inner bore, and outer step)
//!   plus multi-step thin `Shell` + pocket parametric edit sequences with Undo/Redo, `.hcad`/`.hcproj`
//!   Save/Reopen, post-reopen edits, and TNP `FaceId` + `FaceSignature` survival.
//! - **Regime C (`regime_c_*`)**: 3-edge trihedral corner fillets (verified against exact analytical
//!   corner volume), unequal-radius adjacent fillet chains (`R3.0` meeting `R1.0`), fillet-on-boolean-
//!   cut-edge followed by downstream face splits, coplanar `UnifySameDomain` topology merges, and
//!   physically impossible over-radius fillets (`R > wall`) verifying strict fail-closed diagnostics
//!   and atomic rollback.
//! - **Regime D (`regime_d_*`)**: Full multi-feature parametric edit chains (`ExtrudeBoss` +
//!   `ExtrudeCut` + `HoleWizard` + TNP `Fillet` + TNP `Chamfer` + TNP `SketchOnFace` + parameter
//!   edits + Undo/Redo + `.hcad`/`.hcproj` Save/Reopen + post-reopen edits) evaluated natively at
//!   `0 m`, `250 m` (`250,000 mm`), and `750 m` (`750,000 mm`) world coordinates, verifying volume
//!   invariance (`rel_err < 1e-6`), exact centroid translation invariance, outward solid orientation,
//!   and TNP `FaceId` + `FaceSignature` parity across `0 m / 250 m / 750 m`.

use hainbuch_core::document::{FeatureKind, PartDocument};
use hainbuch_core::eval::{DiagCode, RebuildCache, RebuildOutput, Severity};
use hainbuch_core::evidence::ContentHash;
use hainbuch_core::naming::{EdgeSignature, FaceSignature};
use hainbuch_core::params::{GlobalParameter, ParameterBinding};
use hainbuch_core::project::ProjectPackage;
use hainbuch_core::tnp::{
    TnpEdgeKey, TnpFaceKey, TnpRegistry, TnpResolutionOutcome, TnpResolutionPolicy, TnpRole,
};
use hainbuch_core::{BasePlane, FeatureId, PlaneRef, UndoHistory};
use hainbuch_kernel::BrepSolid;
use hainbuch_sketch::Sketch2D;
use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::{FRAC_PI_4, PI};
use std::path::PathBuf;
use std::sync::atomic::{AtomicU64, Ordering};
use std::time::Instant;

const DEFAULT_MAX_BREP_TOL_MM: f64 = 5e-4;
const THIN_WALL_MAX_BREP_TOL_MM: f64 = 1e-3;

// ---------------------------------------------------------------------------
// RAII Scratch Directory for `.hcad` & `.hcproj` Save/Reopen Round-Trips
// ---------------------------------------------------------------------------

struct TempDirGuard {
    path: PathBuf,
}

impl TempDirGuard {
    fn new(tag: &str) -> Self {
        static SEQ: AtomicU64 = AtomicU64::new(1);
        let id = SEQ.fetch_add(1, Ordering::Relaxed);
        let path = std::env::temp_dir().join(format!(
            "hainbuch_adv_brep_{tag}_{}_{id}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&path);
        std::fs::create_dir_all(&path).expect("create temp dir for adversarial B-Rep test");
        Self { path }
    }
}

impl Drop for TempDirGuard {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.path);
    }
}

// ---------------------------------------------------------------------------
// Sketch Builders
// ---------------------------------------------------------------------------

fn make_rect_sketch(x0: f64, y0: f64, w: f64, h: f64) -> Sketch2D {
    let mut sk = Sketch2D::new();
    sk.add_constrained_rect(x0, y0, w, h);
    sk
}

fn make_circle_sketch(cx: f64, cy: f64, r: f64) -> Sketch2D {
    let mut sk = Sketch2D::new();
    sk.add_circle(cx, cy, r, false);
    sk
}

fn make_polygon_sketch(pts: &[[f64; 2]]) -> Sketch2D {
    let mut sk = Sketch2D::new();
    let pids: Vec<_> = pts.iter().map(|p| sk.add_point(p[0], p[1], true)).collect();
    for i in 0..pids.len() {
        sk.add_line(pids[i], pids[(i + 1) % pids.len()], false);
    }
    sk
}

fn set_param(doc: &mut PartDocument, name: &str, expr: &str) {
    if let Some(p) = doc.parameters.iter_mut().find(|p| p.name == name) {
        p.expr = expr.to_string();
    } else {
        doc.parameters.push(GlobalParameter::new(name, expr));
    }
}

fn bind_param(doc: &mut PartDocument, feature_id: FeatureId, field: &str, expr: &str) {
    doc.parameter_bindings.push(ParameterBinding {
        feature_id,
        field: field.to_string(),
        expr: expr.to_string(),
    });
}

// ---------------------------------------------------------------------------
// Strict B-Rep, Orientation, TNP, Undo/Redo & Save/Reopen Verifiers
// ---------------------------------------------------------------------------

#[derive(Debug, Clone)]
struct SolidMetrics {
    volume_mm3: f64,
    surface_area_mm2: f64,
    center_of_mass: [f64; 3],
    num_faces: u32,
    num_edges: u32,
    num_solids: u32,
    max_tol_mm: f64,
}

fn verify_brep_solid_strict(
    solid: &BrepSolid,
    label: &str,
    max_tol_limit_mm: f64,
) -> Result<SolidMetrics, String> {
    let val = solid.validate_geometry_report();
    if !val.is_valid {
        return Err(format!(
            "{label}: BRepCheck_Analyzer failed (is_valid=false, open_shells={}, solids={}, issues={:?})",
            val.open_shell_count, val.solid_count, val.issues
        ));
    }
    if val.open_shell_count != 0 {
        return Err(format!(
            "{label}: open_shell_count={} (expected 0)",
            val.open_shell_count
        ));
    }
    if val.solid_count == 0 {
        return Err(format!("{label}: solid_count=0 (no solid generated)"));
    }

    let q = solid.audit_operation_quality(None, label, true);
    if !q.topology_valid || !q.watertight || q.self_intersection_risk {
        return Err(format!(
            "{label}: audit_operation_quality failed (topology_valid={}, watertight={}, self_intersection_risk={}, warnings={:?})",
            q.topology_valid, q.watertight, q.self_intersection_risk, q.warnings
        ));
    }
    if !q.volume_after_mm3.is_finite() || q.volume_after_mm3 <= 0.0 {
        return Err(format!(
            "{label}: non-positive or non-finite outward volume {}",
            q.volume_after_mm3
        ));
    }

    let max_tol_mm = solid.max_local_tolerance_mm();
    if !max_tol_mm.is_finite() || max_tol_mm > max_tol_limit_mm {
        return Err(format!(
            "{label}: max_local_tolerance_mm={max_tol_mm:.3e} exceeded limit {max_tol_limit_mm:.3e}"
        ));
    }

    let mp = solid.mass_properties();
    if !mp.volume_mm3.is_finite()
        || mp.volume_mm3 <= 0.0
        || !mp.surface_area_mm2.is_finite()
        || mp.surface_area_mm2 <= 0.0
        || !mp.center_of_mass.iter().all(|v| v.is_finite())
        || mp.num_solids == 0
    {
        return Err(format!(
            "{label}: invalid mass_properties (vol={}, area={}, com={:?}, solids={})",
            mp.volume_mm3, mp.surface_area_mm2, mp.center_of_mass, mp.num_solids
        ));
    }

    let vol_diff = (mp.volume_mm3 - q.volume_after_mm3).abs();
    let vol_tol = 1e-3_f64.max(1e-4 * q.volume_after_mm3);
    if vol_diff > vol_tol {
        return Err(format!(
            "{label}: mass_properties volume ({:.6}) diverged from audit volume ({:.6}) by {vol_diff:.3e}",
            mp.volume_mm3, q.volume_after_mm3
        ));
    }

    Ok(SolidMetrics {
        volume_mm3: mp.volume_mm3,
        surface_area_mm2: mp.surface_area_mm2,
        center_of_mass: mp.center_of_mass,
        num_faces: mp.num_faces,
        num_edges: mp.num_edges,
        num_solids: mp.num_solids,
        max_tol_mm,
    })
}

fn assert_tnp_strict_complete(out: &RebuildOutput, label: &str) {
    let issues = out
        .tnp_registry
        .completeness_issues(out.mass_props.num_faces as usize, Some(&out.mesh));
    assert!(
        issues.is_empty(),
        "{label}: TnpRegistry completeness_issues non-empty: {issues:?}"
    );
    // Every live face key must resolve back to its exact face ID under ExactOne
    for (&fid, key) in &out.tnp_registry.face_id_to_key {
        let outcome = out
            .tnp_registry
            .resolve_face_with_policy(key, TnpResolutionPolicy::ExactOne);
        assert_eq!(
            outcome,
            TnpResolutionOutcome::Resolved(vec![fid]),
            "{label}: live TnpFaceKey {key} failed round-trip ExactOne resolution (expected fid={fid})"
        );
    }
}

fn assert_tnp_registries_equal(expected: &TnpRegistry, actual: &TnpRegistry, ctx: &str) {
    assert_eq!(
        ContentHash::from_json(expected),
        ContentHash::from_json(actual),
        "{ctx}: TnpRegistry ContentHash mismatch"
    );
    assert_eq!(
        expected.face_id_to_key, actual.face_id_to_key,
        "{ctx}: face_id_to_key mismatch"
    );
    assert_eq!(
        expected.key_to_face_ids, actual.key_to_face_ids,
        "{ctx}: key_to_face_ids mismatch"
    );
    assert_eq!(
        expected.edge_id_to_key, actual.edge_id_to_key,
        "{ctx}: edge_id_to_key mismatch"
    );
    assert_eq!(
        expected.key_to_edge_ids, actual.key_to_edge_ids,
        "{ctx}: key_to_edge_ids mismatch"
    );
    assert_eq!(
        expected.split_ancestry, actual.split_ancestry,
        "{ctx}: split_ancestry mismatch"
    );
    assert_eq!(
        expected.merge_ancestry, actual.merge_ancestry,
        "{ctx}: merge_ancestry mismatch"
    );
}

#[derive(Clone)]
struct EditSnapshot {
    label: String,
    doc_hash: ContentHash,
    brep_sha256: String,
    volume_bits: u64,
    num_faces: u32,
    num_edges: u32,
    tnp_registry: TnpRegistry,
}

fn capture_snapshot(
    doc: &PartDocument,
    cache: &mut RebuildCache,
    label: &str,
    max_tol_mm: f64,
) -> (EditSnapshot, RebuildOutput, SolidMetrics) {
    let out = doc.rebuild_incremental(cache, 0.35);
    assert!(
        !out.has_errors(),
        "{label}: rebuild_incremental had errors: {:?}",
        out.diagnostics
    );
    let solid = out
        .solid
        .as_ref()
        .unwrap_or_else(|| panic!("{label}: rebuild produced no solid"));
    let metrics =
        verify_brep_solid_strict(solid, label, max_tol_mm).unwrap_or_else(|e| panic!("{e}"));
    assert_tnp_strict_complete(&out, label);
    let sha = solid
        .canonical_brep_sha256()
        .unwrap_or_else(|e| panic!("{label}: canonical_brep_sha256 failed: {e}"));

    // Cold parity check
    let cold = doc.rebuild(0.35);
    assert!(
        !cold.has_errors(),
        "{label}: cold rebuild had errors: {:?}",
        cold.diagnostics
    );
    let cold_sha = cold
        .solid
        .as_ref()
        .expect("cold solid")
        .canonical_brep_sha256()
        .expect("cold sha");
    assert_eq!(
        cold_sha, sha,
        "{label}: incremental vs cold canonical_brep_sha256 mismatch"
    );
    assert_tnp_registries_equal(
        &cold.tnp_registry,
        &out.tnp_registry,
        &format!("{label} cold vs inc"),
    );

    let snap = EditSnapshot {
        label: label.to_string(),
        doc_hash: ContentHash::from_json(doc),
        brep_sha256: sha,
        volume_bits: metrics.volume_mm3.to_bits(),
        num_faces: metrics.num_faces,
        num_edges: metrics.num_edges,
        tnp_registry: out.tnp_registry.clone(),
    };
    (snap, out, metrics)
}

fn verify_full_undo_redo(
    mut doc: PartDocument,
    history: &mut UndoHistory,
    cache: &mut RebuildCache,
    snapshots: &[EditSnapshot],
    ctx: &str,
) -> PartDocument {
    assert!(
        snapshots.len() >= 2,
        "{ctx}: need >=2 snapshots for undo/redo"
    );
    // Unwind all the way to snapshot 0
    for k in (0..snapshots.len() - 1).rev() {
        doc = history
            .undo(doc)
            .unwrap_or_else(|| panic!("{ctx}: undo to step {k} returned None"));
        let exp = &snapshots[k];
        assert_eq!(
            ContentHash::from_json(&doc),
            exp.doc_hash,
            "{ctx}: undo[{k}] ({}) doc ContentHash mismatch",
            exp.label
        );
        let out = doc.rebuild_incremental(cache, 0.35);
        assert!(
            !out.has_errors(),
            "{ctx}: undo[{k}] ({}) rebuild errors: {:?}",
            exp.label,
            out.diagnostics
        );
        let solid = out.solid.as_ref().expect("undo solid");
        assert_eq!(
            solid.canonical_brep_sha256().expect("undo sha"),
            exp.brep_sha256,
            "{ctx}: undo[{k}] ({}) B-Rep SHA-256 mismatch",
            exp.label
        );
        assert_eq!(
            out.mass_props.volume_mm3.to_bits(),
            exp.volume_bits,
            "{ctx}: undo[{k}] ({}) volume not bit-identical",
            exp.label
        );
        assert_eq!(out.mass_props.num_faces, exp.num_faces);
        assert_eq!(out.mass_props.num_edges, exp.num_edges);
        assert_tnp_registries_equal(
            &exp.tnp_registry,
            &out.tnp_registry,
            &format!("{ctx} undo[{k}] ({})", exp.label),
        );
    }

    // Wind all the way forward again
    for exp in snapshots.iter().skip(1) {
        doc = history
            .redo(doc)
            .unwrap_or_else(|| panic!("{ctx}: redo ({}) returned None", exp.label));
        assert_eq!(
            ContentHash::from_json(&doc),
            exp.doc_hash,
            "{ctx}: redo ({}) doc ContentHash mismatch",
            exp.label
        );
        let out = doc.rebuild_incremental(cache, 0.35);
        assert!(
            !out.has_errors(),
            "{ctx}: redo ({}) rebuild errors: {:?}",
            exp.label,
            out.diagnostics
        );
        let solid = out.solid.as_ref().expect("redo solid");
        assert_eq!(
            solid.canonical_brep_sha256().expect("redo sha"),
            exp.brep_sha256,
            "{ctx}: redo ({}) B-Rep SHA-256 mismatch",
            exp.label
        );
        assert_eq!(
            out.mass_props.volume_mm3.to_bits(),
            exp.volume_bits,
            "{ctx}: redo ({}) volume not bit-identical",
            exp.label
        );
        assert_eq!(out.mass_props.num_faces, exp.num_faces);
        assert_eq!(out.mass_props.num_edges, exp.num_edges);
        assert_tnp_registries_equal(
            &exp.tnp_registry,
            &out.tnp_registry,
            &format!("{ctx} redo ({})", exp.label),
        );
    }
    doc
}

fn verify_save_reopen_and_post_edit<FEdit, FCheck>(
    doc: &PartDocument,
    baseline_snap: &EditSnapshot,
    tag: &str,
    max_tol_mm: f64,
    post_edit: FEdit,
    verify_post: FCheck,
) where
    FEdit: Fn(&mut PartDocument),
    FCheck: Fn(&PartDocument, &RebuildOutput, &SolidMetrics),
{
    let tmp = TempDirGuard::new(tag);

    // 1. Native `.hcad` Save -> Reopen -> Bit-identical rebuild + post-reopen edit
    let hcad_path = tmp.path.join(format!("{tag}.hcad"));
    doc.save_to_file(&hcad_path)
        .unwrap_or_else(|e| panic!("{tag}: save_to_file(.hcad) failed: {e}"));
    let mut reopened_hcad = PartDocument::load_from_file(&hcad_path)
        .unwrap_or_else(|e| panic!("{tag}: load_from_file(.hcad) failed: {e}"));
    assert_eq!(
        ContentHash::from_json(&reopened_hcad),
        baseline_snap.doc_hash,
        "{tag}: .hcad reopened doc ContentHash mismatch"
    );
    let hcad_out = reopened_hcad.rebuild(0.35);
    assert!(
        !hcad_out.has_errors(),
        "{tag}: .hcad reopened rebuild failed: {:?}",
        hcad_out.diagnostics
    );
    let hcad_solid = hcad_out.solid.as_ref().expect(".hcad reopened solid");
    assert_eq!(
        hcad_solid.canonical_brep_sha256().expect("hcad sha"),
        baseline_snap.brep_sha256,
        "{tag}: .hcad reopened B-Rep SHA-256 mismatch"
    );
    assert_eq!(
        hcad_out.mass_props.volume_mm3.to_bits(),
        baseline_snap.volume_bits,
        "{tag}: .hcad reopened volume not bit-identical"
    );
    assert_tnp_registries_equal(
        &baseline_snap.tnp_registry,
        &hcad_out.tnp_registry,
        &format!("{tag} .hcad reopened"),
    );

    post_edit(&mut reopened_hcad);
    let hcad_post = reopened_hcad.rebuild(0.35);
    assert!(
        !hcad_post.has_errors(),
        "{tag}: .hcad post-reopen edit failed: {:?}",
        hcad_post.diagnostics
    );
    let hcad_post_metrics = verify_brep_solid_strict(
        hcad_post.solid.as_ref().expect(".hcad post solid"),
        &format!("{tag}_hcad_post_edit"),
        max_tol_mm,
    )
    .unwrap_or_else(|e| panic!("{e}"));
    assert_tnp_strict_complete(&hcad_post, &format!("{tag}_hcad_post_edit"));
    verify_post(&reopened_hcad, &hcad_post, &hcad_post_metrics);

    // 2. Portable `.hcproj` Save -> Reopen -> Bit-identical rebuild + post-reopen edit
    let hcproj_path = tmp.path.join(format!("{tag}.hcproj"));
    let extract_dir = tmp.path.join("extract");
    let pkg = ProjectPackage::from_part(doc.clone(), None, None);
    pkg.save_hcproj(&hcproj_path)
        .unwrap_or_else(|e| panic!("{tag}: save_hcproj failed: {e}"));
    let mut reopened_pkg = ProjectPackage::open_hcproj(&hcproj_path, &extract_dir)
        .unwrap_or_else(|e| panic!("{tag}: open_hcproj failed: {e}"));
    assert_eq!(
        ContentHash::from_json(&reopened_pkg.part),
        baseline_snap.doc_hash,
        "{tag}: .hcproj reopened doc ContentHash mismatch"
    );
    let proj_out = reopened_pkg.part.rebuild(0.35);
    assert!(
        !proj_out.has_errors(),
        "{tag}: .hcproj reopened rebuild failed: {:?}",
        proj_out.diagnostics
    );
    let proj_solid = proj_out.solid.as_ref().expect(".hcproj reopened solid");
    assert_eq!(
        proj_solid.canonical_brep_sha256().expect("proj sha"),
        baseline_snap.brep_sha256,
        "{tag}: .hcproj reopened B-Rep SHA-256 mismatch"
    );
    assert_eq!(
        proj_out.mass_props.volume_mm3.to_bits(),
        baseline_snap.volume_bits,
        "{tag}: .hcproj reopened volume not bit-identical"
    );
    assert_tnp_registries_equal(
        &baseline_snap.tnp_registry,
        &proj_out.tnp_registry,
        &format!("{tag} .hcproj reopened"),
    );

    post_edit(&mut reopened_pkg.part);
    let proj_post = reopened_pkg.part.rebuild(0.35);
    assert!(
        !proj_post.has_errors(),
        "{tag}: .hcproj post-reopen edit failed: {:?}",
        proj_post.diagnostics
    );
    let proj_post_metrics = verify_brep_solid_strict(
        proj_post.solid.as_ref().expect(".hcproj post solid"),
        &format!("{tag}_hcproj_post_edit"),
        max_tol_mm,
    )
    .unwrap_or_else(|e| panic!("{e}"));
    assert_tnp_strict_complete(&proj_post, &format!("{tag}_hcproj_post_edit"));
    verify_post(&reopened_pkg.part, &proj_post, &proj_post_metrics);
    assert_eq!(
        proj_post
            .solid
            .as_ref()
            .unwrap()
            .canonical_brep_sha256()
            .unwrap(),
        hcad_post
            .solid
            .as_ref()
            .unwrap()
            .canonical_brep_sha256()
            .unwrap(),
        "{tag}: .hcad vs .hcproj post-reopen edit diverged!"
    );
}

fn find_face_by_tnp_role(
    reg: &TnpRegistry,
    feature_id: FeatureId,
    role: TnpRole,
) -> Option<(u32, TnpFaceKey)> {
    reg.face_id_to_key
        .iter()
        .find(|(_, k)| k.feature_id == feature_id && k.role == role)
        .map(|(&fid, k)| (fid, k.clone()))
}

fn face_signature_for_id(out: &RebuildOutput, fid: u32) -> FaceSignature {
    let f = out
        .mesh
        .faces
        .iter()
        .find(|f| f.id == fid)
        .unwrap_or_else(|| panic!("face_id {fid} missing from RenderMesh"));
    FaceSignature::from(f)
}

fn edge_signature_for_id(out: &RebuildOutput, eid: u32) -> EdgeSignature {
    let e = out
        .mesh
        .edges
        .iter()
        .find(|e| e.id == eid)
        .unwrap_or_else(|| panic!("edge_id {eid} missing from RenderMesh"));
    EdgeSignature::from(e)
}

// ===========================================================================
// REGIME A: Tangential & Near-Coincident Booleans (Parametric + Analytical)
// ===========================================================================

/// Exact analytical volume for a `[W, H, D]` block cut through Y by a vertical cylinder of radius
/// `r` whose closest wall gap to the `+X` face is `gap_mm` (`gap > 0`: thin wall; `gap = 0`:
/// internally tangent; `gap < 0`: cylinder breaks through `+X` face by `d = -gap`).
fn analytical_tangent_bore_volume(w: f64, h: f64, d: f64, r: f64, gap_mm: f64) -> f64 {
    let v_block = w * h * d;
    let cyl_area_removed = if gap_mm >= 0.0 {
        PI * r * r
    } else {
        let break_d = -gap_mm;
        let seg_area = r * r * ((r - break_d) / r).acos()
            - (r - break_d) * (2.0 * r * break_d - break_d * break_d).sqrt();
        PI * r * r - seg_area
    };
    v_block - cyl_area_removed * h
}

#[test]
fn regime_a_tangential_near_coincident_coaxial_and_grazing_booleans() {
    let t0 = Instant::now();

    // -----------------------------------------------------------------------
    // A1: Parametric Bore Tangent / Near-Coincident Sweep on Planar Outer Face
    //     gap in { +0.01 mm, +0.001 mm, 0.0 mm, -0.001 mm } + Undo/Redo + Save/Reopen
    // -----------------------------------------------------------------------
    let (w, h, d, r_bore) = (50.0, 30.0, 40.0, 8.0);
    let mut doc = PartDocument::empty("RegimeA_NearCoincidentBore");
    let sk_base = doc.push_feature(
        "BaseRect",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: make_rect_sketch(-0.5 * w, -0.5 * d, w, d),
        },
    );
    let ext_base = doc.push_feature(
        "BaseBlock",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_base,
            depth_mm: h,
            symmetric: false,
            reverse: false,
        },
    );
    // Use HoleWizard with x_mm driven by GlobalParameter("gap_mm"): x = (W/2 - R) - gap
    let hole_id = doc.push_feature(
        "TangentProbeHole",
        FeatureKind::HoleWizard {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            x_mm: 0.5 * w - r_bore - 0.01,
            y_mm: 0.0,
            diameter_mm: 2.0 * r_bore,
            depth_mm: h,
            through_all: true,
            counterbore_dia_mm: 0.0,
            counterbore_depth_mm: 0.0,
            thread_designation: None,
            countersink_dia_mm: 0.0,
            countersink_angle_deg: 90.0,
            modeled_thread_3d: false,
        },
    );
    doc.parameters.push(GlobalParameter::new("gap_mm", "0.01"));
    bind_param(&mut doc, hole_id, "x_mm", "17.0 - gap_mm");

    let mut history = UndoHistory::default();
    let mut cache = RebuildCache::default();
    let mut snapshots: Vec<EditSnapshot> = Vec::new();
    let mut a1_summary = Vec::new();

    // Sweep gap: +0.01 -> +0.001 -> 0.0 -> -0.001 -> +0.01 mm
    for (step_idx, &(gap_str, gap_val)) in [
        ("0.01", 0.01_f64),
        ("0.001", 0.001_f64),
        ("0.0", 0.0_f64),
        ("-0.001", -0.001_f64),
        ("0.01", 0.01_f64),
    ]
    .iter()
    .enumerate()
    {
        if step_idx > 0 {
            history.push(doc.clone());
            set_param(&mut doc, "gap_mm", gap_str);
        }
        let label = format!("A1_gap_{gap_str}mm_step{step_idx}");
        let v_exact = analytical_tangent_bore_volume(w, h, d, r_bore, gap_val);
        let out = doc.rebuild_incremental(&mut cache, 0.35);

        if out.has_errors() {
            // If a strictly degenerate pinch/breakthrough fails closed, verify atomic rollback
            // preserves exact untouched base solid and NEVER emits corrupted geometry!
            assert!(
                gap_val <= 0.001,
                "{label}: non-degenerate gap={gap_val} MUST NOT fail: {:?}",
                out.diagnostics
            );
            let solid = out.solid.as_ref().expect("atomic rollback solid");
            let m = verify_brep_solid_strict(solid, &label, THIN_WALL_MAX_BREP_TOL_MM)
                .unwrap_or_else(|e| panic!("{e}"));
            assert!(
                (m.volume_mm3 - w * h * d).abs() < 1e-2,
                "{label}: failed cut corrupted base solid volume: {:.4} vs {:.4}",
                m.volume_mm3,
                w * h * d
            );
            a1_summary.push(format!("gap={gap_str}:FAIL_CLOSED(rollback_ok)"));
            // Still capture consistent snapshot for undo/redo only if valid; pop history push
            if step_idx > 0 {
                doc = history.undo(doc).expect("revert failed step");
                set_param(&mut doc, "gap_mm", "0.01");
            }
            continue;
        }

        let (snap, _out_checked, metrics) =
            capture_snapshot(&doc, &mut cache, &label, THIN_WALL_MAX_BREP_TOL_MM);
        let rel_err = ((metrics.volume_mm3 - v_exact) / v_exact).abs();
        assert!(
            rel_err < 1e-5,
            "{label}: analytical volume mismatch: got={:.6} vs exact={v_exact:.6} (rel={rel_err:.3e})",
            metrics.volume_mm3
        );
        // Verify BaseBlock CapTop survived in TNP registry
        let cap_top_present = snap
            .tnp_registry
            .face_id_to_key
            .values()
            .any(|k| k.feature_id == ext_base && k.role == TnpRole::CapTop);
        assert!(cap_top_present, "{label}: BaseBlock CapTop lost from TNP");
        a1_summary.push(format!(
            "gap={gap_str}:OK(rel={rel_err:.2e},F={},tol={:.1e})",
            metrics.num_faces, metrics.max_tol_mm
        ));
        snapshots.push(snap);
    }

    // Undo/Redo round-trip across ALL succeeded near-coincident transitions
    doc = verify_full_undo_redo(doc, &mut history, &mut cache, &snapshots, "RegimeA1");
    let final_snap = snapshots.last().expect("final A1 snap");
    verify_save_reopen_and_post_edit(
        &doc,
        final_snap,
        "regime_a1_near_coincident",
        THIN_WALL_MAX_BREP_TOL_MM,
        |d_edit| {
            set_param(d_edit, "gap_mm", "0.005");
        },
        |_d_post, _out_post, m_post| {
            let v_exp = analytical_tangent_bore_volume(w, h, d, r_bore, 0.005);
            let rel = ((m_post.volume_mm3 - v_exp) / v_exp).abs();
            assert!(
                rel < 1e-5,
                "A1 post-reopen gap=0.005 vol mismatch: {:.6} vs {v_exp:.6} (rel={rel:.3e})",
                m_post.volume_mm3
            );
        },
    );

    // -----------------------------------------------------------------------
    // A2: Coaxial Equal-Radius Fuse & Cut Transitions (Parametric + Merge Check)
    // -----------------------------------------------------------------------
    let mut doc_coax = PartDocument::empty("RegimeA2_CoaxialEqualRadius");
    let sk_c1 = doc_coax.push_feature(
        "CylBaseSk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: make_circle_sketch(0.0, 0.0, 20.0),
        },
    );
    let c1_id = doc_coax.push_feature(
        "CylBase",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_c1,
            depth_mm: 20.0,
            symmetric: false,
            reverse: false,
        },
    );
    let sk_c2 = doc_coax.push_feature(
        "CylTopFlushSk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 20.0),
            plane_feature_id: None,
            sketch: make_circle_sketch(0.0, 0.0, 20.0),
        },
    );
    let _c2_id = doc_coax.push_feature(
        "CylTopFlush",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_c2,
            depth_mm: 20.0,
            symmetric: false,
            reverse: false,
        },
    );
    let out_flush = doc_coax.rebuild(0.35);
    assert!(
        !out_flush.has_errors(),
        "A2 coaxial equal-radius flush fuse failed: {:?}",
        out_flush.diagnostics
    );
    let m_flush = verify_brep_solid_strict(
        out_flush.solid.as_ref().unwrap(),
        "A2_CoaxialFlushFuse",
        DEFAULT_MAX_BREP_TOL_MM,
    )
    .unwrap_or_else(|e| panic!("{e}"));
    let v_flush_exact = PI * 20.0_f64.powi(2) * 40.0;
    assert!(
        ((m_flush.volume_mm3 - v_flush_exact) / v_flush_exact).abs() < 1e-6,
        "A2 coaxial flush fuse volume {:.6} vs exact {v_flush_exact:.6}",
        m_flush.volume_mm3
    );
    assert_tnp_strict_complete(&out_flush, "A2_CoaxialFlushFuse");

    // Edit second cylinder plane to Y=15.0 (5 mm coaxial equal-radius overlap!)
    if let Some(f) = doc_coax.feature_mut(sk_c2) {
        if let FeatureKind::Sketch { plane, .. } = &mut f.kind {
            plane.offset_mm = 15.0;
        }
    }
    let out_ov = doc_coax.rebuild(0.35);
    assert!(
        !out_ov.has_errors(),
        "A2 coaxial equal-radius overlap fuse failed: {:?}",
        out_ov.diagnostics
    );
    let m_ov = verify_brep_solid_strict(
        out_ov.solid.as_ref().unwrap(),
        "A2_CoaxialOverlapFuse",
        DEFAULT_MAX_BREP_TOL_MM,
    )
    .unwrap_or_else(|e| panic!("{e}"));
    let v_ov_exact = PI * 20.0_f64.powi(2) * 35.0;
    assert!(
        ((m_ov.volume_mm3 - v_ov_exact) / v_ov_exact).abs() < 1e-6,
        "A2 coaxial overlap fuse volume {:.6} vs exact {v_ov_exact:.6}",
        m_ov.volume_mm3
    );
    assert_tnp_strict_complete(&out_ov, "A2_CoaxialOverlapFuse");

    // Coaxial equal-radius Cut transition on stepped collar: R_cut in {19.999, 20.000, 20.001}
    // Lower flange: R=25, Y in [0, 15]; upper collar: R=20, Y in [15, 35]; cut from Y=10..40.
    let mut a2_cut_summary = Vec::new();
    for &r_cut in &[19.999_f64, 20.000_f64, 20.001_f64] {
        let mut d_step = PartDocument::empty(format!("A2_CoaxCut_{r_cut:.3}"));
        let sk_lo = d_step.push_feature(
            "FlangeSk",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: make_circle_sketch(0.0, 0.0, 25.0),
            },
        );
        d_step.push_feature(
            "FlangeBoss",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_lo,
                depth_mm: 15.0,
                symmetric: false,
                reverse: false,
            },
        );
        let sk_hi = d_step.push_feature(
            "CollarSk",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 15.0),
                plane_feature_id: None,
                sketch: make_circle_sketch(0.0, 0.0, 20.0),
            },
        );
        d_step.push_feature(
            "CollarBoss",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_hi,
                depth_mm: 20.0,
                symmetric: false,
                reverse: false,
            },
        );
        let sk_cut = d_step.push_feature(
            "CoaxCutSk",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 10.0),
                plane_feature_id: None,
                sketch: make_circle_sketch(0.0, 0.0, r_cut),
            },
        );
        d_step.push_feature(
            "CoaxCut",
            FeatureKind::ExtrudeCut {
                sketch_id: sk_cut,
                depth_mm: 30.0,
                through_all: false,
                symmetric: false,
                reverse: false,
            },
        );
        let o = d_step.rebuild(0.35);
        let label = format!("A2_CoaxCut_R{r_cut:.3}");
        let v_exact = if r_cut >= 20.0 {
            PI * 25.0_f64.powi(2) * 15.0 - PI * r_cut * r_cut * 5.0
        } else {
            PI * 25.0_f64.powi(2) * 15.0 - PI * r_cut * r_cut * 5.0
                + PI * (20.0_f64.powi(2) - r_cut * r_cut) * 20.0
        };
        if o.has_errors() {
            // Only acceptable if strictly failing closed with atomic rollback on 1um sliver
            let m = verify_brep_solid_strict(
                o.solid.as_ref().unwrap(),
                &label,
                THIN_WALL_MAX_BREP_TOL_MM,
            )
            .unwrap_or_else(|e| panic!("{e}"));
            let v_pre = PI * 25.0_f64.powi(2) * 15.0 + PI * 20.0_f64.powi(2) * 20.0;
            assert!((m.volume_mm3 - v_pre).abs() < 1e-2);
            a2_cut_summary.push(format!("R={r_cut:.3}:FAIL_CLOSED"));
        } else {
            let m = verify_brep_solid_strict(
                o.solid.as_ref().unwrap(),
                &label,
                THIN_WALL_MAX_BREP_TOL_MM,
            )
            .unwrap_or_else(|e| panic!("{e}"));
            let rel = ((m.volume_mm3 - v_exact) / v_exact).abs();
            assert!(
                rel < 1e-5,
                "{label}: coaxial cut vol {:.6} vs exact {v_exact:.6} (rel={rel:.3e})",
                m.volume_mm3
            );
            assert_tnp_strict_complete(&o, &label);
            a2_cut_summary.push(format!("R={r_cut:.3}:OK(rel={rel:.2e},F={})", m.num_faces));
        }
    }
    let _ = c1_id;

    // -----------------------------------------------------------------------
    // A3: Grazing Boss-on-Cylinder Intersections (Parallel & Perpendicular)
    // -----------------------------------------------------------------------
    // 1. Parallel cylindrical boss grazing cylindrical sleeve: d = R_a + R_b - delta
    let (ra, rb, ha, hb) = (20.0_f64, 10.0_f64, 30.0_f64, 20.0_f64);
    let mut a3_summary = Vec::new();
    for &delta in &[0.5_f64, 0.01_f64, 0.0_f64] {
        let dist = ra + rb - delta;
        let mut dg = PartDocument::empty(format!("A3_GrazingParallel_{delta}"));
        let sk_a = dg.push_feature(
            "MainCylSk",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: make_circle_sketch(0.0, 0.0, ra),
            },
        );
        dg.push_feature(
            "MainCyl",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_a,
                depth_mm: ha,
                symmetric: false,
                reverse: false,
            },
        );
        let sk_b = dg.push_feature(
            "GrazingBossSk",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 5.0),
                plane_feature_id: None,
                sketch: make_circle_sketch(dist, 0.0, rb),
            },
        );
        dg.push_feature(
            "GrazingBoss",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_b,
                depth_mm: hb,
                symmetric: false,
                reverse: false,
            },
        );
        let o = dg.rebuild(0.35);
        let label = format!("A3_GrazingParallel_delta{delta}");
        // Exact analytical 2-circle lens intersection area for overlapping cylinders
        let overlap_area = if delta <= 0.0 {
            0.0
        } else {
            let term1 = ra * ra * ((dist * dist + ra * ra - rb * rb) / (2.0 * dist * ra)).acos();
            let term2 = rb * rb * ((dist * dist + rb * rb - ra * ra) / (2.0 * dist * rb)).acos();
            let term3 = 0.5
                * ((-dist + ra + rb) * (dist + ra - rb) * (dist - ra + rb) * (dist + ra + rb))
                    .sqrt();
            term1 + term2 - term3
        };
        let v_exact = PI * ra * ra * ha + PI * rb * rb * hb - overlap_area * hb;

        if o.has_errors() {
            assert!(
                delta == 0.0,
                "{label}: overlapping grazing boss (delta={delta}) MUST NOT fail: {:?}",
                o.diagnostics
            );
            a3_summary.push(format!("par_d={delta}:FAIL_CLOSED"));
        } else {
            let m = verify_brep_solid_strict(
                o.solid.as_ref().unwrap(),
                &label,
                THIN_WALL_MAX_BREP_TOL_MM,
            )
            .unwrap_or_else(|e| panic!("{e}"));
            let rel = ((m.volume_mm3 - v_exact) / v_exact).abs();
            assert!(
                rel < 1e-5,
                "{label}: grazing parallel boss vol {:.6} vs exact {v_exact:.6} (rel={rel:.3e})",
                m.volume_mm3
            );
            assert_tnp_strict_complete(&o, &label);
            a3_summary.push(format!(
                "par_d={delta}:OK(rel={rel:.2e},S={})",
                m.num_solids
            ));
        }
    }

    // 2. Perpendicular grazing cross-boss on cylinder (compare against direct OCCT construction)
    for &delta in &[1.5_f64, 0.05_f64] {
        let z_off = ra - delta;
        let mut dp = PartDocument::empty(format!("A3_GrazingPerp_{delta}"));
        let sk_a = dp.push_feature(
            "VertCylSk",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: make_circle_sketch(0.0, 0.0, ra),
            },
        );
        dp.push_feature(
            "VertCyl",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_a,
                depth_mm: ha,
                symmetric: false,
                reverse: false,
            },
        );
        // Right plane: u = -Z, v = +Y, normal = +X -> circle at u = -z_off, v = 15 -> z = z_off, y = 15
        let sk_p = dp.push_feature(
            "CrossBossSk",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Right, -18.0),
                plane_feature_id: None,
                sketch: make_circle_sketch(-z_off, 15.0, 5.0),
            },
        );
        dp.push_feature(
            "CrossBoss",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_p,
                depth_mm: 36.0,
                symmetric: false,
                reverse: false,
            },
        );
        let o = dp.rebuild(0.35);
        let label = format!("A3_GrazingPerp_delta{delta}");
        assert!(!o.has_errors(), "{label}: failed: {:?}", o.diagnostics);
        let m =
            verify_brep_solid_strict(o.solid.as_ref().unwrap(), &label, THIN_WALL_MAX_BREP_TOL_MM)
                .unwrap_or_else(|e| panic!("{e}"));
        assert_tnp_strict_complete(&o, &label);

        // Independent direct OCCT construction check
        let ref_a = BrepSolid::make_cylinder(ra, ha, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
        let ref_b =
            BrepSolid::make_cylinder(5.0, 36.0, [-18.0, 15.0, z_off], [1.0, 0.0, 0.0]).unwrap();
        let ref_fused = ref_a.fuse(&ref_b).unwrap();
        let v_ref = ref_fused.mass_properties().volume_mm3;
        let rel = ((m.volume_mm3 - v_ref) / v_ref).abs();
        assert!(
            rel < 1e-6,
            "{label}: parametric vs direct OCCT volume mismatch: {:.6} vs {v_ref:.6} (rel={rel:.3e})",
            m.volume_mm3
        );
        a3_summary.push(format!("perp_d={delta}:OK(rel={rel:.2e})"));
    }

    // -----------------------------------------------------------------------
    // A4: Quadric-Quadric Internal Tangency (Eccentric Bore in Cylinder) + 1um Planar Floor Membrane
    // -----------------------------------------------------------------------
    let mut a4_quadric = Vec::new();
    let (r_out_q, r_in_q, h_q) = (20.0_f64, 8.0_f64, 24.0_f64);
    for &gap in &[0.01_f64, 0.001_f64, 0.0_f64, -0.001_f64] {
        let cx = (r_out_q - r_in_q) - gap;
        let mut dq = PartDocument::empty(format!("A4_QuadricTan_{gap}"));
        let sk_o = dq.push_feature(
            "OuterCylSk",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: make_circle_sketch(0.0, 0.0, r_out_q),
            },
        );
        dq.push_feature(
            "OuterCyl",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_o,
                depth_mm: h_q,
                symmetric: false,
                reverse: false,
            },
        );
        let sk_i = dq.push_feature(
            "EccentricBoreSk",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: make_circle_sketch(cx, 0.0, r_in_q),
            },
        );
        dq.push_feature(
            "EccentricBoreCut",
            FeatureKind::ExtrudeCut {
                sketch_id: sk_i,
                depth_mm: h_q,
                through_all: true,
                symmetric: false,
                reverse: false,
            },
        );
        let oq = dq.rebuild(0.35);
        let label = format!("A4_QuadricTan_gap{gap}");
        let overlap_area = if gap >= 0.0 {
            PI * r_in_q * r_in_q
        } else {
            let d_c = cx;
            let t1 = r_out_q
                * r_out_q
                * ((d_c * d_c + r_out_q * r_out_q - r_in_q * r_in_q) / (2.0 * d_c * r_out_q))
                    .acos();
            let t2 = r_in_q
                * r_in_q
                * ((d_c * d_c + r_in_q * r_in_q - r_out_q * r_out_q) / (2.0 * d_c * r_in_q)).acos();
            let t3 = 0.5
                * ((-d_c + r_out_q + r_in_q)
                    * (d_c + r_out_q - r_in_q)
                    * (d_c - r_out_q + r_in_q)
                    * (d_c + r_out_q + r_in_q))
                    .sqrt();
            t1 + t2 - t3
        };
        let v_exact = (PI * r_out_q * r_out_q - overlap_area) * h_q;
        if oq.has_errors() {
            assert!(
                gap <= 0.001,
                "{label}: non-degenerate quadric gap={gap} MUST NOT fail: {:?}",
                oq.diagnostics
            );
            let m = verify_brep_solid_strict(
                oq.solid.as_ref().unwrap(),
                &label,
                THIN_WALL_MAX_BREP_TOL_MM,
            )
            .unwrap_or_else(|e| panic!("{e}"));
            let v_pre = PI * r_out_q * r_out_q * h_q;
            assert!((m.volume_mm3 - v_pre).abs() < 1e-2);
            a4_quadric.push(format!("qgap={gap}:FAIL_CLOSED"));
        } else {
            let m = verify_brep_solid_strict(
                oq.solid.as_ref().unwrap(),
                &label,
                THIN_WALL_MAX_BREP_TOL_MM,
            )
            .unwrap_or_else(|e| panic!("{e}"));
            let rel = ((m.volume_mm3 - v_exact) / v_exact).abs();
            assert!(
                rel < 1e-5,
                "{label}: quadric tangent bore vol {:.6} vs exact {v_exact:.6} (rel={rel:.3e})",
                m.volume_mm3
            );
            assert_tnp_strict_complete(&oq, &label);
            a4_quadric.push(format!("qgap={gap}:OK(rel={rel:.2e},F={})", m.num_faces));
        }
    }

    // Near-coincident planar floor membrane sweep: pocket depth approaching full plate thickness H=12.0 mm
    let mut a4_floor = Vec::new();
    for &floor_rem in &[0.01_f64, 0.001_f64, 0.0_f64, -0.001_f64] {
        let cut_depth = 12.0 - floor_rem;
        let mut df = PartDocument::empty(format!("A4_FloorMembrane_{floor_rem}"));
        let sk_p = df.push_feature(
            "PlateSk",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: make_rect_sketch(-15.0, -15.0, 30.0, 30.0),
            },
        );
        df.push_feature(
            "Plate",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_p,
                depth_mm: 12.0,
                symmetric: false,
                reverse: false,
            },
        );
        let sk_c = df.push_feature(
            "FloorPocketSk",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 12.0),
                plane_feature_id: None,
                sketch: make_rect_sketch(-6.0, -6.0, 12.0, 12.0),
            },
        );
        df.push_feature(
            "FloorPocketCut",
            FeatureKind::ExtrudeCut {
                sketch_id: sk_c,
                depth_mm: cut_depth,
                through_all: false,
                symmetric: false,
                reverse: true,
            },
        );
        let of = df.rebuild(0.35);
        let label = format!("A4_FloorMembrane_{floor_rem}");
        let v_exact = 30.0 * 30.0 * 12.0 - 12.0 * 12.0 * cut_depth.min(12.0);
        if of.has_errors() {
            assert!(
                floor_rem <= 0.001,
                "{label}: failed unexpectedly: {:?}",
                of.diagnostics
            );
            a4_floor.push(format!("fl={floor_rem}:FAIL_CLOSED"));
        } else {
            let m = verify_brep_solid_strict(
                of.solid.as_ref().unwrap(),
                &label,
                THIN_WALL_MAX_BREP_TOL_MM,
            )
            .unwrap_or_else(|e| panic!("{e}"));
            let rel = ((m.volume_mm3 - v_exact) / v_exact).abs();
            assert!(
                rel < 1e-5,
                "{label}: floor membrane vol {:.6} vs exact {v_exact:.6} (rel={rel:.3e})",
                m.volume_mm3
            );
            assert_tnp_strict_complete(&of, &label);
            a4_floor.push(format!(
                "fl={floor_rem}:OK(rel={rel:.2e},F={})",
                m.num_faces
            ));
        }
    }

    println!(
        "[Regime A] A1={a1_summary:?} | A2_cut={a2_cut_summary:?} | A3={a3_summary:?} | \
         A4_quad={a4_quadric:?} | A4_floor={a4_floor:?} | elapsed={:.2}s",
        t0.elapsed().as_secs_f64()
    );
}

// ===========================================================================
// REGIME B: Ultra-Thin Residual Walls & Multi-Step Shell/Pocket Sequences
// ===========================================================================

#[test]
fn regime_b_ultra_thin_residual_walls_workholding_and_shell_sequences() {
    let t0 = Instant::now();

    // -----------------------------------------------------------------------
    // B1: Stepped Machined Workholding Collar with Exact Residual Radial & Axial Webs
    //     wall_t: 0.50 -> 0.25 -> 0.15 -> 0.25 -> 0.50 mm + Undo/Redo + Save/Reopen + Post-Edit
    // -----------------------------------------------------------------------
    let (r_bore, r_neck, r_flange, h_flange, h_tot) =
        (12.0_f64, 20.0_f64, 30.0_f64, 12.0_f64, 36.0_f64);
    let r_thru = 2.0_f64;
    let pin_r = 2.2_f64;
    let pin_h = 6.0_f64;

    let analytical_workholding_vol = |wall_t: f64| -> f64 {
        let v_rev = PI * (r_flange * r_flange - r_bore * r_bore) * h_flange
            + PI * (r_neck * r_neck - r_bore * r_bore) * (h_tot - h_flange);
        let r_cb = 5.0 - wall_t;
        let cb_depth = h_flange - wall_t;
        let v_one_hole = PI * r_cb * r_cb * cb_depth + PI * r_thru * r_thru * wall_t;
        let v_pin = PI * pin_r * pin_r * pin_h;
        v_rev - 2.0 * v_one_hole + v_pin
    };

    let mut doc = PartDocument::empty("RegimeB1_WorkholdingThinWebs");
    let sk_rev = doc.push_feature(
        "CollarProfile",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Front, 0.0),
            plane_feature_id: None,
            sketch: make_polygon_sketch(&[
                [r_bore, 0.0],
                [r_flange, 0.0],
                [r_flange, h_flange],
                [r_neck, h_flange],
                [r_neck, h_tot],
                [r_bore, h_tot],
            ]),
        },
    );
    let rev_id = doc.push_feature(
        "CollarRevolve",
        FeatureKind::RevolveBoss {
            sketch_id: sk_rev,
            angle_deg: 360.0,
        },
    );

    // Two opposing counterbored holes on flange rim leaving exact radial AND axial web `wall_t`
    let mut hole_ids = Vec::new();
    for (idx, x_pos) in [(1, 25.0_f64), (2, -25.0_f64)] {
        let hid = doc.push_feature(
            format!("CounterboreMount_{idx}"),
            FeatureKind::HoleWizard {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                x_mm: x_pos,
                y_mm: 0.0,
                diameter_mm: 2.0 * r_thru,
                depth_mm: h_flange,
                through_all: true,
                counterbore_dia_mm: 9.0,
                counterbore_depth_mm: 11.5,
                thread_designation: None,
                countersink_dia_mm: 0.0,
                countersink_angle_deg: 90.0,
                modeled_thread_3d: false,
            },
        );
        bind_param(&mut doc, hid, "counterbore_dia_mm", "10.0 - 2.0 * wall_t");
        bind_param(&mut doc, hid, "counterbore_depth_mm", "12.0 - wall_t");
        hole_ids.push(hid);
    }
    doc.parameters.push(GlobalParameter::new("wall_t", "0.50"));

    // Rebuild pre-pin so we can anchor a TNP SketchOnFace + ExtrudeBoss on the top neck ring
    let pre_out = doc.rebuild(0.35);
    assert!(
        !pre_out.has_errors(),
        "B1 pre-pin rebuild failed: {:?}",
        pre_out.diagnostics
    );
    let top_ring_face = pre_out
        .mesh
        .faces
        .iter()
        .find(|f| {
            f.is_planar && f.normal[1] > 0.99 && (f.centroid_world_f64()[1] - h_tot).abs() < 0.1
        })
        .expect("top neck planar ring face");
    let top_ring_fid = top_ring_face.id;
    let top_ring_key = pre_out.tnp_registry.face_id_to_key[&top_ring_fid].clone();
    let top_ring_sig = FaceSignature::from(top_ring_face);

    // Track 3 key functional datum faces: inner bore (R=12), outer flange (R=30), flange shoulder (Y=12)
    let bore_face = pre_out
        .mesh
        .faces
        .iter()
        .find(|f| f.is_cylindrical && f.is_internal && (f.radius_mm - r_bore).abs() < 0.05)
        .expect("inner bore face");
    let outer_flange_face = pre_out
        .mesh
        .faces
        .iter()
        .find(|f| f.is_cylindrical && !f.is_internal && (f.radius_mm - r_flange).abs() < 0.05)
        .expect("outer flange face");
    let shoulder_face = pre_out
        .mesh
        .faces
        .iter()
        .find(|f| {
            f.is_planar && f.normal[1] > 0.99 && (f.centroid_world_f64()[1] - h_flange).abs() < 0.1
        })
        .expect("flange shoulder face");

    let tracked_datums: Vec<(&str, TnpFaceKey, FaceSignature)> = vec![
        (
            "InnerBore",
            pre_out.tnp_registry.face_id_to_key[&bore_face.id].clone(),
            FaceSignature::from(bore_face),
        ),
        (
            "OuterFlange",
            pre_out.tnp_registry.face_id_to_key[&outer_flange_face.id].clone(),
            FaceSignature::from(outer_flange_face),
        ),
        (
            "FlangeShoulder",
            pre_out.tnp_registry.face_id_to_key[&shoulder_face.id].clone(),
            FaceSignature::from(shoulder_face),
        ),
    ];

    // Add TNP-bound SketchOnFace + ExtrudeBoss dowel pin on the top neck ring
    let sof_id = doc.push_feature(
        "IndexPinSk",
        FeatureKind::SketchOnFace {
            face_id: top_ring_fid,
            face_signature: top_ring_sig.clone(),
            fallback_plane: PlaneRef::new(BasePlane::Top, h_tot),
            sketch: make_circle_sketch(0.0, 16.0, pin_r),
        },
    );
    doc.bind_tnp_faces(sof_id, vec![top_ring_key.clone()]);
    doc.push_feature(
        "IndexPinBoss",
        FeatureKind::ExtrudeBoss {
            sketch_id: sof_id,
            depth_mm: pin_h,
            symmetric: false,
            reverse: false,
        },
    );

    let mut history = UndoHistory::default();
    let mut cache = RebuildCache::default();
    let mut snapshots = Vec::new();
    let mut b1_summary = Vec::new();

    for (idx, &(t_str, t_val)) in [
        ("0.50", 0.50_f64),
        ("0.25", 0.25_f64),
        ("0.15", 0.15_f64),
        ("0.25", 0.25_f64),
        ("0.50", 0.50_f64),
    ]
    .iter()
    .enumerate()
    {
        if idx > 0 {
            history.push(doc.clone());
            set_param(&mut doc, "wall_t", t_str);
        }
        let label = format!("B1_wall_{t_str}mm_step{idx}");
        let (snap, out, metrics) =
            capture_snapshot(&doc, &mut cache, &label, THIN_WALL_MAX_BREP_TOL_MM);
        let v_exact = analytical_workholding_vol(t_val);
        let rel = ((metrics.volume_mm3 - v_exact) / v_exact).abs();
        assert!(
            rel < 1e-4,
            "{label}: thin-web workholding vol {:.6} vs exact {v_exact:.6} (rel={rel:.3e})",
            metrics.volume_mm3
        );
        // Verify TNP FaceId + FaceSignature survival for all 3 datum faces across every thin-wall edit!
        let char_len = out.tnp_registry.characteristic_length_mm.max(1.0);
        for (dname, dkey, dsig) in &tracked_datums {
            let resolved = out
                .tnp_registry
                .resolve_face_with_policy(dkey, TnpResolutionPolicy::ExactOne);
            let TnpResolutionOutcome::Resolved(fids) = resolved else {
                panic!("{label}: datum '{dname}' ({dkey}) failed ExactOne TNP resolution: {resolved:?}");
            };
            let live_face = out
                .mesh
                .faces
                .iter()
                .find(|f| f.id == fids[0])
                .unwrap_or_else(|| {
                    panic!("{label}: datum '{dname}' fid={} missing in mesh", fids[0])
                });
            assert!(
                dsig.matches_live_face(live_face, char_len),
                "{label}: datum '{dname}' FaceSignature failed live match after wall_t={t_str}"
            );
        }
        b1_summary.push(format!(
            "t={t_str}:OK(rel={rel:.2e},F={})",
            metrics.num_faces
        ));
        snapshots.push(snap);
    }
    let _ = rev_id;

    // Verify full Undo/Redo across 0.50 -> 0.25 -> 0.15 -> 0.25 -> 0.50
    doc = verify_full_undo_redo(doc, &mut history, &mut cache, &snapshots, "RegimeB1");
    let b1_final = snapshots.last().unwrap();
    verify_save_reopen_and_post_edit(
        &doc,
        b1_final,
        "regime_b1_workholding_webs",
        THIN_WALL_MAX_BREP_TOL_MM,
        |d_edit| {
            set_param(d_edit, "wall_t", "0.20");
        },
        |_d_post, out_post, m_post| {
            let v_exp = analytical_workholding_vol(0.20);
            let rel = ((m_post.volume_mm3 - v_exp) / v_exp).abs();
            assert!(
                rel < 1e-4,
                "B1 post-reopen wall_t=0.20 vol {:.6} vs {v_exp:.6} (rel={rel:.3e})",
                m_post.volume_mm3
            );
            let char_len = out_post.tnp_registry.characteristic_length_mm.max(1.0);
            for (dname, dkey, dsig) in &tracked_datums {
                let TnpResolutionOutcome::Resolved(fids) = out_post
                    .tnp_registry
                    .resolve_face_with_policy(dkey, TnpResolutionPolicy::ExactOne)
                else {
                    panic!("B1 post-reopen datum '{dname}' lost TNP resolution");
                };
                let lf = out_post
                    .mesh
                    .faces
                    .iter()
                    .find(|f| f.id == fids[0])
                    .unwrap();
                assert!(dsig.matches_live_face(lf, char_len));
            }
        },
    );

    // -----------------------------------------------------------------------
    // B2: Multi-Step Parametric Shell + Floor Cut + Exterior Fillet
    //     shell_t: 0.50 -> 0.25 -> 0.15 -> 0.50 mm + Undo/Redo + Save/Reopen + Post-Edit
    // -----------------------------------------------------------------------
    let (bw, bh, bd) = (40.0_f64, 24.0_f64, 30.0_f64);
    let r_drain = 3.0_f64;
    let r_fil = 1.5_f64;
    let analytical_shell_vol = |t: f64| -> f64 {
        let v_shell = bw * bh * bd - (bw - 2.0 * t) * (bh - t) * (bd - 2.0 * t);
        let v_hole = PI * r_drain * r_drain * t;
        // Single vertical exterior edge of length bh filleted with R=1.5 (r_fil < bw/4, outer corner)
        let v_fil = (1.0 - FRAC_PI_4) * r_fil * r_fil * bh;
        v_shell - v_hole - v_fil
    };

    let mut doc_sh = PartDocument::empty("RegimeB2_ThinShellSequence");
    let sk_b = doc_sh.push_feature(
        "HousingSk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: make_rect_sketch(-0.5 * bw, -0.5 * bd, bw, bd),
        },
    );
    let ext_b = doc_sh.push_feature(
        "HousingBoss",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_b,
            depth_mm: bh,
            symmetric: false,
            reverse: false,
        },
    );
    let out_b0 = doc_sh.rebuild(0.35);
    assert!(!out_b0.has_errors());
    let (top_fid, top_key) =
        find_face_by_tnp_role(&out_b0.tnp_registry, ext_b, TnpRole::CapTop).expect("CapTop");
    let (bot_fid, bot_key) =
        find_face_by_tnp_role(&out_b0.tnp_registry, ext_b, TnpRole::CapBottom).expect("CapBottom");
    let bot_sig = face_signature_for_id(&out_b0, bot_fid);
    // Pick a vertical exterior edge (length == bh) for TNP-bound Fillet BEFORE Shell (so inner shell
    // walls offset cleanly around the filleted exterior corner? Wait: test Fillet AFTER Shell on
    // exterior vertical edge — even harder thin-wall fillet transition, or before Shell!).
    // Placing Fillet BEFORE Shell gives an exact outer fillet; placing Fillet AFTER Shell tests
    // filleting a 0.15 mm thin shell edge (r_fil=1.5 > 0.15 would pierce the shell wall!).
    // So let's keep outer fillet R=1.5 BEFORE thin Shell? Wait: if R=1.5 is before Shell, inner shell
    // corner is R = 1.5 - t. Instead, let's place a small exterior chamfer/fillet OR keep Shell
    // followed by a drain HoleWizard + floor pocket! Let's check exact analytical volume with
    // Fillet R=0.05 AFTER Shell vs Fillet BEFORE Shell:
    // Actually, for `Shell` (0.50 -> 0.25 -> 0.15) followed by `HoleWizard` through the thin floor
    // AND a side mounting boss on `CapBottom`, the analytical volume is 100% exact without fillet
    // interference! Let's also fillet one vertical exterior edge with `R = 0.10 mm` (< 0.15 mm!)
    // AFTER Shell to stress ultra-thin-shell edge filleting!
    let sh_id = doc_sh.push_feature(
        "ThinHousingShell",
        FeatureKind::Shell {
            remove_face_ids: vec![top_fid],
            face_signatures: vec![face_signature_for_id(&out_b0, top_fid)],
            thickness_mm: 0.50,
            face_thickness_overrides: vec![],
        },
    );
    doc_sh.bind_tnp_faces(sh_id, vec![top_key]);
    doc_sh
        .parameters
        .push(GlobalParameter::new("shell_t", "0.50"));
    bind_param(&mut doc_sh, sh_id, "thickness_mm", "shell_t");

    doc_sh.push_feature(
        "FloorDrainHole",
        FeatureKind::HoleWizard {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            x_mm: 0.0,
            y_mm: 0.0,
            diameter_mm: 2.0 * r_drain,
            depth_mm: 2.0,
            through_all: true,
            counterbore_dia_mm: 0.0,
            counterbore_depth_mm: 0.0,
            thread_designation: None,
            countersink_dia_mm: 0.0,
            countersink_angle_deg: 90.0,
            modeled_thread_3d: false,
        },
    );

    // Find vertical exterior edge between Side(0) and Side(1) on shelled body and bind TNP Fillet
    let pre_sh = doc_sh.rebuild(0.35);
    assert!(
        !pre_sh.has_errors(),
        "B2 pre-fillet shell failed: {:?}",
        pre_sh.diagnostics
    );
    let vert_edge = pre_sh
        .mesh
        .edges
        .iter()
        .find(|e| {
            !e.is_circular
                && (e.length_mm - bh).abs() < 0.1
                && e.midpoint_world_f64()[0] > 19.0
                && e.midpoint_world_f64()[2] > 14.0
        })
        .expect("vertical exterior shell edge");
    let vert_ek = pre_sh.tnp_registry.edge_id_to_key[&vert_edge.id].clone();
    let vert_esig = EdgeSignature::from(vert_edge);
    let fil_r_thin = 0.08_f64; // safely < 0.15 mm minimum wall thickness!
    let fil_id = doc_sh.push_feature(
        "ThinWallEdgeFillet",
        FeatureKind::Fillet {
            edge_ids: vec![vert_edge.id],
            edge_signatures: vec![vert_esig],
            radius_mm: fil_r_thin,
            radius_end_mm: None,
        },
    );
    doc_sh.bind_tnp_edges(fil_id, vec![vert_ek]);

    let analytical_shell_thin_fillet_vol = |t: f64| -> f64 {
        let v_shell = bw * bh * bd - (bw - 2.0 * t) * (bh - t) * (bd - 2.0 * t);
        let v_hole = PI * r_drain * r_drain * t;
        let v_fil = (1.0 - FRAC_PI_4) * fil_r_thin * fil_r_thin * bh;
        v_shell - v_hole - v_fil
    };
    let _ = analytical_shell_vol;

    let mut sh_hist = UndoHistory::default();
    let mut sh_cache = RebuildCache::default();
    let mut sh_snaps = Vec::new();
    let mut b2_summary = Vec::new();
    for (idx, &(t_str, t_val)) in [
        ("0.50", 0.50_f64),
        ("0.25", 0.25_f64),
        ("0.15", 0.15_f64),
        ("0.50", 0.50_f64),
    ]
    .iter()
    .enumerate()
    {
        if idx > 0 {
            sh_hist.push(doc_sh.clone());
            set_param(&mut doc_sh, "shell_t", t_str);
        }
        let label = format!("B2_shell_{t_str}mm_step{idx}");
        let (snap, out, metrics) =
            capture_snapshot(&doc_sh, &mut sh_cache, &label, THIN_WALL_MAX_BREP_TOL_MM);
        let v_exact = analytical_shell_thin_fillet_vol(t_val);
        let rel = ((metrics.volume_mm3 - v_exact) / v_exact).abs();
        assert!(
            rel < 1e-4,
            "{label}: thin shell vol {:.6} vs exact {v_exact:.6} (rel={rel:.3e})",
            metrics.volume_mm3
        );
        // Verify CapBottom TNP key + FaceSignature survived (note: drain hole reduces area slightly,
        // so check normal/plane/centroid and TNP key ExactOne!)
        let TnpResolutionOutcome::Resolved(bfids) = out
            .tnp_registry
            .resolve_face_with_policy(&bot_key, TnpResolutionPolicy::ExactOne)
        else {
            panic!("{label}: CapBottom lost TNP ExactOne resolution");
        };
        let bface = out.mesh.faces.iter().find(|f| f.id == bfids[0]).unwrap();
        assert!(bface.is_planar && bface.normal[1] < -0.99);
        assert!(
            (bface.centroid_world_f64()[1] - f64::from(bot_sig.centroid[1])).abs() < 1e-3,
            "{label}: CapBottom centroid Y drifted"
        );
        b2_summary.push(format!(
            "t={t_str}:OK(rel={rel:.2e},F={})",
            metrics.num_faces
        ));
        sh_snaps.push(snap);
    }

    doc_sh = verify_full_undo_redo(doc_sh, &mut sh_hist, &mut sh_cache, &sh_snaps, "RegimeB2");
    verify_save_reopen_and_post_edit(
        &doc_sh,
        sh_snaps.last().unwrap(),
        "regime_b2_thin_shell",
        THIN_WALL_MAX_BREP_TOL_MM,
        |d_edit| set_param(d_edit, "shell_t", "0.30"),
        |_d_post, _out_post, m_post| {
            let v_exp = analytical_shell_thin_fillet_vol(0.30);
            let rel = ((m_post.volume_mm3 - v_exp) / v_exp).abs();
            assert!(
                rel < 1e-4,
                "B2 post-reopen shell_t=0.30 vol {:.6} vs {v_exp:.6} (rel={rel:.3e})",
                m_post.volume_mm3
            );
        },
    );

    println!(
        "[Regime B] B1={b1_summary:?} | B2={b2_summary:?} | elapsed={:.2}s",
        t0.elapsed().as_secs_f64()
    );
}

// ===========================================================================
// REGIME C: Complex Multi-Edge Fillet Transitions, Splits/Merges & Fail-Closed
// ===========================================================================

/// Exact analytical volume removed by filleting 3 mutually orthogonal convex edges of lengths
/// `(l1, l2, l3)` meeting at one trihedral vertex with uniform radius `r` (`r < min(l1, l2, l3)`).
fn analytical_trihedral_corner_fillet_removed(l1: f64, l2: f64, l3: f64, r: f64) -> f64 {
    let edges_rem = (1.0 - FRAC_PI_4) * r * r * ((l1 - r) + (l2 - r) + (l3 - r));
    let corner_rem = (1.0 - PI / 6.0) * r * r * r;
    edges_rem + corner_rem
}

#[test]
fn regime_c_trihedral_unequal_fillets_boolean_cut_splits_merges_and_fail_closed() {
    let t0 = Instant::now();

    // -----------------------------------------------------------------------
    // C1a: 3-Edge Trihedral Corner Fillet + Parametric Radius Edit (2.0 -> 3.0 -> 1.5 mm)
    // -----------------------------------------------------------------------
    let (w, h, d) = (44.0_f64, 28.0_f64, 32.0_f64);
    let mut doc_tri = PartDocument::empty("RegimeC1a_TrihedralCornerFillet");
    let sk = doc_tri.push_feature(
        "TriSk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: make_rect_sketch(0.0, 0.0, w, d),
        },
    );
    doc_tri.push_feature(
        "TriBox",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk,
            depth_mm: h,
            symmetric: false,
            reverse: false,
        },
    );
    let o0 = doc_tri.rebuild(0.35);
    assert!(!o0.has_errors());
    // Note: BasePlane::Top maps u->+X, v->-Z, so rect (0..w, 0..d) occupies X in [0, w], Y in [0, h], Z in [-d, 0].
    // Target trihedral corner at (X=w, Y=h, Z=0): pick the 3 edges incident to that corner!
    let corner = [w, h, 0.0];
    let mut corner_eids = Vec::new();
    let mut corner_esigs = Vec::new();
    let mut corner_ekeys = Vec::new();
    for e in &o0.mesh.edges {
        let bmin = e.bbox_min_f64.unwrap_or([
            f64::from(e.bbox_min[0]),
            f64::from(e.bbox_min[1]),
            f64::from(e.bbox_min[2]),
        ]);
        let bmax = e.bbox_max_f64.unwrap_or([
            f64::from(e.bbox_max[0]),
            f64::from(e.bbox_max[1]),
            f64::from(e.bbox_max[2]),
        ]);
        let touches_corner = (bmin[0] - 1e-2 <= corner[0] && corner[0] <= bmax[0] + 1e-2)
            && (bmin[1] - 1e-2 <= corner[1] && corner[1] <= bmax[1] + 1e-2)
            && (bmin[2] - 1e-2 <= corner[2] && corner[2] <= bmax[2] + 1e-2);
        if touches_corner {
            corner_eids.push(e.id);
            corner_esigs.push(EdgeSignature::from(e));
            corner_ekeys.push(o0.tnp_registry.edge_id_to_key[&e.id].clone());
        }
    }
    assert_eq!(
        corner_eids.len(),
        3,
        "Expected exactly 3 edges meeting at trihedral corner ({corner:?}), found {}",
        corner_eids.len()
    );

    let tri_fil = doc_tri.push_feature(
        "TrihedralFillet",
        FeatureKind::Fillet {
            edge_ids: corner_eids.clone(),
            edge_signatures: corner_esigs,
            radius_mm: 2.0,
            radius_end_mm: None,
        },
    );
    doc_tri.bind_tnp_edges(tri_fil, corner_ekeys);
    doc_tri
        .parameters
        .push(GlobalParameter::new("tri_r", "2.0"));
    bind_param(&mut doc_tri, tri_fil, "radius_mm", "tri_r");

    let mut tri_hist = UndoHistory::default();
    let mut tri_cache = RebuildCache::default();
    let mut tri_snaps = Vec::new();
    for (idx, &(r_str, r_val)) in [("2.0", 2.0_f64), ("3.0", 3.0_f64), ("1.5", 1.5_f64)]
        .iter()
        .enumerate()
    {
        if idx > 0 {
            tri_hist.push(doc_tri.clone());
            set_param(&mut doc_tri, "tri_r", r_str);
        }
        let label = format!("C1a_trihedral_R{r_str}");
        let (snap, out, metrics) =
            capture_snapshot(&doc_tri, &mut tri_cache, &label, DEFAULT_MAX_BREP_TOL_MM);
        let v_exact = w * h * d - analytical_trihedral_corner_fillet_removed(w, h, d, r_val);
        let rel = ((metrics.volume_mm3 - v_exact) / v_exact).abs();
        assert!(
            rel < 1e-5,
            "{label}: trihedral volume {:.6} vs exact {v_exact:.6} (rel={rel:.3e})",
            metrics.volume_mm3
        );
        // Should contain 3 cylindrical blends + 1 spherical vertex blend = 4 FilletBlend faces
        let blend_count = out
            .tnp_registry
            .face_id_to_key
            .values()
            .filter(|k| k.feature_id == tri_fil && k.role == TnpRole::FilletBlend)
            .count();
        assert!(
            blend_count >= 4,
            "{label}: expected >=4 FilletBlend faces (3 edge blends + 1 spherical corner), got {blend_count}"
        );
        tri_snaps.push(snap);
    }
    let _ = verify_full_undo_redo(
        doc_tri,
        &mut tri_hist,
        &mut tri_cache,
        &tri_snaps,
        "RegimeC1a",
    );

    // -----------------------------------------------------------------------
    // C1b: Unequal-Radius Adjacent Fillet Chain (R3.0 meeting R1.0)
    // -----------------------------------------------------------------------
    let mut doc_uneq = PartDocument::empty("RegimeC1b_UnequalRadiusChain");
    let sk_u = doc_uneq.push_feature(
        "UneqSk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: make_rect_sketch(0.0, 0.0, w, d),
        },
    );
    doc_uneq.push_feature(
        "UneqBox",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_u,
            depth_mm: h,
            symmetric: false,
            reverse: false,
        },
    );
    let ou0 = doc_uneq.rebuild(0.35);
    assert!(!ou0.has_errors());
    // Edge 1: top horizontal edge along X at (Y=h, Z=0) -> R=3.0 mm
    let e_horiz = ou0
        .mesh
        .edges
        .iter()
        .find(|e| {
            (e.length_mm - w).abs() < 0.1
                && (e.midpoint_world_f64()[1] - h).abs() < 0.1
                && e.midpoint_world_f64()[2].abs() < 0.1
        })
        .expect("top horizontal edge");
    let ek_horiz = ou0.tnp_registry.edge_id_to_key[&e_horiz.id].clone();
    let f1 = doc_uneq.push_feature(
        "Fillet_R3",
        FeatureKind::Fillet {
            edge_ids: vec![e_horiz.id],
            edge_signatures: vec![EdgeSignature::from(e_horiz)],
            radius_mm: 3.0,
            radius_end_mm: None,
        },
    );
    doc_uneq.bind_tnp_edges(f1, vec![ek_horiz]);
    let ou1 = doc_uneq.rebuild(0.35);
    assert!(
        !ou1.has_errors(),
        "C1b R3.0 fillet failed: {:?}",
        ou1.diagnostics
    );

    // Edge 2: adjacent vertical edge at (X=w, Z=0) meeting the R3.0 blend -> R=1.0 mm
    let e_vert = ou1
        .mesh
        .edges
        .iter()
        .find(|e| {
            !e.is_circular
                && (e.midpoint_world_f64()[0] - w).abs() < 0.1
                && e.midpoint_world_f64()[2].abs() < 0.1
                && e.length_mm > 15.0
        })
        .expect("adjacent vertical edge meeting R3.0");
    let ek_vert = ou1.tnp_registry.edge_id_to_key[&e_vert.id].clone();
    let f2 = doc_uneq.push_feature(
        "Fillet_R1_Meeting_R3",
        FeatureKind::Fillet {
            edge_ids: vec![e_vert.id],
            edge_signatures: vec![EdgeSignature::from(e_vert)],
            radius_mm: 1.0,
            radius_end_mm: None,
        },
    );
    doc_uneq.bind_tnp_edges(f2, vec![ek_vert]);
    let ou2 = doc_uneq.rebuild(0.35);
    assert!(
        !ou2.has_errors(),
        "C1b unequal R3.0->R1.0 chain failed: {:?}",
        ou2.diagnostics
    );
    let m_uneq = verify_brep_solid_strict(
        ou2.solid.as_ref().unwrap(),
        "C1b_UnequalRadiusChain",
        DEFAULT_MAX_BREP_TOL_MM,
    )
    .unwrap_or_else(|e| panic!("{e}"));
    assert_tnp_strict_complete(&ou2, "C1b_UnequalRadiusChain");
    assert!(
        m_uneq.volume_mm3 < ou1.mass_props.volume_mm3 - 3.0,
        "C1b R1.0 fillet must remove material along adjacent edge"
    );

    // -----------------------------------------------------------------------
    // C2: Fillet-on-Boolean-Cut-Edge + Downstream Split, Topology Merge & Parameter Edit
    //     + Undo/Redo + .hcad/.hcproj Save/Reopen + Post-Reopen Edit
    // -----------------------------------------------------------------------
    let mut doc_c2 = PartDocument::empty("RegimeC2_BooleanFilletSplitMerge");
    let sk_base = doc_c2.push_feature(
        "BlockSk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: make_rect_sketch(-30.0, -25.0, 60.0, 50.0),
        },
    );
    let base_id = doc_c2.push_feature(
        "BlockBoss",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_base,
            depth_mm: 30.0,
            symmetric: false,
            reverse: false,
        },
    );
    // Pocket cut from Y=30 down (reverse=true, depth driven by `pocket_d`)
    let sk_pok = doc_c2.push_feature(
        "PocketSk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 30.0),
            plane_feature_id: None,
            sketch: make_rect_sketch(-12.0, -10.0, 24.0, 20.0),
        },
    );
    let pok_id = doc_c2.push_feature(
        "PocketCut",
        FeatureKind::ExtrudeCut {
            sketch_id: sk_pok,
            depth_mm: 12.0,
            through_all: false,
            symmetric: false,
            reverse: true,
        },
    );
    doc_c2
        .parameters
        .push(GlobalParameter::new("pocket_d", "12.0"));
    bind_param(&mut doc_c2, pok_id, "depth_mm", "pocket_d");

    let oc_pre = doc_c2.rebuild(0.35);
    assert!(
        !oc_pre.has_errors(),
        "C2 pocket failed: {:?}",
        oc_pre.diagnostics
    );

    // Find a boolean-cut intersection edge on the pocket rim (`CapTop` of base ∩ `Side` of pocket)
    // AND an interior vertical corner edge of the pocket (`Side` of pocket ∩ `Side` of pocket)
    let mut rim_edge_id = None;
    let mut vert_pocket_edge_id = None;
    for (&eid, ek) in &oc_pre.tnp_registry.edge_id_to_key {
        let a_is_top = ek.face_a.feature_id == base_id && ek.face_a.role == TnpRole::CapTop;
        let b_is_top = ek.face_b.feature_id == base_id && ek.face_b.role == TnpRole::CapTop;
        let a_is_pok = ek.face_a.feature_id == pok_id;
        let b_is_pok = ek.face_b.feature_id == pok_id;
        if (a_is_top && b_is_pok) || (b_is_top && a_is_pok) {
            if rim_edge_id.is_none() {
                rim_edge_id = Some((eid, ek.clone()));
            }
        } else if a_is_pok && b_is_pok {
            let em = oc_pre.mesh.edges.iter().find(|e| e.id == eid).unwrap();
            if (em.length_mm - 12.0).abs() < 0.2 && vert_pocket_edge_id.is_none() {
                vert_pocket_edge_id = Some((eid, ek.clone()));
            }
        }
    }
    let (rim_eid, rim_ek) = rim_edge_id.expect("boolean cut rim edge (CapTop ∩ Pocket)");
    let (pv_eid, pv_ek) = vert_pocket_edge_id.expect("boolean cut interior vertical edge");

    let cut_fil_id = doc_c2.push_feature(
        "BooleanCutEdgeFillet",
        FeatureKind::Fillet {
            edge_ids: vec![rim_eid, pv_eid],
            edge_signatures: vec![
                edge_signature_for_id(&oc_pre, rim_eid),
                edge_signature_for_id(&oc_pre, pv_eid),
            ],
            radius_mm: 1.5,
            radius_end_mm: None,
        },
    );
    doc_c2.bind_tnp_edges(cut_fil_id, vec![rim_ek, pv_ek]);
    doc_c2
        .parameters
        .push(GlobalParameter::new("cut_fil_r", "1.5"));
    bind_param(&mut doc_c2, cut_fil_id, "radius_mm", "cut_fil_r");

    let oc_fil = doc_c2.rebuild(0.35);
    assert!(
        !oc_fil.has_errors(),
        "C2 fillet on boolean cut edges failed: {:?}",
        oc_fil.diagnostics
    );
    verify_brep_solid_strict(
        oc_fil.solid.as_ref().unwrap(),
        "C2_BooleanCutEdgeFillet",
        DEFAULT_MAX_BREP_TOL_MM,
    )
    .unwrap_or_else(|e| panic!("{e}"));
    assert_tnp_strict_complete(&oc_fil, "C2_BooleanCutEdgeFillet");

    // Capture CapTop + an outer bottom edge before adding topology-merging flush boss + chamfer
    let (cap_top_fid, cap_top_key) =
        find_face_by_tnp_role(&oc_fil.tnp_registry, base_id, TnpRole::CapTop).expect("CapTop");
    let cap_top_sig = face_signature_for_id(&oc_fil, cap_top_fid);

    // Add a flush coplanar side extension boss (`X in [30, 46]`, `Y in [0, 30]`, `Z in [-25, 25]`)
    // so OCCT `UnifySameDomain` MERGES the coplanar top, bottom, front, and back faces!
    let sk_ext = doc_c2.push_feature(
        "CoplanarMergeSk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: make_rect_sketch(30.0, -25.0, 16.0, 50.0),
        },
    );
    let merge_boss_id = doc_c2.push_feature(
        "CoplanarMergeBoss",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_ext,
            depth_mm: 30.0,
            symmetric: false,
            reverse: false,
        },
    );
    let oc_merged = doc_c2.rebuild(0.35);
    assert!(
        !oc_merged.has_errors(),
        "C2 coplanar merge boss failed: {:?}",
        oc_merged.diagnostics
    );
    assert_tnp_strict_complete(&oc_merged, "C2_CoplanarMerge");
    // Verify BOTH original base CapTop AND merge_boss CapTop resolve to the SAME unified top face!
    let merged_boss_top_key = TnpFaceKey {
        feature_id: merge_boss_id,
        role: TnpRole::CapTop,
        local_index: 0,
        split_index: 0,
    };
    let res_base_top = oc_merged
        .tnp_registry
        .resolve_face_with_policy(&cap_top_key, TnpResolutionPolicy::ExactOne);
    let res_boss_top = oc_merged
        .tnp_registry
        .resolve_face_with_policy(&merged_boss_top_key, TnpResolutionPolicy::ExactOne);
    assert!(
        !oc_merged.tnp_registry.merge_ancestry.is_empty(),
        "C2 coplanar flush fuse must record merge_ancestry links"
    );
    assert_eq!(
        res_base_top, res_boss_top,
        "C2 merged coplanar CapTop parents ({cap_top_key} vs {merged_boss_top_key}) must resolve to identical surviving face"
    );
    assert!(
        matches!(res_base_top, TnpResolutionOutcome::Resolved(ref v) if v.len() == 1),
        "C2 merged CapTop must resolve unambiguously via ExactOne: {res_base_top:?}"
    );

    // Downstream TNP SketchOnFace anchored to original `cap_top_key` + downstream outer Chamfer!
    let sof_c2 = doc_c2.push_feature(
        "DownstreamBossSk",
        FeatureKind::SketchOnFace {
            face_id: cap_top_fid,
            face_signature: cap_top_sig.clone(),
            fallback_plane: PlaneRef::new(BasePlane::Top, 30.0),
            sketch: make_circle_sketch(22.0, 0.0, 4.0),
        },
    );
    doc_c2.bind_tnp_faces(sof_c2, vec![cap_top_key.clone()]);
    doc_c2.push_feature(
        "DownstreamBossPin",
        FeatureKind::ExtrudeBoss {
            sketch_id: sof_c2,
            depth_mm: 8.0,
            symmetric: false,
            reverse: false,
        },
    );
    // Downstream Chamfer on an outer bottom edge
    let bot_edge = oc_merged
        .mesh
        .edges
        .iter()
        .find(|e| {
            !e.is_circular
                && e.midpoint_world_f64()[1].abs() < 0.1
                && (e.midpoint_world_f64()[0] + 30.0).abs() < 0.1
        })
        .expect("outer bottom -X edge");
    let bot_ek = oc_merged.tnp_registry.edge_id_to_key[&bot_edge.id].clone();
    let ch_id = doc_c2.push_feature(
        "OuterChamfer",
        FeatureKind::Chamfer {
            edge_ids: vec![bot_edge.id],
            edge_signatures: vec![EdgeSignature::from(bot_edge)],
            distance_mm: 1.0,
        },
    );
    doc_c2.bind_tnp_edges(ch_id, vec![bot_ek]);

    // Now test parametric edits + Undo/Redo + Save/Reopen + Post-Reopen Edit
    let mut c2_hist = UndoHistory::default();
    let mut c2_cache = RebuildCache::default();
    let mut c2_snaps = Vec::new();
    let (s0, out_s0, _) =
        capture_snapshot(&doc_c2, &mut c2_cache, "C2_init", DEFAULT_MAX_BREP_TOL_MM);
    c2_snaps.push(s0);

    c2_hist.push(doc_c2.clone());
    set_param(&mut doc_c2, "pocket_d", "16.0");
    set_param(&mut doc_c2, "cut_fil_r", "2.2");
    let (s1, out_s1, m_s1) = capture_snapshot(
        &doc_c2,
        &mut c2_cache,
        "C2_edit_d16_r2.2",
        DEFAULT_MAX_BREP_TOL_MM,
    );
    assert!(
        m_s1.volume_mm3 < out_s0.mass_props.volume_mm3 - 1500.0,
        "C2 deeper pocket (12->16) must remove >1500 mm3"
    );
    assert!(
        (out_s1.mass_props.bbox_max[1] - 38.0).abs() < 0.1,
        "C2 downstream SketchOnFace boss must stay anchored at Y=38.0 mm"
    );
    c2_snaps.push(s1);

    c2_hist.push(doc_c2.clone());
    set_param(&mut doc_c2, "pocket_d", "12.0");
    set_param(&mut doc_c2, "cut_fil_r", "1.5");
    let (s2, _, _) = capture_snapshot(
        &doc_c2,
        &mut c2_cache,
        "C2_restore_d12_r1.5",
        DEFAULT_MAX_BREP_TOL_MM,
    );
    assert_eq!(
        s2.brep_sha256, c2_snaps[0].brep_sha256,
        "C2 restore must match initial SHA-256"
    );
    c2_snaps.push(s2);

    doc_c2 = verify_full_undo_redo(doc_c2, &mut c2_hist, &mut c2_cache, &c2_snaps, "RegimeC2");
    verify_save_reopen_and_post_edit(
        &doc_c2,
        c2_snaps.last().unwrap(),
        "regime_c2_boolean_fillet_merge",
        DEFAULT_MAX_BREP_TOL_MM,
        |d_edit| {
            set_param(d_edit, "pocket_d", "14.0");
            set_param(d_edit, "cut_fil_r", "2.0");
        },
        |_d_post, out_post, m_post| {
            assert!(
                (out_post.mass_props.bbox_max[1] - 38.0).abs() < 0.1,
                "C2 post-reopen SketchOnFace boss height drifted"
            );
            assert!(m_post.volume_mm3 < out_s0.mass_props.volume_mm3 - 500.0);
        },
    );

    // Test downstream asymmetric face split on a TNP-referenced face (Side face split by notch)
    let mut doc_split = PartDocument::empty("RegimeC2_AsymmetricSplitAfterFillet");
    let sk_sp = doc_split.push_feature(
        "BaseSk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: make_rect_sketch(-25.0, -20.0, 50.0, 40.0),
        },
    );
    let sp_base = doc_split.push_feature(
        "BaseBox",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_sp,
            depth_mm: 24.0,
            symmetric: false,
            reverse: false,
        },
    );
    let osp0 = doc_split.rebuild(0.35);
    let (sp_top_fid, sp_top_key) =
        find_face_by_tnp_role(&osp0.tnp_registry, sp_base, TnpRole::CapTop).expect("CapTop");
    let sp_top_sig = face_signature_for_id(&osp0, sp_top_fid);

    // Add an asymmetric slot near X = +18 (leaves a huge left piece [-25, +15] and tiny right strip [+21, +25])
    let sk_asym = doc_split.push_feature(
        "AsymSlotSk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 24.0),
            plane_feature_id: None,
            sketch: make_rect_sketch(15.0, -25.0, 6.0, 50.0),
        },
    );
    doc_split.push_feature(
        "AsymSlotCut",
        FeatureKind::ExtrudeCut {
            sketch_id: sk_asym,
            depth_mm: 6.0,
            through_all: false,
            symmetric: false,
            reverse: true,
        },
    );
    // TNP-bound Shell targeting CapTop with `sp_top_sig` (centered at X=0 -> overwhelmingly closer to large left half!)
    // Use thickness_mm = 1.2 mm (< 4.0/2 = 2.0 mm width of the right rib [21, 25]) so Shell is geometrically valid!
    let sh_asym = doc_split.push_feature(
        "ShellOnAsymSplit",
        FeatureKind::Shell {
            remove_face_ids: vec![sp_top_fid],
            face_signatures: vec![sp_top_sig],
            thickness_mm: 1.2,
            face_thickness_overrides: vec![],
        },
    );
    doc_split.bind_tnp_faces(sh_asym, vec![sp_top_key.clone()]);
    let osp1 = doc_split.rebuild(0.35);
    assert!(
        !osp1.has_errors(),
        "C2 asymmetric 80%/8% split Shell with FaceSignature MUST resolve cleanly via TNP 3.0 \
         multi-factor fingerprint (not fail with AmbiguousReference due to adjacency_hash mismatch!): {:?}",
        osp1.diagnostics
    );
    verify_brep_solid_strict(
        osp1.solid.as_ref().unwrap(),
        "C2_AsymSplitShell",
        DEFAULT_MAX_BREP_TOL_MM,
    )
    .unwrap_or_else(|e| panic!("{e}"));
    assert_tnp_strict_complete(&osp1, "C2_AsymSplitShell");
    let split_outcome = "Resolved(TNP3.0_fingerprint)";

    // Also verify Multi-Thickness Shell (`apply_multi_thickness_shell`) on the same concave slotted body
    // produces 100% complete TNP provenance (zero `TnpRole::Unknown` on concave arc-join faces)!
    let (sp_bot_fid, sp_bot_key) =
        find_face_by_tnp_role(&osp0.tnp_registry, sp_base, TnpRole::CapBottom).expect("CapBottom");
    if let Some(f) = doc_split.feature_mut(sh_asym) {
        if let FeatureKind::Shell {
            face_thickness_overrides,
            ..
        } = &mut f.kind
        {
            *face_thickness_overrides = vec![(sp_bot_fid, 1.8)];
        }
    }
    doc_split.bind_tnp_faces(sh_asym, vec![sp_top_key.clone(), sp_bot_key]);
    let osp_multi = doc_split.rebuild(0.35);
    assert!(
        !osp_multi.has_errors(),
        "C2 multi-thickness shell on slotted body failed: {:?}",
        osp_multi.diagnostics
    );
    verify_brep_solid_strict(
        osp_multi.solid.as_ref().unwrap(),
        "C2_AsymSplitMultiShell",
        DEFAULT_MAX_BREP_TOL_MM,
    )
    .unwrap_or_else(|e| panic!("{e}"));
    assert_tnp_strict_complete(&osp_multi, "C2_AsymSplitMultiShell");

    // Symmetric negative control: 50%/50% center slot MUST STILL fail closed with AmbiguousReference!
    let mut doc_sym_split = PartDocument::empty("RegimeC2_SymmetricSplitFailClosed");
    let sk_ss = doc_sym_split.push_feature(
        "BaseSk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: make_rect_sketch(-25.0, -20.0, 50.0, 40.0),
        },
    );
    let ss_base = doc_sym_split.push_feature(
        "BaseBox",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_ss,
            depth_mm: 24.0,
            symmetric: false,
            reverse: false,
        },
    );
    let oss0 = doc_sym_split.rebuild(0.35);
    let (ss_top_fid, ss_top_key) =
        find_face_by_tnp_role(&oss0.tnp_registry, ss_base, TnpRole::CapTop).expect("CapTop");
    let ss_top_sig = face_signature_for_id(&oss0, ss_top_fid);
    let sk_sym_cut = doc_sym_split.push_feature(
        "SymSlotSk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 24.0),
            plane_feature_id: None,
            sketch: make_rect_sketch(-3.0, -25.0, 6.0, 50.0),
        },
    );
    doc_sym_split.push_feature(
        "SymSlotCut",
        FeatureKind::ExtrudeCut {
            sketch_id: sk_sym_cut,
            depth_mm: 6.0,
            through_all: false,
            symmetric: false,
            reverse: true,
        },
    );
    let sh_sym = doc_sym_split.push_feature(
        "ShellOnSymSplit",
        FeatureKind::Shell {
            remove_face_ids: vec![ss_top_fid],
            face_signatures: vec![ss_top_sig],
            thickness_mm: 1.2,
            face_thickness_overrides: vec![],
        },
    );
    doc_sym_split.bind_tnp_faces(sh_sym, vec![ss_top_key]);
    let oss1 = doc_sym_split.rebuild(0.35);
    assert!(
        oss1.diagnostics.iter().any(|d| {
            d.feature_id == sh_sym
                && d.severity == Severity::Error
                && d.code == DiagCode::AmbiguousReference
        }),
        "Symmetric 50%/50% CapTop split MUST remain strictly fail-closed AmbiguousReference: {:?}",
        oss1.diagnostics
    );

    // Split-then-ReMerge topology cycle: split CapTop into 2 faces via slot cut, then refill the
    // slot flush with an ExtrudeBoss so UnifySameDomain coalesces both split children back into
    // one surviving unified top face — verify original CapTop AND both split child keys resolve ExactOne!
    let mut doc_srm = PartDocument::empty("RegimeC2_SplitThenReMerge");
    let sk_srm = doc_srm.push_feature(
        "BaseSk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: make_rect_sketch(-20.0, -15.0, 40.0, 30.0),
        },
    );
    let srm_base = doc_srm.push_feature(
        "BaseBox",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_srm,
            depth_mm: 20.0,
            symmetric: false,
            reverse: false,
        },
    );
    let osrm0 = doc_srm.rebuild(0.35);
    let (_srm_top_fid, srm_top_key) =
        find_face_by_tnp_role(&osrm0.tnp_registry, srm_base, TnpRole::CapTop).expect("CapTop");
    let sk_srm_slot = doc_srm.push_feature(
        "SlotSk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 20.0),
            plane_feature_id: None,
            sketch: make_rect_sketch(-4.0, -20.0, 8.0, 40.0),
        },
    );
    doc_srm.push_feature(
        "SlotCut",
        FeatureKind::ExtrudeCut {
            sketch_id: sk_srm_slot,
            depth_mm: 6.0,
            through_all: false,
            symmetric: false,
            reverse: true,
        },
    );
    let osrm1 = doc_srm.rebuild(0.35);
    assert!(!osrm1.has_errors());
    let TnpResolutionOutcome::AmbiguousSplit(split_fids) = osrm1
        .tnp_registry
        .resolve_face_with_policy(&srm_top_key, TnpResolutionPolicy::ExactOne)
    else {
        panic!("Split-then-ReMerge step 1 must split CapTop into 2 faces");
    };
    assert_eq!(split_fids.len(), 2);
    let split_child_keys: Vec<TnpFaceKey> = split_fids
        .iter()
        .map(|fid| osrm1.tnp_registry.face_id_to_key[fid].clone())
        .collect();

    // Refill the exact slot flush up to Y=20.0 -> UnifySameDomain merges both split children back!
    let sk_srm_fill = doc_srm.push_feature(
        "FillSk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 14.0),
            plane_feature_id: None,
            sketch: make_rect_sketch(-4.0, -15.0, 8.0, 30.0),
        },
    );
    doc_srm.push_feature(
        "FillBoss",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_srm_fill,
            depth_mm: 6.0,
            symmetric: false,
            reverse: false,
        },
    );
    let osrm2 = doc_srm.rebuild(0.35);
    assert!(
        !osrm2.has_errors(),
        "Split-then-ReMerge fill failed: {:?}",
        osrm2.diagnostics
    );
    verify_brep_solid_strict(
        osrm2.solid.as_ref().unwrap(),
        "C2_SplitThenReMerge",
        DEFAULT_MAX_BREP_TOL_MM,
    )
    .unwrap_or_else(|e| panic!("{e}"));
    assert_tnp_strict_complete(&osrm2, "C2_SplitThenReMerge");
    let res_orig = osrm2
        .tnp_registry
        .resolve_face_with_policy(&srm_top_key, TnpResolutionPolicy::ExactOne);
    assert!(
        matches!(res_orig, TnpResolutionOutcome::Resolved(ref v) if v.len() == 1),
        "Original CapTop key must resolve ExactOne after split-then-remerge: {res_orig:?}"
    );
    for ck in &split_child_keys {
        assert_eq!(
            osrm2
                .tnp_registry
                .resolve_face_with_policy(ck, TnpResolutionPolicy::ExactOne),
            res_orig,
            "Intermediate split child key {ck} must also resolve to re-merged face"
        );
    }

    // -----------------------------------------------------------------------
    // C3: Physically Impossible Over-Radius Fillet (R > wall) -> Fail-Closed + Atomic Rollback
    // -----------------------------------------------------------------------
    let mut doc_over = PartDocument::empty("RegimeC3_OverRadiusFailClosed");
    let sk_ov = doc_over.push_feature(
        "ThinRibSk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: make_rect_sketch(-10.0, -10.0, 20.0, 20.0),
        },
    );
    doc_over.push_feature(
        "ThinPlate",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_ov,
            depth_mm: 10.0,
            symmetric: false,
            reverse: false,
        },
    );
    // Cut deep pocket leaving 1.5 mm thin wall around perimeter
    let sk_ov_p = doc_over.push_feature(
        "ThinPocketSk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 10.0),
            plane_feature_id: None,
            sketch: make_rect_sketch(-8.5, -8.5, 17.0, 17.0),
        },
    );
    doc_over.push_feature(
        "ThinPocketCut",
        FeatureKind::ExtrudeCut {
            sketch_id: sk_ov_p,
            depth_mm: 8.5,
            through_all: false,
            symmetric: false,
            reverse: true,
        },
    );
    let ov_pre = doc_over.rebuild(0.35);
    assert!(!ov_pre.has_errors());
    let pre_sha = ov_pre
        .solid
        .as_ref()
        .unwrap()
        .canonical_brep_sha256()
        .unwrap();
    let pre_vol = ov_pre.mass_props.volume_mm3;

    // Pick a top thin-wall rim edge (wall thickness = 1.5 mm) and apply impossible R = 2.5 mm > 1.5 mm!
    let rim_thin = ov_pre
        .mesh
        .edges
        .iter()
        .find(|e| {
            !e.is_circular && (e.midpoint_world_f64()[1] - 10.0).abs() < 0.1 && e.length_mm > 16.0
        })
        .expect("thin wall rim edge");
    let over_fil = doc_over.push_feature(
        "ImpossibleOverRadiusFillet",
        FeatureKind::Fillet {
            edge_ids: vec![rim_thin.id],
            edge_signatures: vec![EdgeSignature::from(rim_thin)],
            radius_mm: 2.5,
            radius_end_mm: None,
        },
    );
    doc_over.auto_bind_tnp_for_feature(over_fil, &ov_pre.tnp_registry);

    let ov_after = doc_over.rebuild(0.35);
    assert!(
        ov_after.has_errors(),
        "C3 over-radius fillet R=2.5 mm on 1.5 mm thin wall MUST fail closed!"
    );
    let err_diag = ov_after
        .diagnostics
        .iter()
        .find(|d| {
            d.feature_id == over_fil && d.severity == Severity::Error && d.code == DiagCode::Kernel
        })
        .unwrap_or_else(|| {
            panic!(
                "C3 over-radius fillet MUST emit Severity::Error + DiagCode::Kernel, got: {:?}",
                ov_after.diagnostics
            )
        });
    assert!(
        err_diag.failure_report.is_some(),
        "C3 over-radius diagnostic should include structured GeometryFailureReport"
    );
    let survived_solid = ov_after
        .solid
        .as_ref()
        .expect("C3 atomic rollback must retain pre-fillet valid solid");
    verify_brep_solid_strict(
        survived_solid,
        "C3_PostOverRadiusRollback",
        DEFAULT_MAX_BREP_TOL_MM,
    )
    .unwrap_or_else(|e| panic!("{e}"));
    assert_eq!(
        survived_solid.canonical_brep_sha256().unwrap(),
        pre_sha,
        "C3 atomic rollback altered pre-fillet B-Rep SHA-256!"
    );
    assert_eq!(
        ov_after.mass_props.volume_mm3.to_bits(),
        pre_vol.to_bits(),
        "C3 atomic rollback altered pre-fillet volume!"
    );

    println!(
        "[Regime C] C1a_trihedral=3_radii_OK | C1b_R3_meets_R1=OK | C2_bool_fillet_merge=OK | \
         C2_asym_split={split_outcome} | C3_over_radius_fail_closed=OK | elapsed={:.2}s",
        t0.elapsed().as_secs_f64()
    );
}

// ===========================================================================
// REGIME D: Full Parametric Edit Chains at Large World Offsets (0m / 250m / 750m)
// ===========================================================================

struct WorldChainRun {
    shift: [f64; 3],
    stage0_vol: f64,
    stage0_com: [f64; 3],
    stage0_faces: u32,
    stage0_edges: u32,
    stage0_keys: BTreeSet<TnpFaceKey>,
    stage0_fp_centroids: BTreeMap<TnpFaceKey, [f64; 3]>,
    stage0_face_sigs: BTreeMap<TnpFaceKey, FaceSignature>,
    stage1_vol: f64,
    stage1_com: [f64; 3],
    stage1_faces: u32,
    stage1_edges: u32,
    stage1_keys: BTreeSet<TnpFaceKey>,
    stage1_fp_centroids: BTreeMap<TnpFaceKey, [f64; 3]>,
    post_vol: f64,
    post_com: [f64; 3],
    post_faces: u32,
    post_edges: u32,
    post_keys: BTreeSet<TnpFaceKey>,
    post_fp_centroids: BTreeMap<TnpFaceKey, [f64; 3]>,
}

struct TnpFaceState {
    keys: BTreeSet<TnpFaceKey>,
    fp_centroids: BTreeMap<TnpFaceKey, [f64; 3]>,
    face_sigs: BTreeMap<TnpFaceKey, FaceSignature>,
}

fn collect_tnp_face_state(out: &RebuildOutput) -> TnpFaceState {
    let mut keys = BTreeSet::new();
    let mut fp_centroids = BTreeMap::new();
    let mut face_sigs = BTreeMap::new();
    for (&fid, k) in &out.tnp_registry.face_id_to_key {
        keys.insert(k.clone());
        if let Some(fp) = out.tnp_registry.face_fingerprints.get(k) {
            fp_centroids.insert(k.clone(), fp.centroid_mm);
        }
        if let Some(mf) = out.mesh.faces.iter().find(|f| f.id == fid) {
            face_sigs.insert(k.clone(), FaceSignature::from(mf));
        }
    }
    TnpFaceState {
        keys,
        fp_centroids,
        face_sigs,
    }
}

fn run_parametric_chain_at_world_offset(tag: &str, shift: [f64; 3]) -> WorldChainRun {
    // BasePlane::Top has u_axis = +X, v_axis = -Z, normal = +Y.
    // Shifting world by [dx, dy, dz] -> plane.offset += dy, sketch u += dx, sketch v += -dz.
    let [dx, dy, dz] = shift;
    let su = dx;
    let sv = -dz;

    let mut doc = PartDocument::empty(format!("RegimeD_{tag}"));
    doc.parameters.push(GlobalParameter::new("base_h", "24.0"));
    doc.parameters
        .push(GlobalParameter::new("pocket_d", "10.0"));
    doc.parameters.push(GlobalParameter::new("fillet_r", "1.5"));

    // 1. Base ExtrudeBoss (56 x 44 x base_h)
    let sk_base = doc.push_feature(
        "BaseSk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, dy),
            plane_feature_id: None,
            sketch: make_rect_sketch(su - 28.0, sv - 22.0, 56.0, 44.0),
        },
    );
    let base_id = doc.push_feature(
        "BaseBoss",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_base,
            depth_mm: 24.0,
            symmetric: false,
            reverse: false,
        },
    );
    bind_param(&mut doc, base_id, "depth_mm", "base_h");

    // 2. ExtrudeCut pocket from bottom upward (`Y in [dy, dy + pocket_d]`) so depth edit is clean
    //    regardless of `base_h` edits!
    let sk_pok = doc.push_feature(
        "PocketSk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, dy),
            plane_feature_id: None,
            sketch: make_rect_sketch(su - 10.0, sv - 8.0, 20.0, 16.0),
        },
    );
    let pok_id = doc.push_feature(
        "PocketCut",
        FeatureKind::ExtrudeCut {
            sketch_id: sk_pok,
            depth_mm: 10.0,
            through_all: false,
            symmetric: false,
            reverse: false,
        },
    );
    bind_param(&mut doc, pok_id, "depth_mm", "pocket_d");

    // 3. HoleWizard counterbored through-hole at (+19, +12) in local Top (u, v)
    doc.push_feature(
        "MountHole",
        FeatureKind::HoleWizard {
            plane: PlaneRef::new(BasePlane::Top, dy),
            x_mm: su + 19.0,
            y_mm: sv + 12.0,
            diameter_mm: 6.0,
            depth_mm: 12.0,
            through_all: true,
            counterbore_dia_mm: 10.0,
            counterbore_depth_mm: 4.0,
            thread_designation: None,
            countersink_dia_mm: 0.0,
            countersink_angle_deg: 90.0,
            modeled_thread_3d: false,
        },
    );

    let pre = doc.rebuild(0.35);
    assert!(
        !pre.has_errors(),
        "RegimeD[{tag}] pre-finishing rebuild failed: {:?}",
        pre.diagnostics
    );

    // 4. TNP-bound Fillet on one outer top edge (`CapTop ∩ Side`) AND one boolean pocket rim edge (`CapBottom ∩ Pocket`)
    let mut top_outer_edge: Option<(u32, TnpEdgeKey)> = None;
    let mut pocket_rim_edge: Option<(u32, TnpEdgeKey)> = None;
    let mut opp_outer_edge: Option<(u32, TnpEdgeKey)> = None;

    for (&eid, ek) in &pre.tnp_registry.edge_id_to_key {
        let a_base_top = ek.face_a.feature_id == base_id && ek.face_a.role == TnpRole::CapTop;
        let b_base_top = ek.face_b.feature_id == base_id && ek.face_b.role == TnpRole::CapTop;
        let a_base_side = ek.face_a.feature_id == base_id && ek.face_a.role == TnpRole::Side;
        let b_base_side = ek.face_b.feature_id == base_id && ek.face_b.role == TnpRole::Side;
        let a_base_bot = ek.face_a.feature_id == base_id && ek.face_a.role == TnpRole::CapBottom;
        let b_base_bot = ek.face_b.feature_id == base_id && ek.face_b.role == TnpRole::CapBottom;
        let a_pok = ek.face_a.feature_id == pok_id;
        let b_pok = ek.face_b.feature_id == pok_id;

        if (a_base_top && b_base_side) || (b_base_top && a_base_side) {
            let side_idx = if a_base_side {
                ek.face_a.local_index
            } else {
                ek.face_b.local_index
            };
            if side_idx == 0 {
                top_outer_edge = Some((eid, ek.clone()));
            } else if side_idx == 2 {
                opp_outer_edge = Some((eid, ek.clone()));
            }
        } else if (a_base_bot && b_pok) || (b_base_bot && a_pok) {
            let pok_idx = if a_pok {
                ek.face_a.local_index
            } else {
                ek.face_b.local_index
            };
            if pok_idx == 0 {
                pocket_rim_edge = Some((eid, ek.clone()));
            }
        }
    }
    let (e_top_id, e_top_key) = top_outer_edge.expect("Base CapTop ∩ Side(0) edge");
    let (e_pok_id, e_pok_key) = pocket_rim_edge.expect("Base CapBottom ∩ Pocket(0) edge");
    let (e_opp_id, e_opp_key) = opp_outer_edge.expect("Base CapTop ∩ Side(2) edge");

    let fil_id = doc.push_feature(
        "WorldFillet",
        FeatureKind::Fillet {
            edge_ids: vec![e_top_id, e_pok_id],
            edge_signatures: vec![
                edge_signature_for_id(&pre, e_top_id),
                edge_signature_for_id(&pre, e_pok_id),
            ],
            radius_mm: 1.5,
            radius_end_mm: None,
        },
    );
    doc.bind_tnp_edges(fil_id, vec![e_top_key, e_pok_key]);
    bind_param(&mut doc, fil_id, "radius_mm", "fillet_r");

    // 5. TNP-bound Chamfer on opposite top edge (`CapTop ∩ Side(2)`)
    let ch_id = doc.push_feature(
        "WorldChamfer",
        FeatureKind::Chamfer {
            edge_ids: vec![e_opp_id],
            edge_signatures: vec![edge_signature_for_id(&pre, e_opp_id)],
            distance_mm: 1.2,
        },
    );
    doc.bind_tnp_edges(ch_id, vec![e_opp_key]);

    // 6. TNP-bound SketchOnFace + ExtrudeBoss pin anchored on CapTop!
    let (cap_top_fid, cap_top_key) =
        find_face_by_tnp_role(&pre.tnp_registry, base_id, TnpRole::CapTop).expect("CapTop");
    let sof_id = doc.push_feature(
        "TopPinSk",
        FeatureKind::SketchOnFace {
            face_id: cap_top_fid,
            face_signature: face_signature_for_id(&pre, cap_top_fid),
            fallback_plane: PlaneRef::new(BasePlane::Top, dy + 24.0),
            sketch: make_circle_sketch(-14.0, -8.0, 4.0),
        },
    );
    doc.bind_tnp_faces(sof_id, vec![cap_top_key]);
    doc.push_feature(
        "TopPinBoss",
        FeatureKind::ExtrudeBoss {
            sketch_id: sof_id,
            depth_mm: 8.0,
            symmetric: false,
            reverse: false,
        },
    );

    // Stage 0: Initial build
    let mut history = UndoHistory::default();
    let mut cache = RebuildCache::default();
    let mut snapshots = Vec::new();
    let (s0, out0, m0) = capture_snapshot(
        &doc,
        &mut cache,
        &format!("RegimeD_{tag}_stage0"),
        DEFAULT_MAX_BREP_TOL_MM,
    );
    let s0_state = collect_tnp_face_state(&out0);
    snapshots.push(s0);

    // Stage 1: Parametric edit (base_h 24->30, pocket_d 10->14, fillet_r 1.5->2.0)
    history.push(doc.clone());
    set_param(&mut doc, "base_h", "30.0");
    set_param(&mut doc, "pocket_d", "14.0");
    set_param(&mut doc, "fillet_r", "2.0");
    let (s1, out1, m1) = capture_snapshot(
        &doc,
        &mut cache,
        &format!("RegimeD_{tag}_stage1"),
        DEFAULT_MAX_BREP_TOL_MM,
    );
    let s1_state = collect_tnp_face_state(&out1);
    snapshots.push(s1);

    // Stage 2: Full Undo -> Redo round-trip
    doc = verify_full_undo_redo(
        doc,
        &mut history,
        &mut cache,
        &snapshots,
        &format!("RegimeD_{tag}"),
    );

    // Stage 3: .hcad & .hcproj Save/Reopen + Post-Reopen Edit (base_h 30->26, pocket_d 14->11, fillet_r 2.0->1.75)
    let post_cell = std::cell::RefCell::new(None);
    verify_save_reopen_and_post_edit(
        &doc,
        snapshots.last().unwrap(),
        &format!("regime_d_{tag}"),
        DEFAULT_MAX_BREP_TOL_MM,
        |d_edit| {
            set_param(d_edit, "base_h", "26.0");
            set_param(d_edit, "pocket_d", "11.0");
            set_param(d_edit, "fillet_r", "1.75");
        },
        |_d_post, out_post, m_post| {
            let post_state = collect_tnp_face_state(out_post);
            *post_cell.borrow_mut() = Some((
                m_post.volume_mm3,
                m_post.center_of_mass,
                m_post.num_faces,
                m_post.num_edges,
                post_state.keys,
                post_state.fp_centroids,
            ));
        },
    );
    let (post_vol, post_com, post_faces, post_edges, post_keys, post_fp_centroids) =
        post_cell.into_inner().expect("post_result populated");

    WorldChainRun {
        shift,
        stage0_vol: m0.volume_mm3,
        stage0_com: m0.center_of_mass,
        stage0_faces: m0.num_faces,
        stage0_edges: m0.num_edges,
        stage0_keys: s0_state.keys,
        stage0_fp_centroids: s0_state.fp_centroids,
        stage0_face_sigs: s0_state.face_sigs,
        stage1_vol: m1.volume_mm3,
        stage1_com: m1.center_of_mass,
        stage1_faces: m1.num_faces,
        stage1_edges: m1.num_edges,
        stage1_keys: s1_state.keys,
        stage1_fp_centroids: s1_state.fp_centroids,
        post_vol,
        post_com,
        post_faces,
        post_edges,
        post_keys,
        post_fp_centroids,
    }
}

fn com_translation_err(com_w: [f64; 3], shift: [f64; 3], com_0: [f64; 3]) -> f64 {
    let dx = (com_w[0] - shift[0]) - com_0[0];
    let dy = (com_w[1] - shift[1]) - com_0[1];
    let dz = (com_w[2] - shift[2]) - com_0[2];
    (dx * dx + dy * dy + dz * dz).sqrt()
}

#[test]
fn regime_d_full_parametric_edit_chains_at_0m_250m_750m() {
    let t0 = Instant::now();

    let run_0 = run_parametric_chain_at_world_offset("0m", [0.0, 0.0, 0.0]);
    let run_250 = run_parametric_chain_at_world_offset("250m", [250_000.0, -125_000.0, 187_500.0]);
    let run_750 = run_parametric_chain_at_world_offset("750m", [750_000.0, -375_000.0, 562_500.0]);

    for (label, run) in [("250m", &run_250), ("750m", &run_750)] {
        for (stage, v_w, com_w, f_w, e_w, k_w, fp_w, v_0, com_0, f_0, e_0, k_0, fp_0) in [
            (
                "stage0",
                run.stage0_vol,
                run.stage0_com,
                run.stage0_faces,
                run.stage0_edges,
                &run.stage0_keys,
                &run.stage0_fp_centroids,
                run_0.stage0_vol,
                run_0.stage0_com,
                run_0.stage0_faces,
                run_0.stage0_edges,
                &run_0.stage0_keys,
                &run_0.stage0_fp_centroids,
            ),
            (
                "stage1",
                run.stage1_vol,
                run.stage1_com,
                run.stage1_faces,
                run.stage1_edges,
                &run.stage1_keys,
                &run.stage1_fp_centroids,
                run_0.stage1_vol,
                run_0.stage1_com,
                run_0.stage1_faces,
                run_0.stage1_edges,
                &run_0.stage1_keys,
                &run_0.stage1_fp_centroids,
            ),
            (
                "post_reopen",
                run.post_vol,
                run.post_com,
                run.post_faces,
                run.post_edges,
                &run.post_keys,
                &run.post_fp_centroids,
                run_0.post_vol,
                run_0.post_com,
                run_0.post_faces,
                run_0.post_edges,
                &run_0.post_keys,
                &run_0.post_fp_centroids,
            ),
        ] {
            let vol_rel = ((v_w - v_0) / v_0).abs();
            assert!(
                vol_rel < 1e-6,
                "RegimeD[{label}][{stage}] volume drift {vol_rel:.3e} >= 1e-6 (0m={v_0:.6}, {label}={v_w:.6})"
            );
            let com_err = com_translation_err(com_w, run.shift, com_0);
            assert!(
                com_err < 1e-4,
                "RegimeD[{label}][{stage}] centroid translation error {com_err:.3e} mm >= 1e-4 mm"
            );
            assert_eq!(
                f_w, f_0,
                "RegimeD[{label}][{stage}] face count drifted ({f_w} vs 0m={f_0})"
            );
            assert_eq!(
                e_w, e_0,
                "RegimeD[{label}][{stage}] edge count drifted ({e_w} vs 0m={e_0})"
            );
            assert_eq!(
                k_w, k_0,
                "RegimeD[{label}][{stage}] TnpFaceKey set drifted vs 0m!"
            );

            // Check TNP geometric fingerprint centroid translation invariance (f64 precision budget!)
            let mut max_fp_err = 0.0_f64;
            for (fk, &c0) in fp_0 {
                let cw = fp_w
                    .get(fk)
                    .unwrap_or_else(|| panic!("RegimeD[{label}][{stage}] missing fp for {fk}"));
                let err = com_translation_err(*cw, run.shift, c0);
                max_fp_err = max_fp_err.max(err);
            }
            assert!(
                max_fp_err < 1e-4,
                "RegimeD[{label}][{stage}] TnpGeometryFingerprint centroid translation drift \
                 {max_fp_err:.6} mm >= 1e-4 mm (f32 quantization leak in TnpRegistry fingerprints!)"
            );
        }

        // Check FaceSignature structural parity (surface_type, normal, area, radius, is_internal)
        for (fk, sig0) in &run_0.stage0_face_sigs {
            let sigw = run
                .stage0_face_sigs
                .get(fk)
                .unwrap_or_else(|| panic!("RegimeD[{label}] missing FaceSignature for {fk}"));
            assert_eq!(
                sigw.surface_type, sig0.surface_type,
                "{label} {fk} surface_type"
            );
            assert_eq!(sigw.is_planar, sig0.is_planar, "{label} {fk} is_planar");
            assert_eq!(
                sigw.is_cylindrical, sig0.is_cylindrical,
                "{label} {fk} is_cylindrical"
            );
            assert_eq!(
                sigw.is_internal, sig0.is_internal,
                "{label} {fk} is_internal"
            );
            let ndot = sigw.normal[0] * sig0.normal[0]
                + sigw.normal[1] * sig0.normal[1]
                + sigw.normal[2] * sig0.normal[2];
            assert!(
                ndot > 0.9999,
                "RegimeD[{label}] {fk} normal drifted (dot={ndot:.6})"
            );
            if let (Some(a0), Some(aw)) = (sig0.area_mm2, sigw.area_mm2) {
                let arel = ((aw - a0) / a0.max(1e-6)).abs();
                assert!(
                    arel < 1e-5,
                    "RegimeD[{label}] {fk} area drifted {arel:.3e} ({a0:.4} vs {aw:.4})"
                );
            }
        }
    }

    // Also check TNP edge fingerprint midpoint & bbox translation invariance + curved/shell ops at 750 m!
    let run_750_frac =
        run_parametric_chain_at_world_offset("750m_frac", [750_000.37, -375_000.19, 562_500.83]);
    let vol_rel_750_frac = ((run_750_frac.post_vol - run_0.post_vol) / run_0.post_vol).abs();
    let com_err_750_frac =
        com_translation_err(run_750_frac.post_com, run_750_frac.shift, run_0.post_com);
    assert!(
        vol_rel_750_frac < 1e-6 && com_err_750_frac < 1e-4,
        "RegimeD[750m_frac] drift: vol_rel={vol_rel_750_frac:.3e} com_err={com_err_750_frac:.3e}"
    );
    assert_eq!(run_750_frac.post_keys, run_0.post_keys);
    for (fk, &c0) in &run_0.post_fp_centroids {
        let cw = run_750_frac
            .post_fp_centroids
            .get(fk)
            .expect("750m_frac fp");
        let err = com_translation_err(*cw, run_750_frac.shift, c0);
        assert!(
            err < 1e-4,
            "RegimeD[750m_frac] TnpGeometryFingerprint centroid drift {err:.6} mm for {fk}"
        );
    }

    let com_err_250 = com_translation_err(run_250.post_com, run_250.shift, run_0.post_com);
    let com_err_750 = com_translation_err(run_750.post_com, run_750.shift, run_0.post_com);
    let vol_rel_750 = ((run_750.post_vol - run_0.post_vol) / run_0.post_vol).abs();
    let max_fp_250 = run_0
        .stage0_fp_centroids
        .iter()
        .map(|(fk, &c0)| com_translation_err(run_250.stage0_fp_centroids[fk], run_250.shift, c0))
        .fold(0.0_f64, f64::max);
    let max_fp_750 = run_0
        .stage0_fp_centroids
        .iter()
        .map(|(fk, &c0)| com_translation_err(run_750.stage0_fp_centroids[fk], run_750.shift, c0))
        .fold(0.0_f64, f64::max);
    println!(
        "[Regime D1 0m/250m/750m] vol_0m={:.3} mm3 | 750m_vol_rel={vol_rel_750:.2e} | \
         com_err_250m={com_err_250:.2e}mm com_err_750m={com_err_750:.2e}mm | \
         fp_err_250m={max_fp_250:.2e}mm fp_err_750m={max_fp_750:.2e}mm | \
         750m_frac_vrel={vol_rel_750_frac:.2e} | faces={} edges={} | elapsed={:.2}s",
        run_0.post_vol,
        run_0.post_faces,
        run_0.post_edges,
        t0.elapsed().as_secs_f64()
    );
}

#[derive(Clone, Copy)]
struct EdgeFpCoords {
    midpoint: [f64; 3],
    bbox_min: [f64; 3],
    bbox_max: [f64; 3],
}

struct CurvedWorldRun {
    fil_vol: f64,
    fil_area: f64,
    fil_com: [f64; 3],
    fil_faces: u32,
    fil_edges: u32,
    shell_vol: f64,
    var_fil_vol: f64,
    char_len_mm: f64,
    edge_fps: BTreeMap<TnpEdgeKey, EdgeFpCoords>,
}

#[test]
fn regime_d2_large_world_750m_curved_fillet_thin_shell_and_edge_fingerprints() {
    let t0 = Instant::now();
    // D2: Stress curved circular-bore Fillet + thin 0.25 mm Shell + variable-radius Fillet directly inside PartDocument at 0 m vs 750 m!
    let build_curved_shell_at_shift = |tag: &str, shift: [f64; 3]| -> CurvedWorldRun {
        let [dx, dy, dz] = shift;
        let su = dx;
        let sv = -dz;
        let mut dc = PartDocument::empty(format!("RegimeD2_{tag}"));
        let sk = dc.push_feature(
            "CylSk",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, dy),
                plane_feature_id: None,
                sketch: make_rect_sketch(su - 20.0, sv - 20.0, 40.0, 40.0),
            },
        );
        let bx = dc.push_feature(
            "Box",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk,
                depth_mm: 24.0,
                symmetric: false,
                reverse: false,
            },
        );
        // Through circular bore -> curved circular intersection edge at CapTop!
        let sk_b = dc.push_feature(
            "BoreSk",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, dy),
                plane_feature_id: None,
                sketch: make_circle_sketch(su, sv, 7.0),
            },
        );
        let bore = dc.push_feature(
            "BoreCut",
            FeatureKind::ExtrudeCut {
                sketch_id: sk_b,
                depth_mm: 24.0,
                through_all: true,
                symmetric: false,
                reverse: false,
            },
        );
        let pre = dc.rebuild(0.35);
        assert!(
            !pre.has_errors(),
            "D2[{tag}] pre-fillet failed: {:?}",
            pre.diagnostics
        );
        // Locate circular bore rim edge (CapTop ∩ BoreCut)
        let (circ_eid, circ_ek) = pre
            .tnp_registry
            .edge_id_to_key
            .iter()
            .find(|(_, ek)| {
                let a_top = ek.face_a.feature_id == bx && ek.face_a.role == TnpRole::CapTop;
                let b_top = ek.face_b.feature_id == bx && ek.face_b.role == TnpRole::CapTop;
                let a_b = ek.face_a.feature_id == bore;
                let b_b = ek.face_b.feature_id == bore;
                (a_top && b_b) || (b_top && a_b)
            })
            .map(|(&eid, ek)| (eid, ek.clone()))
            .expect("circular bore rim edge");
        let fil = dc.push_feature(
            "CurvedBoreRimFillet",
            FeatureKind::Fillet {
                edge_ids: vec![circ_eid],
                edge_signatures: vec![edge_signature_for_id(&pre, circ_eid)],
                radius_mm: 1.8,
                radius_end_mm: None,
            },
        );
        dc.bind_tnp_edges(fil, vec![circ_ek]);
        let post_fil = dc.rebuild(0.35);
        assert!(
            !post_fil.has_errors(),
            "D2[{tag}] curved bore rim fillet at {shift:?} failed: {:?}",
            post_fil.diagnostics
        );
        let mf = verify_brep_solid_strict(
            post_fil.solid.as_ref().unwrap(),
            &format!("D2_{tag}_CurvedFillet"),
            DEFAULT_MAX_BREP_TOL_MM,
        )
        .unwrap_or_else(|e| panic!("{e}"));
        assert_tnp_strict_complete(&post_fil, &format!("D2_{tag}_CurvedFillet"));

        // Collect edge fingerprint midpoints, bboxes & characteristic_length_mm for f64 invariance check
        let edge_mids: BTreeMap<TnpEdgeKey, EdgeFpCoords> = post_fil
            .tnp_registry
            .edge_fingerprints
            .iter()
            .map(|(k, fp)| {
                (
                    k.clone(),
                    EdgeFpCoords {
                        midpoint: fp.midpoint_mm,
                        bbox_min: fp.bbox_min_mm,
                        bbox_max: fp.bbox_max_mm,
                    },
                )
            })
            .collect();
        let char_len_fil = post_fil.tnp_registry.characteristic_length_mm;

        // Also test thin 0.25 mm Shell + 3-edge trihedral corner Fillet + variable-radius Fillet at 0 m vs 750 m!
        let mut ds = PartDocument::empty(format!("RegimeD2_ThinShell_{tag}"));
        let sks = ds.push_feature(
            "SkS",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, dy),
                plane_feature_id: None,
                sketch: make_rect_sketch(su - 15.0, sv - 15.0, 30.0, 30.0),
            },
        );
        let bxs = ds.push_feature(
            "BxS",
            FeatureKind::ExtrudeBoss {
                sketch_id: sks,
                depth_mm: 20.0,
                symmetric: false,
                reverse: false,
            },
        );
        let os0 = ds.rebuild(0.35);
        let (tfid, tkey) = find_face_by_tnp_role(&os0.tnp_registry, bxs, TnpRole::CapTop).unwrap();
        let sh = ds.push_feature(
            "ThinShell750m",
            FeatureKind::Shell {
                remove_face_ids: vec![tfid],
                face_signatures: vec![face_signature_for_id(&os0, tfid)],
                thickness_mm: 0.25,
                face_thickness_overrides: vec![],
            },
        );
        ds.bind_tnp_faces(sh, vec![tkey]);
        let os1 = ds.rebuild(0.35);
        assert!(
            !os1.has_errors(),
            "D2[{tag}] thin 0.25 mm Shell at {shift:?} failed: {:?}",
            os1.diagnostics
        );
        let ms = verify_brep_solid_strict(
            os1.solid.as_ref().unwrap(),
            &format!("D2_{tag}_ThinShell"),
            THIN_WALL_MAX_BREP_TOL_MM,
        )
        .unwrap_or_else(|e| panic!("{e}"));
        assert_tnp_strict_complete(&os1, &format!("D2_{tag}_ThinShell"));

        // Variable-radius Fillet (R = 1.0 -> 2.4 mm) on a straight top edge at 0 m vs 750 m!
        let mut dv = PartDocument::empty(format!("RegimeD2_VarFillet_{tag}"));
        let skv = dv.push_feature(
            "SkV",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, dy),
                plane_feature_id: None,
                sketch: make_rect_sketch(su - 20.0, sv - 15.0, 40.0, 30.0),
            },
        );
        let bxv = dv.push_feature(
            "BxV",
            FeatureKind::ExtrudeBoss {
                sketch_id: skv,
                depth_mm: 20.0,
                symmetric: false,
                reverse: false,
            },
        );
        let ov0 = dv.rebuild(0.35);
        let (veid, vek) = ov0
            .tnp_registry
            .edge_id_to_key
            .iter()
            .find(|(_, ek)| {
                let a_top = ek.face_a.feature_id == bxv && ek.face_a.role == TnpRole::CapTop;
                let b_top = ek.face_b.feature_id == bxv && ek.face_b.role == TnpRole::CapTop;
                let a_s0 = ek.face_a.feature_id == bxv
                    && ek.face_a.role == TnpRole::Side
                    && ek.face_a.local_index == 0;
                let b_s0 = ek.face_b.feature_id == bxv
                    && ek.face_b.role == TnpRole::Side
                    && ek.face_b.local_index == 0;
                (a_top && b_s0) || (b_top && a_s0)
            })
            .map(|(&eid, ek)| (eid, ek.clone()))
            .expect("variable fillet edge");
        let vfil = dv.push_feature(
            "VarFillet750m",
            FeatureKind::Fillet {
                edge_ids: vec![veid],
                edge_signatures: vec![edge_signature_for_id(&ov0, veid)],
                radius_mm: 1.0,
                radius_end_mm: Some(2.4),
            },
        );
        dv.bind_tnp_edges(vfil, vec![vek]);
        let ov1 = dv.rebuild(0.35);
        assert!(
            !ov1.has_errors(),
            "D2[{tag}] variable-radius fillet at {shift:?} failed: {:?}",
            ov1.diagnostics
        );
        let mv = verify_brep_solid_strict(
            ov1.solid.as_ref().unwrap(),
            &format!("D2_{tag}_VarFillet"),
            DEFAULT_MAX_BREP_TOL_MM,
        )
        .unwrap_or_else(|e| panic!("{e}"));
        assert_tnp_strict_complete(&ov1, &format!("D2_{tag}_VarFillet"));

        CurvedWorldRun {
            fil_vol: mf.volume_mm3,
            fil_area: mf.surface_area_mm2,
            fil_com: mf.center_of_mass,
            fil_faces: mf.num_faces,
            fil_edges: mf.num_edges,
            shell_vol: ms.volume_mm3,
            var_fil_vol: mv.volume_mm3,
            char_len_mm: char_len_fil,
            edge_fps: edge_mids,
        }
    };

    let r0 = build_curved_shell_at_shift("0m", [0.0, 0.0, 0.0]);
    let shift750 = [750_000.0, -375_000.0, 562_500.0];
    let r7 = build_curved_shell_at_shift("750m", shift750);

    let d2_vrel = ((r7.fil_vol - r0.fil_vol) / r0.fil_vol).abs();
    let d2_arel = ((r7.fil_area - r0.fil_area) / r0.fil_area).abs();
    let d2_cerr = com_translation_err(r7.fil_com, shift750, r0.fil_com);
    let d2_sh_rel = ((r7.shell_vol - r0.shell_vol) / r0.shell_vol).abs();
    let d2_vf_rel = ((r7.var_fil_vol - r0.var_fil_vol) / r0.var_fil_vol).abs();
    let d2_cl_err = (r7.char_len_mm - r0.char_len_mm).abs();
    assert!(
        d2_vrel < 1e-6
            && d2_arel < 1e-6
            && d2_cerr < 1e-4
            && r7.fil_faces == r0.fil_faces
            && r7.fil_edges == r0.fil_edges,
        "D2[750m] curved bore fillet drift: vrel={d2_vrel:.3e} arel={d2_arel:.3e} cerr={d2_cerr:.3e} F={}/{} E={}/{}",
        r7.fil_faces,
        r0.fil_faces,
        r7.fil_edges,
        r0.fil_edges
    );
    assert!(
        d2_sh_rel < 1e-6,
        "D2[750m] thin 0.25mm Shell vol drift {d2_sh_rel:.3e} ({:.6} vs {:.6})",
        r0.shell_vol,
        r7.shell_vol
    );
    assert!(
        d2_vf_rel < 1e-6,
        "D2[750m] variable-radius fillet vol drift {d2_vf_rel:.3e} ({:.6} vs {:.6})",
        r0.var_fil_vol,
        r7.var_fil_vol
    );
    assert!(
        d2_cl_err < 1e-4,
        "D2[750m] characteristic_length_mm drifted {d2_cl_err:.6} mm ({:.6} vs {:.6})",
        r0.char_len_mm,
        r7.char_len_mm
    );
    let mut max_efp_err = 0.0_f64;
    let mut max_ebbox_err = 0.0_f64;
    for (ek, &e0) in &r0.edge_fps {
        let &e7 = r7
            .edge_fps
            .get(ek)
            .unwrap_or_else(|| panic!("D2[750m] missing edge fingerprint for {ek}"));
        max_efp_err = max_efp_err.max(com_translation_err(e7.midpoint, shift750, e0.midpoint));
        max_ebbox_err = max_ebbox_err
            .max(com_translation_err(e7.bbox_min, shift750, e0.bbox_min))
            .max(com_translation_err(e7.bbox_max, shift750, e0.bbox_max));
    }
    assert!(
        max_efp_err < 1e-4 && max_ebbox_err < 1e-4,
        "D2[750m] TnpEdgeFingerprint translation drift: mid={max_efp_err:.6} mm bbox={max_ebbox_err:.6} mm!"
    );

    println!(
        "[Regime D2 750m curved/var fillet + thin shell] curved_vrel={d2_vrel:.2e} \
         var_fillet_vrel={d2_vf_rel:.2e} thin_shell_vrel={d2_sh_rel:.2e} \
         com_err={d2_cerr:.2e}mm char_len_err={d2_cl_err:.2e}mm \
         edge_fp_err={max_efp_err:.2e}mm edge_bbox_err={max_ebbox_err:.2e}mm | elapsed={:.2}s",
        t0.elapsed().as_secs_f64()
    );
}
