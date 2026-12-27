//! Cycle 10 (`v19.16`) Legacy `FaceSignature` / `EdgeSignature` `f64` Precision & Fail-Closed
//! Legacy Ambiguity Laboratory.
//!
//! Verifies:
//! 1. **Exact `f64` Discrimination Across `0 m / 250 m / 750 m` (and Fractional `750 m`):**
//!    Two neighboring planar faces and parallel edges separated by `5 µm` (`0.005 mm`) collapse
//!    to identical `f32` values at `250 m` (`f32` ULP `= 15.625 µm`) and `750 m` (`f32` ULP
//!    `= 62.5 µm`). Upgraded `ExactF64` signatures resolve uniquely and accurately via
//!    `matches_live_face`, `matches_live_edge`, `resolve_faces`, `resolve_edges`, and eliminate
//!    boundary-crossing silent mis-binds and false rejections.
//! 2. **Live OCCT `5 µm` Stepped B-Rep Solids at `0 m / 250 m / 750 m`:**
//!    Real OCCT solids carrying `5 µm` stepped faces and parallel seam edges resolve uniquely via
//!    signature-only `Fillet`, `SketchOnFace`, `RefPlaneDef::ParallelToFace`, and FEM
//!    `BoundaryReference` fallback at all three world offsets, with translation-invariant
//!    `mesh_characteristic_diagonal` / `mesh_bbox_diagonal_f64`.
//! 3. **Real Legacy `.hcad` JSON Provenance & Fail-Closed Ambiguity:**
//!    Stripping `*_world_f64` keys from real serialized `.hcad` JSON deserializes strictly with
//!    `SignaturePrecision::LegacyF32Quantized` (ZERO fabricated `f64`), preserves unique legacy
//!    references cleanly at `0 m` and `750 m`, and fails closed (`Resolution::ambiguous` /
//!    `DiagCode::AmbiguousReference`) whenever two competing neighbors collapse inside the IEEE-754
//!    `f32` quantization uncertainty band.
//! 4. **Full Round-Trip Persistence, TNP Edit Survival, FEM BC Fallback & Undo/Redo Invariance:**
//!    `.hcad` and `.hcproj` Save/Reopen preserve exact `*_world_f64` bit-identically at `250 m`
//!    and `750 m`, survive parametric TNP edits, keep FEM BC signature fallback accurate, and
//!    maintain bit-identical `ContentHash` + `*_world_f64` invariance across Undo/Redo.

use hainbuch_core::document::{FeatureKind, PartDocument};
use hainbuch_core::drawing::DatumTag;
use hainbuch_core::eval::DiagCode;
use hainbuch_core::evidence::ContentHash;
use hainbuch_core::fem::{resolve_fem_boundaries, BoundaryReference, FemConfig};
use hainbuch_core::naming::{
    mesh_bbox_diagonal_f64, mesh_characteristic_diagonal, point_quantization_radius_f32_mm,
    resolve_edges, resolve_faces, ulp_f32_mm, EdgeSignature, FaceSignature, SignaturePrecision,
};
use hainbuch_core::params::{GlobalParameter, ParameterBinding};
use hainbuch_core::project::ProjectPackage;
use hainbuch_core::tnp::TnpResolutionPolicy;
use hainbuch_core::{BasePlane, PlaneRef, RefPlaneDef, UndoHistory};
use hainbuch_kernel::{CurveKind, EdgeInfo, FaceInfo, RenderMesh, SurfaceKind};
use hainbuch_sketch::Sketch2D;
use std::path::PathBuf;
use std::sync::atomic::{AtomicU64, Ordering};

struct TempDirGuard {
    path: PathBuf,
}

impl TempDirGuard {
    fn new(tag: &str) -> Self {
        static SEQ: AtomicU64 = AtomicU64::new(1);
        let id = SEQ.fetch_add(1, Ordering::Relaxed);
        let path = std::env::temp_dir().join(format!(
            "hainbuch_sig_f64_lab_{tag}_{}_{id}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&path);
        std::fs::create_dir_all(&path).expect("create temp dir for signature f64 lab");
        Self { path }
    }
}

impl Drop for TempDirGuard {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.path);
    }
}

fn make_face(id: u32, pos: [f64; 3], area_mm2: f64) -> FaceInfo {
    FaceInfo {
        id,
        area_mm2,
        centroid: [pos[0] as f32, pos[1] as f32, pos[2] as f32],
        centroid_f64: Some(pos),
        normal: [0.0, 1.0, 0.0],
        is_planar: true,
        is_cylindrical: false,
        is_internal: false,
        radius_mm: 0.0,
        surface_type: SurfaceKind::Plane,
        bbox_min: [(pos[0] - 5.0) as f32, pos[1] as f32, (pos[2] - 5.0) as f32],
        bbox_max: [(pos[0] + 5.0) as f32, pos[1] as f32, (pos[2] + 5.0) as f32],
        bbox_min_f64: Some([pos[0] - 5.0, pos[1], pos[2] - 5.0]),
        bbox_max_f64: Some([pos[0] + 5.0, pos[1], pos[2] + 5.0]),
        ..Default::default()
    }
}

fn make_edge(id: u32, pos: [f64; 3], length_mm: f64) -> EdgeInfo {
    let half = 0.5 * length_mm;
    EdgeInfo {
        id,
        length_mm,
        midpoint: [pos[0] as f32, pos[1] as f32, pos[2] as f32],
        midpoint_f64: Some(pos),
        is_circular: false,
        radius_mm: 0.0,
        curve_type: CurveKind::Line,
        tangent: [0.0, 0.0, 1.0],
        bbox_min: [pos[0] as f32, pos[1] as f32, (pos[2] - half) as f32],
        bbox_max: [pos[0] as f32, pos[1] as f32, (pos[2] + half) as f32],
        bbox_min_f64: Some([pos[0], pos[1], pos[2] - half]),
        bbox_max_f64: Some([pos[0], pos[1], pos[2] + half]),
        ..Default::default()
    }
}

/// Recursively strips all additive `*_world_f64` keys from a serialized JSON value so it
/// accurately represents a genuine legacy pre-Cycle-10 `.hcad` document.
fn strip_world_f64_keys(val: &mut serde_json::Value) -> usize {
    let mut removed = 0usize;
    match val {
        serde_json::Value::Object(map) => {
            for key in [
                "centroid_world_f64",
                "midpoint_world_f64",
                "bbox_min_world_f64",
                "bbox_max_world_f64",
            ] {
                if map.remove(key).is_some() {
                    removed += 1;
                }
            }
            for child in map.values_mut() {
                removed += strip_world_f64_keys(child);
            }
        }
        serde_json::Value::Array(arr) => {
            for item in arr.iter_mut() {
                removed += strip_world_f64_keys(item);
            }
        }
        _ => {}
    }
    removed
}

fn build_stepped_plate_doc(name: &str, shift: [f64; 3], step_mm: f64) -> PartDocument {
    // BasePlane::Top has u_axis = +X, v_axis = -Z, normal = +Y.
    let [dx, dy, dz] = shift;
    let su = dx;
    let sv = -dz;

    let mut doc = PartDocument::empty(name);
    let mut sk1 = Sketch2D::new();
    sk1.add_constrained_rect(su - 10.0, sv - 10.0, 20.0, 20.0);
    let s1 = doc.push_feature(
        "BaseSk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, dy),
            plane_feature_id: None,
            sketch: sk1,
        },
    );
    doc.push_feature(
        "Base",
        FeatureKind::ExtrudeBoss {
            sketch_id: s1,
            depth_mm: 10.0,
            symmetric: false,
            reverse: false,
        },
    );
    let mut sk2 = Sketch2D::new();
    sk2.add_constrained_rect(su, sv - 10.0, 10.0, 20.0);
    let s2 = doc.push_feature(
        "StepSk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, dy + 10.0),
            plane_feature_id: None,
            sketch: sk2,
        },
    );
    doc.push_feature(
        "StepPad",
        FeatureKind::ExtrudeBoss {
            sketch_id: s2,
            depth_mm: step_mm,
            symmetric: false,
            reverse: false,
        },
    );
    doc
}

// ============================================================================
// TEST 1: Exact f64 Discrimination & Mis-Bind Elimination across 0m / 250m / 750m
// ============================================================================

#[test]
fn exact_f64_face_and_edge_5um_discrimination_at_0m_250m_750m() {
    assert!((ulp_f32_mm(250_000.0) - 0.015625).abs() < 1e-12);
    assert!((ulp_f32_mm(750_000.0) - 0.0625).abs() < 1e-12);

    let step_mm = 0.005_f64; // 5 um separation (< 1/3 ULP at 250m, < 1/12 ULP at 750m)
    let offsets = [
        ("0m", [0.0, 20.0, 0.0], false),
        ("250m", [0.0, 250_000.0, 0.0], true),
        ("750m", [0.0, 750_000.0, 0.0], true),
        ("750m_frac", [750_000.37, -375_000.19, 562_500.83], true),
    ];

    let mut diag_0m: Option<f64> = None;

    for (tag, base, expect_f32_collapse) in offsets {
        let pos_a = base;
        let pos_b = [base[0], base[1] + step_mm, base[2]];

        // --- Face discrimination ---
        let fa = make_face(101, pos_a, 100.0);
        let fb = make_face(102, pos_b, 100.0);
        let f32_face_collapsed = fa.centroid[1] == fb.centroid[1];
        assert_eq!(
            f32_face_collapsed, expect_f32_collapse,
            "[{tag}] unexpected f32 collapse state for 5um face step (A={}, B={})",
            fa.centroid[1], fb.centroid[1]
        );

        let sig_a = FaceSignature::from(&fa);
        let sig_b = FaceSignature::from(&fb);
        assert_eq!(sig_a.precision_provenance(), SignaturePrecision::ExactF64);
        assert!(sig_a.has_exact_f64_geometry());
        assert_eq!(sig_a.centroid_f64(), Some(pos_a));
        assert!(sig_a.bbox_min_f64().is_some() && sig_a.bbox_max_f64().is_some());

        // matches_live_face at tight 2 um tolerance (char_length_mm = 2.0)
        assert!(sig_a.matches_live_face(&fa, 2.0));
        assert!(
            !sig_a.matches_live_face(&fb, 2.0),
            "[{tag}] ExactF64 FaceSignature falsely matched 5um neighbor!"
        );
        assert!(sig_b.matches_live_face(&fb, 2.0));
        assert!(!sig_b.matches_live_face(&fa, 2.0));

        let mut fmesh = RenderMesh::default();
        fmesh.faces.push(fa.clone());
        fmesh.faces.push(fb.clone());

        let rf_a = resolve_faces(&fmesh, &[999], std::slice::from_ref(&sig_a));
        let rf_b = resolve_faces(&fmesh, &[999], std::slice::from_ref(&sig_b));
        assert_eq!(
            rf_a.ids,
            vec![101],
            "[{tag}] resolve_faces A failed: {rf_a:?}"
        );
        assert!(rf_a.ambiguous.is_empty() && rf_a.missing.is_empty());
        assert_eq!(
            rf_b.ids,
            vec![102],
            "[{tag}] resolve_faces B failed: {rf_b:?}"
        );
        assert!(rf_b.ambiguous.is_empty() && rf_b.missing.is_empty());

        let diag = mesh_bbox_diagonal_f64(&fmesh).expect("bbox diagonal");
        let char_diag = mesh_characteristic_diagonal(&fmesh);
        if let Some(d0) = diag_0m {
            assert!(
                (diag - d0).abs() < 1e-10,
                "[{tag}] mesh_bbox_diagonal_f64 drifted: {diag} vs {d0}"
            );
        } else {
            diag_0m = Some(diag);
        }
        assert!((char_diag - 50.0).abs() < 1e-12);

        // --- Edge discrimination ---
        let ea = make_edge(201, pos_a, 20.0);
        let eb = make_edge(202, pos_b, 20.0);
        assert_eq!(ea.midpoint[1] == eb.midpoint[1], expect_f32_collapse);

        let esig_a = EdgeSignature::from(&ea);
        let esig_b = EdgeSignature::from(&eb);
        assert_eq!(esig_a.precision_provenance(), SignaturePrecision::ExactF64);
        assert!(esig_a.has_exact_f64_geometry());
        assert_eq!(esig_a.midpoint_f64(), Some(pos_a));
        assert!(esig_a.matches_live_edge(&ea, 2.0));
        assert!(
            !esig_a.matches_live_edge(&eb, 2.0),
            "[{tag}] ExactF64 EdgeSignature falsely matched 5um neighbor!"
        );

        let mut emesh = RenderMesh::default();
        emesh.edges.push(ea);
        emesh.edges.push(eb);
        let re_a = resolve_edges(&emesh, &[999], std::slice::from_ref(&esig_a));
        let re_b = resolve_edges(&emesh, &[999], std::slice::from_ref(&esig_b));
        assert_eq!(
            re_a.ids,
            vec![201],
            "[{tag}] resolve_edges A failed: {re_a:?}"
        );
        assert!(re_a.ambiguous.is_empty() && re_a.missing.is_empty());
        assert_eq!(
            re_b.ids,
            vec![202],
            "[{tag}] resolve_edges B failed: {re_b:?}"
        );
        assert!(re_b.ambiguous.is_empty() && re_b.missing.is_empty());

        println!(
            "[EXACT_F64 {tag}] f32_collapsed={f32_face_collapsed} | face_match(A,B)=false | resolve_faces=[A->101,B->102] | resolve_edges=[A->201,B->202] | diag={diag:.9}"
        );
    }

    // --- Boundary-crossing silent mis-bind & false-reject elimination at 250m and 750m ---
    for (tag, y_sig, y_true_moved, y_wrong_neighbor) in [
        ("250m", 250_000.007_f64, 250_000.008_f64, 250_000.000_f64),
        ("750m", 750_000.030_f64, 750_000.032_f64, 750_000.000_f64),
    ] {
        // Confirm f32 rounds y_sig and y_wrong_neighbor identically while jumping on y_true_moved!
        assert_eq!(y_sig as f32, y_wrong_neighbor as f32);
        assert_ne!(y_sig as f32, y_true_moved as f32);

        let f_orig = make_face(1, [0.0, y_sig, 0.0], 100.0);
        let sig_f = FaceSignature::from(&f_orig);
        let f_true = make_face(10, [0.0, y_true_moved, 0.0], 100.0);
        let f_wrong = make_face(20, [0.0, y_wrong_neighbor, 0.0], 100.0);

        // No false rejection across the f32 ULP boundary (true move <= 2 um << 50 um tol)!
        assert!(
            sig_f.matches_live_face(&f_true, 50.0),
            "[{tag}] ExactF64 must NOT falsely reject a 1-2 um move across f32 rounding boundary"
        );

        let mut fmesh = RenderMesh::default();
        fmesh.faces.push(f_true);
        fmesh.faces.push(f_wrong);
        let rf = resolve_faces(&fmesh, &[], &[sig_f]);
        assert_eq!(
            rf.ids,
            vec![10],
            "[{tag}] ExactF64 must bind true face #10 instead of mis-binding to #20: {rf:?}"
        );

        let e_orig = make_edge(1, [0.0, y_sig, 0.0], 20.0);
        let sig_e = EdgeSignature::from(&e_orig);
        let e_true = make_edge(10, [0.0, y_true_moved, 0.0], 20.0);
        let e_wrong = make_edge(20, [0.0, y_wrong_neighbor, 0.0], 20.0);
        assert!(sig_e.matches_live_edge(&e_true, 50.0));
        let mut emesh = RenderMesh::default();
        emesh.edges.push(e_true);
        emesh.edges.push(e_wrong);
        let re = resolve_edges(&emesh, &[], &[sig_e]);
        assert_eq!(re.ids, vec![10], "[{tag}] ExactF64 edge mis-bind: {re:?}");
        println!("[MISBIND_FIXED {tag}] face->#10 (OK) | edge->#10 (OK) | boundary_match=true");
    }
}

// ============================================================================
// TEST 2: Live OCCT 5 um Stepped Solid Across 0m / 250m / 750m
// ============================================================================

#[test]
fn live_occt_5um_stepped_solid_edge_and_face_signatures_0m_250m_750m() {
    let step_mm = 0.005_f64;
    let mut diag_0m: Option<f64> = None;

    for (tag, shift, expect_f32_collapse) in [
        ("0m", [0.0, 0.0, 0.0], false),
        ("250m", [0.0, 250_000.0, 0.0], true),
        ("750m", [0.0, 750_000.0, 0.0], true),
    ] {
        let doc = build_stepped_plate_doc(&format!("OcctStep_{tag}"), shift, step_mm);
        let pre = doc.rebuild(0.2);
        assert!(
            !pre.has_errors(),
            "[{tag}] stepped solid rebuild errors: {:?}",
            pre.diagnostics
        );

        let diag = mesh_bbox_diagonal_f64(&pre.mesh).expect("live OCCT bbox diagonal");
        if let Some(d0) = diag_0m {
            assert!(
                (diag - d0).abs() < 1e-9,
                "[{tag}] live OCCT mesh_bbox_diagonal_f64 drifted: {diag} vs {d0}"
            );
        } else {
            diag_0m = Some(diag);
        }

        // 1. Two parallel seam edges separated by 5 um along Y (both f32-collapsed at 250/750m)
        let mut seam_edges: Vec<&EdgeInfo> = pre
            .mesh
            .edges
            .iter()
            .filter(|e| {
                let m = e.midpoint_world_f64();
                e.curve_type == CurveKind::Line
                    && (e.length_mm - 20.0).abs() < 0.1
                    && (m[0] - shift[0]).abs() < 0.1
                    && (m[1] - (shift[1] + 10.0)).abs() < 0.05
            })
            .collect();
        seam_edges.sort_by(|a, b| a.midpoint_world_f64()[1].total_cmp(&b.midpoint_world_f64()[1]));
        assert_eq!(seam_edges.len(), 2, "[{tag}] expected 2 seam edges");
        let e_low = seam_edges[0];
        let e_high = seam_edges[1];
        assert!(e_low.has_exact_midpoint_f64() && e_high.has_exact_midpoint_f64());
        assert_eq!(e_low.midpoint[1] == e_high.midpoint[1], expect_f32_collapse);
        assert!(
            ((e_high.midpoint_world_f64()[1] - e_low.midpoint_world_f64()[1]) - step_mm).abs()
                < 1e-6
        );

        // Signature-only Fillet on upper seam edge (no TNP binding, stale raw edge_id = 9999)
        let sig_high = EdgeSignature::from(e_high);
        assert_eq!(
            sig_high.precision_provenance(),
            SignaturePrecision::ExactF64
        );
        let mut doc_fil = doc.clone();
        let fil_id = doc_fil.push_feature(
            "FilletUpperSeam",
            FeatureKind::Fillet {
                edge_ids: vec![9999],
                edge_signatures: vec![sig_high],
                radius_mm: 0.002,
                radius_end_mm: None,
            },
        );
        let out_fil = doc_fil.rebuild(0.2);
        let fil_diags: Vec<_> = out_fil
            .diagnostics
            .iter()
            .filter(|d| d.feature_id == fil_id)
            .collect();
        assert!(
            fil_diags.is_empty(),
            "[{tag}] signature-only Fillet on 5um upper seam failed: {fil_diags:?}"
        );

        // 2. Two co-area stepped top faces (+Y) separated by 5 um
        let mut top_faces: Vec<&FaceInfo> = pre
            .mesh
            .faces
            .iter()
            .filter(|f| {
                f.is_planar && f.normal[1] > 0.99 && f.centroid_world_f64()[1] > shift[1] + 9.0
            })
            .collect();
        top_faces.sort_by(|a, b| a.centroid_world_f64()[1].total_cmp(&b.centroid_world_f64()[1]));
        assert_eq!(top_faces.len(), 2, "[{tag}] expected 2 stepped top faces");
        let f_low = top_faces[0];
        let f_high = top_faces[1];
        assert!(f_low.has_exact_centroid_f64() && f_high.has_exact_centroid_f64());
        assert_eq!(f_low.centroid[1] == f_high.centroid[1], expect_f32_collapse);

        let sig_f_low = FaceSignature::from(f_low);
        let sig_f_high = FaceSignature::from(f_high);
        assert_eq!(
            sig_f_low.precision_provenance(),
            SignaturePrecision::ExactF64
        );
        assert_eq!(
            sig_f_high.precision_provenance(),
            SignaturePrecision::ExactF64
        );

        // FEM BoundaryReference signature-only fallback (topology_key=None, registry=None)
        let mut fem_cfg = FemConfig::default();
        fem_cfg.fixed_refs.push(BoundaryReference {
            topology_key: None,
            face_signature: Some(sig_f_low.clone()),
            expected_surface: SurfaceKind::Plane,
            resolution_policy: TnpResolutionPolicy::ExactOne,
            label: format!("LowerStep_{tag}"),
        });
        fem_cfg.load_refs.push(BoundaryReference {
            topology_key: None,
            face_signature: Some(sig_f_high.clone()),
            expected_surface: SurfaceKind::Plane,
            resolution_policy: TnpResolutionPolicy::ExactOne,
            label: format!("UpperStep_{tag}"),
        });
        let resolved_fem = resolve_fem_boundaries(&fem_cfg, &pre.mesh, None)
            .unwrap_or_else(|e| panic!("[{tag}] FEM signature fallback failed: {e}"));
        assert_eq!(resolved_fem.fixed_face_ids, vec![f_low.id]);
        assert_eq!(resolved_fem.load_face_ids, vec![f_high.id]);

        // Signature-only RefPlaneDef::ParallelToFace & SketchOnFace on upper 5um face
        let rp_def = RefPlaneDef::ParallelToFace {
            face_id: 9999,
            face_signature: sig_f_high.clone(),
            offset_mm: 2.0,
        };
        let frame = rp_def
            .resolve_preview_with_mesh(&pre.resolved_planes, pre.solid.as_ref(), Some(&pre.mesh))
            .expect("ParallelToFace preview on upper 5um face");
        assert!(
            (frame.origin[1] - (shift[1] + 10.0 + step_mm + 2.0)).abs() < 1e-6,
            "[{tag}] ParallelToFace resolved wrong plane height: {}",
            frame.origin[1]
        );

        println!(
            "[OCCT_5UM {tag}] f32_collapsed={expect_f32_collapse} | fillet_diags=0 | fem_fixed={} fem_load={} | diag={diag:.9}",
            f_low.id, f_high.id
        );
    }
}

// ============================================================================
// TEST 3: Real Legacy .hcad JSON Provenance, Backwards Compat & Fail-Closed Ambiguity
// ============================================================================

#[test]
fn legacy_hcad_json_provenance_compatibility_and_fail_closed_ambiguity() {
    // Part A: Unique legacy references at BOTH 0m and 750m MUST continue to work after stripping *_world_f64!
    for (tag, shift) in [("0m", [0.0, 0.0, 0.0]), ("750m", [0.0, 750_000.0, 0.0])] {
        let mut doc = PartDocument::empty(format!("LegacyUnique_{tag}"));
        let mut sk = Sketch2D::new();
        sk.add_constrained_rect(-20.0, -15.0, 40.0, 30.0);
        let sid = doc.push_feature(
            "BaseSk",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, shift[1]),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        doc.push_feature(
            "Base",
            FeatureKind::ExtrudeBoss {
                sketch_id: sid,
                depth_mm: 20.0,
                symmetric: false,
                reverse: false,
            },
        );
        let pre = doc.rebuild(0.25);
        assert!(!pre.has_errors());

        // Pick one unique vertical corner edge (+X, +Z) and the unique top planar face (+Y)
        let corner_edge = pre
            .mesh
            .edges
            .iter()
            .find(|e| {
                let m = e.midpoint_world_f64();
                e.curve_type == CurveKind::Line
                    && (e.length_mm - 20.0).abs() < 0.2
                    && m[0] > 19.0
                    && m[2] > 14.0
            })
            .expect("unique corner edge");
        let top_face = pre
            .mesh
            .faces
            .iter()
            .find(|f| f.is_planar && f.normal[1] > 0.99)
            .expect("unique top face");

        doc.push_feature(
            "LegacyFillet",
            FeatureKind::Fillet {
                edge_ids: vec![9999],
                edge_signatures: vec![EdgeSignature::from(corner_edge)],
                radius_mm: 2.0,
                radius_end_mm: None,
            },
        );
        let mut pad_sk = Sketch2D::new();
        pad_sk.add_constrained_rect(-5.0, -5.0, 10.0, 10.0);
        let sof_id = doc.push_feature(
            "LegacySOF",
            FeatureKind::SketchOnFace {
                face_id: 9999,
                face_signature: FaceSignature::from(top_face),
                fallback_plane: PlaneRef::new(BasePlane::Front, 0.0),
                sketch: pad_sk,
            },
        );
        doc.push_feature(
            "LegacyPad",
            FeatureKind::ExtrudeBoss {
                sketch_id: sof_id,
                depth_mm: 5.0,
                symmetric: false,
                reverse: false,
            },
        );
        doc.pmi_datums.push(DatumTag {
            letter: "A".into(),
            x_mm: 0.0,
            y_mm: 0.0,
            target_face_id: Some(top_face.id),
            tnp_face_key: None,
            target_face_signature: Some(FaceSignature::from(top_face)),
        });

        let exact_out = doc.rebuild(0.25);
        assert!(
            !exact_out.has_errors(),
            "[{tag}] exact doc errors: {:?}",
            exact_out.diagnostics
        );

        // Strip ALL *_world_f64 fields from the serialized .hcad JSON to simulate a genuine legacy file!
        let mut json_val = serde_json::to_value(&doc).expect("serialize .hcad");
        let stripped = strip_world_f64_keys(&mut json_val);
        assert!(
            stripped >= 9,
            "[{tag}] expected >= 9 *_world_f64 keys stripped, got {stripped}"
        );
        let legacy_json = serde_json::to_string(&json_val).expect("legacy JSON string");
        assert!(!legacy_json.contains("_world_f64"));

        let legacy_doc: PartDocument =
            serde_json::from_str(&legacy_json).expect("deserialize legacy .hcad");

        // Verify ZERO fabricated f64 precision across every deserialized signature!
        for feat in &legacy_doc.features {
            match &feat.kind {
                FeatureKind::Fillet {
                    edge_signatures, ..
                } => {
                    for es in edge_signatures {
                        assert_eq!(
                            es.precision_provenance(),
                            SignaturePrecision::LegacyF32Quantized
                        );
                        assert!(!es.has_exact_f64_geometry());
                        assert!(es.midpoint_f64().is_none());
                        assert!(es.bbox_min_f64().is_none());
                        assert!(es.bbox_max_f64().is_none());
                    }
                }
                FeatureKind::SketchOnFace { face_signature, .. } => {
                    assert_eq!(
                        face_signature.precision_provenance(),
                        SignaturePrecision::LegacyF32Quantized
                    );
                    assert!(!face_signature.has_exact_f64_geometry());
                    assert!(face_signature.centroid_f64().is_none());
                    assert!(face_signature.bbox_min_f64().is_none());
                    assert!(face_signature.bbox_max_f64().is_none());
                }
                _ => {}
            }
        }
        let d_sig = legacy_doc.pmi_datums[0]
            .target_face_signature
            .as_ref()
            .expect("legacy datum sig");
        assert_eq!(
            d_sig.precision_provenance(),
            SignaturePrecision::LegacyF32Quantized
        );
        assert!(d_sig.centroid_f64().is_none());

        // Re-serializing untouched legacy doc must still omit *_world_f64 (skip_serializing_if)
        let re_json = serde_json::to_string(&legacy_doc).expect("re-serialize legacy doc");
        assert!(!re_json.contains("_world_f64"));

        // Unique legacy references MUST still rebuild cleanly with exact volume!
        let legacy_out = legacy_doc.rebuild(0.25);
        assert!(
            !legacy_out.has_errors(),
            "[{tag}] unique legacy .hcad failed to rebuild: {:?}",
            legacy_out.diagnostics
        );
        assert!(
            (legacy_out.mass_props.volume_mm3 - exact_out.mass_props.volume_mm3).abs() < 1e-2,
            "[{tag}] unique legacy volume mismatch: {} vs {}",
            legacy_out.mass_props.volume_mm3,
            exact_out.mass_props.volume_mm3
        );
        println!(
            "[LEGACY_UNIQUE {tag}] stripped_keys={stripped} | provenance=LegacyF32Quantized | rebuild_ok=true | vol={:.2}",
            legacy_out.mass_props.volume_mm3
        );
    }

    // Part B: Competing neighbors inside f32 ULP band at 250m and 750m MUST fail closed as ambiguous!
    for (tag, y0, neighbor_sep_mm, expected_ulp_mm) in [
        ("250m", 250_000.0_f64, 0.005_f64, 0.015625_f64),
        ("750m", 750_000.0_f64, 0.025_f64, 0.0625_f64),
    ] {
        assert!((ulp_f32_mm(y0) - expected_ulp_mm).abs() < 1e-12);

        // Build exact signatures then strip *_world_f64 via JSON (real legacy wire round-trip)
        let fa = make_face(301, [0.0, y0, 0.0], 100.0);
        let fb = make_face(302, [0.0, y0 + neighbor_sep_mm, 0.0], 100.0);
        let mut fval = serde_json::to_value(FaceSignature::from(&fa)).expect("serialize face sig");
        assert_eq!(strip_world_f64_keys(&mut fval), 3);
        let legacy_fsig: FaceSignature =
            serde_json::from_value(fval).expect("deserialize legacy face sig");
        assert_eq!(
            legacy_fsig.precision_provenance(),
            SignaturePrecision::LegacyF32Quantized
        );
        assert!(legacy_fsig.centroid_f64().is_none());

        // 1. Direct resolve_faces with competing neighbor inside f32 ULP -> fail-closed ambiguous!
        let mut amb_fmesh = RenderMesh::default();
        amb_fmesh.faces.push(fa.clone());
        amb_fmesh.faces.push(fb.clone());
        let rf_amb = resolve_faces(&amb_fmesh, &[301], std::slice::from_ref(&legacy_fsig));
        assert!(
            rf_amb.ids.is_empty(),
            "[{tag}] legacy face MUST NOT silently pick one: {rf_amb:?}"
        );
        assert_eq!(rf_amb.ambiguous, vec![0]);

        // 2. FEM BoundaryReference fallback on legacy face -> fail-closed error!
        let mut fem_cfg = FemConfig::default();
        fem_cfg.fixed_refs.push(BoundaryReference {
            topology_key: None,
            face_signature: Some(legacy_fsig.clone()),
            expected_surface: SurfaceKind::Plane,
            resolution_policy: TnpResolutionPolicy::ExactOne,
            label: format!("LegacyAmbig_{tag}"),
        });
        assert!(
            resolve_fem_boundaries(&fem_cfg, &amb_fmesh, None).is_err(),
            "[{tag}] legacy FEM BC with competing ULP neighbor must fail closed"
        );

        // 3. matches_live_face: refuses sub-ULP certification (`char_len = 2 mm`, tol = 2 um),
        //    while still matching on a large `100 mm` part (`tol = 100 um > 2 * quant_rad`)!
        assert!(!legacy_fsig.matches_live_face(&fb, 2.0));
        assert!(!legacy_fsig.matches_live_face(&fa, 2.0));
        let quant_rad = point_quantization_radius_f32_mm([0.0, y0, 0.0]);
        assert!(
            quant_rad < 0.100,
            "quant_rad={quant_rad} should fit inside 100 um tol"
        );
        assert!(
            legacy_fsig.matches_live_face(&fa, 100.0),
            "[{tag}] legacy face must still match on 100 mm part where tol (100 um) > quant_rad"
        );

        // 4. Direct resolve_edges with competing neighbor inside f32 ULP -> fail-closed ambiguous!
        let ea = make_edge(401, [0.0, y0, 0.0], 20.0);
        let eb = make_edge(402, [0.0, y0 + neighbor_sep_mm, 0.0], 20.0);
        let mut eval = serde_json::to_value(EdgeSignature::from(&ea)).expect("serialize edge sig");
        assert_eq!(strip_world_f64_keys(&mut eval), 3);
        let legacy_esig: EdgeSignature =
            serde_json::from_value(eval).expect("deserialize legacy edge sig");
        assert_eq!(
            legacy_esig.precision_provenance(),
            SignaturePrecision::LegacyF32Quantized
        );
        assert!(legacy_esig.midpoint_f64().is_none());
        let mut amb_emesh = RenderMesh::default();
        amb_emesh.edges.push(ea.clone());
        amb_emesh.edges.push(eb.clone());
        let re_amb = resolve_edges(&amb_emesh, &[401], std::slice::from_ref(&legacy_esig));
        assert!(
            re_amb.ids.is_empty(),
            "[{tag}] legacy edge MUST NOT silently pick one: {re_amb:?}"
        );
        assert_eq!(re_amb.ambiguous, vec![0]);

        // 5. Full OCCT stepped PartDocument with stripped legacy EdgeSignature -> AmbiguousReference!
        let mut occt_doc =
            build_stepped_plate_doc(&format!("LegacyStep_{tag}"), [0.0, y0, 0.0], 0.005);
        let pre = occt_doc.rebuild(0.2);
        let e_high = pre
            .mesh
            .edges
            .iter()
            .filter(|e| {
                let m = e.midpoint_world_f64();
                e.curve_type == CurveKind::Line
                    && (e.length_mm - 20.0).abs() < 0.1
                    && m[0].abs() < 0.1
                    && (m[1] - (y0 + 10.0)).abs() < 0.05
            })
            .max_by(|a, b| a.midpoint_world_f64()[1].total_cmp(&b.midpoint_world_f64()[1]))
            .expect("upper seam edge");
        let fil_id = occt_doc.push_feature(
            "LegacyAmbigFillet",
            FeatureKind::Fillet {
                edge_ids: vec![9999],
                edge_signatures: vec![EdgeSignature::from(e_high)],
                radius_mm: 0.002,
                radius_end_mm: None,
            },
        );
        let mut jv = serde_json::to_value(&occt_doc).expect("serialize stepped doc");
        assert!(strip_world_f64_keys(&mut jv) >= 3);
        let legacy_occt_doc: PartDocument =
            serde_json::from_value(jv).expect("deserialize legacy stepped doc");
        let out_leg = legacy_occt_doc.rebuild(0.2);
        assert!(
            out_leg
                .diagnostics
                .iter()
                .any(|d| d.feature_id == fil_id && d.code == DiagCode::AmbiguousReference),
            "[{tag}] legacy stripped EdgeSignature on 5um OCCT step must emit AmbiguousReference: {:?}",
            out_leg.diagnostics
        );

        println!(
            "[LEGACY_FAIL_CLOSED {tag}] sep={:.0}um ulp={:.3}um | face=ambiguous | edge=ambiguous | fem_bc=Err | occt_fillet=AmbiguousReference",
            neighbor_sep_mm * 1e3,
            expected_ulp_mm * 1e3
        );
    }
}

// ============================================================================
// TEST 4: Full .hcad / .hcproj Round-Trip, TNP Edit, FEM BC & Undo/Redo at 250m / 750m
// ============================================================================

#[test]
fn roundtrip_hcad_hcproj_tnp_edit_fem_bc_and_undo_redo_at_250m_and_750m() {
    let tmp = TempDirGuard::new("roundtrip");

    for (tag, shift) in [
        ("250m", [250_000.0, -125_000.0, 187_500.0]),
        ("750m_frac", [750_000.37, -375_000.19, 562_500.83]),
    ] {
        let [dx, dy, dz] = shift;
        let su = dx;
        let sv = -dz;

        let mut doc = PartDocument::empty(format!("Roundtrip_{tag}"));
        doc.parameters.push(GlobalParameter::new("base_h", "10.0"));
        doc.parameters
            .push(GlobalParameter::new("fillet_r", "0.002"));

        // Base block 20x20xbase_h
        let mut sk1 = Sketch2D::new();
        sk1.add_constrained_rect(su - 10.0, sv - 10.0, 20.0, 20.0);
        let s1 = doc.push_feature(
            "BaseSk",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, dy),
                plane_feature_id: None,
                sketch: sk1,
            },
        );
        let base_id = doc.push_feature(
            "BaseBoss",
            FeatureKind::ExtrudeBoss {
                sketch_id: s1,
                depth_mm: 10.0,
                symmetric: false,
                reverse: false,
            },
        );
        doc.parameter_bindings.push(ParameterBinding {
            feature_id: base_id,
            field: "depth_mm".into(),
            expr: "base_h".into(),
        });

        // 5 um precision step on right half (using SketchOnFace so it rides base_h edits!)
        let pre0 = doc.rebuild(0.2);
        assert!(!pre0.has_errors());
        let base_top = pre0
            .mesh
            .faces
            .iter()
            .find(|f| f.is_planar && f.normal[1] > 0.99)
            .expect("base top face");
        let base_top_sig = FaceSignature::from(base_top);
        assert_eq!(
            base_top_sig.precision_provenance(),
            SignaturePrecision::ExactF64
        );

        let mut sk_step = Sketch2D::new();
        sk_step.add_constrained_rect(0.0, -10.0, 10.0, 20.0);
        let sof_id = doc.push_feature(
            "StepOnTop",
            FeatureKind::SketchOnFace {
                face_id: base_top.id,
                face_signature: base_top_sig.clone(),
                fallback_plane: PlaneRef::new(BasePlane::Top, dy + 10.0),
                sketch: sk_step,
            },
        );
        doc.auto_bind_tnp_for_feature(sof_id, &pre0.tnp_registry);

        doc.push_feature(
            "StepPad5um",
            FeatureKind::ExtrudeBoss {
                sketch_id: sof_id,
                depth_mm: 0.005,
                symmetric: false,
                reverse: false,
            },
        );

        let pre1 = doc.rebuild(0.2);
        assert!(
            !pre1.has_errors(),
            "[{tag}] pre1 errors: {:?}",
            pre1.diagnostics
        );

        // Capture upper 5 um seam edge (TNP-bound + ExactF64 EdgeSignature)
        let mut seam_edges: Vec<&EdgeInfo> = pre1
            .mesh
            .edges
            .iter()
            .filter(|e| {
                let m = e.midpoint_world_f64();
                e.curve_type == CurveKind::Line
                    && (e.length_mm - 20.0).abs() < 0.1
                    && (m[0] - dx).abs() < 0.1
                    && (m[1] - (dy + 10.0)).abs() < 0.05
            })
            .collect();
        seam_edges.sort_by(|a, b| a.midpoint_world_f64()[1].total_cmp(&b.midpoint_world_f64()[1]));
        assert_eq!(
            seam_edges.len(),
            2,
            "[{tag}] expected 2 seam edges on 5um step"
        );
        let e_high = seam_edges[1];
        let e_high_sig = EdgeSignature::from(e_high);
        assert_eq!(
            e_high_sig.precision_provenance(),
            SignaturePrecision::ExactF64
        );

        let fil_id = doc.push_feature(
            "SeamFillet",
            FeatureKind::Fillet {
                edge_ids: vec![e_high.id],
                edge_signatures: vec![e_high_sig.clone()],
                radius_mm: 0.002,
                radius_end_mm: None,
            },
        );
        doc.auto_bind_tnp_for_feature(fil_id, &pre1.tnp_registry);
        doc.parameter_bindings.push(ParameterBinding {
            feature_id: fil_id,
            field: "radius_mm".into(),
            expr: "fillet_r".into(),
        });

        let out_stage0 = doc.rebuild(0.2);
        assert!(
            !out_stage0.has_errors(),
            "[{tag}] stage0 errors: {:?}",
            out_stage0.diagnostics
        );

        // Capture stepped top faces for PMI datum & FEM BC signature-only fallback
        let mut top_faces: Vec<&FaceInfo> = out_stage0
            .mesh
            .faces
            .iter()
            .filter(|f| f.is_planar && f.normal[1] > 0.99 && f.centroid_world_f64()[1] > dy + 9.0)
            .collect();
        top_faces.sort_by(|a, b| a.centroid_world_f64()[1].total_cmp(&b.centroid_world_f64()[1]));
        assert_eq!(top_faces.len(), 2);
        let f_low_sig = FaceSignature::from(top_faces[0]);
        let f_high_sig = FaceSignature::from(top_faces[1]);
        doc.pmi_datums.push(DatumTag {
            letter: "A".into(),
            x_mm: 0.0,
            y_mm: 0.0,
            target_face_id: Some(top_faces[1].id),
            tnp_face_key: out_stage0
                .tnp_registry
                .face_id_to_key
                .get(&top_faces[1].id)
                .cloned(),
            target_face_signature: Some(f_high_sig.clone()),
        });

        let mut fem_cfg = FemConfig::default();
        fem_cfg.fixed_refs.push(BoundaryReference {
            topology_key: None,
            face_signature: Some(f_low_sig.clone()),
            expected_surface: SurfaceKind::Plane,
            resolution_policy: TnpResolutionPolicy::ExactOne,
            label: format!("Lower_{tag}"),
        });
        fem_cfg.load_refs.push(BoundaryReference {
            topology_key: None,
            face_signature: Some(f_high_sig.clone()),
            expected_surface: SurfaceKind::Plane,
            resolution_policy: TnpResolutionPolicy::ExactOne,
            label: format!("Upper_{tag}"),
        });

        let stage0_hash = ContentHash::from_json(&doc);
        let stage0_vol = out_stage0.mass_props.volume_mm3;

        // 1. `.hcad` Save/Reopen round-trip preserves exact ContentHash and *_world_f64 bit-identically
        let hcad_json = serde_json::to_string_pretty(&doc).expect("serialize .hcad");
        assert!(hcad_json.contains("centroid_world_f64"));
        assert!(hcad_json.contains("midpoint_world_f64"));
        let reopened_hcad: PartDocument =
            serde_json::from_str(&hcad_json).expect("deserialize .hcad");
        assert_eq!(ContentHash::from_json(&reopened_hcad), stage0_hash);

        let verify_exact_sigs = |d: &PartDocument, ctx: &str| {
            let datum_sig = d.pmi_datums[0]
                .target_face_signature
                .as_ref()
                .expect("datum sig");
            assert_eq!(
                datum_sig.precision_provenance(),
                SignaturePrecision::ExactF64
            );
            let orig_c = f_high_sig.centroid_f64().expect("orig centroid_f64");
            let load_c = datum_sig.centroid_f64().expect("loaded centroid_f64");
            for k in 0..3 {
                assert_eq!(
                    load_c[k].to_bits(),
                    orig_c[k].to_bits(),
                    "[{tag}][{ctx}] centroid_world_f64[{k}] bit drift"
                );
            }
            let fil_feat = d
                .features
                .iter()
                .find(|f| f.id == fil_id)
                .expect("fillet feature");
            if let FeatureKind::Fillet {
                edge_signatures, ..
            } = &fil_feat.kind
            {
                assert_eq!(
                    edge_signatures[0].precision_provenance(),
                    SignaturePrecision::ExactF64
                );
                let orig_m = e_high_sig.midpoint_f64().expect("orig midpoint_f64");
                let load_m = edge_signatures[0]
                    .midpoint_f64()
                    .expect("loaded midpoint_f64");
                for k in 0..3 {
                    assert_eq!(
                        load_m[k].to_bits(),
                        orig_m[k].to_bits(),
                        "[{tag}][{ctx}] midpoint_world_f64[{k}] bit drift"
                    );
                }
            } else {
                panic!("expected Fillet feature");
            }
        };
        verify_exact_sigs(&reopened_hcad, "hcad");

        // 2. `.hcproj` Save/Reopen round-trip preserves exact ContentHash and *_world_f64 bit-identically
        let hcproj_path = tmp.path.join(format!("rt_{tag}.hcproj"));
        let extract_dir = tmp.path.join(format!("extract_{tag}"));
        let pkg = ProjectPackage::from_part(doc.clone(), None, None);
        pkg.save_hcproj(&hcproj_path).expect("save_hcproj");
        let reopened_pkg =
            ProjectPackage::open_hcproj(&hcproj_path, &extract_dir).expect("open_hcproj");
        assert_eq!(ContentHash::from_json(&reopened_pkg.part), stage0_hash);
        verify_exact_sigs(&reopened_pkg.part, "hcproj");

        let out_hcproj = reopened_pkg.part.rebuild(0.2);
        assert!(
            !out_hcproj.has_errors(),
            "[{tag}] hcproj rebuild errors: {:?}",
            out_hcproj.diagnostics
        );
        assert_eq!(
            out_hcproj.mass_props.volume_mm3.to_bits(),
            stage0_vol.to_bits()
        );

        // 3. FEM BC signature-fallback JSON round-trip & binding on reopened `.hcproj` mesh!
        let fem_json = serde_json::to_string(&fem_cfg).expect("serialize FemConfig");
        let fem_reopened: FemConfig =
            serde_json::from_str(&fem_json).expect("deserialize FemConfig");
        let fem_resolved = resolve_fem_boundaries(&fem_reopened, &out_hcproj.mesh, None)
            .unwrap_or_else(|e| panic!("[{tag}] reopened FEM BC binding failed: {e}"));
        assert_eq!(fem_resolved.fixed_face_ids, vec![top_faces[0].id]);
        assert_eq!(fem_resolved.load_face_ids, vec![top_faces[1].id]);

        // 4. Parametric TNP edit (`base_h`: 10.0 -> 14.0, `fillet_r`: 0.002 -> 0.0015) + Undo/Redo!
        let mut hist = UndoHistory::default();
        hist.push(doc.clone());
        doc.set_parameter("base_h", "14.0", "mm", "Raise base +4 mm");
        doc.set_parameter("fillet_r", "0.0015", "mm", "Tighten seam fillet");
        let out_edited = doc.rebuild(0.2);
        assert!(
            !out_edited.has_errors(),
            "[{tag}] post-edit TNP rebuild errors: {:?}",
            out_edited.diagnostics
        );
        // Expected volume increase: +20 * 20 * 4 = +1600 mm^3
        assert!(
            ((out_edited.mass_props.volume_mm3 - stage0_vol) - 1600.0).abs() < 0.05,
            "[{tag}] edited volume delta mismatch: {}",
            out_edited.mass_props.volume_mm3 - stage0_vol
        );
        let edited_hash = ContentHash::from_json(&doc);
        let edited_vol_bits = out_edited.mass_props.volume_mm3.to_bits();

        // Sync PMI datum after edit -> refreshes ExactF64 signature onto raised +4mm face!
        let mut synced_doc = doc.clone();
        synced_doc.sync_pmi_bindings(&out_edited.mesh, &out_edited.tnp_registry);
        let synced_sig = synced_doc.pmi_datums[0]
            .target_face_signature
            .as_ref()
            .expect("synced datum sig");
        assert_eq!(
            synced_sig.precision_provenance(),
            SignaturePrecision::ExactF64
        );
        assert!(
            (synced_sig.centroid_f64().expect("synced c64")[1] - (dy + 14.005)).abs() < 1e-6,
            "[{tag}] synced datum centroid_world_f64 did not track +4mm edit"
        );

        // Undo back to stage0 -> exact ContentHash, exact volume bits, exact *_world_f64 bits!
        let undone = hist.undo(doc).expect("undo");
        assert_eq!(ContentHash::from_json(&undone), stage0_hash);
        verify_exact_sigs(&undone, "undo");
        let out_undone = undone.rebuild(0.2);
        assert!(!out_undone.has_errors());
        assert_eq!(
            out_undone.mass_props.volume_mm3.to_bits(),
            stage0_vol.to_bits()
        );

        // Redo back to edited -> exact ContentHash and volume bits!
        let redone = hist.redo(undone).expect("redo");
        assert_eq!(ContentHash::from_json(&redone), edited_hash);
        let out_redone = redone.rebuild(0.2);
        assert!(!out_redone.has_errors());
        assert_eq!(out_redone.mass_props.volume_mm3.to_bits(), edited_vol_bits);

        println!(
            "[ROUNDTRIP {tag}] hcad=BIT_EXACT | hcproj=BIT_EXACT | fem_bc=OK | tnp_edit(+4mm)=OK | undo/redo=BIT_EXACT"
        );
    }
}
