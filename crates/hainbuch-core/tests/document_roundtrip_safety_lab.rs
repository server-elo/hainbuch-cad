//! Cycle 13 (`v19.19`) Priority 1 — Document Round-Trip Precision & Strict RFC 8259 JSON Safety Lab.
//!
//! Verifies:
//! 1. **0-ULP Exact `f64` & `f32` Round-Trip (`serde_json/float_roundtrip` + `raw_value`):**
//!    - Concrete 16–17 digit `f64` witnesses that previously drifted by ±1 ULP on default `serde_json`
//!      (`15.500000000000005`, `950000.3700000001`, `1.7500000000000007`) plus 2010+ multi-scale
//!      probes and large-coordinate `5 µm` cases round-trip with 0-ULP bit identity and ZERO
//!      artificial geometry rounding.
//!    - Tricky `f32` double-rounding witness `7.038531e-26` (`0x15ae43fd` direct vs `0x15ae43fe`
//!      via `serde_json::Value` / `f64 as f32`): direct typed deserialization & sealed
//!      `PersistedEvidenceEnvelope` extraction preserve `0x15ae43fd` bit-identically, while
//!      routing the same envelope through `serde_json::Value` visibly breaks it (`0x15ae43fe`).
//!    - Subnormals (`5e-324` `f64`, `1.4012985e-45` `f32`) and `-0.0` semantics (explicitly
//!      separating canonical semantic payload seal normalization `-0.0 -> +0.0` vs `.hcproj`
//!      raw-byte `sha256_inventory`).
//! 2. **Repeated Cold Save/Load Round-Trips (`.hcad`, `.hcproj`, `.hcasm`):**
//!    - 3 consecutive save -> cold load -> OCCT B-Rep rebuild -> FEM Evidence sync cycles keep
//!      bit-identical float fields, identical `ContentHash`, identical OCCT volume/model hash,
//!      intact HMAC signature, and `FemSyncStatus::CurrentVerified` (ZERO spurious `ModelGeometryChanged`).
//! 3. **Comprehensive RFC 8259 Adversarial Suite & Collection/Size Caps:**
//!    - Rejects `\u+041`, `hainbuch_evidence_\u+065nvelope`, malformed hex escapes, unpaired
//!      surrogates, raw control chars `0x00..=0x1F`, malformed numbers, huge integers
//!      `"9".repeat(310)`, huge exponents `1e309`, `f32` overflow `3.5e38`, `NaN`/`Infinity`,
//!      `null`/non-object envelope, BOM, non-RFC whitespace, trailing bytes (`"{} junk"`),
//!      exact depth boundary (`128` ok, `129` fail across both validator & extractor), and
//!      object-member / array-element / total-value / byte-size caps.
//! 4. **Recursive Duplicate-Key Rejection & Zero Unknown-Field Smuggling:**
//!    - Rejects duplicate keys at EVERY nesting level (`key_metrics`, `nodes`, `artifact_manifest`,
//!      `schema_version`, parameter keys, `RawValue` payloads, nested sub-objects) including
//!      escaped-equivalent keys (`"a"` vs `"\u0061"`, `"schema_\u0076ersion"`,
//!      `"hainbuch_evidence_\u0065nvelope"`).
//!    - Rejects unknown-field smuggling on sealed envelope structs (`#[serde(deny_unknown_fields)]`)
//!      and oversized `fem_ledger_entries` (> `STRUCTURAL_FEM_LEDGER_CAPACITY` = 16) fail-closed.
//! 5. **Read-Only Backwards Compatibility:**
//!    - Verifies ALL 17 `examples/*.hcad` + `examples/*.hcasm` + genuine legacy v1 `.hcad` without
//!      writing a single byte to `examples/`.

use hainbuch_core::assembly::AssemblyDocument;
use hainbuch_core::document::{FeatureKind, PartDocument};
use hainbuch_core::engineering::EngineeringScenario;
use hainbuch_core::evidence::{
    compute_document_model_hash, extract_hcad_evidence_envelope_json, validate_all_floats_finite,
    validate_strict_json_str, validate_strict_json_str_with_limits, ContentHash,
    EngineeringEvidenceGraph, FemSyncStatus, PersistedEvidenceEnvelope, ValidationPolicy,
    HCAD_EVIDENCE_ENVELOPE_KEY, MAX_ENVELOPE_JSON_BYTES, MAX_HCAD_JSON_BYTES,
    MAX_STRICT_JSON_DEPTH, STRUCTURAL_FEM_LEDGER_CAPACITY,
};
use hainbuch_core::fem::{
    run_fem_analysis_for_document, BoundaryReference, BoundarySide, FemConfig, FemMesherKind,
    FemStatus,
};
use hainbuch_core::naming::{EdgeSignature, FaceSignature, SignaturePrecision};
use hainbuch_core::project::ProjectPackage;
use hainbuch_core::tnp::TnpResolutionPolicy;
use hainbuch_core::{BasePlane, JobContext, PlaneRef};
use hainbuch_kernel::{CurveKind, EdgeInfo, FaceInfo, SurfaceKind};
use hainbuch_sketch::Sketch2D;
use serde::Deserialize;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};

struct TempDirGuard {
    path: PathBuf,
}

impl TempDirGuard {
    fn new(tag: &str) -> Self {
        static SEQ: AtomicU64 = AtomicU64::new(1);
        let id = SEQ.fetch_add(1, Ordering::Relaxed);
        let path = std::env::temp_dir().join(format!(
            "hainbuch_doc_rt_safety_{tag}_{}_{id}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&path);
        std::fs::create_dir_all(&path).expect("create temp dir");
        Self { path }
    }
}

impl Drop for TempDirGuard {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.path);
    }
}

fn build_precision_part_and_signed_evidence(
    name: &str,
    depth_mm: f64,
    hmac_key: &[u8],
) -> (
    PartDocument,
    EngineeringEvidenceGraph,
    PersistedEvidenceEnvelope,
    FemConfig,
    EngineeringScenario,
    ValidationPolicy,
) {
    let mut doc = PartDocument::empty(name);
    let mut sk = Sketch2D::new();
    sk.add_constrained_rect(-15.0, -15.0, 30.0, 30.0);
    let sid = doc.push_feature(
        "BaseSk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    doc.push_feature(
        "BaseBoss",
        FeatureKind::ExtrudeBoss {
            sketch_id: sid,
            depth_mm,
            symmetric: false,
            reverse: false,
        },
    );

    let build = doc.rebuild(0.5);
    assert!(!build.has_errors(), "build errs: {:?}", build.diagnostics);

    let sc = EngineeringScenario::default();
    let mut pol = ValidationPolicy::concept_design();
    pol.require_verified_fem = true;
    pol.forbid_voxel_fem_fallback = false;
    let ctx = JobContext::new();
    let cfg = FemConfig {
        grid_resolution: 5,
        fixed_side: BoundarySide::BottomY,
        load_side: BoundarySide::TopY,
        force_n: [1000.0, -2000.0, 0.0],
        material: doc.material,
        mesher: FemMesherKind::VoxelHex8,
        ..Default::default()
    };
    let fem = run_fem_analysis_for_document(&doc, &build, &cfg, &ctx).expect("voxel fem solve");
    assert_eq!(fem.status, FemStatus::Valid);

    let mut graph = EngineeringEvidenceGraph::build(&doc, &build, &sc);
    graph
        .attach_fem_evidence_to_ledger(&doc, &build, &fem, &cfg, 1.5)
        .expect("attach fem evidence");
    graph
        .sign_certificate_hmac("QA-SIGNING-2026", hmac_key)
        .expect("sign hmac");
    let env = graph.to_persisted_envelope();
    env.verify_integrity().expect("fresh envelope must verify");

    (doc, graph, env, cfg, sc, pol)
}

// ============================================================================
// TEST 1: 0-ULP Exact f64, Tricky f32 Double-Rounding Witness, Subnormals, -0.0
// ============================================================================

#[test]
fn zero_ulp_f64_tricky_f32_subnormals_and_signed_zero_semantics() {
    // 1. Concrete 16-17 digit f64 witnesses that drifted by ±1 ULP on baseline 81909fd
    let baseline_drift_witnesses: [(f64, u64); 6] = [
        (15.500_000_000_000_005_f64, 0x402f_0000_0000_0003),
        (950_000.370_000_000_1_f64, 0x412c_fde0_bd70_a3d8),
        (1.750_000_000_000_000_7_f64, 0x3ffc_0000_0000_0003),
        (
            199.960_000_000_428_38_f64,
            199.960_000_000_428_38_f64.to_bits(),
        ),
        (
            250_000.000_000_000_15_f64,
            250_000.000_000_000_15_f64.to_bits(),
        ),
        (
            750_000.370_000_000_1_f64,
            750_000.370_000_000_1_f64.to_bits(),
        ),
    ];
    for (v, expected_bits) in baseline_drift_witnesses {
        assert_eq!(v.to_bits(), expected_bits);
        let json = serde_json::to_string(&v).expect("ser f64");
        let direct: f64 = serde_json::from_str(&json).expect("de direct f64");
        let via_val: f64 = serde_json::from_str::<serde_json::Value>(&json)
            .expect("de Value")
            .as_f64()
            .expect("as_f64");
        assert_eq!(
            direct.to_bits(),
            expected_bits,
            "direct f64 drifted for {json}"
        );
        assert_eq!(
            via_val.to_bits(),
            expected_bits,
            "Value f64 drifted for {json}"
        );
    }

    // Also sweep 2010+ multi-scale f64 probes & binade boundary witnesses across [1..2), [10..16), [100..128), [900k..1M)
    let mut probes: Vec<f64> = vec![
        f64::MIN_POSITIVE,
        f64::from_bits(1), // 5e-324 smallest positive subnormal f64
        -f64::from_bits(1),
        f64::MAX,
        -f64::MAX,
        15.500_000_000_000_005_f64,
        950_000.370_000_000_1_f64,
        1.750_000_000_000_000_7_f64,
        250_000.005_f64,
        750_000.005_f64,
    ];
    for i in 0..2000u64 {
        let t = i as f64;
        let v = match i % 4 {
            0 => 750_000.0 + t * 0.000_137_913_579_246_8,
            1 => -250_000.0 + t * 0.000_271_828_182_845_9,
            2 => (t + 1.0) * 1.111_111_111_111_111_1e-16,
            _ => f64::from_bits(15.5_f64.to_bits() + i),
        };
        probes.push(v);
    }
    assert_eq!(probes.len(), 2010);
    for v in probes {
        let json = serde_json::to_string(&v).expect("ser probe");
        let direct: f64 = serde_json::from_str(&json).expect("de probe");
        let via_val: f64 = serde_json::from_str::<serde_json::Value>(&json)
            .expect("de Value probe")
            .as_f64()
            .expect("as_f64");
        assert_eq!(direct.to_bits(), v.to_bits(), "0-ULP direct probe {json}");
        assert_eq!(via_val.to_bits(), v.to_bits(), "0-ULP Value probe {json}");
    }

    // 2. Tricky f32 double-rounding witness: 7.038531e-26
    //    Exact f32 = 0x15ae43fd; exact f64 -> f32 (via serde_json::Value) = 0x15ae43fe (+1 ULP!)
    let f32_exact: f32 = "7.038531e-26".parse().expect("std parse f32");
    assert_eq!(f32_exact.to_bits(), 0x15ae_43fd);
    let f32_direct_sj: f32 = serde_json::from_str("7.038531e-26").expect("direct serde_json f32");
    assert_eq!(
        f32_direct_sj.to_bits(),
        0x15ae_43fd,
        "serde_json/float_roundtrip MUST parse tricky f32 directly with 0-ULP exactness"
    );
    let f32_via_value: f32 = serde_json::from_str::<serde_json::Value>("7.038531e-26")
        .expect("Value parse")
        .as_f64()
        .expect("as_f64") as f32;
    assert_eq!(
        f32_via_value.to_bits(),
        0x15ae_43fe,
        "serde_json::Value stores f64 and MUST exhibit +1 ULP double-rounding on 7.038531e-26 (proving why envelopes bypass Value)"
    );
    assert_ne!(f32_direct_sj.to_bits(), f32_via_value.to_bits());

    // 3. End-to-end proof inside a real sealed PersistedEvidenceEnvelope & .hcad extraction:
    //    Embed 7.038531e-26_f32 (0x15ae43fd) + f32 subnormal 1.4012985e-45 (0x00000001) + f64 subnormal 5e-324!
    let hmac_key = b"roundtrip-f32-witness-key-2026!!";
    let (doc, mut graph, _, mut cfg, _, _) = build_precision_part_and_signed_evidence(
        "F32WitnessPart",
        15.500_000_000_000_005,
        hmac_key,
    );
    let tricky_sig = FaceSignature {
        centroid: [f32_exact, f32::from_bits(1), -0.0_f32],
        normal: [0.0, 1.0, 0.0],
        is_planar: true,
        is_cylindrical: false,
        radius_mm: f64::from_bits(1), // 5e-324 subnormal f64
        surface_type: Some(SurfaceKind::Plane),
        bbox_min: None,
        bbox_max: None,
        area_mm2: Some(15.500_000_000_000_005_f64),
        is_internal: Some(false),
        adjacency_hash: 0,
        centroid_world_f64: None,
        bbox_min_world_f64: None,
        bbox_max_world_f64: None,
    };
    cfg.fixed_refs.push(BoundaryReference {
        topology_key: None,
        face_signature: Some(tricky_sig),
        expected_surface: SurfaceKind::Plane,
        resolution_policy: TnpResolutionPolicy::ExactOne,
        label: "TrickyF32Witness".into(),
    });
    graph.expected_fem_config = Some(cfg);
    graph
        .sign_certificate_hmac("QA-SIGNING-2026", hmac_key)
        .expect("re-sign graph");
    let env = graph.to_persisted_envelope();
    env.verify_integrity().expect("sealed witness env");

    let hcad_json = doc
        .to_json_string_with_evidence(Some(&env))
        .expect("serialize hcad with tricky f32 envelope");
    assert!(
        hcad_json.contains("7.038531e-26"),
        "expected shortest f32 decimal 7.038531e-26 in envelope JSON"
    );
    let (_, raw_env_opt) =
        extract_hcad_evidence_envelope_json(&hcad_json).expect("strict raw extraction");
    let raw_env = raw_env_opt.expect("extracted raw envelope");

    // Direct 0-ULP parse succeeds and preserves EVERY bit pattern!
    let env_direct =
        PersistedEvidenceEnvelope::from_json_str(&raw_env).expect("0-ULP direct envelope parse");
    assert!(env_direct
        .active_graph
        .verify_certificate_signature(hmac_key));
    let reloaded_sig = env_direct
        .active_graph
        .expected_fem_config
        .as_ref()
        .expect("expected_fem_config")
        .fixed_refs[0]
        .face_signature
        .as_ref()
        .expect("face_signature");
    assert_eq!(reloaded_sig.centroid[0].to_bits(), 0x15ae_43fd);
    assert_eq!(reloaded_sig.centroid[1].to_bits(), 0x0000_0001);
    assert_eq!(reloaded_sig.centroid[2].to_bits(), 0x8000_0000);
    assert_eq!(reloaded_sig.radius_mm.to_bits(), 0x0000_0000_0000_0001);
    assert_eq!(
        reloaded_sig.area_mm2.expect("area").to_bits(),
        0x402f_0000_0000_0003
    );

    // Contrast: routing the SAME valid raw envelope JSON through serde_json::Value double-rounds
    // 7.038531e-26 -> 0x15ae43fe and BREAKS PersistedEvidenceEnvelope::verify_integrity()!
    let val_dom: serde_json::Value = serde_json::from_str(&raw_env).expect("parse as Value");
    let env_via_val: PersistedEvidenceEnvelope =
        serde_json::from_value(val_dom).expect("from_value");
    let val_sig = env_via_val
        .active_graph
        .expected_fem_config
        .as_ref()
        .expect("cfg")
        .fixed_refs[0]
        .face_signature
        .as_ref()
        .expect("sig");
    assert_eq!(
        val_sig.centroid[0].to_bits(),
        0x15ae_43fe,
        "Value intermediary MUST double-round 7.038531e-26 to 0x15ae43fe"
    );
    assert!(
        env_via_val.verify_integrity().is_err(),
        "Value-induced 1-ULP f32 double-rounding MUST fail cryptographic seal verification"
    );

    // 4. Subnormals & -0.0 semantics (explicitly documented canonical vs raw-byte distinction)
    let sub64: f64 = serde_json::from_str("5e-324").expect("subnormal f64");
    assert_eq!(sub64.to_bits(), 0x0000_0000_0000_0001);
    let sub32: f32 = serde_json::from_str("1.4012985e-45").expect("subnormal f32");
    assert_eq!(sub32.to_bits(), 0x0000_0001);
    let neg0_64: f64 = serde_json::from_str("-0.0").expect("-0.0 f64");
    assert_eq!(neg0_64.to_bits(), 0x8000_0000_0000_0000);
    let neg0_32: f32 = serde_json::from_str("-0.0").expect("-0.0 f32");
    assert_eq!(neg0_32.to_bits(), 0x8000_0000);
    // Canonical ContentHash normalizes -0.0 -> +0.0 (cache.rs:584,591)
    assert_eq!(
        ContentHash::from_json(&(-0.0_f64)),
        ContentHash::from_json(&0.0_f64)
    );
    assert_eq!(
        ContentHash::from_json(&(-0.0_f32)),
        ContentHash::from_json(&0.0_f32)
    );
    // Flipping -0.0 -> 0.0 inside standalone envelope JSON keeps canonical semantic seal valid
    let flipped_neg0 = raw_env.replacen("-0.0", "0.0", 1);
    assert_ne!(flipped_neg0, raw_env);
    let env_flipped = PersistedEvidenceEnvelope::from_json_str(&flipped_neg0)
        .expect("canonical semantic seal normalizes -0.0 -> +0.0");
    assert!(env_flipped
        .active_graph
        .verify_certificate_signature(hmac_key));

    // Verify naming.rs performs ZERO artificial geometry rounding on non-zero coordinates (5um at 250m/750m + non-fixed-point f64)
    let exact_coord = [
        15.500_000_000_000_005_f64,
        750_000.370_000_000_1_f64,
        950_000.370_000_000_1_f64,
    ];
    let face_info = FaceInfo {
        id: 7,
        area_mm2: 199.960_000_000_428_38_f64,
        centroid: [
            exact_coord[0] as f32,
            exact_coord[1] as f32,
            exact_coord[2] as f32,
        ],
        centroid_f64: Some(exact_coord),
        normal: [0.0, 1.0, 0.0],
        is_planar: true,
        is_cylindrical: false,
        is_internal: false,
        radius_mm: -0.0,
        surface_type: SurfaceKind::Plane,
        bbox_min: [0.0; 3],
        bbox_max: [0.0; 3],
        bbox_min_f64: Some([-0.0, exact_coord[1], exact_coord[2]]),
        bbox_max_f64: Some(exact_coord),
        ..Default::default()
    };
    let fsig = FaceSignature::from(&face_info);
    assert_eq!(fsig.precision_provenance(), SignaturePrecision::ExactF64);
    assert_eq!(
        fsig.centroid_f64()
            .expect("exact centroid")
            .map(f64::to_bits),
        exact_coord.map(f64::to_bits),
        "FaceSignature::from MUST NOT round non-zero f64 coordinates"
    );
    assert_eq!(
        fsig.area_mm2.expect("area").to_bits(),
        199.960_000_000_428_38_f64.to_bits()
    );
    assert_eq!(fsig.radius_mm.to_bits(), 0.0_f64.to_bits());
    assert_eq!(
        fsig.bbox_min_world_f64.expect("bmin")[0].to_bits(),
        0.0_f64.to_bits()
    );

    let edge_info = EdgeInfo {
        id: 8,
        length_mm: 1.750_000_000_000_000_7_f64,
        midpoint: [
            exact_coord[0] as f32,
            exact_coord[1] as f32,
            exact_coord[2] as f32,
        ],
        midpoint_f64: Some(exact_coord),
        is_circular: false,
        radius_mm: -0.0,
        curve_type: CurveKind::Line,
        tangent: [1.0, 0.0, 0.0],
        bbox_min: [0.0; 3],
        bbox_max: [0.0; 3],
        bbox_min_f64: Some(exact_coord),
        bbox_max_f64: Some(exact_coord),
        ..Default::default()
    };
    let esig = EdgeSignature::from(&edge_info);
    assert_eq!(
        esig.midpoint_f64()
            .expect("exact midpoint")
            .map(f64::to_bits),
        exact_coord.map(f64::to_bits),
        "EdgeSignature::from MUST NOT round non-zero f64 coordinates"
    );
    assert_eq!(
        esig.length_mm.to_bits(),
        1.750_000_000_000_000_7_f64.to_bits()
    );
}

// ============================================================================
// TEST 2: Repeated Cold Save/Load Round-Trips for .hcad, .hcproj, and .hcasm
// ============================================================================

#[test]
fn repeated_save_load_roundtrips_hcad_hcproj_hcasm_preserve_exact_bits_and_fem_freshness() {
    let tmp = TempDirGuard::new("repeated_rt");
    let hmac_key = b"cycle13-repeated-roundtrip-key!!";
    let w_depth = 15.500_000_000_000_005_f64; // 0x402f000000000003 (drifted -1 ULP on baseline!)
    let w_asm = 1.750_000_000_000_000_7_f64; // 0x3ffc000000000003 (drifted +1 ULP on baseline!)

    let (doc0, _graph0, env0, cfg, sc, pol) =
        build_precision_part_and_signed_evidence("AlphaPrecisionPart", w_depth, hmac_key);
    let build0 = doc0.rebuild(0.5);
    assert!(!build0.has_errors());
    let doc_hash0 = ContentHash::from_json(&doc0);
    let model_hash0 = compute_document_model_hash(&doc0, &build0);
    let vol0_bits = build0.mass_props.volume_mm3.to_bits();

    // --- 2a. 3 consecutive cold .hcad save/load cycles ---
    let mut cur_doc = doc0.clone();
    let mut cur_env = env0.clone();
    for cycle in 1..=3 {
        let p = tmp.path.join(format!("cycle_{cycle}.hcad"));
        cur_doc
            .save_to_file_with_evidence(&p, Some(&cur_env))
            .expect("save .hcad");
        let (loaded_doc, loaded_env_opt) =
            PartDocument::load_from_file_with_evidence(&p).expect("load .hcad");
        let loaded_depth = match &loaded_doc.features[1].kind {
            FeatureKind::ExtrudeBoss { depth_mm, .. } => *depth_mm,
            other => panic!("expected ExtrudeBoss, got {other:?}"),
        };
        assert_eq!(
            loaded_depth.to_bits(),
            w_depth.to_bits(),
            "cycle {cycle}: .hcad ExtrudeBoss.depth_mm drifted!"
        );
        assert_eq!(
            ContentHash::from_json(&loaded_doc),
            doc_hash0,
            "cycle {cycle}: .hcad ContentHash drifted!"
        );
        let cold_build = loaded_doc.rebuild(0.5);
        assert!(!cold_build.has_errors());
        assert_eq!(cold_build.mass_props.volume_mm3.to_bits(), vol0_bits);
        assert_eq!(
            compute_document_model_hash(&loaded_doc, &cold_build),
            model_hash0,
            "cycle {cycle}: .hcad model_hash drifted!"
        );
        let mut g = loaded_env_opt
            .expect("envelope present")
            .into_verified_graph()
            .expect("envelope verifies");
        assert!(g.verify_certificate_signature(hmac_key));
        let sync =
            g.sync_fem_evidence_for_live_model(&loaded_doc, &cold_build, Some(&cfg), &sc, &pol);
        assert_eq!(
            sync.status,
            FemSyncStatus::CurrentVerified,
            "cycle {cycle}: spurious stale after .hcad cold reopen: {:?}",
            sync.stale_reasons
        );
        assert!(sync.stale_reasons.is_empty());
        assert!(sync.release_decision.release_allowed);

        cur_doc = loaded_doc;
        cur_env = g.to_persisted_envelope();
    }

    // --- 2b. 3 consecutive cold .hcproj save/load cycles ---
    let mut cur_proj_doc = doc0.clone();
    let mut cur_proj_env = env0.clone();
    for cycle in 1..=3 {
        let p = tmp.path.join(format!("cycle_{cycle}.hcproj"));
        let ext = tmp.path.join(format!("extract_{cycle}"));
        let pkg = ProjectPackage::from_part_with_evidence(
            cur_proj_doc.clone(),
            None,
            None,
            Some(cur_proj_env.clone()),
        );
        pkg.save_hcproj(&p).expect("save .hcproj");
        let reopened = ProjectPackage::open_hcproj(&p, &ext).expect("open .hcproj");
        let loaded_depth = match &reopened.part.features[1].kind {
            FeatureKind::ExtrudeBoss { depth_mm, .. } => *depth_mm,
            other => panic!("expected ExtrudeBoss, got {other:?}"),
        };
        assert_eq!(loaded_depth.to_bits(), w_depth.to_bits());
        assert_eq!(ContentHash::from_json(&reopened.part), doc_hash0);
        let cold_build = reopened.part.rebuild(0.5);
        assert!(!cold_build.has_errors());
        assert_eq!(cold_build.mass_props.volume_mm3.to_bits(), vol0_bits);
        assert_eq!(
            compute_document_model_hash(&reopened.part, &cold_build),
            model_hash0
        );
        let mut g = reopened
            .evidence_envelope
            .expect("hcproj envelope")
            .into_verified_graph()
            .expect("hcproj envelope verifies");
        assert!(g.verify_certificate_signature(hmac_key));
        let sync =
            g.sync_fem_evidence_for_live_model(&reopened.part, &cold_build, Some(&cfg), &sc, &pol);
        assert_eq!(
            sync.status,
            FemSyncStatus::CurrentVerified,
            "cycle {cycle}: spurious stale after .hcproj cold reopen: {:?}",
            sync.stale_reasons
        );
        assert!(sync.stale_reasons.is_empty());
        assert!(sync.release_decision.release_allowed);

        cur_proj_doc = reopened.part;
        cur_proj_env = g.to_persisted_envelope();
    }

    // --- 2c. 3 consecutive cold .hcasm save/load cycles ---
    let mut asm0 = AssemblyDocument::empty("PrecisionRoundtripAsm");
    asm0.exploded_factor = w_asm;
    let asm_hash0 = ContentHash::from_json(&asm0);
    let mut cur_asm = asm0;
    for cycle in 1..=3 {
        let p = tmp.path.join(format!("cycle_{cycle}.hcasm"));
        cur_asm.save_to_file(&p).expect("save .hcasm");
        let reloaded = AssemblyDocument::load_from_file(&p).expect("load .hcasm");
        assert_eq!(
            reloaded.exploded_factor.to_bits(),
            w_asm.to_bits(),
            "cycle {cycle}: .hcasm exploded_factor drifted!"
        );
        assert_eq!(
            ContentHash::from_json(&reloaded),
            asm_hash0,
            "cycle {cycle}: .hcasm ContentHash drifted!"
        );
        cur_asm = reloaded;
    }
}

// ============================================================================
// TEST 3: Comprehensive RFC 8259 Adversarial Suite, Bounds & Non-Finite Floats
// ============================================================================

#[test]
fn strict_rfc8259_adversarial_suite_and_non_finite_float_rejection() {
    // 1. P2-1 malformed Unicode escapes (\u+041, \u-041, \u 041, short, non-hex)
    for bad in [
        r#""\u+041""#,
        r#"{"\u+041": 1}"#,
        r#""\u-041""#,
        r#""\u 041""#,
        r#""\u041""#,
        r#""\u041G""#,
        r#""\uD800""#,
        r#""\uD800\u0041""#,
        r#""\uDC00""#,
        r#""\uDC00\uD800""#,
        r#""\x41""#,
        "\"raw\nnewline\"",
        "\"raw\ttab\"",
        "\"raw\x00nul\"",
        "\"raw\x1fctrl\"",
        "\"escaped\\n_then_raw\x01ctrl\"",
    ] {
        assert!(
            validate_strict_json_str(bad, 1024, MAX_STRICT_JSON_DEPTH).is_err(),
            "strict validator MUST reject malformed string: {bad:?}"
        );
    }

    // Valid Unicode escapes & UTF-16 surrogate pairs & escaped \u0000 MUST pass
    for good in [
        r#""\u0041""#,
        r#""\u0000""#,
        r#""\uD83D\uDE00""#,
        r#"{"emoji":"\uD83D\uDE00","escaped":"a\nb\tc\"d\\e\/f\bg\fh"}"#,
    ] {
        assert!(
            validate_strict_json_str(good, 1024, MAX_STRICT_JSON_DEPTH).is_ok(),
            "strict validator MUST accept valid RFC 8259 string: {good:?}"
        );
    }

    // 2. Malformed numbers, NaN, Infinity, huge integers ("9".repeat(310)), huge exponents (1e309)
    let huge_pos_int = "9".repeat(310);
    let huge_neg_int = format!("-{}", "9".repeat(310));
    for bad_num in [
        "01",
        "-01",
        ".5",
        "1.",
        "+1",
        "-",
        "1e",
        "1e+",
        "1e-",
        "NaN",
        "Infinity",
        "-Infinity",
        "1e309",
        "-1e309",
        &huge_pos_int,
        &huge_neg_int,
        &format!(r#"{{"x": {huge_pos_int}}}"#),
        r#"{"x": 1e309}"#,
    ] {
        assert!(
            validate_strict_json_str(bad_num, 4096, MAX_STRICT_JSON_DEPTH).is_err(),
            "strict validator MUST reject invalid/overflowing number: {bad_num:?}"
        );
    }

    // 3. BOM, non-RFC whitespace, trailing bytes (including after empty `{}`!)
    for bad_ws in [
        "\u{FEFF}{}",
        "\u{FEFF}{\"a\":1}",
        "\x0B{}",
        "\x0C{}",
        "\u{00A0}{}",
        "{} junk",
        "{} 123",
        "{\"a\": 1} extra",
        "[1, 2] trailing",
    ] {
        assert!(
            validate_strict_json_str(bad_ws, 1024, MAX_STRICT_JSON_DEPTH).is_err(),
            "strict validator MUST reject BOM / non-RFC ws / trailing bytes: {bad_ws:?}"
        );
        assert!(
            extract_hcad_evidence_envelope_json(bad_ws).is_err(),
            "extractor MUST reject BOM / non-RFC ws / trailing bytes: {bad_ws:?}"
        );
    }

    // 4. Exact depth boundary: MAX_STRICT_JSON_DEPTH (128) ok, 129 rejected identically across BOTH validator & extractor (zero off-by-1!)
    let mut obj_128 = String::new();
    for _ in 0..MAX_STRICT_JSON_DEPTH {
        obj_128.push_str("{\"a\":");
    }
    obj_128.push('1');
    for _ in 0..MAX_STRICT_JSON_DEPTH {
        obj_128.push('}');
    }
    assert!(
        validate_strict_json_str(&obj_128, 65536, MAX_STRICT_JSON_DEPTH).is_ok(),
        "depth 128 object MUST pass validator"
    );
    assert!(
        extract_hcad_evidence_envelope_json(&obj_128).is_ok(),
        "depth 128 object MUST pass extractor"
    );

    let mut obj_129 = String::new();
    for _ in 0..=MAX_STRICT_JSON_DEPTH {
        obj_129.push_str("{\"a\":");
    }
    obj_129.push('1');
    for _ in 0..=MAX_STRICT_JSON_DEPTH {
        obj_129.push('}');
    }
    assert!(
        validate_strict_json_str(&obj_129, 65536, MAX_STRICT_JSON_DEPTH).is_err(),
        "depth 129 object MUST fail validator"
    );
    assert!(
        extract_hcad_evidence_envelope_json(&obj_129).is_err(),
        "depth 129 object MUST fail extractor (no off-by-1!)"
    );

    let arr_128 = format!(
        "{}1{}",
        "[".repeat(MAX_STRICT_JSON_DEPTH),
        "]".repeat(MAX_STRICT_JSON_DEPTH)
    );
    let arr_129 = format!(
        "{}1{}",
        "[".repeat(MAX_STRICT_JSON_DEPTH + 1),
        "]".repeat(MAX_STRICT_JSON_DEPTH + 1)
    );
    assert!(validate_strict_json_str(&arr_128, 65536, MAX_STRICT_JSON_DEPTH).is_ok());
    assert!(validate_strict_json_str(&arr_129, 65536, MAX_STRICT_JSON_DEPTH).is_err());

    // 5. Extractor rejects non-object / null envelope & malformed escaped envelope key (\u+065)
    for bad_env_hcad in [
        format!(r#"{{"schema_version":2,"{HCAD_EVIDENCE_ENVELOPE_KEY}":null}}"#),
        format!(r#"{{"schema_version":2,"{HCAD_EVIDENCE_ENVELOPE_KEY}":[]}}"#),
        format!(r#"{{"schema_version":2,"{HCAD_EVIDENCE_ENVELOPE_KEY}":123}}"#),
        format!(r#"{{"schema_version":2,"{HCAD_EVIDENCE_ENVELOPE_KEY}":"bad"}}"#),
        r#"{"schema_version":2,"hainbuch_evidence_\u+065nvelope":{}}"#.to_string(),
        "[1, 2, 3]".to_string(),
    ] {
        assert!(
            extract_hcad_evidence_envelope_json(&bad_env_hcad).is_err(),
            "extractor MUST fail closed on: {bad_env_hcad}"
        );
    }

    // 6. Collection / member / total-value / byte-size DoS caps
    assert!(validate_strict_json_str(r#"{"a":1,"b":2}"#, 5, 16).is_err());
    assert!(
        validate_strict_json_str_with_limits(r#"{"a":1,"b":2,"c":3}"#, 1024, 16, 2, 10, 100)
            .is_err()
    );
    assert!(validate_strict_json_str_with_limits(r#"[1,2,3]"#, 1024, 16, 10, 2, 100).is_err());
    assert!(validate_strict_json_str_with_limits(r#"[[1,2],[3,4]]"#, 1024, 16, 10, 10, 5).is_err());
    // Oversized slice rejected BEFORE UTF-8 / JSON parsing
    let oversized_slice = vec![b' '; MAX_ENVELOPE_JSON_BYTES + 1];
    assert!(PersistedEvidenceEnvelope::from_json_slice(&oversized_slice).is_err());

    // 7. Non-finite f32 overflow (3.5e38 -> f32::INFINITY) & in-memory NaN/Inf rejected fail-closed!
    let hmac_key = b"cycle13-nonfinite-test-key-2026!";
    let (_doc, _graph, mut env, _cfg, _sc, _pol) =
        build_precision_part_and_signed_evidence("AlphaFiniteCheck", 18.0, hmac_key);

    // 7a. P2-1 inside sealed envelope JSON ("\u+041" replacing "A" in "AlphaFiniteCheck") MUST FAIL!
    let env_json = env.to_json_string().expect("ser env");
    let env_json_p21 = env_json.replacen("\"AlphaFiniteCheck\"", "\"\\u+041lphaFiniteCheck\"", 1);
    assert_ne!(env_json, env_json_p21);
    assert!(
        PersistedEvidenceEnvelope::from_json_str(&env_json_p21).is_err(),
        "PersistedEvidenceEnvelope::from_json_str MUST reject \\u+041"
    );

    // 7b. Inject 3.5e38 into an f32 field (vertex_von_mises_mpa) inside envelope JSON -> MUST FAIL!
    let vm_key = "\"vertex_von_mises_mpa\":[";
    assert!(
        env_json.contains(vm_key),
        "expected vertex_von_mises_mpa array in FemResult"
    );
    let env_json_f32_ovf = env_json.replacen(vm_key, "\"vertex_von_mises_mpa\":[3.5e38,", 1);
    let ovf_res = PersistedEvidenceEnvelope::from_json_str(&env_json_f32_ovf);
    assert!(
        ovf_res.is_err(),
        "3.5e38 in f32 vertex_von_mises_mpa MUST fail closed (never accepted as f32::INFINITY)"
    );

    // 7c. Direct in-memory non-finite f32 / f64 (even if re-sealed!) rejected by validate_all_floats_finite & verify_integrity!
    let mut env_inf_f32 = env.clone();
    env_inf_f32
        .active_graph
        .artifacts
        .structural_fem
        .as_mut()
        .expect("structural_fem")
        .result
        .vertex_von_mises_mpa
        .push(f32::INFINITY);
    env_inf_f32.envelope_sha256 = env_inf_f32.compute_envelope_sha256();
    assert!(validate_all_floats_finite(&env_inf_f32).is_err());
    assert!(env_inf_f32.verify_integrity().is_err());
    assert!(env_inf_f32.to_json_string().is_err());

    env.active_graph
        .nodes
        .values_mut()
        .next()
        .expect("node")
        .key_metrics
        .insert("bad_nan".into(), f64::NAN);
    env.envelope_sha256 = env.compute_envelope_sha256();
    assert!(validate_all_floats_finite(&env).is_err());
    assert!(env.verify_integrity().is_err());
}

// ============================================================================
// TEST 4: Recursive Duplicate-Key Rejection, Unknown-Field Smuggling, Oversized Ledger
// ============================================================================

#[test]
fn recursive_duplicate_keys_unknown_fields_and_oversized_ledger_fail_closed() {
    let hmac_key = b"cycle13-dupkey-smuggling-key-26!";
    let (doc, _graph, env, _cfg, _sc, _pol) =
        build_precision_part_and_signed_evidence("DupSmugglePart", 18.0, hmac_key);
    let env_json = env.to_json_string().expect("ser env");

    // 1. Escaped-equivalent duplicate keys at every nesting level
    for dup_case in [
        r#"{"a":1,"a":2}"#,
        r#"{"a":1,"\u0061":2}"#,
        r#"{"schema_version":2,"schema_\u0076ersion":1}"#,
        r#"{"outer":{"inner":{"k":1,"k":2}}}"#,
        r#"{"outer":[{"x":1,"\u0078":2}]}"#,
        r#"{"parameters":[{"name":"H","expr":"18","expr":"20"}]}"#,
    ] {
        assert!(
            validate_strict_json_str(dup_case, 4096, MAX_STRICT_JSON_DEPTH).is_err(),
            "recursive duplicate key MUST fail closed: {dup_case}"
        );
    }

    // 2. Duplicate envelope key (raw AND escaped-equivalent) in .hcad
    let hcad_dup_env = format!(
        r#"{{"schema_version":2,"{HCAD_EVIDENCE_ENVELOPE_KEY}":{{}},"hainbuch_evidence_\u0065nvelope":{{}}}}"#
    );
    assert!(extract_hcad_evidence_envelope_json(&hcad_dup_env).is_err());
    let hcad_dup_schema = r#"{"schema_version":2,"schema_\u0076ersion":1}"#;
    assert!(extract_hcad_evidence_envelope_json(hcad_dup_schema).is_err());

    // 3. Duplicate keys inside RawValue-wrapped payloads caught by strict pre-validator
    #[derive(Deserialize)]
    struct WithRaw {
        #[allow(dead_code)]
        payload: Box<serde_json::value::RawValue>,
    }
    let raw_dup = r#"{"payload":{"metric":999.0,"metric":1.0}}"#;
    assert!(
        serde_json::from_str::<WithRaw>(raw_dup).is_ok(),
        "raw serde_json::RawValue alone does not reject duplicate keys"
    );
    assert!(
        validate_strict_json_str(raw_dup, 4096, MAX_STRICT_JSON_DEPTH).is_err(),
        "validate_strict_json_str MUST catch duplicate keys inside RawValue objects!"
    );

    // 4. P1-2: Duplicate keys in BTreeMaps inside sealed + HMAC-signed PersistedEvidenceEnvelope:
    //    4a. key_metrics (raw + escaped-equivalent)
    let km_target = "\"max_von_mises_mpa\":";
    assert!(env_json.contains(km_target));
    let env_dup_km = env_json.replacen(
        km_target,
        "\"max_von_mises_mpa\":999999.0,\"max_von_mises_mpa\":",
        1,
    );
    assert!(
        PersistedEvidenceEnvelope::from_json_str(&env_dup_km).is_err(),
        "duplicate key in key_metrics BTreeMap MUST fail closed"
    );
    let env_dup_km_esc = env_json.replacen(
        km_target,
        "\"max_von_mises_\\u006dpa\":999999.0,\"max_von_mises_mpa\":",
        1,
    );
    assert!(
        PersistedEvidenceEnvelope::from_json_str(&env_dup_km_esc).is_err(),
        "escaped-equivalent duplicate key in key_metrics MUST fail closed"
    );

    //    4b. nodes BTreeMap
    let nodes_target = "\"analysis.structural_fem\":{";
    assert!(env_json.contains(nodes_target));
    let env_dup_nodes = env_json.replacen(
        nodes_target,
        "\"analysis.structural_fem\":null,\"analysis.structural_fem\":{",
        1,
    );
    assert!(
        PersistedEvidenceEnvelope::from_json_str(&env_dup_nodes).is_err(),
        "duplicate key in nodes BTreeMap MUST fail closed"
    );

    //    4c. artifact_manifest BTreeMap
    let am_target = "\"artifact_manifest\":{\"";
    assert!(env_json.contains(am_target));
    let env_dup_am = env_json.replacen(
        am_target,
        "\"artifact_manifest\":{\"analysis.structural_fem\":null,\"",
        1,
    );
    assert!(
        PersistedEvidenceEnvelope::from_json_str(&env_dup_am).is_err(),
        "duplicate key in artifact_manifest BTreeMap MUST fail closed"
    );

    // 5. Unknown-field smuggling at multiple sealed struct layers (deny_unknown_fields)
    let smuggle_top = env_json.replacen(
        "\"schema_version\":1,",
        "\"schema_version\":1,\"smuggled_top\":123,",
        1,
    );
    assert!(
        PersistedEvidenceEnvelope::from_json_str(&smuggle_top).is_err(),
        "unknown field on PersistedEvidenceEnvelope MUST fail closed"
    );

    let smuggle_graph = env_json.replacen(
        "\"part_name\":\"DupSmugglePart\",",
        "\"part_name\":\"DupSmugglePart\",\"smuggled_graph\":true,",
        1,
    );
    assert!(
        PersistedEvidenceEnvelope::from_json_str(&smuggle_graph).is_err(),
        "unknown field on EngineeringEvidenceGraph MUST fail closed"
    );

    let smuggle_node = env_json.replacen(
        "\"summary_de\":",
        "\"smuggled_node\":\"evil\",\"summary_de\":",
        1,
    );
    assert!(
        PersistedEvidenceEnvelope::from_json_str(&smuggle_node).is_err(),
        "unknown field on EvidenceNodeRecord MUST fail closed"
    );

    let smuggle_artifacts = env_json.replacen(
        "\"structural_fem\":{",
        "\"smuggled_artifact\":42,\"structural_fem\":{",
        1,
    );
    assert!(
        PersistedEvidenceEnvelope::from_json_str(&smuggle_artifacts).is_err(),
        "unknown field on EvidenceArtifactStore MUST fail closed"
    );

    let smuggle_ledger_entry = env_json.replacen(
        "\"min_required_sf\":",
        "\"smuggled_entry\":1,\"min_required_sf\":",
        1,
    );
    assert!(
        PersistedEvidenceEnvelope::from_json_str(&smuggle_ledger_entry).is_err(),
        "unknown field on StructuralFemLedgerEntry MUST fail closed"
    );

    // 6. Forged oversized fem_ledger_entries (> STRUCTURAL_FEM_LEDGER_CAPACITY = 16)
    let mut forged_env = env.clone();
    let base_entry = forged_env.fem_ledger_entries[0].clone();
    for _ in 0..STRUCTURAL_FEM_LEDGER_CAPACITY {
        forged_env.fem_ledger_entries.push(base_entry.clone());
    }
    assert_eq!(
        forged_env.fem_ledger_entries.len(),
        STRUCTURAL_FEM_LEDGER_CAPACITY + 1
    );
    forged_env
        .active_graph
        .artifacts
        .structural_fem_ledger
        .entries = forged_env.fem_ledger_entries.clone();
    forged_env.active_graph.recompute_certificate();
    forged_env.envelope_sha256 = forged_env.compute_envelope_sha256();
    // Both in-memory verify_integrity() AND JSON deserialization MUST reject > 16 entries fail-closed!
    assert!(forged_env.verify_integrity().is_err());
    let forged_json = serde_json::to_string(&forged_env).expect("raw serialize forged env");
    let deser_forged = PersistedEvidenceEnvelope::from_json_str(&forged_json);
    assert!(
        deser_forged.is_err(),
        "forged envelope with 17 (>16) fem_ledger_entries MUST fail closed during deserialization"
    );

    // Confirm valid .hcad containing valid sealed envelope STILL succeeds cleanly
    let valid_hcad = doc
        .to_json_string_with_evidence(Some(&env))
        .expect("ser valid hcad");
    let (doc_back, env_back) =
        PartDocument::from_json_str_with_evidence(&valid_hcad).expect("load valid hcad");
    assert_eq!(
        ContentHash::from_json(&doc_back),
        ContentHash::from_json(&doc)
    );
    assert!(env_back
        .expect("env")
        .active_graph
        .verify_certificate_signature(hmac_key));
}

// ============================================================================
// TEST 5: Read-Only Compatibility of ALL 17 examples/*.hcad, examples/*.hcasm & Legacy v1 .hcad
// ============================================================================

#[test]
fn read_only_compatibility_all_17_examples_and_legacy_v1_hcad() {
    let manifest_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    let examples_dir = manifest_dir
        .parent()
        .and_then(Path::parent)
        .expect("workspace root")
        .join("examples");

    let mut hcad_files: Vec<PathBuf> = std::fs::read_dir(&examples_dir)
        .expect("read examples dir")
        .filter_map(|e| e.ok().map(|ent| ent.path()))
        .filter(|p| p.extension().and_then(|s| s.to_str()) == Some("hcad"))
        .collect();
    hcad_files.sort();
    assert_eq!(
        hcad_files.len(),
        17,
        "expected exact 17 examples/*.hcad files, found {}",
        hcad_files.len()
    );

    for path in &hcad_files {
        let raw = std::fs::read_to_string(path)
            .unwrap_or_else(|e| panic!("read {}: {e}", path.display()));
        validate_strict_json_str(&raw, MAX_HCAD_JSON_BYTES, MAX_STRICT_JSON_DEPTH)
            .unwrap_or_else(|e| panic!("strict JSON failed for {}: {e}", path.display()));
        let (_, env_opt) = extract_hcad_evidence_envelope_json(&raw)
            .unwrap_or_else(|e| panic!("extract envelope failed for {}: {e}", path.display()));
        assert!(
            env_opt.is_none(),
            "example {} should have no embedded envelope",
            path.display()
        );
        let (doc, loaded_env) = PartDocument::from_json_str_with_evidence(&raw)
            .unwrap_or_else(|e| panic!("load {} failed: {e}", path.display()));
        assert!(loaded_env.is_none());
        let h1 = ContentHash::from_json(&doc);
        let re_json = doc
            .to_json_string_with_evidence(None)
            .expect("re-serialize example");
        validate_strict_json_str(&re_json, MAX_HCAD_JSON_BYTES, MAX_STRICT_JSON_DEPTH)
            .expect("re-serialized example must pass strict validation");
        let (doc2, _) =
            PartDocument::from_json_str_with_evidence(&re_json).expect("reload re-serialized");
        assert_eq!(
            ContentHash::from_json(&doc2),
            h1,
            "ContentHash drift on example {}",
            path.display()
        );
    }

    // Also verify all examples/*.hcasm read-only
    let mut hcasm_files: Vec<PathBuf> = std::fs::read_dir(&examples_dir)
        .expect("read examples dir")
        .filter_map(|e| e.ok().map(|ent| ent.path()))
        .filter(|p| p.extension().and_then(|s| s.to_str()) == Some("hcasm"))
        .collect();
    hcasm_files.sort();
    assert!(!hcasm_files.is_empty(), "expected examples/*.hcasm files");
    for path in &hcasm_files {
        let raw = std::fs::read_to_string(path)
            .unwrap_or_else(|e| panic!("read {}: {e}", path.display()));
        validate_strict_json_str(&raw, MAX_HCAD_JSON_BYTES, MAX_STRICT_JSON_DEPTH)
            .unwrap_or_else(|e| panic!("strict JSON failed for {}: {e}", path.display()));
        let asm = AssemblyDocument::from_json_str(&raw)
            .unwrap_or_else(|e| panic!("load {} failed: {e}", path.display()));
        let h1 = ContentHash::from_json(&asm);
        let re_json = serde_json::to_string_pretty(&asm).expect("re-serialize hcasm");
        let asm2 = AssemblyDocument::from_json_str(&re_json).expect("reload hcasm");
        assert_eq!(ContentHash::from_json(&asm2), h1);
    }

    // Legacy v1 .hcad (no schema_version, no rollback_count, no *_world_f64)
    let sample = PartDocument::empty("LegacyV1CompatPart");
    let mut v1_val = serde_json::to_value(&sample).expect("to_value");
    let obj = v1_val.as_object_mut().expect("object");
    obj.remove("schema_version");
    obj.remove("rollback_count");
    let v1_json = serde_json::to_string_pretty(&v1_val).expect("legacy v1 json");
    validate_strict_json_str(&v1_json, MAX_HCAD_JSON_BYTES, MAX_STRICT_JSON_DEPTH)
        .expect("legacy v1 json passes strict RFC 8259");
    let (v1_doc, v1_env) =
        PartDocument::from_json_str_with_evidence(&v1_json).expect("load legacy v1 .hcad");
    assert!(v1_env.is_none());
    assert_eq!(v1_doc.schema_version, sample.schema_version);
    assert_eq!(v1_doc.name, "LegacyV1CompatPart");
}
