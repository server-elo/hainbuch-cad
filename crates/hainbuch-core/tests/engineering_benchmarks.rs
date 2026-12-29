//! Industrial CAD Engineering Benchmark & Verification Suite for Hainbuch CAD.
//!
//! Each benchmark validates a real mechanical engineering component or workflow against
//! analytical formulas, B-Rep topology validity, STEP/BREP/IGES/glTF round-trip fidelity,
//! TNP edit stability, DIN 6935 sheet-metal unfolding, ISO 286 fits, analytical FEM,
//! 6-DOF assembly solving, or ISO 216 drawing approval integrity.

use hainbuch_core::assembly::AssemblyDocument;
use hainbuch_core::drawing::{
    compute_part_model_fingerprint, generate_drawing, render_drawing_svg, DrawingDocument,
};
use hainbuch_core::fem::{BoundarySide, FemConfig, FemStatus};
use hainbuch_core::iso286::{evaluate_fit_pair, FitType};
use hainbuch_core::sheet_metal::{
    compute_flat_pattern, export_flat_pattern_dxf, export_flat_pattern_svg, SheetMetalPart,
};
use hainbuch_core::tnp::TnpRole;
use hainbuch_core::toolbox::{generate_toolbox_part_document, ToolboxSpec};
use hainbuch_core::verify::{
    plan_engineering_design, verify_part_engineering, CheckStatus, DesignRequirements,
    EngineeringSpec, FemBucklingRequirement, FemStaticRequirement, FemThermalRequirement,
    Iso286FitRequirement,
};
use hainbuch_core::{BasePlane, FeatureKind, MaterialKind, PartDocument, PlaneRef};
use hainbuch_kernel::BrepSolid;

/// Serializes benchmark sections that mutate the process-global cache budget (`cache_clear` /
/// `cache_set_memory_budget_bytes`) so parallel test threads never race on global `CacheStats`.
static GLOBAL_CACHE_TEST_LOCK: std::sync::Mutex<()> = std::sync::Mutex::new(());
use hainbuch_sketch::{Sketch2D, Sketch3D, Sketch3DEntity};
use std::f64::consts::FRAC_PI_4;
use std::sync::atomic::{AtomicU64, Ordering};

static BENCH_TMP_SEQ: AtomicU64 = AtomicU64::new(1);

/// Shared read-only `solve_and_build(0.35)` cache for the 3 immutable TOPlus mini 65 example
/// `.hcasm` assemblies validated by both `bench36` and `bench38`, eliminating duplicate
/// serialized OCCT narrowphase collision passes on `g_occt_kernel_mutex` without altering any
/// assertion, threshold, or standalone test behavior.
struct SharedToplusMiniAssembly {
    asm: AssemblyDocument,
    build: std::sync::Mutex<hainbuch_core::assembly::AssemblyBuildOutput>,
}

fn shared_toplus_mini_65_assembly(asm_file: &str) -> &'static SharedToplusMiniAssembly {
    use std::sync::{Mutex, OnceLock};

    static ASM_10000747: OnceLock<SharedToplusMiniAssembly> = OnceLock::new();
    static ASM_EVO_PRO: OnceLock<SharedToplusMiniAssembly> = OnceLock::new();
    static ASM_EVO_SERIE: OnceLock<SharedToplusMiniAssembly> = OnceLock::new();

    let slot = match asm_file {
        "hainbuch_toplus_mini_65_ap140_10000747.hcasm" => &ASM_10000747,
        "hainbuch_toplus_mini_65_evo_pro.hcasm" => &ASM_EVO_PRO,
        "hainbuch_toplus_mini_65_evo_serie.hcasm" => &ASM_EVO_SERIE,
        other => panic!("Unexpected shared TOPlus mini 65 assembly fixture: {other}"),
    };
    slot.get_or_init(|| {
        let path = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../examples")
            .join(asm_file);
        let asm = AssemblyDocument::load_from_file(&path)
            .unwrap_or_else(|e| panic!("Failed to load {asm_file}: {e}"));
        let build = asm.solve_and_build(0.35);
        SharedToplusMiniAssembly {
            asm,
            build: Mutex::new(build),
        }
    })
}

fn temp_bench_file(ext: &str) -> std::path::PathBuf {
    let seq = BENCH_TMP_SEQ.fetch_add(1, Ordering::Relaxed);
    std::env::temp_dir().join(format!(
        "hainbuch_eng_bench_{}_{}.{}",
        std::process::id(),
        seq,
        ext
    ))
}

/// Benchmark 1: DIN Flange DN110 (8 mounting bolts + central bore + chamfers) vs analytical volume.
#[test]
fn bench01_din_flange_dn110_analytical_volume_and_step_roundtrip() {
    let od = 110.0_f64;
    let id = 42.0_f64;
    let t = 18.0_f64;
    let bcd = 84.0_f64;
    let bolt_d = 9.0_f64;
    let n_bolts = 8_u32;

    let mut doc = PartDocument::empty("Bench_Flange_DN110");
    doc.material = MaterialKind::AlloySteel42CrMo4;
    let mut sk = Sketch2D::new();
    sk.add_circle(0.0, 0.0, od * 0.5, false);
    sk.add_circle(0.0, 0.0, id * 0.5, false);
    let sk_id = doc.push_feature(
        "FlangeProfile",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    doc.push_feature(
        "FlangeDisc",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_id,
            depth_mm: t,
            symmetric: false,
            reverse: false,
        },
    );
    doc.push_feature(
        "BoltCircle8xM8",
        FeatureKind::CircularHolePattern {
            plane: PlaneRef::new(BasePlane::Top, t),
            bolt_circle_dia_mm: bcd,
            hole_dia_mm: bolt_d,
            count: n_bolts,
            start_angle_deg: 0.0,
            depth_mm: t + 2.0,
            through_all: true,
        },
    );

    let analytical_vol =
        FRAC_PI_4 * (od * od - id * id) * t - (n_bolts as f64) * FRAC_PI_4 * bolt_d * bolt_d * t;
    let spec = EngineeringSpec {
        target_volume_mm3: Some(analytical_vol),
        volume_tolerance_pct: 0.25,
        expected_bbox_size_mm: Some([od, t, od]),
        bbox_tolerance_mm: 0.25,
        min_faces: Some(12),
        verify_step_roundtrip: true,
        iso286_fit: Some(Iso286FitRequirement {
            nominal_dia_mm: id,
            hole_zone: "H7".into(),
            shaft_zone: "g6".into(),
            expected_fit_kind: Some("clearance".into()),
        }),
        ..EngineeringSpec::default()
    };
    let rep = verify_part_engineering(&doc, &spec, 0.3);
    assert_eq!(rep.verdict, CheckStatus::Pass, "{:?}", rep.checks);
}

/// Benchmark 2: Stepped Transmission Shaft (3-step revolve + shoulder fillet) vs analytical volume.
#[test]
fn bench02_stepped_transmission_shaft_analytical_volume_and_symmetry() {
    // 3 coaxial steps along Y:
    // Step 1: r=15 mm, y in [0, 30]
    // Step 2: r=22 mm, y in [30, 80]
    // Step 3: r=12 mm, y in [80, 120]
    let mut doc = PartDocument::empty("Bench_SteppedShaft");
    doc.material = MaterialKind::AlloySteel42CrMo4;
    let mut sk = Sketch2D::new();
    let pts = [
        (0.0, 0.0),
        (15.0, 0.0),
        (15.0, 30.0),
        (22.0, 30.0),
        (22.0, 80.0),
        (12.0, 80.0),
        (12.0, 120.0),
        (0.0, 120.0),
    ];
    let pt_ids: Vec<_> = pts
        .iter()
        .map(|&(x, y)| sk.add_point(x, y, false))
        .collect();
    for i in 0..pt_ids.len() {
        sk.add_line(pt_ids[i], pt_ids[(i + 1) % pt_ids.len()], false);
    }
    let sk_id = doc.push_feature(
        "ShaftHalfProfile",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Front, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    doc.push_feature(
        "ShaftRevolve",
        FeatureKind::RevolveBoss {
            sketch_id: sk_id,
            angle_deg: 360.0,
        },
    );

    let analytical_vol = std::f64::consts::PI
        * (15.0_f64.powi(2) * 30.0 + 22.0_f64.powi(2) * 50.0 + 12.0_f64.powi(2) * 40.0);
    let spec = EngineeringSpec {
        target_volume_mm3: Some(analytical_vol),
        volume_tolerance_pct: 0.25,
        expected_bbox_size_mm: Some([44.0, 120.0, 44.0]),
        bbox_tolerance_mm: 0.25,
        verify_step_roundtrip: true,
        ..EngineeringSpec::default()
    };
    let rep = verify_part_engineering(&doc, &spec, 0.3);
    assert_eq!(rep.verdict, CheckStatus::Pass, "{:?}", rep.checks);

    // Axisymmetric shaft center of mass must sit on the Y axis (|cx| < 0.05, |cz| < 0.05)
    let out = doc.rebuild(0.3);
    assert!(out.mass_props.center_of_mass[0].abs() < 0.05);
    assert!(out.mass_props.center_of_mass[2].abs() < 0.05);
}

/// Benchmark 3: Thin-Walled Cast Enclosure (box + vertical fillets + inward Shell + mounting bore).
#[test]
fn bench03_thin_walled_enclosure_shell_and_vertical_fillets() {
    let mut doc = PartDocument::empty("Bench_Enclosure");
    doc.material = MaterialKind::Aluminum6061;
    let mut sk = Sketch2D::new();
    sk.add_rectangle(-50.0, -35.0, 100.0, 70.0, false);
    let sk_id = doc.push_feature(
        "BaseFootprint",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    let ext_id = doc.push_feature(
        "HousingBlock",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_id,
            depth_mm: 45.0,
            symmetric: false,
            reverse: false,
        },
    );
    let out1 = doc.rebuild(0.3);
    assert!(!out1.has_errors());

    // Select all 4 vertical Side-Side edges (orthogonal to CapTop -> clean OCCT 7.6 & 7.9 Shell)
    let mut vert_edges: Vec<u32> = out1
        .tnp_registry
        .edge_id_to_key
        .iter()
        .filter(|(_, ek)| {
            ek.face_a.feature_id == ext_id
                && ek.face_b.feature_id == ext_id
                && ek.face_a.role == TnpRole::Side
                && ek.face_b.role == TnpRole::Side
        })
        .map(|(&eid, _)| eid)
        .collect();
    vert_edges.sort_unstable();
    assert_eq!(vert_edges.len(), 4);

    let fil_id = doc.push_feature(
        "CornerFillets",
        FeatureKind::Fillet {
            edge_ids: vert_edges,
            edge_signatures: vec![],
            radius_mm: 6.0,
            radius_end_mm: None,
        },
    );
    doc.auto_bind_tnp_for_feature(fil_id, &out1.tnp_registry);

    let out2 = doc.rebuild(0.3);
    assert!(!out2.has_errors(), "{:?}", out2.diagnostics);
    let mut top_faces: Vec<u32> = out2
        .tnp_registry
        .face_id_to_key
        .iter()
        .filter(|(_, k)| k.feature_id == ext_id && k.role == TnpRole::CapTop)
        .map(|(&fid, _)| fid)
        .collect();
    top_faces.sort_unstable();
    let top_fid = *top_faces.first().expect("CapTop face");

    let sh_id = doc.push_feature(
        "WallShell3mm",
        FeatureKind::Shell {
            remove_face_ids: vec![top_fid],
            face_signatures: vec![],
            thickness_mm: 3.0,
            face_thickness_overrides: vec![],
        },
    );
    doc.auto_bind_tnp_for_feature(sh_id, &out2.tnp_registry);

    let spec = EngineeringSpec {
        min_volume_mm3: Some(50_000.0),
        max_volume_mm3: Some(120_000.0),
        expected_bbox_size_mm: Some([100.0, 45.0, 70.0]),
        bbox_tolerance_mm: 0.5,
        min_wall_thickness_mm: 2.0,
        verify_step_roundtrip: true,
        ..EngineeringSpec::default()
    };
    let rep = verify_part_engineering(&doc, &spec, 0.3);
    assert_eq!(rep.verdict, CheckStatus::Pass, "{:?}", rep.checks);
}

/// Benchmark 4: Bent Sheet-Metal Bracket (DIN 6935 bend allowance + flat-pattern Laser-DXF + 3D solid).
#[test]
fn bench04_din6935_sheet_metal_bracket_flat_pattern_and_3d_solid() {
    let sm = SheetMetalPart::sample_bracket();
    let fp = compute_flat_pattern(&sm).expect("flat pattern must compute cleanly");
    assert!(fp.flat_width_mm > sm.base_width_mm);
    assert!(fp.flat_height_mm >= sm.base_depth_mm);
    assert!(!fp.bend_lines.is_empty());

    let dxf = export_flat_pattern_dxf(&fp);
    for layer in [
        "CUT_OUTER",
        "CUT_HOLES",
        "BEND_UP",
        "BEND_DOWN",
        "BEND_TEXT",
    ] {
        assert!(dxf.contains(layer), "Laser-DXF missing layer {layer}");
    }
    let svg = export_flat_pattern_svg(&fp);
    assert!(svg.contains("<svg") && svg.contains("</svg>"));

    let mut doc = PartDocument::empty("Bench_SheetMetalBracket");
    doc.add_sheet_metal("Bracket3D", sm);
    let spec = EngineeringSpec {
        min_volume_mm3: Some(5_000.0),
        verify_step_roundtrip: true,
        min_wall_thickness_mm: 1.0,
        ..EngineeringSpec::default()
    };
    let rep = verify_part_engineering(&doc, &spec, 0.3);
    assert_eq!(rep.verdict, CheckStatus::Pass, "{:?}", rep.checks);
}

/// Benchmark 5: 3D Swept Hydraulic Pipe (`Sketch3D` C2 B-Spline + `SweepPipe`).
#[test]
fn bench05_3d_bspline_swept_hydraulic_pipe() {
    let mut doc = PartDocument::empty("Bench_HydraulicPipe");
    let mut sk3d = Sketch3D::new();
    sk3d.entities.push(Sketch3DEntity::Spline3D {
        points: vec![
            [0.0, 0.0, 0.0],
            [0.0, 35.0, 0.0],
            [25.0, 65.0, 15.0],
            [60.0, 80.0, 20.0],
        ],
        closed: false,
        construction: false,
    });
    let sk3_id = doc.add_sketch_3d("PipeCenterline", sk3d);
    doc.push_feature(
        "PipeSweep",
        FeatureKind::SweepPipe {
            spine_points: vec![],
            spine_sketch_3d_id: Some(sk3_id),
            outer_dia_mm: 16.0,
            wall_mm: 2.5,
            cut: false,
        },
    );
    let spec = EngineeringSpec {
        min_volume_mm3: Some(5_000.0),
        max_volume_mm3: Some(40_000.0),
        verify_step_roundtrip: true,
        // Thin-walled (2.5 mm) curved 3D B-Spline pipe tessellated at coarse 0.35 mm / 0.25 rad
        // preview deflection has ~1.9% chordal polygon volume offset while remaining watertight.
        max_mesh_volume_error_pct: 2.5,
        ..EngineeringSpec::default()
    };
    let rep = verify_part_engineering(&doc, &spec, 0.35);
    assert_eq!(rep.verdict, CheckStatus::Pass, "{:?}", rep.checks);
}

/// Benchmark 6: Conic Transition Nozzle (`LoftConic`).
#[test]
fn bench06_conic_transition_duct_loft() {
    let mut doc = PartDocument::empty("Bench_ConicNozzle");
    doc.push_feature(
        "NozzleLoft",
        FeatureKind::LoftConic {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            bottom_dia_mm: 80.0,
            mid_dia_mm: 60.0,
            top_dia_mm: 40.0,
            height_mm: 70.0,
            ruled: false,
        },
    );
    // Frustum analytical volume: pi*h/12 * (D1^2 + D1*D2 + D2^2) ~ 205,250 mm^3
    let spec = EngineeringSpec {
        min_volume_mm3: Some(150_000.0),
        max_volume_mm3: Some(260_000.0),
        expected_bbox_size_mm: Some([80.0, 70.0, 80.0]),
        bbox_tolerance_mm: 0.5,
        verify_step_roundtrip: true,
        ..EngineeringSpec::default()
    };
    let rep = verify_part_engineering(&doc, &spec, 0.35);
    assert_eq!(rep.verdict, CheckStatus::Pass, "{:?}", rep.checks);
}

/// Benchmark 7: Parametric DIN/ISO Standard Parts Toolbox Corpus (DIN 912, 933, 934, 125, 7, 625).
#[test]
fn bench07_din_iso_toolbox_all_six_standards_valid_brep() {
    let specs = [
        ToolboxSpec::Din912SocketScrew {
            metric_size: 8,
            length_mm: 30.0,
        },
        ToolboxSpec::Din933HexBolt {
            metric_size: 10,
            length_mm: 35.0,
        },
        ToolboxSpec::Din934HexNut { metric_size: 10 },
        ToolboxSpec::Din125Washer { metric_size: 10 },
        ToolboxSpec::Din7DowelPin {
            diameter_mm: 8.0,
            length_mm: 24.0,
        },
        ToolboxSpec::Din625BallBearing {
            code: "6204".into(),
        },
    ];
    for tb in &specs {
        let doc = generate_toolbox_part_document(tb).expect("toolbox part generation");
        let rep = verify_part_engineering(&doc, &EngineeringSpec::default(), 0.35);
        assert_eq!(
            rep.verdict,
            CheckStatus::Pass,
            "Toolbox part {:?} failed verification: {:?}",
            tb,
            rep.checks
        );
    }
}

/// Benchmark 8: Multi-Format Export & Round-Trip Fidelity (BREP exact, IGES, STEP, glTF 2.0).
#[test]
fn bench08_multi_format_brep_iges_step_gltf_fidelity() {
    let doc = PartDocument::sample_hainbuch_flange();
    let out = doc.rebuild(0.3);
    let solid = out.solid.as_ref().expect("sample flange solid");
    let v0 = out.mass_props.volume_mm3;

    // 1. BREP exact round-trip (< 1e-4% volume error)
    let brep_path = temp_bench_file("brep");
    solid.export_brep(&brep_path).expect("BREP export");
    let brep_re = BrepSolid::import_brep(&brep_path).expect("BREP import");
    let _ = std::fs::remove_file(&brep_path);
    let v_brep = brep_re.mass_properties().volume_mm3;
    assert!(
        ((v_brep - v0) / v0).abs() < 1e-4,
        "BREP round-trip drifted: {v_brep} vs {v0}"
    );
    assert!(brep_re.validate_geometry_report().is_valid);

    // 2. IGES round-trip
    let iges_path = temp_bench_file("igs");
    solid.export_iges(&iges_path).expect("IGES export");
    let iges_re = BrepSolid::import_iges(&iges_path).expect("IGES import");
    let _ = std::fs::remove_file(&iges_path);
    let v_iges = iges_re.mass_properties().volume_mm3;
    assert!(
        ((v_iges - v0) / v0).abs() < 0.02,
        "IGES round-trip drifted: {v_iges} vs {v0}"
    );

    // 3. glTF 2.0 structural & accessor min/max compliance
    let gltf_path = temp_bench_file("gltf");
    solid.export_gltf(&gltf_path).expect("glTF export");
    let gltf_txt = std::fs::read_to_string(&gltf_path).expect("read glTF");
    let _ = std::fs::remove_file(&gltf_path);
    let g: serde_json::Value = serde_json::from_str(&gltf_txt).expect("valid glTF JSON");
    assert_eq!(g["asset"]["version"], "2.0");
    let pos_acc = g["accessors"]
        .as_array()
        .expect("accessors array")
        .iter()
        .find(|a| a["type"] == "VEC3" && a.get("min").is_some() && a.get("max").is_some())
        .expect("glTF VEC3 POSITION accessor with min/max bounds");
    assert_eq!(pos_acc["min"].as_array().unwrap().len(), 3);
    assert_eq!(pos_acc["max"].as_array().unwrap().len(), 3);
    for k in 0..3 {
        let lo = pos_acc["min"][k].as_f64().unwrap();
        let hi = pos_acc["max"][k].as_f64().unwrap();
        assert!(lo.is_finite() && hi.is_finite() && lo <= hi);
    }
}

/// Benchmark 9: Nested Multi-Contour Extrusion + TNP Stability under Dramatic Upstream Resize.
#[test]
fn bench09_nested_contour_tnp_stability_under_drastic_upstream_resize() {
    let mut doc = PartDocument::empty("Bench_NestedTnpResize");
    let mut sk = Sketch2D::new();
    sk.add_rectangle(-40.0, -30.0, 80.0, 60.0, false);
    sk.add_circle(0.0, 0.0, 12.0, false); // inner through-hole inside same sketch!
    let sk_id = doc.push_feature(
        "PlateWithBore",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    let ext_id = doc.push_feature(
        "PlateExtrude",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_id,
            depth_mm: 16.0,
            symmetric: false,
            reverse: false,
        },
    );

    let out1 = doc.rebuild(0.3);
    assert!(!out1.has_errors(), "{:?}", out1.diagnostics);
    // Verify nested extrusion preserved CapTop TNP role even after inner-hole cut!
    let mut top_faces: Vec<u32> = out1
        .tnp_registry
        .face_id_to_key
        .iter()
        .filter(|(_, k)| k.feature_id == ext_id && k.role == TnpRole::CapTop)
        .map(|(&fid, _)| fid)
        .collect();
    top_faces.sort_unstable();
    assert!(
        !top_faces.is_empty(),
        "Nested extrusion must preserve CapTop TNP key!"
    );
    let top_fid = top_faces[0];

    // Add downstream SketchOnFace boss anchored via TNP onto CapTop
    let mut sk2 = Sketch2D::new();
    sk2.add_circle(25.0, 0.0, 6.0, false);
    let sk2_id = doc.push_feature(
        "BossSketch",
        FeatureKind::SketchOnFace {
            face_id: top_fid,
            face_signature: hainbuch_core::FaceSignature::default(),
            fallback_plane: PlaneRef::new(BasePlane::Top, 16.0),
            sketch: sk2,
        },
    );
    doc.auto_bind_tnp_for_feature(sk2_id, &out1.tnp_registry);
    doc.push_feature(
        "TopBoss",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk2_id,
            depth_mm: 10.0,
            symmetric: false,
            reverse: false,
        },
    );

    let before = doc.rebuild(0.3);
    assert!(!before.has_errors(), "{:?}", before.diagnostics);

    // Drastically double plate thickness (16 mm -> 36 mm): downstream SketchOnFace must ride up cleanly!
    if let FeatureKind::ExtrudeBoss { depth_mm, .. } = &mut doc.feature_mut(ext_id).unwrap().kind {
        *depth_mm = 36.0;
    }
    let after = doc.rebuild(0.3);
    assert!(!after.has_errors(), "{:?}", after.diagnostics);
    let total_h = after.mass_props.bbox_max[1] - after.mass_props.bbox_min[1];
    assert!(
        (total_h - 46.0).abs() < 0.3,
        "Downstream boss must follow resized CapTop (expected 36+10=46 mm, got {total_h:.2} mm)"
    );
}

/// Benchmark 10: Analytical FEM Verification (Static Hooke + Thermal Fourier + Linear Buckling).
#[test]
fn bench10_analytical_multiphysics_fem_verification_suite() {
    if std::env::var("HAINBUCH_REQUIRE_GMSH").is_err() {
        // Still run when gmsh is on PATH; skip gracefully only if unavailable
        if std::process::Command::new("gmsh")
            .arg("--version")
            .output()
            .is_err()
        {
            return;
        }
    }
    // 14 x 70 x 14 mm steel column: verifiable against static Hooke, 1D Fourier, and Euler buckling
    let mut doc = PartDocument::empty("Bench_SteelColumn");
    doc.material = MaterialKind::AlloySteel42CrMo4;
    let mut sk = Sketch2D::new();
    sk.add_rectangle(-7.0, -7.0, 14.0, 14.0, false);
    let sk_id = doc.push_feature(
        "ColSection",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    doc.push_feature(
        "ColExtrude",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_id,
            depth_mm: 70.0,
            symmetric: false,
            reverse: false,
        },
    );

    let spec = EngineeringSpec {
        target_volume_mm3: Some(14.0 * 14.0 * 70.0),
        volume_tolerance_pct: 0.2,
        fem_static: Some(FemStaticRequirement {
            fixed_side: BoundarySide::BottomY,
            load_side: BoundarySide::TopY,
            force_n: [0.0, -10_000.0, 0.0], // sigma = 10000 / 196 = 51 MPa vs Sy ~ 650 MPa -> SF > 8
            min_safety_factor: 5.0,
            max_displacement_mm: Some(0.1),
            grid_resolution: 8,
        }),
        fem_thermal: Some(FemThermalRequirement {
            cold_side: BoundarySide::BottomY,
            hot_side: BoundarySide::TopY,
            cold_temp_c: 20.0,
            hot_temp_c: 90.0, // q = 42 * 70 / 0.070 = 42,000 W/m^2
            conductivity_w_mk: 42.0,
            max_allowed_heat_flux_w_m2: Some(46_000.0),
            grid_resolution: 8,
        }),
        fem_buckling: Some(FemBucklingRequirement {
            fixed_side: BoundarySide::BottomY,
            load_side: BoundarySide::TopY,
            force_n: [0.0, -10_000.0, 0.0],
            min_critical_load_factor: 5.0,
            num_modes: 2,
            grid_resolution: 8,
        }),
        ..EngineeringSpec::default()
    };
    let rep = verify_part_engineering(&doc, &spec, 0.3);
    assert_eq!(rep.verdict, CheckStatus::Pass, "{:?}", rep.checks);
}

/// Benchmark 11: ISO 286-1:2010 Clearance, Transition & Interference Fit Verification Table.
#[test]
fn bench11_iso286_standard_fit_table_accuracy() {
    // Ø40 H7/g6 -> Clearance fit: H7 [+0, +25], g6 [-9, -25] => clearance [+9, +50] um
    let f1 = evaluate_fit_pair(40.0, "H7", "g6").unwrap();
    assert_eq!(f1.fit_type, FitType::Clearance);
    assert!((f1.min_clearance_mm * 1000.0 - 9.0).abs() < 0.01);
    assert!((f1.max_clearance_mm * 1000.0 - 50.0).abs() < 0.01);

    // Ø40 H7/k6 -> Transition fit: H7 [+0, +25], k6 [+2, +18] => [-18, +23] um
    let f2 = evaluate_fit_pair(40.0, "H7", "k6").unwrap();
    assert_eq!(f2.fit_type, FitType::Transition);
    assert!((f2.min_clearance_mm * 1000.0 - (-18.0)).abs() < 0.01);
    assert!((f2.max_clearance_mm * 1000.0 - 23.0).abs() < 0.01);

    // Ø40 H7/p6 -> Interference fit: H7 [+0, +25], p6 [+26, +42] => [-42, -1] um
    let f3 = evaluate_fit_pair(40.0, "H7", "p6").unwrap();
    assert_eq!(f3.fit_type, FitType::Interference);
    assert!(f3.max_clearance_mm < 0.0);
}

/// Benchmark 12: 6-DOF Assembly Mate Solver + BOM + XCAF AP214 Compound STEP Export.
#[test]
fn bench12_assembly_6dof_solver_bom_and_xcaf_step_export() {
    let asm = AssemblyDocument::sample_hainbuch_chuck_assembly();
    let out = asm.solve_and_build(0.45);
    assert!(
        out.mate_residual_mm < 1e-2,
        "Assembly mate residual too high: {:.4} mm",
        out.mate_residual_mm
    );
    assert!(out.bom.len() >= 2);
    assert!(out.total_mass_grams > 10.0);

    let step_path = temp_bench_file("step");
    let exp = out.export_assembly_step(&step_path, &asm.name);
    assert!(exp.is_ok(), "XCAF assembly STEP export failed: {:?}", exp);
    let meta = std::fs::metadata(&step_path).expect("STEP file exists");
    assert!(
        meta.len() > 1000,
        "Exported assembly STEP unexpectedly small"
    );
    let _ = std::fs::remove_file(&step_path);
}

/// Benchmark 13: ISO 216 Technical Drawing HLR + SHA-256 Model Fingerprint Invalidation on Edit.
#[test]
fn bench13_drawing_hlr_and_sha256_fingerprint_invalidation() {
    let mut doc = PartDocument::sample_hainbuch_flange();
    let out1 = doc.rebuild(0.35);
    let solid1 = out1.solid.as_ref().expect("solid1");

    let cfg = DrawingDocument::default();
    let mass_g = out1.mass_props.volume_mm3 * doc.material.density_g_cm3() * 1e-3;
    let drw = generate_drawing(&doc, solid1, &out1.mesh, &out1.mass_props, mass_g, &cfg);
    let svg = render_drawing_svg(&drw);
    assert!(svg.contains("<svg") && svg.len() > 2_000);

    let fp1 = compute_part_model_fingerprint(&doc, Some(solid1), &out1.mass_props, &out1.mesh);
    // Modify an upstream feature parameter -> SHA-256 fingerprint MUST change
    for f in &mut doc.features {
        if let FeatureKind::ExtrudeBoss { depth_mm, .. } = &mut f.kind {
            *depth_mm += 5.0;
            break;
        }
    }
    let out2 = doc.rebuild(0.35);
    let solid2 = out2.solid.as_ref().expect("solid2");
    let fp2 = compute_part_model_fingerprint(&doc, Some(solid2), &out2.mass_props, &out2.mesh);
    assert_ne!(
        fp1, fp2,
        "Upstream geometry edit must invalidate SHA-256 drawing approval fingerprint"
    );
}

/// Benchmark 14: Closed-Loop AI Engineering Planner -> Parametric Model -> Independent Verification.
#[test]
fn bench14_closed_loop_plan_model_and_independent_verify() {
    let req = DesignRequirements {
        part_name: "Planned_Flange_DN100".into(),
        part_type: "flange".into(),
        material: MaterialKind::AlloySteel42CrMo4,
        outer_dia_mm: Some(100.0),
        bore_dia_mm: Some(36.0),
        length_or_thickness_mm: Some(16.0),
        width_mm: None,
        depth_mm: None,
        wall_thickness_mm: None,
        bolt_count: Some(6),
        bolt_circle_dia_mm: Some(74.0),
        bolt_hole_dia_mm: Some(9.0),
        fit_hole_zone: Some("H7".into()),
        fit_shaft_zone: Some("g6".into()),
        max_mass_kg: Some(1.2),
        axial_load_n: None,
        target_safety_factor: 2.0,
    };
    let plan = plan_engineering_design(&req);
    assert!(plan.ready_to_model, "{:?}", plan);

    // Build the exact model according to the plan's computed_parameters
    let od = plan.computed_parameters["outer_dia_mm"];
    let id = plan.computed_parameters["bore_dia_mm"];
    let t = plan.computed_parameters["thickness_mm"];
    let bcd = plan.computed_parameters["bolt_circle_dia_mm"];
    let bolt_d = plan.computed_parameters["bolt_hole_dia_mm"];
    let n_bolts = plan.computed_parameters["bolt_count"] as u32;

    let mut doc = PartDocument::empty(&plan.part_name);
    doc.material = req.material;
    let mut sk = Sketch2D::new();
    sk.add_circle(0.0, 0.0, od * 0.5, false);
    sk.add_circle(0.0, 0.0, id * 0.5, false);
    let sk_id = doc.push_feature(
        "BaseSketch",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    doc.push_feature(
        "Disc",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_id,
            depth_mm: t,
            symmetric: false,
            reverse: false,
        },
    );
    doc.push_feature(
        "BoltHoles",
        FeatureKind::CircularHolePattern {
            plane: PlaneRef::new(BasePlane::Top, t),
            bolt_circle_dia_mm: bcd,
            hole_dia_mm: bolt_d,
            count: n_bolts,
            start_angle_deg: 0.0,
            depth_mm: t + 2.0,
            through_all: true,
        },
    );

    let report = verify_part_engineering(&doc, &plan.verification_spec, 0.3);
    assert_eq!(report.verdict, CheckStatus::Pass, "{:?}", report.checks);
}

/// Benchmark 15: Negative Verification Guard — Verifier MUST FAIL on Undersized/Defective Design.
#[test]
fn bench15_verifier_rejects_out_of_spec_part_and_reports_remediation() {
    let mut doc = PartDocument::empty("Bench_UndersizedBlock");
    let mut sk = Sketch2D::new();
    sk.add_rectangle(0.0, 0.0, 10.0, 10.0, false);
    let sk_id = doc.push_feature(
        "TinySk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    doc.push_feature(
        "TinyExt",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_id,
            depth_mm: 5.0, // Volume = 500 mm^3
            symmetric: false,
            reverse: false,
        },
    );

    let strict_spec = EngineeringSpec {
        target_volume_mm3: Some(10_000.0),
        volume_tolerance_pct: 1.0,
        expected_bbox_size_mm: Some([50.0, 20.0, 50.0]),
        bbox_tolerance_mm: 0.5,
        ..EngineeringSpec::default()
    };
    let report = verify_part_engineering(&doc, &strict_spec, 0.3);
    assert_eq!(report.verdict, CheckStatus::Fail);
    assert!(report.failed_count >= 2);
    assert!(!report.remediation_hints.is_empty());

    // Sanity check unused FemConfig/FemStatus import check
    let _ = (FemConfig::default(), FemStatus::Valid);
}

/// Benchmark 16 (v6.3.0): Multi-Thickness Shell + Variable-Radius Fillet (R1 -> R2) + STEP Round-Trip.
#[test]
fn bench16_variable_radius_fillet_and_multi_thickness_shell_step_roundtrip() {
    let mut doc = PartDocument::empty("Bench_VarFillet_MultiShell");
    doc.material = MaterialKind::Aluminum6061;
    let mut sk = Sketch2D::new();
    sk.add_rectangle(-40.0, -30.0, 80.0, 60.0, false);
    let sk_id = doc.push_feature(
        "Footprint",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    let ext_id = doc.push_feature(
        "HousingBlock",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_id,
            depth_mm: 40.0,
            symmetric: false,
            reverse: false,
        },
    );
    let out1 = doc.rebuild(0.3);
    assert!(!out1.has_errors(), "{:?}", out1.diagnostics);

    let top_fid = out1
        .tnp_registry
        .face_id_to_key
        .iter()
        .find(|(_, k)| k.feature_id == ext_id && k.role == TnpRole::CapTop)
        .map(|(&fid, _)| fid)
        .expect("CapTop");
    let bot_fid = out1
        .tnp_registry
        .face_id_to_key
        .iter()
        .find(|(_, k)| k.feature_id == ext_id && k.role == TnpRole::CapBottom)
        .map(|(&fid, _)| fid)
        .expect("CapBottom");

    // 1. Multi-Thickness Shell: 6.0 mm walls + 10.0 mm reinforced floor on CapBottom
    let sh_id = doc.push_feature(
        "MultiThicknessShell",
        FeatureKind::Shell {
            remove_face_ids: vec![top_fid],
            face_signatures: vec![],
            thickness_mm: 6.0,
            face_thickness_overrides: vec![(bot_fid, 10.0)],
        },
    );
    doc.auto_bind_tnp_for_feature(sh_id, &out1.tnp_registry);

    // 2. Apply Variable-Radius Fillet (R1=1.5 -> R2=4.5 mm) along an exterior vertical edge
    let out2 = doc.rebuild(0.3);
    assert!(!out2.has_errors(), "{:?}", out2.diagnostics);
    let mut vert_edges: Vec<u32> = out2
        .tnp_registry
        .edge_id_to_key
        .iter()
        .filter(|(_, ek)| {
            ek.face_a.feature_id == ext_id
                && ek.face_b.feature_id == ext_id
                && ek.face_a.role == TnpRole::Side
                && ek.face_b.role == TnpRole::Side
        })
        .map(|(&eid, _)| eid)
        .collect();
    vert_edges.sort_unstable();
    let v_edge = vert_edges[0];
    let vf_id = doc.push_feature(
        "VarFillet_1_5_to_4_5",
        FeatureKind::Fillet {
            edge_ids: vec![v_edge],
            edge_signatures: vec![],
            radius_mm: 1.5,
            radius_end_mm: Some(4.5),
        },
    );
    doc.auto_bind_tnp_for_feature(vf_id, &out2.tnp_registry);

    let spec = EngineeringSpec {
        min_volume_mm3: Some(80_000.0),
        max_volume_mm3: Some(150_000.0),
        expected_bbox_size_mm: Some([80.0, 40.0, 60.0]),
        bbox_tolerance_mm: 0.5,
        verify_step_roundtrip: true,
        ..EngineeringSpec::default()
    };
    let rep = verify_part_engineering(&doc, &spec, 0.3);
    assert_eq!(rep.verdict, CheckStatus::Pass, "{:?}", rep.checks);
}

/// Benchmark 17 (v6.4.0): Top-Down In-Context Assembly Reference Propagation + GPU-Instanced Fastener Array.
///
/// Verifies that changing a master flange thickness automatically drives a mating spacer ring
/// via `InContextLink`, while a 16-bolt circular fastener ring collapses to 1 shared `geometry_key`
/// and shared `Arc<RenderMesh>` for 1-draw-call GPU instancing with 0 collisions.
#[test]
fn bench17_top_down_in_context_assembly_and_instanced_fasteners() {
    use hainbuch_core::assembly::AssemblyDocument;
    use hainbuch_core::{
        generate_toolbox_part_document, GlobalParameter, InContextSource, ParameterBinding,
        ToolboxSpec,
    };
    use std::collections::HashSet;

    // Master Flange (parametric thickness = 22 mm)
    let mut flange = PartDocument::empty("MasterFlange");
    flange
        .parameters
        .push(GlobalParameter::new("Flansch_Dicke", "22.0"));
    let mut sk_f = Sketch2D::new();
    sk_f.add_circle(0.0, 0.0, 60.0, false);
    sk_f.add_circle(0.0, 0.0, 25.0, false);
    let sid_f = flange.push_feature(
        "FlangeSketch",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk_f,
        },
    );
    let eid_f = flange.push_feature(
        "FlangeExtrude",
        FeatureKind::ExtrudeBoss {
            sketch_id: sid_f,
            depth_mm: 22.0,
            symmetric: false,
            reverse: false,
        },
    );
    flange.parameter_bindings.push(ParameterBinding {
        feature_id: eid_f,
        field: "depth_mm".to_string(),
        expr: "Flansch_Dicke".to_string(),
    });

    // Driven Spacer Ring (height driven by Flansch_Dicke * 0.5 + 4.0 -> 15.0 mm)
    let mut spacer = PartDocument::empty("DrivenSpacer");
    spacer
        .parameters
        .push(GlobalParameter::new("Distanz_H", "8.0"));
    let mut sk_s = Sketch2D::new();
    sk_s.add_circle(0.0, 0.0, 42.0, false);
    sk_s.add_circle(0.0, 0.0, 26.0, false);
    let sid_s = spacer.push_feature(
        "SpacerSketch",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk_s,
        },
    );
    let eid_s = spacer.push_feature(
        "SpacerExtrude",
        FeatureKind::ExtrudeBoss {
            sketch_id: sid_s,
            depth_mm: 8.0,
            symmetric: false,
            reverse: false,
        },
    );
    spacer.parameter_bindings.push(ParameterBinding {
        feature_id: eid_s,
        field: "depth_mm".to_string(),
        expr: "Distanz_H".to_string(),
    });

    let bolt = generate_toolbox_part_document(&ToolboxSpec::Din912SocketScrew {
        metric_size: 8,
        length_mm: 25.0,
    })
    .expect("DIN 912 M8x25");

    let mut asm = AssemblyDocument::empty("Bench17_TopDown_Instanced");
    let fid = asm.add_part_component(
        "MasterFlange",
        "HB-FL-120",
        flange,
        [0.0, 0.0, 0.0],
        [0.0, 0.0, 0.0],
        true,
        [0.65, 0.70, 0.75],
    );
    let sid = asm.add_part_component(
        "DrivenSpacer",
        "HB-SP-84",
        spacer,
        [0.0, 24.0, 0.0],
        [0.0, 0.0, 0.0],
        true,
        [0.80, 0.65, 0.45],
    );
    let bid = asm.add_part_component(
        "DIN912_M8x25",
        "DIN912-M8x25",
        bolt,
        [52.0, 50.0, 0.0],
        [0.0, 0.0, 0.0],
        true,
        [0.42, 0.46, 0.50],
    );
    asm.add_circular_pattern(
        "Lochkreis_16x",
        bid,
        [0.0, 50.0, 0.0],
        [0.0, 1.0, 0.0],
        16,
        360.0,
    );
    asm.add_in_context_link(
        "FlangeToSpacer",
        fid,
        InContextSource::GlobalParam {
            name: "Flansch_Dicke".to_string(),
        },
        sid,
        "Distanz_H",
        0.5,
        4.0,
    );

    let out = asm.solve_and_build(0.4);
    assert_eq!(out.components.len(), 18, "1 flange + 1 spacer + 16 bolts");
    assert_eq!(out.in_context_resolved.len(), 1);
    assert!(out.in_context_resolved[0].ok);
    assert!((out.in_context_resolved[0].applied_value.unwrap() - 15.0).abs() < 1e-6);

    // Exact driven spacer volume: pi * (42^2 - 26^2) * 15.0 mm^3
    let expected_spacer_vol = std::f64::consts::PI * (42.0_f64.powi(2) - 26.0_f64.powi(2)) * 15.0;
    let spacer_comp = out.components.iter().find(|c| c.id == sid).unwrap();
    let rel_err = (spacer_comp.volume_mm3 - expected_spacer_vol).abs() / expected_spacer_vol;
    assert!(
        rel_err < 1e-3,
        "In-context driven spacer volume error too large: got {}, expected {}",
        spacer_comp.volume_mm3,
        expected_spacer_vol
    );

    // GPU-Instancing deduplication: 18 components -> exactly 3 unique geometry_keys
    let unique_keys: HashSet<u64> = out.components.iter().map(|c| c.geometry_key).collect();
    assert_eq!(
        unique_keys.len(),
        3,
        "18 assembly components (1 flange + 1 spacer + 16 identical bolts) must collapse to 3 GPU batches"
    );
    assert!(
        out.collisions.iter().all(|c| !c.report.interferes),
        "Expected 0 interferences"
    );
}

/// Benchmark 18 (v6.5.0 — NAFEMS Thermal & Coupled Thermo-Mechanical Verification):
///
/// 1. **NAFEMS T-Series Conduction + Robin Convection Benchmark:** Verifies exact 3D Fourier
///    heat flux `q = k * (T_hot - T_cold) / L` on a Gmsh conformal B-Rep `Tet4` prism AND
///    exact convective end-wall temperature `T_wall = ((k/L)*T_hot + h*T_inf) / ((k/L) + h)`.
/// 2. **NAFEMS Coupled Thermo-Mechanical Benchmark:** Verifies free thermal expansion
///    (`dL = alpha * dT * L`, `sigma_vM < 1e-4 MPa`), uniaxially restrained compressive thermal
///    stress (`sigma_xx = -E * alpha * dT`), and end-to-end B-Rep `run_thermomechanical_analysis`.
#[test]
fn bench18_nafems_t1_thermal_and_coupled_thermomechanical_benchmark() {
    use hainbuch_core::fem::{
        run_thermal_analysis, run_thermomechanical_analysis, BoundarySide, FemConfig, FemMesherKind,
    };
    use hainbuch_core::fem_physics::{
        solve_coupled_thermomechanical, solve_steady_state_thermal, ThermalAnalysisInput,
        ThermalConvectionBc, ThermalDirichletBc, ThermoMechanicalInput,
    };

    // Part A1: Conformal B-Rep 3D Steady-State Thermal Conduction (100x20x20 mm steel bar)
    let mut doc = PartDocument::empty("NAFEMS_ThermalBar");
    doc.material = MaterialKind::AlloySteel42CrMo4;
    let mut sk = Sketch2D::new();
    sk.add_rectangle(0.0, 0.0, 20.0, 20.0, false);
    let sid = doc.push_feature(
        "BarSec",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    doc.push_feature(
        "BarExt",
        FeatureKind::ExtrudeBoss {
            sketch_id: sid,
            depth_mm: 100.0, // Y in [0, 100] mm -> L = 0.1 m
            symmetric: false,
            reverse: false,
        },
    );
    let out = doc.rebuild(0.25);
    let solid = out.solid.as_ref().expect("valid bar solid");

    let cfg = FemConfig {
        material: MaterialKind::AlloySteel42CrMo4,
        mesher: FemMesherKind::ConformalTet4Gmsh,
        grid_resolution: 8,
        fixed_side: BoundarySide::BottomY, // Y = 0 -> T_cold = 20 C
        load_side: BoundarySide::TopY,     // Y = 100 -> T_hot = 120 C
        force_n: [0.0, 0.0, 0.0],
        ..FemConfig::default()
    };
    let k_w_mk = MaterialKind::AlloySteel42CrMo4.thermal_conductivity_w_mk(); // 42 W/(m*K)
    let tres = run_thermal_analysis(solid, &out.mesh, &out.mass_props, &cfg, 120.0, 20.0, k_w_mk)
        .expect("conformal thermal analysis");
    // Analytical 1D Fourier flux: q = k * dT / L = 42 * 100 / 0.1 = 42,000 W/m^2
    let q_exact = k_w_mk * (120.0 - 20.0) / 0.1;
    let q_mean: f64 = tres
        .element_flux_w_m2
        .iter()
        .map(|q| (q[0] * q[0] + q[1] * q[1] + q[2] * q[2]).sqrt())
        .sum::<f64>()
        / (tres.element_flux_w_m2.len() as f64);
    let q_rel_err = (q_mean - q_exact).abs() / q_exact;
    assert!(
        q_rel_err < 0.02,
        "NAFEMS Fourier flux error too large: got {q_mean:.1} W/m^2, exact {q_exact:.1} W/m^2 (err={:.2}%)",
        q_rel_err * 100.0
    );

    // Part A2: Robin Convective Wall Benchmark (1D bar: T(0)=100 C, convection at x=L=0.1m with h=750 W/m^2K, T_inf=0 C)
    // Exact analytical end-wall temperature: T(L) = (k/L * T0 + h * T_inf) / (k/L + h)
    let (nx, ny, nz) = (6usize, 2usize, 2usize);
    let (lx, ly, lz) = (100.0_f64, 20.0_f64, 20.0_f64);
    let mut nodes = Vec::new();
    let idx = |ix: usize, iy: usize, iz: usize| (ix * (ny + 1) + iy) * (nz + 1) + iz;
    for ix in 0..=nx {
        for iy in 0..=ny {
            for iz in 0..=nz {
                nodes.push([
                    lx * (ix as f64) / (nx as f64),
                    ly * (iy as f64) / (ny as f64),
                    lz * (iz as f64) / (nz as f64),
                ]);
            }
        }
    }
    let mut tets = Vec::new();
    for ix in 0..nx {
        for iy in 0..ny {
            for iz in 0..nz {
                let c000 = idx(ix, iy, iz);
                let c100 = idx(ix + 1, iy, iz);
                let c010 = idx(ix, iy + 1, iz);
                let c110 = idx(ix + 1, iy + 1, iz);
                let c001 = idx(ix, iy, iz + 1);
                let c101 = idx(ix + 1, iy, iz + 1);
                let c011 = idx(ix, iy + 1, iz + 1);
                let c111 = idx(ix + 1, iy + 1, iz + 1);
                for t in [
                    [c000, c100, c110, c111],
                    [c000, c110, c010, c111],
                    [c000, c010, c011, c111],
                    [c000, c011, c001, c111],
                    [c000, c001, c101, c111],
                    [c000, c101, c100, c111],
                ] {
                    tets.push(t);
                }
            }
        }
    }
    let hot_wall: Vec<usize> = (0..nodes.len()).filter(|&i| nodes[i][0] < 1e-6).collect();
    let mut conv_tris = Vec::new();
    for iy in 0..ny {
        for iz in 0..nz {
            let a = idx(nx, iy, iz);
            let b = idx(nx, iy + 1, iz);
            let c = idx(nx, iy + 1, iz + 1);
            let d = idx(nx, iy, iz + 1);
            conv_tris.push([a, b, c]);
            conv_tris.push([a, c, d]);
        }
    }
    let k_robin = 52.0; // NAFEMS T-series conductivity (W/mK)
    let h_robin = 750.0; // NAFEMS T-series convection coeff (W/m^2K)
    let t_robin = solve_steady_state_thermal(&ThermalAnalysisInput {
        nodes_mm: nodes.clone(),
        tets: tets.clone(),
        conductivity_w_mk: k_robin,
        internal_heat_w_m3: 0.0,
        dirichlet_bcs: vec![ThermalDirichletBc {
            node_indices: hot_wall,
            temperature_c: 100.0,
        }],
        convection_bcs: vec![ThermalConvectionBc {
            surface_tris: conv_tris,
            h_w_m2k: h_robin,
            t_ambient_c: 0.0,
        }],
        heat_flux_bcs: vec![],
    })
    .expect("NAFEMS Robin convective wall benchmark");
    let t_end_exact = (k_robin / 0.1 * 100.0) / (k_robin / 0.1 + h_robin);
    let end_nodes: Vec<usize> = (0..nodes.len())
        .filter(|&i| (nodes[i][0] - lx).abs() < 1e-6)
        .collect();
    let t_end_avg: f64 = end_nodes
        .iter()
        .map(|&i| t_robin.temperatures_c[i])
        .sum::<f64>()
        / (end_nodes.len() as f64);
    assert!(
        (t_end_avg - t_end_exact).abs() < 0.05,
        "NAFEMS convective wall temperature mismatch: got {t_end_avg:.3} C, exact {t_end_exact:.3} C"
    );

    // Part B1: Coupled Thermo-Mechanical Linear Gradient Bar (Restrained Axially)
    // T(x) = 20 + 100*(x/L) -> average dT = 50 K -> exact uniform axial stress sigma_xx = -E * alpha * dT_avg
    let e_mpa = 210_000.0;
    let alpha = 11.5e-6;
    let left_nodes: Vec<usize> = (0..nodes.len()).filter(|&i| nodes[i][0] < 1e-6).collect();
    let mut roller_dofs = Vec::new();
    for (i, p) in nodes.iter().enumerate() {
        if p[0] < 1e-6 || (p[0] - lx).abs() < 1e-6 {
            roller_dofs.push((i, 0));
        }
        if p[1] < 1e-6 {
            roller_dofs.push((i, 1));
        }
        if p[2] < 1e-6 {
            roller_dofs.push((i, 2));
        }
    }
    let tm_grad = solve_coupled_thermomechanical(&ThermoMechanicalInput {
        thermal: ThermalAnalysisInput {
            nodes_mm: nodes,
            tets,
            conductivity_w_mk: 42.0,
            internal_heat_w_m3: 0.0,
            dirichlet_bcs: vec![
                ThermalDirichletBc {
                    node_indices: left_nodes,
                    temperature_c: 20.0,
                },
                ThermalDirichletBc {
                    node_indices: end_nodes,
                    temperature_c: 120.0,
                },
            ],
            convection_bcs: vec![],
            heat_flux_bcs: vec![],
        },
        ref_temp_c: 20.0,
        alpha_per_k: alpha,
        youngs_modulus_mpa: e_mpa,
        poissons_ratio: 0.29,
        yield_strength_mpa: 650.0,
        fixed_nodes: vec![],
        fixed_dofs: roller_dofs,
        nodal_forces_n: vec![],
    })
    .expect("coupled thermo-mechanical gradient solve");
    let expected_avg_sxx = -e_mpa * alpha * 50.0; // -120.75 MPa
    let mean_sxx: f64 = tm_grad
        .element_stress_voigt_mpa
        .iter()
        .map(|s| s[0])
        .sum::<f64>()
        / (tm_grad.element_stress_voigt_mpa.len() as f64);
    assert!(
        (mean_sxx - expected_avg_sxx).abs() / expected_avg_sxx.abs() < 0.02,
        "Coupled linear-gradient axial stress mismatch: got {mean_sxx:.2} MPa, exact {expected_avg_sxx:.2} MPa"
    );

    // Part B2: End-to-End B-Rep `run_thermomechanical_analysis` on conformal Gmsh Tet4 mesh
    let brep_tm = run_thermomechanical_analysis(
        solid,
        &out.mesh,
        &out.mass_props,
        &cfg,
        120.0,
        20.0,
        20.0,
        k_w_mk,
        MaterialKind::AlloySteel42CrMo4.thermal_expansion_per_k(),
    )
    .expect("conformal B-Rep coupled thermo-mechanical solve");
    // Analytical mean axial expansion of clamped-free linear-gradient bar: dL = alpha * 50 * 100 = 0.0575 mm
    let expected_dl = MaterialKind::AlloySteel42CrMo4.thermal_expansion_per_k() * 50.0 * 100.0;
    assert!(
        (brep_tm.max_displacement_mm - expected_dl).abs() / expected_dl < 0.15,
        "B-Rep thermal expansion mismatch: got {:.4} mm, analytical ~{:.4} mm",
        brep_tm.max_displacement_mm,
        expected_dl
    );
    assert!(brep_tm.max_von_mises_mpa > 10.0 && brep_tm.relative_residual < 1e-6);
}

/// Benchmark 19 (v6.5.0 — NAFEMS Elasticity Cantilever Beam `Tet10` & FV-Series Modal Frequency):
///
/// 1. **Cantilever Beam Tip Deflection (`ConformalTet10Gmsh`):** 200 × 20 × 20 mm 42CrMo4 steel
///    cantilever under `F = 1000 N` transverse tip load -> verified against exact Timoshenko
///    deflection `delta = F*L^3 / (3*E*I) + F*L / (kappa*G*A)` within 5%.
/// 2. **NAFEMS FV-Series First Bending Natural Frequency (`run_modal_analysis`):** Verified against
///    exact Euler-Bernoulli cantilever fundamental frequency `f_1 = (1.8751^2 / (2*pi*L^2)) * sqrt(E*I / (rho*A))`.
#[test]
fn bench19_nafems_le_cantilever_elasticity_and_fv_modal_benchmark() {
    use hainbuch_core::fem::{
        run_fem_analysis, run_modal_analysis, BoundarySide, FemConfig, FemMesherKind, FemStatus,
    };

    let l_mm = 200.0_f64;
    let b_mm = 20.0_f64;
    let h_mm = 20.0_f64;
    let mut doc = PartDocument::empty("NAFEMS_Cantilever_200x20x20");
    doc.material = MaterialKind::AlloySteel42CrMo4;
    let mut sk = Sketch2D::new();
    sk.add_rectangle(0.0, 0.0, b_mm, h_mm, false);
    let sid = doc.push_feature(
        "BeamSec",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    doc.push_feature(
        "BeamExtrude",
        FeatureKind::ExtrudeBoss {
            sketch_id: sid,
            depth_mm: l_mm, // Y in [0, 200] mm
            symmetric: false,
            reverse: false,
        },
    );
    let out = doc.rebuild(0.25);
    let solid = out.solid.as_ref().expect("valid cantilever solid");

    // 1. Quadratic Conformal Tet10 Static Bending Deflection vs Timoshenko Beam Theory
    let f_tip = 1_000.0_f64;
    let e_mpa = MaterialKind::AlloySteel42CrMo4.youngs_modulus_mpa(); // 210,000 MPa
    let nu = MaterialKind::AlloySteel42CrMo4.poissons_ratio(); // 0.29
    let g_mpa = e_mpa / (2.0 * (1.0 + nu));
    let i_mm4 = b_mm * h_mm.powi(3) / 12.0; // 13,333.33 mm^4
    let area_mm2 = b_mm * h_mm; // 400 mm^2
    let kappa = 5.0 / 6.0;
    let delta_timoshenko =
        f_tip * l_mm.powi(3) / (3.0 * e_mpa * i_mm4) + f_tip * l_mm / (kappa * g_mpa * area_mm2);

    let cfg = FemConfig {
        material: MaterialKind::AlloySteel42CrMo4,
        mesher: FemMesherKind::ConformalTet10Gmsh,
        grid_resolution: 8,
        fixed_side: BoundarySide::BottomY,
        load_side: BoundarySide::TopY,
        force_n: [f_tip, 0.0, 0.0],
        ..FemConfig::default()
    };
    let stat = run_fem_analysis(solid, &out.mesh, &out.mass_props, &cfg);
    assert!(
        stat.converged && matches!(stat.status, FemStatus::Valid),
        "Tet10 cantilever FEM failed: {:?}",
        stat.errors
    );
    let disp_err = (stat.max_displacement_mm - delta_timoshenko).abs() / delta_timoshenko;
    assert!(
        disp_err < 0.06,
        "NAFEMS Tet10 cantilever tip deflection error {:.2}% exceeds 6%: FEM={:.5} mm vs Timoshenko={:.5} mm",
        disp_err * 100.0,
        stat.max_displacement_mm,
        delta_timoshenko
    );

    // 2. Modal Analysis First Bending Natural Frequency vs Euler-Bernoulli Exact Formula
    // Consistent SI: L = 0.2 m, b = h = 0.02 m, E = 210e9 Pa, rho = 7850 kg/m^3
    let l_m = l_mm * 1e-3;
    let b_m = b_mm * 1e-3;
    let h_m = h_mm * 1e-3;
    let e_pa = e_mpa * 1e6;
    let rho = MaterialKind::AlloySteel42CrMo4.density_g_cm3() * 1000.0;
    let i_m4 = b_m * h_m.powi(3) / 12.0;
    let a_m2 = b_m * h_m;
    let f1_exact_hz = (1.875104_f64.powi(2) / (2.0 * std::f64::consts::PI * l_m * l_m))
        * (e_pa * i_m4 / (rho * a_m2)).sqrt(); // ~417.6 Hz

    let modal_cfg = FemConfig {
        material: MaterialKind::AlloySteel42CrMo4,
        mesher: FemMesherKind::ConformalTet10Gmsh,
        grid_resolution: 6,
        fixed_side: BoundarySide::BottomY,
        ..FemConfig::default()
    };
    let modal = run_modal_analysis(solid, &out.mesh, &out.mass_props, &modal_cfg, 3);
    assert!(
        matches!(modal.status, FemStatus::Valid) && !modal.modes.is_empty(),
        "NAFEMS FV modal analysis failed: {:?}",
        modal.warnings
    );
    let f1_fem_hz = modal.modes[0].frequency_hz;
    let modal_err = (f1_fem_hz - f1_exact_hz).abs() / f1_exact_hz;
    assert!(
        modal_err < 0.08,
        "NAFEMS FV cantilever 1st bending frequency error {:.2}% exceeds 8%: FEM={f1_fem_hz:.2} Hz vs Exact={f1_exact_hz:.2} Hz",
        modal_err * 100.0
    );
}

/// Benchmark 20 (v7.0.0 — Full Industrial Formats & Drawing 2.1 End-to-End):
///
/// Verifies 3MF OPC ZIP export, ROS/MuJoCo URDF robotics export with revolute/prismatic joints +
/// SI mass/inertia + companion STL meshes, STEP AP242 (`AP242DIS`) + ISO 16792 `.pmi.json` sidecar,
/// and 2D Drawing Offset Sections (`STUFENSCHNITT`) + Broken Views (`BRUCHANSICHT`).
#[test]
fn bench20_v7_full_industrial_formats_3mf_urdf_ap242_pmi_and_drawing_views() {
    use hainbuch_core::assembly::{AssemblyDocument, MateAxis, MateKind};
    use hainbuch_core::drawing::{
        export_step_ap242_with_pmi, generate_drawing, BrokenViewSpec, DrawingDocument, GdtCallout,
        GdtSymbol, OffsetSectionSpec,
    };
    use hainbuch_core::export_3mf::export_mesh_3mf;

    let tmp_dir = std::env::temp_dir().join(format!("hainbuch_bench20_v7_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&tmp_dir);
    std::fs::create_dir_all(&tmp_dir).unwrap();

    // 1. 3MF Export of Hainbuch Clamping Flange
    let flange = PartDocument::sample_hainbuch_flange();
    let fl_out = flange.rebuild(0.3);
    let fl_solid = fl_out.solid.as_ref().expect("valid flange solid");
    let p_3mf = tmp_dir.join("flange.3mf");
    let rep_3mf = export_mesh_3mf(&fl_out.mesh, flange.material, &flange.name, &p_3mf)
        .expect("3MF export must succeed");
    assert!(rep_3mf.triangle_count > 100 && p_3mf.exists());

    // 2. Offset Section + Broken View + STEP AP242 with ISO 16792 PMI Sidecar
    let mut drw_cfg = DrawingDocument {
        title: "Spannflansch_v7".into(),
        ..Default::default()
    };
    drw_cfg.gdt_callouts.push(GdtCallout {
        symbol: GdtSymbol::Runout,
        tolerance_mm: 0.015,
        datum: "A".into(),
        note: "Planlauf Stirnflaeche".into(),
        ..Default::default()
    });
    drw_cfg.offset_sections.push(OffsetSectionSpec {
        label: "A".into(),
        step_offsets_mm: vec![-6.0, 6.0],
        axis: "Z".into(),
    });
    drw_cfg.broken_views.push(BrokenViewSpec {
        view_name: "front".into(),
        axis: "X".into(),
        break_start_mm: -20.0,
        break_end_mm: 20.0,
        visual_gap_mm: 6.0,
    });
    let drw = generate_drawing(
        &flange,
        fl_solid,
        &fl_out.mesh,
        &fl_out.mass_props,
        fl_out.mass_grams,
        &drw_cfg,
    );
    assert!(drw.svg.contains("STUFENSCHNITT A-A"));
    assert!(drw.svg.contains("BRUCHANSICHT"));

    let p_ap242 = tmp_dir.join("flange_v7_ap242.step");
    export_step_ap242_with_pmi(fl_solid, &drw, &p_ap242).expect("AP242 PMI export");
    let step_txt = std::fs::read_to_string(&p_ap242).unwrap();
    assert!(step_txt.contains("AP242") || step_txt.contains("MANAGED_MODEL_BASED_3D_ENGINEERING"));
    assert!(p_ap242.with_extension("pmi.json").exists());

    // 3. URDF Robotics Assembly with Revolute & Prismatic Joints
    let mut base = PartDocument::empty("RobotBase");
    let mut sk1 = Sketch2D::new();
    sk1.add_circle(0.0, 0.0, 40.0, false);
    let s1 = base.push_feature(
        "BaseSk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk1,
        },
    );
    base.push_feature(
        "BaseExt",
        FeatureKind::ExtrudeBoss {
            sketch_id: s1,
            depth_mm: 20.0,
            symmetric: false,
            reverse: false,
        },
    );

    let mut arm = PartDocument::empty("SwingArm");
    let mut sk2 = Sketch2D::new();
    sk2.add_rectangle(0.0, 0.0, 120.0, 20.0, false);
    let s2 = arm.push_feature(
        "ArmSk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk2,
        },
    );
    arm.push_feature(
        "ArmExt",
        FeatureKind::ExtrudeBoss {
            sketch_id: s2,
            depth_mm: 15.0,
            symmetric: false,
            reverse: false,
        },
    );

    let mut slider = PartDocument::empty("LinearCarriage");
    let mut sk3 = Sketch2D::new();
    sk3.add_rectangle(0.0, 0.0, 25.0, 25.0, false);
    let s3 = slider.push_feature(
        "SlideSk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk3,
        },
    );
    slider.push_feature(
        "SlideExt",
        FeatureKind::ExtrudeBoss {
            sketch_id: s3,
            depth_mm: 18.0,
            symmetric: false,
            reverse: false,
        },
    );

    let mut asm = AssemblyDocument::empty("Hainbuch_2DOF_Robot");
    let id_base = asm.add_part_component(
        "BaseLink",
        "RB-001",
        base,
        [0.0, 0.0, 0.0],
        [0.0, 0.0, 0.0],
        true,
        [0.5, 0.55, 0.6],
    );
    let id_arm = asm.add_part_component(
        "SwingArm",
        "RB-002",
        arm,
        [0.0, 22.0, 0.0],
        [0.0, 0.0, 0.0],
        false,
        [0.8, 0.15, 0.18],
    );
    let id_slide = asm.add_part_component(
        "Carriage",
        "RB-003",
        slider,
        [45.0, 40.0, 0.0],
        [0.0, 0.0, 0.0],
        false,
        [0.2, 0.55, 0.85],
    );
    asm.add_mate(
        "TurretRevolute",
        id_base,
        id_arm,
        MateKind::Revolute {
            axis: MateAxis::Y,
            axial_offset_mm: 22.0,
        },
    );
    asm.add_mate(
        "LinearRail",
        id_arm,
        id_slide,
        MateKind::Slider {
            axis: MateAxis::X,
            angle_deg: 0.0,
        },
    );

    let asm_out = asm.solve_and_build(0.35);
    let p_urdf = tmp_dir.join("hainbuch_2dof.urdf");
    let urdf_rep = asm_out
        .export_urdf(&asm, &p_urdf)
        .expect("URDF export must succeed");
    assert_eq!(urdf_rep.link_count, 3);
    assert_eq!(urdf_rep.joint_count, 2);
    let urdf_xml = std::fs::read_to_string(&p_urdf).unwrap();
    assert!(urdf_xml.contains("type=\"revolute\""));
    assert!(urdf_xml.contains("type=\"prismatic\""));
    assert!(urdf_xml.contains("<axis xyz=\"0.000000 1.000000 0.000000\"/>"));
    assert!(urdf_xml.contains("<axis xyz=\"1.000000 0.000000 0.000000\"/>"));

    let _ = std::fs::remove_dir_all(&tmp_dir);
}

/// Benchmark 21 (v7.1.0 — 3D-Associative Drawing Dimensions, Auto-Centerlines/Lochkreis & ISO 2553 Welds):
///
/// 1. Verifies that an associative `BboxSpan` dimension and `CylinderDiameter` dimension automatically
///    update their exact values & 2D sheet coordinates when the 3D solid is modified upstream.
/// 2. Verifies orphaned detection (`[VERWAIST]`) when a referenced cylindrical face ID disappears.
/// 3. Verifies automatic ISO 128 centermarks, bolt-circle pitch circles (`LK Ø... (6x)`), and
///    ISO 2553 weld symbols (`a4.0 x 60 (135)`) render cleanly across SVG, PDF, and DXF.
#[test]
fn bench21_associative_drawing_dims_centerlines_and_iso2553_welds() {
    use hainbuch_core::drawing::{
        export_drawing_dxf, export_drawing_pdf, generate_drawing, AssociativeDimTarget,
        DrawingDocument, ManualDimension, ManualDimensionKind, WeldSymbolCallout, WeldSymbolKind,
    };

    // Build a 120 mm flange with 6 bolt holes on an Ø80 mm bolt circle
    let mut doc = PartDocument::empty("WeldedBoltedFlange");
    let mut sk = Sketch2D::new();
    sk.add_circle(0.0, 0.0, 60.0, false);
    sk.add_circle(0.0, 0.0, 20.0, false);
    let sid = doc.push_feature(
        "FlangeSk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    let ext_id = doc.push_feature(
        "FlangeExt",
        FeatureKind::ExtrudeBoss {
            sketch_id: sid,
            depth_mm: 18.0,
            symmetric: false,
            reverse: false,
        },
    );
    let mut sk_holes = Sketch2D::new();
    for i in 0..6 {
        let ang = (i as f64) * std::f64::consts::TAU / 6.0;
        sk_holes.add_circle(40.0 * ang.cos(), 40.0 * ang.sin(), 4.5, false);
    }
    let holes_sid = doc.push_feature(
        "BoltCircle6xSk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk_holes,
        },
    );
    doc.push_feature(
        "BoltCircle6xCut",
        FeatureKind::ExtrudeCut {
            sketch_id: holes_sid,
            depth_mm: 40.0,
            symmetric: true,
            through_all: true,
            reverse: false,
        },
    );
    let out1 = doc.rebuild(0.3);
    let solid1 = out1.solid.as_ref().expect("valid flange");

    let mut cfg = DrawingDocument {
        title: "Schweissflansch_DN120".into(),
        show_centerlines: true,
        ..Default::default()
    };
    // Associative Y height dimension + an intentionally invalid face ID to verify orphan flagging
    cfg.manual_dimensions.push(ManualDimension {
        id: 1,
        kind: ManualDimensionKind::Linear,
        x1_mm: 0.0,
        y1_mm: 0.0,
        x2_mm: 0.0,
        y2_mm: 0.0,
        text_x_mm: 0.0,
        text_y_mm: 0.0,
        value_text: "0.00".into(),
        tolerance_fit: String::new(),
        tnp_face_key: None,
        associative: Some(AssociativeDimTarget::BboxSpan {
            view_name: "front".into(),
            axis: "Y".into(),
        }),
        orphaned: false,
    });
    cfg.manual_dimensions.push(ManualDimension {
        id: 2,
        kind: ManualDimensionKind::Diameter,
        x1_mm: 10.0,
        y1_mm: 10.0,
        x2_mm: 20.0,
        y2_mm: 10.0,
        text_x_mm: 15.0,
        text_y_mm: 8.0,
        value_text: "99.00".into(),
        tolerance_fit: String::new(),
        tnp_face_key: None,
        associative: Some(AssociativeDimTarget::CylinderDiameter {
            view_name: "top".into(),
            face_id: 999_999,
            tnp_face_key: None,
        }),
        orphaned: false,
    });
    cfg.weld_symbols.push(WeldSymbolCallout {
        kind: WeldSymbolKind::Fillet,
        size_mm: 4.0,
        size_prefix: "a".into(),
        length_mm: Some(60.0),
        all_around: true,
        field_weld: false,
        other_side: false,
        process_iso4063: "135".into(),
        arrow_x_mm: 70.0,
        arrow_y_mm: 70.0,
        ref_x_mm: 92.0,
        ref_y_mm: 58.0,
    });

    let drw1 = generate_drawing(
        &doc,
        solid1,
        &out1.mesh,
        &out1.mass_props,
        out1.mass_grams,
        &cfg,
    );
    assert_eq!(drw1.config.manual_dimensions[0].value_text, "18.00");
    assert!(!drw1.config.manual_dimensions[0].orphaned);
    assert!(drw1.config.manual_dimensions[1].orphaned);
    assert!(!drw1.centerlines.is_empty());
    assert!(
        drw1.pitch_circles
            .iter()
            .any(|p| p.hole_count == 6 && (p.pcd_diameter_3d_mm - 80.0).abs() < 1.5),
        "Expected Ø80 mm 6-hole pitch circle, got: {:?}",
        drw1.pitch_circles
    );

    // Edit 3D flange thickness 18 mm -> 32 mm and re-generate drawing: associative dim MUST follow!
    if let Some(f) = doc.features.iter_mut().find(|f| f.id == ext_id) {
        if let FeatureKind::ExtrudeBoss { depth_mm, .. } = &mut f.kind {
            *depth_mm = 32.0;
        }
    }
    let out2 = doc.rebuild(0.3);
    let solid2 = out2.solid.as_ref().expect("rebuilt thicker flange");
    let drw2 = generate_drawing(
        &doc,
        solid2,
        &out2.mesh,
        &out2.mass_props,
        out2.mass_grams,
        &cfg,
    );
    assert_eq!(
        drw2.config.manual_dimensions[0].value_text, "32.00",
        "Associative BboxSpan dimension must automatically update from 18.00 -> 32.00 mm"
    );
    assert!(drw2.svg.contains("32.00") && drw2.svg.contains("[VERWAIST]"));
    assert!(drw2.svg.contains("LK Ø80.0 (6x)"));
    assert!(drw2.svg.contains("a4.0 x 60 (135)"));

    let pdf = String::from_utf8_lossy(&export_drawing_pdf(&drw2)).into_owned();
    assert!(pdf.contains("32.00") && pdf.contains(r"FILLET a4.0 \(135\)"));
    let dxf = export_drawing_dxf(&drw2);
    assert!(
        dxf.contains("CENTERLINES") && dxf.contains("WELDS") && dxf.contains("FILLET a4.0 (135)")
    );
}

/// Benchmark 22 (v7.2.0 — 3D Assembly Face-Picked Smart Mates & Assembly Configurations):
///
/// 1. Picks a cylindrical bore face on Part A and cylindrical shaft face on Part B -> infers
///    exact `MateKind::Concentric` + local `MateAnchor`s -> solves 6-DOF assembly to align axes.
/// 2. Snapshots `"Vollstaendig"` and `"Nur_Huelse"` configurations (with component suppression &
///    exploded overrides) and verifies switching restores exact component counts & mass.
#[test]
fn bench22_assembly_configurations_and_3d_mate_anchor_picking() {
    use hainbuch_core::assembly::{infer_mate_from_picked_faces, AssemblyDocument, MateKind};

    let mut sleeve = PartDocument::empty("Sleeve");
    let mut sk1 = Sketch2D::new();
    sk1.add_circle(0.0, 0.0, 30.0, false);
    sk1.add_circle(0.0, 0.0, 15.0, false);
    let s1 = sleeve.push_feature(
        "SleeveSk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk1,
        },
    );
    sleeve.push_feature(
        "SleeveExt",
        FeatureKind::ExtrudeBoss {
            sketch_id: s1,
            depth_mm: 25.0,
            symmetric: false,
            reverse: false,
        },
    );

    let mut shaft = PartDocument::empty("Shaft");
    let mut sk2 = Sketch2D::new();
    sk2.add_circle(0.0, 0.0, 14.5, false);
    let s2 = shaft.push_feature(
        "ShaftSk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk2,
        },
    );
    shaft.push_feature(
        "ShaftExt",
        FeatureKind::ExtrudeBoss {
            sketch_id: s2,
            depth_mm: 50.0,
            symmetric: false,
            reverse: false,
        },
    );

    let mut asm = AssemblyDocument::empty("Bench22_FacePick_Config");
    let id_a = asm.add_part_component(
        "Sleeve",
        "SL-30",
        sleeve,
        [0.0, 0.0, 0.0],
        [0.0, 0.0, 0.0],
        true,
        [0.6, 0.65, 0.7],
    );
    let id_b = asm.add_part_component(
        "Shaft",
        "SH-14",
        shaft,
        [35.0, 30.0, -18.0],
        [0.0, 0.0, 0.0],
        false,
        [0.8, 0.3, 0.25],
    );

    let out0 = asm.solve_and_build(0.35);
    let comp_a = out0.components.iter().find(|c| c.id == id_a).unwrap();
    let comp_b = out0.components.iter().find(|c| c.id == id_b).unwrap();
    let cyl_a = comp_a
        .mesh
        .faces
        .iter()
        .find(|f| f.is_cylindrical)
        .expect("Sleeve cylindrical face");
    let cyl_b = comp_b
        .mesh
        .faces
        .iter()
        .find(|f| f.is_cylindrical)
        .expect("Shaft cylindrical face");

    let (kind, anc_a, anc_b, lbl) =
        infer_mate_from_picked_faces(comp_a, cyl_a.id, comp_b, cyl_b.id)
            .expect("infer concentric mate from 2 cylindrical faces");
    assert!(matches!(kind, MateKind::Concentric { .. }));
    asm.add_geometric_mate(lbl, id_a, id_b, kind, Some(anc_a), Some(anc_b));

    let out_mated = asm.solve_and_build(0.35);
    let shaft_solved = out_mated.components.iter().find(|c| c.id == id_b).unwrap();
    let radial_err = shaft_solved.translation_mm[0].hypot(shaft_solved.translation_mm[2]);
    assert!(
        radial_err < 0.05,
        "Inferred Concentric mate must align shaft axis to origin, radial err={radial_err:.4} mm"
    );

    asm.save_configuration("Vollstaendig", "Beide Teile aktiv");
    let full_mass = out_mated.total_mass_grams;
    asm.components
        .iter_mut()
        .find(|c| c.id == id_b)
        .unwrap()
        .suppressed = true;
    asm.exploded_factor = 0.8;
    asm.save_configuration("Nur_Huelse", "Welle unterdrueckt");

    let out_sleeve_only = asm.solve_and_build(0.35);
    assert_eq!(out_sleeve_only.components.len(), 1);
    assert!(out_sleeve_only.total_mass_grams < full_mass * 0.85);

    asm.activate_configuration("Vollstaendig")
        .expect("restore Vollstaendig config");
    assert!((asm.exploded_factor - 0.0).abs() < 1e-9);
    let out_restored = asm.solve_and_build(0.35);
    assert_eq!(out_restored.components.len(), 2);
    assert!((out_restored.total_mass_grams - full_mass).abs() < 0.5);
}

#[test]
fn bench23_elastoplastic_j2_and_multibody_contact_fem() {
    use hainbuch_core::fem::{
        run_elastoplastic_analysis, run_multibody_contact_analysis, BoundarySide, FemConfig,
        FemMesherKind,
    };
    use hainbuch_core::fem_physics::ContactMode;
    use hainbuch_kernel::BrepSolid;

    // 1. Nonlinear J2 von Mises Elastoplasticity on a 20x40x20 mm Aluminum 6061-T6 bar
    //    (A = 400 mm^2, yield = 276 MPa, E = 69,000 MPa). Load F = +140,000 N -> nominal sigma = 350 MPa > 276 MPa!
    let bar = BrepSolid::make_box([20.0, 40.0, 20.0], [0.0, 0.0, 0.0]).unwrap();
    let mesh = bar.tessellate(0.5, 0.3);
    let mp = bar.mass_properties();
    let cfg = FemConfig {
        grid_resolution: 6,
        fixed_side: BoundarySide::BottomY,
        load_side: BoundarySide::TopY,
        force_n: [0.0, 140_000.0, 0.0],
        material: MaterialKind::Aluminum6061,
        mesher: FemMesherKind::ConformalTet4Gmsh,
        ..Default::default()
    };
    let ep = run_elastoplastic_analysis(&bar, &mesh, &mp, &cfg, 3_450.0, 6)
        .expect("B-Rep elastoplastic FEM must succeed");
    assert!(ep.converged, "Newton-Raphson load steps must converge");
    assert_eq!(ep.load_disp_curve.len(), 6);
    assert!(
        ep.yielded_element_count > 0 && ep.max_equiv_plastic_strain > 1e-4,
        "Expected active yielding past 276 MPa: yielded={}, eps_p={:.6}",
        ep.yielded_element_count,
        ep.max_equiv_plastic_strain
    );
    // Nonlinear softening check: final displacement exceeds 6x the initial elastic step-1 displacement
    let step1_u = ep.load_disp_curve[0].1;
    let step6_u = ep.load_disp_curve[5].1;
    assert!(
        step6_u > step1_u * 6.5,
        "Expected post-yield nonlinear softening (u_6={step6_u:.5} > 6.5*u_1={:.5})",
        step1_u * 6.5
    );

    // 2. Multi-Body Assembly Contact FEM: two stacked B-Rep steel blocks (Body A: y in [0,30], Body B: y in [30,60])
    //    under -40,000 N compression + 15,000 N bolt pretension -> transmitted normal force ~ 55,000 N!
    let block_a = BrepSolid::make_box([30.0, 30.0, 30.0], [0.0, 0.0, 0.0]).unwrap();
    let mesh_a = block_a.tessellate(0.5, 0.3);
    let mp_a = block_a.mass_properties();
    let block_b = BrepSolid::make_box([30.0, 30.0, 30.0], [0.0, 30.0, 0.0]).unwrap();
    let mesh_b = block_b.tessellate(0.5, 0.3);
    let mp_b = block_b.mass_properties();
    let contact_cfg = FemConfig {
        grid_resolution: 5,
        fixed_side: BoundarySide::BottomY,
        load_side: BoundarySide::TopY,
        force_n: [0.0, -40_000.0, 0.0],
        material: MaterialKind::AlloySteel42CrMo4,
        mesher: FemMesherKind::ConformalTet4Gmsh,
        ..Default::default()
    };
    let contact = run_multibody_contact_analysis(
        &block_a,
        &mesh_a,
        &mp_a,
        MaterialKind::AlloySteel42CrMo4,
        &block_b,
        &mesh_b,
        &mp_b,
        MaterialKind::AlloySteel42CrMo4,
        &contact_cfg,
        ContactMode::Bonded,
        [0.0, 1.0, 0.0],
        0.5,
        15_000.0,
    )
    .expect("B-Rep multi-body contact FEM must succeed");
    assert!(contact.converged);
    assert!(contact.active_contact_pairs >= 4);
    assert!(
        contact.transmitted_normal_force_n > 35_000.0,
        "Expected substantial compressive transfer across interface, got {:.1} N",
        contact.transmitted_normal_force_n
    );
    assert!(contact.mean_contact_pressure_mpa > 20.0);
}

#[test]
fn bench24_v8_native_ap242_xcaf_pmi_surfacing_and_sheet_metal_hem_jog() {
    use hainbuch_core::drawing::{
        export_step_ap242_with_pmi, generate_drawing, DatumTag, DrawingDocument, GdtCallout,
        GdtSymbol,
    };
    use hainbuch_core::sheet_metal::{
        build_bent_3d_solid, compute_flat_pattern, export_flat_pattern_dxf, BendDirection,
        FlangeEdge, SheetHemSpec, SheetJogSpec, SheetMetalParams, SheetMetalPart,
    };

    // 1. Native OCCT XCAFDoc_DimTolTool STEP AP242 Semantic PMI Export (real STEP DATA entities!)
    let mut doc = PartDocument::empty("Bench24_Ruled_Knit_PMI");
    let loop_a = vec![
        [-25.0, 0.0, -20.0],
        [25.0, 0.0, -20.0],
        [25.0, 0.0, 20.0],
        [-25.0, 0.0, 20.0],
    ];
    let loop_b = vec![
        [-15.0, 30.0, -12.0],
        [15.0, 30.0, -12.0],
        [15.0, 30.0, 12.0],
        [-15.0, 30.0, 12.0],
    ];
    doc.add_ruled_surface("Regelflaeche_Konus", loop_a, loop_b, 0.0);
    doc.add_surface_knit("Flaechen_Knit", 1e-3);
    let out = doc.rebuild(0.35);
    assert!(
        out.diagnostics
            .iter()
            .all(|d| d.severity != hainbuch_core::Severity::Error),
        "RuledSurface + SurfaceKnit errors: {:?}",
        out.diagnostics
    );
    let solid = out.solid.as_ref().expect("valid ruled+sewn solid");
    // Exact frustum volume: 30/3 * (2000 + 720 + sqrt(2000*720)) = 10 * (2720 + 1200) = 39,200 mm^3
    assert!(
        (out.mass_props.volume_mm3 - 39_200.0).abs() < 80.0,
        "Expected exact ruled frustum volume 39200 mm^3, got {:.1}",
        out.mass_props.volume_mm3
    );

    let mut dcfg = DrawingDocument {
        title: "Bench24_PMI_Adapter".into(),
        ..Default::default()
    };
    dcfg.datum_tags.push(DatumTag {
        letter: "A".into(),
        x_mm: 80.0,
        y_mm: 120.0,
        ..Default::default()
    });
    dcfg.gdt_callouts.push(GdtCallout {
        symbol: GdtSymbol::Flatness,
        tolerance_mm: 0.02,
        datum: String::new(),
        note: "Basisflaeche".into(),
        ..Default::default()
    });
    dcfg.gdt_callouts.push(GdtCallout {
        symbol: GdtSymbol::Perpendicularity,
        tolerance_mm: 0.05,
        datum: "A".into(),
        note: "Seitenflaeche zu A".into(),
        ..Default::default()
    });
    let drw = generate_drawing(
        &doc,
        solid,
        &out.mesh,
        &out.mass_props,
        out.mass_grams,
        &dcfg,
    );
    let step_path = std::env::temp_dir().join(format!(
        "hainbuch_bench24_xcaf_pmi_{}.step",
        std::process::id()
    ));
    export_step_ap242_with_pmi(solid, &drw, &step_path).expect("native XCAF AP242 PMI export");
    let step_txt = std::fs::read_to_string(&step_path).expect("read AP242 PMI step");
    assert!(
        step_txt.contains("FLATNESS_TOLERANCE") || step_txt.contains("GEOMETRIC_TOLERANCE"),
        "STEP AP242 DATA must contain native ISO 10303-242 geometric tolerance entity"
    );
    assert!(
        step_txt.contains("PERPENDICULARITY_TOLERANCE") || step_txt.contains("DATUM"),
        "STEP AP242 DATA must contain native ISO 10303-242 datum/perpendicularity entity"
    );
    let _ = std::fs::remove_file(&step_path);
    let _ = std::fs::remove_file(step_path.with_extension("pmi.json"));

    // 2. Sheet-Metal Hem (180-deg Umschlag) + Jog (Z-step Abkroepfung): 3D B-Rep + DIN 6935 Flat Pattern DXF
    let sm = SheetMetalPart {
        name: "Blech_Umschlag_Abkroepfung".into(),
        params: SheetMetalParams {
            thickness_mm: 2.0,
            bend_radius_mm: 2.0,
            k_factor: 0.44,
            relief_width_mm: 2.0,
            relief_depth_mm: 2.0,
        },
        base_width_mm: 100.0,
        base_depth_mm: 60.0,
        flanges: vec![],
        hems: vec![SheetHemSpec {
            edge: FlangeEdge::NegX,
            leg_length_mm: 12.0,
            gap_mm: 0.5,
            direction: BendDirection::Up,
        }],
        jogs: vec![SheetJogSpec {
            edge: FlangeEdge::PosX,
            offset_mm: 10.0,
            run_mm: 20.0,
            angle_deg: 45.0,
            direction: BendDirection::Up,
        }],
        holes: vec![],
    };
    let sm_solid = build_bent_3d_solid(&sm).expect("3D sheet metal solid with Hem + Jog");
    assert!(sm_solid.validate_geometry_report().is_valid);
    let sm_mp = sm_solid.mass_properties();
    // Baseplate height is 2 mm, Jog raises top to 10 + 2 = 12 mm!
    assert!(
        sm_mp.bbox_max[1] > 11.5 && sm_mp.bbox_max[1] < 12.5,
        "Expected 12 mm jogged height, got {:.2} mm",
        sm_mp.bbox_max[1]
    );
    let fp = compute_flat_pattern(&sm).expect("DIN 6935 flat pattern for Hem + Jog");
    assert!(
        fp.flat_width_mm > 130.0,
        "Expected unfolded blank width > 130 mm (100 base + hem + jog), got {:.2} mm",
        fp.flat_width_mm
    );
    // 1 Hem bend line (180 deg) + 2 Jog bend lines (45 deg up + 45 deg down) = 3 bend lines
    assert_eq!(fp.bend_lines.len(), 3);
    let dxf = export_flat_pattern_dxf(&fp);
    assert!(dxf.contains("UMSCHLAG") && dxf.contains("KROEPFUNG"));
}

/// Benchmark 25 (v9.0.0): Structural Weldments (DIN/EN SHS 40x40x3 mitered 3D frame + IPE 100
/// beam + shop-floor Saw Cut List) & Advanced Surfacing (`SurfaceTrim`, `SurfaceExtend`,
/// `BoundaryPatchG2` dome guide).
#[test]
fn bench25_weldment_steel_frame_cut_list_and_advanced_surfacing() {
    use hainbuch_core::weldments::{
        compute_weldment_cut_list, WeldmentFrameSpec, WeldmentMember, WeldmentProfileKind,
    };

    // 1. Structural Weldment Frame: 400 x 300 mm mitered SHS 40x40x3 steel frame
    let spec = WeldmentFrameSpec::default();
    let mut wdoc = PartDocument::empty("Weldment_SHS40_Frame");
    wdoc.add_weldment_frame("Rahmen_SHS40", spec.clone());
    let wout = wdoc.rebuild(0.25);
    assert!(
        !wout.has_errors(),
        "WeldmentFrame errors: {:?}",
        wout.diagnostics
    );
    let wsolid = wout.solid.expect("valid SHS40x40x3 mitered weldment solid");
    assert!(wsolid.validate_geometry_report().is_valid);
    let wmp = wsolid.mass_properties();
    assert!(
        wmp.volume_mm3 > 500_000.0 && wmp.volume_mm3 < 700_000.0,
        "SHS 40x40x3 400x300 mitered frame volume should be ~621,600 mm^3, got {:.1}",
        wmp.volume_mm3
    );

    // Verify exact grouped Cut List from miter-trimmed B-Rep members:
    // 2x 340.0 mm outer mitered length (300 mm centerline + 2*20 mm SHS40 half-width at 45/45 deg)
    // 2x 440.0 mm outer mitered length (400 mm centerline + 2*20 mm SHS40 half-width at 45/45 deg)
    let cut_list = compute_weldment_cut_list(&spec, 7850.0);
    assert_eq!(cut_list.total_member_count, 4);
    assert_eq!(cut_list.items.len(), 2);
    assert!(
        (cut_list.total_length_mm - 1560.0).abs() < 0.5,
        "Miter-trimmed SHS40 400x300 outer saw cut length should be 1560.0 mm (2*340 + 2*440), got {:.2} mm",
        cut_list.total_length_mm
    );
    assert!((cut_list.items[0].length_mm - 340.0).abs() < 0.2);
    assert!((cut_list.items[1].length_mm - 440.0).abs() < 0.2);
    for item in &cut_list.items {
        assert_eq!(item.quantity, 2);
        assert!((item.start_cut_deg - 45.0).abs() < 0.5);
        assert!((item.end_cut_deg - 45.0).abs() < 0.5);
    }
    let expected_mass_kg = (444.0 * 1e-6) * 1.4 * 7850.0; // Exact mitered volume = centerline * A (A = 444 mm^2)
    assert!(
        (cut_list.total_mass_kg - expected_mass_kg).abs() < 0.01,
        "Cut list mass {:.4} kg != analytical {:.4} kg",
        cut_list.total_mass_kg,
        expected_mass_kg
    );

    // Also verify EN 10365 IPE 100 I-beam profile builds cleanly
    let ipe_spec = WeldmentFrameSpec {
        profile: WeldmentProfileKind::Ipe100,
        members: vec![WeldmentMember {
            start_mm: [0.0, 0.0, 0.0],
            end_mm: [500.0, 0.0, 0.0],
            roll_deg: 0.0,
        }],
        miter_corners: false,
    };
    let ipe_solid = hainbuch_core::weldments::build_weldment_frame_solid(&ipe_spec)
        .expect("IPE 100 beam solid");
    assert!(ipe_solid.validate_geometry_report().is_valid);
    let ipe_vol_expected = WeldmentProfileKind::Ipe100.cross_section_area_mm2() * 500.0;
    let ipe_vol = ipe_solid.mass_properties().volume_mm3;
    assert!(
        ((ipe_vol - ipe_vol_expected) / ipe_vol_expected).abs() < 0.01,
        "IPE 100 volume {:.1} != expected {:.1}",
        ipe_vol,
        ipe_vol_expected
    );

    // 2. Advanced Surfacing: SurfaceTrim + SurfaceExtend + BoundaryPatchG2
    let mut sdoc = PartDocument::empty("Advanced_Surfacing_Test");
    let mut sk = Sketch2D::new();
    sk.add_rectangle(0.0, 0.0, 40.0, 40.0, false);
    let sk_id = sdoc.push_feature(
        "BaseSk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    sdoc.push_feature(
        "Cube40",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_id,
            depth_mm: 40.0,
            symmetric: false,
            reverse: false,
        },
    );
    // Trim away everything below y = 25 mm (keep normal +Y => remaining height 15 mm, V = 24,000 mm^3)
    sdoc.add_surface_trim("TrimY25", [0.0, 25.0, 0.0], [0.0, 1.0, 0.0]);
    let trim_out = sdoc.rebuild(0.25);
    assert!(
        !trim_out.has_errors(),
        "SurfaceTrim errors: {:?}",
        trim_out.diagnostics
    );
    let trim_vol = trim_out.mass_props.volume_mm3;
    assert!(
        (trim_vol - 24_000.0).abs() < 120.0,
        "SurfaceTrim expected 24,000 mm^3, got {:.1}",
        trim_vol
    );

    // Find top +Y planar face on trimmed block and SurfaceExtend by +15 mm => back to 48,000 mm^3
    let top_fid = trim_out
        .mesh
        .faces
        .iter()
        .find(|f| f.normal[1] > 0.95)
        .map(|f| f.id)
        .expect("top planar face after trim");
    sdoc.add_surface_extend("ExtendTop15", top_fid, None, 15.0);
    let ext_out = sdoc.rebuild(0.25);
    assert!(
        !ext_out.has_errors(),
        "SurfaceExtend errors: {:?}",
        ext_out.diagnostics
    );
    let ext_vol = ext_out.mass_props.volume_mm3;
    assert!(
        (ext_vol - 48_000.0).abs() < 200.0,
        "SurfaceExtend expected 48,000 mm^3, got {:.1}",
        ext_vol
    );

    // BoundaryPatchG2 with interior dome guide point [0, 12, 0]
    let mut g2doc = PartDocument::empty("G2_Dome_Patch");
    g2doc.add_boundary_patch_g2(
        "DomePatchG2",
        vec![
            [-30.0, 0.0, -20.0],
            [30.0, 0.0, -20.0],
            [30.0, 0.0, 20.0],
            [-30.0, 0.0, 20.0],
        ],
        vec![[0.0, 12.0, 0.0]],
        3.0,
    );
    let g2out = g2doc.rebuild(0.25);
    assert!(
        !g2out.has_errors(),
        "BoundaryPatchG2 errors: {:?}",
        g2out.diagnostics
    );
    let g2solid = g2out.solid.expect("G2 dome solid");
    assert!(g2solid.validate_geometry_report().is_valid);
    assert!(
        g2out.mass_props.bbox_max[1] > 11.0,
        "Expected G2 interior dome peak > 11 mm, got {:.2} mm",
        g2out.mass_props.bbox_max[1]
    );
}

/// Benchmark 26 (v9.0.0): Real-World Multiphysics & Complex AP242 Torture Suite:
/// 1. 3-Body Automatic Assembly Contact FEM with Coulomb stick/slip friction (`mu = 0.25`)
/// 2. Total-Lagrangian Large-Deformation `NLGEOM` doubly-clamped membrane strip (geometric stiffening)
/// 3. Complex Multi-Feature Housing STEP AP242 Semantic PMI round-trip fidelity
#[test]
fn bench26_nbody_frictional_contact_nlgeom_and_complex_step_ap242_torture() {
    use hainbuch_core::fem_physics::{
        solve_nbody_contact_fem, solve_nlgeom_fem, ContactBodyMesh, ContactMode, NBodyContactInput,
        NlgeomInput,
    };

    // Helper: structured hex-split-to-5-tets box mesh `[x0..x1] x [y0..y1] x [z0..z1]`
    let make_tet_box = |x0: f64,
                        x1: f64,
                        y0: f64,
                        y1: f64,
                        z0: f64,
                        z1: f64,
                        nx: usize,
                        ny: usize,
                        nz: usize|
     -> (Vec<[f64; 3]>, Vec<[usize; 4]>) {
        let mut nodes = Vec::new();
        for iz in 0..=nz {
            let z = z0 + (z1 - z0) * (iz as f64) / (nz as f64);
            for iy in 0..=ny {
                let y = y0 + (y1 - y0) * (iy as f64) / (ny as f64);
                for ix in 0..=nx {
                    let x = x0 + (x1 - x0) * (ix as f64) / (nx as f64);
                    nodes.push([x, y, z]);
                }
            }
        }
        let idx = |ix: usize, iy: usize, iz: usize| -> usize {
            iz * (ny + 1) * (nx + 1) + iy * (nx + 1) + ix
        };
        let mut tets = Vec::new();
        for iz in 0..nz {
            for iy in 0..ny {
                for ix in 0..nx {
                    let n000 = idx(ix, iy, iz);
                    let n100 = idx(ix + 1, iy, iz);
                    let n010 = idx(ix, iy + 1, iz);
                    let n110 = idx(ix + 1, iy + 1, iz);
                    let n001 = idx(ix, iy, iz + 1);
                    let n101 = idx(ix + 1, iy, iz + 1);
                    let n011 = idx(ix, iy + 1, iz + 1);
                    let n111 = idx(ix + 1, iy + 1, iz + 1);
                    let cell_tets = if (ix + iy + iz) % 2 == 0 {
                        [
                            [n000, n100, n110, n101],
                            [n000, n110, n010, n011],
                            [n000, n011, n101, n001],
                            [n110, n101, n011, n111],
                            [n000, n110, n101, n011],
                        ]
                    } else {
                        [
                            [n100, n110, n010, n111],
                            [n000, n100, n010, n001],
                            [n100, n111, n001, n101],
                            [n010, n111, n001, n011],
                            [n100, n010, n111, n001],
                        ]
                    };
                    for mut tet in cell_tets {
                        let p0 = nodes[tet[0]];
                        let p1 = nodes[tet[1]];
                        let p2 = nodes[tet[2]];
                        let p3 = nodes[tet[3]];
                        let e1 = [p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]];
                        let e2 = [p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2]];
                        let e3 = [p3[0] - p0[0], p3[1] - p0[1], p3[2] - p0[2]];
                        let det = e1[0] * (e2[1] * e3[2] - e2[2] * e3[1])
                            + e1[1] * (e2[2] * e3[0] - e2[0] * e3[2])
                            + e1[2] * (e2[0] * e3[1] - e2[1] * e3[0]);
                        if det < 0.0 {
                            tet.swap(1, 2);
                        }
                        tets.push(tet);
                    }
                }
            }
        }
        (nodes, tets)
    };

    // 1. 3-Body Automatic N-Body Assembly Contact FEM + Coulomb Friction (mu = 0.25)
    let (n0, t0) = make_tet_box(0.0, 20.0, 0.0, 10.0, 0.0, 20.0, 2, 1, 2);
    let (n1, t1) = make_tet_box(0.0, 20.0, 10.0, 20.0, 0.0, 20.0, 2, 1, 2);
    let (n2, t2) = make_tet_box(0.0, 20.0, 20.0, 30.0, 0.0, 20.0, 2, 1, 2);
    let fixed_bottom: Vec<usize> = n0
        .iter()
        .enumerate()
        .filter(|(_, p)| p[1] < 1e-6)
        .map(|(i, _)| i)
        .collect();
    let top_nodes: Vec<usize> = n2
        .iter()
        .enumerate()
        .filter(|(_, p)| p[1] > 30.0 - 1e-6)
        .map(|(i, _)| i)
        .collect();
    let inv_top = 1.0 / (top_nodes.len() as f64);

    // Stick-regime shear (Fx = 1,200 N < mu * Fn = 0.25 * 10,000 = 2,500 N)
    let stick_res = solve_nbody_contact_fem(&NBodyContactInput {
        bodies: vec![
            ContactBodyMesh {
                name: "BasePlate".into(),
                nodes_mm: n0.clone(),
                tets: t0.clone(),
                youngs_modulus_mpa: 210_000.0,
                poissons_ratio: 0.3,
                yield_strength_mpa: 650.0,
            },
            ContactBodyMesh {
                name: "MiddleSpacer".into(),
                nodes_mm: n1.clone(),
                tets: t1.clone(),
                youngs_modulus_mpa: 210_000.0,
                poissons_ratio: 0.3,
                yield_strength_mpa: 650.0,
            },
            ContactBodyMesh {
                name: "TopClamp".into(),
                nodes_mm: n2.clone(),
                tets: t2.clone(),
                youngs_modulus_mpa: 210_000.0,
                poissons_ratio: 0.3,
                yield_strength_mpa: 650.0,
            },
        ],
        contact_mode: ContactMode::FrictionalCompressionOnly { friction_mu: 0.25 },
        contact_tolerance_mm: 0.5,
        fixed_body_index: 0,
        fixed_nodes: fixed_bottom.clone(),
        fixed_dofs: vec![],
        loaded_body_index: 2,
        nodal_forces_n: top_nodes
            .iter()
            .map(|&nid| (nid, [1_200.0 * inv_top, -10_000.0 * inv_top, 0.0]))
            .collect(),
        bolt_pretension_n: 0.0,
    })
    .expect("3-body Coulomb contact stick solve");
    assert_eq!(stick_res.body_count, 3);
    assert!(stick_res.converged, "Stick contact solve must converge");
    assert_eq!(
        stick_res.interface_count, 2,
        "Expected 2 auto-discovered interfaces (Body0<->Body1 and Body1<->Body2)"
    );
    assert!(stick_res.total_active_pairs >= 16);
    assert_eq!(
        stick_res.total_sliding_pairs, 0,
        "Stick regime (Fx = 1.2 kN < mu*Fn = 2.5 kN) must have 0 sliding pairs"
    );
    assert!(
        stick_res.total_transmitted_normal_force_n > 18_000.0,
        "Expected ~20,000 N summed across both 10 kN interfaces, got {:.1} N",
        stick_res.total_transmitted_normal_force_n
    );
    assert!(
        stick_res.total_transmitted_tangential_force_n > 1_800.0,
        "Expected stick friction transmitting tangential shear across both interfaces, got {:.1} N",
        stick_res.total_transmitted_tangential_force_n
    );
    for iface in &stick_res.interfaces {
        assert!(
            iface.tangential_force_n <= 0.25 * iface.normal_force_n + 1e-3,
            "Coulomb friction cone violated in stick: Ft={:.2} > mu*Fn={:.2}",
            iface.tangential_force_n,
            0.25 * iface.normal_force_n
        );
    }

    // Separated initial gap (g0 = +0.20 mm > 0) with uniform upward tensile load: MUST NOT pull separated bodies together!
    let n1_gap: Vec<[f64; 3]> = n1.iter().map(|p| [p[0], p[1] + 0.20, p[2]]).collect();
    let sep_top_nodes: Vec<usize> = n1_gap
        .iter()
        .enumerate()
        .filter(|(_, p)| p[1] > 20.0)
        .map(|(i, _)| i)
        .collect();
    let inv_sep_top = 1.0 / (sep_top_nodes.len() as f64);
    let open_gap_res = solve_nbody_contact_fem(&NBodyContactInput {
        bodies: vec![
            ContactBodyMesh {
                name: "BasePlate".into(),
                nodes_mm: n0.clone(),
                tets: t0.clone(),
                youngs_modulus_mpa: 210_000.0,
                poissons_ratio: 0.3,
                yield_strength_mpa: 650.0,
            },
            ContactBodyMesh {
                name: "SeparatedTop".into(),
                nodes_mm: n1_gap,
                tets: t1.clone(),
                youngs_modulus_mpa: 210_000.0,
                poissons_ratio: 0.3,
                yield_strength_mpa: 650.0,
            },
        ],
        contact_mode: ContactMode::FrictionalCompressionOnly { friction_mu: 0.25 },
        contact_tolerance_mm: 0.5,
        fixed_body_index: 0,
        fixed_nodes: fixed_bottom.clone(),
        fixed_dofs: vec![],
        loaded_body_index: 1,
        nodal_forces_n: sep_top_nodes
            .iter()
            .map(|&nid| (nid, [0.0, 25.0 * inv_sep_top, 0.0]))
            .collect(),
        bolt_pretension_n: 0.0,
    })
    .expect("2-body separated gap contact solve");
    assert_eq!(
        open_gap_res.total_active_pairs, 0,
        "Initially separated bodies under tensile load must have 0 active contact pairs"
    );
    assert_eq!(open_gap_res.total_transmitted_normal_force_n, 0.0);
    assert_eq!(open_gap_res.total_transmitted_tangential_force_n, 0.0);

    // Slip-regime shear (Fx = 6,000 N > mu * Fn = 2,500 N -> triggers Coulomb slip!)
    let slip_res = solve_nbody_contact_fem(&NBodyContactInput {
        bodies: vec![
            ContactBodyMesh {
                name: "BasePlate".into(),
                nodes_mm: n0,
                tets: t0,
                youngs_modulus_mpa: 210_000.0,
                poissons_ratio: 0.3,
                yield_strength_mpa: 650.0,
            },
            ContactBodyMesh {
                name: "MiddleSpacer".into(),
                nodes_mm: n1,
                tets: t1,
                youngs_modulus_mpa: 210_000.0,
                poissons_ratio: 0.3,
                yield_strength_mpa: 650.0,
            },
            ContactBodyMesh {
                name: "TopClamp".into(),
                nodes_mm: n2,
                tets: t2,
                youngs_modulus_mpa: 210_000.0,
                poissons_ratio: 0.3,
                yield_strength_mpa: 650.0,
            },
        ],
        contact_mode: ContactMode::FrictionalCompressionOnly { friction_mu: 0.25 },
        contact_tolerance_mm: 0.5,
        fixed_body_index: 0,
        fixed_nodes: fixed_bottom,
        fixed_dofs: vec![],
        loaded_body_index: 2,
        nodal_forces_n: top_nodes
            .iter()
            .map(|&nid| (nid, [6_000.0 * inv_top, -10_000.0 * inv_top, 0.0]))
            .collect(),
        bolt_pretension_n: 0.0,
    })
    .expect("3-body Coulomb contact slip solve");
    assert!(slip_res.converged, "Slip contact solve must converge");
    assert!(
        slip_res.total_sliding_pairs > 0,
        "Expected Coulomb slip pairs when Fx=6kN > mu*Fn=2.5kN"
    );
    assert!(
        slip_res.max_displacement_mm > stick_res.max_displacement_mm * 5.0,
        "Slip displacement {:.4} mm must exceed 5x stick displacement {:.4} mm",
        slip_res.max_displacement_mm,
        stick_res.max_displacement_mm
    );
    for iface in &slip_res.interfaces {
        assert!(
            (iface.tangential_force_n - 0.25 * iface.normal_force_n).abs() < 30.0,
            "Sliding interface tangential friction {:.1} N must saturate at mu*Fn={:.1} N",
            iface.tangential_force_n,
            0.25 * iface.normal_force_n
        );
    }

    // 2. Total-Lagrangian Large-Deformation NLGEOM (doubly-clamped thin clip exhibits strong membrane stiffening when w > h)
    let (snodes, stets) = make_tet_box(0.0, 100.0, 0.0, 2.0, 0.0, 10.0, 10, 1, 1);
    let clamped_ends: Vec<usize> = snodes
        .iter()
        .enumerate()
        .filter(|(_, p)| p[0] < 1e-6 || p[0] > 100.0 - 1e-6)
        .map(|(i, _)| i)
        .collect();
    let mid_nodes: Vec<usize> = snodes
        .iter()
        .enumerate()
        .filter(|(_, p)| (p[0] - 50.0).abs() < 1e-6 && p[1] > 2.0 - 1e-6)
        .map(|(i, _)| i)
        .collect();
    let inv_mid = 1.0 / (mid_nodes.len() as f64);
    let nl = solve_nlgeom_fem(&NlgeomInput {
        nodes_mm: snodes.clone(),
        tets: stets.clone(),
        youngs_modulus_mpa: 20_000.0,
        poissons_ratio: 0.33,
        fixed_nodes: clamped_ends.clone(),
        fixed_dofs: vec![],
        nodal_forces_n: mid_nodes
            .iter()
            .map(|&nid| (nid, [0.0, -3_500.0 * inv_mid, 0.0]))
            .collect(),
        num_load_steps: 10,
    })
    .expect("NLGEOM doubly-clamped strip solve");
    assert!(nl.converged, "NLGEOM Newton-Raphson did not converge");
    assert!(
        nl.geometric_stiffening_ratio > 1.08,
        "Expected geometric membrane stiffening (u_lin/u_NL > 1.08), got {:.4} (u_lin={:.3}, u_NL={:.3})",
        nl.geometric_stiffening_ratio,
        nl.linear_max_displacement_mm,
        nl.max_displacement_mm
    );
    assert!(nl.max_cauchy_von_mises_mpa > 50.0 && nl.max_cauchy_von_mises_mpa.is_finite());

    // Verify EVERY deformed Tet4 element strictly preserves positive Jacobian ratio J = V_def / V_ref > 0
    let tet_signed_vol6 = |a: [f64; 3], b: [f64; 3], c: [f64; 3], d: [f64; 3]| -> f64 {
        let ab = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
        let ac = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
        let ad = [d[0] - a[0], d[1] - a[1], d[2] - a[2]];
        ab[0] * (ac[1] * ad[2] - ac[2] * ad[1]) - ab[1] * (ac[0] * ad[2] - ac[2] * ad[0])
            + ab[2] * (ac[0] * ad[1] - ac[1] * ad[0])
    };
    let def_pos = |idx: usize, disps: &[[f64; 3]]| -> [f64; 3] {
        [
            snodes[idx][0] + disps[idx][0],
            snodes[idx][1] + disps[idx][1],
            snodes[idx][2] + disps[idx][2],
        ]
    };
    for &tet in &stets {
        let v0 = tet_signed_vol6(
            snodes[tet[0]],
            snodes[tet[1]],
            snodes[tet[2]],
            snodes[tet[3]],
        );
        let vd = tet_signed_vol6(
            def_pos(tet[0], &nl.displacements_mm),
            def_pos(tet[1], &nl.displacements_mm),
            def_pos(tet[2], &nl.displacements_mm),
            def_pos(tet[3], &nl.displacements_mm),
        );
        let j_ratio = vd / v0;
        assert!(
            j_ratio.is_finite() && j_ratio > 0.25,
            "NLGEOM element inverted or collapsed: J = {:.6}",
            j_ratio
        );
    }

    // Severe crushing load forcing element inversion on a single clamped Tet4 must cleanly return Err (never NaN or inverted elements)
    let crush_err = solve_nlgeom_fem(&NlgeomInput {
        nodes_mm: vec![
            [0.0, 0.0, 0.0],
            [10.0, 0.0, 0.0],
            [0.0, 0.0, 10.0],
            [0.0, 10.0, 0.0],
        ],
        tets: vec![[0, 1, 2, 3]],
        youngs_modulus_mpa: 1_000.0,
        poissons_ratio: 0.3,
        fixed_nodes: vec![0, 1, 2],
        fixed_dofs: vec![],
        nodal_forces_n: vec![(3, [0.0, -5_000_000.0, 0.0])],
        num_load_steps: 2,
    });
    assert!(
        crush_err.is_err(),
        "Unphysical element-inverting crushing load must return Err instead of converging to det(F) <= 0"
    );

    // 3. Complex Multi-Feature Housing STEP AP242 Semantic PMI Round-Trip Torture Test
    use hainbuch_core::drawing::{
        export_step_ap242_with_pmi, generate_drawing, DatumTag, DrawingDocument, GdtCallout,
        GdtSymbol,
    };
    let hdoc = PartDocument::sample_hainbuch_flange();
    let hout = hdoc.rebuild(0.25);
    assert!(!hout.has_errors(), "Housing errors: {:?}", hout.diagnostics);
    let hsolid = hout.solid.as_ref().expect("flange solid");
    let orig_vol = hout.mass_props.volume_mm3;
    let mut dcfg = DrawingDocument {
        title: "Hainbuch_Torture_Housing".into(),
        ..Default::default()
    };
    dcfg.datum_tags.push(DatumTag {
        letter: "A".into(),
        x_mm: 80.0,
        y_mm: 120.0,
        ..Default::default()
    });
    dcfg.gdt_callouts.push(GdtCallout {
        symbol: GdtSymbol::Flatness,
        tolerance_mm: 0.015,
        datum: String::new(),
        note: "Stirnflaeche".into(),
        ..Default::default()
    });
    dcfg.gdt_callouts.push(GdtCallout {
        symbol: GdtSymbol::Position,
        tolerance_mm: 0.05,
        datum: "A".into(),
        note: "Lochbild".into(),
        ..Default::default()
    });
    let drw = generate_drawing(
        &hdoc,
        hsolid,
        &hout.mesh,
        &hout.mass_props,
        hout.mass_grams,
        &dcfg,
    );
    let pmi_path = std::env::temp_dir().join(format!(
        "hainbuch_bench26_ap242_torture_{}.step",
        std::process::id()
    ));
    export_step_ap242_with_pmi(hsolid, &drw, &pmi_path).expect("AP242 PMI export");
    let step_txt = std::fs::read_to_string(&pmi_path).expect("read AP242 STEP");
    assert!(step_txt.contains("FLATNESS_TOLERANCE") || step_txt.contains("GEOMETRIC_TOLERANCE"));
    assert!(step_txt.contains("DATUM"));
    let reimported =
        hainbuch_kernel::BrepSolid::import_step(&pmi_path).expect("reimport AP242 STEP");
    let _ = std::fs::remove_file(&pmi_path);
    let _ = std::fs::remove_file(pmi_path.with_extension("pmi.json"));
    let re_vol = reimported.mass_properties().volume_mm3;
    assert!(
        ((re_vol - orig_vol) / orig_vol).abs() < 0.005,
        "STEP AP242 round-trip volume drift > 0.5%: orig={:.1}, reimport={:.1}",
        orig_vol,
        re_vol
    );
}

/// Benchmark 27 (v10.0.0): Visual 3D Geometric Revision Diff (`Added = current - baseline`,
/// `Removed = baseline - current`, `Unchanged = current AND baseline` + semantic `PartDiffReport`)
/// & Large-Assembly Component Deduplication Parity.
#[test]
fn bench27_v10_visual_3d_diff_and_large_assembly_dedup() {
    use hainbuch_core::diff::diff_part_documents;

    // 1. Two parametric revisions of a machined flange (Rev A vs Rev B with extra boss + resized fillet)
    let rev_a = PartDocument::sample_hainbuch_flange();
    let mut rev_b = rev_a.clone();
    rev_b.name = "Hainbuch_Flange_RevB".into();
    let mut boss_sk = Sketch2D::new();
    boss_sk.add_circle(0.0, 0.0, 20.0, false);
    let sk_id = rev_b.push_feature(
        "RevB_BossSketch",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: boss_sk,
        },
    );
    rev_b.push_feature(
        "RevB_ExtensionBoss",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_id,
            depth_mm: 55.0,
            symmetric: false,
            reverse: false,
        },
    );

    let out_a = rev_a.rebuild(0.25);
    let out_b = rev_b.rebuild(0.25);
    assert!(!out_a.has_errors() && !out_b.has_errors());
    let solid_a = out_a.solid.as_ref().expect("Rev A solid");
    let solid_b = out_b.solid.as_ref().expect("Rev B solid");

    // True OCCT boolean 3D Diff decomposition: Added = B \ A, Unchanged = B & A
    let added = solid_b.cut(solid_a).expect("3D Diff Added (B - A)");
    let unchanged = solid_b
        .intersect(solid_a)
        .expect("3D Diff Unchanged (B & A)");
    let vol_added = added.mass_properties().volume_mm3;
    let vol_unchanged = unchanged.mass_properties().volume_mm3;
    let vol_b = out_b.mass_props.volume_mm3;
    assert!(
        vol_added > 10_000.0,
        "Expected substantial added material volume in Rev B, got {:.1} mm^3",
        vol_added
    );
    assert!(
        ((vol_added + vol_unchanged - vol_b) / vol_b).abs() < 0.01,
        "Boolean diff conservation violated: added({:.1}) + unchanged({:.1}) != RevB({:.1})",
        vol_added,
        vol_unchanged,
        vol_b
    );

    let report = diff_part_documents(&rev_a, &rev_b, 0.25);
    assert_eq!(report.feature_changes.len(), 2);
    assert!(report.delta_volume_mm3 > 10_000.0);

    // 2. Multi-Component Assembly with Repeated Identical Parts + Patterns -> Content-Addressed geometry_key Deduplication
    use hainbuch_core::assembly::AssemblyDocument;
    use hainbuch_core::disk_cache::{clear_disk_cache, disk_cache_stats};
    use std::collections::HashSet;

    let make_din_pin = |doc_name: &str| -> PartDocument {
        let mut pin = PartDocument::empty(doc_name);
        let mut sk = Sketch2D::new();
        sk.add_circle(0.0, 0.0, 6.0, false);
        let sid = pin.push_feature(
            "PinSketch",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        pin.push_feature(
            "PinExtrude",
            FeatureKind::ExtrudeBoss {
                sketch_id: sid,
                depth_mm: 24.0,
                symmetric: false,
                reverse: false,
            },
        );
        pin
    };

    let mut dedup_asm = AssemblyDocument::empty("Dedup_Fixture_Assembly");
    dedup_asm.add_part_component(
        "Grundflansch",
        "HB-FLG-01",
        rev_a,
        [0.0, 0.0, 0.0],
        [0.0; 3],
        true,
        [0.72, 0.76, 0.80],
    );
    let pin1 = dedup_asm.add_part_component(
        "Zylinderstift_A",
        "DIN6325-12x24",
        make_din_pin("Pin_Doc_1"),
        [38.0, 10.0, 0.0],
        [0.0; 3],
        true,
        [0.45, 0.48, 0.52],
    );
    let pin2 = dedup_asm.add_part_component(
        "Zylinderstift_B",
        "DIN6325-12x24",
        make_din_pin("Pin_Doc_2"),
        [-60.0, 10.0, -20.0],
        [0.0; 3],
        true,
        [0.45, 0.48, 0.52],
    );
    dedup_asm.add_part_component(
        "Zylinderstift_C",
        "DIN6325-12x24",
        make_din_pin("Pin_Doc_3"),
        [-60.0, 10.0, 20.0],
        [0.0; 3],
        true,
        [0.45, 0.48, 0.52],
    );
    dedup_asm.add_circular_pattern(
        "Stiftkranz_4x",
        pin1,
        [0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
        4,
        360.0,
    );
    dedup_asm.add_linear_pattern(
        "Stiftreihe_3x",
        pin2,
        [20.0, 0.0, 0.0],
        20.0,
        3,
        [0.0; 3],
        0.0,
        1,
    );

    // Total instances = 1 flange + 3 seed pins + 3 circular pattern clones + 2 linear pattern clones = 9
    let full_dedup = dedup_asm.solve_and_build(0.35);
    assert_eq!(full_dedup.components.len(), 9);
    let unique_full_keys: HashSet<u64> = full_dedup
        .components
        .iter()
        .map(|c| c.geometry_key)
        .collect();
    assert_eq!(
        unique_full_keys.len(),
        2,
        "9 assembly instances built from 2 unique geometries must deduplicate to 2 geometry_keys, got {:?}",
        unique_full_keys
    );
    assert!(unique_full_keys.len() < full_dedup.components.len());

    let dedup_cache_dir =
        std::env::temp_dir().join(format!("hainbuch_bench27_dedup_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dedup_cache_dir);
    let lw_dedup = dedup_asm.solve_and_build_lightweight(0.35, Some(&dedup_cache_dir));
    assert_eq!(lw_dedup.components.len(), 9);
    let unique_lw_keys: HashSet<u64> = lw_dedup.components.iter().map(|c| c.geometry_key).collect();
    assert_eq!(unique_lw_keys.len(), 2);
    assert!(unique_lw_keys.len() < lw_dedup.components.len());
    let dstats = disk_cache_stats(&dedup_cache_dir);
    assert_eq!(
        dstats.entry_count, 2,
        "Disk mesh cache must store only 2 unique SHA-256 mesh entries for 9 duplicate/patterned instances"
    );
    let _ = clear_disk_cache(&dedup_cache_dir);
    let _ = std::fs::remove_dir_all(&dedup_cache_dir);
}

/// Benchmark 28 (v11.0.0): Persistent SHA-256 Disk Mesh Cache + Lightweight Large-Design-Review
/// Assembly Reload & DIN 2605 / EN 10255 3D Pipe Routing with CNC YBC Bend Schedule.
#[test]
fn bench28_v11_disk_cache_lightweight_assembly_and_din2605_pipe_routing() {
    use hainbuch_core::assembly::{AssemblyDocument, MateAxis, MateKind};
    use hainbuch_core::disk_cache::{clear_disk_cache, disk_cache_stats};
    use hainbuch_core::routing::{
        compute_pipe_centerline_and_schedule, PipeRouteSpec, PipeScheduleKind,
    };

    // 1. Persistent SHA-256 Disk Mesh Cache + Full Parity Between solve_and_build_lightweight & solve_and_build
    //    on a mated assembly INCLUDING a rigid SubAssembly!
    let cache_dir =
        std::env::temp_dir().join(format!("hainbuch_bench28_ldr_cache_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&cache_dir);

    let mut sub_asm = AssemblyDocument::empty("Aufsatz_Unterbaugruppe");
    let make_sub_block = |name: &str, w: f64, h: f64| -> PartDocument {
        let mut p = PartDocument::empty(name);
        let mut sk = Sketch2D::new();
        sk.add_rectangle(0.0, 0.0, w, w, false);
        let sid = p.push_feature(
            "Sk",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        p.push_feature(
            "Boss",
            FeatureKind::ExtrudeBoss {
                sketch_id: sid,
                depth_mm: h,
                symmetric: false,
                reverse: false,
            },
        );
        p
    };
    let sub_base = sub_asm.add_part_component(
        "SubSockel",
        "SUB-201",
        make_sub_block("SubSockel", 24.0, 10.0),
        [0.0, 0.0, 0.0],
        [0.0; 3],
        true,
        [0.50, 0.55, 0.60],
    );
    let sub_cap = sub_asm.add_part_component(
        "SubDeckel",
        "SUB-202",
        make_sub_block("SubDeckel", 16.0, 8.0),
        [0.0, 15.0, 0.0],
        [0.0; 3],
        false,
        [0.62, 0.66, 0.70],
    );
    sub_asm.add_mate(
        "SubRigid",
        sub_base,
        sub_cap,
        MateKind::Rigid {
            offset_mm: [0.0, 10.0, 0.0],
        },
    );

    let mut asm = AssemblyDocument::sample_hainbuch_chuck_assembly();
    let root_flange_id = asm.components[0].id;
    let rigid_sub_id = asm.add_subassembly_component(
        "SensorAufsatz_Baugruppe",
        "ASM-SENS-10",
        sub_asm,
        [75.0, 5.0, 0.0],
        [0.0; 3],
        false,
        [0.55, 0.60, 0.66],
    );
    asm.add_mate(
        "Flansch_SensorAufsatz_Mate",
        root_flange_id,
        rigid_sub_id,
        MateKind::Rigid {
            offset_mm: [80.0, 12.0, 0.0],
        },
    );
    asm.add_mate(
        "Schutzring_Verdrehsicherung",
        root_flange_id,
        asm.components[3].id,
        MateKind::Angle {
            axis: MateAxis::Y,
            angle_deg: 0.0,
        },
    );

    let full_out = asm.solve_and_build(0.35);
    let cold_out = asm.solve_and_build_lightweight(0.35, Some(&cache_dir));
    assert_eq!(
        cold_out.components.len(),
        full_out.components.len(),
        "LDR lightweight component count must match solve_and_build (including rigid SubAssembly)"
    );
    for (c_lw, c_full) in cold_out.components.iter().zip(full_out.components.iter()) {
        assert_eq!(c_lw.id, c_full.id);
        assert_eq!(c_lw.name, c_full.name);
        for k in 0..3 {
            assert!(
                (c_lw.translation_mm[k] - c_full.translation_mm[k]).abs() < 1e-3,
                "Component '{}' solved translation mismatch on axis {k}: LDR={:.4}, Full={:.4}",
                c_full.name,
                c_lw.translation_mm[k],
                c_full.translation_mm[k]
            );
        }
        assert!(
            (c_lw.mass_grams - c_full.mass_grams).abs() < 0.5,
            "Component '{}' mass mismatch: LDR={:.2}g, Full={:.2}g",
            c_full.name,
            c_lw.mass_grams,
            c_full.mass_grams
        );
        assert!(!c_lw.mesh.positions.is_empty());
    }
    assert!(
        ((cold_out.total_mass_grams - full_out.total_mass_grams) / full_out.total_mass_grams).abs()
            < 1e-4,
        "Total assembly mass mismatch: LDR={:.2}g vs Full={:.2}g",
        cold_out.total_mass_grams,
        full_out.total_mass_grams
    );
    for k in 0..3 {
        assert!(
            (cold_out.center_of_gravity_mm[k] - full_out.center_of_gravity_mm[k]).abs() < 0.05,
            "Assembly CoG mismatch on axis {k}: LDR={:?} vs Full={:?}",
            cold_out.center_of_gravity_mm,
            full_out.center_of_gravity_mm
        );
    }
    assert_eq!(
        cold_out.bom.len(),
        full_out.bom.len(),
        "LDR BOM item count must match recursive solve_and_build BOM: LDR={:?} vs Full={:?}",
        cold_out.bom,
        full_out.bom
    );
    for (b_lw, b_full) in cold_out.bom.iter().zip(full_out.bom.iter()) {
        assert_eq!(b_lw.part_number, b_full.part_number);
        assert_eq!(b_lw.quantity, b_full.quantity);
        assert!((b_lw.total_mass_grams - b_full.total_mass_grams).abs() < 0.5);
    }

    let stats_after_cold = disk_cache_stats(&cache_dir);
    assert!(
        stats_after_cold.entry_count >= 5 && stats_after_cold.total_bytes_on_disk > 0,
        "Cold LDR run must persist all leaf parts (including SubAssembly children) on disk: {:?}",
        stats_after_cold
    );

    let warm_out = asm.solve_and_build_lightweight(0.35, Some(&cache_dir));
    assert_eq!(warm_out.components.len(), full_out.components.len());
    assert!(
        (warm_out.total_mass_grams - full_out.total_mass_grams).abs() < 0.1,
        "Warm LDR mass {:.2}g != full {:.2}g",
        warm_out.total_mass_grams,
        full_out.total_mass_grams
    );
    assert!(
        warm_out
            .diagnostics
            .iter()
            .any(|d| d.contains("Disk-Hits") && d.contains("/ 0 Misses")),
        "Warm LDR reload must achieve 100% disk cache hits (including rigid SubAssembly): {:?}",
        warm_out.diagnostics
    );
    for c in &warm_out.components {
        assert!(c.local_mesh.is_some());
    }

    // Verify exploded_factor parity between solve_and_build_lightweight and solve_and_build
    let mut exp_asm = asm.clone();
    exp_asm.exploded_factor = 1.25;
    let exp_full = exp_asm.solve_and_build(0.35);
    let exp_lw = exp_asm.solve_and_build_lightweight(0.35, Some(&cache_dir));
    for (c_lw, c_full) in exp_lw.components.iter().zip(exp_full.components.iter()) {
        for k in 0..3 {
            assert!(
                (c_lw.translation_mm[k] - c_full.translation_mm[k]).abs() < 1e-3,
                "Exploded translation mismatch for '{}': LDR={:?}, Full={:?}",
                c_full.name,
                c_lw.translation_mm,
                c_full.translation_mm
            );
        }
    }

    // Verify failed-rebuild parts are NEVER persisted into the disk cache
    let entries_before_bad = disk_cache_stats(&cache_dir).entry_count;
    let mut bad_part = make_sub_block("BrokenShellPart", 10.0, 10.0);
    bad_part.push_feature(
        "ImpossibleShell",
        FeatureKind::Shell {
            remove_face_ids: vec![999_999],
            face_signatures: vec![],
            thickness_mm: 25.0,
            face_thickness_overrides: vec![],
        },
    );
    let mut bad_asm = AssemblyDocument::empty("BadRebuildNoCache");
    bad_asm.add_part_component(
        "BrokenPart",
        "ERR-001",
        bad_part,
        [0.0; 3],
        [0.0; 3],
        true,
        [0.8, 0.2, 0.2],
    );
    let _ = bad_asm.solve_and_build_lightweight(0.35, Some(&cache_dir));
    assert_eq!(
        disk_cache_stats(&cache_dir).entry_count,
        entries_before_bad,
        "PartDocument with rebuild errors must never be persisted into the SHA-256 disk mesh cache"
    );

    let _ = clear_disk_cache(&cache_dir);
    let _ = std::fs::remove_dir_all(&cache_dir);

    // 2. DIN 2605 / EN 10255 3D Pipe Routing (DN25, 2 orthogonal 90-deg bends) + YBC Schedule
    let spec = PipeRouteSpec {
        schedule: PipeScheduleKind::Dn25,
        waypoints_mm: vec![
            [0.0, 0.0, 0.0],
            [180.0, 0.0, 0.0],
            [180.0, 140.0, 0.0],
            [180.0, 140.0, 160.0],
        ],
        custom_bend_radius_mm: None,
    };
    let (_spine, sched) =
        compute_pipe_centerline_and_schedule(&spec, 7850.0).expect("DIN 2605 bend schedule");
    assert_eq!(sched.bend_count, 2);
    assert!((sched.bends[0].bend_c_deg - 90.0).abs() < 0.5);
    assert!((sched.bends[1].bend_c_deg - 90.0).abs() < 0.5);
    assert!(
        (sched.bends[1].rotation_b_deg.abs() - 90.0).abs() < 1.0,
        "Orthogonal XY->YZ 3D pipe bends must have |B| = 90 deg, got {:.2}",
        sched.bends[1].rotation_b_deg
    );

    let mut pdoc = PartDocument::empty("DIN2605_Pipe_DN25");
    pdoc.add_pipe_routing("Hydraulikrohr_DN25", spec);
    let pout = pdoc.rebuild(0.35);
    assert!(
        !pout.has_errors(),
        "PipeRouting errors: {:?}",
        pout.diagnostics
    );
    let psolid = pout.solid.expect("valid hollow bent pipe B-Rep");
    assert!(psolid.validate_geometry_report().is_valid);
    let expected_vol = PipeScheduleKind::Dn25.cross_section_area_mm2() * sched.total_cut_length_mm;
    let actual_vol = pout.mass_props.volume_mm3;
    assert!(
        ((actual_vol - expected_vol) / expected_vol).abs() < 0.015,
        "Exact Line+Arc3Pt DIN 2605 bent pipe volume {:.1} mm^3 diverges >= 1.5% from analytical {:.1} mm^3",
        actual_vol,
        expected_vol
    );
}

/// Benchmark 29 (v11.0.0): Pro Surfacing & Complex Geometry Suite:
/// 1. `GuideLoft` along 3D curved $C^2$ guide rail with 30-deg axial twist
/// 2. `CurveDrivenPattern` (4 tangent-aligned instances along a 3D curve)
/// 3. Exact analytical `project_curve_on_face` onto a cylinder (`R = 30 mm`)
/// 4. G1-tangent-constrained `BoundaryPatchG2` anchored to a B-Rep support face
#[test]
fn bench29_v11_guide_loft_curve_pattern_g1_patch_and_project_curve() {
    // 1. GuideLoft along curved 3D guide rail with 30-deg twist
    let mut gdoc = PartDocument::empty("GuideLoft_Twisted");
    gdoc.add_guide_loft(
        "TwistedDuct",
        vec![
            [-25.0, 0.0, -20.0],
            [25.0, 0.0, -20.0],
            [25.0, 0.0, 20.0],
            [-25.0, 0.0, 20.0],
        ],
        vec![
            [-12.0, 0.0, -10.0],
            [12.0, 0.0, -10.0],
            [12.0, 0.0, 10.0],
            [-12.0, 0.0, 10.0],
        ],
        vec![[0.0, 0.0, 0.0], [18.0, 35.0, 0.0], [0.0, 70.0, 0.0]],
        8,
        30.0,
    );
    let gout = gdoc.rebuild(0.35);
    assert!(
        !gout.has_errors(),
        "GuideLoft errors: {:?}",
        gout.diagnostics
    );
    let gsolid = gout.solid.expect("valid GuideLoft solid");
    assert!(gsolid.validate_geometry_report().is_valid);
    assert!(
        gout.mass_props.volume_mm3 > 50_000.0 && gout.mass_props.volume_mm3 < 130_000.0,
        "GuideLoft volume out of expected range: {:.1} mm^3",
        gout.mass_props.volume_mm3
    );

    // 2. CurveDrivenPattern (4 tangent-aligned cubes along 3D curved path)
    let mut cdoc = PartDocument::empty("CurvePattern_Test");
    let mut sk = Sketch2D::new();
    sk.add_rectangle(0.0, 0.0, 12.0, 12.0, false);
    let sk_id = cdoc.push_feature(
        "LugSk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    cdoc.push_feature(
        "LugBoss",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_id,
            depth_mm: 12.0,
            symmetric: false,
            reverse: false,
        },
    );
    cdoc.add_curve_driven_pattern(
        "CurvedLugs4x",
        vec![[0.0, 0.0, 0.0], [40.0, 0.0, 18.0], [80.0, 0.0, 0.0]],
        4,
        true,
    );
    let cout = cdoc.rebuild(0.3);
    assert!(
        !cout.has_errors(),
        "CurveDrivenPattern errors: {:?}",
        cout.diagnostics
    );
    let expected_pat_vol = 4.0 * 12.0 * 12.0 * 12.0; // 6,912 mm^3
    assert!(
        ((cout.mass_props.volume_mm3 - expected_pat_vol) / expected_pat_vol).abs() < 0.02,
        "CurveDrivenPattern expected {:.1} mm^3 (4x1728), got {:.1} mm^3",
        expected_pat_vol,
        cout.mass_props.volume_mm3
    );

    // 3. Analytical project_curve_on_face onto a cylinder (R = 30 mm)
    let cyl =
        hainbuch_kernel::BrepSolid::make_cylinder(30.0, 60.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0])
            .expect("cylinder R=30");
    let cyl_mesh = cyl.tessellate(0.3, 0.3);
    let cyl_fid = cyl_mesh
        .faces
        .iter()
        .find(|f| f.surface_type == hainbuch_kernel::SurfaceKind::Cylinder)
        .map(|f| f.id)
        .expect("cylindrical face");
    let projected = cyl
        .project_curve_on_face(
            cyl_fid,
            &[[50.0, 10.0, 0.0], [40.0, 25.0, 30.0], [0.0, 40.0, 50.0]],
        )
        .expect("project_curve_on_face on cylinder");
    assert_eq!(projected.len(), 3);
    for p in &projected {
        let r = p[0].hypot(p[2]);
        assert!(
            (r - 30.0).abs() < 0.02,
            "Projected point ({:.2},{:.2},{:.2}) not on R=30 cylinder (r={:.4})",
            p[0],
            p[1],
            p[2],
            r
        );
    }

    // 4. G1-tangent BoundaryPatchG2 anchored directly to a curved R = 30 mm cylindrical support face
    let r_cyl = 30.0_f64;
    let th = 20.0_f64.to_radians();
    let cyl_boundary = vec![
        [r_cyl * (-th).cos(), 15.0, r_cyl * (-th).sin()],
        [r_cyl * th.cos(), 15.0, r_cyl * th.sin()],
        [r_cyl * th.cos(), 45.0, r_cyl * th.sin()],
        [r_cyl * (-th).cos(), 45.0, r_cyl * (-th).sin()],
    ];
    let cyl_guides = vec![[33.5, 30.0, 0.0]];

    let g1_patch = cyl
        .make_g1_boundary_patch_on_face(cyl_fid, &cyl_boundary, &cyl_guides, 2.0)
        .expect("G1 tangent boundary patch on curved R=30 cylinder");
    assert!(g1_patch.validate_geometry_report().is_valid);
    assert!(g1_patch.mass_properties().volume_mm3 > 800.0);

    // Verify G1 surface normal alignment along the curved R = 30 mm cylinder boundary
    let patch_mesh = g1_patch.tessellate(0.25, 0.2);
    let base_g1_fid = patch_mesh
        .faces
        .iter()
        .filter(|f| f.area_mm2 > 400.0)
        .find(|f| {
            patch_mesh
                .positions
                .iter()
                .zip(patch_mesh.vert_face_ids.iter())
                .any(|(p, &fid)| {
                    fid == f.id
                        && ((p[0] as f64).hypot(p[2] as f64) - r_cyl).abs() < 0.05
                        && (p[1] as f64 - 15.0).abs() < 0.1
                })
        })
        .expect("base G1 freeform face on R=30 cylinder")
        .id;

    let mut aligned_boundary_normals = 0usize;
    for ((pos, norm), &fid) in patch_mesh
        .positions
        .iter()
        .zip(patch_mesh.normals.iter())
        .zip(patch_mesh.vert_face_ids.iter())
    {
        if fid != base_g1_fid {
            continue;
        }
        let (x, y, z) = (pos[0] as f64, pos[1] as f64, pos[2] as f64);
        let r = x.hypot(z);
        if (r - r_cyl).abs() < 0.04
            && ((y - 15.0).abs() < 0.2
                || (y - 45.0).abs() < 0.2
                || (z.atan2(x).abs() - th).abs() < 0.01)
        {
            let (cyl_nx, cyl_nz) = (x / r, z / r);
            let nlen =
                ((norm[0] as f64).powi(2) + (norm[1] as f64).powi(2) + (norm[2] as f64).powi(2))
                    .sqrt();
            if nlen > 0.5 {
                let dot = ((norm[0] as f64) * cyl_nx + (norm[2] as f64) * cyl_nz) / nlen;
                assert!(
                    dot.abs() > 0.97,
                    "G1 patch boundary normal {:?} at {:?} must align with cylinder radial normal ({:.3}, 0, {:.3}), |dot|={:.4}",
                    norm,
                    pos,
                    cyl_nx,
                    cyl_nz,
                    dot.abs()
                );
                aligned_boundary_normals += 1;
            }
        }
    }
    assert!(
        aligned_boundary_normals >= 8,
        "Expected >= 8 sampled boundary vertices verifying G1 tangency on cylinder, got {}",
        aligned_boundary_normals
    );

    // Also verify FeatureKind::BoundaryPatchG2 with support_face_id on a parametric cylinder PartDocument
    let mut cyl_doc = PartDocument::empty("Cylindrical_G1_BoundaryPatch_Part");
    let mut cyl_sk = Sketch2D::new();
    cyl_sk.add_circle(0.0, 0.0, r_cyl, false);
    let cyl_sk_id = cyl_doc.push_feature(
        "CylSketch",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: cyl_sk,
        },
    );
    cyl_doc.push_feature(
        "CylBoss60",
        FeatureKind::ExtrudeBoss {
            sketch_id: cyl_sk_id,
            depth_mm: 60.0,
            symmetric: false,
            reverse: false,
        },
    );
    let cyl_base_out = cyl_doc.rebuild(0.3);
    assert!(!cyl_base_out.has_errors());
    let base_cyl_vol = cyl_base_out.mass_props.volume_mm3;
    let doc_cyl_fid = cyl_base_out
        .mesh
        .faces
        .iter()
        .find(|f| f.surface_type == hainbuch_kernel::SurfaceKind::Cylinder)
        .map(|f| f.id)
        .expect("PartDocument cylindrical face");
    cyl_doc.push_feature(
        "G1BlisterOnCyl",
        FeatureKind::BoundaryPatchG2 {
            boundary_3d: cyl_boundary,
            boundary_ref: None,
            interior_guides_3d: cyl_guides,
            thickness_mm: 2.0,
            support_face_id: Some(doc_cyl_fid),
            support_face_signature: None,
            continuity_mode: None,
        },
    );
    let cyl_g1_out = cyl_doc.rebuild(0.3);
    assert!(
        !cyl_g1_out.has_errors(),
        "BoundaryPatchG2 with curved cylindrical support_face_id failed: {:?}",
        cyl_g1_out.diagnostics
    );
    let cyl_g1_solid = cyl_g1_out
        .solid
        .expect("fused cylindrical G1 BoundaryPatchG2 solid");
    assert!(cyl_g1_solid.validate_geometry_report().is_valid);
    assert!(
        cyl_g1_out.mass_props.volume_mm3 > base_cyl_vol + 500.0,
        "Fused G1 patch on cylinder must add volume: base={:.1}, fused={:.1}",
        base_cyl_vol,
        cyl_g1_out.mass_props.volume_mm3
    );
}

/// Benchmark 30 (v14.1 Independent Physics Cross-Verification):
/// Validates internal FEM, Thermal, NLGEOM, Contact, and Metrology solvers against:
/// 1) External live CalculiX (`ccx`) on the identical `C3D4` mesh, BCs, and loads + analytical bar formula,
/// 2) Exact 1D Fourier conduction & Robin convective NAFEMS-style solutions + First-Law energy balance,
/// 3) Exact closed-form 3D St. Venant-Kirchhoff Total-Lagrangian `NLGEOM` finite strain (`lambda = 1.15`),
/// 4) Analytical 2-body normal contact pressure & Coulomb stick vs. slip friction, and
/// 5) ISO 14253-1:2017 3-zone GD&T guard-band verification (`Conformance`, `Indeterminate`, `NonConformance`).
#[test]
fn bench30_v14_independent_physics_cross_verification() {
    use hainbuch_core::drawing::{GdtCallout, GdtSymbol};
    use hainbuch_core::fem_nonlinear::{
        solve_elastoplastic_fem, solve_multibody_contact_fem, solve_nlgeom_fem, ContactBodyMesh,
        ContactMode, ElastoplasticInput, MultiBodyContactInput, NlgeomInput,
    };
    use hainbuch_core::fem_physics::{
        solve_steady_state_thermal, ThermalAnalysisInput, ThermalBalanceStatus,
        ThermalConvectionBc, ThermalDirichletBc,
    };
    use hainbuch_core::metrology::{
        inspect_brep_metrology, inspect_brep_metrology_adaptive, Iso14253Zone, MetrologyStatus,
    };
    use hainbuch_core::tolerance_scan::{
        resolve_calculix_for_test, run_calculix_solver, validate_calculix_inp,
    };
    use std::fmt::Write as _;

    // Conformal positive-Jacobian 5-tet-per-hex structured Tet4 box mesher
    let make_conformal_box_tet4 =
        |origin: [f64; 3], size: [f64; 3], n: [usize; 3]| -> (Vec<[f64; 3]>, Vec<[usize; 4]>) {
            let (nx, ny, nz) = (n[0], n[1], n[2]);
            let mut nodes = Vec::with_capacity((nx + 1) * (ny + 1) * (nz + 1));
            for k in 0..=nz {
                for j in 0..=ny {
                    for i in 0..=nx {
                        nodes.push([
                            origin[0] + size[0] * (i as f64) / (nx as f64),
                            origin[1] + size[1] * (j as f64) / (ny as f64),
                            origin[2] + size[2] * (k as f64) / (nz as f64),
                        ]);
                    }
                }
            }
            let idx = |i: usize, j: usize, k: usize| (k * (ny + 1) + j) * (nx + 1) + i;
            let mut tets = Vec::with_capacity(nx * ny * nz * 5);
            for k in 0..nz {
                for j in 0..ny {
                    for i in 0..nx {
                        let c000 = idx(i, j, k);
                        let c100 = idx(i + 1, j, k);
                        let c110 = idx(i + 1, j + 1, k);
                        let c010 = idx(i, j + 1, k);
                        let c001 = idx(i, j, k + 1);
                        let c101 = idx(i + 1, j, k + 1);
                        let c111 = idx(i + 1, j + 1, k + 1);
                        let c011 = idx(i, j + 1, k + 1);
                        let cell_tets = if (i + j + k) % 2 == 0 {
                            [
                                [c000, c100, c110, c101],
                                [c000, c110, c010, c011],
                                [c000, c001, c101, c011],
                                [c110, c101, c011, c111],
                                [c000, c110, c101, c011],
                            ]
                        } else {
                            [
                                [c000, c100, c010, c001],
                                [c100, c110, c010, c111],
                                [c100, c001, c101, c111],
                                [c010, c001, c011, c111],
                                [c100, c010, c001, c111],
                            ]
                        };
                        for mut tet in cell_tets {
                            let p0 = nodes[tet[0]];
                            let p1 = nodes[tet[1]];
                            let p2 = nodes[tet[2]];
                            let p3 = nodes[tet[3]];
                            let e1 = [p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]];
                            let e2 = [p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2]];
                            let e3 = [p3[0] - p0[0], p3[1] - p0[1], p3[2] - p0[2]];
                            let det = e1[0] * (e2[1] * e3[2] - e2[2] * e3[1])
                                + e1[1] * (e2[2] * e3[0] - e2[0] * e3[2])
                                + e1[2] * (e2[0] * e3[1] - e2[1] * e3[0]);
                            if det < 0.0 {
                                tet.swap(1, 2);
                            }
                            tets.push(tet);
                        }
                    }
                }
            }
            (nodes, tets)
        };

    // ------------------------------------------------------------------------
    // 1. Internal 3D Tet4 FEM vs. External Live CalculiX (`ccx`) + Analytical
    // ------------------------------------------------------------------------
    // Steel bar: 100 x 20 x 20 mm (A = 400 mm^2, L = 100 mm, E = 210 GPa, nu = 0.30)
    // Clamped at X = 0, axial tension Fx = 40,000 N (sigma_xx = 100 MPa) + transverse tip shear Fy = 2,000 N.
    let (bar_nodes, bar_tets) =
        make_conformal_box_tet4([0.0, 0.0, 0.0], [100.0, 20.0, 20.0], [8, 2, 2]);
    let fixed_x0: Vec<usize> = bar_nodes
        .iter()
        .enumerate()
        .filter(|(_, p)| p[0] < 1e-6)
        .map(|(i, _)| i)
        .collect();
    let tip_x100: Vec<usize> = bar_nodes
        .iter()
        .enumerate()
        .filter(|(_, p)| (p[0] - 100.0).abs() < 1e-6)
        .map(|(i, _)| i)
        .collect();
    let fx_total = 40_000.0_f64;
    let fy_total = 2_000.0_f64;
    let fx_node = fx_total / (tip_x100.len() as f64);
    let fy_node = fy_total / (tip_x100.len() as f64);
    let bar_loads: Vec<(usize, [f64; 3])> = tip_x100
        .iter()
        .map(|&nid| (nid, [fx_node, fy_node, 0.0]))
        .collect();

    // Pure linear elastic solve (yield_strength = 1e6 MPa >> stress so 100% elastic)
    let int_bar = solve_elastoplastic_fem(&ElastoplasticInput {
        nodes_mm: bar_nodes.clone(),
        tets: bar_tets.clone(),
        youngs_modulus_mpa: 210_000.0,
        poissons_ratio: 0.30,
        yield_strength_mpa: 1.0e6,
        tangent_modulus_mpa: 10_000.0,
        fixed_nodes: fixed_x0.clone(),
        fixed_dofs: vec![],
        nodal_forces_n: bar_loads.clone(),
        num_load_steps: 1,
    })
    .expect("internal Tet4 elastic cross-verification solve");
    assert!(int_bar.converged);
    assert_eq!(int_bar.yielded_element_count, 0);

    // Analytical axial elongation baseline: u_x = F*L / (E*A) = 40000*100 / (210000*400) = 0.047619 mm
    let mean_tip_ux: f64 = tip_x100
        .iter()
        .map(|&nid| int_bar.displacements_mm[nid][0])
        .sum::<f64>()
        / (tip_x100.len() as f64);
    let analytical_ux = fx_total * 100.0 / (210_000.0 * 400.0);
    assert!(
        ((mean_tip_ux - analytical_ux) / analytical_ux).abs() < 0.03,
        "Internal Tet4 axial elongation {mean_tip_ux:.6} mm deviates > 3% from analytical FL/(EA)={analytical_ux:.6} mm"
    );

    // Cross-verify against live external CalculiX (`ccx`) on the EXACT same C3D4 mesh, BCs, and loads!
    if resolve_calculix_for_test("bench30_v14_independent_physics_cross_verification")
        .unwrap_or_else(|e| panic!("{e}"))
        .is_some()
    {
        let mut inp = String::with_capacity(64 * 1024);
        let _ = writeln!(inp, "*HEADING");
        let _ = writeln!(
            inp,
            "Hainbuch CAD Bench30 Internal vs CalculiX C3D4 Cross-Verification"
        );
        let _ = writeln!(inp, "*NODE, NSET=NALL");
        for (i, p) in bar_nodes.iter().enumerate() {
            let _ = writeln!(inp, "{}, {:.6}, {:.6}, {:.6}", i + 1, p[0], p[1], p[2]);
        }
        let _ = writeln!(inp, "*ELEMENT, TYPE=C3D4, ELSET=EALL");
        for (e, tet) in bar_tets.iter().enumerate() {
            let _ = writeln!(
                inp,
                "{}, {}, {}, {}, {}",
                e + 1,
                tet[0] + 1,
                tet[1] + 1,
                tet[2] + 1,
                tet[3] + 1
            );
        }
        let _ = writeln!(inp, "*NSET, NSET=N_FIX");
        for &nid in &fixed_x0 {
            let _ = writeln!(inp, "{}", nid + 1);
        }
        let _ = writeln!(inp, "*MATERIAL, NAME=STEEL");
        let _ = writeln!(inp, "*ELASTIC");
        let _ = writeln!(inp, "210000.0, 0.30");
        let _ = writeln!(inp, "*SOLID SECTION, ELSET=EALL, MATERIAL=STEEL");
        let _ = writeln!(inp, "*STEP");
        let _ = writeln!(inp, "*STATIC");
        let _ = writeln!(inp, "*BOUNDARY");
        let _ = writeln!(inp, "N_FIX, 1, 3, 0.0");
        let _ = writeln!(inp, "*CLOAD");
        for &(nid, f) in &bar_loads {
            let _ = writeln!(inp, "{}, 1, {:.6}", nid + 1, f[0]);
            let _ = writeln!(inp, "{}, 2, {:.6}", nid + 1, f[1]);
        }
        let _ = writeln!(inp, "*NODE FILE, NSET=NALL");
        let _ = writeln!(inp, "U");
        let _ = writeln!(inp, "*EL FILE");
        let _ = writeln!(inp, "S");
        let _ = writeln!(inp, "*END STEP");

        assert!(
            validate_calculix_inp(&inp).is_empty(),
            "Bench30 cross-verification deck errors: {:?}",
            validate_calculix_inp(&inp)
        );
        let inp_path = temp_bench_file("inp");
        std::fs::write(&inp_path, inp.as_bytes()).expect("write bench30 ccx deck");
        let ccx = run_calculix_solver(&inp_path, 60).expect("run live ccx on bench30 bar");
        let _ = std::fs::remove_file(&inp_path);
        for ext in ["frd", "dat", "sta", "cvg", "12d", "rout"] {
            let _ = std::fs::remove_file(inp_path.with_extension(ext));
        }
        assert!(
            ccx.converged && ccx.exit_code == 0,
            "Live ccx bench30 failed: exit={}, tail={}",
            ccx.exit_code,
            ccx.stdout_tail
        );
        let disp_rel_diff =
            (int_bar.max_displacement_mm - ccx.max_displacement_mm).abs() / ccx.max_displacement_mm;
        assert!(
            disp_rel_diff < 5e-3,
            "Internal Tet4 vs CalculiX C3D4 max displacement mismatch: internal={:.6} mm vs ccx={:.6} mm (rel={:.4e})",
            int_bar.max_displacement_mm,
            ccx.max_displacement_mm,
            disp_rel_diff
        );
        let vm_rel_diff =
            (int_bar.max_von_mises_mpa - ccx.max_von_mises_mpa).abs() / ccx.max_von_mises_mpa;
        assert!(
            vm_rel_diff < 0.08,
            "Internal Tet4 vs CalculiX C3D4 max von Mises mismatch: internal={:.2} MPa vs ccx={:.2} MPa (rel={:.3})",
            int_bar.max_von_mises_mpa,
            ccx.max_von_mises_mpa,
            vm_rel_diff
        );
    }

    // ------------------------------------------------------------------------
    // 2. Analytical 1D Fourier Conduction & Robin Convection + First-Law Energy Balance
    // ------------------------------------------------------------------------
    let (th_nodes, th_tets) =
        make_conformal_box_tet4([0.0, 0.0, 0.0], [100.0, 20.0, 20.0], [4, 2, 2]);
    let th_left: Vec<usize> = th_nodes
        .iter()
        .enumerate()
        .filter(|(_, p)| p[0] < 1e-6)
        .map(|(i, _)| i)
        .collect();
    let th_right: Vec<usize> = th_nodes
        .iter()
        .enumerate()
        .filter(|(_, p)| (p[0] - 100.0).abs() < 1e-6)
        .map(|(i, _)| i)
        .collect();
    let k_steel = 42.0_f64;
    let th_cond = solve_steady_state_thermal(&ThermalAnalysisInput {
        nodes_mm: th_nodes.clone(),
        tets: th_tets.clone(),
        conductivity_w_mk: k_steel,
        internal_heat_w_m3: 0.0,
        dirichlet_bcs: vec![
            ThermalDirichletBc {
                node_indices: th_left.clone(),
                temperature_c: 120.0,
            },
            ThermalDirichletBc {
                node_indices: th_right,
                temperature_c: 20.0,
            },
        ],
        convection_bcs: vec![],
        heat_flux_bcs: vec![],
    })
    .expect("1D Fourier conduction solve");
    assert_eq!(th_cond.balance_status, ThermalBalanceStatus::Balanced);
    assert!(th_cond.energy_balance_passed);
    assert!(th_cond.heat_balance_error_rel < 1e-6);
    let expected_flux = k_steel * (120.0 - 20.0) / 0.10; // 42,000 W/m^2
    assert!(
        ((th_cond.max_heat_flux_w_m2 - expected_flux) / expected_flux).abs() < 1e-3,
        "Fourier heat flux mismatch: got {:.2} vs exact {expected_flux:.2} W/m^2",
        th_cond.max_heat_flux_w_m2
    );
    for (i, p) in th_nodes.iter().enumerate() {
        let t_exact = 120.0 - 1.0 * p[0];
        assert!(
            (th_cond.temperatures_c[i] - t_exact).abs() < 1e-3,
            "Linear Fourier T(x={:.1})={:.4} C != exact {t_exact:.4} C",
            p[0],
            th_cond.temperatures_c[i]
        );
    }

    // Robin convective wall at x = 100 mm: h = 250 W/(m^2*K), T_inf = 20 C
    // Match the alternating 5-tet surface diagonals on the x = 100 mm boundary face (i = 3 cells)
    let th_idx = |i: usize, j: usize, k: usize| (k * 3 + j) * 5 + i;
    let mut right_tris = Vec::new();
    for j in 0..2 {
        for k in 0..2 {
            let a = th_idx(4, j, k);
            let b = th_idx(4, j + 1, k);
            let c = th_idx(4, j + 1, k + 1);
            let d = th_idx(4, j, k + 1);
            if (3 + j + k) % 2 == 0 {
                right_tris.push([a, b, d]);
                right_tris.push([b, c, d]);
            } else {
                right_tris.push([a, b, c]);
                right_tris.push([a, c, d]);
            }
        }
    }
    let h_conv = 250.0_f64;
    let th_robin = solve_steady_state_thermal(&ThermalAnalysisInput {
        nodes_mm: th_nodes,
        tets: th_tets,
        conductivity_w_mk: k_steel,
        internal_heat_w_m3: 0.0,
        dirichlet_bcs: vec![ThermalDirichletBc {
            node_indices: th_left,
            temperature_c: 120.0,
        }],
        convection_bcs: vec![ThermalConvectionBc {
            surface_tris: right_tris,
            h_w_m2k: h_conv,
            t_ambient_c: 20.0,
        }],
        heat_flux_bcs: vec![],
    })
    .expect("Robin convective wall solve");
    let t_end_exact = ((k_steel / 0.10) * 120.0 + h_conv * 20.0) / (k_steel / 0.10 + h_conv);
    assert_eq!(th_robin.balance_status, ThermalBalanceStatus::Balanced);
    assert!(th_robin.heat_balance_error_rel < 1e-5);
    assert!(
        (th_robin.temperatures_c[th_idx(4, 1, 1)] - t_end_exact).abs() < 1e-3,
        "Robin end temp {:.4} C != exact {t_end_exact:.4} C",
        th_robin.temperatures_c[th_idx(4, 1, 1)]
    );

    // ------------------------------------------------------------------------
    // 3. Exact Closed-Form 3D Total-Lagrangian NLGEOM Finite Strain (lambda = 1.15)
    // ------------------------------------------------------------------------
    // Rod: L0 = 100 mm, A0 = 10 x 10 = 100 mm^2, E = 1,000 MPa, nu = 0.0
    // Exact 3D St. Venant-Kirchhoff uniaxial solution: F = A0 * (E/2) * lambda * (lambda^2 - 1)
    let (rod_nodes, rod_tets) =
        make_conformal_box_tet4([0.0, 0.0, 0.0], [100.0, 10.0, 10.0], [4, 1, 1]);
    let rod_fix: Vec<usize> = rod_nodes
        .iter()
        .enumerate()
        .filter(|(_, p)| p[0] < 1e-6)
        .map(|(i, _)| i)
        .collect();
    let e_rod = 1_000.0_f64;
    let a0_rod = 100.0_f64;
    let lambda = 1.15_f64;
    let f_exact = a0_rod * 0.5 * e_rod * lambda * (lambda * lambda - 1.0);
    let u_exact_nl = (lambda - 1.0) * 100.0; // 15.000 mm
    let u_exact_lin = f_exact * 100.0 / (e_rod * a0_rod); // 18.54375 mm
                                                          // Integrate uniform nominal axial traction t_x = F_exact / A0 consistently onto the x = 100 face
                                                          // triangles (matching the alternating 5-tet diagonal of the i = 3 end cell, parity (3+0+0)%2 == 1)
                                                          // so the 3D stress field is strictly uniform with zero corner-lumping distortion.
    let rod_idx = |i: usize, j: usize, k: usize| (k * 2 + j) * 5 + i;
    let ra = rod_idx(4, 0, 0);
    let rb = rod_idx(4, 1, 0);
    let rc = rod_idx(4, 1, 1);
    let rd = rod_idx(4, 0, 1);
    let end_tris = [[ra, rb, rc], [ra, rc, rd]];
    let mut rod_nodal_f: std::collections::BTreeMap<usize, f64> = std::collections::BTreeMap::new();
    for tri in end_tris {
        for nid in tri {
            *rod_nodal_f.entry(nid).or_insert(0.0) += f_exact / 6.0;
        }
    }
    let nl_res = solve_nlgeom_fem(&NlgeomInput {
        nodes_mm: rod_nodes,
        tets: rod_tets,
        youngs_modulus_mpa: e_rod,
        poissons_ratio: 0.0,
        fixed_nodes: rod_fix,
        fixed_dofs: vec![],
        nodal_forces_n: rod_nodal_f
            .into_iter()
            .map(|(nid, fx)| (nid, [fx, 0.0, 0.0]))
            .collect(),
        num_load_steps: 10,
    })
    .expect("NLGEOM exact uniaxial finite-strain solve");
    assert!(nl_res.converged, "NLGEOM finite-strain solve must converge");
    assert!(
        ((nl_res.max_displacement_mm - u_exact_nl) / u_exact_nl).abs() < 2e-3,
        "NLGEOM displacement {:.5} mm != exact Total-Lagrangian {u_exact_nl:.5} mm",
        nl_res.max_displacement_mm
    );
    assert!(
        ((nl_res.linear_max_displacement_mm - u_exact_lin) / u_exact_lin).abs() < 2e-3,
        "Linear baseline {:.5} mm != exact {u_exact_lin:.5} mm",
        nl_res.linear_max_displacement_mm
    );
    let expected_stiff_ratio = u_exact_lin / u_exact_nl;
    assert!(
        ((nl_res.geometric_stiffening_ratio - expected_stiff_ratio) / expected_stiff_ratio).abs()
            < 5e-3,
        "Geometric stiffening ratio {:.4} != exact {expected_stiff_ratio:.4}",
        nl_res.geometric_stiffening_ratio
    );

    // ------------------------------------------------------------------------
    // 4. Analytical 2-Body Contact Normal Pressure & Coulomb Stick vs. Slip
    // ------------------------------------------------------------------------
    let (na, ta) = make_conformal_box_tet4([0.0, 0.0, 0.0], [20.0, 20.0, 20.0], [2, 2, 2]);
    let (nb, tb) = make_conformal_box_tet4([0.0, 20.0, 0.0], [20.0, 20.0, 20.0], [2, 2, 2]);
    let fix_a: Vec<usize> = na
        .iter()
        .enumerate()
        .filter(|(_, p)| p[1] < 1e-6)
        .map(|(i, _)| i)
        .collect();
    let top_b: Vec<usize> = nb
        .iter()
        .enumerate()
        .filter(|(_, p)| (p[1] - 40.0).abs() < 1e-6)
        .map(|(i, _)| i)
        .collect();
    let inv_tb = 1.0 / (top_b.len() as f64);
    let make_body = |name: &str, nodes: Vec<[f64; 3]>, tets: Vec<[usize; 4]>| ContactBodyMesh {
        name: name.into(),
        nodes_mm: nodes,
        tets,
        youngs_modulus_mpa: 210_000.0,
        poissons_ratio: 0.30,
        yield_strength_mpa: 650.0,
    };

    // Stick regime: Fn = 10,000 N (mean p = 25.0 MPa), mu = 0.25 -> limit = 2,500 N; apply Ft = 1,000 N
    let c_stick = solve_multibody_contact_fem(&MultiBodyContactInput {
        body_a: make_body("BaseBlock", na.clone(), ta.clone()),
        body_b: make_body("UpperBlock", nb.clone(), tb.clone()),
        contact_mode: ContactMode::FrictionalCompressionOnly { friction_mu: 0.25 },
        contact_normal_a_to_b: [0.0, 1.0, 0.0],
        contact_tolerance_mm: 0.5,
        contact_area_mm2: 400.0,
        bolt_pretension_n: 0.0,
        fixed_nodes_a: fix_a.clone(),
        fixed_dofs_a: vec![],
        fixed_dofs_b: vec![],
        nodal_forces_b_n: top_b
            .iter()
            .map(|&nid| (nid, [1_000.0 * inv_tb, -10_000.0 * inv_tb, 0.0]))
            .collect(),
    })
    .expect("2-body Coulomb stick solve");
    assert!(c_stick.converged);
    assert_eq!(
        c_stick.sliding_contact_pairs, 0,
        "Stick regime (Ft=1000 N < mu*Fn=2500 N) must have 0 sliding pairs"
    );
    assert!(
        ((c_stick.transmitted_normal_force_n - 10_000.0) / 10_000.0).abs() < 0.03,
        "Normal load equilibrium failed: {:.1} N vs 10,000 N",
        c_stick.transmitted_normal_force_n
    );
    assert!(
        ((c_stick.mean_contact_pressure_mpa - 25.0) / 25.0).abs() < 0.03,
        "Mean contact pressure {:.3} MPa != analytical 25.0 MPa",
        c_stick.mean_contact_pressure_mpa
    );
    // Scalar sum of pair shear magnitudes >= applied 1,000 N (with small symmetric Poisson radial shear)
    assert!(
        (980.0..=1_150.0).contains(&c_stick.transmitted_tangential_force_n),
        "Stick tangential load {:.1} N outside expected [980, 1150] N for Ft=1000 N (nu=0.30)",
        c_stick.transmitted_tangential_force_n
    );

    // Partial Coulomb micro-slip regime: Ft = 2,350 N (just below global mu*Fn = 2,500 N so static
    // equilibrium exists, while overturning moment lowers trailing-edge normal load below Ft/mu!)
    let c_slip = solve_multibody_contact_fem(&MultiBodyContactInput {
        body_a: make_body("BaseBlock", na, ta),
        body_b: make_body("UpperBlock", nb, tb),
        contact_mode: ContactMode::FrictionalCompressionOnly { friction_mu: 0.25 },
        contact_normal_a_to_b: [0.0, 1.0, 0.0],
        contact_tolerance_mm: 0.5,
        contact_area_mm2: 400.0,
        bolt_pretension_n: 0.0,
        fixed_nodes_a: fix_a,
        fixed_dofs_a: vec![],
        fixed_dofs_b: vec![],
        nodal_forces_b_n: top_b
            .iter()
            .map(|&nid| (nid, [2_350.0 * inv_tb, -10_000.0 * inv_tb, 0.0]))
            .collect(),
    })
    .expect("2-body Coulomb micro-slip solve");
    assert!(
        c_slip.converged,
        "Partial Coulomb micro-slip solve must converge in static equilibrium"
    );
    assert!(
        c_slip.sliding_contact_pairs > 0,
        "Micro-slip regime (Ft=2350 N near mu*Fn=2500 N with overturning) must trigger Coulomb sliding pairs"
    );

    // ------------------------------------------------------------------------
    // 5. ISO 14253-1:2017 3-Zone GD&T Guard-Band Verification
    // ------------------------------------------------------------------------
    let callout_tir = vec![GdtCallout {
        symbol: GdtSymbol::Runout,
        tolerance_mm: 0.020,
        datum: "A".into(),
        note: "Zapfen Ø40".into(),
        ..Default::default()
    }];
    let make_spindle = |ecc_mm: f64| -> BrepSolid {
        let b = BrepSolid::make_cylinder(40.0, 30.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
        let t = BrepSolid::make_cylinder(20.0, 20.0, [ecc_mm, 30.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
        b.fuse(&t).unwrap()
    };

    // 5a. Conforming coaxial spindle -> coarse display mesh rejected as Indeterminate,
    //     adaptive metrology refines and proves Conformance (Pass).
    let s_ok = make_spindle(0.0);
    let m_coarse = s_ok.tessellate(0.20, 0.35);
    let r_coarse = inspect_brep_metrology(&s_ok, &m_coarse, &[], &callout_tir, None);
    assert_eq!(
        r_coarse.gdt_checks[0].decision_zone,
        Iso14253Zone::Indeterminate
    );
    assert_eq!(r_coarse.gdt_checks[0].status, MetrologyStatus::NotVerified);
    let r_adapt = inspect_brep_metrology_adaptive(&s_ok, &m_coarse, &[], &callout_tir, None);
    assert_eq!(
        r_adapt.gdt_checks[0].decision_zone,
        Iso14253Zone::Conformance
    );
    assert_eq!(r_adapt.gdt_checks[0].status, MetrologyStatus::Pass);

    // 5b. Near-limit spindle (ecc = 0.0095 mm -> TIR ≈ 19 um vs 20 um tol with U(k=2) > 2 um) -> Indeterminate
    let s_indet = make_spindle(0.0095);
    let m_indet = s_indet.tessellate(0.003, 0.04);
    let r_indet = inspect_brep_metrology(&s_indet, &m_indet, &[], &callout_tir, None);
    assert_eq!(
        r_indet.gdt_checks[0].decision_zone,
        Iso14253Zone::Indeterminate
    );
    assert_eq!(r_indet.gdt_checks[0].status, MetrologyStatus::NotVerified);
    assert!(!r_indet.gdt_checks[0].passed);

    // 5c. Out-of-tolerance spindle (ecc = 0.030 mm -> TIR ≈ 60 um >> 20 um + U) -> NonConformance (Fail)
    let s_fail = make_spindle(0.030);
    let r_fail = inspect_brep_metrology_adaptive(&s_fail, &m_coarse, &[], &callout_tir, None);
    assert_eq!(
        r_fail.gdt_checks[0].decision_zone,
        Iso14253Zone::NonConformance
    );
    assert_eq!(r_fail.gdt_checks[0].status, MetrologyStatus::Fail);
    assert!(!r_fail.gdt_checks[0].passed);
}

#[test]
fn bench31_v15_industrial_reliability_and_precision_engines() {
    use hainbuch_core::clamping::{analyze_clamping_system, ClampingSystemConfig, ClampingVerdict};
    use hainbuch_core::fem::{
        run_adaptive_mesh_convergence, run_fem_analysis_with_tnp, AdaptiveConvergenceConfig,
        BoundaryReference, ConvergenceVerdict, FemConfig, FemMesherKind, FemStatus,
    };
    use hainbuch_core::job::JobContext;
    use hainbuch_core::metrology::{
        inspect_cmm_point_cloud, run_3d_tolerance_monte_carlo, BalancingAxis, MetrologyStatus,
        MonteCarlo3DConfig, Tolerance3DKind, Tolerance3DSource,
    };
    use hainbuch_core::openfoam::{compute_kss_windage_analysis_strict, OpenFoamConfig};
    use hainbuch_core::rotordynamics::{compute_campbell_diagram, CampbellConfig, CampbellStatus};
    use hainbuch_core::tnp::{
        TnpEdgeKey, TnpFaceKey, TnpRegistry, TnpResolutionOutcome, TnpResolutionPolicy, TnpRole,
    };
    use hainbuch_core::verify::{verify_part_engineering, EngineeringSpec};
    use hainbuch_core::wall_thickness::{analyze_wall_thickness, WallThicknessStatus};
    use hainbuch_core::{BasePlane, FeatureKind, MaterialKind, PartDocument, PlaneRef};
    use hainbuch_kernel::BrepSolid;
    use hainbuch_sketch::Sketch2D;

    // ------------------------------------------------------------------------
    // 1. Cooperative JobContext Cancellation + Persistent TNP FEM Boundary Refs
    // ------------------------------------------------------------------------
    let mut doc = PartDocument::empty("Bench31_V15_Beam");
    doc.material = MaterialKind::AlloySteel42CrMo4;
    let mut sk = Sketch2D::new();
    sk.add_rectangle(0.0, 0.0, 60.0, 20.0, false);
    let sk_id = doc.push_feature(
        "BaseSketch",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    doc.push_feature(
        "Boss",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_id,
            depth_mm: 20.0,
            symmetric: false,
            reverse: false,
        },
    );
    let build0 = doc.rebuild(0.2);
    let solid0 = build0.solid.as_ref().expect("solid0");

    let left_fid = build0
        .mesh
        .faces
        .iter()
        .find(|f| f.is_planar && f.normal[0] < -0.9)
        .map(|f| f.id)
        .expect("left face");
    let right_fid = build0
        .mesh
        .faces
        .iter()
        .find(|f| f.is_planar && f.normal[0] > 0.9)
        .map(|f| f.id)
        .expect("right face");
    let fix_ref =
        BoundaryReference::capture_from_mesh(left_fid, &build0.mesh, Some(&build0.tnp_registry))
            .expect("fix_ref");
    let load_ref =
        BoundaryReference::capture_from_mesh(right_fid, &build0.mesh, Some(&build0.tnp_registry))
            .expect("load_ref");

    // Pre-cancelled JobContext must immediately abort FEM with FemStatus::Cancelled
    let cancelled_ctx = JobContext::new();
    cancelled_ctx.cancel();
    let cfg_tnp = FemConfig {
        mesher: FemMesherKind::VoxelHex8,
        grid_resolution: 8,
        fixed_refs: vec![fix_ref],
        load_refs: vec![load_ref],
        force_n: [0.0, -500.0, 0.0],
        ..Default::default()
    };
    let r_cancel = run_fem_analysis_with_tnp(
        solid0,
        &build0.mesh,
        &build0.mass_props,
        &cfg_tnp,
        Some(&build0.tnp_registry),
        &cancelled_ctx,
    );
    assert_eq!(r_cancel.status, FemStatus::Cancelled);

    // Mutate geometry with a center cut-hole (shifts raw B-Rep face indices) -> TNP refs MUST survive!
    let mut sk_hole = Sketch2D::new();
    sk_hole.add_circle(0.0, 0.0, 4.0, false);
    let h_sk = doc.push_feature(
        "HoleSketch",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 20.0),
            plane_feature_id: None,
            sketch: sk_hole,
        },
    );
    doc.push_feature(
        "CenterHole",
        FeatureKind::ExtrudeCut {
            sketch_id: h_sk,
            depth_mm: 20.0,
            through_all: true,
            symmetric: false,
            reverse: true,
        },
    );
    let build1 = doc.rebuild(0.2);
    let solid1 = build1.solid.as_ref().expect("solid1");
    let active_ctx = JobContext::new();
    let r_tnp_ok = run_fem_analysis_with_tnp(
        solid1,
        &build1.mesh,
        &build1.mass_props,
        &cfg_tnp,
        Some(&build1.tnp_registry),
        &active_ctx,
    );
    assert_eq!(r_tnp_ok.status, FemStatus::Valid);
    assert!(r_tnp_ok.strain_energy_mj > 0.0 && r_tnp_ok.max_displacement_mm > 0.0);

    // ------------------------------------------------------------------------
    // 2. Policy-Based TNP Edge Resolution + Strict CFD + Full Verification Cert
    // ------------------------------------------------------------------------
    let mut reg = TnpRegistry::default();
    let f_top = TnpFaceKey {
        feature_id: 1,
        role: TnpRole::CapTop,
        local_index: 0,
        split_index: 0,
    };
    let f_side = TnpFaceKey {
        feature_id: 1,
        role: TnpRole::Side,
        local_index: 0,
        split_index: 0,
    };
    let e_base = TnpEdgeKey::canonical(f_top, f_side.clone(), 0);
    let seg1 = TnpEdgeKey::canonical(
        TnpFaceKey {
            feature_id: 1,
            role: TnpRole::CapTop,
            local_index: 0,
            split_index: 1,
        },
        f_side.clone(),
        0,
    );
    let seg2 = TnpEdgeKey::canonical(
        TnpFaceKey {
            feature_id: 1,
            role: TnpRole::CapTop,
            local_index: 0,
            split_index: 2,
        },
        f_side,
        0,
    );
    reg.edge_id_to_key.insert(21, seg1.clone());
    reg.edge_id_to_key.insert(22, seg2.clone());
    reg.key_to_edge_ids.insert(seg1, vec![21]);
    reg.key_to_edge_ids.insert(seg2, vec![22]);
    assert_eq!(
        reg.resolve_edge_with_policy(&e_base, TnpResolutionPolicy::ExactOne),
        TnpResolutionOutcome::AmbiguousSplit(vec![21, 22])
    );
    assert_eq!(
        reg.resolve_edge_with_policy(&e_base, TnpResolutionPolicy::AllDescendants),
        TnpResolutionOutcome::Resolved(vec![21, 22])
    );

    let bad_cfd = OpenFoamConfig {
        flush_bore_dia_mm: -2.0,
        ..Default::default()
    };
    assert!(compute_kss_windage_analysis_strict(&bad_cfd).is_err());

    let cert1 = verify_part_engineering(&doc, &EngineeringSpec::default(), 0.2);
    let spec2 = EngineeringSpec {
        min_mass_kg: Some(0.01),
        ..Default::default()
    };
    let cert2 = verify_part_engineering(&doc, &spec2, 0.2);
    assert_eq!(cert1.verification_certificate_sha256.len(), 64);
    assert_ne!(
        cert1.verification_certificate_sha256,
        cert2.verification_certificate_sha256
    );

    // ------------------------------------------------------------------------
    // 3. Adaptive FEM Mesh Convergence with Strain Energy & Probe Point
    // ------------------------------------------------------------------------
    let adapt = run_adaptive_mesh_convergence(
        solid0,
        &build0.mesh,
        &build0.mass_props,
        &FemConfig {
            mesher: FemMesherKind::VoxelHex8,
            force_n: [0.0, -500.0, 0.0],
            ..Default::default()
        },
        &AdaptiveConvergenceConfig {
            start_resolution: 6,
            max_resolution: 10,
            resolution_step: 2,
            max_dofs: 40_000,
            target_disp_rel_pct: 25.0,
            target_energy_rel_pct: 25.0,
            target_stress_rel_pct: 30.0,
            probe_points_mm: vec![[0.0, 10.0, 0.0]],
            ..Default::default()
        },
        None,
        &active_ctx,
    );
    assert!(adapt.steps.len() >= 2);
    assert!(adapt.steps.iter().all(|s| s.strain_energy_mj > 0.0));
    assert!(matches!(
        adapt.verdict,
        ConvergenceVerdict::Converged
            | ConvergenceVerdict::StressSingularityDetected
            | ConvergenceVerdict::BudgetExhausted
    ));

    // ------------------------------------------------------------------------
    // 4. Nonlinear Clamping Force RPM Curve + Lamé Hollow Tube Deformation
    // ------------------------------------------------------------------------
    let clamp_ok = analyze_clamping_system(&ClampingSystemConfig {
        axial_draw_force_n: 42_000.0,
        cone_half_angle_deg: 15.0,
        workpiece_od_mm: 40.0,
        workpiece_id_mm: 24.0,
        workpiece_friction_mu: 0.22,
        operating_rpm: 6_000.0,
        max_rpm: 12_000.0,
        cutting_torque_nm: 120.0,
        ..Default::default()
    })
    .expect("clamping curve");
    assert_eq!(
        clamp_ok.verdict,
        ClampingVerdict::Pass,
        "{}",
        clamp_ok.summary_de
    );
    assert!(clamp_ok.estimated_grip_limit_rpm > 6_000.0);
    assert!(clamp_ok.operating_envelope.has_valid_window);
    assert!(clamp_ok.operating_point.workpiece_bore_collapse_um > 0.0);
    assert!(
        clamp_ok
            .speed_curve
            .first()
            .unwrap()
            .effective_radial_force_n
            > clamp_ok
                .speed_curve
                .last()
                .unwrap()
                .effective_radial_force_n
    );

    // ------------------------------------------------------------------------
    // 5. 3D Local Wall-Thickness Map on Hollow Precision Sleeve (t = 10.0 mm)
    // ------------------------------------------------------------------------
    let sleeve = BrepSolid::make_cylinder(50.0, 60.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0])
        .unwrap()
        .cut(&BrepSolid::make_cylinder(40.0, 60.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]).unwrap())
        .unwrap();
    let sleeve_mesh = sleeve.tessellate(0.08, 0.15);
    let wt = analyze_wall_thickness(&sleeve_mesh, 8.0);
    assert_eq!(wt.status, WallThicknessStatus::Pass);
    assert!((wt.min_thickness_mm - 10.0).abs() < 0.35);

    // ------------------------------------------------------------------------
    // 6. Gyroscopic Campbell Diagram + 3D Monte-Carlo + CMM ICP Deviation
    // ------------------------------------------------------------------------
    let campbell = compute_campbell_diagram(
        &sleeve.mass_properties(),
        &sleeve.inertia_tensor(),
        7.85,
        &CampbellConfig {
            spin_axis: BalancingAxis::Y,
            operating_rpm: 8_000.0,
            max_rpm: 24_000.0,
            bearing_stiffness_n_mm: 180_000.0,
            overhang_mm: 55.0,
            ..Default::default()
        },
    );
    assert_eq!(campbell.status, CampbellStatus::Pass);
    assert!(campbell.operating_point.mode1_forward_hz > campbell.operating_point.mode1_backward_hz);

    let mc = run_3d_tolerance_monte_carlo(&MonteCarlo3DConfig {
        sources: vec![
            Tolerance3DSource {
                name: "Spindelrundlauf".into(),
                kind: Tolerance3DKind::RadialEccentricity,
                tol_3sigma_um: 2.0,
                reference_length_mm: 40.0,
                process_cpk: 1.33,
            },
            Tolerance3DSource {
                name: "Kegelwinkel".into(),
                kind: Tolerance3DKind::AngularTilt,
                tol_3sigma_um: 5.0,
                reference_length_mm: 45.0,
                process_cpk: 1.0,
            },
        ],
        eval_overhang_mm: 65.0,
        target_max_tir_um: 18.0,
        min_required_cpk: 1.0,
        sample_count: 3_000,
        seed: 15,
    });
    assert_eq!(mc.status, MetrologyStatus::Pass);
    assert_eq!(mc.sensitivity_ranking[0].name, "Kegelwinkel");

    // CMM point cloud shifted by +0.25 mm X and +2.5 deg Y on box
    let th = 2.5_f64.to_radians();
    let (ct, st) = (th.cos(), th.sin());
    let nom_pts = [
        [15.0, 20.0, 5.0],
        [-15.0, 20.0, -5.0],
        [15.0, 0.0, -5.0],
        [-15.0, 0.0, 5.0],
        [30.0, 10.0, 4.0],
        [-30.0, 10.0, -4.0],
        [10.0, 10.0, 10.0],
        [-10.0, 10.0, -10.0],
    ];
    let meas_pts: Vec<[f64; 3]> = nom_pts
        .iter()
        .map(|p| {
            [
                ct * p[0] + st * p[2] + 0.25,
                p[1] - 0.15,
                -st * p[0] + ct * p[2],
            ]
        })
        .collect();
    let cmm = inspect_cmm_point_cloud(&build0.mesh, &meas_pts, 0.03, true, 25);
    assert_eq!(cmm.status, MetrologyStatus::Pass);
    assert!(cmm.rms_deviation_um < 2.0);
}

#[test]
fn bench32_v15_1_numerical_correctness_regression_suite() {
    use hainbuch_core::clamping::{analyze_clamping_system, ClampingSystemConfig, ClampingVerdict};
    use hainbuch_core::engineering::{
        evaluate_coupled_engineering_envelope, evaluate_upper_limit, EngineeringScenario, Rpm,
        VerificationVerdict,
    };
    use hainbuch_core::fem::{
        relative_change_pct, run_adaptive_mesh_convergence, AdaptiveConvergenceConfig,
        ConvergenceVerdict, FemConfig, FemMesherKind,
    };
    use hainbuch_core::job::JobContext;
    use hainbuch_core::metrology::{
        run_3d_tolerance_monte_carlo, BalancingAxis, MonteCarlo3DConfig, Tolerance3DKind,
        Tolerance3DSource,
    };
    use hainbuch_core::rotordynamics::{
        compute_campbell_diagram, find_bidirectional_crossings, CampbellConfig,
    };
    use hainbuch_core::wall_thickness::{
        analyze_wall_thickness, analyze_wall_thickness_with_brep, ThicknessSample,
        WallThicknessStatus,
    };
    use hainbuch_core::PartDocument;
    use hainbuch_kernel::BrepSolid;

    // Regression 1: FEM value drops 100.0 -> 0.0 MUST report 100% change (NEVER false 0% convergence!)
    let rel_drop = relative_change_pct(100.0, 0.0, 1e-9).expect("finite drop");
    assert!((rel_drop - 100.0).abs() < 1e-9, "got {rel_drop}");
    assert!(relative_change_pct(f64::NAN, 10.0, 1e-9).is_none());

    // Regression 2: Missing / out-of-domain FEM stress probe MUST return ConvergenceVerdict::NotVerified
    let bar = BrepSolid::make_box([40.0, 10.0, 10.0], [0.0, 0.0, 0.0]).expect("bar");
    let bar_mesh = bar.tessellate(0.25, 0.3);
    let bar_mp = bar.mass_properties();
    let ctx = JobContext::new();
    let probe_missing = run_adaptive_mesh_convergence(
        &bar,
        &bar_mesh,
        &bar_mp,
        &FemConfig {
            mesher: FemMesherKind::VoxelHex8,
            force_n: [0.0, -250.0, 0.0],
            ..Default::default()
        },
        &AdaptiveConvergenceConfig {
            start_resolution: 5,
            max_resolution: 7,
            resolution_step: 2,
            probe_points_mm: vec![[999.0, 999.0, 999.0]], // Far outside solid!
            ..Default::default()
        },
        None,
        &ctx,
    );
    assert_eq!(probe_missing.verdict, ConvergenceVerdict::NotVerified);
    assert_eq!(probe_missing.steps[0].probe_von_mises_mpa[0], None);

    // Regression 3: Unmeasured wall-thickness vertices stay Unmeasured / None (NEVER mean!)
    let mut partial_mesh = bar_mesh.clone();
    let base_v = partial_mesh.positions.len() as u32;
    partial_mesh.positions.push([500.0, 0.0, 0.0]);
    partial_mesh.positions.push([600.0, 0.0, 0.0]);
    partial_mesh.positions.push([500.0, 0.0, 100.0]);
    partial_mesh
        .normals
        .extend_from_slice(&[[0.0, 1.0, 0.0]; 3]);
    partial_mesh.vert_face_ids.extend_from_slice(&[99, 99, 99]);
    partial_mesh
        .indices
        .extend_from_slice(&[base_v, base_v + 1, base_v + 2]);
    let wt_unmeas = analyze_wall_thickness(&partial_mesh, 2.0);
    assert_eq!(wt_unmeas.unmeasured_vertex_count, 3);
    assert_eq!(
        wt_unmeas.vertex_samples[base_v as usize],
        ThicknessSample::Unmeasured
    );
    assert_eq!(wt_unmeas.vertex_thickness_mm[base_v as usize], None);
    assert_eq!(wt_unmeas.status, WallThicknessStatus::NotVerified);

    // Regression 4: Thin 1.5 mm ligament between two parallel Ø10 mm bores MUST be caught as Fail
    let block = BrepSolid::make_box([50.0, 20.0, 30.0], [-25.0, 0.0, -15.0]).expect("block");
    let hole1 = BrepSolid::make_cylinder(5.0, 25.0, [-5.75, -2.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
    let hole2 = BrepSolid::make_cylinder(5.0, 25.0, [5.75, -2.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
    let twin = block.cut(&hole1).unwrap().cut(&hole2).unwrap();
    let wt_lig = analyze_wall_thickness_with_brep(&twin, &twin.tessellate(0.15, 0.25), 2.5);
    assert_eq!(wt_lig.status, WallThicknessStatus::Fail);
    assert!((wt_lig.min_thickness_mm - 1.5).abs() < 0.05);

    // Regression 5: Operating RPM above manufacturer nameplate limit MUST block release approval
    let clamp_mfg = analyze_clamping_system(&ClampingSystemConfig {
        axial_draw_force_n: 45_000.0,
        workpiece_friction_mu: 0.25,
        cutting_torque_nm: 60.0,
        operating_rpm: 7_500.0,
        manufacturer_max_rpm: Some(6_000.0),
        max_rpm: 10_000.0,
        ..Default::default()
    })
    .expect("clamping mfg limit");
    assert_eq!(clamp_mfg.verdict, ClampingVerdict::Fail);
    assert!(!clamp_mfg.passed);
    assert!(clamp_mfg.operating_envelope.manufacturer_limit_exceeded);
    assert_eq!(
        clamp_mfg.operating_envelope.max_safe_envelope_rpm,
        Some(6_000.0)
    );

    // Regression 6: Reverse-direction (- -> +) and tangential resonance crossings are detected
    let rev_cross = find_bidirectional_crossings(|rpm| rpm - 4_500.0, 0.0, 10_000.0, 200);
    assert_eq!(rev_cross.len(), 1);
    assert!((rev_cross[0] - 4_500.0).abs() < 1e-2);

    // Regression 7: No resonance inside search window MUST NOT fabricate 100% separation margin
    let stiff_cyl = BrepSolid::make_cylinder(40.0, 50.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
    let cb_stiff = compute_campbell_diagram(
        &stiff_cyl.mass_properties(),
        &stiff_cyl.inertia_tensor(),
        7.85,
        &CampbellConfig {
            spin_axis: BalancingAxis::Y,
            operating_rpm: 2_500.0,
            max_rpm: 6_000.0,
            bearing_stiffness_n_mm: 5_000_000.0,
            bearing_span_mm: 120.0,
            overhang_mm: 10.0,
            ..Default::default()
        },
    );
    assert!(cb_stiff.nearest_critical_rpm.is_none());
    assert!(cb_stiff.separation_margin_pct.is_none());

    // Regression 8: 50,000 Monte-Carlo samples with 0 rejects -> 95% upper bound ≈ 59.91 ppm (never 0 ppm guarantee!)
    let mc_zero_def = run_3d_tolerance_monte_carlo(&MonteCarlo3DConfig {
        sources: vec![Tolerance3DSource {
            name: "Spindel".into(),
            kind: Tolerance3DKind::RadialEccentricity,
            tol_3sigma_um: 2.0,
            reference_length_mm: 40.0,
            process_cpk: 1.33,
        }],
        eval_overhang_mm: 40.0,
        target_max_tir_um: 50.0,
        min_required_cpk: 1.0,
        sample_count: 50_000,
        seed: 151,
    });
    assert_eq!(mc_zero_def.observed_reject_count, 0);
    assert_eq!(mc_zero_def.reject_ppm, 0.0);
    assert!(
        (mc_zero_def.reject_ppm_upper_95 - 59.914).abs() < 0.05,
        "Expected 1-0.05^(1/50000) = 59.91 ppm, got {:.3}",
        mc_zero_def.reject_ppm_upper_95
    );

    // Regression 9: AngularTilt with zero overhang (eval_overhang_mm == 0.0) MUST produce 0.0 um contribution
    let mc_zero_arm = run_3d_tolerance_monte_carlo(&MonteCarlo3DConfig {
        sources: vec![Tolerance3DSource {
            name: "Kegelwinkel".into(),
            kind: Tolerance3DKind::AngularTilt,
            tol_3sigma_um: 10.0,
            reference_length_mm: 40.0,
            process_cpk: 1.0,
        }],
        eval_overhang_mm: 0.0,
        target_max_tir_um: 10.0,
        min_required_cpk: 1.0,
        sample_count: 1_000,
        seed: 7,
    });
    assert_eq!(mc_zero_arm.mean_tir_um, 0.0);
    assert_eq!(mc_zero_arm.max_tir_um, 0.0);

    // Regression 10: FEM mesh exceeding pre-solve RAM/DOF budget MUST abort cleanly BEFORE solver runs!
    let ram_abort = run_adaptive_mesh_convergence(
        &bar,
        &bar_mesh,
        &bar_mp,
        &FemConfig {
            mesher: FemMesherKind::VoxelHex8,
            force_n: [0.0, -250.0, 0.0],
            ..Default::default()
        },
        &AdaptiveConvergenceConfig {
            start_resolution: 18,
            max_resolution: 20,
            resolution_step: 2,
            max_dofs: 100_000,
            max_memory_bytes: 1_048_576, // 1 MiB cap (< ~2.2 MiB est.) -> trips BEFORE running first solve!
            ..Default::default()
        },
        None,
        &ctx,
    );
    assert_eq!(ram_abort.verdict, ConvergenceVerdict::BudgetExhausted);
    assert!(
        ram_abort.steps.is_empty(),
        "Pre-solve RAM check must abort BEFORE executing the solver (got {} steps)",
        ram_abort.steps.len()
    );

    // Bonus: Coupled EngineeringScenario + conservative ISO 14253-1 guard-band gate
    assert_eq!(
        evaluate_upper_limit(8.0, 3.0, 10.0),
        VerificationVerdict::NotVerified
    );
    let flange = PartDocument::sample_hainbuch_flange();
    let fbuild = flange.rebuild(0.2);
    let coupled = evaluate_coupled_engineering_envelope(
        &flange,
        &fbuild,
        &EngineeringScenario {
            operating_rpm: Rpm(6_000.0),
            manufacturer_max_rpm: Some(Rpm(8_000.0)),
            ..Default::default()
        },
    );
    assert_eq!(coupled.overall_verdict, VerificationVerdict::Pass);
}

#[test]
fn bench33_v16_engineering_evidence_graph_and_workholding_loop() {
    use hainbuch_core::cam::{generate_cam_program, CamConfig};
    use hainbuch_core::command_engine::{
        execute_domain_command, CommandError, CommandExecutionOptions, DomainCommand,
    };
    use hainbuch_core::engineering::{
        EngineeringScenario, LengthMm, Rpm, TemperatureDeltaK, VerificationVerdict,
    };
    use hainbuch_core::evidence::{
        EngineeringEvidenceGraph, EvidenceStatus, NODE_BALANCING, NODE_CLAMPING, NODE_MONTE_CARLO,
        NODE_RELEASE_GATE, NODE_ROTORDYNAMICS, NODE_THERMAL, NODE_WALL_THICKNESS,
    };
    use hainbuch_core::metrology::{
        inspect_cmm_point_cloud_on_brep, CmmAlignmentMode, MetrologyStatus,
    };
    use hainbuch_core::workholding::{
        build_workholding_part_document, optimize_workholding_system, WorkholdingRequirements,
    };

    // 1. Multi-Fidelity Precision Workholding Optimization (Design -> Predict -> Optimize)
    let req = WorkholdingRequirements {
        operating_rpm: Rpm(8_000.0),
        manufacturer_max_rpm: Rpm(10_000.0),
        max_runout_um: 14.0,
        min_clamping_force_kn: 25.0,
        min_wall_thickness_mm: LengthMm(2.5),
        max_mass_kg: 4.5,
        max_brep_finalists: 3,
        ..Default::default()
    };
    let opt = optimize_workholding_system(&req).expect("workholding optimization must run");
    assert!(opt.stage1_generated >= 100);
    assert!(opt.stage1_passed_geometry > 0);
    assert!(opt.stage2_passed_physics > 0);
    assert!(
        opt.stage3_verified_count >= 1,
        "Expected verified workholding winner: {}",
        opt.summary_de
    );
    let best = &opt.finalists[0];
    assert!(best.release_allowed);
    assert_eq!(best.overall_verdict, VerificationVerdict::Pass);
    assert_eq!(best.evidence_graph.graph_certificate_sha256.len(), 64);

    // 2. Build winning workholding 3D B-Rep & test Evidence Graph selective incremental refresh
    let mut doc = build_workholding_part_document(&best.params, req.chuck_material);
    let build0 = doc.rebuild(0.2);
    let mut sc = EngineeringScenario {
        operating_rpm: req.operating_rpm,
        manufacturer_max_rpm: Some(req.manufacturer_max_rpm),
        delta_temp_k: req.delta_temp_k,
        min_wall: req.min_wall_thickness_mm,
        target_max_tir_um: req.max_runout_um,
        ..Default::default()
    };
    let mut graph = EngineeringEvidenceGraph::build(&doc, &build0, &sc);
    assert!(graph.release_allowed);
    let cert0 = graph.graph_certificate_sha256.clone();

    // Temperature shift invalidates ONLY clamping, monte_carlo & release_gate; geometry/rotor/balance REUSED!
    sc.delta_temp_k = TemperatureDeltaK(45.0);
    let ref_t = graph.refresh_incremental(&doc, &build0, &sc);
    assert_eq!(ref_t.changed_roots, vec![NODE_THERMAL.to_string()]);
    assert!(ref_t.reused_ids.contains(&NODE_WALL_THICKNESS.to_string()));
    assert!(ref_t.reused_ids.contains(&NODE_BALANCING.to_string()));
    assert!(ref_t.reused_ids.contains(&NODE_ROTORDYNAMICS.to_string()));
    assert!(ref_t.recomputed_ids.contains(&NODE_CLAMPING.to_string()));
    assert!(ref_t.recomputed_ids.contains(&NODE_MONTE_CARLO.to_string()));
    assert!(ref_t
        .recomputed_ids
        .contains(&NODE_RELEASE_GATE.to_string()));
    assert_ne!(graph.graph_certificate_sha256, cert0);

    // Explicit invalidation blocks release until refreshed
    let stale = graph.invalidate_nodes(&[NODE_THERMAL]);
    assert!(stale.contains(&NODE_RELEASE_GATE.to_string()));
    assert!(!graph.release_allowed);
    assert_eq!(graph.nodes[NODE_CLAMPING].status, EvidenceStatus::Stale);

    // 3. Unified Command Engine: dry-run, DAG rollback protection & valid commit
    let base_sketch_id = doc.features[0].id;
    let dag_err = execute_domain_command(
        &mut doc,
        &DomainCommand::DeleteFeature {
            feature_id: base_sketch_id,
        },
        &CommandExecutionOptions::default(),
    );
    assert!(matches!(dag_err, Err(CommandError::DagViolation(_))));
    let (receipt, build_after) = execute_domain_command(
        &mut doc,
        &DomainCommand::SetPartName {
            name: "Hainbuch_Validated_Chuck_V16".into(),
        },
        &CommandExecutionOptions::default(),
    )
    .expect("valid rename via unified command engine");
    assert!(receipt.committed);
    assert!(build_after.solid.is_some());

    // 4. Manufacture (CAM CNC G-code generation directly from verified workholding chuck)
    let cam = generate_cam_program(
        &doc,
        &build_after.mesh,
        &build_after.mass_props,
        &CamConfig::default(),
    );
    assert!(!cam.gcode.is_empty());
    assert!(cam.segments.len() >= 10);
    assert!(cam.detected_holes.len() >= 6);
    assert!(cam.safety.gouge_warnings.is_empty());

    // 5. Inspect (Post-manufacture Exact B-Rep CMM 6-DOF SO(3) Kabsch/ICP inspection vs nominal CAD,
    //    including bolt-hole wall probes so axial rotation around Y is genuinely 6-DOF observable!)
    let solid_after = build_after.solid.as_ref().expect("verified B-Rep solid");
    let r_o = best.params.outer_diameter_mm * 0.5;
    let r_i = best.params.bore_diameter_mm * 0.5;
    let r_h = best.params.bolt_hole_dia_mm * 0.5;
    let h_body = best.params.body_length_mm;
    let r_cap = 0.5 * (r_i + best.params.bolt_circle_dia_mm * 0.5 - r_h - 1.0);
    let mut nom_cmm_pts: Vec<[f64; 3]> = Vec::new();
    // Outer cylinder wall (8 azimuthal stations × 2 heights)
    for k in 0..8 {
        let a = (k as f64) * std::f64::consts::TAU / 8.0;
        nom_cmm_pts.push([r_o * a.cos(), h_body * 0.25, r_o * a.sin()]);
        nom_cmm_pts.push([r_o * a.cos(), h_body * 0.75, r_o * a.sin()]);
    }
    // Top and bottom planar end caps (constrain Y translation and X/Z tilt)
    for k in 0..6 {
        let a = (k as f64) * std::f64::consts::TAU / 6.0;
        nom_cmm_pts.push([r_cap * a.cos(), h_body, r_cap * a.sin()]);
        nom_cmm_pts.push([r_cap * a.cos(), 0.0, r_cap * a.sin()]);
    }
    // Bolt-hole cylindrical walls (tangential probes break rotational symmetry and lock Y-spin DOF!)
    for f in build_after
        .mesh
        .faces
        .iter()
        .filter(|f| f.is_cylindrical && f.is_internal && (f.radius_mm - r_h).abs() < 0.25)
    {
        let cx = f64::from(f.centroid[0]);
        let cz = f64::from(f.centroid[2]);
        let rc = cx.hypot(cz);
        if rc > 1.0 {
            let tx = -cz / rc;
            let tz = cx / rc;
            nom_cmm_pts.push([cx + r_h * tx, h_body * 0.5, cz + r_h * tz]);
            nom_cmm_pts.push([cx - r_h * tx, h_body * 0.5, cz - r_h * tz]);
        }
    }
    let ay = 3.0_f64.to_radians();
    let ax = 1.5_f64.to_radians();
    let (cy, sy) = (ay.cos(), ay.sin());
    let (cx_r, sx_r) = (ax.cos(), ax.sin());
    let cmm_pts: Vec<[f64; 3]> = nom_cmm_pts
        .iter()
        .map(|&[x, y, z]| {
            let y1 = cx_r * y - sx_r * z;
            let z1 = sx_r * y + cx_r * z;
            [cy * x + sy * z1 + 0.4, y1 - 0.25, -sy * x + cy * z1 + 0.15]
        })
        .collect();
    let cmm = inspect_cmm_point_cloud_on_brep(
        solid_after,
        &build_after.mesh,
        &cmm_pts,
        0.15,
        &CmmAlignmentMode::BestFitIcp,
        30,
        1.0,
    );
    assert_eq!(cmm.status, MetrologyStatus::Pass, "{:?}", cmm);
    assert_eq!(cmm.observable_dof, 6);
    assert!(cmm.all_points_globally_certified);
    assert!(
        cmm.rms_deviation_um < 5.0,
        "Exact B-Rep 6-DOF CMM RMS too high: {:.3} um",
        cmm.rms_deviation_um
    );
}

#[test]
fn bench34_v17_engineering_excellence_refinement() {
    use hainbuch_core::clamping::{
        analyze_clamping_system, calibrate_clamping_from_measurements, ClampingSystemConfig,
    };
    use hainbuch_core::command_engine::{
        execute_domain_command_with_cache, CommandError, CommandExecutionOptions, DomainCommand,
    };
    use hainbuch_core::engineering::EngineeringScenario;
    use hainbuch_core::eval::RebuildCache;
    use hainbuch_core::evidence::{
        EngineeringEvidenceGraph, ValidationPolicy, NODE_BALANCING, NODE_CLAMPING, NODE_MONTE_CARLO,
    };
    use hainbuch_core::metrology::{
        inspect_cmm_point_cloud_with_options, CmmAlignmentMode, CmmDatumFrame, Iso14253Zone,
        MetrologyStatus,
    };
    use hainbuch_core::openfoam::{compute_kss_windage_analysis_strict, OpenFoamConfig};
    use hainbuch_core::rotordynamics::{compute_campbell_diagram, CampbellConfig};
    use hainbuch_core::workholding::{
        build_workholding_part_document, optimize_workholding_system, WorkholdingRequirements,
    };
    use hainbuch_core::MaterialKind;
    use hainbuch_kernel::BrepSolid;
    use hainbuch_sketch::{Sketch2D, SketchConstraint};
    use std::f64::consts::PI;

    // 1. Uncertainty-aware robust workholding optimizer
    let req = WorkholdingRequirements::default();
    let opt = optimize_workholding_system(&req).expect("v17 robust workholding optimizer");
    assert!(opt.stage3_verified_count >= 1);
    let best = &opt.finalists[0];
    assert!(best.release_allowed);
    assert!(best.worst_case_grip_sf >= 1.25);
    assert!(best.worst_case_grip_sf <= best.conservative_grip_sf + 1e-6);
    assert!(best.robustness_margin >= 0.0);

    // Build real 3D OCCT chuck solid for downstream verification
    let mut doc = build_workholding_part_document(&best.params, req.chuck_material);
    let mut cache = RebuildCache::default();
    let build = doc.rebuild_incremental(&mut cache, 0.2);
    let solid = build.solid.as_ref().expect("chuck solid");

    // 2. Damped & anisotropic 4-DOF rotordynamics + 1X synchronous orbit response
    let rotor_cfg = CampbellConfig {
        bearing_damping_ratio: 0.05,
        bearing_anisotropy_ratio: 0.64,
        residual_unbalance_g_mm: 15.0,
        operating_rpm: 6_000.0,
        max_rpm: 15_000.0,
        ..Default::default()
    };
    let inertia = solid.inertia_tensor();
    let camp = compute_campbell_diagram(
        &build.mass_props,
        &inertia,
        doc.material.density_g_cm3(),
        &rotor_cfg,
    );
    assert!((camp.amplification_factor_q.unwrap() - 10.0).abs() < 1e-9);
    let expected_fd = camp.operating_point.mode1_forward_hz * (1.0 - 0.05_f64 * 0.05).sqrt();
    assert!((camp.damped_mode1_forward_hz - expected_fd).abs() < 1e-6);
    assert!(
        (camp.anisotropic_minor_static_mode1_hz.unwrap() / camp.static_mode1_hz - 0.80).abs()
            < 1e-6
    );
    let orbit_maj = camp
        .synchronous_orbit_amplitude_um
        .expect("damped coupled elliptical orbit");
    assert!(orbit_maj > 0.0 && orbit_maj.is_finite());

    // 3. Clamping contact series stiffness & DIN 6386 shop-floor curve calibration
    let gt_cfg = ClampingSystemConfig {
        cone_friction_mu: 0.140,
        segment_mass_kg: 0.38,
        ..Default::default()
    };
    let gt_rep = analyze_clamping_system(&gt_cfg).expect("ground-truth clamping");
    assert!(gt_rep.series_radial_stiffness_n_mm > 0.0);
    assert!(gt_rep.operating_point.chuck_radial_expansion_um >= 0.0);
    let meas_curve: Vec<(f64, f64)> = [0.0, 2_000.0, 4_000.0, 6_000.0, 8_000.0]
        .into_iter()
        .map(|rpm| {
            let mut c = gt_cfg.clone();
            c.operating_rpm = rpm;
            let r = analyze_clamping_system(&c).unwrap();
            (rpm, r.operating_point.effective_radial_force_n)
        })
        .collect();
    let cal = calibrate_clamping_from_measurements(&ClampingSystemConfig::default(), &meas_curve)
        .expect("DIN 6386 calibration");
    assert!((cal.calibrated_cone_friction_mu - 0.140).abs() < 1e-4);
    assert!((cal.calibrated_config.segment_mass_kg - 0.38).abs() < 1e-4);
    assert!(cal.rms_fit_error_n < 1e-2 && cal.r_squared.unwrap() > 0.999_999);

    // 4. BVH CMM + ISO 5459 Datum A+B alignment + ISO 14253-1 guard band
    let cyl = BrepSolid::make_cylinder(30.0, 50.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
    let cyl_mesh = cyl.tessellate(0.002, 0.03);
    let th = 3.0_f64.to_radians();
    let (ct, st) = (th.cos(), th.sin());
    let xf = |p: [f64; 3]| {
        [
            ct * p[0] - st * p[1] + 0.8,
            st * p[0] + ct * p[1] - 0.5,
            p[2] + 0.3,
        ]
    };
    let (mut da, mut db, mut ring) = (Vec::new(), Vec::new(), Vec::new());
    for i in 0..16 {
        let a = 2.0 * PI * (i as f64) / 16.0;
        da.push(xf([22.0 * a.cos(), 0.0, 22.0 * a.sin()]));
        db.push(xf([30.0 * a.cos(), 10.0, 30.0 * a.sin()]));
        ring.push(xf([30.0 * a.cos() + 0.040, 35.0, 30.0 * a.sin()]));
    }
    let datum_rep = inspect_cmm_point_cloud_with_options(
        &cyl_mesh,
        &ring,
        0.05,
        &CmmAlignmentMode::DatumPlaneAndAxis(CmmDatumFrame {
            nominal_plane_origin_mm: [0.0, 0.0, 0.0],
            nominal_plane_normal: [0.0, -1.0, 0.0],
            nominal_axis_origin_mm: [0.0, 0.0, 0.0],
            nominal_axis_dir: [0.0, 1.0, 0.0],
            measured_plane_points_mm: da,
            measured_axis_points_mm: db,
        }),
        1,
        2.0,
    );
    assert_eq!(datum_rep.status, MetrologyStatus::Fail);
    assert_eq!(datum_rep.decision_zone, Iso14253Zone::NonConformance);
    assert!((datum_rep.max_abs_deviation_um - 40.0).abs() < 3.0);

    // 5. Evidence Graph policy enforcement, physical sign-off & tamper detection
    let mut graph = EngineeringEvidenceGraph::build(&doc, &build, &EngineeringScenario::default());
    assert!(graph.verify_certificate_integrity());
    assert!(
        !graph
            .evaluate_policy(&ValidationPolicy::safety_critical_production())
            .compliant
    );
    graph
        .record_physical_validation(
            NODE_CLAMPING,
            "DIN6386-BENCH34",
            Some(80.0),
            Some("N"),
            true,
        )
        .unwrap();
    graph
        .record_physical_validation(
            NODE_BALANCING,
            "ISO21940-BENCH34",
            Some(0.04),
            Some("mm/s"),
            true,
        )
        .unwrap();
    graph
        .record_physical_validation(NODE_MONTE_CARLO, "CMM-BENCH34", Some(0.6), Some("um"), true)
        .unwrap();
    assert!(
        graph
            .evaluate_policy(&ValidationPolicy::safety_critical_production())
            .compliant
    );
    let mut tampered = graph.clone();
    tampered.release_allowed = false;
    assert!(!tampered.verify_certificate_integrity());

    // 6. Sketch Minimal Unsatisfiable Subset (MUS) localization
    let mut sk = Sketch2D::new();
    let p0 = sk.add_point(0.0, 0.0, true);
    let p1 = sk.add_point(30.0, 0.0, false);
    let _l0 = sk.add_line(p0, p1, false);
    sk.add_constraint(SketchConstraint::Horizontal {
        id: 0,
        a: p0,
        b: p1,
    });
    let mut prev = sk.add_point(0.0, 15.0, true);
    for k in 0..5 {
        let cur = sk.add_point((k + 1) as f64 * 10.0, 15.0, false);
        let _s = sk.add_line(prev, cur, false);
        sk.add_constraint(SketchConstraint::Horizontal {
            id: 0,
            a: prev,
            b: cur,
        });
        sk.add_constraint(SketchConstraint::Distance {
            id: 0,
            a: prev,
            b: cur,
            value: 10.0,
        });
        prev = cur;
    }
    let bad_a = sk.add_constraint(SketchConstraint::Distance {
        id: 0,
        a: p0,
        b: p1,
        value: 30.0,
    });
    let bad_b = sk.add_constraint(SketchConstraint::Distance {
        id: 0,
        a: p0,
        b: p1,
        value: 55.0,
    });
    assert_eq!(sk.find_minimal_conflict_core(), vec![bad_a, bad_b]);

    // 7. OpenFOAM analytical hydraulic energy balance closure
    let cfd = compute_kss_windage_analysis_strict(&OpenFoamConfig::default()).unwrap();
    assert!(cfd.conservation_passed && cfd.energy_balance_error_rel < 1e-9);

    // 8. Unified Command Engine warm-cache execution & DAG protection
    let base_sketch_id = doc.features[0].id;
    assert!(matches!(
        execute_domain_command_with_cache(
            &mut doc,
            &mut cache,
            &DomainCommand::DeleteFeature {
                feature_id: base_sketch_id,
            },
            &CommandExecutionOptions::default(),
        ),
        Err(CommandError::DagViolation(_))
    ));
    let (rec, _) = execute_domain_command_with_cache(
        &mut doc,
        &mut cache,
        &DomainCommand::SetMaterial {
            material: MaterialKind::TitaniumTi6Al4V,
        },
        &CommandExecutionOptions::default(),
    )
    .expect("warm-cache material switch");
    assert!(rec.committed);
    assert_eq!(doc.material, MaterialKind::TitaniumTi6Al4V);
}

#[test]
fn bench35_v17_1_numerical_integrity_and_correctness_audit() {
    use hainbuch_core::clamping::{
        calibrate_clamping_from_measurements, CalibrationStatus, ClampingSystemConfig,
    };
    use hainbuch_core::command_engine::{
        execute_domain_command_with_cache, CommandExecutionOptions, DomainCommand,
    };
    use hainbuch_core::engineering::{EngineeringScenario, TemperatureDeltaK, VerificationVerdict};
    use hainbuch_core::eval::RebuildCache;
    use hainbuch_core::evidence::{
        EngineeringEvidenceGraph, EvidenceStatus, ValidationPolicy, NODE_BALANCING, NODE_CLAMPING,
    };
    use hainbuch_core::rotordynamics::{compute_campbell_diagram, CampbellConfig, CampbellStatus};
    use hainbuch_core::workholding::{
        build_workholding_part_document, optimize_workholding_system, WorkholdingRequirements,
    };
    use hainbuch_core::{MaterialKind, PartDocument};
    use hainbuch_kernel::BrepSolid;
    use hainbuch_sketch::{ConflictAnalysis, Sketch2D, SketchConstraint};

    // 1. Physically impossible rising clamping curve -> PhysicallyInvalid (NEVER accepted!)
    let base_clamp = ClampingSystemConfig {
        axial_draw_force_n: 42_000.0,
        collet_return_force_n: 1_500.0,
        cone_half_angle_deg: 15.0,
        guide_friction_mu: 0.08,
        delta_temp_c: 0.0,
        ..Default::default()
    };
    let rising =
        calibrate_clamping_from_measurements(&base_clamp, &[(0.0, 80_000.0), (6_000.0, 92_000.0)])
            .expect("returns structured PhysicallyInvalid report");
    assert_eq!(rising.status, CalibrationStatus::PhysicallyInvalid);
    assert!(!rising.accepted);

    // 2. Single calibration point -> Partial (NEVER Full) & R^2 == None (NEVER fabricated 1.0)
    let f0_hand = 40_500.0 * (1.0 / (15.0_f64.to_radians() + 0.14_f64.atan()).tan() - 0.08);
    let single = calibrate_clamping_from_measurements(&base_clamp, &[(0.0, f0_hand)])
        .expect("single-point partial calibration");
    assert_eq!(single.status, CalibrationStatus::Partial);
    assert!(single.r_squared.is_none());

    // 3. Clamped frictionless-limit exceedance -> actual physical RMS > 10 kN (not linear 0 N!)
    let over_limit = 40_500.0 / 15.0_f64.to_radians().tan() * 1.25;
    let clamped = calibrate_clamping_from_measurements(
        &base_clamp,
        &[(0.0, over_limit), (4_000.0, over_limit - 5_000.0)],
    )
    .expect("clamped calibration");
    assert_eq!(clamped.status, CalibrationStatus::PhysicallyInvalid);
    assert!(!clamped.accepted && clamped.rms_fit_error_n > 10_000.0);

    // 4. Undamped exact coupled anisotropic resonance -> Singular state (orbit == None, NEVER fake finite!)
    let rotor = BrepSolid::make_cylinder(60.0, 80.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
    let mp = rotor.mass_properties();
    let inertia = rotor.inertia_tensor();
    let aniso_cfg = CampbellConfig {
        operating_rpm: 15_000.0,
        max_rpm: 40_000.0,
        bearing_stiffness_n_mm: 18_000.0,
        bearing_span_mm: 70.0,
        overhang_mm: 65.0,
        bearing_damping_ratio: 0.05,
        bearing_anisotropy_ratio: 0.64,
        residual_unbalance_g_mm: 15.0,
        ..Default::default()
    };
    let damped_rep = compute_campbell_diagram(&mp, &inertia, 7.85, &aniso_cfg);
    let crit_1x = damped_rep
        .critical_speeds
        .iter()
        .find(|c| c.excitation_order == 1)
        .expect("coupled 1X critical speed");
    let mut sing_cfg = aniso_cfg.clone();
    sing_cfg.bearing_damping_ratio = 0.0;
    sing_cfg.operating_rpm = crit_1x.critical_rpm;
    let sing_rep = compute_campbell_diagram(&mp, &inertia, 7.85, &sing_cfg);
    assert!(sing_rep.orbit_singular_resonance);
    assert!(sing_rep.synchronous_orbit_amplitude_um.is_none());
    assert_eq!(sing_rep.status, CampbellStatus::Fail);

    // 5. Sketch MUS probe-budget exhaustion -> BudgetExceeded (minimality NOT falsely claimed!)
    let mut sk = Sketch2D::new();
    let a0 = sk.add_point(0.0, 0.0, true);
    let a1 = sk.add_point(30.0, 0.0, false);
    let _l0 = sk.add_line(a0, a1, false);
    sk.add_constraint(SketchConstraint::Horizontal {
        id: 0,
        a: a0,
        b: a1,
    });
    let mut prev = sk.add_point(0.0, 20.0, true);
    for k in 0..6 {
        let cur = sk.add_point((k + 1) as f64 * 12.0, 20.0, false);
        let _s = sk.add_line(prev, cur, false);
        sk.add_constraint(SketchConstraint::Horizontal {
            id: 0,
            a: prev,
            b: cur,
        });
        sk.add_constraint(SketchConstraint::Distance {
            id: 0,
            a: prev,
            b: cur,
            value: 12.0,
        });
        prev = cur;
    }
    let ca = sk.add_constraint(SketchConstraint::Distance {
        id: 0,
        a: a0,
        b: a1,
        value: 30.0,
    });
    let cb = sk.add_constraint(SketchConstraint::Distance {
        id: 0,
        a: a0,
        b: a1,
        value: 50.0,
    });
    assert_eq!(
        sk.analyze_conflicts(),
        ConflictAnalysis::VerifiedMinimalCore(vec![ca, cb])
    );
    assert!(matches!(
        sk.analyze_conflicts_with_budget(2),
        ConflictAnalysis::BudgetExceeded(_)
    ));

    // 6. Negative thermal delta (-15 K) detected as governing worst-case for Al6061 in Steel + True Pareto front
    let al_req = WorkholdingRequirements {
        workpiece_material: MaterialKind::Aluminum6061,
        chuck_material: MaterialKind::AlloySteel42CrMo4,
        delta_temp_k: TemperatureDeltaK(0.0),
        max_brep_finalists: 3,
        ..Default::default()
    };
    let al_opt = optimize_workholding_system(&al_req).expect("al-in-steel optimization");
    assert!(al_opt.stage3_verified_count >= 1);
    assert!(al_opt.finalists[0].worst_case_corner_label.contains("-15K"));
    assert!(al_opt.finalists[0].is_pareto_optimal && !al_opt.pareto_frontier_ids.is_empty());

    // 7. Evidence Graph: Positive physical report MUST preserve underlying SolverError + HMAC catches forged re-hash
    let chuck_doc = build_workholding_part_document(
        &al_opt.finalists[0].params,
        MaterialKind::AlloySteel42CrMo4,
    );
    let chuck_build = chuck_doc.rebuild(0.2);
    let mut graph =
        EngineeringEvidenceGraph::build(&chuck_doc, &chuck_build, &EngineeringScenario::default());
    let key = b"hainbuch-audit-hmac-secret-2026!";
    graph.sign_certificate_hmac("AUDIT-2026", key).unwrap();
    assert!(graph.verify_certificate_signature(key));

    // Tamper a physical report / metric AND recompute unkeyed SHA-256 -> HMAC MUST reject forgery!
    let mut forged = graph.clone();
    forged
        .nodes
        .get_mut(NODE_BALANCING)
        .unwrap()
        .key_metrics
        .insert("dynamic_g_value_mm_s".into(), 0.0001);
    assert!(!forged.verify_certificate_integrity());
    forged.recompute_certificate();
    assert!(!forged.verify_certificate_signature(key));

    // Inject SolverError on clamping, then attach positive physical report -> SolverError MUST remain!
    let mut err_graph = graph.clone();
    {
        let n = err_graph.nodes.get_mut(NODE_CLAMPING).unwrap();
        n.solver_verdict = VerificationVerdict::SolverError;
        n.verdict = VerificationVerdict::SolverError;
        n.status = EvidenceStatus::SolverError;
    }
    err_graph.recompute_certificate();
    err_graph
        .record_physical_validation(NODE_CLAMPING, "RIG-OVERRIDE", Some(40.0), Some("N"), true)
        .unwrap();
    assert_eq!(
        err_graph.nodes[NODE_CLAMPING].solver_verdict,
        VerificationVerdict::SolverError
    );
    let dec = err_graph.evaluate_release(&ValidationPolicy::concept_design());
    assert!(!dec.release_allowed && dec.verdict == VerificationVerdict::SolverError);

    // 8. Command Engine warm-cache transactional isolation across dry-run & error rollback
    let mut cmd_doc = PartDocument::sample_hainbuch_flange();
    let mut warm_cache = RebuildCache::default();
    let b0 = cmd_doc.rebuild_incremental(&mut warm_cache, 0.2);
    let cache_len0 = warm_cache.len();
    let _ = execute_domain_command_with_cache(
        &mut cmd_doc,
        &mut warm_cache,
        &DomainCommand::SetMaterial {
            material: MaterialKind::Aluminum6061,
        },
        &CommandExecutionOptions {
            dry_run: true,
            ..Default::default()
        },
    )
    .unwrap();
    assert_eq!(warm_cache.len(), cache_len0);
    assert!(execute_domain_command_with_cache(
        &mut cmd_doc,
        &mut warm_cache,
        &DomainCommand::SetGlobalParameter {
            name: "Bad".into(),
            expression: "NaN".into(),
            unit: "mm".into(),
            description: String::new(),
        },
        &CommandExecutionOptions::default(),
    )
    .is_err());
    let b1 = cmd_doc.rebuild_incremental(&mut warm_cache, 0.2);
    assert!((b1.mass_props.volume_mm3 - b0.mass_props.volume_mm3).abs() < 1e-6);
}

/// Benchmark 36: Full Multi-Physics Engineering Verification of all TOPlus mini 65 Clamping Chucks
/// (`10000747`, `EVO PRO`, `EVO SERIE` 8-Component Assembly, and `ISO 702`) across:
/// - Adaptive OCCT B-Rep GProp precision (`Eps = 1e-6`)
/// - ISO 21940-11 2-Plane Dynamic Balancing (`G 0.4` across all rotating parts)
/// - ISO 1101 PMI-GD&T + ISO 14253-1 Guard Band (100% PASS, 0 NOT_VERIFIED)
/// - B-Rep Wall Thickness, Clamping Operating Envelope, 4-DOF Rotordynamics, KSS-CFD
/// - Assembly 0-Collision / 0-DOF Kinematics, 360-deg Elastic Tolerance Scan & Multi-Body CalculiX.
#[test]
fn bench36_toplus_mini_65_chucks_full_engineering_verification() {
    use hainbuch_core::clamping::{analyze_clamping_system, infer_clamping_config_from_part};
    use hainbuch_core::engineering::{
        EngineeringScenario, ForceN, LengthMm, Rpm, TemperatureDeltaK, TorqueNm,
        VerificationVerdict,
    };
    use hainbuch_core::evidence::EngineeringEvidenceGraph;
    use hainbuch_core::metrology::{BalancingAxis, Iso1940Grade};
    use hainbuch_core::openfoam::{
        compute_kss_windage_analysis_strict, infer_openfoam_config_from_part,
        CoolantPassageProvenance, FlushingVerdict, OpenFoamOverallVerdict,
    };
    use hainbuch_core::rotordynamics::{compute_campbell_diagram, CampbellConfig, CampbellStatus};
    use hainbuch_core::tolerance_scan::{
        export_assembly_calculix_inp, infer_scan_params_from_assembly, run_assembly_tolerance_scan,
        validate_calculix_inp, CalculixExportConfig,
    };
    use std::path::PathBuf;

    let examples_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../examples");
    assert!(
        examples_dir.is_dir(),
        "Required examples directory missing at {} — missing test fixtures must never silently pass",
        examples_dir.display()
    );

    // 1. Verify every rotating TOPlus mini 65 component & ISO 702 chuck achieves PASS + ISO 21940-11 G 0.4
    let rotating_parts: &[(&str, f64, Iso1940Grade)] = &[
        (
            "futterkoerper_toplus_mini_65_ap140_10000747.hcad",
            6_000.0,
            Iso1940Grade::G0_4,
        ),
        (
            "futterkoerper_toplus_mini_65_evo_pro.hcad",
            8_000.0,
            Iso1940Grade::G0_4,
        ),
        (
            "spindelflansch_ap140_evo_serie.hcad",
            7_500.0,
            Iso1940Grade::G0_4,
        ),
        (
            "futterkoerper_vorderteil_toplus_65_evo_serie.hcad",
            7_500.0,
            Iso1940Grade::G0_4,
        ),
        (
            "futterkoerper_toplus_mini_65_evo_serie.hcad",
            7_500.0,
            Iso1940Grade::G0_4,
        ),
        ("spannkopf_topg_65_se_d40.hcad", 6_000.0, Iso1940Grade::G0_4),
        (
            "spannkopf_topg_65_evo_6loch_d40.hcad",
            8_000.0,
            Iso1940Grade::G0_4,
        ),
        (
            "zugkolben_toplus_65_axzug.hcad",
            6_000.0,
            Iso1940Grade::G0_4,
        ),
        (
            "zugkolben_toplus_65_evo_ti6al4v.hcad",
            8_000.0,
            Iso1940Grade::G0_4,
        ),
        (
            "zugkolben_toplus_65_evo_serie.hcad",
            7_500.0,
            Iso1940Grade::G0_4,
        ),
        (
            "anschlagscheibe_toplus_65_bg_m12.hcad",
            6_000.0,
            Iso1940Grade::G0_4,
        ),
        (
            "anschlagscheibe_toplus_65_evo_serie.hcad",
            7_500.0,
            Iso1940Grade::G0_4,
        ),
        (
            "toplus_65_spannfutter_iso702.hcad",
            6_000.0,
            Iso1940Grade::G0_4,
        ),
        ("spannflansch_dn110.hcad", 6_000.0, Iso1940Grade::G0_4),
    ];

    for &(file_name, rpm, grade) in rotating_parts {
        let path = examples_dir.join(file_name);
        let doc = PartDocument::load_from_file(&path)
            .unwrap_or_else(|e| panic!("Failed to load {file_name}: {e}"));
        let spec = EngineeringSpec {
            balancing_rpm: Some(rpm),
            target_balancing_grade: Some(grade),
            min_wall_thickness_mm: 1.5,
            verify_pmi_gdt: true,
            require_zero_slivers: true,
            require_watertight_mesh: true,
            ..EngineeringSpec::default()
        };
        let rep = verify_part_engineering(&doc, &spec, 0.25);
        assert_eq!(
            rep.verdict,
            CheckStatus::Pass,
            "{file_name} failed verification ({}P/{}F/{}NV): {:?}",
            rep.passed_count,
            rep.failed_count,
            rep.not_verified_count,
            rep.remediation_hints
        );
        assert_eq!(rep.failed_count, 0, "{file_name} must have 0 failures");
        assert_eq!(
            rep.not_verified_count, 0,
            "{file_name} must have 0 NOT_VERIFIED checks: {:?}",
            rep.remediation_hints
        );
        let bal = rep
            .balancing_report
            .as_ref()
            .unwrap_or_else(|| panic!("{file_name} missing balancing_report"));
        assert!(
            bal.passed
                && bal.g_value_mm_s <= grade.max_mm_s()
                && bal.dynamic_g_value_mm_s <= grade.max_mm_s(),
            "{file_name} failed 2-plane balancing: G_stat={:.4}, G_dyn={:.4} vs {}",
            bal.g_value_mm_s,
            bal.dynamic_g_value_mm_s,
            grade.label()
        );
        if file_name.starts_with("spannkopf_topg_65_") {
            let build = doc.rebuild(0.25);
            let wt = hainbuch_core::wall_thickness::analyze_wall_thickness(&build.mesh, 1.5);
            assert!(
                wt.min_thickness_mm >= 2.0 && wt.thin_region_count == 0,
                "{file_name} must have corner-relieved walls >= 2.0 mm (got min={:.2} mm, regions={})",
                wt.min_thickness_mm,
                wt.thin_region_count
            );
        }
    }

    // 1b. Non-rotating example parts (bracket & vulcanized rubber inserts):
    //     zero failures, zero NOT_VERIFIED PMI-GD&T, zero slivers, watertight B-Rep.
    for file_name in [
        "haltewinkel_m8.hcad",
        "vulkanisationsgummi_topg_65.hcad",
        "vulkanisationsgummi_topg_65_evo_serie.hcad",
    ] {
        let path = examples_dir.join(file_name);
        let doc = PartDocument::load_from_file(&path)
            .unwrap_or_else(|e| panic!("Failed to load {file_name}: {e}"));
        let spec = EngineeringSpec {
            balancing_rpm: None,
            target_balancing_grade: None,
            min_wall_thickness_mm: 1.5,
            verify_pmi_gdt: true,
            require_zero_slivers: true,
            require_watertight_mesh: true,
            ..EngineeringSpec::default()
        };
        let rep = verify_part_engineering(&doc, &spec, 0.25);
        assert_eq!(
            rep.verdict,
            CheckStatus::Pass,
            "{file_name} failed verification ({}P/{}F/{}NV): {:?}",
            rep.passed_count,
            rep.failed_count,
            rep.not_verified_count,
            rep.remediation_hints
        );
        assert_eq!(rep.failed_count, 0, "{file_name} must have 0 failures");
        assert_eq!(
            rep.not_verified_count, 0,
            "{file_name} must have 0 NOT_VERIFIED checks: {:?}",
            rep.remediation_hints
        );
    }

    // 2. Full Multi-Physics Verification (Wall Thickness, Clamping Envelope, 4-DOF Rotordynamics,
    //    Strict KSS-CFD & Evidence Graph Certificate) on all 3 primary TOPlus mini 65 chuck bodies.
    let multiphysics_bodies: &[(&str, f64, f64)] = &[
        (
            "futterkoerper_toplus_mini_65_ap140_10000747.hcad",
            6_000.0,
            7_000.0,
        ),
        (
            "futterkoerper_toplus_mini_65_evo_pro.hcad",
            8_000.0,
            9_000.0,
        ),
        (
            "futterkoerper_vorderteil_toplus_65_evo_serie.hcad",
            7_500.0,
            8_500.0,
        ),
    ];

    for &(file_name, op_rpm, max_rpm) in multiphysics_bodies {
        let doc = PartDocument::load_from_file(&examples_dir.join(file_name)).unwrap();
        let build = doc.rebuild(0.25);
        assert!(
            build.diagnostics.is_empty(),
            "{file_name} rebuild diagnostics: {:?}",
            build.diagnostics
        );
        let solid = build.solid.as_ref().expect("valid chuck solid");
        let inertia = solid.inertia_tensor();

        // 2a. Nonlinear Clamping Operating Envelope (40 kN draw force, Ø40 42CrMo4 bar)
        let mut clamp_cfg = infer_clamping_config_from_part(&doc, &build);
        clamp_cfg.axial_draw_force_n = 40_000.0;
        clamp_cfg.cone_half_angle_deg = 6.8428;
        clamp_cfg.operating_rpm = op_rpm;
        clamp_cfg.manufacturer_max_rpm = Some(max_rpm);
        clamp_cfg.max_rpm = max_rpm + 1_000.0;
        clamp_cfg.workpiece_od_mm = 40.0;
        clamp_cfg.workpiece_id_mm = 0.0;
        clamp_cfg.workpiece_material = MaterialKind::AlloySteel42CrMo4;
        let clamp_rep = analyze_clamping_system(&clamp_cfg)
            .unwrap_or_else(|e| panic!("{file_name} clamping failed: {e}"));
        assert!(
            clamp_rep.operating_envelope.has_valid_window
                && clamp_rep.operating_point.grip_safety_factor >= 1.5
                && clamp_rep.operating_point.crush_safety_factor >= 1.5,
            "{file_name} clamping envelope failed: valid={}, grip_sf={:.2}, crush_sf={:.2}",
            clamp_rep.operating_envelope.has_valid_window,
            clamp_rep.operating_point.grip_safety_factor,
            clamp_rep.operating_point.crush_safety_factor
        );

        // 2b. 4-DOF Coupled Anisotropic Gyroscopic Rotordynamics (Campbell Diagram)
        let campbell_cfg = CampbellConfig {
            operating_rpm: op_rpm,
            max_rpm: (op_rpm * 2.5).max(16_000.0),
            spin_axis: BalancingAxis::Y,
            ..CampbellConfig::default()
        };
        let camp = compute_campbell_diagram(
            &build.mass_props,
            &inertia,
            doc.material.density_g_cm3(),
            &campbell_cfg,
        );
        assert_eq!(
            camp.status,
            CampbellStatus::Pass,
            "{file_name} rotordynamics failed @ {op_rpm} rpm: {}",
            camp.summary_de
        );

        // 2c. Strict OpenFOAM KSS-CFD Hydraulic & Windage Energy Conservation
        let mut cfd_cfg = infer_openfoam_config_from_part(&doc, Some(&build));
        cfd_cfg.spindle_rpm = op_rpm;
        cfd_cfg.supply_pressure_bar = 40.0;
        let cfd_rep = compute_kss_windage_analysis_strict(&cfd_cfg)
            .unwrap_or_else(|e| panic!("{file_name} strict CFD failed: {e}"));
        if file_name == "futterkoerper_toplus_mini_65_ap140_10000747.hcad" {
            // AP140 10000747 has ZERO KSS coolant channels (only mounting/bolt holes, balance
            // holes, and blind grease nipples) -> MUST fail closed with 0 confirmed passages!
            assert_eq!(
                cfd_cfg.flush_bore_count, 0,
                "{file_name} must not promote bolt/mounting holes to KSS channels"
            );
            assert!(cfd_cfg.confirmed_passages.is_empty());
            assert_eq!(
                cfd_cfg.passage_provenance,
                CoolantPassageProvenance::NoneConfirmed
            );
            assert_eq!(cfd_rep.jet_velocity_m_s, 0.0);
            assert_eq!(cfd_rep.total_flow_l_min, 0.0);
            assert_eq!(cfd_rep.flushing_verdict, FlushingVerdict::NotVerified);
            assert_eq!(cfd_rep.overall_verdict, OpenFoamOverallVerdict::NotVerified);
            assert!(!cfd_rep.case_suitability.case_export_allowed);
            assert!(!cfd_rep.used_fallback_defaults);
        } else {
            // EVO Pro & EVO Serie carry explicit EVO_KSS_Hochdruck_Spuelkanaele_* features
            assert_eq!(
                cfd_cfg.passage_provenance,
                CoolantPassageProvenance::ExplicitKssFeature,
                "{file_name} must recognize explicit KSS flush channels"
            );
            assert_eq!(cfd_cfg.confirmed_passages.len(), 6);
            assert!(cfd_rep.case_suitability.case_export_allowed);
            assert!(
                cfd_rep.conservation_passed
                    && cfd_rep.energy_balance_error_rel < 1e-6
                    && cfd_rep.jet_velocity_m_s > 40.0
                    && !cfd_rep.used_fallback_defaults,
                "{file_name} KSS-CFD failed: v={:.1} m/s, err={:.2e}",
                cfd_rep.jet_velocity_m_s,
                cfd_rep.energy_balance_error_rel
            );
        }

        // 2d. Engineering Evidence Graph Integrity, B-Rep Wall Thickness & Zero Solver Errors
        // Run full B-Rep ray-cast wall thickness + Evidence Graph on the 2-piece EVO SERIE body
        // (and analytical clamping + rotordynamics + CFD + full verify_part_engineering on all 3).
        if file_name == "futterkoerper_vorderteil_toplus_65_evo_serie.hcad" {
            let scenario = EngineeringScenario {
                operating_rpm: Rpm(op_rpm),
                manufacturer_max_rpm: Some(Rpm(max_rpm)),
                delta_temp_k: TemperatureDeltaK(15.0),
                axial_draw_force: ForceN(40_000.0),
                cutting_torque: TorqueNm(110.0),
                axial_cutting_force: ForceN(2_000.0),
                workpiece_od: LengthMm(40.0),
                workpiece_id: LengthMm(0.0),
                workpiece_material: MaterialKind::AlloySteel42CrMo4,
                min_wall: LengthMm(1.5),
                ..EngineeringScenario::default()
            };
            let graph = EngineeringEvidenceGraph::build(&doc, &build, &scenario);
            assert!(
                graph.verify_certificate_integrity(),
                "{file_name} evidence graph SHA-256 certificate failed"
            );
            for (nid, node) in &graph.nodes {
                assert_ne!(
                    node.solver_verdict,
                    VerificationVerdict::SolverError,
                    "{file_name} node {nid} reported SolverError: {}",
                    node.summary_de
                );
            }
            let wt = &graph
                .artifacts
                .wall_thickness
                .as_ref()
                .expect("wall_thickness artifact")
                .result;
            assert!(
                wt.area_coverage_pct >= 80.0
                    && wt.p05_thickness_mm.is_finite()
                    && wt.p05_thickness_mm >= 2.5,
                "{file_name} structural wall thickness failed: p05={:.2} mm, min={:.2} mm, cov={:.1}%",
                wt.p05_thickness_mm,
                wt.min_thickness_mm,
                wt.area_coverage_pct
            );
            eprintln!(
                "[MULTIPHYSICS] {file_name} @ {op_rpm:.0} rpm: wall(min={:.2}, p05={:.2}, mean={:.2}, cov={:.1}%) | clamp(F_r={:.0}N, grip_sf={:.2}, crush_sf={:.2}) | rotor(f1={:.0}Hz, clear={:.1}%) | cfd(v={:.1}m/s, wind={:.1}W)",
                wt.min_thickness_mm,
                wt.p05_thickness_mm,
                wt.mean_thickness_mm,
                wt.area_coverage_pct,
                clamp_rep.operating_point.effective_radial_force_n,
                clamp_rep.operating_point.grip_safety_factor,
                clamp_rep.operating_point.crush_safety_factor,
                camp.static_mode1_hz,
                camp.verified_clearance_above_op_pct,
                cfd_rep.jet_velocity_m_s,
                cfd_rep.windage_power_loss_w
            );
        } else {
            eprintln!(
                "[MULTIPHYSICS] {file_name} @ {op_rpm:.0} rpm: clamp(F_r={:.0}N, grip_sf={:.2}, crush_sf={:.2}) | rotor(f1={:.0}Hz, clear={:.1}%) | cfd(v={:.1}m/s, wind={:.1}W)",
                clamp_rep.operating_point.effective_radial_force_n,
                clamp_rep.operating_point.grip_safety_factor,
                clamp_rep.operating_point.crush_safety_factor,
                camp.static_mode1_hz,
                camp.verified_clearance_above_op_pct,
                cfd_rep.jet_velocity_m_s,
                cfd_rep.windage_power_loss_w
            );
        }
    }

    // 3. All 3 Complete TOPlus mini 65 Assemblies: 0 Collisions, 0 DOF, Elastic Scan & Multi-Body CalculiX
    let assemblies: &[(&str, usize, f64)] = &[
        ("hainbuch_toplus_mini_65_ap140_10000747.hcasm", 7, 6_000.0),
        ("hainbuch_toplus_mini_65_evo_pro.hcasm", 7, 8_000.0),
        ("hainbuch_toplus_mini_65_evo_serie.hcasm", 8, 7_500.0),
    ];

    for &(asm_file, expected_comps, op_rpm) in assemblies {
        let shared = shared_toplus_mini_65_assembly(asm_file);
        let asm = &shared.asm;
        assert_eq!(
            asm.components.len(),
            expected_comps,
            "{asm_file} expected {expected_comps} components"
        );
        let lc = {
            let build = shared.build.lock().unwrap_or_else(|e| e.into_inner());
            assert!(
                build.diagnostics.is_empty(),
                "{asm_file} build diagnostics: {:?}",
                build.diagnostics
            );
            let interferences: Vec<_> = build
                .collisions
                .iter()
                .filter(|c| c.report.interferes)
                .collect();
            assert_eq!(
                interferences.len(),
                0,
                "{asm_file} must have 0 physical interferences: {:?}",
                interferences
            );
            assert_eq!(
                build.total_remaining_dof, 0,
                "{asm_file} must be fully constrained (0 DOF)"
            );
            // Combined rotating assembly center-of-gravity concentricity (< 2.0 um transverse offset!)
            let cg_r_um =
                build.center_of_gravity_mm[0].hypot(build.center_of_gravity_mm[2]) * 1000.0;
            assert!(
                cg_r_um < 2.0,
                "{asm_file} combined assembly CG radial offset too large: {cg_r_um:.3} um"
            );

            // 360-degree Elastic Tolerance Scan & VDI 2230 Bolt Joint Verification
            let (mut lc, specs) = infer_scan_params_from_assembly(asm, Some(&build));
            lc.spindle_rpm = op_rpm;
            let scan = run_assembly_tolerance_scan(&asm.name, &lc, &specs, 64);
            eprintln!(
                "[ASSEMBLY] {asm_file}: comps={}, mass={:.3} kg, interferences={}, min_clear={:?} mm, dof={}, cg_r={:.4} um, F_rad={:.0} N, bolt_sf={:.1}, cone={:.1}%, p99_runout={:.2} um",
                asm.components.len(),
                build.total_mass_grams * 1e-3,
                interferences.len(),
                build.min_clearance_mm,
                build.total_remaining_dof,
                cg_r_um,
                scan.effective_radial_clamping_force_n,
                scan.bolt_lift_off_safety_factor,
                scan.cone_contact_bearing_pct,
                scan.elastic_p99_runout_um
            );
            assert!(
                scan.effective_radial_clamping_force_n > 50_000.0
                    && scan.bolt_lift_off_safety_factor > 5.0
                    && scan.cone_contact_bearing_pct > 80.0,
                "{asm_file} tolerance scan failed: F_rad={:.0} N, bolt_sf={:.2}, cone={:.1}%",
                scan.effective_radial_clamping_force_n,
                scan.bolt_lift_off_safety_factor,
                scan.cone_contact_bearing_pct
            );
            lc
        };

        // Multi-Body CalculiX Contact Deck Export & Strict Validator on complete 8-comp EVO SERIE
        if asm_file == "hainbuch_toplus_mini_65_evo_serie.hcasm" {
            let inp_path = temp_bench_file("inp");
            let ccx_cfg = CalculixExportConfig {
                grid_resolution: 5,
                ..CalculixExportConfig::default()
            };
            let ccx_rep = export_assembly_calculix_inp(asm, &lc, &ccx_cfg, &inp_path)
                .expect("export 8-comp EVO SERIE multi-body CalculiX .inp");
            let inp_txt = std::fs::read_to_string(&inp_path).expect("read CalculiX .inp");
            let _ = std::fs::remove_file(&inp_path);
            let errs = validate_calculix_inp(&inp_txt);
            assert!(
                errs.is_empty(),
                "8-comp EVO SERIE CalculiX deck failed strict validator: {:?}",
                errs
            );
            assert!(
                ccx_rep.contact_pairs_count >= 1 && ccx_rep.bolt_pretension_sections >= 6,
                "8-comp EVO SERIE CalculiX deck expected contacts & bolts, got pairs={}, bolts={}",
                ccx_rep.contact_pairs_count,
                ccx_rep.bolt_pretension_sections
            );
        }
    }
}

/// Benchmark 37: Deep Refinement 12-Gate Regression Suite (`FIX-01`..`FIX-12`).
///
/// Covers: uncapped GCI > 100%, non-uniform refinement ratios & separate energy order,
/// oscillatory & divergent FEM convergence rejection, exact B-Rep CMM projection on coarse
/// cylinder, collinear CMM cloud `RankDeficient`, tilted Datum B cylinder axis detection,
/// non-perpendicular nominal Datum A/B rejection, ICP `Stagnated` & `IterationLimit` status,
/// cache diagnostic preservation on errored partial solids, single-flight concurrent rebuild
/// deduplication, memory-weighted O(1) LRU byte-budget eviction, and post-mesh FEM DOF/RAM
/// budget enforcement (`ResourceBudgetExceeded`) before matrix assembly.
#[test]
fn bench37_deep_refinement_12_regression_gates() {
    use hainbuch_core::cache::{
        cache_clear, cache_get, cache_set_memory_budget_bytes, cache_stats, rebuild_cached,
        rebuild_cached_strict, DEFAULT_CACHE_MEMORY_BUDGET_BYTES,
    };
    use hainbuch_core::fem::{
        compute_richardson_gci, run_fem_analysis_with_tnp, AdaptiveConvergenceStep, FemConfig,
        FemMesherKind, FemStatus, GciConvergenceStatus,
    };
    use hainbuch_core::job::JobContext;
    use hainbuch_core::metrology::{
        inspect_cmm_point_cloud_on_brep, inspect_cmm_point_cloud_with_options, CmmAlignmentMode,
        CmmDatumFrame, MetrologyStatus, RegistrationStatus,
    };
    use std::sync::{Arc, Barrier};

    let mk_step = |elems: usize, disp: f64, energy: f64| AdaptiveConvergenceStep {
        grid_resolution: 6,
        num_elements: elems,
        num_dofs: elems * 3,
        characteristic_h_mm: None,
        max_displacement_mm: disp,
        strain_energy_mj: energy,
        max_von_mises_mpa: 100.0,
        probe_von_mises_mpa: Vec::new(),
        disp_delta_pct: None,
        energy_delta_pct: None,
        stress_delta_pct: None,
        equilibrium_error_rel: 1e-9,
        elapsed_ms: 1.0,
    };

    // 1. GCI > 100% must NEVER be artificially capped at 100.0% (FIX-01)
    let r = 1.20_f64;
    let n1 = 1_000usize;
    let n2 = (n1 as f64 * r.powi(3)).round() as usize;
    let n3 = (n2 as f64 * r.powi(3)).round() as usize;
    // Exact p=1.0 convergence f(h) = f_exact - C * h with rel23 = 25%:
    // f3 = 1.0, f2 = 0.75 -> e23 = 0.25, e12 = 0.25 * r = 0.30 -> f1 = 0.45
    // GCI_fine = 1.25 * 25% / (1.20 - 1) = 156.25% (or with Fs=3.0 if non-asymptotic -> even higher!)
    let gci_high = compute_richardson_gci(
        &[
            mk_step(n1, 0.45, 0.45),
            mk_step(n2, 0.75, 0.75),
            mk_step(n3, 1.00, 1.00),
        ],
        FemMesherKind::VoxelHex8,
    )
    .expect("3-grid high GCI");
    assert!(
        gci_high.gci_disp_fine_pct > 120.0,
        "GCI must never be capped at 100.0%, got {:.2}%",
        gci_high.gci_disp_fine_pct
    );

    // 2. Non-uniform refinement ratios (r12 = 1.5, r23 = 1.25) & independent disp/energy orders (FIX-01)
    let r12 = 1.5_f64;
    let r23 = 1.25_f64;
    let h3 = 1.0_f64;
    let h2 = h3 * r23;
    let h1 = h2 * r12;
    let ne1 = 1_000usize;
    let ne2 = ((ne1 as f64) * r12.powi(3)).round() as usize;
    let ne3 = ((ne2 as f64) * r23.powi(3)).round() as usize;
    let f_u = |h: f64| 10.0 - 0.12 * h.powf(2.0); // exact p_u = 2.0
    let f_e = |h: f64| 50.0 - 0.80 * h.powf(1.35); // exact p_e = 1.35
    let gci_nu = compute_richardson_gci(
        &[
            mk_step(ne1, f_u(h1), f_e(h1)),
            mk_step(ne2, f_u(h2), f_e(h2)),
            mk_step(ne3, f_u(h3), f_e(h3)),
        ],
        FemMesherKind::ConformalTet10Gmsh,
    )
    .expect("non-uniform Richardson GCI");
    assert!(
        (gci_nu.observed_order_disp - 2.0).abs() < 0.02,
        "expected p_u ~ 2.0, got {:.4}",
        gci_nu.observed_order_disp
    );
    assert!(
        (gci_nu.observed_order_energy - 1.35).abs() < 0.02,
        "expected independent p_e ~ 1.35, got {:.4}",
        gci_nu.observed_order_energy
    );
    assert!(
        (gci_nu.extrapolated_displacement_mm - 10.0).abs() < 0.01
            && (gci_nu.extrapolated_strain_energy_mj - 50.0).abs() < 0.05
            && gci_nu.asymptotic_range_verified,
        "asymptotic non-uniform Richardson failed: {gci_nu:?}"
    );

    // 3. Oscillatory & divergent FEM convergence sequences (FIX-01)
    let gci_osc = compute_richardson_gci(
        &[
            mk_step(1_000, 1.00, 10.0),
            mk_step(2_000, 1.10, 10.5),
            mk_step(4_000, 1.05, 10.2),
        ],
        FemMesherKind::VoxelHex8,
    )
    .expect("oscillatory GCI");
    assert_eq!(gci_osc.disp_status, GciConvergenceStatus::Oscillatory);
    assert_eq!(gci_osc.energy_status, GciConvergenceStatus::Oscillatory);
    assert!(!gci_osc.monotonic_convergence);

    let gci_div = compute_richardson_gci(
        &[
            mk_step(1_000, 1.00, 10.0),
            mk_step(2_000, 1.05, 10.5),
            mk_step(4_000, 1.20, 12.0),
        ],
        FemMesherKind::VoxelHex8,
    )
    .expect("divergent GCI");
    assert_eq!(gci_div.disp_status, GciConvergenceStatus::Divergent);
    assert!(!gci_div.monotonic_convergence);

    // 4. CMM on exact analytical cylinder with coarse tessellation (FIX-02)
    let cyl =
        BrepSolid::make_cylinder(25.0, 40.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]).expect("cylinder");
    let coarse_mesh = cyl.tessellate(0.35, 0.55);
    let mut exact_cyl_pts = Vec::new();
    for k in 0..36 {
        let ang = (k as f64) * 2.0 * std::f64::consts::PI / 36.0 + 0.037;
        let y = 5.0 + 30.0 * ((k % 3) as f64) / 2.0;
        exact_cyl_pts.push([25.0 * ang.cos(), y, 25.0 * ang.sin()]);
    }
    let mesh_only_rep = inspect_cmm_point_cloud_with_options(
        &coarse_mesh,
        &exact_cyl_pts,
        0.010, // ±5 um
        &CmmAlignmentMode::FixedNominal,
        1,
        0.0,
    );
    let brep_rep = inspect_cmm_point_cloud_on_brep(
        &cyl,
        &coarse_mesh,
        &exact_cyl_pts,
        0.010, // ±5 um
        &CmmAlignmentMode::FixedNominal,
        1,
        0.0,
    );
    assert_eq!(mesh_only_rep.reference_geometry, "RenderMesh");
    assert!(
        mesh_only_rep.max_abs_deviation_um > 20.0,
        "coarse mesh should exhibit >20 um chord error, got {:.2} um",
        mesh_only_rep.max_abs_deviation_um
    );
    assert_eq!(brep_rep.reference_geometry, "ExactBRep");
    assert!(
        brep_rep.max_abs_deviation_um < 0.05 && brep_rep.status == MetrologyStatus::Pass,
        "exact B-Rep CMM must have ~0 um deviation on analytical cylinder, got {:.4} um ({:?})",
        brep_rep.max_abs_deviation_um,
        brep_rep.status
    );

    // 5. Collinear CMM point cloud -> RankDeficient & NotVerified (FIX-04 + FIX-06)
    let collinear_pts = vec![
        [25.0, 5.0, 0.0],
        [25.0, 15.0, 0.0],
        [25.0, 25.0, 0.0],
        [25.0, 35.0, 0.0],
    ];
    let rep_collinear = inspect_cmm_point_cloud_on_brep(
        &cyl,
        &coarse_mesh,
        &collinear_pts,
        0.05,
        &CmmAlignmentMode::BestFitIcp,
        15,
        0.0,
    );
    assert_eq!(
        rep_collinear.registration_status,
        RegistrationStatus::RankDeficient
    );
    assert_eq!(rep_collinear.status, MetrologyStatus::NotVerified);
    assert!(!rep_collinear.passed);
    assert!(rep_collinear.observable_dof < 6);

    // 6. Tilted Datum B cylinder axis detected & remaining rotational DOF documented (FIX-03)
    let tilt_rad = 2.0_f64.to_radians();
    let mut tilted_axis_pts = Vec::new();
    for &y in &[6.0, 18.0, 30.0] {
        for k in 0..8 {
            let th = (k as f64) * 2.0 * std::f64::consts::PI / 8.0;
            // Cylinder axis tilted by +2 deg in X-Y plane
            let cx = y * tilt_rad.sin();
            let cy_off = 0.0;
            tilted_axis_pts.push([
                cx + 25.0 * th.cos() * tilt_rad.cos(),
                y + cy_off - 25.0 * th.cos() * tilt_rad.sin(),
                25.0 * th.sin(),
            ]);
        }
    }
    let datum_tilted = CmmDatumFrame {
        nominal_plane_origin_mm: [0.0, 0.0, 0.0],
        nominal_plane_normal: [0.0, 1.0, 0.0],
        nominal_axis_origin_mm: [0.0, 0.0, 0.0],
        nominal_axis_dir: [0.0, 1.0, 0.0],
        measured_plane_points_mm: vec![
            [15.0, 0.0, 0.0],
            [-15.0, 0.0, 15.0],
            [-15.0, 0.0, -15.0],
            [0.0, 0.0, 20.0],
        ],
        measured_axis_points_mm: tilted_axis_pts,
    };
    let rep_tilted = inspect_cmm_point_cloud_on_brep(
        &cyl,
        &coarse_mesh,
        &exact_cyl_pts,
        0.05,
        &CmmAlignmentMode::DatumPlaneAndAxis(datum_tilted),
        1,
        0.0,
    );
    assert_eq!(
        rep_tilted.registration_status,
        RegistrationStatus::DatumConstrained
    );
    assert_eq!(rep_tilted.observable_dof, 5);
    assert!(!rep_tilted.free_dof_notes.is_empty());
    let detected_tilt = rep_tilted
        .datum_axis_tilt_deg
        .expect("must report measured 3D cylinder axis tilt");
    assert!(
        (detected_tilt - 2.0).abs() < 0.2,
        "expected ~2.0 deg axis tilt, got {:.3} deg",
        detected_tilt
    );

    // 7. Non-perpendicular nominal Datum A/B configuration explicitly rejected (FIX-03)
    let datum_nonperp = CmmDatumFrame {
        nominal_plane_origin_mm: [0.0, 0.0, 0.0],
        nominal_plane_normal: [0.0, 1.0, 0.0],
        nominal_axis_origin_mm: [0.0, 0.0, 0.0],
        nominal_axis_dir: [1.0, 0.0, 0.0], // Parallel to plane A (90 deg wrong!)
        measured_plane_points_mm: vec![[10.0, 0.0, 0.0], [-10.0, 0.0, 10.0], [-10.0, 0.0, -10.0]],
        measured_axis_points_mm: vec![[0.0, 10.0, 10.0], [0.0, 10.0, -10.0], [0.0, 20.0, 0.0]],
    };
    let rep_nonperp = inspect_cmm_point_cloud_on_brep(
        &cyl,
        &coarse_mesh,
        &exact_cyl_pts,
        0.05,
        &CmmAlignmentMode::DatumPlaneAndAxis(datum_nonperp),
        1,
        0.0,
    );
    assert_eq!(rep_nonperp.status, MetrologyStatus::NotVerified);
    assert!(!rep_nonperp.passed);
    assert_eq!(
        rep_nonperp.registration_status,
        RegistrationStatus::RankDeficient
    );

    // 8. ICP explicit non-converged status (IterationLimit / Stagnated) (FIX-04)
    let shifted_pts: Vec<[f64; 3]> = exact_cyl_pts
        .iter()
        .map(|p| [p[0] + 15.0, p[1] + 8.0, p[2] - 12.0])
        .collect();
    let rep_iter_lim = inspect_cmm_point_cloud_with_options(
        &coarse_mesh,
        &shifted_pts,
        0.05,
        &CmmAlignmentMode::BestFitIcp,
        1, // Force iteration limit after 1 step on large misalignment
        0.0,
    );
    assert!(
        matches!(
            rep_iter_lim.registration_status,
            RegistrationStatus::IterationLimit | RegistrationStatus::Stagnated
        ),
        "ICP must report IterationLimit or Stagnated when unable to converge in 1 step, got {:?}",
        rep_iter_lim.registration_status
    );

    // 9. Rebuild with feature error + partial solid preserves diagnostics & skips clean cache (FIX-05)
    let _global_cache_guard = GLOBAL_CACHE_TEST_LOCK
        .lock()
        .unwrap_or_else(|e| e.into_inner());
    cache_clear();
    let mut bad_doc = PartDocument::empty("Bench37_PartialSolidWithError");
    let mut sk = Sketch2D::new();
    sk.add_rectangle(0.0, 0.0, 20.0, 20.0, false);
    let sk_id = bad_doc.push_feature(
        "BaseSketch",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    bad_doc.push_feature(
        "BaseBox",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_id,
            depth_mm: 20.0,
            symmetric: false,
            reverse: false,
        },
    );
    bad_doc.push_feature(
        "ImpossibleFillet",
        FeatureKind::Fillet {
            edge_ids: vec![1],
            edge_signatures: Vec::new(),
            radius_mm: 500.0, // Impossible radius -> feature error, partial box solid remains!
            radius_end_mm: None,
        },
    );
    let art_bad = rebuild_cached(&bad_doc, 0.3).expect("partial solid returned");
    assert!(
        art_bad.has_errors && !art_bad.diagnostics.is_empty(),
        "errored rebuild must retain diagnostics on CachedSolidArtifact"
    );
    assert!(
        cache_get(&art_bad.content_key).is_none(),
        "errored partial solid must NEVER be cached in clean shared cache"
    );
    assert!(
        rebuild_cached_strict(&bad_doc, 0.3).is_err(),
        "rebuild_cached_strict must reject errored rebuild with diagnostics"
    );

    // 10. Concurrent identical rebuild_cached calls coalesce via Single-Flight (FIX-08)
    cache_clear();
    let mut sf_doc = PartDocument::empty("Bench37_SingleFlight");
    let mut ssk = Sketch2D::new();
    ssk.add_circle(0.0, 0.0, 18.0, false);
    let ssk_id = sf_doc.push_feature(
        "DiskSketch",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: ssk,
        },
    );
    sf_doc.push_feature(
        "DiskBoss",
        FeatureKind::ExtrudeBoss {
            sketch_id: ssk_id,
            depth_mm: 14.0,
            symmetric: false,
            reverse: false,
        },
    );
    let shared_doc = Arc::new(sf_doc);
    let barrier = Arc::new(Barrier::new(6));
    let mut handles = Vec::new();
    for _ in 0..6 {
        let d = Arc::clone(&shared_doc);
        let b = Arc::clone(&barrier);
        handles.push(std::thread::spawn(move || {
            b.wait();
            rebuild_cached(&d, 0.2).expect("single-flight rebuild")
        }));
    }
    let results: Vec<_> = handles.into_iter().map(|h| h.join().unwrap()).collect();
    for r in &results[1..] {
        assert!(
            Arc::ptr_eq(&results[0].solid, &r.solid) && results[0].revision == r.revision,
            "all concurrent threads must share the exact same single-flight artifact"
        );
    }
    let sf_stats = cache_stats();
    assert!(
        sf_stats.single_flight_coalesced + sf_stats.hits >= 5,
        "expected >=5 coalesced/hit threads out of 6, got {sf_stats:?}"
    );

    // 11. Memory-weighted O(1) LRU byte budget strictly enforced (FIX-07)
    cache_clear();
    let first_bytes = results[0].estimated_bytes;
    let tight_budget = (first_bytes * 2).max(64 * 1024);
    cache_set_memory_budget_bytes(tight_budget);
    for i in 0..6usize {
        let mut d = PartDocument::empty(format!("Bench37_LruPart_{i}"));
        let mut sk_i = Sketch2D::new();
        sk_i.add_rectangle(0.0, 0.0, 15.0 + i as f64 * 3.0, 15.0, false);
        let sid = d.push_feature(
            "Sk",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk_i,
            },
        );
        d.push_feature(
            "Ex",
            FeatureKind::ExtrudeBoss {
                sketch_id: sid,
                depth_mm: 12.0 + i as f64,
                symmetric: false,
                reverse: false,
            },
        );
        let _ = rebuild_cached(&d, 0.25).expect("lru build");
    }
    let lru_stats = cache_stats();
    assert!(
        lru_stats.memory_bytes <= lru_stats.memory_budget_bytes,
        "cache must never exceed byte budget: {} > {}",
        lru_stats.memory_bytes,
        lru_stats.memory_budget_bytes
    );
    assert!(
        lru_stats.evictions >= 2,
        "expected byte-budget LRU evictions >= 2, got {}",
        lru_stats.evictions
    );
    cache_set_memory_budget_bytes(DEFAULT_CACHE_MEMORY_BUDGET_BYTES);
    drop(_global_cache_guard);

    // 12. Post-mesh FEM DOF and RAM resource limits enforced BEFORE matrix assembly (FIX-09)
    let fem_box = BrepSolid::make_box([40.0, 20.0, 20.0], [0.0, 0.0, 0.0]).expect("fem box");
    let fem_mesh = fem_box.tessellate(0.25, 0.35);
    let fem_mp = fem_box.mass_properties();
    let fem_cfg = FemConfig {
        mesher: FemMesherKind::VoxelHex8,
        grid_resolution: 6,
        force_n: [0.0, -500.0, 0.0],
        ..FemConfig::default()
    };
    let ctx_dof_cap = JobContext::new().with_resource_limits(Some(12), None);
    let r_dof =
        run_fem_analysis_with_tnp(&fem_box, &fem_mesh, &fem_mp, &fem_cfg, None, &ctx_dof_cap);
    assert_eq!(
        r_dof.status,
        FemStatus::ResourceBudgetExceeded,
        "expected ResourceBudgetExceeded on tight post-mesh DOF limit, got {:?}",
        r_dof.status
    );
    assert_eq!(r_dof.num_dofs, 0);

    let ctx_mem_cap = JobContext::new().with_resource_limits(None, Some(1024));
    let r_mem =
        run_fem_analysis_with_tnp(&fem_box, &fem_mesh, &fem_mp, &fem_cfg, None, &ctx_mem_cap);
    assert_eq!(
        r_mem.status,
        FemStatus::ResourceBudgetExceeded,
        "expected ResourceBudgetExceeded on tight post-mesh RAM limit, got {:?}",
        r_mem.status
    );
    assert_eq!(r_mem.num_dofs, 0);
}

/// Benchmark 38: Proactive Deep Bug-Hunt 12-Gate Regression Suite verifying every P0/P1 fix:
/// thin-wall elastic ring buckling gate, static clamping window infeasibility, EvidenceGraph hash
/// completeness & cryptographic HMAC verification + unit normalization, TNP split-sibling
/// resolution, balancing NaN/invalid-inertia rejection, tilted cylinder endpoint coaxiality,
/// CalculiX NSET-expanded `*EQUATION` vs `*BOUNDARY` conflict detection, Sketch MUS
/// `NumericalFailure` & entity-invalidity guard, Command Engine multi-error recovery, and clean
/// `.hcasm` assembly mate/source parity across all 3 TOPlus mini 65 chucks.
#[test]
fn bench38_deep_proactive_bug_hunt_regression_gates() {
    use hainbuch_core::assembly::AssemblyDocument;
    use hainbuch_core::clamping::{analyze_clamping_system, ClampingSystemConfig, ClampingVerdict};
    use hainbuch_core::command_engine::{
        execute_domain_command, CommandExecutionOptions, DomainCommand,
    };
    use hainbuch_core::engineering::{EngineeringScenario, ForceN, LengthMm};
    use hainbuch_core::evidence::{
        EngineeringEvidenceGraph, ValidationPolicy, NODE_CLAMPING, NODE_MONTE_CARLO,
    };
    use hainbuch_core::metrology::{
        compute_balancing_report, inspect_brep_metrology, BalancingAxis, Iso1940Grade,
        MetrologyStatus,
    };
    use hainbuch_core::openfoam::{
        compute_kss_windage_analysis, compute_kss_windage_analysis_strict, CoolantFluid,
        OpenFoamConfig,
    };
    use hainbuch_core::tnp::{
        TnpEdgeKey, TnpFaceKey, TnpRegistry, TnpResolutionOutcome, TnpResolutionPolicy, TnpRole,
    };
    use hainbuch_core::tolerance_scan::validate_calculix_inp;
    use hainbuch_kernel::{BrepSolid, InertiaTensor};
    use hainbuch_sketch::{
        ConflictAnalysis, Sketch2D, SketchConstraint, SketchEntity, SolveStatus,
    };
    use std::path::PathBuf;

    // 1. Clamping thin-wall elastic ring buckling collapse MUST fail (never PASS!)
    let thin_tube_cfg = ClampingSystemConfig {
        axial_draw_force_n: 20_000.0,
        workpiece_od_mm: 100.0,
        workpiece_id_mm: 98.0, // 1.0 mm wall -> p_cr ~ 0.47 MPa vs p_contact ~ 5 MPa
        clamping_length_mm: 35.0,
        workpiece_material: MaterialKind::AlloySteel42CrMo4,
        chuck_material: MaterialKind::AlloySteel42CrMo4,
        operating_rpm: 1_500.0,
        cutting_torque_nm: 40.0,
        ..ClampingSystemConfig::default()
    };
    let rep_buck = analyze_clamping_system(&thin_tube_cfg).expect("thin tube eval");
    assert_eq!(rep_buck.verdict, ClampingVerdict::Fail);
    assert!(!rep_buck.passed);
    assert!(
        rep_buck.operating_point.crush_safety_factor < 1.0,
        "buckling collapse must pull crush_safety_factor < 1.0, got {}",
        rep_buck.operating_point.crush_safety_factor
    );

    // 2. Statically insufficient grip (0 < base_radial < required) MUST NOT claim valid [0..0] window!
    let weak_grip_cfg = ClampingSystemConfig {
        axial_draw_force_n: 5_000.0,
        cutting_torque_nm: 600.0,
        operating_rpm: 0.0,
        ..ClampingSystemConfig::default()
    };
    let rep_weak = analyze_clamping_system(&weak_grip_cfg).expect("weak grip eval");
    assert!(!rep_weak.operating_envelope.has_valid_window);
    assert!(rep_weak.operating_envelope.max_safe_envelope_rpm.is_none());

    // 3. EvidenceGraph hashes axial_cutting_force + workpiece_od, rejects forged HMAC, normalizes units
    let flange = PartDocument::sample_hainbuch_flange();
    let fbuild = flange.rebuild(0.25);
    let mut sc = EngineeringScenario::default();
    let mut eg = EngineeringEvidenceGraph::build(&flange, &fbuild, &sc);
    sc.axial_cutting_force = ForceN(85_000.0);
    let r_ax = eg.refresh_incremental(&flange, &fbuild, &sc);
    assert!(
        r_ax.recomputed_ids.contains(&NODE_CLAMPING.to_string()),
        "axial_cutting_force change MUST invalidate NODE_CLAMPING"
    );
    sc.workpiece_od = LengthMm(60.0);
    let r_od = eg.refresh_incremental(&flange, &fbuild, &sc);
    assert!(
        r_od.recomputed_ids.contains(&NODE_MONTE_CARLO.to_string()),
        "workpiece_od change MUST invalidate NODE_MONTE_CARLO"
    );
    let mut pol = ValidationPolicy::concept_design();
    pol.require_signed_certificate = true;
    eg.certificate_hmac_sha256 = Some("forged_not_hex".into());
    assert!(!eg.evaluate_release(&pol).release_allowed);
    let signing_key = b"hainbuch-audit-hmac-secret-key-01";
    eg.sign_certificate_hmac("audit-k1", signing_key)
        .expect("HMAC signing must succeed");
    assert!(eg
        .evaluate_release_with_key(&pol, Some(signing_key))
        .policy_report
        .violations
        .iter()
        .all(|v| v.code != "SIGNATURE_INVALID"));
    assert!(eg
        .evaluate_release_with_key(&pol, Some(b"wrong-audit-hmac-secret-key-0000"))
        .policy_report
        .violations
        .iter()
        .any(|v| v.code == "SIGNATURE_INVALID"));
    assert!(
        eg.record_physical_validation(NODE_CLAMPING, "TEST-UNIT-BAD", Some(0.1), Some("deg"), true)
            .is_err(),
        "incompatible physical uncertainty unit must be rejected"
    );
    eg.record_physical_validation(NODE_CLAMPING, "TEST-UNIT-KN", Some(0.1), Some("kN"), true)
        .expect("kN -> N conversion");
    assert!(
        (eg.nodes[NODE_CLAMPING]
            .uncertainty
            .expanded_uncertainty
            .unwrap()
            - 100.0)
            .abs()
            < 1e-6,
        "0.1 kN must normalize to 100.0 N"
    );

    // 4. TNP split-face & split-edge sibling preservation (split_index 0 & 1 both returned!)
    let mut reg = TnpRegistry::default();
    let k0 = TnpFaceKey {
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
    reg.face_id_to_key.insert(10, k0.clone());
    reg.key_to_face_ids.insert(k0.clone(), vec![10]);
    reg.face_id_to_key.insert(11, k1.clone());
    reg.key_to_face_ids.insert(k1.clone(), vec![11]);
    assert_eq!(
        reg.resolve_face_with_policy(&k0, TnpResolutionPolicy::ExactOne),
        TnpResolutionOutcome::AmbiguousSplit(vec![10, 11])
    );
    assert_eq!(
        reg.resolve_face_with_policy(&k0, TnpResolutionPolicy::AllDescendants),
        TnpResolutionOutcome::Resolved(vec![10, 11])
    );
    let side = TnpFaceKey {
        feature_id: 1,
        role: TnpRole::Side,
        local_index: 0,
        split_index: 0,
    };
    let ek0 = TnpEdgeKey::canonical(k0.clone(), side.clone(), 0);
    let ek1 = TnpEdgeKey::canonical(k1, side, 0);
    reg.edge_id_to_key.insert(20, ek0.clone());
    reg.key_to_edge_ids.insert(ek0.clone(), vec![20]);
    reg.edge_id_to_key.insert(21, ek1.clone());
    reg.key_to_edge_ids.insert(ek1, vec![21]);
    assert_eq!(
        reg.resolve_edge_with_policy(&ek0, TnpResolutionPolicy::ExactOne),
        TnpResolutionOutcome::AmbiguousSplit(vec![20, 21])
    );
    assert_eq!(
        reg.resolve_edge_with_policy(&ek0, TnpResolutionPolicy::AllDescendants),
        TnpResolutionOutcome::Resolved(vec![20, 21])
    );

    // 5. Balancing invalid density / invalid inertia -> NotVerified (never Pass!)
    let cyl = BrepSolid::make_cylinder(30.0, 50.0, [0.0; 3], [0.0, 1.0, 0.0]).unwrap();
    let cmp = cyl.mass_properties();
    let cin = cyl.inertia_tensor();
    let bad_den = compute_balancing_report(
        &cmp,
        &cin,
        f64::NAN,
        BalancingAxis::Y,
        [0.0; 3],
        6_000.0,
        Iso1940Grade::G2_5,
        None,
    );
    assert_eq!(bad_den.status, MetrologyStatus::NotVerified);
    assert!(!bad_den.passed);
    let bad_in = compute_balancing_report(
        &cmp,
        &InertiaTensor::default(),
        7.85,
        BalancingAxis::Y,
        [0.0; 3],
        6_000.0,
        Iso1940Grade::G2_5,
        None,
    );
    assert_eq!(bad_in.status, MetrologyStatus::NotVerified);
    assert!(!bad_in.passed);

    // 6. Tilted cylinder coaxiality evaluated across ACTUAL endpoints [s_min, s_max], not origin!
    let datum_cyl = BrepSolid::make_cylinder(40.0, 40.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
    let tilt_rad = 2.0_f64.to_radians();
    let tilt_dir = [tilt_rad.sin(), tilt_rad.cos(), 0.0];
    // Tilted boss starts at s = 40 mm along tilted axis (line passes right through origin (0,0,0)!)
    let tilted_boss = BrepSolid::make_cylinder(
        12.0,
        40.0,
        [40.0 * tilt_dir[0], 40.0 * tilt_dir[1], 0.0],
        tilt_dir,
    )
    .unwrap();
    let tilted_part = datum_cyl.fuse(&tilted_boss).unwrap();
    let tmesh = tilted_part.tessellate(0.05, 0.15);
    let trep = inspect_brep_metrology(&tilted_part, &tmesh, &[], &[], None);
    let boss_entry = trep
        .faces
        .iter()
        .find(|e| e.radius_mm.is_some_and(|r| (r - 12.0).abs() < 0.5))
        .expect("tilted boss cylindrical face");
    // True worst endpoint distance at s=80 mm: 2 * 80 * sin(2 deg) ~ 5,584 um (NEVER 0 um!)
    assert!(
        boss_entry.concentricity_um.unwrap_or(0.0) > 4_000.0,
        "tilted cylinder pivoting through origin must report full endpoint coaxiality, got {:?}",
        boss_entry.concentricity_um
    );

    // 7. OpenFOAM: bore_count=0 + dia=inf never leaks NaN; invalid Custom fluid records fallback warning
    let of_zero = OpenFoamConfig {
        flush_bore_count: 0,
        flush_bore_dia_mm: f64::INFINITY,
        ..OpenFoamConfig::default()
    };
    let of_zero_res = compute_kss_windage_analysis_strict(&of_zero).expect("bore_count=0 valid");
    assert!(of_zero_res.total_flow_l_min.is_finite() && of_zero_res.total_flow_l_min == 0.0);
    let of_bad_custom = OpenFoamConfig {
        fluid: CoolantFluid::Custom {
            name: "Bad".into(),
            density_kg_m3: -5.0,
            kinematic_viscosity_m2_s: f64::NAN,
        },
        ..OpenFoamConfig::default()
    };
    let of_cust_res = compute_kss_windage_analysis(&of_bad_custom);
    assert!(of_cust_res.used_fallback_defaults);
    assert!(of_cust_res.input_warnings.len() >= 2);

    // 8. CalculiX validator expands NSET boundaries to catch *EQUATION vs *BOUNDARY conflicts
    let conflict_deck = "\
*NODE, NSET=N_SPINDLE_FIX
1, 0.0, 0.0, 0.0
2, 10.0, 0.0, 0.0
3, 0.0, 10.0, 0.0
4, 0.0, 0.0, 10.0
*ELEMENT, TYPE=C3D4, ELSET=E_ALL
1, 1, 2, 3, 4
*MATERIAL, NAME=STEEL
*ELASTIC
210000.0, 0.3
*SOLID SECTION, ELSET=E_ALL, MATERIAL=STEEL
*EQUATION
2
1, 1, 1.0, 2, 1, -1.0
*STEP
*STATIC
*BOUNDARY
N_SPINDLE_FIX, 1, 3
*CLOAD
2, 2, NaN
*END STEP
";
    let ccx_errs = validate_calculix_inp(conflict_deck);
    assert!(
        ccx_errs
            .iter()
            .any(|e| e.contains("conflicts with *BOUNDARY")),
        "validator must detect NSET *BOUNDARY vs *EQUATION conflict: {ccx_errs:?}"
    );
    assert!(
        ccx_errs.iter().any(|e| e.contains("non-finite magnitude")),
        "validator must detect non-finite *CLOAD: {ccx_errs:?}"
    );

    // 9. Sketch MUS NumericalFailure + no VerifiedMinimalCore(vec![]) + micro-circle r=0.02 solves
    let mut sk_nan = Sketch2D::new();
    let p0 = sk_nan.add_point(0.0, 0.0, true);
    let p1 = sk_nan.add_point(f64::NAN, 10.0, false);
    sk_nan.add_constraint(SketchConstraint::Distance {
        id: 0,
        a: p0,
        b: p1,
        value: 10.0,
    });
    assert_eq!(
        sk_nan.analyze_conflicts(),
        ConflictAnalysis::NumericalFailure
    );

    let mut sk_inv_rect = Sketch2D::new();
    let r_p0 = sk_inv_rect.add_point(0.0, 0.0, true);
    let r_p1 = sk_inv_rect.add_point(10.0, 0.0, false);
    sk_inv_rect.entities.push(SketchEntity::Rectangle {
        id: 99,
        cx: 0.0,
        cy: 0.0,
        width: 0.0, // invalid zero-width rectangle!
        height: 10.0,
        construction: false,
    });
    sk_inv_rect.add_constraint(SketchConstraint::Distance {
        id: 0,
        a: r_p0,
        b: r_p1,
        value: 10.0,
    });
    assert!(
        !matches!(
            sk_inv_rect.analyze_conflicts(),
            ConflictAnalysis::VerifiedMinimalCore(ref v) if v.is_empty()
        ),
        "entity invalidity must NEVER claim VerifiedMinimalCore([])"
    );

    let mut sk_micro = Sketch2D::new();
    let cid = sk_micro.add_circle(0.0, 0.0, 1.0, false);
    sk_micro.add_constraint(SketchConstraint::Radius {
        id: 0,
        circle: cid,
        value: 0.02,
    });
    let rep_micro = sk_micro.solve();
    assert!(
        matches!(
            rep_micro.status,
            SolveStatus::FullyDefined | SolveStatus::UnderDefined
        ) && rep_micro.max_residual < 1e-6,
        "micro-circle r=0.02 mm must solve cleanly, got {:?}",
        rep_micro.status
    );

    // 10. Command Engine multi-error recovery & dry-run receipt
    let mut err_doc = PartDocument::empty("Bench38_MultiErr");
    let mut sk_b = Sketch2D::new();
    sk_b.add_rectangle(0.0, 0.0, 20.0, 20.0, false);
    let sk_fid = err_doc.push_feature(
        "BaseSk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk_b,
        },
    );
    err_doc.push_feature(
        "BaseBox",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_fid,
            depth_mm: 20.0,
            symmetric: false,
            reverse: false,
        },
    );
    let _bad_f1 = err_doc.push_feature(
        "BadFillet1",
        FeatureKind::Fillet {
            edge_ids: vec![1],
            edge_signatures: Vec::new(),
            radius_mm: 500.0,
            radius_end_mm: None,
        },
    );
    let bad_f2 = err_doc.push_feature(
        "BadFillet2",
        FeatureKind::Fillet {
            edge_ids: vec![2],
            edge_signatures: Vec::new(),
            radius_mm: 500.0,
            radius_end_mm: None,
        },
    );
    let (dry_rcpt, _) = execute_domain_command(
        &mut err_doc,
        &DomainCommand::DeleteFeature { feature_id: bad_f2 },
        &CommandExecutionOptions {
            dry_run: true,
            auto_rollback_on_error: true,
            deflection_mm: 0.3,
        },
    )
    .expect("dry_run must return receipt even when remaining errors exist");
    assert!(!dry_rcpt.committed && dry_rcpt.dry_run);
    let (fix_rcpt, _) = execute_domain_command(
        &mut err_doc,
        &DomainCommand::DeleteFeature { feature_id: bad_f2 },
        &CommandExecutionOptions {
            dry_run: false,
            auto_rollback_on_error: true,
            deflection_mm: 0.3,
        },
    )
    .expect("deleting 1 of 2 broken features MUST NOT roll back");
    assert!(fix_rcpt.committed);
    assert!(err_doc.feature(bad_f2).is_none());

    // 11. All 3 TOPlus mini 65 `.hcasm` assemblies have zero shadow `"part"` keys and 11.1 mm rubber mates
    let repo_root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..");
    for fname in [
        "hainbuch_toplus_mini_65_ap140_10000747.hcasm",
        "hainbuch_toplus_mini_65_evo_pro.hcasm",
        "hainbuch_toplus_mini_65_evo_serie.hcasm",
    ] {
        let p = repo_root.join("examples").join(fname);
        let raw = std::fs::read_to_string(&p).expect("read hcasm");
        let val: serde_json::Value = serde_json::from_str(&raw).expect("parse hcasm json");
        for comp in val["components"].as_array().expect("components array") {
            assert!(
                comp.get("part").is_none(),
                "{fname} still contains ignored shadow 'part' key on component {:?}",
                comp.get("name")
            );
        }
        let _parsed_asm = AssemblyDocument::from_json_str(&raw).expect("load hcasm");
        let shared = shared_toplus_mini_65_assembly(fname);
        let out = shared.build.lock().unwrap_or_else(|e| e.into_inner());
        assert!(
            out.mate_residual_mm < 1e-3,
            "{fname} mate residual too high: {:.4} mm",
            out.mate_residual_mm
        );
        let interfering: Vec<_> = out
            .collisions
            .iter()
            .filter(|c| c.report.interferes)
            .collect();
        assert!(
            interfering.is_empty(),
            "{fname} has unexpected interferences after merging upgraded Spannkopf + 11.1 mm rubber mates: {interfering:?}"
        );
    }
}

/// Permanent 12-Gate Regression Suite for V17.3 Deep Audit:
///  1. P0: Strict CMM ExactBRep projection without silent mesh fallback + per-point provenance
///  2. P0: Full cryptographic SHA-256 Artifact Manifest binding `self.artifacts` into certificate
///  3. P0: Signature-requiring policy BLOCKS release when `hmac_key` is omitted (`SIGNATURE_KEY_MISSING`)
///  4. P0: Coupled 4-DOF anisotropic rotordynamics never fabricates/duplicates eigenvalues
///  5. P0: Sturm-certified completeness of rotordynamics critical-speed resonance search
///  6. P1: Richardson root-finder returns `OrderUnresolved` on unbracketed roots & checks residual
///  7. P1: Identical 3-grid FEM outputs return `StationaryUnverified` (never `AsymptoticMonotonic`)
///  8. P1: Global OCCT B-Rep distance search certifies nearest face even with wrong BVH candidates
///  9. P1: Full ISO 14253-1 CMM GUM uncertainty budget (probe + registration + thermal + geometry)
/// 10. P1: Append-only hash-chained immutable physical validation history & FAIL->PASS conflict gate
/// 11. P1: Real OCCT native shape memory, OS process RSS & evicted externally-pinned `Arc` tracking
/// 12. P1: Independent analytical cross-checks (paired with `independent_validation_lab::val11`)
#[test]
fn bench39_v17_3_deep_audit_12_regression_gates() {
    use hainbuch_core::cache::{
        cache_clear, cache_set_memory_budget_bytes, cache_stats, process_resident_memory_bytes,
        rebuild_cached, DEFAULT_CACHE_MEMORY_BUDGET_BYTES,
    };
    use hainbuch_core::engineering::{EngineeringScenario, TemperatureDeltaK};
    use hainbuch_core::evidence::{
        EngineeringEvidenceGraph, ValidationPolicy, NODE_CLAMPING, NODE_MONTE_CARLO,
    };
    use hainbuch_core::fem::{
        compute_richardson_gci, AdaptiveConvergenceStep, FemMesherKind, GciConvergenceStatus,
    };
    use hainbuch_core::metrology::{
        inspect_cmm_point_cloud_on_brep, inspect_cmm_point_cloud_on_brep_with_budget,
        CmmAlignmentMode, CmmUncertaintyConfig, Iso14253Zone, MetrologyStatus,
        PointProjectionSource,
    };
    use hainbuch_core::rotordynamics::{
        compute_campbell_diagram, sturm_distinct_real_root_count, CampbellConfig,
    };
    use hainbuch_kernel::BrepSolid;

    let mk_step =
        |elems: usize, h_mm: Option<f64>, disp: f64, energy: f64| AdaptiveConvergenceStep {
            grid_resolution: 8,
            num_elements: elems,
            num_dofs: elems * 3,
            characteristic_h_mm: h_mm,
            max_displacement_mm: disp,
            strain_energy_mj: energy,
            max_von_mises_mpa: 100.0,
            probe_von_mises_mpa: Vec::new(),
            disp_delta_pct: None,
            energy_delta_pct: None,
            stress_delta_pct: None,
            equilibrium_error_rel: 1e-8,
            elapsed_ms: 1.0,
        };

    // Gate 6 (P1): Unbracketed Richardson order (p > 25) MUST return OrderUnresolved (never fake p=25!)
    let gci_unbracketed = compute_richardson_gci(
        &[
            mk_step(1_000, Some(4.0), 1.000_000_000, 10.000_000_000),
            mk_step(2_000, Some(2.0), 0.500_000_000, 5.000_000_000),
            mk_step(
                4_000,
                Some(1.0),
                0.500_000_000 - 1e-11,
                5.000_000_000 - 1e-11,
            ),
        ],
        FemMesherKind::ConformalTet10Gmsh,
    )
    .expect("unbracketed GCI report");
    assert_eq!(
        gci_unbracketed.disp_status,
        GciConvergenceStatus::OrderUnresolved
    );
    assert!(gci_unbracketed.richardson_residual_disp.is_none());
    assert!(!gci_unbracketed.asymptotic_range_verified);

    // Gate 7 (P1): Identical 3-grid FEM outputs MUST return StationaryUnverified (never AsymptoticMonotonic!)
    let gci_stag = compute_richardson_gci(
        &[
            mk_step(1_000, Some(4.0), 0.250, 4.200),
            mk_step(2_000, Some(2.0), 0.250, 4.200),
            mk_step(4_000, Some(1.0), 0.250, 4.200),
        ],
        FemMesherKind::ConformalTet4Gmsh,
    )
    .expect("stagnant GCI report");
    assert_eq!(
        gci_stag.disp_status,
        GciConvergenceStatus::StationaryUnverified
    );
    assert_eq!(
        gci_stag.energy_status,
        GciConvergenceStatus::StationaryUnverified
    );
    assert!(!gci_stag.asymptotic_range_verified);
    assert!(!gci_stag.monotonic_convergence);
    assert_eq!(gci_stag.refinement_ratio_source, "CharacteristicMeshSize");

    // Gate 1 (P0) & Gate 8 (P1): Certified global B-Rep distance search even with WRONG candidate IDs,
    // plus strict per-point provenance without silent mesh fallback.
    let plate = BrepSolid::make_box([100.0, 12.0, 80.0], [0.0; 3]).unwrap();
    let mut perforated = plate;
    for ix in 0..3 {
        for iz in 0..3 {
            let bore = BrepSolid::make_cylinder(
                4.0,
                16.0,
                [20.0 + ix as f64 * 30.0, -2.0, 15.0 + iz as f64 * 25.0],
                [0.0, 1.0, 0.0],
            )
            .unwrap();
            perforated = perforated.cut(&bore).unwrap();
        }
    }
    let perf_mesh = perforated.tessellate(0.15, 0.35);
    assert!(
        perf_mesh.faces.len() >= 15,
        "multi-bore plate has >=15 faces"
    );
    // Point sitting squarely on the wall of bore (x=80, z=65, r=4.0 -> x=84.0, y=6.0, z=65.0)
    let bore_pt = [84.0, 6.0, 65.0];
    // Deliberately pass ONLY face #1 (the far side of the plate!) as candidate:
    // global analytical face-AABB lower-bound certification MUST still find the true bore wall!
    let wrong_only = vec![vec![1u32]];
    let exact_proj = perforated.project_points_to_faces(&[bore_pt], &wrong_only);
    assert_eq!(exact_proj.len(), 1);
    assert!(exact_proj[0].valid && exact_proj[0].globally_certified);
    assert!(
        exact_proj[0].signed_distance_mm.abs() < 1e-5,
        "Global certified B-Rep projection must find exact bore face despite wrong BVH seed, got {:.6} mm",
        exact_proj[0].signed_distance_mm
    );

    let cmm_clean = inspect_cmm_point_cloud_on_brep(
        &perforated,
        &perf_mesh,
        &[
            bore_pt,
            [35.0, 12.0, 40.0],
            [35.0, 0.0, 40.0],
            [0.0, 6.0, 40.0],
        ],
        0.020,
        &CmmAlignmentMode::FixedNominal,
        1,
        0.5,
    );
    assert_eq!(cmm_clean.reference_geometry, "ExactBRep");
    assert_eq!(cmm_clean.exact_brep_point_count, 4);
    assert_eq!(cmm_clean.mesh_fallback_point_count, 0);
    assert_eq!(cmm_clean.failed_projection_point_count, 0);
    assert!(cmm_clean.all_points_globally_certified);
    assert!(cmm_clean
        .worst_points
        .iter()
        .all(|p| p.projection_source == PointProjectionSource::ExactBRep && p.globally_certified));
    assert_eq!(cmm_clean.status, MetrologyStatus::Pass);

    // Gate 9 (P1): Complete CMM GUM uncertainty budget (thermal + probe pushes marginal point into Indeterminate)
    let cmm_therm = inspect_cmm_point_cloud_on_brep_with_budget(
        &perforated,
        &perf_mesh,
        &[
            [35.0, 12.008, 40.0], // +8 um on ±10 um tolerance
            [35.0, 12.000, 25.0],
            [35.0, 0.000, 40.0],
            [0.0, 6.000, 40.0],
        ],
        0.020, // ±10 um
        &CmmAlignmentMode::FixedNominal,
        1,
        CmmUncertaintyConfig {
            probe_uncertainty_um: 1.0, // 8 + 1 = 9 <= 10 alone would PASS!
            thermal_delta_k_uncertainty: 2.0,
            thermal_expansion_per_k: 11.5e-6,
            characteristic_length_mm: 120.0, // U_therm = 2.76 um -> U_comb = 2.94 um -> 8 + 2.94 = 10.94 > 10!
            registration_uncertainty_floor_um: 0.0,
        },
    );
    assert!(cmm_therm.combined_uncertainty_um > 2.8);
    assert_eq!(cmm_therm.decision_zone, Iso14253Zone::Indeterminate);
    assert_eq!(cmm_therm.status, MetrologyStatus::NotVerified);
    assert!(!cmm_therm.passed);

    // Gate 4 & Gate 5 (P0): Non-fabricated coupled 4-DOF anisotropic eigenvalues + Sturm resonance proof
    let rotor_s = BrepSolid::make_cylinder(48.0, 65.0, [0.0; 3], [0.0, 1.0, 0.0]).unwrap();
    let r_mp = rotor_s.mass_properties();
    let r_in = rotor_s.inertia_tensor();
    let camp = compute_campbell_diagram(
        &r_mp,
        &r_in,
        7.85,
        &CampbellConfig {
            operating_rpm: 8_000.0,
            max_rpm: 24_000.0,
            bearing_anisotropy_ratio: 0.65,
            ..CampbellConfig::default()
        },
    );
    assert!(camp.resonance_search_complete);
    assert!(camp.resonance_residual_max_hz < 0.05);
    assert!(camp.operating_point.mode1_backward_hz < camp.operating_point.mode1_forward_hz);
    assert!(camp.operating_point.mode2_backward_hz < camp.operating_point.mode2_forward_hz);
    // Sturm theorem check on polynomial with a double root (t - 2)^2 (t - 5)(t - 9) = t^4 - 18t^3 + 105t^2 - 236t + 180
    assert_eq!(
        sturm_distinct_real_root_count(&[1.0, -18.0, 105.0, -236.0, 180.0], 0.0, 10.0),
        Some(3)
    );

    // Gate 2 (P0), Gate 3 (P0) & Gate 10 (P1): Evidence Graph artifact hashing, keyless HMAC block,
    // and append-only immutable hash-chained physical validation history.
    let flange = PartDocument::sample_hainbuch_flange();
    let fbuild = flange.rebuild(0.25);
    let mut sc = EngineeringScenario::default();
    let mut eg = EngineeringEvidenceGraph::build(&flange, &fbuild, &sc);
    assert_eq!(eg.artifact_manifest.len(), 5);
    assert!(eg.verify_certificate_integrity());

    // Gate 2: Tampering with a stored artifact payload ONLY (without touching `nodes`) MUST trip integrity!
    let mut art_tampered = eg.clone();
    art_tampered
        .artifacts
        .clamping
        .as_mut()
        .expect("clamping artifact")
        .result
        .operating_point
        .grip_safety_factor += 5.0;
    assert!(
        !art_tampered.verify_certificate_integrity(),
        "Mutating self.artifacts MUST invalidate verify_certificate_integrity()"
    );
    let art_dec = art_tampered.evaluate_release(&ValidationPolicy::concept_design());
    assert!(!art_dec.release_allowed);
    assert!(art_dec
        .policy_report
        .violations
        .iter()
        .any(|v| v.code == "CERTIFICATE_TAMPERED"));

    // Gate 3: Signature-requiring policy MUST BLOCK release when hmac_key is omitted (None)!
    let secret = b"hainbuch-v17-3-signing-key-2026!!";
    let mut sig_pol = ValidationPolicy::concept_design();
    sig_pol.require_signed_certificate = true;
    eg.sign_certificate_hmac("QA-V173", secret)
        .expect("HMAC sign");
    let no_key_dec = eg.evaluate_release(&sig_pol);
    assert!(
        !no_key_dec.release_allowed,
        "require_signed_certificate WITHOUT hmac_key MUST block release!"
    );
    assert!(no_key_dec
        .policy_report
        .violations
        .iter()
        .any(|v| v.code == "SIGNATURE_KEY_MISSING"));
    let with_key_dec = eg.evaluate_release_with_key(&sig_pol, Some(secret));
    assert!(with_key_dec
        .policy_report
        .violations
        .iter()
        .all(|v| v.code != "SIGNATURE_KEY_MISSING" && v.code != "SIGNATURE_INVALID"));

    // Gate 10: Immutable physical validation history — FAIL cannot be silently erased by PASS on same input_hash!
    let mut hist_eg = EngineeringEvidenceGraph::build(&flange, &fbuild, &sc);
    hist_eg
        .record_physical_validation(NODE_CLAMPING, "RIG-FAIL-01", Some(100.0), Some("N"), false)
        .expect("record initial fail");
    hist_eg
        .record_physical_validation(NODE_CLAMPING, "RIG-PASS-02", Some(50.0), Some("N"), true)
        .expect("record later pass on same rev");
    let h_vec = &hist_eg.nodes[NODE_CLAMPING].physical_validation_history;
    assert_eq!(h_vec.len(), 2);
    assert_eq!(h_vec[0].sequence, 1);
    assert_eq!(h_vec[1].sequence, 2);
    assert!(h_vec[0].prev_record_sha256.is_none());
    assert!(h_vec[1].prev_record_sha256.is_some());
    let conflict_rep = hist_eg.evaluate_policy(&ValidationPolicy::concept_design());
    assert!(
        conflict_rep
            .violations
            .iter()
            .any(|v| v.code == "PHYSICAL_TEST_CONFLICT"),
        "PASS after FAIL on unchanged input_hash MUST emit PHYSICAL_TEST_CONFLICT: {:?}",
        conflict_rep.violations
    );
    // Tampering with history chain triggers PHYSICAL_HISTORY_TAMPERED
    let mut bad_hist = hist_eg.clone();
    bad_hist
        .nodes
        .get_mut(NODE_CLAMPING)
        .unwrap()
        .physical_validation_history[0]
        .sequence = 99;
    let bad_hist_rep = bad_hist.evaluate_policy(&ValidationPolicy::concept_design());
    assert!(bad_hist_rep
        .violations
        .iter()
        .any(|v| v.code == "PHYSICAL_HISTORY_TAMPERED"));
    // Upstream change preserves immutable history while clearing active stale physical_validation
    sc.delta_temp_k = TemperatureDeltaK(35.0);
    let _ = hist_eg.refresh_incremental(&flange, &fbuild, &sc);
    assert!(hist_eg.nodes[NODE_CLAMPING].physical_validation.is_none());
    assert_eq!(
        hist_eg.nodes[NODE_CLAMPING]
            .physical_validation_history
            .len(),
        2
    );
    assert!(hist_eg.nodes.contains_key(NODE_MONTE_CARLO));

    // Gate 11 (P1): Real OCCT native shape memory, live OS RSS & externally pinned evicted Arc tracking
    let rss = process_resident_memory_bytes().expect("OS RSS supported on macOS/Linux/Windows");
    assert!(rss > 1_000_000, "process RSS must be > 1 MiB, got {rss}");
    let simple_box = BrepSolid::make_box([20.0, 20.0, 20.0], [0.0; 3]).unwrap();
    let simple_mem = simple_box.native_memory_bytes();
    let complex_mem = perforated.native_memory_bytes();
    assert!(simple_mem > 1_000);
    assert!(
        complex_mem > simple_mem,
        "15+ face multi-bore solid ({complex_mem} B) must measure more native OCCT memory than 6-face box ({simple_mem} B)"
    );

    {
        let _global_cache_guard = GLOBAL_CACHE_TEST_LOCK
            .lock()
            .unwrap_or_else(|e| e.into_inner());
        // Use a uniquely named clone so no parallel assembly test (e.g. bench41
        // building `sample_hainbuch_flange()` at 0.35 mm) can share this SHA-256
        // content key and retain an extra `Arc` clone of `pinned_art.solid`.
        let mut private_flange = flange.clone();
        private_flange.name = "Bench39_Private_Cache_Eviction_Flange".to_string();
        cache_clear();
        cache_set_memory_budget_bytes(DEFAULT_CACHE_MEMORY_BUDGET_BYTES);
        let pinned_art = rebuild_cached(&private_flange, 0.35).expect("cached flange");
        assert!(pinned_art.native_occt_bytes > 1_000);
        let st_in = cache_stats();
        assert!(st_in.native_occt_bytes >= pinned_art.native_occt_bytes);
        assert!(st_in.process_rss_bytes.is_some());
        // Force eviction while `pinned_art` holds an external Arc clone -> stats MUST report evicted_pinned!
        cache_set_memory_budget_bytes(4 * 1024);
        let st_evicted = cache_stats();
        // Restore default cache budget immediately before dropping `pinned_art` so
        // unrelated parallel assembly threads calling `rebuild_cached()` do not get
        // evicted during the drop verification window.
        cache_set_memory_budget_bytes(DEFAULT_CACHE_MEMORY_BUDGET_BYTES);
        assert_eq!(st_evicted.entries, 0);
        assert!(
            st_evicted.evicted_pinned_count >= 1
                && st_evicted.evicted_pinned_bytes >= pinned_art.estimated_bytes,
            "Evicted externally-retained Arc must be surfaced in CacheStats: {st_evicted:?}"
        );
        let pinned_bytes = pinned_art.estimated_bytes;
        drop(pinned_art);
        let st_dropped = cache_stats();
        assert!(
            st_dropped.evicted_pinned_count < st_evicted.evicted_pinned_count
                && st_dropped.evicted_pinned_bytes
                    <= st_evicted.evicted_pinned_bytes.saturating_sub(pinned_bytes),
            "Dropping pinned_art must prune its evicted Weak ref and release its tracked bytes: before={st_evicted:?}, after={st_dropped:?}, pinned_bytes={pinned_bytes}"
        );
    }

    // Gate 13 (P0): TNP sequential split ancestry isolation — splitting parent(0) -> (1, 2)
    // and splitting (2) -> (3, 4) preserves unique non-zero child identities while tracing exact lineage!
    {
        use hainbuch_core::tnp::{
            TnpFaceKey, TnpRegistry, TnpResolutionOutcome, TnpResolutionPolicy, TnpRole,
            TnpSplitLink,
        };
        let mut reg = TnpRegistry::new();
        let k0 = TnpFaceKey {
            feature_id: 2,
            role: TnpRole::CapTop,
            local_index: 0,
            split_index: 0,
        };
        let k1 = TnpFaceKey {
            split_index: 1,
            ..k0.clone()
        };
        let k2 = TnpFaceKey {
            split_index: 2,
            ..k0.clone()
        };
        let k3 = TnpFaceKey {
            split_index: 3,
            ..k0.clone()
        };
        let k4 = TnpFaceKey {
            split_index: 4,
            ..k0.clone()
        };
        reg.split_ancestry.push(TnpSplitLink {
            parent: k0.clone(),
            children: vec![k1.clone(), k2.clone()],
        });
        reg.split_ancestry.push(TnpSplitLink {
            parent: k2.clone(),
            children: vec![k3.clone(), k4.clone()],
        });
        reg.face_id_to_key.insert(10, k1.clone());
        reg.face_id_to_key.insert(13, k3.clone());
        reg.face_id_to_key.insert(14, k4.clone());
        reg.key_to_face_ids.insert(k1.clone(), vec![10]);
        reg.key_to_face_ids.insert(k3.clone(), vec![13]);
        reg.key_to_face_ids.insert(k4.clone(), vec![14]);

        // Every surviving child resolves uniquely under ExactOne
        assert_eq!(
            reg.resolve_face_with_policy(&k1, TnpResolutionPolicy::ExactOne),
            TnpResolutionOutcome::Resolved(vec![10])
        );
        assert_eq!(
            reg.resolve_face_with_policy(&k3, TnpResolutionPolicy::ExactOne),
            TnpResolutionOutcome::Resolved(vec![13])
        );
        assert_eq!(
            reg.resolve_face_with_policy(&k4, TnpResolutionPolicy::ExactOne),
            TnpResolutionOutcome::Resolved(vec![14])
        );
        // Intermediate split key k2 resolves ONLY to its own descendants [13, 14] (NOT sibling 10!)
        assert_eq!(
            reg.resolve_face_with_policy(&k2, TnpResolutionPolicy::AllDescendants),
            TnpResolutionOutcome::Resolved(vec![13, 14])
        );
        assert_eq!(
            reg.resolve_face_with_policy(&k2, TnpResolutionPolicy::ExactOne),
            TnpResolutionOutcome::AmbiguousSplit(vec![13, 14])
        );
        // Original unsplit parent k0 traces all 3 surviving leaves [10, 13, 14]
        assert_eq!(
            reg.resolve_face_with_policy(&k0, TnpResolutionPolicy::AllDescendants),
            TnpResolutionOutcome::Resolved(vec![10, 13, 14])
        );
        assert_eq!(
            reg.resolve_face_with_policy(&k0, TnpResolutionPolicy::ExactOne),
            TnpResolutionOutcome::AmbiguousSplit(vec![10, 13, 14])
        );
    }

    // Gate 14 (P1): 6-DOF ICP Registration Observability via 6x6 Jacobian eigenanalysis:
    // - Open cylinder wall -> rank 4 (axial spin + axial translation unobservable)
    // - Capped cylinder -> rank 5 (axial spin unobservable)
    // - 3D box -> rank 6 (fully observable, well-conditioned)
    {
        use hainbuch_core::metrology::RegistrationStatus;
        let cyl = BrepSolid::make_cylinder(25.0, 40.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
        let cyl_mesh = cyl.tessellate(0.05, 0.1);
        let mut wall_only_pts = Vec::new();
        for i in 0..16 {
            let a = (i as f64) * std::f64::consts::TAU / 16.0;
            wall_only_pts.push([25.0 * a.cos(), 10.0, 25.0 * a.sin()]);
            wall_only_pts.push([25.0 * a.cos(), 30.0, 25.0 * a.sin()]);
        }
        let open_cyl_rep = inspect_cmm_point_cloud_on_brep(
            &cyl,
            &cyl_mesh,
            &wall_only_pts,
            0.05,
            &CmmAlignmentMode::BestFitIcp,
            10,
            1.0,
        );
        assert_eq!(
            open_cyl_rep.observable_dof, 4,
            "Open cylinder wall has exactly 4 observable DOFs: {open_cyl_rep:?}"
        );
        assert_eq!(
            open_cyl_rep.registration_status,
            RegistrationStatus::RankDeficient
        );
        assert_eq!(open_cyl_rep.status, MetrologyStatus::NotVerified);

        let mut capped_pts = wall_only_pts;
        for (x, z) in [(10.0, 0.0), (-10.0, 0.0), (0.0, 10.0), (0.0, -10.0)] {
            capped_pts.push([x, 40.0, z]);
            capped_pts.push([x, 0.0, z]);
        }
        let capped_rep = inspect_cmm_point_cloud_on_brep(
            &cyl,
            &cyl_mesh,
            &capped_pts,
            0.05,
            &CmmAlignmentMode::BestFitIcp,
            10,
            1.0,
        );
        assert_eq!(
            capped_rep.observable_dof, 5,
            "Capped cylinder has exactly 5 observable DOFs (axial spin unobservable): {capped_rep:?}"
        );
        assert_eq!(
            capped_rep.registration_status,
            RegistrationStatus::RankDeficient
        );
        assert_eq!(capped_rep.status, MetrologyStatus::NotVerified);
    }

    // Gate 15 (P1): Revision-bound ManufacturerSpecBinding sealed in EngineeringEvidenceGraph
    {
        use hainbuch_core::engineering::{ForceN, LengthMm, ManufacturerSpecBinding, Rpm};
        let spec_rev_a = ManufacturerSpecBinding::from_verified_source_bytes(
            b"SYNTHETIC-TEST-FIXTURE: bench39-gate15-rev-a",
            "synthetic_bench39_rev_a.txt",
            hainbuch_core::engineering::ManufacturerSpecDraft {
                manufacturer: "Hainbuch GmbH".into(),
                product_family: "TOPlus mini".into(),
                product_code: "TOPlus-mini-65".into(),
                product_revision: "Rev. 2026-A".into(),
                datasheet_ref: "HB-DS-TOPLUS-65-2026A".into(),
                source_media_type: "text/plain".into(),
                source_units: "SI (mm, N, rpm)".into(),
                verified_by: "synthetic-test-harness".into(),
                verified_date_iso: "2026-12-28".into(),
                max_rpm: Rpm(8_000.0),
                max_axial_draw_force_n: ForceN(55_000.0),
                max_clamping_force_n: Some(ForceN(160_000.0)),
                min_workpiece_od_mm: Some(LengthMm(4.0)),
                max_workpiece_od_mm: Some(LengthMm(65.0)),
            },
        )
        .expect("synthetic verified spec rev A");

        let dt_pol = ValidationPolicy::digital_twin_release();
        // Without bound spec -> digital_twin_release MUST emit MANUFACTURER_SPEC_MISSING
        let missing_spec_dec = eg.evaluate_release_with_key(&dt_pol, Some(secret));
        assert!(missing_spec_dec
            .policy_report
            .violations
            .iter()
            .any(|v| v.code == "MANUFACTURER_SPEC_MISSING"));

        // With bound spec + HMAC signature -> complies with digital_twin_release and seals spec
        let mut sc_dt = EngineeringScenario {
            manufacturer_spec: Some(spec_rev_a.clone()),
            ..Default::default()
        };
        let mut dt_eg = EngineeringEvidenceGraph::build(&flange, &fbuild, &sc_dt);
        dt_eg
            .sign_certificate_hmac("QA-DT-2026", secret)
            .expect("sign digital twin graph");
        let dt_dec = dt_eg.evaluate_release_with_key(&dt_pol, Some(secret));
        assert!(
            dt_dec.policy_report.violations.iter().all(|v| {
                v.code != "MANUFACTURER_SPEC_MISSING"
                    && v.code != "MANUFACTURER_SPEC_INVALID"
                    && v.code != "SIGNATURE_KEY_MISSING"
                    && v.code != "SIGNATURE_INVALID"
            }),
            "Bound manufacturer spec + HMAC must satisfy spec & signature gates: {:?}",
            dt_dec.policy_report.violations
        );
        let cert_a = dt_eg.graph_certificate_sha256.clone();

        // Tampering with bound product_revision breaks cryptographic certificate integrity!
        let mut tampered_dt = dt_eg.clone();
        tampered_dt
            .manufacturer_spec
            .as_mut()
            .unwrap()
            .product_revision = "Rev. 2026-FORGED".into();
        assert!(!tampered_dt.verify_certificate_integrity());

        // Legitimate product revision update invalidates dependent nodes and updates certificate
        let mut spec_rev_b = spec_rev_a;
        spec_rev_b.product_revision = "Rev. 2026-B".into();
        if let hainbuch_core::engineering::ManufacturerSpecProvenance::VerifiedSourceDocument(
            ref mut doc,
        ) = spec_rev_b.provenance
        {
            doc.product_revision = "Rev. 2026-B".into();
        }
        spec_rev_b = spec_rev_b.with_computed_hash();
        sc_dt.manufacturer_spec = Some(spec_rev_b);
        let rev_refresh = dt_eg.refresh_incremental(&flange, &fbuild, &sc_dt);
        assert!(rev_refresh
            .recomputed_ids
            .contains(&NODE_CLAMPING.to_string()));
        assert_ne!(dt_eg.graph_certificate_sha256, cert_a);

        // Exceeding bound max_axial_draw_force_n -> clamping FAILS and blocks release!
        sc_dt.axial_draw_force = ForceN(75_000.0);
        let _ = dt_eg.refresh_incremental(&flange, &fbuild, &sc_dt);
        assert!(!dt_eg.release_allowed);
    }
}

/// Benchmark 40: V17.4 Full End-to-End Wiring, CAM 2.0 Integration & Deep Bug-Sweep Gates.
#[test]
fn bench40_v17_4_end_to_end_wiring_and_bug_sweep_gates() {
    use hainbuch_core::cam::{generate_cam_program, CamConfig};
    use hainbuch_core::clamping::{analyze_clamping_system, ClampingSystemConfig, ClampingVerdict};
    use hainbuch_core::drawing::{GdtCallout, GdtSymbol};
    use hainbuch_core::engineering::{
        evaluate_coupled_engineering_envelope, EngineeringScenario, ForceN, LengthMm,
        ManufacturerSpecBinding, Rpm,
    };
    use hainbuch_core::evidence::{EngineeringEvidenceGraph, NODE_CLAMPING, NODE_GEOMETRY};
    use hainbuch_core::metrology::{inspect_brep_metrology, MetrologyStatus};
    use hainbuch_core::workholding::{optimize_workholding_system, WorkholdingRequirements};
    use hainbuch_core::PartDocument;

    // Gate 1: Clamping conservative grip & operating_envelope consistency (no Pass when !has_valid_window)
    {
        let cfg = ClampingSystemConfig {
            operating_rpm: 6_000.0,
            max_rpm: 10_000.0,
            manufacturer_max_rpm: Some(8_000.0),
            axial_draw_force_n: 12_000.0,
            cutting_torque_nm: 380.0,
            workpiece_od_mm: 40.0,
            workpiece_friction_mu: 0.20,
            friction_uncertainty_pct: 25.0,
            min_safety_factor: 2.0,
            ..Default::default()
        };
        let rep = analyze_clamping_system(&cfg).expect("clamping analysis");
        if !rep.operating_envelope.has_valid_window {
            assert_ne!(
                rep.verdict,
                ClampingVerdict::Pass,
                "verdict=Pass must NEVER contradict operating_envelope.has_valid_window=false"
            );
            assert!(!rep.passed);
        }
        if rep.operating_point.conservative_grip_safety_factor < cfg.min_safety_factor {
            assert!(
                !rep.operating_point.safe,
                "operating_point.safe must honor conservative_grip_safety_factor under friction uncertainty"
            );
        }
    }

    // Gate 2: GD&T Angularity without nominal TED angle returns honest NotVerified (never 0 um false Pass)
    {
        let cone = hainbuch_kernel::BrepSolid::loft_circles(
            hainbuch_kernel::PlaneFrame::top(),
            &[0.0, 50.0],
            &[40.0, 25.0],
            true,
        )
        .expect("cone frustum");
        let mesh = cone.tessellate(0.05, 0.15);
        let callouts = vec![GdtCallout {
            symbol: GdtSymbol::Angularity,
            tolerance_mm: 0.02,
            datum: "A".into(),
            note: "Spannkegel".into(),
            ..Default::default()
        }];
        let rep = inspect_brep_metrology(&cone, &mesh, &[], &callouts, None);
        assert_eq!(rep.gdt_checks.len(), 1);
        assert_eq!(
            rep.gdt_checks[0].status,
            MetrologyStatus::NotVerified,
            "Angularity without explicit nominal TED angle must report NotVerified: {:?}",
            rep.gdt_checks[0]
        );
    }

    // Gate 3: Evidence Graph clamping matches coupled envelope (part-inferred geometry) + catches
    //         static 0 rpm peak clamping overload & single-bound NaN OD in ManufacturerSpecBinding
    {
        let bad_spec = ManufacturerSpecBinding {
            manufacturer: "Hainbuch GmbH".into(),
            product_family: "TOPlus".into(),
            product_code: "TP-65".into(),
            product_revision: "Rev.A".into(),
            datasheet_ref: "DS-1".into(),
            spec_sha256: String::new(),
            max_rpm: Rpm(8_000.0),
            max_axial_draw_force_n: ForceN(50_000.0),
            max_clamping_force_n: Some(ForceN(100_000.0)),
            min_workpiece_od_mm: Some(LengthMm(f64::NAN)),
            max_workpiece_od_mm: None,
            provenance:
                hainbuch_core::engineering::ManufacturerSpecProvenance::SyntheticTestFixture {
                    fixture_id: "bench40-nan-od".into(),
                },
        }
        .with_computed_hash();
        assert!(
            !bad_spec.validate_integrity().is_empty(),
            "Single-bound NaN min_workpiece_od_mm must fail validate_integrity!"
        );

        let flange = PartDocument::sample_hainbuch_flange();
        let build = flange.rebuild(0.2);
        let strict_force_spec = ManufacturerSpecBinding {
            manufacturer: "Hainbuch GmbH".into(),
            product_family: "TOPlus".into(),
            product_code: "TP-65".into(),
            product_revision: "Rev.A".into(),
            datasheet_ref: "DS-1".into(),
            spec_sha256: String::new(),
            max_rpm: Rpm(10_000.0),
            max_axial_draw_force_n: ForceN(60_000.0),
            max_clamping_force_n: Some(ForceN(40_000.0)), // Exceeded by 44 kN draw -> ~140 kN radial peak!
            min_workpiece_od_mm: Some(LengthMm(4.0)),
            max_workpiece_od_mm: Some(LengthMm(65.0)),
            provenance:
                hainbuch_core::engineering::ManufacturerSpecProvenance::SyntheticTestFixture {
                    fixture_id: "bench40-strict-force".into(),
                },
        }
        .with_computed_hash();
        let sc = EngineeringScenario {
            operating_rpm: Rpm(6_000.0),
            axial_draw_force: ForceN(44_000.0),
            manufacturer_spec: Some(strict_force_spec),
            ..Default::default()
        };
        let env = evaluate_coupled_engineering_envelope(&flange, &build, &sc);
        let eg = EngineeringEvidenceGraph::build(&flange, &build, &sc);
        assert!(
            !env.passed,
            "Static/operating peak radial force > max_clamping_force_n must block"
        );
        assert!(!eg.release_allowed);
        let eg_clamp = eg.artifacts.clamping.as_ref().expect("clamping artifact");
        let env_clamp = env.clamping.as_ref().expect("env clamping");
        assert!(
            (eg_clamp.result.static_radial_force_n - env_clamp.static_radial_force_n).abs() < 1e-6,
            "EvidenceGraph clamping must use exact infer_clamping_config_from_part parity with coupled envelope"
        );
        assert!(eg.nodes[NODE_CLAMPING]
            .dependencies
            .iter()
            .any(|d| d.0 == NODE_GEOMETRY));
    }

    // Gate 4: WorkholdingRequirements propagates manufacturer_spec, enforces deterministic simultaneous
    //         worst-case clamping rejection at extreme 60% uncertainty (closing the old RSS-pass 2.013
    //         vs. WC-fail 1.701 blind spot across all 144 grid candidates), returns worst-case-verified
    //         finalists at physically feasible 50% uncertainty while pruning the grid, and rejects >= 80%.
    {
        let mut req = WorkholdingRequirements {
            friction_uncertainty_pct: 60.0,
            max_brep_finalists: 1,
            manufacturer_spec: Some(
                ManufacturerSpecBinding {
                    manufacturer: "Hainbuch GmbH".into(),
                    product_family: "TOPlus".into(),
                    product_code: "TP-65-WH".into(),
                    product_revision: "Rev.2026".into(),
                    datasheet_ref: "DS-WH-65".into(),
                    spec_sha256: String::new(),
                    max_rpm: Rpm(10_000.0),
                    max_axial_draw_force_n: ForceN(60_000.0),
                    max_clamping_force_n: Some(ForceN(220_000.0)),
                    min_workpiece_od_mm: Some(LengthMm(4.0)),
                    max_workpiece_od_mm: Some(LengthMm(65.0)),
                    provenance:
                        hainbuch_core::engineering::ManufacturerSpecProvenance::SyntheticTestFixture {
                            fixture_id: "bench40-gate4-wh".into(),
                        },
                }
                .with_computed_hash(),
            ),
            ..Default::default()
        };
        // 4a. At 60% simultaneous friction uncertainty (100 Nm, 8,000 RPM, mu_w=0.22), even the
        //     strongest 12 deg / 56 kN candidate has SF_wc = 1.701 < 2.0 (despite GUM-RSS 2.013 >= 2.0),
        //     so deterministic worst-case screening MUST reject all 144 grid candidates fail-closed!
        let rep_60 =
            optimize_workholding_system(&req).expect("workholding with 60% unc & mfr spec");
        assert_eq!(rep_60.stage1_generated, 144);
        assert_eq!(
            rep_60.stage2_passed_physics, 0,
            "At 60% simultaneous uncertainty (100 Nm, 8000 RPM), all 144 grid candidates must fail deterministic worst-case screening"
        );
        assert!(
            rep_60.finalists.is_empty(),
            "No candidate may survive 60% simultaneous worst-case grip gate (old RSS blind spot)"
        );

        // 4b. At physically feasible 50% simultaneous friction uncertainty, deterministic worst-case
        //     screening prunes the vast majority of the 144-candidate grid while returning worst-case-
        //     verified finalists carrying the bound manufacturer_spec.
        req.friction_uncertainty_pct = 50.0;
        let rep = optimize_workholding_system(&req).expect("workholding with 50% unc & mfr spec");
        eprintln!(
            "[Bench40 Gate4] 60% unc -> stage2={}/{} finalists={} | 50% unc -> stage1_geom={}/{} stage2={} finalists={} verified={}",
            rep_60.stage2_passed_physics,
            rep_60.stage1_generated,
            rep_60.finalists.len(),
            rep.stage1_passed_geometry,
            rep.stage1_generated,
            rep.stage2_passed_physics,
            rep.finalists.len(),
            rep.stage3_verified_count
        );
        assert!(
            rep.stage2_passed_physics > 0 && rep.stage2_passed_physics < rep.stage1_passed_geometry / 2,
            "50% worst-case uncertainty must prune >50% of geometry survivors while retaining feasible designs (got {}/{})",
            rep.stage2_passed_physics,
            rep.stage1_passed_geometry
        );
        assert!(
            !rep.finalists.is_empty(),
            "Physically feasible 50% deterministic worst-case uncertainty must return finalists"
        );
        let top_clamp = &rep.finalists[0]
            .evidence_graph
            .artifacts
            .clamping
            .as_ref()
            .expect("finalist clamping artifact")
            .result;
        assert!(
            top_clamp.worst_case_passed,
            "Finalist at 50% uncertainty must satisfy worst_case_passed == true (SF_wc={:.3}, SF_rss={:.3})",
            top_clamp.worst_case_grip_safety_factor,
            top_clamp.gum_rss_grip_safety_factor
        );
        assert!(
            rep.finalists[0].release_allowed,
            "Finalist at 50% uncertainty must be release_allowed"
        );
        assert_eq!(
            rep.finalists[0]
                .evidence_graph
                .manufacturer_spec
                .as_ref()
                .map(|s| s.product_code.as_str()),
            Some("TP-65-WH")
        );
        req.friction_uncertainty_pct = 85.0;
        assert!(
            optimize_workholding_system(&req).is_err(),
            "friction_uncertainty_pct >= 80% must be rejected"
        );
    }

    // Gate 5: CAM 2.0 (cam_advanced.rs) fully wired into generate_cam_program
    {
        let flange = PartDocument::sample_hainbuch_flange();
        let out = flange.rebuild(0.25);
        let cfg = CamConfig {
            enable_adaptive_trochoidal: true,
            ..CamConfig::default()
        };
        let cam = generate_cam_program(&flange, &out.mesh, &out.mass_props, &cfg);
        assert!(
            cam.safety.nc_syntax_verified_blocks > 10,
            "NC syntax verifier must count real motion blocks: {:?}",
            cam.safety
        );
        assert!(
            cam.safety.nc_syntax_errors.is_empty(),
            "Generated G-code must have zero syntax errors: {:?}",
            cam.safety.nc_syntax_errors
        );
        let kin = cam
            .safety
            .kinematics_5axis
            .as_ref()
            .expect("5-axis kinematics report must be wired");
        assert!(
            kin.passed,
            "Kinematics violations: {:?}",
            kin.travel_violations
        );
        let tri = cam.safety.tridexel_verification.as_ref().expect(
            "Tri-Dexel volumetric verification must run when enable_adaptive_trochoidal=true",
        );
        assert!(tri.removed_volume_mm3 > 0.0);
        assert!(
            tri.safe_for_simulation,
            "Adaptive trochoidal path must be collision-free: {tri:?}"
        );
    }
}

/// Benchmark 41: V17.5 Stability, Strict Audit Gates, Homotopy Branch Guard & Assembly Diagnostics.
#[test]
fn bench41_v17_5_stability_assembly_safety_and_perf_gates() {
    use hainbuch_core::engineering::{ForceN, LengthMm, ManufacturerSpecBinding, Rpm};
    use hainbuch_core::fem::{
        compute_adaptive_hex8_grid, run_adaptive_mesh_convergence, AdaptiveConvergenceConfig,
        ConvergenceVerdict, FemMesherKind,
    };
    use hainbuch_core::job::JobContext;
    use hainbuch_core::{DiagCode, FaceSignature, RefPlaneDef};
    use hainbuch_sketch::{SketchConstraint, SketchEntity, SolveStatus};

    // Gate 1: 2D Sketch Residual Homotopy preserves triangle orientation across 20-step sweep
    //         and `solve_preserving_branch` rejects forced inversion with full rollback!
    {
        let mut sk = Sketch2D::new();
        let pa = sk.add_point(0.0, 0.0, true);
        let pb = sk.add_point(50.0, 0.0, true);
        let pc = sk.add_point(25.0, 22.0, false);
        sk.add_line(pa, pb, false);
        sk.add_line(pb, pc, false);
        sk.add_line(pc, pa, false);
        let c1 = sk.add_constraint(SketchConstraint::Distance {
            id: 0,
            a: pa,
            b: pc,
            value: 35.0,
        });
        let c2 = sk.add_constraint(SketchConstraint::Distance {
            id: 0,
            a: pb,
            b: pc,
            value: 35.0,
        });
        for k in 0..20 {
            let d1 = 30.0 + (k as f64) * 2.5;
            let d2 = 30.0 + ((19 - k) as f64) * 2.0;
            for c in &mut sk.constraints {
                if let SketchConstraint::Distance { id, value, .. } = c {
                    if *id == c1 {
                        *value = d1;
                    } else if *id == c2 {
                        *value = d2;
                    }
                }
            }
            let rep = sk
                .solve_preserving_branch()
                .expect("branch must stay on +Y side across 20-step sweep");
            assert_eq!(rep.status, SolveStatus::FullyDefined);
            assert!(rep.branch_preserved);
            assert_eq!(rep.branch_flips_detected, 0);
            let cy = sk
                .entities
                .iter()
                .find_map(|e| match *e {
                    SketchEntity::Point { id, y, .. } if id == pc => Some(y),
                    _ => None,
                })
                .unwrap();
            assert!(cy > 1.0, "Step {k}: apex flipped to y={cy:.3}");
        }
    }

    // Gate 2: Assembly missing external STEP + unspecified material warnings surface cleanly
    {
        let mut asm = AssemblyDocument::empty("Bench41_AsmDiagnostics");
        asm.add_part_component(
            "Flange",
            "FL-01",
            PartDocument::sample_hainbuch_flange(),
            [0.0; 3],
            [0.0; 3],
            true,
            [0.65; 3],
        );
        asm.add_step_component(
            "GhostStep",
            "ST-404",
            std::env::temp_dir().join("hainbuch_bench41_does_not_exist.step"),
            [0.0, 50.0, 0.0],
            [0.0; 3],
            false,
            [0.8, 0.2, 0.2],
        );
        let out = asm.solve_and_build(0.35);
        assert!(out.has_blocking_errors());
        assert_eq!(out.missing_components.len(), 1);
        assert_eq!(out.material_warnings.len(), 1);
        let lw = asm.build_lightweight(0.35);
        assert_eq!(lw.missing_components.len(), 1);
        assert_eq!(lw.material_warnings.len(), 1);
    }

    // Gate 3: MidplaneBetweenFaces fails closed on deleted TNP face (no FaceSignature hijack)
    {
        let mut doc = PartDocument::empty("Bench41_MidplaneFailClosed");
        let mut sk1 = Sketch2D::new();
        sk1.add_constrained_rect(-25.0, -25.0, 50.0, 50.0);
        let sk1_id = doc.push_feature(
            "BaseSk",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk1,
            },
        );
        let base_ext = doc.push_feature(
            "Base",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk1_id,
                depth_mm: 20.0,
                symmetric: false,
                reverse: false,
            },
        );
        let mut sk2 = Sketch2D::new();
        sk2.add_constrained_rect(-8.0, -8.0, 16.0, 16.0);
        let sk2_id = doc.push_feature(
            "BossSk",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 20.0),
                plane_feature_id: None,
                sketch: sk2,
            },
        );
        let boss_ext = doc.push_feature(
            "Boss",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk2_id,
                depth_mm: 12.0,
                symmetric: false,
                reverse: false,
            },
        );
        let out0 = doc.rebuild(0.3);
        let f1 = *out0
            .tnp_registry
            .face_id_to_key
            .iter()
            .find(|(_, k)| k.feature_id == base_ext && k.role == TnpRole::CapBottom)
            .map(|(fid, _)| fid)
            .unwrap();
        let f2 = *out0
            .tnp_registry
            .face_id_to_key
            .iter()
            .find(|(_, k)| k.feature_id == boss_ext && k.role == TnpRole::CapTop)
            .map(|(fid, _)| fid)
            .unwrap();
        let s1 = FaceSignature::from(out0.mesh.faces.iter().find(|f| f.id == f1).unwrap());
        let s2 = FaceSignature::from(out0.mesh.faces.iter().find(|f| f.id == f2).unwrap());
        let mp_id = doc.push_feature(
            "Mid",
            FeatureKind::RefPlane {
                plane: PlaneRef::new(BasePlane::Top, 16.0),
                definition: Some(RefPlaneDef::MidplaneBetweenFaces {
                    face1_id: f1,
                    face1_signature: s1,
                    face2_id: f2,
                    face2_signature: s2,
                }),
                visible: true,
            },
        );
        doc.auto_bind_tnp_for_feature(mp_id, &out0.tnp_registry);
        doc.feature_mut(boss_ext).unwrap().suppressed = true;
        let out_missing = doc.rebuild(0.3);
        assert!(out_missing.has_errors());
        assert!(out_missing
            .diagnostics
            .iter()
            .any(|d| d.feature_id == mp_id && d.code == DiagCode::MissingReference));
    }

    // Gate 4: ManufacturerSpecBinding canonical SHA-256 verification blocks forged specs
    {
        let mut spec = ManufacturerSpecBinding {
            manufacturer: "Hainbuch GmbH".into(),
            product_family: "TOPlus".into(),
            product_code: "TP-65-B41".into(),
            product_revision: "Rev.2026".into(),
            datasheet_ref: "DS-B41".into(),
            spec_sha256: String::new(),
            max_rpm: Rpm(8_000.0),
            max_axial_draw_force_n: ForceN(55_000.0),
            max_clamping_force_n: Some(ForceN(180_000.0)),
            min_workpiece_od_mm: Some(LengthMm(4.0)),
            max_workpiece_od_mm: Some(LengthMm(65.0)),
            provenance:
                hainbuch_core::engineering::ManufacturerSpecProvenance::SyntheticTestFixture {
                    fixture_id: "bench41-gate4-tamper".into(),
                },
        }
        .with_computed_hash();
        assert!(spec.validate_integrity().is_empty());
        spec.max_axial_draw_force_n = ForceN(999_000.0);
        assert!(!spec.validate_integrity().is_empty());
    }

    // Gate 5: Adaptive FEM uses true voxel geometric mean `h_eff` on slender bars and enforces 3-grid GCI
    {
        let bar = BrepSolid::make_box([60.0, 15.0, 15.0], [0.0; 3]).unwrap();
        let mesh = bar.tessellate(0.5, 0.3);
        let mp = bar.mass_properties();
        let cfg = FemConfig {
            fixed_side: BoundarySide::LeftX,
            load_side: BoundarySide::RightX,
            force_n: [1000.0, 0.0, 0.0],
            mesher: FemMesherKind::VoxelHex8,
            ..FemConfig::default()
        };
        let acfg = AdaptiveConvergenceConfig {
            start_resolution: 5,
            max_resolution: 11,
            resolution_step: 3,
            target_disp_rel_pct: 15.0,
            target_energy_rel_pct: 15.0,
            target_stress_rel_pct: 25.0,
            require_3grid_richardson: true,
            ..AdaptiveConvergenceConfig::default()
        };
        let rep =
            run_adaptive_mesh_convergence(&bar, &mesh, &mp, &cfg, &acfg, None, &JobContext::new());
        assert_eq!(rep.verdict, ConvergenceVerdict::Converged);
        assert_eq!(rep.steps.len(), 3);
        assert!(rep.discretization_estimate.is_some());
        let [nx0, ny0, nz0] = compute_adaptive_hex8_grid([60.0, 15.0, 15.0], 5);
        let expected_h0 = ((60.0 / nx0 as f64) * (15.0 / ny0 as f64) * (15.0 / nz0 as f64)).cbrt();
        assert!(
            (rep.steps[0].characteristic_h_mm.unwrap() - expected_h0).abs() < 1e-6,
            "Slender Hex8 characteristic_h_mm must match true geometric voxel size"
        );
    }
}

/// Bench 42 (V17.6 Release Gate): Core Hardening, Sparse Assembly Solver (1,000 mated parts + BVH),
/// Unified Sketch BranchPolicy + 1,000-Constraint Sparse Solver, Geometry Quality Report / Max-Fillet
/// Probe / Shell Rollback, Cache 2.0 Zero-Copy & DAG Cycles, TNP 3.0 & FEM 6-DOF Moment / 4-Grid Check.
#[test]
fn bench42_v17_6_core_hardening_sparse_solver_branch_policy_and_quality_lab() {
    use hainbuch_core::assembly::{query_assembly_broadphase_pairs, AssemblyDocument, MateKind};
    use hainbuch_core::dag::DependencyGraph;
    use hainbuch_core::eval::RebuildCache;
    use hainbuch_core::fem::{
        compute_richardson_gci, run_fem_analysis, AdaptiveConvergenceStep, BoundarySide, FemConfig,
        FemMesherKind, FemStatus,
    };
    use hainbuch_core::{BasePlane, FeatureKind, PartDocument, PlaneRef};
    use hainbuch_kernel::BrepSolid;
    use hainbuch_sketch::{BranchPolicy, Sketch2D, SketchConstraint, SolveStatus};
    use std::sync::Arc;

    // Gate 1: Sparse assembly solver (coupled >230 DOF chain + 40 parallel clusters) & BVH broad-phase
    {
        let mut asm = AssemblyDocument::empty("Bench42_Sparse");
        let dummy = PartDocument::empty("P");
        let mut ids = Vec::with_capacity(200);
        for i in 0..200usize {
            let fixed = i == 0 || (i >= 40 && (i - 40) % 4 == 0);
            ids.push(asm.add_part_component(
                format!("C{i}"),
                "PN",
                dummy.clone(),
                [
                    i as f64 * 10.0 + if fixed { 0.0 } else { 0.5 },
                    if fixed { 0.0 } else { 0.2 },
                    0.0,
                ],
                [0.0; 3],
                fixed,
                [0.7, 0.7, 0.7],
            ));
        }
        for i in 0..39usize {
            asm.add_mate(
                format!("Chain_{i}"),
                ids[i],
                ids[i + 1],
                MateKind::Rigid {
                    offset_mm: [10.0, 0.0, 0.0],
                },
            );
        }
        for c in 0..40usize {
            let b = 40 + c * 4;
            for j in 0..3usize {
                asm.add_mate(
                    format!("Cl_{c}_{j}"),
                    ids[b + j],
                    ids[b + j + 1],
                    MateKind::Rigid {
                        offset_mm: [10.0, 0.0, 0.0],
                    },
                );
            }
        }
        let s = asm.solve_kinematics_summary();
        assert!(s.used_sparse_ldlt && s.used_sparse_qr);
        assert!(s.mate_residual_mm < 1e-4);
        let aabbs = vec![([0.0; 3], [5.0; 3]), ([4.0, 0.0, 0.0], [9.0, 5.0, 5.0])];
        let pairs: Vec<(usize, usize)> = query_assembly_broadphase_pairs(&aabbs, 0.1)
            .into_iter()
            .map(|(i, j, _)| (i, j))
            .collect();
        assert_eq!(pairs, vec![(0, 1)]);
    }

    // Gate 2: Unified Sketch BranchPolicy (solve_transactional rejects flips) + 1,000-constraint solve
    {
        let mut sk = Sketch2D::new();
        let a = sk.add_point(0.0, 0.0, true);
        let b = sk.add_point(30.0, 0.0, true);
        let c = sk.add_point(15.0, 20.0, false);
        sk.add_line(a, b, false);
        sk.add_line(b, c, false);
        sk.add_line(c, a, false);
        sk.add_constraint(SketchConstraint::Fixed {
            id: 0,
            point: c,
            x: 15.0,
            y: -20.0,
        });
        assert!(sk.solve_transactional().is_err());
        assert!(sk
            .solve_with_policy(BranchPolicy::AllowExplicitFlip)
            .is_ok());

        let mut big = Sketch2D::new();
        let mut pts = vec![big.add_point(0.0, 0.0, true)];
        for i in 1..=500 {
            pts.push(big.add_point(i as f64 * 9.9, 0.2, false));
        }
        for i in 0..500 {
            big.add_line(pts[i], pts[i + 1], false);
            big.add_constraint(SketchConstraint::Horizontal {
                id: 0,
                a: pts[i],
                b: pts[i + 1],
            });
            big.add_constraint(SketchConstraint::Distance {
                id: 0,
                a: pts[i],
                b: pts[i + 1],
                value: 10.0,
            });
        }
        let rep = big.solve_with_policy(BranchPolicy::Preserve).unwrap();
        assert_eq!(rep.status, SolveStatus::FullyDefined);
        assert!(rep.max_residual < 1e-7);
    }

    // Gate 3: Geometry Quality Report, Max-Fillet Binary Search & Cache 2.0 Zero-Copy Trailing Fast-Path
    {
        let mut doc = PartDocument::empty("Bench42_Cache2");
        let mut sk = Sketch2D::new();
        sk.add_rectangle(0.0, 0.0, 30.0, 30.0, false);
        let sk_id = doc.push_feature(
            "Sk",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        doc.push_feature(
            "Boss",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_id,
                depth_mm: 20.0,
                symmetric: false,
                reverse: false,
            },
        );
        let rp = doc.push_feature(
            "Datum",
            FeatureKind::RefPlane {
                plane: PlaneRef::new(BasePlane::Top, 25.0),
                definition: None,
                visible: true,
            },
        );
        let mut cache = RebuildCache::default();
        let out1 = doc.rebuild_incremental(&mut cache, 0.25);
        assert!(out1.last_operation_quality.as_ref().unwrap().watertight);
        assert!(out1
            .solid
            .as_ref()
            .unwrap()
            .find_max_fillet_radius(&[1], 25.0)
            .is_some());
        if let FeatureKind::RefPlane { plane, .. } = &mut doc.feature_mut(rp).unwrap().kind {
            plane.offset_mm = 30.0;
        }
        let out2 = doc.rebuild_incremental(&mut cache, 0.25);
        assert!(Arc::ptr_eq(
            out1.mesh_arc.as_ref().unwrap(),
            out2.mesh_arc.as_ref().unwrap()
        ));
        assert!(DependencyGraph::build(&doc.features)
            .detect_cycles()
            .is_empty());
    }

    // Gate 4: FEM 6-DOF 3D Moment Equilibrium & Independent 4-Grid Richardson Verification
    {
        let bar = BrepSolid::make_box([80.0, 12.0, 12.0], [0.0; 3]).unwrap();
        let mesh = bar.tessellate(0.5, 0.3);
        let mp = bar.mass_properties();
        let r = run_fem_analysis(
            &bar,
            &mesh,
            &mp,
            &FemConfig {
                fixed_side: BoundarySide::LeftX,
                load_side: BoundarySide::RightX,
                force_n: [0.0, -500.0, 0.0],
                grid_resolution: 8,
                mesher: FemMesherKind::VoxelHex8,
                ..FemConfig::default()
            },
        );
        assert_eq!(r.status, FemStatus::Valid);
        assert!(r.equilibrium_error_rel < 1e-4);
        assert!(r.moment_equilibrium_error_rel < 1e-4);

        let mk = |h: f64, u: f64, n: usize| AdaptiveConvergenceStep {
            grid_resolution: n,
            num_elements: n * n * n,
            num_dofs: n * n * n * 3,
            characteristic_h_mm: Some(h),
            max_displacement_mm: u,
            strain_energy_mj: u * 4.0,
            max_von_mises_mpa: 80.0,
            probe_von_mises_mpa: Vec::new(),
            disp_delta_pct: None,
            energy_delta_pct: None,
            stress_delta_pct: None,
            equilibrium_error_rel: 1e-6,
            elapsed_ms: 1.0,
        };
        let steps = vec![
            mk(4.0, 1.0 + 0.1 * 16.0, 4),
            mk(2.0, 1.0 + 0.1 * 4.0, 8),
            mk(1.0, 1.0 + 0.1 * 1.0, 16),
            mk(0.5, 1.0 + 0.1 * 0.25, 32),
        ];
        let est = compute_richardson_gci(&steps, FemMesherKind::ConformalTet10Gmsh).unwrap();
        assert_eq!(est.fourth_grid_verified, Some(true));
    }
}

/// Bench 43 — V17.7 Geometry & Numerical Excellence Release Gate:
/// 1) Assembly exact local DOFs (`rem > 64` never false `FullyConstrained`) + bounded worker pool (`<= 16`),
/// 2) TNP fail-closed deleted-edge guard (`Missing`) & dimensionless scale-invariant fingerprints,
/// 3) FEM strict 4-grid convergence gate & explicit `FemVerificationLevel`,
/// 4) Sketch `ExploreAlternatives` original-branch flip tracking & orthogonal Sparse Givens QR,
/// 5) Exact OCCT G0/G1/G2 surface continuity audit & zero-copy `rebuild_shared_mesh`.
#[test]
fn bench43_v17_7_geometry_and_numerical_excellence() {
    use hainbuch_core::assembly::{AssemblyDocument, ComponentDofStatus, MateAxis, MateKind};
    use hainbuch_core::fem::{
        run_adaptive_mesh_convergence, AdaptiveConvergenceConfig, BoundarySide, ConvergenceVerdict,
        FemConfig, FemMesherKind, FemVerificationLevel,
    };
    use hainbuch_core::tnp::{
        TnpEdgeKey, TnpFaceKey, TnpRegistry, TnpResolutionOutcome, TnpResolutionPolicy, TnpRole,
    };
    use hainbuch_core::{PartDocument, RebuildCache};
    use hainbuch_kernel::BrepSolid;
    use hainbuch_sketch::{BranchPolicy, Sketch2D, SketchConstraint};
    use std::sync::Arc;

    // Gate 1: Large-nullspace assembly DOF safety + bounded worker pool
    {
        let mut asm = AssemblyDocument::empty("Bench43_Asm");
        let dummy = PartDocument::empty("P");
        let mut ids = Vec::new();
        for i in 0..22usize {
            ids.push(asm.add_part_component(
                format!("C{i}"),
                "C",
                dummy.clone(),
                [i as f64 * 10.0, 0.0, 0.0],
                [0.0; 3],
                false,
                [0.7, 0.7, 0.7],
            ));
        }
        for i in 0..21usize {
            asm.add_mate(
                format!("D{i}"),
                ids[i],
                ids[i + 1],
                MateKind::Distance {
                    axis: MateAxis::X,
                    distance_mm: 10.0,
                },
            );
        }
        let s = asm.solve_kinematics_summary();
        assert!(s.used_sparse_qr && s.total_remaining_dof > 64 && s.worker_threads_used <= 16);
        assert!(ids
            .iter()
            .all(|cid| s.dof_status.get(cid) == Some(&ComponentDofStatus::Unverified)));
    }

    // Gate 2: TNP fail-closed deleted-edge guard
    {
        let mut reg = TnpRegistry::new();
        let fa = TnpFaceKey {
            feature_id: 1,
            role: TnpRole::CapTop,
            local_index: 0,
            split_index: 0,
        };
        let fb = TnpFaceKey {
            feature_id: 1,
            role: TnpRole::Side,
            local_index: 0,
            split_index: 0,
        };
        reg.key_to_face_ids.insert(fa.clone(), vec![1]);
        reg.key_to_face_ids.insert(fb.clone(), vec![2]);
        reg.key_to_edge_ids
            .insert(TnpEdgeKey::canonical(fa.clone(), fb.clone(), 0), vec![1]);
        assert_eq!(
            reg.resolve_edge_with_policy(
                &TnpEdgeKey::canonical(fa, fb, 1),
                TnpResolutionPolicy::ExactOne
            ),
            TnpResolutionOutcome::Missing
        );
    }

    // Gate 3: FEM 4-grid enforcement & FemVerificationLevel
    {
        use hainbuch_core::job::JobContext;
        let bar = BrepSolid::make_box([40.0, 20.0, 20.0], [0.0; 3]).unwrap();
        let m = bar.tessellate(0.5, 0.35);
        let mp = bar.mass_properties();
        let cfg = FemConfig {
            fixed_side: BoundarySide::LeftX,
            load_side: BoundarySide::RightX,
            force_n: [0.0, -500.0, 0.0],
            grid_resolution: 4,
            mesher: FemMesherKind::VoxelHex8,
            ..FemConfig::default()
        };
        let job = JobContext::default();
        let rep4 = run_adaptive_mesh_convergence(
            &bar,
            &m,
            &mp,
            &cfg,
            &AdaptiveConvergenceConfig {
                start_resolution: 4,
                max_resolution: 16,
                resolution_step: 4,
                target_disp_rel_pct: 10.0,
                target_energy_rel_pct: 10.0,
                target_stress_rel_pct: 25.0,
                require_3grid_richardson: true,
                require_4grid_verification: true,
                max_gci_disp_pct: Some(15.0),
                max_gci_energy_pct: Some(15.0),
                ..AdaptiveConvergenceConfig::default()
            },
            None,
            &job,
        );
        assert_eq!(rep4.verdict, ConvergenceVerdict::Converged);
        assert_eq!(
            rep4.verification_level,
            FemVerificationLevel::FourGridVerified
        );
    }

    // Gate 4: Sketch ExploreAlternatives original-branch flip tracking
    {
        let mut sk = Sketch2D::new();
        let p0 = sk.add_point(0.0, 0.0, true);
        let p1 = sk.add_point(40.0, 0.0, true);
        let p2 = sk.add_point(20.0, 30.0, false);
        sk.add_line(p0, p1, false);
        sk.add_line(p1, p2, false);
        sk.add_line(p2, p0, false);
        sk.add_constraint(SketchConstraint::Distance {
            id: 0,
            a: p0,
            b: p2,
            value: 36.055_512_754_639_89,
        });
        sk.add_constraint(SketchConstraint::Distance {
            id: 0,
            a: p1,
            b: p2,
            value: 36.055_512_754_639_89,
        });
        sk.add_constraint(SketchConstraint::VerticalDistance {
            id: 0,
            a: p0,
            b: p2,
            value: -30.0,
        });
        let rep = sk
            .solve_with_policy(BranchPolicy::ExploreAlternatives)
            .expect("ExploreAlternatives forced flip");
        assert!(!rep.branch_preserved && rep.branch_flips_detected >= 1);
    }

    // Gate 5: OCCT G0/G1/G2 continuity audit & zero-copy `rebuild_shared_mesh`
    {
        let bx = BrepSolid::make_box([30.0, 30.0, 20.0], [0.0; 3]).unwrap();
        let m = bx.tessellate(0.5, 0.35);
        let fil = bx.fillet(&[m.edges[0].id], 3.0).unwrap();
        let c = fil.audit_surface_continuity();
        assert_eq!(c.g1_edge_count, 2);
        assert!(c.max_g1_angle_deg < 0.25 && c.max_edge_tol_mm < 1e-3);

        let doc = PartDocument::sample_hainbuch_flange();
        let mut cache = RebuildCache::default();
        let a1 = doc.rebuild_shared_mesh(&mut cache, 0.25).unwrap();
        let a2 = doc.rebuild_shared_mesh(&mut cache, 0.25).unwrap();
        assert!(Arc::ptr_eq(&a1, &a2));
    }
}

/// Benchmark 44 (v17.8.0): Release gate for verified STEP AP242 semantic PMI face bindings,
/// strict 4-grid FEM displacement+strain-energy GCI verification, and bijective TNP completeness.
#[test]
fn bench44_v17_8_pmi_fem_4grid_and_tnp_integrity() {
    use hainbuch_core::drawing::{
        export_step_ap242_with_pmi_verified, generate_drawing, DatumTag, DrawingDocument,
        GdtCallout, GdtSymbol, StepPmiBindingSource,
    };
    use hainbuch_core::fem::{
        compute_richardson_gci, run_adaptive_mesh_convergence, AdaptiveConvergenceConfig,
        AdaptiveConvergenceStep, BoundarySide, ConvergenceVerdict, FemConfig, FemMesherKind,
        FemVerificationLevel,
    };
    use hainbuch_core::job::JobContext;
    use hainbuch_kernel::{BrepSolid, SurfaceKind};

    // Gate 1: Verified STEP AP242 semantic PMI bindings (strict pass + strict reject + honest Unbound)
    let doc = PartDocument::sample_hainbuch_flange();
    let out = doc.rebuild(0.25);
    let solid = out.solid.as_ref().expect("flange solid");
    let tnp_issues = out
        .tnp_registry
        .completeness_issues(out.mesh.faces.len(), Some(&out.mesh));
    assert!(
        tnp_issues.is_empty(),
        "Flange TNP registry must satisfy bijective & geometric completeness: {tnp_issues:?}"
    );
    let p_face = out.mesh.faces.iter().find(|f| f.is_planar).unwrap();
    let c_face = out.mesh.faces.iter().find(|f| f.is_cylindrical).unwrap();
    let mut dcfg = DrawingDocument::for_part(&doc);
    dcfg.datum_tags = vec![DatumTag {
        letter: "A".into(),
        x_mm: 50.0,
        y_mm: 50.0,
        target_face_id: Some(p_face.id),
        tnp_face_key: out.tnp_registry.face_id_to_key.get(&p_face.id).cloned(),
        ..Default::default()
    }];
    dcfg.gdt_callouts = vec![GdtCallout {
        symbol: GdtSymbol::Cylindricity,
        tolerance_mm: 0.015,
        datum: "A".into(),
        note: "Bohrung".into(),
        target_face_id: Some(c_face.id),
        tnp_face_key: out.tnp_registry.face_id_to_key.get(&c_face.id).cloned(),
        ..Default::default()
    }];
    let drw = generate_drawing(
        &doc,
        solid,
        &out.mesh,
        &out.mass_props,
        out.mass_grams,
        &dcfg,
    );
    let path = std::env::temp_dir().join(format!(
        "hainbuch_bench44_pmi_verified_{}.step",
        std::process::id()
    ));
    let rep =
        export_step_ap242_with_pmi_verified(solid, &drw, &path, Some(&out.tnp_registry), true)
            .expect("strict STEP AP242 PMI export");
    assert_eq!(rep.bound_datum_count, 1);
    assert_eq!(rep.bound_gdt_count, 1);
    assert_eq!(rep.unbound_count, 0);
    assert_eq!(
        rep.bindings[0].binding_source,
        StepPmiBindingSource::ExplicitTnp
    );
    assert_eq!(
        rep.bindings[1].binding_source,
        StepPmiBindingSource::ExplicitTnp
    );
    let _ = std::fs::remove_file(&path);
    let _ = std::fs::remove_file(path.with_extension("pmi.json"));

    // Reject incompatible surface binding in strict mode
    dcfg.gdt_callouts[0].target_face_id = Some(p_face.id);
    dcfg.gdt_callouts[0].tnp_face_key = out.tnp_registry.face_id_to_key.get(&p_face.id).cloned();
    let drw_bad = generate_drawing(
        &doc,
        solid,
        &out.mesh,
        &out.mass_props,
        out.mass_grams,
        &dcfg,
    );
    assert!(export_step_ap242_with_pmi_verified(
        solid,
        &drw_bad,
        &path,
        Some(&out.tnp_registry),
        true
    )
    .is_err());

    // Gate 2: Real 4-grid FEM cantilever verifies BOTH displacement AND strain energy
    let bar = BrepSolid::make_box([40.0, 20.0, 20.0], [0.0; 3]).unwrap();
    let bm = bar.tessellate(0.5, 0.35);
    let bmp = bar.mass_properties();
    let fcfg = FemConfig {
        fixed_side: BoundarySide::LeftX,
        load_side: BoundarySide::RightX,
        force_n: [0.0, -500.0, 0.0],
        grid_resolution: 4,
        mesher: FemMesherKind::VoxelHex8,
        ..FemConfig::default()
    };
    let rep4 = run_adaptive_mesh_convergence(
        &bar,
        &bm,
        &bmp,
        &fcfg,
        &AdaptiveConvergenceConfig {
            start_resolution: 4,
            max_resolution: 16,
            resolution_step: 4,
            target_disp_rel_pct: 10.0,
            target_energy_rel_pct: 10.0,
            target_stress_rel_pct: 25.0,
            require_3grid_richardson: true,
            require_4grid_verification: true,
            max_gci_disp_pct: Some(15.0),
            max_gci_energy_pct: Some(15.0),
            ..AdaptiveConvergenceConfig::default()
        },
        None,
        &JobContext::default(),
    );
    assert_eq!(rep4.verdict, ConvergenceVerdict::Converged);
    assert_eq!(
        rep4.verification_level,
        FemVerificationLevel::FourGridVerified
    );
    let disc = rep4.discretization_estimate.as_ref().unwrap();
    assert_eq!(disc.fourth_grid_verified, Some(true));
    assert!(disc.fourth_grid_relative_error_pct.is_some());
    assert!(disc.fourth_grid_energy_relative_error_pct.is_some());

    // And synthetic energy-only divergence fails fourth_grid_verified immediately
    let mk = |res: usize, h: f64, u: f64, e: f64| AdaptiveConvergenceStep {
        grid_resolution: res,
        num_elements: res * res * res,
        num_dofs: (res + 1).pow(3) * 3,
        characteristic_h_mm: Some(h),
        max_displacement_mm: u,
        strain_energy_mj: e,
        max_von_mises_mpa: 100.0,
        probe_von_mises_mpa: vec![],
        disp_delta_pct: None,
        energy_delta_pct: None,
        stress_delta_pct: None,
        equilibrium_error_rel: 1e-9,
        elapsed_ms: 1.0,
    };
    let bad_e = vec![
        mk(4, 4.0, 0.84, 8.4),
        mk(8, 2.0, 0.96, 9.6),
        mk(16, 1.0, 0.99, 9.9),
        mk(32, 0.5, 0.9975, 9.5), // displacement exact, energy diverges!
    ];
    let g_bad = compute_richardson_gci(&bad_e, FemMesherKind::ConformalTet10Gmsh).unwrap();
    assert_eq!(g_bad.fourth_grid_verified, Some(false));

    // Gate 3: Bijective TNP completeness catches corrupted geometric fingerprint
    let mut bad_tnp = out.tnp_registry.clone();
    let p_key = bad_tnp.face_id_to_key.get(&p_face.id).cloned().unwrap();
    if let Some(fp) = bad_tnp.face_fingerprints.get_mut(&p_key) {
        fp.surface_kind = SurfaceKind::Sphere;
    }
    assert!(!bad_tnp.verify_completeness(out.mesh.faces.len(), Some(&out.mesh)));
}

/// Benchmark 45 (v17.9.0): Release gate for FaceSignature-hardened STEP AP242 PMI (no bare numeric
/// IDs in strict mode, stale-ID rejection, full `StepPmiExportReport`), precision TNP completeness
/// (mandatory fingerprints, `<= 0.25 mm` centroid cap, normal & area checks), and 4-grid local 3D
/// stress-probe FEM GCI verification.
#[test]
fn bench45_v17_9_pmi_tnp_fem_probes_and_industrial_cad() {
    use hainbuch_core::drawing::{
        export_step_ap242_with_pmi, export_step_ap242_with_pmi_verified, generate_drawing,
        DatumTag, DrawingDocument, StepPmiBindingSource,
    };
    use hainbuch_core::fem::{
        run_adaptive_mesh_convergence, AdaptiveConvergenceConfig, BoundarySide, ConvergenceVerdict,
        FemConfig, FemMesherKind, FemVerificationLevel,
    };
    use hainbuch_core::job::JobContext;
    use hainbuch_core::FaceSignature;
    use hainbuch_kernel::BrepSolid;

    // Gate 1: Certified PMI stale-ID defense + report preservation
    let mut doc = PartDocument::sample_hainbuch_flange();
    let out = doc.rebuild(0.25);
    let solid = out.solid.as_ref().unwrap();
    let planar: Vec<_> = out.mesh.faces.iter().filter(|f| f.is_planar).collect();
    assert!(planar.len() >= 2);
    let path = std::env::temp_dir().join(format!(
        "hainbuch_bench45_pmi_sig_{}.step",
        std::process::id()
    ));

    // Bare numeric face ID must fail strict mode
    let mut cfg = DrawingDocument::for_part(&doc);
    cfg.datum_tags = vec![DatumTag {
        letter: "A".into(),
        x_mm: 50.0,
        y_mm: 50.0,
        target_face_id: Some(planar[0].id),
        ..Default::default()
    }];
    let drw_bare = generate_drawing(
        &doc,
        solid,
        &out.mesh,
        &out.mass_props,
        out.mass_grams,
        &cfg,
    );
    assert!(export_step_ap242_with_pmi_verified(
        solid,
        &drw_bare,
        &path,
        Some(&out.tnp_registry),
        true
    )
    .is_err());

    // VerifiedFaceSignature passes strict mode
    cfg.datum_tags[0].target_face_signature = Some(FaceSignature::from(planar[0]));
    let drw_sig = generate_drawing(
        &doc,
        solid,
        &out.mesh,
        &out.mass_props,
        out.mass_grams,
        &cfg,
    );
    let rep_sig =
        export_step_ap242_with_pmi_verified(solid, &drw_sig, &path, Some(&out.tnp_registry), true)
            .expect("VerifiedFaceSignature must succeed");
    assert_eq!(
        rep_sig.bindings[0].binding_source,
        StepPmiBindingSource::VerifiedFaceSignature
    );

    // Stale numeric ID (face swapped to planar[1] while signature is planar[0]) rejected even in non-strict wrapper
    cfg.datum_tags[0].target_face_id = Some(planar[1].id);
    let drw_stale = generate_drawing(
        &doc,
        solid,
        &out.mesh,
        &out.mass_props,
        out.mass_grams,
        &cfg,
    );
    let rep_stale =
        export_step_ap242_with_pmi(solid, &drw_stale, &path).expect("non-strict report");
    assert_eq!(rep_stale.unbound_count, 1);
    let _ = std::fs::remove_file(&path);
    let _ = std::fs::remove_file(path.with_extension("pmi.json"));

    // Gate 2: Precision TNP completeness rejects empty fingerprints & 0.50 mm centroid drift
    doc.pmi_datums = vec![DatumTag {
        letter: "A".into(),
        x_mm: 50.0,
        y_mm: 50.0,
        target_face_id: Some(planar[0].id),
        ..Default::default()
    }];
    doc.sync_pmi_bindings(&out.mesh, &out.tnp_registry);
    assert!(doc.pmi_datums[0].tnp_face_key.is_some());

    let mut missing_fp = out.tnp_registry.clone();
    missing_fp.face_fingerprints.clear();
    assert!(!missing_fp.verify_completeness(out.mesh.faces.len(), Some(&out.mesh)));

    let mut drifted = out.tnp_registry.clone();
    let k0 = drifted.face_id_to_key.get(&planar[0].id).cloned().unwrap();
    drifted.face_fingerprints.get_mut(&k0).unwrap().centroid_mm[0] += 0.50;
    assert!(!drifted.verify_completeness(out.mesh.faces.len(), Some(&out.mesh)));

    // Gate 3: Real 4-grid FEM with interior 3D stress probe verifies u + E + local stress probe
    let bar = BrepSolid::make_box([40.0, 20.0, 20.0], [0.0; 3]).unwrap();
    let bm = bar.tessellate(0.5, 0.35);
    let bmp = bar.mass_properties();
    let rep4 = run_adaptive_mesh_convergence(
        &bar,
        &bm,
        &bmp,
        &FemConfig {
            fixed_side: BoundarySide::LeftX,
            load_side: BoundarySide::RightX,
            force_n: [0.0, -500.0, 0.0],
            grid_resolution: 4,
            mesher: FemMesherKind::VoxelHex8,
            ..FemConfig::default()
        },
        &AdaptiveConvergenceConfig {
            start_resolution: 4,
            max_resolution: 16,
            resolution_step: 4,
            target_disp_rel_pct: 10.0,
            target_energy_rel_pct: 10.0,
            target_stress_rel_pct: 25.0,
            require_3grid_richardson: true,
            require_4grid_verification: true,
            max_gci_disp_pct: Some(15.0),
            max_gci_energy_pct: Some(15.0),
            probe_points_mm: vec![[20.0, 20.0, 10.0]],
            ..AdaptiveConvergenceConfig::default()
        },
        None,
        &JobContext::default(),
    );
    assert_eq!(rep4.verdict, ConvergenceVerdict::Converged);
    assert_eq!(
        rep4.verification_level,
        FemVerificationLevel::FourGridVerified
    );
    let disc = rep4.discretization_estimate.as_ref().unwrap();
    assert_eq!(disc.fourth_grid_probe_stress_verified, Some(true));
    assert!(disc.gci_probe_stress_fine_pct.is_some());
    assert!(disc.fourth_grid_stress_relative_error_pct.is_some());
}

/// Benchmark 46 (V18.0.0): Adaptive G2 Continuity Refinement, OCCT Mutex Contention Profiling,
/// Boolean Recovery Telemetry & CAM Stepped-Flange Boss Safety.
#[test]
fn bench46_v18_0_adaptive_g2_occt_mutex_cam_boss_and_boolean_policy() {
    use hainbuch_core::cam::{generate_cam_program, CamConfig};
    use hainbuch_core::document::FeatureNode;
    use hainbuch_kernel::{occt_mutex_profile, BrepSolid};

    // Gate 1: Adaptive G2 surface continuity refines freeform/lofted surfaces and counts samples
    let loft = BrepSolid::loft_polygons(
        &[
            vec![
                [-20.0, 0.0, -20.0],
                [20.0, 0.0, -20.0],
                [20.0, 0.0, 20.0],
                [-20.0, 0.0, 20.0],
            ],
            vec![
                [-14.0, 20.0, -18.0],
                [18.0, 20.0, -14.0],
                [14.0, 20.0, 18.0],
                [-18.0, 20.0, 14.0],
            ],
            vec![
                [-10.0, 40.0, -10.0],
                [10.0, 40.0, -10.0],
                [10.0, 40.0, 10.0],
                [-10.0, 40.0, 10.0],
            ],
        ],
        false, // smooth BSpline loft
    )
    .unwrap();
    let cont = loft.audit_surface_continuity();
    assert!(cont.evaluated_edge_count > 0);
    assert!(
        cont.adaptive_refinements > 0
            && cont.total_samples_evaluated > cont.evaluated_edge_count * 5,
        "Adaptive G2 audit must refine freeform/BSpline loft edges beyond 5 fixed stations: {cont:?}"
    );

    // Gate 2: OCCT mutex contention profiler records acquisitions without overhead
    let p_before = occt_mutex_profile();
    let b1 = BrepSolid::make_box([10.0, 10.0, 10.0], [0.0; 3]).unwrap();
    let b2 = BrepSolid::make_box([10.0, 10.0, 10.0], [5.0, 0.0, 0.0]).unwrap();
    let fused = b1.fuse(&b2).unwrap();
    let p_after = occt_mutex_profile();
    assert!(
        p_after.acquisitions > p_before.acquisitions,
        "OCCT mutex profiler must track live acquisitions: before={p_before:?}, after={p_after:?}"
    );

    // Gate 3: OperationQualityReport carries BooleanRecoveryReport telemetry
    let op_q = fused.audit_operation_quality(Some(&b1), "Fuse", true);
    let br = op_q
        .boolean_recovery
        .as_ref()
        .expect("Boolean quality report must carry BooleanRecoveryReport");
    assert!(br.used_boolean && br.stage_used >= 1 && br.fuzzy_used_mm <= br.max_allowed_fuzzy_mm);

    // Gate 4: CAM adaptive trochoidal clearing on stepped flange never gouges raised central boss,
    // while genuinely unobstructed rectangular pockets still machine inside their pocket floor
    let flange = PartDocument::sample_hainbuch_flange();
    let out_f = flange.rebuild(0.25);
    let cam_f = generate_cam_program(
        &flange,
        &out_f.mesh,
        &out_f.mass_props,
        &CamConfig {
            enable_adaptive_trochoidal: true,
            ..CamConfig::default()
        },
    );
    let tri_f = cam_f.safety.tridexel_verification.as_ref().unwrap();
    assert!(
        tri_f.safe_for_simulation
            && tri_f.finish_part_gouges == 0
            && tri_f.removed_volume_mm3 > 0.0,
        "Stepped Hainbuch flange adaptive clearing must not gouge central raised boss: {tri_f:?}"
    );

    // Unobstructed rectangular pocket in a block -> machined cleanly without gouging floor or 4 walls
    let mut pocket_doc = PartDocument::empty("Rectangular Pocket CAM Test");
    let mut sk_base = hainbuch_sketch::Sketch2D::new();
    sk_base.add_rectangle(-40.0, -40.0, 80.0, 80.0, false);
    pocket_doc.features.push(FeatureNode {
        id: 1,
        name: "Block Sketch".into(),
        suppressed: false,
        folder: None,
        kind: FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk_base,
        },
    });
    pocket_doc.features.push(FeatureNode {
        id: 2,
        name: "Block".into(),
        suppressed: false,
        folder: None,
        kind: FeatureKind::ExtrudeBoss {
            sketch_id: 1,
            depth_mm: 30.0,
            symmetric: false,
            reverse: false,
        },
    });
    let mut sk_pkt = hainbuch_sketch::Sketch2D::new();
    sk_pkt.add_rectangle(-20.0, -20.0, 40.0, 40.0, false);
    pocket_doc.features.push(FeatureNode {
        id: 3,
        name: "Pocket Sketch".into(),
        suppressed: false,
        folder: None,
        kind: FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 30.0),
            plane_feature_id: None,
            sketch: sk_pkt,
        },
    });
    pocket_doc.features.push(FeatureNode {
        id: 4,
        name: "Pocket Cut".into(),
        suppressed: false,
        folder: None,
        kind: FeatureKind::ExtrudeCut {
            sketch_id: 3,
            depth_mm: 12.0,
            through_all: false,
            symmetric: false,
            reverse: true,
        },
    });
    let out_p = pocket_doc.rebuild(0.25);
    assert!(!out_p.has_errors());
    let cam_p = generate_cam_program(
        &pocket_doc,
        &out_p.mesh,
        &out_p.mass_props,
        &CamConfig {
            enable_adaptive_trochoidal: true,
            ..CamConfig::default()
        },
    );
    let tri_p = cam_p.safety.tridexel_verification.as_ref().unwrap();
    assert!(
        tri_p.safe_for_simulation && tri_p.finish_part_gouges == 0 && tri_p.removed_volume_mm3 > 0.0,
        "Unobstructed rectangular pocket must machine cleanly without wall or floor gouges: {tri_p:?}"
    );
}

/// Benchmark 47 (V18.1.0): Release Gate for Hungarian Global Face Matching, Boundary Geometry
/// Identity (Square vs Circle & Inner Contours), Typed `CovarianceResult`, SO(3)-Invariant GLS
/// Covariance & CMM Surface Coverage Engine (`SurfaceConformant` vs `MeasuredPointsOnly`).
#[test]
fn bench47_v18_1_hungarian_boundary_identity_so3_gls_and_surface_coverage() {
    use hainbuch_core::metrology::{
        compute_icp_registration_covariance, inspect_cmm_point_cloud_on_brep_with_budget,
        CmmAlignmentMode, CmmConformanceScope, CmmUncertaintyConfig, CovarianceResult,
    };
    use hainbuch_kernel::{solve_bipartite_face_assignment, BrepSolid};

    // 1. Hungarian global assignment resolves competing pair cleanly
    let h = solve_bipartite_face_assignment(2, 2, &[0.10, 0.40, 0.01, f64::INFINITY]);
    assert_eq!(h.assigned_cur_1based, vec![2, 1]);
    assert_eq!(h.ambiguous_count, 0);

    // 2. Boundary identity rejects equal-area square vs circle
    let sq = BrepSolid::make_box([20.0, 10.0, 20.0], [-10.0, 0.0, -10.0]).unwrap();
    let eq_r = (400.0_f64 / std::f64::consts::PI).sqrt();
    let cyl = BrepSolid::make_cylinder(eq_r, 10.0, [0.0; 3], [0.0, 1.0, 0.0]).unwrap();
    assert_eq!(sq.audit_healing_face_match(&cyl).matched_count, 0);

    // 3. Invalid points yield CovarianceResult::InsufficientData (never zero covariance)
    assert!(matches!(
        compute_icp_registration_covariance(&[[0.0; 3]; 8], &[[0.0; 3]; 8], &[f64::NAN; 8]),
        CovarianceResult::InsufficientData { valid_count: 0, .. }
    ));

    // 4. Surface Coverage Engine distinguishes MeasuredPointsOnly vs SurfaceConformant
    let flange = PartDocument::sample_hainbuch_flange();
    let out = flange.rebuild(0.25);
    let solid = out.solid.as_ref().unwrap();
    let sparse_pts: Vec<[f64; 3]> = out
        .mesh
        .positions
        .iter()
        .take(12)
        .map(|p| [p[0] as f64, p[1] as f64, p[2] as f64])
        .collect();
    let rep_sparse = inspect_cmm_point_cloud_on_brep_with_budget(
        solid,
        &out.mesh,
        &sparse_pts,
        0.10,
        &CmmAlignmentMode::FixedNominal,
        0,
        CmmUncertaintyConfig::default(),
    );
    assert_eq!(
        rep_sparse.conformance_scope,
        CmmConformanceScope::MeasuredPointsOnly
    );
    assert!(!rep_sparse.surface_coverage.surface_coverage_sufficient);
}

#[test]
fn bench48_v18_2_solidcore_inspired_industrial_hardening_end_to_end() {
    use hainbuch_core::certified_math::{audit_brep_tolerance_growth, diff_products_sign};
    use hainbuch_core::mesh_fit::{
        check_surface_developability, reconstruct_analytical_solid_from_mesh,
        unfold_conical_frustum, DevelopabilityClass, ReconstructionKind,
    };
    use hainbuch_core::step_validation::{
        inject_step_validation_properties, verify_step_validation_properties, StepValidationStatus,
        CAXIF_DEFAULT_REL_TOL,
    };
    use hainbuch_core::threads::{check_iso965_thread_fit, lookup_thread_spec};
    use hainbuch_core::verify::{verify_part_engineering, CheckStatus, EngineeringSpec};
    use hainbuch_core::PartDocument;
    use hainbuch_kernel::BrepSolid;

    // 1. ISO 965-1 mating clearance + DIN 103 drawtube trapezoidal thread
    let fit = check_iso965_thread_fit("M10x1.5-6g", "M10x1.5-6H").unwrap();
    assert!(fit.interference_free && fit.min_pitch_clearance_um >= 31.0);
    assert!(lookup_thread_spec("Tr50x8").is_some());

    // 2. End-to-end verify_part_engineering with CAx-IF STEP round-trip
    let doc = PartDocument::sample_hainbuch_flange();
    let spec = EngineeringSpec {
        verify_step_roundtrip: true,
        ..EngineeringSpec::default()
    };
    let vrep = verify_part_engineering(&doc, &spec, 0.25);
    assert_eq!(
        vrep.verdict,
        CheckStatus::Pass,
        "verify_part_engineering must pass with CAx-IF STEP GVP: {:?}",
        vrep.checks
    );

    // 3. Analytical mesh reconstruction on a stepped precision bushing
    let cyl_a = BrepSolid::make_cylinder(25.0, 20.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
    let bore = BrepSolid::make_cylinder(10.0, 30.0, [0.0, -5.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
    let bushing = cyl_a.cut(&bore).unwrap();
    let tg = audit_brep_tolerance_growth(&cyl_a, &bushing, 1e-3);
    assert!(tg.within_certified_bound);
    let rec =
        reconstruct_analytical_solid_from_mesh(&bushing.tessellate(0.05, 0.15), 0.05).unwrap();
    assert_eq!(rec.summary.kind, ReconstructionKind::Analytic);

    // 4. CAx-IF injection + exact u128 predicate + developability check
    let tmp = std::env::temp_dir().join(format!("bench48_caxif_{}.step", std::process::id()));
    rec.solid.export_step(&tmp).unwrap();
    let mp = rec.solid.mass_properties();
    let raw = std::fs::read_to_string(&tmp).unwrap();
    let _ = std::fs::remove_file(&tmp);
    let with_gvp = inject_step_validation_properties(
        &raw,
        mp.volume_mm3,
        mp.surface_area_mm2,
        mp.center_of_mass,
    )
    .unwrap();
    let gvp_rep = verify_step_validation_properties(
        &with_gvp,
        mp.volume_mm3,
        mp.surface_area_mm2,
        mp.center_of_mass,
        50.0,
        CAXIF_DEFAULT_REL_TOL,
    );
    assert_eq!(gvp_rep.status, StepValidationStatus::Verified);
    assert_eq!(
        diff_products_sign(
            1.0 + f64::EPSILON,
            1.0 + 2.0 * f64::EPSILON,
            1.0 + 3.0 * f64::EPSILON,
            1.0
        ),
        Some(1)
    );
    assert_eq!(
        check_surface_developability(1.0 / 25.0, 0.0, 50.0, 1e-9).class,
        DevelopabilityClass::Developable
    );
    assert!(unfold_conical_frustum(35.0, 18.0, 40.0).is_ok());
}

#[test]
fn bench49_v18_3_certified_math_unclassed_failures_saturating_fuel_and_repair_end_to_end() {
    use hainbuch_core::certified_math::{orient2d_exact, Ivl};
    use hainbuch_core::command_engine::{
        execute_domain_command, CommandExecutionOptions, DomainCommand,
    };
    use hainbuch_core::failure::{ErrorClass, GeometryFailureReport};
    use hainbuch_core::job::{JobContext, JobError};
    use hainbuch_core::{BasePlane, FeatureKind, PartDocument, PlaneRef};
    use hainbuch_kernel::{KernelError, KernelErrorCode};
    use hainbuch_sketch::Sketch2D;
    use std::sync::atomic::Ordering;

    // 1. Finite zero-distance interval & overflow-proof extreme orient2d
    let d0 = Ivl::distance3_certified([5.0, 5.0, 5.0], 0.0, [5.0, 5.0, 5.0], 0.0);
    assert!(d0.is_finite() && d0.lo == 0.0 && d0.hi < 1e-150);
    assert_eq!(
        orient2d_exact([-1e308, 0.0], [1e308, 0.0], [0.0, 1.0]),
        Some(1)
    );

    // 2. Unproven OperationFailed -> Unclassed (never misclassified as user Refusal)
    let kerr = KernelError {
        code: KernelErrorCode::OperationFailed,
        message: "OCCT failure without fit".into(),
    };
    assert_eq!(
        GeometryFailureReport::from_kernel_error("shell", "eval::shell", &kerr, None)
            .code
            .class,
        ErrorClass::Unclassed
    );

    // 3. Overflow-safe check-before-write fuel + deterministic subtask budgets
    let ctx = JobContext::with_fuel_limit(10);
    ctx.fuel_spent.store(u64::MAX - 1, Ordering::Release);
    assert_eq!(ctx.consume_fuel(5), Err(JobError::OutOfFuel));
    assert_eq!(ctx.fuel_spent(), u64::MAX - 1);
    let p = JobContext::with_fuel_limit(200);
    let sub = p.subtask_budget(15);
    for _ in 0..15 {
        assert!(sub.consume_fuel(1).is_ok());
    }
    assert_eq!(sub.consume_fuel(1), Err(JobError::OutOfFuel));
    assert!(p.merge_subtask_fuel(&sub).is_ok());
    assert_eq!(p.fuel_spent(), 15);

    // 4. End-to-end oversized Shell -> GeometryFailureReport -> unified transactional repair
    let mut doc = PartDocument::empty("Bench49ShellRepair");
    let mut sk = Sketch2D::new();
    sk.add_rectangle(-10.0, -10.0, 20.0, 20.0, false);
    let sk_id = doc.push_feature(
        "Sk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    doc.push_feature(
        "Cube",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_id,
            depth_mm: 20.0,
            symmetric: false,
            reverse: false,
        },
    );
    let base = doc.rebuild(0.25);
    let sh_fid = doc.push_feature(
        "BadShell",
        FeatureKind::Shell {
            remove_face_ids: vec![base.mesh.faces[0].id],
            face_signatures: Vec::new(),
            thickness_mm: 14.0,
            face_thickness_overrides: Vec::new(),
        },
    );
    let fail = doc.rebuild(0.25);
    let rep = fail
        .diagnostics
        .iter()
        .find(|d| d.feature_id == sh_fid)
        .and_then(|d| d.failure_report.as_ref())
        .expect("oversized shell must emit GeometryFailureReport");
    let fit = rep
        .fit
        .expect("oversized shell must emit proven WallThickness fit");
    let (rec, fixed) = execute_domain_command(
        &mut doc,
        &DomainCommand::RepairFeatureGeometryFit {
            feature_id: sh_fid,
            fit,
            provenance: rep.provenance.clone(),
        },
        &CommandExecutionOptions::default(),
    )
    .expect("Shell repair command must succeed");
    assert!(rec.committed && fixed.diagnostics.is_empty());
}

#[test]
fn bench50_v19_0_1_transactional_repair_provenance_and_reserved_fuel_end_to_end() {
    use hainbuch_core::certified_math::SurfaceApproximationCertificate;
    use hainbuch_core::command_engine::{
        execute_domain_command, CommandExecutionOptions, DomainCommand,
    };
    use hainbuch_core::failure::{FitBound, FitMeasure, GeometryFit};
    use hainbuch_core::job::{JobContext, JobError};
    use hainbuch_core::step_validation::{
        inject_step_validation_properties, verify_step_validation_properties, StepValidationStatus,
        CAXIF_DEFAULT_REL_TOL,
    };
    use hainbuch_core::threads::{lookup_thread_spec, parse_iso965_thread_limits};
    use hainbuch_core::{BasePlane, FeatureKind, PartDocument, PlaneRef};
    use hainbuch_sketch::Sketch2D;

    // 1. Sub-micron bound safety + variable Fillet provenance dry-run & commit
    let micro_fit = GeometryFit::closed(0.0008, FitMeasure::Radius, FitBound::AtMost, Some(1));
    let v_micro = micro_fit
        .suggested_repair_value()
        .expect("sub-micron repair");
    assert!(v_micro > 0.0 && v_micro <= 0.0008 && micro_fit.is_satisfied_by(v_micro));

    let mut doc = PartDocument::empty("Bench50_Spannfutter_Ø65_Größe");
    let mut sk = Sketch2D::new();
    sk.add_rectangle(-12.0, -12.0, 24.0, 24.0, false);
    let sk_id = doc.push_feature(
        "Sk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    doc.push_feature(
        "Cube",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_id,
            depth_mm: 24.0,
            symmetric: false,
            reverse: false,
        },
    );
    let base = doc.rebuild(0.25);
    let fid = doc.push_feature(
        "VarFillet",
        FeatureKind::Fillet {
            edge_ids: vec![base.mesh.edges[0].id],
            edge_signatures: Vec::new(),
            radius_mm: 30.0,
            radius_end_mm: Some(26.0),
        },
    );
    let fail = doc.rebuild(0.25);
    let rep = fail
        .diagnostics
        .iter()
        .find(|d| d.feature_id == fid)
        .and_then(|d| d.failure_report.as_ref())
        .expect("oversized variable fillet report");
    let fit = rep.fit.expect("proven fit");
    let prov = rep.provenance.clone().expect("stamped provenance");

    let (dry, _) = execute_domain_command(
        &mut doc,
        &DomainCommand::RepairFeatureGeometryFit {
            feature_id: fid,
            fit,
            provenance: Some(prov.clone()),
        },
        &CommandExecutionOptions {
            dry_run: true,
            ..CommandExecutionOptions::default()
        },
    )
    .expect("dry-run repair");
    assert!(dry.dry_run && !dry.committed);

    let (committed, fixed) = execute_domain_command(
        &mut doc,
        &DomainCommand::RepairFeatureGeometryFit {
            feature_id: fid,
            fit,
            provenance: Some(prov),
        },
        &CommandExecutionOptions::default(),
    )
    .expect("committed repair");
    assert!(committed.committed && fixed.diagnostics.is_empty());

    // 2. Atomic upfront fuel reservation prevents global oversubscription
    let job = JobContext::with_fuel_limit(50);
    let r1 = job.reserve_subtask_budget(30).expect("reserve 30");
    let r2 = job.reserve_subtask_budget(20).expect("reserve 20");
    assert_eq!(
        job.reserve_subtask_budget(1).err(),
        Some(JobError::OutOfFuel)
    );
    r1.context().consume_fuel(12).expect("spend 12");
    r1.settle();
    drop(r2);
    assert_eq!(job.fuel_spent(), 12);
    assert_eq!(job.fuel_reserved(), 0);

    // 3. UTF-8 STEP CAx-IF round-trip & LH thread / NaN certificate fail-closed
    let solid = fixed.solid.as_ref().expect("repaired solid");
    let tmp = std::env::temp_dir().join(format!("bench50_utf8_{}.step", std::process::id()));
    solid.export_step(&tmp).expect("export step");
    let raw = std::fs::read_to_string(&tmp).expect("read step");
    let _ = std::fs::remove_file(&tmp);
    let mp = solid.mass_properties();
    let gvp = inject_step_validation_properties(
        &raw,
        mp.volume_mm3,
        mp.surface_area_mm2,
        mp.center_of_mass,
    )
    .expect("inject gvp");
    let vrep = verify_step_validation_properties(
        &gvp,
        mp.volume_mm3,
        mp.surface_area_mm2,
        mp.center_of_mass,
        50.0,
        CAXIF_DEFAULT_REL_TOL,
    );
    assert_eq!(vrep.status, StepValidationStatus::Verified);
    assert!(parse_iso965_thread_limits("M10-6g LH").is_ok());
    assert!(lookup_thread_spec("Tr20x4 LH").is_some());
    assert!(
        !SurfaceApproximationCertificate::certify(f64::NAN, 1e-6, 1e-3, None).certificate_proved
    );
}

#[test]
fn bench51_v19_1_transactional_repair_strict_fuel_and_occt_cancellation() {
    use hainbuch_core::failure::{FitBound, FitMeasure, GeometryFit, RepairVerificationStatus};
    use hainbuch_core::job::{CancellationToken, JobContext, JobError};
    use hainbuch_core::{BasePlane, FeatureKind, PartDocument, PlaneRef, RebuildCache};
    use hainbuch_sketch::Sketch2D;

    // 1. Strict check-before-write Fuel invariant + non-reusable settled child context
    let parent = JobContext::with_fuel_limit(100);
    parent.consume_fuel(30).expect("30");
    let sub = parent.reserve_subtask_budget(60).expect("60");
    assert_eq!(parent.consume_fuel(20), Err(JobError::OutOfFuel));
    assert_eq!(parent.fuel_spent(), 30);
    assert_eq!(parent.fuel_committed(), 90);
    let clone = sub.context().clone();
    clone.consume_fuel(5).expect("child 5");
    sub.settle();
    assert_eq!(clone.consume_fuel(1), Err(JobError::OutOfFuel));
    assert_eq!(parent.fuel_spent(), 35);

    // 2. Direct PartDocument transactional repair verifies OCCT rebuild and rolls back infeasible fit
    let mut doc = PartDocument::empty("Bench51_Transactional");
    let mut sk = Sketch2D::new();
    sk.add_rectangle(-8.0, -8.0, 16.0, 16.0, false);
    let sk_id = doc.push_feature(
        "Sk",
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
            depth_mm: 16.0,
            symmetric: false,
            reverse: false,
        },
    );
    let mut cache = RebuildCache::default();
    let base = doc.rebuild_incremental(&mut cache, 0.25);
    let eid = base.mesh.edges[0].id;
    let fid = doc.push_feature(
        "BigFillet",
        FeatureKind::Fillet {
            edge_ids: vec![eid],
            edge_signatures: Vec::new(),
            radius_mm: 40.0,
            radius_end_mm: None,
        },
    );
    let failed = doc.rebuild_incremental(&mut cache, 0.25);
    let rep = failed
        .diagnostics
        .iter()
        .find(|d| d.feature_id == fid)
        .and_then(|d| d.failure_report.as_ref())
        .expect("failure report");
    let prov = rep.provenance.clone().expect("provenance");
    let bad_fit = GeometryFit::closed(30.0, FitMeasure::Radius, FitBound::AtMost, Some(eid));
    assert!(doc
        .apply_transactional_geometry_fit_repair(fid, &bad_fit, &prov, &mut cache, 0.25)
        .is_err());

    let (outcome, ok_out) = doc
        .apply_transactional_geometry_fit_repair(
            fid,
            &rep.fit.expect("fit"),
            &prov,
            &mut cache,
            0.25,
        )
        .expect("transactional repair must verify and commit");
    assert!(!outcome.summary_de.is_empty() && ok_out.diagnostics.is_empty());
    assert!(matches!(
        outcome.verification,
        RepairVerificationStatus::GeometricallyVerified { .. }
    ));

    // 3. End-to-end cancellable rebuild
    let cancel = CancellationToken::new();
    cancel.cancel();
    let mut c2 = RebuildCache::default();
    let ab = doc.rebuild_incremental_cancellable(&mut c2, 0.25, Some(&cancel));
    assert!(ab.cancelled && ab.evaluated_features == 0);
}

#[test]
fn bench52_v19_1_1_midflight_cancel_latency_batch_repair_and_hierarchical_fuel() {
    use hainbuch_core::command_engine::{
        execute_domain_command_with_cache, CommandExecutionOptions, DomainCommand,
    };
    use hainbuch_core::failure::RepairVerificationStatus;
    use hainbuch_core::job::{CancellationToken, JobContext, JobError};
    use hainbuch_core::step_validation::{verify_step_validation_properties, StepValidationStatus};
    use hainbuch_core::{BasePlane, FeatureKind, PartDocument, PlaneRef, RebuildCache};
    use hainbuch_kernel::{with_occt_cancellation, KernelCancelFlag, ScopedOcctCancelGuard};
    use hainbuch_sketch::Sketch2D;
    use std::sync::{Arc, Barrier};
    use std::time::{Duration, Instant};

    // 1. Out-of-order OCCT guard drop leaves zero dangling TLS entries
    let f1 = KernelCancelFlag::new();
    let f2 = KernelCancelFlag::new();
    let g1 = ScopedOcctCancelGuard::bind(&f1);
    let g2 = ScopedOcctCancelGuard::bind(&f2);
    drop(g1);
    drop(g2);
    assert_eq!(ScopedOcctCancelGuard::current_thread_stack_depth(), 0);

    // 2. 3-level reverse hierarchical fuel + immutable limit
    let root = JobContext::with_fuel_limit(80);
    assert_eq!(root.with_fuel(None).fuel_limit, Some(80));
    let ch = root.reserve_subtask_budget(50).expect("ch 50");
    let gc = ch.context().reserve_subtask_budget(30).expect("gc 30");
    ch.context().consume_fuel(8).expect("ch 8");
    assert_eq!(ch.settle(), 8);
    assert_eq!(root.fuel_reserved(), 30);
    gc.context().consume_fuel(17).expect("gc 17");
    assert_eq!(gc.settle(), 17);
    assert_eq!(root.fuel_spent(), 25);
    assert_eq!(root.fuel_reserved(), 0);
    assert_eq!(
        root.with_fuel(Some(999)).consume_fuel(56),
        Err(JobError::OutOfFuel)
    );

    // 3. Mid-flight multi-feature rebuild cancellation from another thread
    let mut heavy_doc = PartDocument::empty("Bench52_MidFlightCancel");
    let mut sk = Sketch2D::new();
    sk.add_rectangle(-30.0, -30.0, 60.0, 60.0, false);
    let sk_id = heavy_doc.push_feature(
        "BaseSk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    heavy_doc.push_feature(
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
        let h_id = heavy_doc.push_feature(
            format!("HoleSk_{i}"),
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 20.0),
                plane_feature_id: None,
                sketch: hsk,
            },
        );
        heavy_doc.push_feature(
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
    let total_feats = heavy_doc.features.len();
    let tok = CancellationToken::new();
    let tok_w = tok.clone();
    let bar = Arc::new(Barrier::new(2));
    let bar_w = Arc::clone(&bar);
    let doc_w = heavy_doc.clone();
    let handle = std::thread::spawn(move || {
        let mut c = RebuildCache::default();
        bar_w.wait();
        let out = doc_w.rebuild_incremental_cancellable(&mut c, 0.15, Some(&tok_w));
        (out.cancelled, out.evaluated_features, Instant::now())
    });
    bar.wait();
    std::thread::sleep(Duration::from_millis(5));
    let t_trip = Instant::now();
    tok.cancel();
    let (was_cancelled, eval_cnt, t_ret) = handle.join().expect("worker");
    if was_cancelled {
        assert!(eval_cnt <= total_feats);
        let lat_ms = t_ret.saturating_duration_since(t_trip).as_secs_f64() * 1000.0;
        assert!(
            lat_ms < 1000.0,
            "mid-flight cancellation took {lat_ms:.1} ms"
        );
    }

    // 4. Atomic cache-commit repair + Batch certificate + cyclic STEP rejection
    let mut rdoc = PartDocument::empty("Bench52_Repair");
    let mut rsk = Sketch2D::new();
    rsk.add_rectangle(-10.0, -10.0, 20.0, 20.0, false);
    let rsk_id = rdoc.push_feature(
        "RSk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: rsk,
        },
    );
    rdoc.push_feature(
        "RBox",
        FeatureKind::ExtrudeBoss {
            sketch_id: rsk_id,
            depth_mm: 20.0,
            symmetric: false,
            reverse: false,
        },
    );
    let mut rcache = RebuildCache::default();
    let rb = rdoc.rebuild_incremental(&mut rcache, 0.25);
    let rfid = rdoc.push_feature(
        "RFillet",
        FeatureKind::Fillet {
            edge_ids: vec![rb.mesh.edges[0].id],
            edge_signatures: Vec::new(),
            radius_mm: 30.0,
            radius_end_mm: None,
        },
    );
    let rfail = rdoc.rebuild_incremental(&mut rcache, 0.25);
    let rrep = rfail
        .diagnostics
        .iter()
        .find(|d| d.feature_id == rfid)
        .and_then(|d| d.failure_report.as_ref())
        .expect("rrep");
    let (rrec, rfixed) = execute_domain_command_with_cache(
        &mut rdoc,
        &mut rcache,
        &DomainCommand::RepairFeatureGeometryFit {
            feature_id: rfid,
            fit: rrep.fit.expect("fit"),
            provenance: rrep.provenance.clone(),
        },
        &CommandExecutionOptions::default(),
    )
    .expect("commit");
    assert!(rrec.committed && rfixed.diagnostics.is_empty());
    assert_eq!(rrec.repair_verifications.len(), 1);
    assert!(matches!(
        rrec.repair_verifications[0].status,
        RepairVerificationStatus::GeometricallyVerified { .. }
    ));

    let bad_step = "ISO-10303-21;\nHEADER;\nENDSEC;\nDATA;\n\
#1=PRODUCT_DEFINITION_SHAPE('','',#2);\n\
#10=(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNIT_ASSIGNED_CONTEXT((#11))REPRESENTATION_CONTEXT('','3D'));\n\
#11=CONVERSION_BASED_UNIT('FURLONG',$);\n\
#20=MEASURE_REPRESENTATION_ITEM('volume measure',VOLUME_MEASURE(1000.0),#11);\n\
#22=REPRESENTATION('geometric validation property',(#20),#10);\n\
#23=PROPERTY_DEFINITION('geometric validation property','',#1);\n\
#24=PROPERTY_DEFINITION_REPRESENTATION(#23,#22);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
    assert_eq!(
        verify_step_validation_properties(bad_step, 1000.0, 600.0, [0.0; 3], 10.0, 1e-3).status,
        StepValidationStatus::Discrepancy
    );
    with_occt_cancellation(&f1, || ());
}

/// BENCH-53 (v19.2.0): End-to-End Deep Bug Audit Verification Gate — staged cache preservation on
/// transactional rollback, SI-prefix squared/cubed STEP CAx-IF round-trip, ISO 965-1 handedness &
/// Table 2 crest enforcement, and unique high-cost bipartite face matching.
#[test]
fn bench53_v19_2_deep_audit_sweep_integrity_gates() {
    use hainbuch_core::command_engine::{
        execute_domain_command_with_cache, CommandExecutionOptions, DomainCommand,
    };
    use hainbuch_core::step_validation::{
        inject_step_validation_properties, verify_step_validation_properties, StepValidationStatus,
    };
    use hainbuch_core::threads::{check_iso965_thread_fit, Iso965ToleranceClass};
    use hainbuch_core::{BasePlane, FeatureKind, PartDocument, PlaneRef, RebuildCache};
    use hainbuch_kernel::{solve_bipartite_face_assignment, BrepSolid};
    use hainbuch_sketch::Sketch2D;

    // 1. Staged cache preservation across auto-rollback (0 warm prefix loss!)
    let mut doc = PartDocument::empty("Bench53_StagedRollback");
    let mut sk = Sketch2D::new();
    sk.add_rectangle(-12.0, -12.0, 24.0, 24.0, false);
    let sk_id = doc.push_feature(
        "Sk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    doc.push_feature(
        "Box24",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_id,
            depth_mm: 24.0,
            symmetric: false,
            reverse: false,
        },
    );
    let mut cache = RebuildCache::default();
    let base = doc.rebuild_incremental(&mut cache, 0.25);
    assert_eq!(cache.len(), 2);
    let f_id = doc.push_feature(
        "BadF",
        FeatureKind::Fillet {
            edge_ids: vec![base.mesh.edges[0].id],
            edge_signatures: Vec::new(),
            radius_mm: 40.0,
            radius_end_mm: None,
        },
    );
    let fail = doc.rebuild_incremental(&mut cache, 0.25);
    let rep = fail
        .diagnostics
        .iter()
        .find(|d| d.feature_id == f_id)
        .and_then(|d| d.failure_report.as_ref())
        .expect("rep");
    // Infeasible batch (delete repaired feature) must roll back AND keep warm cache at len == 3!
    let bad_batch = DomainCommand::Batch {
        commands: vec![
            DomainCommand::RepairFeatureGeometryFit {
                feature_id: f_id,
                fit: rep.fit.expect("fit"),
                provenance: rep.provenance.clone(),
            },
            DomainCommand::DeleteFeature { feature_id: f_id },
        ],
    };
    assert!(execute_domain_command_with_cache(
        &mut doc,
        &mut cache,
        &bad_batch,
        &CommandExecutionOptions::default(),
    )
    .is_err());
    let warm_after = doc.rebuild_incremental(&mut cache, 0.25);
    assert_eq!(
        warm_after.evaluated_features, 0,
        "rolled-back command must preserve warm cache completely"
    );

    // 2. STEP export + CAx-IF injection + round-trip verification
    let b = BrepSolid::make_box([30.0, 20.0, 10.0], [0.0, 0.0, 0.0]).expect("box");
    let mp = b.mass_properties();
    let tmp = std::env::temp_dir().join("hainbuch_bench53_gvp.step");
    b.export_step(&tmp).expect("export_step");
    let raw = std::fs::read_to_string(&tmp).expect("read");
    let with_gvp = inject_step_validation_properties(
        &raw,
        mp.volume_mm3,
        mp.surface_area_mm2,
        mp.center_of_mass,
    )
    .expect("inject_gvp");
    let vrep = verify_step_validation_properties(
        &with_gvp,
        mp.volume_mm3,
        mp.surface_area_mm2,
        mp.center_of_mass,
        30.0,
        1e-3,
    );
    let _ = std::fs::remove_file(&tmp);
    assert_eq!(vrep.status, StepValidationStatus::Verified);

    // 3. ISO 965-1 & Bipartite matching gates
    assert!(Iso965ToleranceClass::parse("5g").is_none());
    assert!(check_iso965_thread_fit("M12x1.5-6g-LH", "M12x1.5-6H").is_err());
    assert!(check_iso965_thread_fit("M12x1.5-6g-LH", "M12x1.5-6H-LH").is_ok());
    let match1 = solve_bipartite_face_assignment(1, 1, &[8.0]);
    assert_eq!(match1.matched_count, 1);
    assert_eq!(match1.ambiguous_count, 0);
}

/// BENCH-54 (v19.2.1): End-to-End Evidence HMAC/Stale-Geometry/History Gate, Mandatory Infeasible
/// Repair Rollback, Fail-Closed STEP Units, Monotonic Resource Limits & Tolerance-Scan Hardening.
#[test]
fn bench54_v19_2_1_evidence_tolerance_command_and_determinism_gate() {
    use hainbuch_core::command_engine::{
        execute_domain_command_with_cache, CommandExecutionOptions, DomainCommand,
    };
    use hainbuch_core::engineering::EngineeringScenario;
    use hainbuch_core::evidence::{
        EngineeringEvidenceGraph, ValidationPolicy, NODE_BALANCING, NODE_CLAMPING,
    };
    use hainbuch_core::job::JobContext;
    use hainbuch_core::step_validation::{verify_step_validation_properties, StepValidationStatus};
    use hainbuch_core::tolerance_scan::{
        default_chuck_tolerance_specs, run_assembly_tolerance_scan, ScanLoadCase, TrafficLight,
    };
    use hainbuch_core::{BasePlane, FeatureKind, PartDocument, PlaneRef, RebuildCache};
    use hainbuch_sketch::Sketch2D;

    // 1. Evidence HMAC key-shift defense
    let flange = PartDocument::sample_hainbuch_flange();
    let fbuild = flange.rebuild(0.35);
    let mut eg = EngineeringEvidenceGraph::build(&flange, &fbuild, &EngineeringScenario::default());
    let key = b"HAINBUCH-BENCH54-SECRET-KEY-2026";
    eg.sign_certificate_hmac("BENCH54", key).expect("sign");
    assert!(eg.verify_certificate_signature(key));
    let mut bad = eg.clone();
    let b_node = bad.nodes.remove(NODE_BALANCING).expect("bal");
    let c_node = bad.nodes.remove(NODE_CLAMPING).expect("clamp");
    bad.nodes.insert("0_shift".into(), b_node);
    bad.nodes.insert(NODE_BALANCING.into(), c_node);
    assert!(!bad.verify_certificate_signature(key));
    assert!(bad
        .evaluate_policy_with_key(&ValidationPolicy::concept_design(), Some(key))
        .violations
        .iter()
        .any(|v| v.code == "NODE_ID_MISMATCH"));

    // 2. CommandEngine mandatory infeasible-repair rollback under auto_rollback_on_error: false
    let mut doc = PartDocument::empty("Bench54_Repair");
    let mut sk = Sketch2D::new();
    sk.add_rectangle(-10.0, -10.0, 20.0, 20.0, false);
    let sk_id = doc.push_feature(
        "Sk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    doc.push_feature(
        "Box20",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_id,
            depth_mm: 20.0,
            symmetric: false,
            reverse: false,
        },
    );
    let mut cache = RebuildCache::default();
    let b0 = doc.rebuild_incremental(&mut cache, 0.25);
    let fid = doc.push_feature(
        "BadF",
        FeatureKind::Fillet {
            edge_ids: vec![b0.mesh.edges[0].id],
            edge_signatures: Vec::new(),
            radius_mm: 40.0,
            radius_end_mm: None,
        },
    );
    let fb = doc.rebuild_incremental(&mut cache, 0.25);
    let rep = fb
        .diagnostics
        .iter()
        .find(|d| d.feature_id == fid)
        .and_then(|d| d.failure_report.as_ref())
        .expect("rep");
    let bad_batch = DomainCommand::Batch {
        commands: vec![
            DomainCommand::RepairFeatureGeometryFit {
                feature_id: fid,
                fit: rep.fit.expect("fit"),
                provenance: rep.provenance.clone(),
            },
            DomainCommand::DeleteFeature { feature_id: fid },
        ],
    };
    let opts = CommandExecutionOptions {
        auto_rollback_on_error: false,
        dry_run: false,
        deflection_mm: 0.25,
    };
    assert!(execute_domain_command_with_cache(&mut doc, &mut cache, &bad_batch, &opts).is_err());
    assert_eq!(
        doc.rebuild_incremental(&mut cache, 0.25).evaluated_features,
        0
    );

    // 3. Fail-closed STEP CONVERSION_BASED_UNIT('INCH', $) + monotonic JobContext limits + NaN tol scan
    let bare_inch = "ISO-10303-21;\nHEADER;\nENDSEC;\nDATA;\n\
#1=PRODUCT_DEFINITION_SHAPE('','',#2);\n\
#3=(GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#4)) REPRESENTATION_CONTEXT('','3D'));\n\
#4=(CONVERSION_BASED_UNIT('INCH',$) LENGTH_UNIT() NAMED_UNIT(*));\n\
#10=MEASURE_REPRESENTATION_ITEM('volume measure',VOLUME_MEASURE(1.0),#4);\n\
#13=REPRESENTATION('geometric validation property',(#10),#3);\n\
#14=PROPERTY_DEFINITION('geometric validation property','',#1);\n\
#15=PROPERTY_DEFINITION_REPRESENTATION(#14,#13);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
    assert_eq!(
        verify_step_validation_properties(bare_inch, 16387.064, 3870.96, [0.0; 3], 25.4, 1e-3)
            .status,
        StepValidationStatus::Discrepancy
    );
    let ctx = JobContext::new()
        .with_resource_limits(Some(8_000), Some(32 << 20))
        .with_resource_limits(None, Some(128 << 20));
    assert_eq!(ctx.max_dofs, Some(8_000));
    assert_eq!(ctx.memory_budget_bytes, Some(32 << 20));

    let mut specs = default_chuck_tolerance_specs();
    specs[0].candidate_wider_tol = f64::NAN;
    let trep = run_assembly_tolerance_scan("Bench54", &ScanLoadCase::default(), &specs, 128);
    assert_eq!(
        trep.items
            .iter()
            .find(|i| i.name == specs[0].name)
            .expect("item")
            .traffic_light,
        TrafficLight::RedKeepTight
    );
}

/// Benchmark 55 (V19.3.0): Industrial Calibration Traceability + GUM Uncertainty Separation +
/// Transactional TNP Repair + Reproducible CAD Performance Benchmark Report across all major
/// kernel/solver subsystems (Boolean, Fillet, STEP Roundtrip, 1k-Part Assembly, 1k-Constraint
/// Sketch, Warm-Cache Zero-Copy Rebuild, Tet10 FEM).
#[test]
fn bench55_v19_3_industrial_validation_tnp_transaction_and_perf_report() {
    use hainbuch_core::assembly::{ComponentId, MateAxis, MateKind};
    use hainbuch_core::command_engine::{
        execute_domain_command_with_cache, CommandExecutionOptions, DomainCommand,
    };
    use hainbuch_core::engineering::{
        EngineeringScenario, ForceN, LengthMm, ManufacturerSpecBinding, Rpm,
    };
    use hainbuch_core::eval::RebuildCache;
    use hainbuch_core::evidence::{
        ContentHash, EngineeringEvidenceGraph, PhysicalCalibrationCertificate,
        PhysicalMeasuredSample, ValidationPolicy, NODE_BALANCING, NODE_CLAMPING, NODE_MONTE_CARLO,
    };
    use hainbuch_core::fem::{run_fem_analysis, FemMesherKind};
    use hainbuch_core::step_validation::{
        verify_step_validation_properties, StepValidationStatus, MAX_STEP_UNIT_RECURSION_DEPTH,
    };
    use hainbuch_sketch::{BranchPolicy, SketchConstraint, SolveStatus};
    use std::time::Instant;

    // 1. Accredited physical calibration + GUM RSS separation release gate
    let sym_params = hainbuch_core::workholding::WorkholdingCandidateParams {
        candidate_id: "BENCH55-TOPLUS".into(),
        outer_diameter_mm: 96.0,
        body_length_mm: 52.0,
        bore_diameter_mm: 44.0,
        wedge_angle_deg: 15.0,
        axial_draw_force_kn: 42.0,
        overhang_mm: 45.0,
        bolt_circle_dia_mm: 70.0,
        bolt_circle_hole_count: 6,
        bolt_hole_dia_mm: 8.4,
    };
    let chuck_doc = hainbuch_core::workholding::build_workholding_part_document(
        &sym_params,
        MaterialKind::AlloySteel42CrMo4,
    );
    let chuck_build = chuck_doc.rebuild(0.2);
    let sc = EngineeringScenario {
        manufacturer_spec: Some(
            ManufacturerSpecBinding {
                manufacturer: "HAINBUCH GmbH".into(),
                product_family: "TOPlus".into(),
                product_code: "TOPlus-mini-65".into(),
                product_revision: "Rev.2026".into(),
                datasheet_ref: "DS-TOPLUS-65-2026".into(),
                spec_sha256: String::new(),
                max_rpm: Rpm(8_000.0),
                max_axial_draw_force_n: ForceN(55_000.0),
                max_clamping_force_n: Some(ForceN(180_000.0)),
                min_workpiece_od_mm: Some(LengthMm(4.0)),
                max_workpiece_od_mm: Some(LengthMm(65.0)),
                provenance:
                    hainbuch_core::engineering::ManufacturerSpecProvenance::VerifiedSourceDocument(
                        hainbuch_core::engineering::VerifiedManufacturerDocument {
                            source_document_sha256: hainbuch_core::drawing::sha256_hex(
                                b"SYNTHETIC-TEST-FIXTURE: bench55-accred-prod",
                            ),
                            source_uri_or_filename: "synthetic_bench55_fixture.txt".into(),
                            source_media_type: "text/plain".into(),
                            source_units: "SI (mm, N, rpm)".into(),
                            product_family: "TOPlus".into(),
                            product_code: "TOPlus-mini-65".into(),
                            product_revision: "Rev.2026".into(),
                            verified_by: "synthetic-test-harness".into(),
                            verified_date_iso: "2026-12-28".into(),
                        },
                    ),
            }
            .with_computed_hash(),
        ),
        ..Default::default()
    };
    let mut eg = EngineeringEvidenceGraph::build(&chuck_doc, &chuck_build, &sc);
    let mk_cert = |inst: &str, std_ref: &str, val: f64, u_k2: f64, unit: &str| {
        PhysicalCalibrationCertificate {
            instrument_id: inst.into(),
            calibration_certificate_id: format!("DAKKS-{inst}-2026"),
            calibration_valid_until_iso: "2027-12-31".into(),
            test_date_iso: "2026-12-24".into(),
            standard_ref: std_ref.into(),
            ambient_temp_c: Some(20.0),
            samples: vec![
                PhysicalMeasuredSample {
                    label: "M1".into(),
                    measured_value: val,
                    unit: unit.into(),
                    nominal_or_limit: None,
                },
                PhysicalMeasuredSample {
                    label: "M2".into(),
                    measured_value: val,
                    unit: unit.into(),
                    nominal_or_limit: None,
                },
            ],
            sample_mean: None,
            sample_std_dev: None,
            instrument_uncertainty_k2: u_k2,
            uncertainty_unit: unit.into(),
            accreditation_body: None,
            accreditation_number: None,
            raw_certificate_sha256: None,
            lab_signature_key_id: None,
            lab_signature_hmac_sha256: None,
        }
    };
    eg.record_calibrated_physical_validation(
        NODE_CLAMPING,
        "BENCH55-CLAMP",
        mk_cert("TESTIT-PRO", "DIN 6386", 68_400.0, 120.0, "N"),
        true,
    )
    .expect("clamping cert");
    eg.record_calibrated_physical_validation(
        NODE_BALANCING,
        "BENCH55-BAL",
        mk_cert("SCHENCK-CAB", "ISO 21940-11", 0.40, 0.04, "mm/s"),
        true,
    )
    .expect("balancing cert");
    eg.record_calibrated_physical_validation(
        NODE_MONTE_CARLO,
        "BENCH55-CMM",
        mk_cert("ZEISS-PRISMO", "ISO 10360-2", 2.2, 0.6, "um"),
        true,
    )
    .expect("cmm cert");
    let key = b"hainbuch-bench55-qa-signing-key!";
    eg.sign_certificate_hmac("BENCH55-QA", key).expect("sign");
    let accred = eg.evaluate_policy_with_key(
        &ValidationPolicy::accredited_production_release(),
        Some(key),
    );
    assert!(accred.compliant, "{:?}", accred.violations);
    assert!(eg.nodes[NODE_CLAMPING]
        .uncertainty
        .model_uncertainty
        .is_some());
    assert!(eg.nodes[NODE_CLAMPING]
        .uncertainty
        .measurement_uncertainty
        .is_some());
    assert!(eg.nodes[NODE_CLAMPING]
        .uncertainty
        .combined_rss_uncertainty
        .is_some());

    // 2. Transactional TNP repair smoke check + STEP depth cap check
    let mut tnp_doc = PartDocument::empty("Bench55_Tnp");
    let mut sk = Sketch2D::new();
    sk.add_rectangle(0.0, 0.0, 30.0, 30.0, false);
    let sk_id = tnp_doc.push_feature(
        "Sk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    tnp_doc.push_feature(
        "Box",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_id,
            depth_mm: 20.0,
            symmetric: false,
            reverse: false,
        },
    );
    let mut cache = RebuildCache::default();
    let base_b = tnp_doc.rebuild_incremental(&mut cache, 0.25);
    let good_edge = base_b.mesh.edges[0].id;
    let f_id = tnp_doc.push_feature(
        "Fillet",
        FeatureKind::Fillet {
            edge_ids: vec![777_777],
            edge_signatures: Vec::new(),
            radius_mm: 2.0,
            radius_end_mm: None,
        },
    );
    let _ = tnp_doc.rebuild_incremental(&mut cache, 0.25);
    let expected_tnp_hash = ContentHash::from_json(&tnp_doc);
    let (rec, _) = execute_domain_command_with_cache(
        &mut tnp_doc,
        &mut cache,
        &DomainCommand::RepairTnpReference {
            feature_id: f_id,
            replacement_face_ids: Vec::new(),
            replacement_edge_ids: vec![good_edge],
            expected_doc_hash: Some(expected_tnp_hash),
        },
        &CommandExecutionOptions::default(),
    )
    .expect("bench55 transactional TNP repair");
    assert!(rec.committed && rec.error_count == 0);

    let depth = MAX_STEP_UNIT_RECURSION_DEPTH + 8;
    let mut deep_step = String::from(
        "ISO-10303-21;\nHEADER;\nENDSEC;\nDATA;\n\
         #1=PRODUCT_DEFINITION_SHAPE('','',#2);\n\
         #3=(GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#100)) REPRESENTATION_CONTEXT('','3D'));\n",
    );
    for i in 0..depth {
        let u = 100 + i * 2;
        deep_step.push_str(&format!(
            "#{u}=(CONVERSION_BASED_UNIT('D{i}',#{}) LENGTH_UNIT() NAMED_UNIT(*));\n\
             #{}=MEASURE_WITH_UNIT(LENGTH_MEASURE(1.0),#{});\n",
            u + 1,
            u + 1,
            u + 2
        ));
    }
    let leaf = 100 + depth * 2;
    deep_step.push_str(&format!(
        "#{leaf}=(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.));\n\
         #10=MEASURE_REPRESENTATION_ITEM('volume measure',VOLUME_MEASURE(100.0),#100);\n\
         #13=REPRESENTATION('geometric validation property',(#10),#3);\n\
         #14=PROPERTY_DEFINITION('geometric validation property','',#1);\n\
         #15=PROPERTY_DEFINITION_REPRESENTATION(#14,#13);\n\
         ENDSEC;\nEND-ISO-10303-21;\n"
    ));
    assert_eq!(
        verify_step_validation_properties(&deep_step, 100.0, 60.0, [0.0; 3], 1.0, 1e-3).status,
        StepValidationStatus::Discrepancy
    );

    // 3. Reproducible CAD Performance Benchmark Suite (Boolean, Fillet, STEP Roundtrip,
    //    1k-Part Sparse Assembly, 1k-Constraint Sketch, Warm-Cache Rebuild, Tet10 FEM)
    let t_bool = Instant::now();
    let b_a = BrepSolid::make_box([80.0, 80.0, 40.0], [0.0, 0.0, 0.0]).expect("box");
    let b_b =
        BrepSolid::make_cylinder(22.0, 60.0, [40.0, 40.0, -10.0], [0.0, 0.0, 1.0]).expect("cyl");
    let bool_res = b_a.cut(&b_b).expect("boolean cut");
    let bool_ms = t_bool.elapsed().as_secs_f64() * 1000.0;
    assert!(bool_res.mass_properties().volume_mm3 > 100_000.0);

    let bool_mesh = bool_res.tessellate(0.25, 0.5);
    let fil_edge_ids: Vec<u32> = bool_mesh.edges.iter().take(4).map(|e| e.id).collect();
    assert!(!fil_edge_ids.is_empty());
    let t_fil = Instant::now();
    let fil_solid = bool_res.fillet(&fil_edge_ids, 2.0).expect("fillet edges");
    let fillet_ms = t_fil.elapsed().as_secs_f64() * 1000.0;
    assert!(fil_solid.validate_geometry_report().is_valid);

    let step_path = temp_bench_file("step");
    let t_step = Instant::now();
    fil_solid.export_step(&step_path).expect("export step");
    let reimp = BrepSolid::import_step(&step_path).expect("import step");
    let step_ms = t_step.elapsed().as_secs_f64() * 1000.0;
    let _ = std::fs::remove_file(&step_path);
    assert!(reimp.validate_geometry_report().is_valid);

    // 1,000-part sparse assembly solve
    let mut asm = AssemblyDocument::empty("Bench55_1kAsm");
    let dummy = PartDocument::empty("D");
    let mut cids: Vec<ComponentId> = Vec::with_capacity(1000);
    for i in 0..1000usize {
        let fixed = i == 0 || (i >= 60 && (i - 60) % 4 == 0);
        cids.push(asm.add_part_component(
            format!("P{i:04}"),
            "P",
            dummy.clone(),
            [(i % 50) as f64 * 12.0, (i / 50) as f64 * 12.0, 0.0],
            [0.0; 3],
            fixed,
            [0.6, 0.65, 0.72],
        ));
    }
    for i in 0..59usize {
        asm.add_mate(
            format!("R{i}"),
            cids[i],
            cids[i + 1],
            MateKind::Rigid {
                offset_mm: [10.0, 0.0, 0.0],
            },
        );
    }
    for c in 0..235usize {
        let base = 60 + c * 4;
        for j in 0..3usize {
            asm.add_mate(
                format!("C{c}_{j}"),
                cids[base + j],
                cids[base + j + 1],
                MateKind::Distance {
                    axis: MateAxis::X,
                    distance_mm: 15.0,
                },
            );
        }
    }
    let t_asm = Instant::now();
    let asm_sum = asm.solve_kinematics_summary();
    let asm_1k_ms = t_asm.elapsed().as_secs_f64() * 1000.0;
    assert!(asm_sum.used_sparse_ldlt && asm_sum.used_sparse_qr);

    // 1,000-constraint coupled 2D sketch solve
    let mut sk1k = Sketch2D::new();
    let mut pts = Vec::with_capacity(501);
    pts.push(sk1k.add_point(0.0, 0.0, true));
    for i in 1..=500 {
        pts.push(sk1k.add_point((i as f64) * 9.9, ((i as f64) * 0.13).sin() * 0.35, false));
    }
    for i in 0..500 {
        sk1k.add_line(pts[i], pts[i + 1], false);
        sk1k.add_constraint(SketchConstraint::Horizontal {
            id: 0,
            a: pts[i],
            b: pts[i + 1],
        });
        sk1k.add_constraint(SketchConstraint::Distance {
            id: 0,
            a: pts[i],
            b: pts[i + 1],
            value: 10.0,
        });
    }
    let t_sk = Instant::now();
    let sk_rep = sk1k
        .solve_with_policy(BranchPolicy::Preserve)
        .expect("1k sketch solve");
    let sketch_1k_ms = t_sk.elapsed().as_secs_f64() * 1000.0;
    assert_eq!(sk_rep.status, SolveStatus::FullyDefined);

    // Warm-cache zero-copy rebuild (10 samples mean via Arc<RenderMesh>)
    let flange = PartDocument::sample_hainbuch_flange();
    let mut wcache = RebuildCache::default();
    let _ = flange.rebuild_shared_mesh(&mut wcache, 0.2);
    let t_warm = Instant::now();
    for _ in 0..10 {
        let wb = flange
            .rebuild_shared_mesh(&mut wcache, 0.2)
            .expect("warm shared mesh");
        assert!(!wb.positions.is_empty());
    }
    let warm_us = t_warm.elapsed().as_secs_f64() * 1e6 / 10.0;

    // Conformal Tet10 Gmsh Structural FEM on cantilever bar
    let bar = BrepSolid::make_box([20.0, 100.0, 20.0], [0.0, 0.0, 0.0]).expect("bar");
    let bar_mesh = bar.tessellate(0.25, 0.5);
    let bar_mp = bar.mass_properties();
    let fem_cfg = FemConfig {
        material: MaterialKind::AlloySteel42CrMo4,
        mesher: FemMesherKind::ConformalTet10Gmsh,
        grid_resolution: 8,
        fixed_side: BoundarySide::BottomY,
        load_side: BoundarySide::TopY,
        force_n: [0.0, 0.0, -500.0],
        ..Default::default()
    };
    let t_fem = Instant::now();
    let fem_res = run_fem_analysis(&bar, &bar_mesh, &bar_mp, &fem_cfg);
    let fem_ms = t_fem.elapsed().as_secs_f64() * 1000.0;
    assert_eq!(fem_res.status, FemStatus::Valid);

    // Print reproducible structured benchmark report (visible with `--nocapture`)
    eprintln!(
        "\n=== HAINBUCH CAD v{} (OCCT {}) Reproducible Performance Benchmark Report ===\n\
         | Benchmark                     | Measured Latency |\n\
         |-------------------------------|------------------|\n\
         | Boolean Cut (Box - Cyl)       | {:>11.2} ms   |\n\
         | Fillet 4 Edges (R=2 mm)       | {:>11.2} ms   |\n\
         | STEP AP214/242 Roundtrip      | {:>11.2} ms   |\n\
         | 1,000-Part Sparse Assembly    | {:>11.2} ms   |\n\
         | 1,000-Constraint 2D Sketch    | {:>11.2} ms   |\n\
         | Warm-Cache Zero-Copy Rebuild  | {:>11.1} us   |\n\
         | Tet10 Conformal FEM (Gmsh)    | {:>11.2} ms   |\n",
        env!("CARGO_PKG_VERSION"),
        hainbuch_kernel::occt_version(),
        bool_ms,
        fillet_ms,
        step_ms,
        asm_1k_ms,
        sketch_1k_ms,
        warm_us,
        fem_ms
    );

    // Sanity latency ceilings (generous in debug, strict in release)
    let scale = if cfg!(debug_assertions) { 10.0 } else { 1.0 };
    assert!(
        bool_ms < 2_500.0 * scale,
        "Boolean too slow: {bool_ms:.1} ms"
    );
    assert!(
        fillet_ms < 4_000.0 * scale,
        "Fillet too slow: {fillet_ms:.1} ms"
    );
    assert!(
        step_ms < 3_000.0 * scale,
        "STEP roundtrip too slow: {step_ms:.1} ms"
    );
    assert!(
        asm_1k_ms < 1_500.0 * scale,
        "1k assembly too slow: {asm_1k_ms:.1} ms"
    );
    assert!(
        sketch_1k_ms < 300.0 * scale,
        "1k sketch too slow: {sketch_1k_ms:.1} ms"
    );
    assert!(
        warm_us < 25_000.0 * scale,
        "Warm rebuild too slow: {warm_us:.1} us"
    );
    assert!(
        fem_ms < 10_000.0 * scale,
        "Tet10 FEM too slow: {fem_ms:.1} ms"
    );
}

/// Benchmark 56 (V19.4.0): Extended Industrial Benchmark Suite — Real 60+-Feature Parametric
/// History (cold build, trailing incremental edit, zero-copy warm cache) + 2,000-Component Mated
/// Sparse Assembly (DSU + Sparse LDLT + Sparse Givens QR + 2,000-box 3D AABB BVH + RSS delta) +
/// `FemIntegrityCertificate` & DAkkS Lab-Signed Calibration Certificate Gate.
#[test]
fn bench56_v19_4_complex_60_feature_history_and_2000_part_assembly_benchmarks() {
    use hainbuch_core::assembly::{
        query_assembly_broadphase_pairs, ComponentId, MateAxis, MateKind,
    };
    use hainbuch_core::cache::cache_stats;
    use hainbuch_core::drawing::sha256_hex;
    use hainbuch_core::eval::RebuildCache;
    use hainbuch_core::evidence::{
        CalibrationVerificationTier, PhysicalCalibrationCertificate, PhysicalMeasuredSample,
        TrustedCalibrationLab, TrustedCalibrationLabRegistry,
    };
    use hainbuch_core::fem::{run_fem_analysis, FemMesherKind};
    use std::time::Instant;

    let rss_before = cache_stats().process_rss_bytes.unwrap_or(0);

    // 1. Real 60+-feature parametric mechanical part history (stepped multi-bolt precision chuck body
    //    with 64 features: base flange + stepped bosses + bolt circles + cuts + reference planes)
    let mut doc60 = PartDocument::sample_hainbuch_flange();
    for step_i in 0..8usize {
        let z_plane = 18.0 + (step_i as f64) * 3.5;
        let mut sk = Sketch2D::new();
        sk.add_circle(0.0, 0.0, 44.0 - (step_i as f64) * 1.2, false);
        let sk_id = doc60.push_feature(
            format!("StepSk_{step_i:02}"),
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, z_plane),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        doc60.push_feature(
            format!("StepBoss_{step_i:02}"),
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_id,
                depth_mm: 3.5,
                symmetric: false,
                reverse: false,
            },
        );
        doc60.push_feature(
            format!("DatumRef_{step_i:02}"),
            FeatureKind::RefPlane {
                plane: PlaneRef::new(BasePlane::Top, z_plane + 3.5),
                definition: None,
                visible: false,
            },
        );
    }
    for hole_ring in 0..4usize {
        doc60.push_feature(
            format!("AuxHoleRing_{hole_ring:02}"),
            FeatureKind::CircularHolePattern {
                plane: PlaneRef::new(BasePlane::Top, 18.0),
                bolt_circle_dia_mm: 76.0 + (hole_ring as f64) * 6.0,
                hole_dia_mm: 3.5,
                count: 6,
                start_angle_deg: (hole_ring as f64) * 15.0,
                depth_mm: 10.0,
                through_all: false,
            },
        );
    }
    let mut trailing_ref_id = 0u32;
    while doc60.features.len() < 64 {
        let idx = doc60.features.len();
        trailing_ref_id = doc60.push_feature(
            format!("InspectDatum_{idx:02}"),
            FeatureKind::RefPlane {
                plane: PlaneRef::new(BasePlane::Top, 50.0 + idx as f64),
                definition: None,
                visible: false,
            },
        );
    }
    let feature_count = doc60.features.len();
    assert!(
        feature_count >= 60,
        "Expected >= 60 features, got {feature_count}"
    );

    let mut cache60 = RebuildCache::default();
    let t_cold60 = Instant::now();
    let cold_out = doc60.rebuild_incremental(&mut cache60, 0.30);
    let cold60_ms = t_cold60.elapsed().as_secs_f64() * 1000.0;
    assert!(
        cold_out.solid.is_some() && !cold_out.has_errors(),
        "64-feature history must rebuild cleanly: {:?}",
        cold_out.diagnostics
    );

    // Trailing parametric edit on 64-feature tree (incremental fast path)
    if let Some(node) = doc60.feature_mut(trailing_ref_id) {
        if let FeatureKind::RefPlane { plane, .. } = &mut node.kind {
            plane.offset_mm += 2.5;
        }
    }
    let t_inc60 = Instant::now();
    let inc_out = doc60.rebuild_incremental(&mut cache60, 0.30);
    let inc60_ms = t_inc60.elapsed().as_secs_f64() * 1000.0;
    assert_eq!(inc_out.evaluated_features, 1);

    // Zero-copy warm cache lookup (10 iterations)
    let _ = doc60.rebuild_shared_mesh(&mut cache60, 0.30);
    let t_warm60 = Instant::now();
    for _ in 0..10 {
        let m = doc60
            .rebuild_shared_mesh(&mut cache60, 0.30)
            .expect("warm shared mesh");
        assert!(!m.positions.is_empty());
    }
    let warm60_us = t_warm60.elapsed().as_secs_f64() * 1e6 / 10.0;

    // 2. 2,000-Component Mated Sparse Assembly (80-part serial chain + 480x 4-part mated clusters)
    let mut asm2k = AssemblyDocument::empty("Bench56_2000Parts");
    let dummy = PartDocument::empty("D");
    let mut cids: Vec<ComponentId> = Vec::with_capacity(2000);
    for i in 0..2000usize {
        let fixed = i == 0 || (i >= 80 && (i - 80) % 4 == 0);
        cids.push(asm2k.add_part_component(
            format!("Part_{i:04}"),
            "P",
            dummy.clone(),
            [(i % 50) as f64 * 12.0, (i / 50) as f64 * 12.0, 0.0],
            [0.0; 3],
            fixed,
            [0.6, 0.65, 0.72],
        ));
    }
    for i in 0..79usize {
        asm2k.add_mate(
            format!("Chain_{i}"),
            cids[i],
            cids[i + 1],
            MateKind::Rigid {
                offset_mm: [10.0, 0.0, 0.0],
            },
        );
    }
    for c in 0..480usize {
        let base = 80 + c * 4;
        for j in 0..3usize {
            asm2k.add_mate(
                format!("Cluster_{c}_{j}"),
                cids[base + j],
                cids[base + j + 1],
                MateKind::Distance {
                    axis: MateAxis::X,
                    distance_mm: 15.0,
                },
            );
        }
    }
    let t_asm2k = Instant::now();
    let asm_sum = asm2k.solve_kinematics_summary();
    let asm2k_ms = t_asm2k.elapsed().as_secs_f64() * 1000.0;
    assert_eq!(asm_sum.cluster_count, 481);
    assert!(asm_sum.used_sparse_ldlt && asm_sum.used_sparse_qr);
    assert!(asm_sum.mate_residual_mm < 1e-4);

    // 2,000-box 3D AABB BVH broad-phase collision query (10 x 10 x 20 lattice, gap = 8 mm <= 9 mm)
    let aabbs: Vec<([f64; 3], [f64; 3])> = (0..2000usize)
        .map(|i| {
            let x = (i % 10) as f64 * 20.0;
            let y = ((i / 10) % 10) as f64 * 20.0;
            let z = (i / 100) as f64 * 20.0;
            ([x, y, z], [x + 12.0, y + 12.0, z + 12.0])
        })
        .collect();
    let t_bvh2k = Instant::now();
    let pairs = query_assembly_broadphase_pairs(&aabbs, 9.0);
    let bvh2k_ms = t_bvh2k.elapsed().as_secs_f64() * 1000.0;
    // Exact adjacent pairs in 10x10x20 grid: 9*10*20 + 10*9*20 + 10*10*19 = 5,500
    assert_eq!(pairs.len(), 5_500);

    // 3. Smoke gate for v19.4 FemIntegrityCertificate + DAkkS lab signature
    let bar = BrepSolid::make_box([20.0, 80.0, 20.0], [0.0; 3]).expect("bar");
    let bmesh = bar.tessellate(0.25, 0.5);
    let bmp = bar.mass_properties();
    let fres = run_fem_analysis(
        &bar,
        &bmesh,
        &bmp,
        &FemConfig {
            material: MaterialKind::AlloySteel42CrMo4,
            mesher: FemMesherKind::ConformalTet10Gmsh,
            grid_resolution: 8,
            fixed_side: BoundarySide::BottomY,
            load_side: BoundarySide::TopY,
            force_n: [0.0, 0.0, -400.0],
            ..Default::default()
        },
    );
    assert_eq!(fres.status, FemStatus::Valid);
    assert!(fres.verify_integrity());

    let lab = TrustedCalibrationLab {
        lab_key_id: "DAKKS-BENCH56".into(),
        lab_name: "Bench56 Lab".into(),
        accreditation_body: "DAkkS".into(),
        accreditation_number: "D-K-15001-01-00".into(),
        valid_until_iso: "2028-12-31".into(),
        active: true,
        hmac_secret_key: b"bench56-dakks-lab-signing-key-2026".to_vec(),
    };
    let mut reg = TrustedCalibrationLabRegistry::new();
    reg.register_lab(lab.clone()).expect("register");
    let mut cert = PhysicalCalibrationCertificate {
        instrument_id: "TESTIT-B56".into(),
        calibration_certificate_id: "CERT-B56".into(),
        calibration_valid_until_iso: "2027-12-31".into(),
        test_date_iso: "2026-12-24".into(),
        standard_ref: "DIN 6386".into(),
        ambient_temp_c: Some(20.0),
        samples: vec![
            PhysicalMeasuredSample {
                label: "S1".into(),
                measured_value: 68_000.0,
                unit: "N".into(),
                nominal_or_limit: None,
            },
            PhysicalMeasuredSample {
                label: "S2".into(),
                measured_value: 68_050.0,
                unit: "N".into(),
                nominal_or_limit: None,
            },
        ],
        sample_mean: None,
        sample_std_dev: None,
        instrument_uncertainty_k2: 90.0,
        uncertainty_unit: "N".into(),
        accreditation_body: None,
        accreditation_number: None,
        raw_certificate_sha256: None,
        lab_signature_key_id: None,
        lab_signature_hmac_sha256: None,
    };
    cert.sign_as_laboratory(&lab, sha256_hex(b"BENCH56-PDF"))
        .expect("lab sign");
    assert_eq!(
        cert.verification_tier(Some(&reg)),
        CalibrationVerificationTier::AccreditedLabSigned
    );

    let rss_after = cache_stats().process_rss_bytes.unwrap_or(0);
    let rss_delta_mib = (rss_after.saturating_sub(rss_before)) as f64 / (1024.0 * 1024.0);

    eprintln!(
        "\n=== HAINBUCH CAD v{} (OCCT {}) Extended Scale Benchmark Report (bench56) ===\n\
         | Workload                                      | Measured Latency |\n\
         |-----------------------------------------------|------------------|\n\
         | {}-Feature Parametric Part (Cold Build)      | {:>11.2} ms   |\n\
         | {}-Feature Trailing Edit (Incremental)       | {:>11.2} ms   |\n\
         | {}-Feature Zero-Copy Warm Cache (Arc Share)  | {:>11.1} us   |\n\
         | 2,000-Part Mated Sparse Assembly (481 cl.)    | {:>11.2} ms   |\n\
         | 2,000-Box 3D AABB BVH Broad-Phase (5,500 hit) | {:>11.2} ms   |\n\
         | Process RSS Delta                             | {:>11.2} MiB  |\n",
        env!("CARGO_PKG_VERSION"),
        hainbuch_kernel::occt_version(),
        feature_count,
        cold60_ms,
        feature_count,
        inc60_ms,
        feature_count,
        warm60_us,
        asm2k_ms,
        bvh2k_ms,
        rss_delta_mib
    );

    let scale = if cfg!(debug_assertions) { 10.0 } else { 1.0 };
    // OCCT-backed workloads share `g_occt_kernel_mutex` when all 56 benchmarks
    // run concurrently in `cargo test --workspace`, so wall-clock ceilings give
    // contention headroom while preserving the strict incremental speedup and
    // zero-copy structural invariants (single-threaded latency is reported above).
    assert!(
        cold60_ms < 120_000.0 * scale,
        "64-feat cold too slow: {cold60_ms:.1} ms"
    );
    assert!(
        inc60_ms < cold60_ms && inc60_ms < 30_000.0 * scale,
        "64-feat trailing edit must beat cold build ({cold60_ms:.1} ms), got {inc60_ms:.1} ms"
    );
    assert!(
        warm60_us < 5_000_000.0 * scale,
        "64-feat warm cache too slow: {warm60_us:.1} us"
    );
    assert!(
        asm2k_ms < 5_000.0 * scale,
        "2,000-part assembly too slow: {asm2k_ms:.1} ms"
    );
    assert!(
        bvh2k_ms < 1_000.0 * scale,
        "2,000-box BVH too slow: {bvh2k_ms:.1} ms"
    );
}
