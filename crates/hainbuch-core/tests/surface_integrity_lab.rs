//! Cycle 18 Manual Surface Integrity & Real B-Rep Seam Continuity Verification Suite.
//!
//! Covers:
//! 1. Positive & negative G0 / G1 / G2 seam continuity measurement (`SurfaceSeamContinuityReport`)
//!    on planar and curved cylindrical B-Rep support faces.
//! 2. Strict fail-closed rejection when `qualified_seam_count == 0` (no silent C0 free fallback),
//!    including upstream parametric resize drifting a bound patch off its support face.
//! 3. Trimmed B-Rep support-face qualification (`BRepClass_FaceClassifier` + tight 3D vertex tol +
//!    interior chord/hole/oblique checks).
//! 4. Exact `f64` B-Rep geometry extraction (`face_outer_boundary_points_f64`,
//!    `ordered_edge_chain_points_f64`, visual-only `sample_face_curvature_comb_f64`).
//! 5. Parametric manual `SurfaceProfileRef` / `SurfaceGuideRef` resolution across `FillPatch`,
//!    `RuledSurface`, `BoundaryPatchG2`, `GuideLoft`, `SurfaceExtend` (zero silent face-1 default),
//!    DAG dependencies, orientation flip, TNP persistence, Cycle-2 missing-key fail-closed rule,
//!    and strict TNP repair preserving `support_face_signature`.
//! 6. `surfacing.rs` hardening (fail-closed inner-radius collapse, cone normal wall thickness,
//!    knit validation).
//! 7. Backward-compatible legacy `.hcad` JSON deserialization (`FreeC0Plate` / `SupportedG1Tangent`,
//!    never falsely G2).

use hainbuch_core::surfacing::{
    cone_normal_wall_thickness_mm, knit_surface_patches, loft_surface_sheet,
    MIN_LOFT_INNER_RADIUS_MM,
};
use hainbuch_core::tnp::{TnpFaceKey, TnpRole};
use hainbuch_core::{
    BasePlane, BoundaryPatchMode, DependencyGraph, DiagCode, EdgeSignature, FaceSignature,
    FeatureKind, PartDocument, PlaneRef, SeamContinuityLevel, SeamContinuityTolerances, Sketch3D,
    SurfaceGuideRef, SurfaceProfileRef,
};
use hainbuch_kernel::{BrepSolid, KernelErrorCode, PlaneFrame, SurfaceKind};
use hainbuch_sketch::Sketch2D;

fn add_closed_polygon(sk: &mut Sketch2D, pts: &[[f64; 2]]) {
    let mut pids = Vec::with_capacity(pts.len());
    for &[x, y] in pts {
        pids.push(sk.add_point(x, y, false));
    }
    for i in 0..pids.len() {
        sk.add_line(pids[i], pids[(i + 1) % pids.len()], false);
    }
}

#[test]
fn seam_continuity_positive_g1_g2_and_free_c0_honesty() {
    let tols = SeamContinuityTolerances::default();

    // 1. Planar support face (box top face y = 20):
    //    (a) SupportedG1Tangent with gentle interior dome -> G1 achieved, curvature_diff = None (not requested)
    let bx = BrepSolid::make_box([40.0, 20.0, 40.0], [0.0, 0.0, 0.0]).expect("box 40x20x40");
    let top_fid = bx
        .tessellate(0.25, 0.25)
        .faces
        .iter()
        .find(|f| f.is_planar && f.normal[1] > 0.99)
        .expect("top planar face")
        .id;
    let planar_boundary = [
        [8.0, 20.0, 8.0],
        [32.0, 20.0, 8.0],
        [32.0, 20.0, 32.0],
        [8.0, 20.0, 32.0],
    ];
    let (g1_planar_solid, g1_planar_rep) = bx
        .make_supported_boundary_patch_with_report(
            top_fid,
            &planar_boundary,
            &[[20.0, 22.0, 20.0]],
            2.0,
            SeamContinuityLevel::G1Tangent,
            tols,
        )
        .expect("planar G1 boundary patch");
    assert!(g1_planar_solid.validate_geometry_report().is_valid);
    assert!(g1_planar_rep.meets_requested);
    assert_eq!(
        g1_planar_rep.requested_continuity,
        SeamContinuityLevel::G1Tangent
    );
    assert_eq!(
        g1_planar_rep.achieved_continuity,
        SeamContinuityLevel::G1Tangent
    );
    assert_eq!(g1_planar_rep.qualified_seam_count, 4);
    assert_eq!(g1_planar_rep.total_boundary_edge_count, 4);
    assert_eq!(g1_planar_rep.sample_count_per_seam, 21);
    assert!(g1_planar_rep.max_position_gap_mm <= tols.pos_tol_mm);
    assert!(g1_planar_rep.max_normal_angle_deg.expect("G1 normal angle") <= tols.angle_tol_deg);
    assert!(
        g1_planar_rep.max_curvature_diff_inv_mm.is_none(),
        "max_curvature_diff_inv_mm must be None when G2 was NOT requested"
    );
    assert!(
        g1_planar_rep.sampling_caveat.contains("Stichprobe")
            && g1_planar_rep.sampling_caveat.contains("21"),
        "honest discrete-sampling caveat required: {}",
        g1_planar_rep.sampling_caveat
    );

    //    (b) SupportedG2Curvature on planar support face (flat G2 patch matching zero curvature)
    let (g2_planar_solid, g2_planar_rep) = bx
        .make_supported_boundary_patch_with_report(
            top_fid,
            &planar_boundary,
            &[],
            2.0,
            SeamContinuityLevel::G2Curvature,
            tols,
        )
        .expect("planar G2 boundary patch");
    assert!(g2_planar_solid.validate_geometry_report().is_valid);
    assert!(g2_planar_rep.meets_requested);
    assert_eq!(
        g2_planar_rep.achieved_continuity,
        SeamContinuityLevel::G2Curvature
    );
    let g2_curv = g2_planar_rep
        .max_curvature_diff_inv_mm
        .expect("G2 curvature diff populated when G2 requested & verified");
    assert!(g2_curv <= tols.curvature_tol_inv_mm);
    assert!(g2_planar_rep
        .seam_edges
        .iter()
        .all(|e| e.qualified_on_support
            && !e.curvature_unverified
            && e.valid_curvature_samples == 21));

    //    (b2) SupportedG2Curvature with real interior dome deformation ([20, 20.35, 20]) on planar support:
    //         exercises genuine OCCT GeomAbs_G2 BSpline deformation (not flat direct face) AND verifies
    //         that BRepLProp_SLProps curvature measurement works on deformed G2 patches!
    let (g2_dome_opt, g2_dome_rep) = bx
        .build_supported_boundary_patch_verified(
            top_fid,
            &planar_boundary,
            &[[20.0, 20.35, 20.0]],
            2.0,
            SeamContinuityLevel::G2Curvature,
            tols,
        )
        .expect("planar deformed G2 dome verification");
    println!(
        "NACHHER_PLANAR_G2_DOME: meets={} achieved={:?} pos_gap={:.6}mm angle={:.4}deg curv_diff={:?}/mm",
        g2_dome_rep.meets_requested,
        g2_dome_rep.achieved_continuity,
        g2_dome_rep.max_position_gap_mm,
        g2_dome_rep.max_normal_angle_deg.unwrap_or(-1.0),
        g2_dome_rep.max_curvature_diff_inv_mm
    );
    assert_eq!(
        g2_dome_rep.requested_continuity,
        SeamContinuityLevel::G2Curvature
    );
    assert_eq!(g2_dome_rep.qualified_seam_count, 4);
    assert!(
        g2_dome_rep.max_curvature_diff_inv_mm.is_some(),
        "deformed G2 patch must yield verified curvature difference"
    );
    if g2_dome_rep.meets_requested {
        let dome_solid = g2_dome_opt.expect("solid present when meets_requested=true");
        assert!(dome_solid.validate_geometry_report().is_valid);
        assert_eq!(
            g2_dome_rep.achieved_continuity,
            SeamContinuityLevel::G2Curvature
        );
    } else {
        assert!(
            g2_dome_opt.is_none(),
            "fail-closed invariant: solid must be None when meets_requested=false"
        );
    }

    //    (c) Negative G2 proof: steep dome on planar face with ultra-tight G2 curvature tol fails closed!
    let tight_g2 = SeamContinuityTolerances {
        pos_tol_mm: 0.02,
        angle_tol_deg: 1.0,
        curvature_tol_inv_mm: 1e-4,
        samples_per_edge: 21,
    };
    let (rejected_g2_solid, rejected_g2_rep) = bx
        .build_supported_boundary_patch_verified(
            top_fid,
            &planar_boundary,
            &[[20.0, 28.0, 20.0]],
            2.0,
            SeamContinuityLevel::G2Curvature,
            tight_g2,
        )
        .expect("verified builder returns structured report on G2 shortfall");
    assert!(
        rejected_g2_solid.is_none(),
        "G2 shortfall must fail closed (None solid)"
    );
    assert!(!rejected_g2_rep.meets_requested);
    assert_eq!(
        rejected_g2_rep.requested_continuity,
        SeamContinuityLevel::G2Curvature
    );
    assert!(
        rejected_g2_rep.achieved_continuity < SeamContinuityLevel::G2Curvature,
        "cannot claim G2 when curvature diff {:?} > tol {}",
        rejected_g2_rep.max_curvature_diff_inv_mm,
        tight_g2.curvature_tol_inv_mm
    );
    assert!(rejected_g2_rep.diagnostic.is_some());

    // 2. Curved R = 30 mm cylindrical support face -> positive G1 & positive G2
    let r_cyl = 30.0_f64;
    let cyl = BrepSolid::make_cylinder(r_cyl, 60.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0])
        .expect("R=30 cylinder");
    let cyl_fid = cyl
        .tessellate(0.25, 0.25)
        .faces
        .iter()
        .find(|f| f.surface_type == SurfaceKind::Cylinder)
        .expect("cylindrical face")
        .id;
    let th = 20.0_f64.to_radians();
    let cyl_boundary = [
        [r_cyl * (-th).cos(), 15.0, r_cyl * (-th).sin()],
        [r_cyl * th.cos(), 15.0, r_cyl * th.sin()],
        [r_cyl * th.cos(), 45.0, r_cyl * th.sin()],
        [r_cyl * (-th).cos(), 45.0, r_cyl * (-th).sin()],
    ];
    let (g1_cyl_solid, g1_cyl_rep) = cyl
        .make_supported_boundary_patch_with_report(
            cyl_fid,
            &cyl_boundary,
            &[[33.5, 30.0, 0.0]],
            2.0,
            SeamContinuityLevel::G1Tangent,
            tols,
        )
        .expect("curved cylinder G1 patch");
    assert!(g1_cyl_solid.validate_geometry_report().is_valid);
    assert!(g1_cyl_rep.meets_requested);
    assert_eq!(
        g1_cyl_rep.achieved_continuity,
        SeamContinuityLevel::G1Tangent
    );
    assert_eq!(g1_cyl_rep.qualified_seam_count, 4);
    println!(
        "NACHHER_CYL_G1: seams={}/{} pos_gap={:.6}mm angle={:.4}deg",
        g1_cyl_rep.qualified_seam_count,
        g1_cyl_rep.total_boundary_edge_count,
        g1_cyl_rep.max_position_gap_mm,
        g1_cyl_rep.max_normal_angle_deg.unwrap_or(-1.0)
    );

    // G2 on curved cylinder matching cylinder curvature (no conflicting sharp bulge)
    let (g2_cyl_solid, g2_cyl_rep) = cyl
        .make_supported_boundary_patch_with_report(
            cyl_fid,
            &cyl_boundary,
            &[],
            2.0,
            SeamContinuityLevel::G2Curvature,
            tols,
        )
        .expect("curved cylinder G2 patch");
    assert!(g2_cyl_solid.validate_geometry_report().is_valid);
    assert!(g2_cyl_rep.meets_requested);
    assert_eq!(
        g2_cyl_rep.achieved_continuity,
        SeamContinuityLevel::G2Curvature
    );
    println!(
        "NACHHER_CYL_G2: seams={}/{} pos_gap={:.6}mm angle={:.4}deg curv_diff={:.6}/mm",
        g2_cyl_rep.qualified_seam_count,
        g2_cyl_rep.total_boundary_edge_count,
        g2_cyl_rep.max_position_gap_mm,
        g2_cyl_rep.max_normal_angle_deg.unwrap_or(-1.0),
        g2_cyl_rep.max_curvature_diff_inv_mm.unwrap_or(-1.0)
    );

    // 3. Explicit FreeC0Plate honesty: requested = G0Position, achieved = G0Position, NEVER G2!
    let (free_solid, free_rep) = BrepSolid::make_free_c0_boundary_patch_with_report(
        &[
            [-30.0, 0.0, -20.0],
            [30.0, 0.0, -20.0],
            [30.0, 0.0, 20.0],
            [-30.0, 0.0, 20.0],
        ],
        &[[0.0, 10.0, 0.0]],
        3.0,
        tols,
    )
    .expect("explicit FreeC0Plate");
    assert!(free_solid.validate_geometry_report().is_valid);
    assert!(free_rep.meets_requested);
    assert_eq!(
        free_rep.requested_continuity,
        SeamContinuityLevel::G0Position
    );
    assert_eq!(
        free_rep.achieved_continuity,
        SeamContinuityLevel::G0Position
    );
    assert_eq!(free_rep.qualified_seam_count, 0);
    assert!(free_rep.max_normal_angle_deg.is_none());
    assert!(free_rep.max_curvature_diff_inv_mm.is_none());
}

#[test]
fn trimmed_support_qualification_rejects_far_overhang_hover_hole_and_oblique_chord() {
    let tols = SeamContinuityTolerances::default();

    // 1. Far boundary (0 qualified seams) -> MUST FAIL CLOSED (no silent free fallback!)
    let cyl = BrepSolid::make_cylinder(30.0, 60.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0])
        .expect("R=30 cylinder");
    let cyl_fid = cyl
        .tessellate(0.25, 0.25)
        .faces
        .iter()
        .find(|f| f.surface_type == SurfaceKind::Cylinder)
        .expect("cyl face")
        .id;
    let far_boundary = [
        [80.0, 10.0, -15.0],
        [110.0, 10.0, -15.0],
        [110.0, 40.0, 15.0],
        [80.0, 40.0, 15.0],
    ];
    let far_err = cyl
        .make_g1_boundary_patch_on_face(cyl_fid, &far_boundary, &[[95.0, 25.0, 8.0]], 2.0)
        .err()
        .expect("0 qualified seams must fail closed");
    assert_eq!(far_err.code, KernelErrorCode::OperationFailed);
    let (far_solid, far_rep) = cyl
        .build_supported_boundary_patch_verified(
            cyl_fid,
            &far_boundary,
            &[[95.0, 25.0, 8.0]],
            2.0,
            SeamContinuityLevel::G1Tangent,
            tols,
        )
        .expect("structured fail-closed report");
    assert!(far_solid.is_none());
    assert!(!far_rep.meets_requested);
    assert_eq!(far_rep.qualified_seam_count, 0);
    assert_eq!(far_rep.achieved_continuity, SeamContinuityLevel::None);
    assert!(far_rep.diagnostic.is_some());

    // 2. Planar box top face [0..40]x[0..40] at y=20:
    let bx = BrepSolid::make_box([40.0, 20.0, 40.0], [0.0, 0.0, 0.0]).expect("box");
    let top_fid = bx
        .tessellate(0.25, 0.25)
        .faces
        .iter()
        .find(|f| f.is_planar && f.normal[1] > 0.99)
        .expect("top face")
        .id;

    //    (a) Boundary hovering 1.2 mm above top face -> 0 qualified seams (no silent 1.5 mm snap!)
    let hover_boundary = [
        [10.0, 21.2, 10.0],
        [30.0, 21.2, 10.0],
        [30.0, 21.2, 30.0],
        [10.0, 21.2, 30.0],
    ];
    let (hover_solid, hover_rep) = bx
        .build_supported_boundary_patch_verified(
            top_fid,
            &hover_boundary,
            &[[20.0, 25.0, 20.0]],
            2.0,
            SeamContinuityLevel::G1Tangent,
            tols,
        )
        .expect("hover report");
    assert!(hover_solid.is_none());
    assert_eq!(hover_rep.qualified_seam_count, 0);
    assert!(!hover_rep.meets_requested);

    //    (b) Boundary completely outside trimmed face on infinite y=20 plane -> 0 qualified seams!
    let outside_plane_boundary = [
        [45.0, 20.0, 10.0],
        [65.0, 20.0, 10.0],
        [65.0, 20.0, 30.0],
        [45.0, 20.0, 30.0],
    ];
    let (out_solid, out_rep) = bx
        .build_supported_boundary_patch_verified(
            top_fid,
            &outside_plane_boundary,
            &[],
            2.0,
            SeamContinuityLevel::G1Tangent,
            tols,
        )
        .expect("outside plane report");
    assert!(out_solid.is_none());
    assert_eq!(out_rep.qualified_seam_count, 0);
    assert!(out_rep.seam_edges.iter().all(|e| !e.qualified_on_support
        && e.diagnostic
            .as_deref()
            .is_some_and(|d| d.contains("TopAbs_OUT"))));

    //    (c) Overhanging boundary sticking 3 mm past x=40: edges 0, 1, 2 touch outside -> ONLY edge 3 qualifies!
    let overhang_boundary = [
        [34.0, 20.0, 10.0],
        [43.0, 20.0, 10.0],
        [43.0, 20.0, 30.0],
        [34.0, 20.0, 30.0],
    ];
    let (_, overhang_rep) = bx
        .build_supported_boundary_patch_verified(
            top_fid,
            &overhang_boundary,
            &[],
            2.0,
            SeamContinuityLevel::G1Tangent,
            tols,
        )
        .expect("overhang report");
    assert_eq!(
        overhang_rep.qualified_seam_count, 1,
        "only the interior edge at x=34 may qualify; overhanging edges must be disqualified: {:?}",
        overhang_rep.seam_edges
    );
    assert!(!overhang_rep.seam_edges[0].qualified_on_support);
    assert!(!overhang_rep.seam_edges[1].qualified_on_support);
    assert!(!overhang_rep.seam_edges[2].qualified_on_support);
    assert!(overhang_rep.seam_edges[3].qualified_on_support);

    // 3. Perforated top face (center hole R=8 at x=20, z=20): edge crossing straight over hole
    //    has endpoints IN face, midpoint OVER hole -> must be disqualified by BRepClass_FaceClassifier!
    let hole = BrepSolid::make_cylinder(8.0, 30.0, [20.0, -5.0, 20.0], [0.0, 1.0, 0.0])
        .expect("hole cylinder");
    let perforated = bx.cut(&hole).expect("perforated box");
    let perf_top_fid = perforated
        .tessellate(0.25, 0.25)
        .faces
        .iter()
        .find(|f| f.is_planar && f.normal[1] > 0.99)
        .expect("perforated top face")
        .id;
    let hole_bridge_boundary = [
        [5.0, 20.0, 20.0],  // IN face
        [35.0, 20.0, 20.0], // IN face, but midpoint (20,20,20) is IN THE HOLE (TopAbs_OUT)!
        [35.0, 20.0, 36.0], // IN face
        [5.0, 20.0, 36.0],  // IN face
    ];
    let (_, hole_rep) = perforated
        .build_supported_boundary_patch_verified(
            perf_top_fid,
            &hole_bridge_boundary,
            &[],
            2.0,
            SeamContinuityLevel::G1Tangent,
            tols,
        )
        .expect("hole bridge report");
    assert!(
        !hole_rep.seam_edges[0].qualified_on_support,
        "edge crossing over trimmed cutout hole must be disqualified: {:?}",
        hole_rep.seam_edges[0]
    );
    assert!(hole_rep.seam_edges[0]
        .diagnostic
        .as_deref()
        .is_some_and(|d| d.contains("TopAbs_OUT")));

    // 4. Wide chord cutting through cylinder interior (-70 deg to +70 deg) -> chord rejected!
    let wide = 70.0_f64.to_radians();
    let wide_chord_boundary = [
        [30.0 * (-wide).cos(), 15.0, 30.0 * (-wide).sin()],
        [30.0 * wide.cos(), 15.0, 30.0 * wide.sin()],
        [30.0 * wide.cos(), 45.0, 30.0 * wide.sin()],
        [30.0 * (-wide).cos(), 45.0, 30.0 * (-wide).sin()],
    ];
    let (_, wide_rep) = cyl
        .build_supported_boundary_patch_verified(
            cyl_fid,
            &wide_chord_boundary,
            &[],
            2.0,
            SeamContinuityLevel::G1Tangent,
            tols,
        )
        .expect("wide chord report");
    assert!(
        !wide_rep.seam_edges[0].qualified_on_support
            && !wide_rep.seam_edges[2].qualified_on_support,
        "wide 140-deg chords cutting across cylinder must be disqualified by sagitta guard: {:?}",
        wide_rep.seam_edges
    );
}

#[test]
fn f64_face_outer_boundary_ordered_edge_chain_and_visual_curvature_comb() {
    // 1. Asymmetric off-center box -> face_outer_boundary_points_f64 exact f64 coordinates
    let bx = BrepSolid::make_box([37.5, 19.25, 23.75], [11.25, 4.5, -7.0]).expect("asym box");
    let mesh = bx.tessellate(0.2, 0.2);
    let top_fid = mesh
        .faces
        .iter()
        .find(|f| f.is_planar && f.normal[1] > 0.99)
        .expect("top face")
        .id;
    let outer = bx
        .face_outer_boundary_points_f64(top_fid, 0.05)
        .expect("top outer loop f64");
    assert_eq!(outer.len(), 4);
    for p in &outer {
        assert!((p[1] - 23.75).abs() < 1e-6, "exact y = 4.5 + 19.25 = 23.75");
        assert!(p[0] >= 11.25 - 1e-6 && p[0] <= 48.75 + 1e-6);
        assert!(p[2] >= -7.0 - 1e-6 && p[2] <= 16.75 + 1e-6);
    }
    assert!(bx.face_outer_boundary_points_f64(0, 0.05).is_err());
    assert!(bx.face_outer_boundary_points_f64(999, 0.05).is_err());
    assert!(bx.face_outer_boundary_points_f64(top_fid, 0.0).is_err());

    // 2. Cylindrical cap face -> exact f64 circle loop
    let cyl = BrepSolid::make_cylinder(25.0, 40.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0])
        .expect("R=25 cylinder");
    let cyl_mesh = cyl.tessellate(0.25, 0.25);
    let cap_fid = cyl_mesh
        .faces
        .iter()
        .find(|f| f.is_planar && f.normal[1] > 0.99)
        .expect("top cap")
        .id;
    let cyl_side_fid = cyl_mesh
        .faces
        .iter()
        .find(|f| f.surface_type == SurfaceKind::Cylinder)
        .expect("cyl side")
        .id;
    let cap_loop = cyl
        .face_outer_boundary_points_f64(cap_fid, 0.05)
        .expect("circular cap outer boundary");
    assert!(cap_loop.len() >= 16);
    for p in &cap_loop {
        let r = p[0].hypot(p[2]);
        assert!((r - 25.0).abs() < 1e-6, "exact radius R=25, got {r}");
        assert!((p[1] - 40.0).abs() < 1e-6, "exact y=40, got {}", p[1]);
    }

    // 3. ordered_edge_chain_points_f64: collect all 4 edges of the box top face (y = 23.75)
    let top_edges: Vec<u32> = mesh
        .edges
        .iter()
        .filter(|e| (e.midpoint[1] as f64 - 23.75).abs() < 0.05)
        .map(|e| e.id)
        .collect();
    assert_eq!(top_edges.len(), 4);
    // Scramble edge order -> must still chain uniquely head-to-tail into 4-point closed loop!
    let scrambled = [top_edges[2], top_edges[0], top_edges[3], top_edges[1]];
    let chained_closed = bx
        .ordered_edge_chain_points_f64(&scrambled, true, 0.05)
        .expect("scrambled 4-edge closed chain");
    assert_eq!(chained_closed.len(), 4);

    // Open 2-edge chain: pick 2 adjacent top edges (sharing a corner)
    let mut adj_pair = None;
    'outer_pair: for i in 0..top_edges.len() {
        for j in (i + 1)..top_edges.len() {
            if bx
                .ordered_edge_chain_points_f64(&[top_edges[i], top_edges[j]], false, 0.05)
                .is_ok()
            {
                adj_pair = Some([top_edges[i], top_edges[j]]);
                break 'outer_pair;
            }
        }
    }
    let pair = adj_pair.expect("adjacent pair on top face");
    let open_pts = bx
        .ordered_edge_chain_points_f64(&pair, false, 0.05)
        .expect("open 2-edge chain allowed when require_closed=false");
    assert_eq!(open_pts.len(), 3);
    assert!(
        bx.ordered_edge_chain_points_f64(&pair, true, 0.05).is_err(),
        "open 2-edge chain MUST fail closed when require_closed=true"
    );

    // Disconnected opposite edges (gap > tol_mm) -> FAIL CLOSED
    let mut opp_pair = None;
    'opp: for i in 0..top_edges.len() {
        for j in (i + 1)..top_edges.len() {
            if bx
                .ordered_edge_chain_points_f64(&[top_edges[i], top_edges[j]], false, 0.05)
                .is_err()
            {
                opp_pair = Some([top_edges[i], top_edges[j]]);
                break 'opp;
            }
        }
    }
    let opp = opp_pair.expect("opposite disconnected edges on box top");
    assert!(bx.ordered_edge_chain_points_f64(&opp, false, 0.05).is_err());

    // Branched T-junction (3 edges meeting at 1 box corner -> degree 3) -> FAIL CLOSED
    let vertical_edge = mesh
        .edges
        .iter()
        .find(|e| {
            let y = e.midpoint[1] as f64;
            y > 6.0 && y < 22.0
        })
        .expect("vertical edge")
        .id;
    let mut corner_triple = None;
    'triple: for i in 0..top_edges.len() {
        for j in (i + 1)..top_edges.len() {
            // Find the two top edges sharing the top vertex of `vertical_edge`
            let mut touches = 0;
            for &te in &[top_edges[i], top_edges[j]] {
                if bx
                    .ordered_edge_chain_points_f64(&[vertical_edge, te], false, 0.05)
                    .is_ok()
                {
                    touches += 1;
                }
            }
            if touches == 2 {
                corner_triple = Some([top_edges[i], top_edges[j], vertical_edge]);
                break 'triple;
            }
        }
    }
    let triple = corner_triple.expect("3 edges meeting at a box corner");
    let branch_err = bx
        .ordered_edge_chain_points_f64(&triple, false, 0.05)
        .expect_err("degree-3 branched corner must fail closed");
    assert!(
        branch_err.message.contains("verzweigt") || branch_err.message.contains("Knotengrad"),
        "expected branching diagnostic, got: {}",
        branch_err.message
    );

    // Duplicate & out-of-range edge IDs -> FAIL CLOSED
    assert!(bx
        .ordered_edge_chain_points_f64(&[top_edges[0], top_edges[0]], false, 0.05)
        .is_err());
    assert!(bx
        .ordered_edge_chain_points_f64(&[999], false, 0.05)
        .is_err());
    assert!(bx.ordered_edge_chain_points_f64(&[], false, 0.05).is_err());

    // 4. Visual-only curvature comb diagnostic on R=25 cylinder (H = +/- 1/(2*25) = +/- 0.02 /mm, K = 0)
    let comb = cyl
        .sample_face_curvature_comb_f64(cyl_side_fid, 6, 4)
        .expect("visual curvature comb");
    assert!(!comb.samples.is_empty());
    assert!(comb.disclaimer.contains("visuelle Diagnose"));
    for s in &comb.samples {
        assert!(
            (s.mean_curvature_inv_mm.abs() - 0.02).abs() < 1e-4,
            "cylinder R=25 |H| = 0.02 /mm, got {}",
            s.mean_curvature_inv_mm
        );
        assert!(
            s.gaussian_curvature_inv_mm2.abs() < 1e-5,
            "cylinder K = 0, got {}",
            s.gaussian_curvature_inv_mm2
        );
    }
}

#[test]
fn upstream_edit_drifting_boundary_off_support_fails_closed_preserving_base_solid() {
    let mut doc = PartDocument::empty("Upstream_Drift_FailClosed");
    let mut sk = Sketch2D::new();
    sk.add_circle(0.0, 0.0, 30.0, false);
    let sk_id = doc.push_feature(
        "CylSketch",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    doc.push_feature(
        "CylBoss",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_id,
            depth_mm: 60.0,
            symmetric: false,
            reverse: false,
        },
    );
    let base_out = doc.rebuild(0.25);
    assert!(!base_out.has_errors());
    let cyl_face = base_out
        .mesh
        .faces
        .iter()
        .find(|f| f.surface_type == SurfaceKind::Cylinder)
        .expect("cylindrical face");
    let cyl_fid = cyl_face.id;
    let cyl_sig = FaceSignature::from(cyl_face);
    let base_vol_r30 = base_out.mass_props.volume_mm3;

    let th = 20.0_f64.to_radians();
    let cyl_boundary = vec![
        [30.0 * (-th).cos(), 15.0, 30.0 * (-th).sin()],
        [30.0 * th.cos(), 15.0, 30.0 * th.sin()],
        [30.0 * th.cos(), 45.0, 30.0 * th.sin()],
        [30.0 * (-th).cos(), 45.0, 30.0 * (-th).sin()],
    ];
    let patch_id = doc.push_feature(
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
    doc.auto_bind_tnp_for_feature(patch_id, &base_out.tnp_registry);
    assert_eq!(doc.tnp_face_refs.get(&patch_id).map(Vec::len), Some(1));

    // Rebuild 1 (R=30): positive G1 pass!
    let out1 = doc.rebuild(0.25);
    assert!(!out1.has_errors(), "errors: {:?}", out1.diagnostics);
    let rep1 = out1
        .surface_continuity_reports
        .get(&patch_id)
        .expect("continuity report present");
    assert!(rep1.meets_requested);
    assert_eq!(rep1.achieved_continuity, SeamContinuityLevel::G1Tangent);
    assert_eq!(rep1.qualified_seam_count, 4);
    assert!(out1.mass_props.volume_mm3 > base_vol_r30 + 500.0);

    // Upstream edit: shrink cylinder radius from 30 mm to 15 mm while support face remains TNP-bound!
    let sk_node = doc
        .features
        .iter_mut()
        .find(|f| f.id == sk_id)
        .expect("sketch feature");
    if let FeatureKind::Sketch { sketch, .. } = &mut sk_node.kind {
        let mut shrunk = Sketch2D::new();
        shrunk.add_circle(0.0, 0.0, 15.0, false);
        *sketch = shrunk;
    }

    // Rebuild 2 (R=15): 0 edges qualify -> MUST FAIL CLOSED, no silent free fill, base cylinder intact!
    let out2 = doc.rebuild(0.25);
    assert!(
        out2.has_errors(),
        "drifted patch with 0 qualified edges MUST fail closed!"
    );
    let rep2 = out2
        .surface_continuity_reports
        .get(&patch_id)
        .expect("failed continuity report must still be surfaced for UI/diagnostics");
    assert!(!rep2.meets_requested);
    assert_eq!(rep2.qualified_seam_count, 0);
    assert_eq!(rep2.achieved_continuity, SeamContinuityLevel::None);
    assert!(rep2.diagnostic.is_some());
    let expected_r15_vol = std::f64::consts::PI * 15.0 * 15.0 * 60.0;
    assert!(
        (out2.mass_props.volume_mm3 - expected_r15_vol).abs() < 20.0,
        "base R=15 cylinder volume {:.1} must stay untouched on fail-closed patch rejection (got {:.1})",
        expected_r15_vol,
        out2.mass_props.volume_mm3
    );
}

#[test]
fn manual_asymmetric_sketch_face_edge_guide_loft_flip_dag_and_tnp_fail_closed() {
    // 1. Asymmetric 2D sketches + curved 3D Sketch3D -> RuledSurface & GuideLoft + DAG links
    let mut doc = PartDocument::empty("Manual_Asym_Surfacing");
    let mut sk_a = Sketch2D::new();
    // Off-center asymmetric trapezoid on Top plane (Y = 0)
    add_closed_polygon(
        &mut sk_a,
        &[[10.0, 5.0], [52.0, 8.0], [45.0, 34.0], [14.0, 29.0]],
    );
    let sk_a_id = doc.push_feature(
        "AsymProfileA",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk_a,
        },
    );

    let mut sk_b = Sketch2D::new();
    // Shifted asymmetric pentagon on Top plane offset Y = 40
    add_closed_polygon(
        &mut sk_b,
        &[
            [18.0, 10.0],
            [42.0, 12.0],
            [48.0, 24.0],
            [31.0, 33.0],
            [15.0, 25.0],
        ],
    );
    let sk_b_id = doc.push_feature(
        "AsymProfileB",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 40.0),
            plane_feature_id: None,
            sketch: sk_b,
        },
    );

    let mut guide_s3d = Sketch3D::new();
    guide_s3d
        .add_spline(
            &[[30.0, 0.0, -18.0], [42.0, 20.0, -24.0], [32.0, 40.0, -20.0]],
            false,
            false,
        )
        .expect("3D guide spline");
    let guide_id = doc.push_feature("GuideRail3D", FeatureKind::Sketch3D { sketch: guide_s3d });

    let ruled_id = doc.push_feature(
        "AsymRuled",
        FeatureKind::RuledSurface {
            loop_a_3d: Vec::new(),
            loop_b_3d: Vec::new(),
            profile_a_ref: Some(SurfaceProfileRef::SketchProfile {
                sketch_id: sk_a_id,
                profile_index: 0,
                flip_orientation: false,
            }),
            profile_b_ref: Some(SurfaceProfileRef::SketchProfile {
                sketch_id: sk_b_id,
                profile_index: 0,
                flip_orientation: true, // exercise orientation flip!
            }),
            thickness_mm: 0.0,
        },
    );

    let dag = DependencyGraph::build(&doc.features);
    assert!(dag.parents_of(ruled_id).contains(&sk_a_id));
    assert!(dag.parents_of(ruled_id).contains(&sk_b_id));
    assert!(dag.affected_downstream(&[sk_a_id]).contains(&ruled_id));

    let ruled_out = doc.rebuild(0.25);
    assert!(
        !ruled_out.has_errors(),
        "errors: {:?}",
        ruled_out.diagnostics
    );
    let ruled_solid = ruled_out.solid.expect("valid ruled solid");
    assert!(ruled_solid.validate_geometry_report().is_valid);
    // Verify real off-center asymmetric bbox (X strictly in [9..53], NEVER hardcoded [-25..25]!)
    assert!(ruled_out.mass_props.bbox_min[0] >= 9.5 && ruled_out.mass_props.bbox_min[0] <= 10.5);
    assert!(ruled_out.mass_props.bbox_max[0] >= 51.5 && ruled_out.mass_props.bbox_max[0] <= 52.5);
    assert!((ruled_out.mass_props.bbox_max[1] - 40.0).abs() < 0.2);

    // GuideLoft using the exact same asymmetric sketches + 3D guide spline
    let mut gdoc = PartDocument::empty("Manual_Asym_GuideLoft");
    let mut gsk_a = Sketch2D::new();
    add_closed_polygon(
        &mut gsk_a,
        &[[10.0, 5.0], [44.0, 7.0], [40.0, 29.0], [13.0, 26.0]],
    );
    let gsk_a_id = gdoc.push_feature(
        "StartSk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: gsk_a,
        },
    );
    let mut gsk_b = Sketch2D::new();
    add_closed_polygon(
        &mut gsk_b,
        &[[16.0, 10.0], [38.0, 11.0], [35.0, 24.0], [18.0, 22.0]],
    );
    let gsk_b_id = gdoc.push_feature(
        "EndSk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: gsk_b,
        },
    );
    let mut grail = Sketch3D::new();
    grail
        .add_spline(
            &[[27.0, 0.0, -17.0], [41.0, 28.0, -15.0], [27.0, 56.0, -17.0]],
            false,
            false,
        )
        .expect("guide spline");
    let grail_id = gdoc.push_feature("Rail3D", FeatureKind::Sketch3D { sketch: grail });
    let gloft_id = gdoc.push_feature(
        "ManualGuideLoft",
        FeatureKind::GuideLoft {
            start_loop_3d: Vec::new(),
            end_loop_3d: Vec::new(),
            guide_curve_3d: Vec::new(),
            start_profile_ref: Some(SurfaceProfileRef::SketchProfile {
                sketch_id: gsk_a_id,
                profile_index: 0,
                flip_orientation: false,
            }),
            end_profile_ref: Some(SurfaceProfileRef::SketchProfile {
                sketch_id: gsk_b_id,
                profile_index: 0,
                flip_orientation: true,
            }),
            guide_ref: Some(SurfaceGuideRef::SketchCurve {
                sketch_id: grail_id,
                entity_index: 0,
                flip_orientation: false,
            }),
            num_sections: 8,
            twist_deg: 15.0,
        },
    );
    let gdag = DependencyGraph::build(&gdoc.features);
    assert!(gdag.parents_of(gloft_id).contains(&gsk_a_id));
    assert!(gdag.parents_of(gloft_id).contains(&gsk_b_id));
    assert!(gdag.parents_of(gloft_id).contains(&grail_id));
    let gloft_out = gdoc.rebuild(0.3);
    assert!(
        !gloft_out.has_errors(),
        "errors: {:?}",
        gloft_out.diagnostics
    );
    assert!(
        gloft_out
            .solid
            .expect("guide loft solid")
            .validate_geometry_report()
            .is_valid
    );
    assert!(gloft_out.mass_props.volume_mm3 > 10_000.0);

    // 2. Open 2D Sketch & Open 3D Sketch as closed SurfaceProfileRef -> MUST FAIL CLOSED
    let mut open_doc = PartDocument::empty("Open_Sketch_FailClosed");
    let mut open_sk = Sketch2D::new();
    let p0 = open_sk.add_point(0.0, 0.0, false);
    let p1 = open_sk.add_point(25.0, 0.0, false);
    let p2 = open_sk.add_point(25.0, 20.0, false);
    open_sk.add_line(p0, p1, false);
    open_sk.add_line(p1, p2, false);
    let open_sk_id = open_doc.push_feature(
        "OpenSk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: open_sk,
        },
    );
    open_doc.push_feature(
        "FillFromOpen",
        FeatureKind::FillPatch {
            boundary_3d: Vec::new(),
            boundary_ref: Some(SurfaceProfileRef::SketchProfile {
                sketch_id: open_sk_id,
                profile_index: 0,
                flip_orientation: false,
            }),
            thickness_mm: 2.0,
        },
    );
    let open_out = open_doc.rebuild(0.25);
    assert!(open_out.has_errors());
    assert!(open_out.solid.is_none());
    assert!(open_out
        .diagnostics
        .iter()
        .any(|d| d.code == DiagCode::NoClosedProfiles));

    // Also test open Sketch3D referenced as closed SurfaceProfileRef (reusing guide_id from above!)
    let mut open3d_doc = PartDocument::empty("Open3D_FailClosed");
    let mut open3d = Sketch3D::new();
    open3d
        .add_spline(
            &[[0.0, 0.0, 0.0], [10.0, 10.0, 0.0], [20.0, 0.0, 5.0]],
            false,
            false,
        )
        .expect("open 3d spline");
    let open3d_id = open3d_doc.push_feature("Open3D", FeatureKind::Sketch3D { sketch: open3d });
    open3d_doc.push_feature(
        "FillFromOpen3D",
        FeatureKind::FillPatch {
            boundary_3d: Vec::new(),
            boundary_ref: Some(SurfaceProfileRef::SketchProfile {
                sketch_id: open3d_id,
                profile_index: 0,
                flip_orientation: false,
            }),
            thickness_mm: 2.0,
        },
    );
    let open3d_out = open3d_doc.rebuild(0.25);
    assert!(open3d_out.has_errors());
    assert!(open3d_out
        .diagnostics
        .iter()
        .any(|d| d.code == DiagCode::NoClosedProfiles));
    let _ = guide_id;

    // 3. SurfaceExtend with face_id == 0 and no TNP/signature -> MUST FAIL CLOSED (NEVER default to face 1!)
    let mut ext_doc = PartDocument::empty("SurfaceExtend_NoFace_FailClosed");
    let mut bsk = Sketch2D::new();
    bsk.add_rectangle(0.0, 0.0, 30.0, 30.0, false);
    let bsk_id = ext_doc.push_feature(
        "BaseSk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: bsk,
        },
    );
    ext_doc.push_feature(
        "BaseBox",
        FeatureKind::ExtrudeBoss {
            sketch_id: bsk_id,
            depth_mm: 20.0,
            symmetric: false,
            reverse: false,
        },
    );
    let base_box_out = ext_doc.rebuild(0.25);
    let base_box_vol = base_box_out.mass_props.volume_mm3;
    ext_doc.add_surface_extend("ExtendNoFace", 0, None, 10.0);
    let ext_fail_out = ext_doc.rebuild(0.25);
    assert!(ext_fail_out.has_errors());
    assert!(ext_fail_out
        .diagnostics
        .iter()
        .any(|d| d.code == DiagCode::MissingReference));
    assert!((ext_fail_out.mass_props.volume_mm3 - base_box_vol).abs() < 1e-2);

    // 4. FaceOuterLoop & EdgeChain FillPatch + Cycle-2 TNP Missing-Key Fail-Closed + Strict Repair
    let mut tnp_doc = PartDocument::empty("Surface_TNP_Integrity");
    let mut tsk = Sketch2D::new();
    tsk.add_rectangle(0.0, 0.0, 40.0, 40.0, false);
    let tsk_id = tnp_doc.push_feature(
        "TnpSk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: tsk,
        },
    );
    tnp_doc.push_feature(
        "TnpBox",
        FeatureKind::ExtrudeBoss {
            sketch_id: tsk_id,
            depth_mm: 20.0,
            symmetric: false,
            reverse: false,
        },
    );
    let pre_out = tnp_doc.rebuild(0.25);
    let top_face = pre_out
        .mesh
        .faces
        .iter()
        .find(|f| f.is_planar && f.normal[1] > 0.99)
        .expect("top face");
    let top_fid = top_face.id;
    let top_sig = FaceSignature::from(top_face);
    let top_edge_infos: Vec<_> = pre_out
        .mesh
        .edges
        .iter()
        .filter(|e| (e.midpoint[1] as f64 - 20.0).abs() < 0.05)
        .collect();
    assert_eq!(top_edge_infos.len(), 4);
    let top_eids: Vec<u32> = top_edge_infos.iter().map(|e| e.id).collect();
    let top_esigs: Vec<EdgeSignature> = top_edge_infos
        .iter()
        .map(|e| EdgeSignature::from(*e))
        .collect();

    // FillPatch from FaceOuterLoop + BoundaryPatchG2 from EdgeChain on top face
    let bp_id = tnp_doc.push_feature(
        "SupportedEdgeChainPatch",
        FeatureKind::BoundaryPatchG2 {
            boundary_3d: Vec::new(),
            boundary_ref: Some(SurfaceProfileRef::EdgeChain {
                edge_ids: top_eids,
                edge_signatures: top_esigs,
                flip_orientation: false,
            }),
            interior_guides_3d: vec![[0.0, 22.0, 0.0]],
            thickness_mm: 2.0,
            support_face_id: Some(top_fid),
            support_face_signature: Some(top_sig.clone()),
            continuity_mode: Some(BoundaryPatchMode::SupportedG1Tangent),
        },
    );
    tnp_doc.auto_bind_tnp_for_feature(bp_id, &pre_out.tnp_registry);
    assert_eq!(tnp_doc.tnp_face_refs.get(&bp_id).map(Vec::len), Some(1));
    assert_eq!(tnp_doc.tnp_edge_refs.get(&bp_id).map(Vec::len), Some(4));

    let ok_out = tnp_doc.rebuild(0.25);
    assert!(!ok_out.has_errors(), "errors: {:?}", ok_out.diagnostics);
    let ok_rep = ok_out
        .surface_continuity_reports
        .get(&bp_id)
        .expect("report for EdgeChain BoundaryPatchG2");
    assert!(ok_rep.meets_requested);
    assert_eq!(ok_rep.achieved_continuity, SeamContinuityLevel::G1Tangent);
    assert_eq!(ok_rep.qualified_seam_count, 4);

    // Cycle-2 rule: replace TNP face key with a non-existent/deleted TNP key while keeping
    // valid raw `support_face_id` & `support_face_signature` -> MUST FAIL CLOSED (ZERO fallback!)
    tnp_doc.tnp_face_refs.insert(
        bp_id,
        vec![TnpFaceKey {
            feature_id: 9999,
            role: TnpRole::CapTop,
            local_index: 99,
            split_index: 0,
        }],
    );
    let broken_out = tnp_doc.rebuild(0.25);
    assert!(
        broken_out.has_errors(),
        "deleted TNP key must fail closed even when raw face_id & FaceSignature exist"
    );
    assert!(broken_out
        .diagnostics
        .iter()
        .any(|d| d.code == DiagCode::MissingReference));

    // Strict TNP repair on BoundaryPatchG2 must preserve BOTH support_face_id AND support_face_signature!
    let (repair_msg, _bound_keys) = tnp_doc
        .repair_broken_reference_strict(bp_id, &[top_fid], &[], 0.25)
        .expect("strict TNP repair succeeds");
    assert!(repair_msg.contains("TNP-Referenz"));
    let repaired_node = tnp_doc.feature(bp_id).expect("bp feature");
    if let FeatureKind::BoundaryPatchG2 {
        support_face_id,
        support_face_signature,
        ..
    } = &repaired_node.kind
    {
        assert_eq!(*support_face_id, Some(top_fid));
        assert!(
            support_face_signature.is_some(),
            "repair_tnp_reference_strict must populate & preserve support_face_signature"
        );
    } else {
        panic!("expected BoundaryPatchG2");
    }
    let repaired_out = tnp_doc.rebuild(0.25);
    assert!(
        !repaired_out.has_errors(),
        "repaired BoundaryPatchG2 must rebuild cleanly: {:?}",
        repaired_out.diagnostics
    );

    // Also verify FillPatch from FaceOuterLoop directly on a fresh document
    let mut fol_doc = PartDocument::empty("FaceOuterLoop_FillPatch");
    let mut fsk = Sketch2D::new();
    fsk.add_rectangle(5.0, -3.0, 30.0, 20.0, false);
    let fsk_id = fol_doc.push_feature(
        "FSk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: fsk,
        },
    );
    fol_doc.push_feature(
        "FBox",
        FeatureKind::ExtrudeBoss {
            sketch_id: fsk_id,
            depth_mm: 15.0,
            symmetric: false,
            reverse: false,
        },
    );
    let fol_pre = fol_doc.rebuild(0.25);
    let fol_top = fol_pre
        .mesh
        .faces
        .iter()
        .find(|f| f.is_planar && f.normal[1] > 0.99)
        .expect("top face");
    let fp_id = fol_doc.push_feature(
        "TopCapFill",
        FeatureKind::FillPatch {
            boundary_3d: Vec::new(),
            boundary_ref: Some(SurfaceProfileRef::FaceOuterLoop {
                face_id: fol_top.id,
                face_signature: Some(FaceSignature::from(fol_top)),
                flip_orientation: false,
            }),
            thickness_mm: 3.0,
        },
    );
    fol_doc.auto_bind_tnp_for_feature(fp_id, &fol_pre.tnp_registry);
    let fol_out = fol_doc.rebuild(0.25);
    assert!(!fol_out.has_errors(), "errors: {:?}", fol_out.diagnostics);
    assert!(fol_out.mass_props.volume_mm3 > fol_pre.mass_props.volume_mm3 + 1500.0);
}

#[test]
fn surfacing_rs_hardening_and_legacy_hcad_json_backward_compatibility() {
    // 1. surfacing.rs: loft_surface_sheet fails closed on inner-radius collapse (NO .max(0.2) clamp!)
    let collapse_err = loft_surface_sheet(PlaneFrame::top(), &[0.0, 20.0], &[10.0, 2.0], 3.0, true)
        .err()
        .expect("r_outer - wall = -1.0 mm MUST fail closed");
    assert_eq!(collapse_err.code, KernelErrorCode::InvalidInput);
    assert!(collapse_err.message.contains("Innenradius-Kollaps"));

    // Borderline collapse exactly at MIN_LOFT_INNER_RADIUS_MM (0.2 mm) -> fails closed!
    let border_err = loft_surface_sheet(
        PlaneFrame::top(),
        &[0.0, 20.0],
        &[10.0, 2.0 + MIN_LOFT_INNER_RADIUS_MM],
        2.0,
        true,
    )
    .err()
    .expect("r_inner == 0.20 mm must fail closed");
    assert_eq!(border_err.code, KernelErrorCode::InvalidInput);

    // Exact cone normal wall thickness relation: t_normal = t_radial * cos(alpha)
    let dr_dh = (30.0_f64 - 15.0) / 20.0; // tan(alpha) = 0.75 => cos(alpha) = 0.8
    let t_norm = cone_normal_wall_thickness_mm(2.0, dr_dh);
    assert!((t_norm - 1.6).abs() < 1e-12);

    // knit_surface_patches rejects empty input fail-closed
    assert!(knit_surface_patches(&[]).is_err());

    // 2. Legacy .hcad JSON deserialization (WITHOUT any Cycle 18 fields!)
    let legacy_fill_json = r#"{
        "FillPatch": {
            "boundary_3d": [[-10.0, 0.0, -10.0], [10.0, 0.0, -10.0], [10.0, 0.0, 10.0], [-10.0, 0.0, 10.0]],
            "thickness_mm": 2.0
        }
    }"#;
    let parsed_fill: FeatureKind =
        serde_json::from_str(legacy_fill_json).expect("legacy FillPatch JSON");
    assert!(matches!(
        parsed_fill,
        FeatureKind::FillPatch {
            boundary_ref: None,
            ..
        }
    ));

    let legacy_ruled_json = r#"{
        "RuledSurface": {
            "loop_a_3d": [[-10.0, 0.0, -10.0], [10.0, 0.0, -10.0], [10.0, 0.0, 10.0]],
            "loop_b_3d": [[-5.0, 20.0, -5.0], [5.0, 20.0, -5.0], [5.0, 20.0, 5.0]],
            "thickness_mm": 0.0
        }
    }"#;
    let parsed_ruled: FeatureKind =
        serde_json::from_str(legacy_ruled_json).expect("legacy RuledSurface JSON");
    assert!(matches!(
        parsed_ruled,
        FeatureKind::RuledSurface {
            profile_a_ref: None,
            profile_b_ref: None,
            ..
        }
    ));

    let legacy_bp_free_json = r#"{
        "BoundaryPatchG2": {
            "boundary_3d": [[-15.0, 0.0, -15.0], [15.0, 0.0, -15.0], [15.0, 0.0, 15.0], [-15.0, 0.0, 15.0]],
            "interior_guides_3d": [[0.0, 4.0, 0.0]],
            "thickness_mm": 2.0,
            "support_face_id": null
        }
    }"#;
    let parsed_bp_free: FeatureKind =
        serde_json::from_str(legacy_bp_free_json).expect("legacy free BoundaryPatchG2 JSON");
    let mut legacy_doc = PartDocument::empty("Legacy_Free_BP");
    let lfid = legacy_doc.push_feature("LegacyBP", parsed_bp_free);
    let legacy_out = legacy_doc.rebuild(0.25);
    assert!(
        !legacy_out.has_errors(),
        "errors: {:?}",
        legacy_out.diagnostics
    );
    let legacy_rep = legacy_out
        .surface_continuity_reports
        .get(&lfid)
        .expect("legacy free BoundaryPatchG2 report");
    assert_eq!(
        legacy_rep.requested_continuity,
        SeamContinuityLevel::G0Position,
        "legacy BoundaryPatchG2 without support MUST default to FreeC0Plate (G0), NEVER G2!"
    );
    assert_eq!(
        legacy_rep.achieved_continuity,
        SeamContinuityLevel::G0Position
    );

    let legacy_bp_supp_json = r#"{
        "BoundaryPatchG2": {
            "boundary_3d": [[-15.0, 0.0, -15.0], [15.0, 0.0, -15.0], [15.0, 0.0, 15.0]],
            "thickness_mm": 2.0,
            "support_face_id": 3
        }
    }"#;
    let parsed_bp_supp: FeatureKind =
        serde_json::from_str(legacy_bp_supp_json).expect("legacy supported BoundaryPatchG2 JSON");
    if let FeatureKind::BoundaryPatchG2 {
        support_face_id,
        support_face_signature,
        continuity_mode,
        ..
    } = parsed_bp_supp
    {
        assert_eq!(support_face_id, Some(3));
        assert!(support_face_signature.is_none());
        assert!(continuity_mode.is_none());
        assert_eq!(
            BoundaryPatchMode::effective_for_legacy(continuity_mode, support_face_id.is_some()),
            BoundaryPatchMode::SupportedG1Tangent,
            "legacy BoundaryPatchG2 with support_face_id MUST default to SupportedG1Tangent, NEVER G2!"
        );
    } else {
        panic!("expected BoundaryPatchG2");
    }

    let legacy_guide_json = r#"{
        "GuideLoft": {
            "start_loop_3d": [[-10.0, 0.0, -10.0], [10.0, 0.0, -10.0], [10.0, 0.0, 10.0]],
            "end_loop_3d": [[-6.0, 0.0, -6.0], [6.0, 0.0, -6.0], [6.0, 0.0, 6.0]],
            "guide_curve_3d": [[0.0, 0.0, 0.0], [0.0, 20.0, 0.0]]
        }
    }"#;
    let parsed_guide: FeatureKind =
        serde_json::from_str(legacy_guide_json).expect("legacy GuideLoft JSON");
    assert!(matches!(
        parsed_guide,
        FeatureKind::GuideLoft {
            start_profile_ref: None,
            end_profile_ref: None,
            guide_ref: None,
            ..
        }
    ));
}
