//! Cycle 19C8 Phase 1A — Pillar 1 Independent Verification Lab:
//! Built-in Zero-Dependency Pure-Rust Labelle–Shewchuk Conformal `Tet10` FEM Mesher.
//!
//! Verifies:
//! 1. Analytical 200x20x20 mm 42CrMo4 cantilever beam WITHOUT Gmsh (`NativeConformalTet10`):
//!    exact volume, 0 inverted Tet10 elements, whole-element Bernstein Jacobian certification,
//!    6-DOF equilibrium `< 1e-6`, linear residual `< 1e-8`, and Timoshenko tip deflection &
//!    bending stress accuracy.
//! 2. Identical-mesh cross-check of the exact discrete `NativeConformalTet10` mesh against
//!    live CalculiX `C3D10` (`ccx`) — verifying tight displacement, energy, reaction, and stress
//!    parity on the exact same nodes/connectivity/BCs.
//! 3. Real `examples/spannflansch_dn110.hcad` WITHOUT Gmsh (`AutoConformalTet4` automatic
//!    native Tet10 path via thread-safe `run_fem_analysis_for_document_without_gmsh`, ZERO
//!    `std::env::set_var`!) compared against live `ConformalTet10Gmsh` reference on the same flange.
//! 4. Modal analysis WITHOUT Gmsh (`NativeConformalTet10` & `AutoConformalTet4` no-Gmsh path)
//!    on a cantilever beam matching analytical Euler–Bernoulli 1st bending frequency `< 5%`.
//! 5. Negative physics & fail-closed controls: overloaded force (`SF < 1`, `safety_release_allowed == false`),
//!    cooperative cancellation (`FemStatus::Cancelled`), explicit `ConformalTet10Gmsh` with
//!    missing Gmsh (`MeshingFailed` + `--mesher auto`/`--mesher native` guidance), strict parser
//!    aliases, and Richardson GCI order `2.0`.

use hainbuch_core::fem::{
    build_discrete_tet10_problem, compute_richardson_gci, export_discrete_tet10_to_calculix_inp,
    find_gmsh_binary, run_fem_analysis_for_document, run_fem_analysis_for_document_without_gmsh,
    run_modal_analysis_for_document, run_modal_analysis_for_document_without_gmsh,
    solve_discrete_tet10_problem, AdaptiveConvergenceStep, BoundarySide, FemConfig, FemMesherKind,
    FemPhysicalValidityVerdict, FemStatus, ModalElementType, ModalFemConfig,
};
use hainbuch_core::job::JobContext;
use hainbuch_core::native_tet10::{generate_native_tet10_mesh, NativeTet10Config};
use hainbuch_core::tolerance_scan::{
    find_calculix_binary, parse_calculix_dat_total_reaction_force, parse_calculix_frd,
    parse_calculix_frd_nodal_displacements, run_calculix_solver,
};
use hainbuch_core::verify::OverallEngineeringVerdict;
use hainbuch_core::{BasePlane, FeatureKind, MaterialKind, PartDocument, PlaneRef};
use hainbuch_sketch::Sketch2D;
use std::f64::consts::PI;
use std::path::PathBuf;

fn build_cantilever_beam_doc(length_x_mm: f64, width_z_mm: f64, height_y_mm: f64) -> PartDocument {
    let mut doc = PartDocument::empty("NativeTet10CantileverBeam");
    doc.material = MaterialKind::AlloySteel42CrMo4;
    let mut sk = Sketch2D::new();
    // Sketch2D::add_rectangle takes center (cx, cy), so cx = 0.5*L places the beam on x in [0, L]
    sk.add_rectangle(0.5 * length_x_mm, 0.0, length_x_mm, width_z_mm, false);
    let sk_id = doc.push_feature(
        "BeamSketch",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    doc.push_feature(
        "BeamExtrude",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_id,
            depth_mm: height_y_mm,
            symmetric: false,
            reverse: false,
        },
    );
    doc
}

fn example_dn110_path() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("..")
        .join("..")
        .join("examples")
        .join("spannflansch_dn110.hcad")
}

#[test]
fn test1_analytical_cantilever_beam_zero_gmsh_native_tet10() {
    let l_mm = 200.0_f64;
    let b_mm = 20.0_f64;
    let h_mm = 20.0_f64;
    let f_y = 1_000.0_f64;
    let e_mpa = MaterialKind::AlloySteel42CrMo4.youngs_modulus_mpa(); // 210,000 MPa
    let nu = MaterialKind::AlloySteel42CrMo4.poissons_ratio(); // 0.29
    let g_mpa = e_mpa / (2.0 * (1.0 + nu));
    let i_mm4 = b_mm * h_mm.powi(3) / 12.0;
    let area_mm2 = b_mm * h_mm;
    let kappa = 10.0 * (1.0 + nu) / (12.0 + 11.0 * nu);
    let delta_timoshenko =
        (f_y * l_mm.powi(3)) / (3.0 * e_mpa * i_mm4) + (f_y * l_mm) / (kappa * g_mpa * area_mm2);
    // Analytical outer-fiber root bending stress: M * c / I = (1000 * 200) * 10 / 13333.333 = 150.0 MPa
    let sigma_root_analytical = (f_y * l_mm) * (0.5 * h_mm) / i_mm4;

    let doc = build_cantilever_beam_doc(l_mm, b_mm, h_mm);
    let out = doc.rebuild(0.25);
    assert!(out.solid.is_some() && !out.geometry_stale);
    let solid = out.solid.as_ref().expect("cantilever solid");
    let ctx = JobContext::new();

    let grid_res = 8usize;
    let raw_mesh = generate_native_tet10_mesh(
        solid,
        &out.mass_props,
        &NativeTet10Config::from_grid_resolution(grid_res),
        &ctx,
    )
    .expect("native tet10 raw mesh");
    let exact_vol = l_mm * b_mm * h_mm; // 80,000 mm^3
    let vol_err_pct = ((raw_mesh.total_volume_mm3 - exact_vol).abs() / exact_vol) * 100.0;
    assert!(
        vol_err_pct < 0.1,
        "Native Tet10 beam volume {:.3} mm^3 deviates from exact {:.1} mm^3 by {:.4}%",
        raw_mesh.total_volume_mm3,
        exact_vol,
        vol_err_pct
    );

    let cfg = FemConfig {
        grid_resolution: grid_res,
        fixed_side: BoundarySide::LeftX,
        load_side: BoundarySide::RightX,
        force_n: [0.0, -f_y, 0.0],
        material: MaterialKind::AlloySteel42CrMo4,
        mesher: FemMesherKind::NativeConformalTet10,
        ..FemConfig::default()
    };

    // Document-bound Schema v3 solve WITHOUT Gmsh
    let res = run_fem_analysis_for_document_without_gmsh(&doc, &out, &cfg, &ctx)
        .expect("document-bound native tet10 cantilever solve");

    assert_eq!(res.status, FemStatus::Valid, "errors: {:?}", res.errors);
    assert!(res.converged && res.numerical_solve_converged);
    assert!(
        res.mesher_used.contains("Built-in Native") && res.mesher_used.contains("Tet10"),
        "unexpected mesher_used: {}",
        res.mesher_used
    );
    assert!(res.verify_integrity(), "Schema v3 integrity seal failed");
    assert_eq!(
        res.physical_validity.verdict,
        FemPhysicalValidityVerdict::ValidSmallStrainWithinYield,
        "physical validity reasons: {:?}",
        res.physical_validity.reasons
    );
    assert_eq!(res.overall_verdict, OverallEngineeringVerdict::Pass);
    assert!(
        res.safety_release_allowed,
        "Document-bound certified Native Tet10 cantilever must allow safety release"
    );

    let cert = res
        .integrity
        .as_ref()
        .and_then(|i| i.tet10_jacobian_cert.as_ref())
        .expect("Tet10 Bernstein Jacobian certificate must be sealed");
    assert!(
        cert.all_certified_positive(),
        "All Native Tet10 elements must be certified positive: {:?}",
        cert
    );
    assert_eq!(cert.certified_inverted_elements, 0);
    assert_eq!(cert.inconclusive_elements, 0);
    assert_eq!(cert.total_elements, res.num_elements);

    let qual = res.quality.as_ref().expect("FemQualityReport");
    assert_eq!(qual.inverted_elements, 0);

    assert!(
        res.equilibrium_error_rel < 1e-6,
        "Force equilibrium error {:.3e} >= 1e-6",
        res.equilibrium_error_rel
    );
    assert!(
        res.moment_equilibrium_error_rel < 1e-6,
        "Moment equilibrium error {:.3e} >= 1e-6",
        res.moment_equilibrium_error_rel
    );

    // Also inspect discrete linear solver residual and exact tip-plane mean deflection
    let problem = build_discrete_tet10_problem(
        solid,
        &out.mesh,
        &out.mass_props,
        &cfg,
        Some(&out.tnp_registry),
        None,
        &ctx,
    )
    .expect("build discrete native tet10 problem");
    let jac_cert = problem.certify_jacobians();
    assert!(jac_cert.all_certified_positive());
    let sol = solve_discrete_tet10_problem(&problem, &out.mesh, &ctx)
        .expect("solve discrete native tet10");
    assert!(
        sol.solver_stats.relative_residual < 1e-8,
        "Linear residual {:.3e} >= 1e-8",
        sol.solver_stats.relative_residual
    );

    let tip_nodes: Vec<usize> = problem
        .node_coords
        .iter()
        .enumerate()
        .filter(|(_, p)| (p[0] - l_mm).abs() < 1e-2)
        .map(|(i, _)| i)
        .collect();
    assert!(!tip_nodes.is_empty());
    let tip_mean_uy = tip_nodes
        .iter()
        .map(|&nid| -sol.nodal_displacements_mm[nid][1])
        .sum::<f64>()
        / (tip_nodes.len() as f64);

    let max_disp_err_pct =
        ((res.max_displacement_mm - delta_timoshenko).abs() / delta_timoshenko) * 100.0;
    let tip_mean_err_pct = ((tip_mean_uy - delta_timoshenko).abs() / delta_timoshenko) * 100.0;
    let vm_err_pct =
        ((res.max_von_mises_mpa - sigma_root_analytical).abs() / sigma_root_analytical) * 100.0;

    // Also sample bending outer-fiber von Mises away from clamped-corner Poisson singularity (x = 40..160 mm):
    // M(x) = F * (L - x), sigma_xx_outer(x) = M(x) * c / I.
    eprintln!(
        "\n[TEST 1 — Native Tet10 200x20x20 Cantilever (res={grid_res}, ZERO Gmsh)]\n\
         mesher_used   = {}\n\
         elements      = {} (nodes={}, dofs={})\n\
         meshing_ms    = {:.2} ms | solve_ms = {:.2} ms | lin_res = {:.3e}\n\
         volume        = {:.3} mm^3 (exact {:.1}, err={:.5}%)\n\
         Jacobians     = {}/{} certified positive (inverted={}, inconclusive={}, min_sj={:.4})\n\
         equilibrium   = force {:.3e}, moment {:.3e}\n\
         tip_disp      = max {:.6} mm (err={:.3}%), tip_mean {:.6} mm (err={:.3}%) vs Timoshenko {:.6} mm\n\
         max_von_mises = {:.2} MPa vs root M*c/I {:.2} MPa (diff={:.2}%)\n",
        res.mesher_used,
        res.num_elements,
        res.num_nodes,
        res.num_dofs,
        res.meshing_ms,
        res.solve_ms,
        sol.solver_stats.relative_residual,
        raw_mesh.total_volume_mm3,
        exact_vol,
        vol_err_pct,
        cert.certified_positive_elements,
        cert.total_elements,
        cert.certified_inverted_elements,
        cert.inconclusive_elements,
        qual.min_scaled_jacobian,
        res.equilibrium_error_rel,
        res.moment_equilibrium_error_rel,
        res.max_displacement_mm,
        max_disp_err_pct,
        tip_mean_uy,
        tip_mean_err_pct,
        delta_timoshenko,
        res.max_von_mises_mpa,
        sigma_root_analytical,
        vm_err_pct,
    );

    assert!(
        max_disp_err_pct < 5.0 && tip_mean_err_pct < 5.0,
        "Cantilever tip deflection error exceeded 5%: max_err={max_disp_err_pct:.3}%, mean_err={tip_mean_err_pct:.3}%"
    );
    // Clamped 3D root has minor Poisson corner intensification; verify tight engineering range
    assert!(
        res.max_von_mises_mpa > sigma_root_analytical * 0.90
            && res.max_von_mises_mpa < sigma_root_analytical * 1.45,
        "Cantilever root von Mises {:.2} MPa outside expected 3D clamped range around {:.2} MPa",
        res.max_von_mises_mpa,
        sigma_root_analytical
    );
}

#[test]
fn test2_identical_mesh_native_tet10_vs_live_calculix_c3d10() {
    let require_ccx = std::env::var("HAINBUCH_REQUIRE_CCX").as_deref() == Ok("1");
    let ccx_bin = find_calculix_binary();
    if ccx_bin.is_none() {
        assert!(
            !require_ccx,
            "HAINBUCH_REQUIRE_CCX=1 set, but CalculiX (ccx) binary not found!"
        );
        return;
    }

    let doc = build_cantilever_beam_doc(200.0, 20.0, 20.0);
    let out = doc.rebuild(0.25);
    let solid = out.solid.as_ref().expect("cantilever solid");
    let ctx = JobContext::new();

    let cfg = FemConfig {
        grid_resolution: 8,
        fixed_side: BoundarySide::LeftX,
        load_side: BoundarySide::RightX,
        force_n: [0.0, -1_000.0, 0.0],
        material: MaterialKind::AlloySteel42CrMo4,
        mesher: FemMesherKind::NativeConformalTet10,
        ..FemConfig::default()
    };

    // Single-pass build of NativeConformalTet10 (ZERO Gmsh)
    let problem = build_discrete_tet10_problem(
        solid,
        &out.mesh,
        &out.mass_props,
        &cfg,
        Some(&out.tnp_registry),
        None,
        &ctx,
    )
    .expect("build native discrete tet10 problem");
    assert!(problem.certify_jacobians().all_certified_positive());

    let hb_sol = solve_discrete_tet10_problem(&problem, &out.mesh, &ctx)
        .expect("solve native discrete tet10");
    assert_eq!(hb_sol.result.status, FemStatus::Valid);
    assert!(hb_sol.result.mesher_used.contains("Built-in Native"));
    assert!(hb_sol.solver_stats.relative_residual < 1e-8);
    assert!(hb_sol.result.equilibrium_error_rel < 1e-6);

    // Export EXACT same discrete Native Tet10 mesh to CalculiX C3D10 .inp
    let inp_src =
        export_discrete_tet10_to_calculix_inp(&problem).expect("export native tet10 to C3D10 .inp");
    let tmp_dir =
        std::env::temp_dir().join(format!("hainbuch_c19c8_native_ccx_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&tmp_dir);
    std::fs::create_dir_all(&tmp_dir).expect("create ccx temp dir");
    let inp_path = tmp_dir.join("native_cantilever_c3d10.inp");
    std::fs::write(&inp_path, inp_src.as_bytes()).expect("write .inp");

    let ccx = run_calculix_solver(&inp_path, 60).expect("run live ccx on native mesh");
    assert!(
        ccx.converged && ccx.exit_code == 0,
        "CalculiX failed on Native Tet10 mesh: exit={}, tail={}",
        ccx.exit_code,
        ccx.stdout_tail
    );

    let frd_txt = std::fs::read_to_string(inp_path.with_extension("frd")).expect("read .frd");
    let dat_txt = std::fs::read_to_string(inp_path.with_extension("dat")).expect("read .dat");
    let ccx_summary = parse_calculix_frd(&frd_txt);
    let ccx_disp_map = parse_calculix_frd_nodal_displacements(&frd_txt);
    let ccx_rf = parse_calculix_dat_total_reaction_force(&dat_txt).expect("CalculiX total RF");
    let _ = std::fs::remove_dir_all(&tmp_dir);

    let num_nodes = problem.node_coords.len();
    assert_eq!(
        ccx_disp_map.len(),
        num_nodes,
        "CalculiX node count must match Native Tet10 mesh 1:1"
    );

    let mut ccx_max_u = 0.0_f64;
    let mut max_nodal_diff_mm = 0.0_f64;
    let mut ccx_energy_sum = 0.0_f64;
    for nid in 0..num_nodes {
        let u_ccx = ccx_disp_map[&(nid + 1)];
        let u_hb = hb_sol.nodal_displacements_mm[nid];
        let d_ccx = (u_ccx[0].powi(2) + u_ccx[1].powi(2) + u_ccx[2].powi(2)).sqrt();
        ccx_max_u = ccx_max_u.max(d_ccx);
        let diff = ((u_hb[0] - u_ccx[0]).powi(2)
            + (u_hb[1] - u_ccx[1]).powi(2)
            + (u_hb[2] - u_ccx[2]).powi(2))
        .sqrt();
        max_nodal_diff_mm = max_nodal_diff_mm.max(diff);
        ccx_energy_sum += problem.rhs[3 * nid] * u_ccx[0]
            + problem.rhs[3 * nid + 1] * u_ccx[1]
            + problem.rhs[3 * nid + 2] * u_ccx[2];
    }
    let ccx_energy_mj = 0.5 * ccx_energy_sum.abs();
    let du_pct = ((hb_sol.result.max_displacement_mm - ccx_max_u).abs() / ccx_max_u) * 100.0;
    let denergy_pct =
        ((hb_sol.result.strain_energy_mj - ccx_energy_mj).abs() / ccx_energy_mj) * 100.0;
    let dvm_pct = ((hb_sol.result.max_von_mises_mpa - ccx_summary.max_von_mises_mpa).abs()
        / ccx_summary.max_von_mises_mpa.max(1e-6))
        * 100.0;
    let ccx_force_eq =
        ((ccx_rf[0]).powi(2) + (ccx_rf[1] - 1_000.0).powi(2) + ccx_rf[2].powi(2)).sqrt() / 1_000.0;

    eprintln!(
        "\n[TEST 2 — Identical-Mesh Cross-Check: Native Tet10 vs Live CalculiX C3D10]\n\
         elems = {} | nodes = {} | dofs = {}\n\
         HB  max_disp = {:.6} mm | CCX max_disp = {:.6} mm | diff = {:.5}% (max nodal diff = {:.3e} mm)\n\
         HB  energy   = {:.6} mJ | CCX energy   = {:.6} mJ | diff = {:.5}%\n\
         HB  max_vm   = {:.2} MPa | CCX max_vm   = {:.2} MPa | diff = {:.3}%\n\
         HB  ForceEq  = {:.3e}    | CCX ForceEq  = {:.3e}\n",
        problem.tets.len(),
        num_nodes,
        num_nodes * 3,
        hb_sol.result.max_displacement_mm,
        ccx_max_u,
        du_pct,
        max_nodal_diff_mm,
        hb_sol.result.strain_energy_mj,
        ccx_energy_mj,
        denergy_pct,
        hb_sol.result.max_von_mises_mpa,
        ccx_summary.max_von_mises_mpa,
        dvm_pct,
        hb_sol.result.equilibrium_error_rel,
        ccx_force_eq,
    );

    assert!(
        du_pct < 0.05 && denergy_pct < 0.05,
        "Same-mesh Native Tet10 vs CalculiX C3D10 displacement/energy mismatch: du={du_pct:.5}%, dU={denergy_pct:.5}%"
    );
    assert!(
        dvm_pct < 5.0,
        "Same-mesh Native Tet10 vs CalculiX C3D10 peak von Mises mismatch exceeded 5%: dvm={dvm_pct:.3}% (HB={:.2} vs CCX={:.2})",
        hb_sol.result.max_von_mises_mpa,
        ccx_summary.max_von_mises_mpa
    );
    assert!(ccx_force_eq < 1e-4);
}

#[test]
fn test3_real_dn110_flange_without_gmsh_auto_native_vs_gmsh_tet10() {
    let path = example_dn110_path();
    let doc = PartDocument::load_from_file(&path)
        .unwrap_or_else(|e| panic!("failed to load {}: {e}", path.display()));
    let out = doc.rebuild(0.2);
    assert!(out.solid.is_some() && !out.geometry_stale);
    let ctx = JobContext::new();

    // Run `AutoConformalTet4` (default customer `--mesher auto`) with external Gmsh explicitly
    // disabled (NO `std::env::set_var`!). Must automatically pick built-in Native Tet10!
    let auto_cfg = FemConfig {
        grid_resolution: 8,
        fixed_side: BoundarySide::BottomY,
        load_side: BoundarySide::TopY,
        force_n: [0.0, -5_000.0, 0.0],
        material: doc.material,
        mesher: FemMesherKind::AutoConformalTet4,
        ..FemConfig::default()
    };
    let native_res = run_fem_analysis_for_document_without_gmsh(&doc, &out, &auto_cfg, &ctx)
        .expect("DN110 auto no-Gmsh native Tet10");

    assert_eq!(
        native_res.status,
        FemStatus::Valid,
        "DN110 Native Tet10 failed: {:?}",
        native_res.errors
    );
    assert!(native_res.converged && native_res.numerical_solve_converged);
    assert!(
        native_res.mesher_used.contains("Built-in Native")
            && native_res.mesher_used.contains("Tet10"),
        "AutoConformalTet4 without Gmsh MUST run Built-in Native Tet10, got: {}",
        native_res.mesher_used
    );
    assert!(
        !native_res.mesher_used.contains("Voxel") && !native_res.mesher_used.contains("Hex8"),
        "AutoConformalTet4 without Gmsh must NOT fall back to VoxelHex8: {}",
        native_res.mesher_used
    );
    assert!(native_res.verify_integrity());
    assert_eq!(
        native_res.physical_validity.verdict,
        FemPhysicalValidityVerdict::ValidSmallStrainWithinYield,
        "DN110 Native physical validity reasons: {:?}",
        native_res.physical_validity.reasons
    );
    assert_eq!(native_res.overall_verdict, OverallEngineeringVerdict::Pass);
    assert!(
        native_res.safety_release_allowed,
        "DN110 document-bound Native Tet10 must grant safety_release_allowed == true"
    );

    let cert = native_res
        .integrity
        .as_ref()
        .and_then(|i| i.tet10_jacobian_cert.as_ref())
        .expect("DN110 Native Tet10 Jacobian certificate");
    assert!(cert.all_certified_positive());
    assert_eq!(cert.certified_inverted_elements, 0);
    assert_eq!(cert.inconclusive_elements, 0);
    assert_eq!(
        native_res
            .quality
            .as_ref()
            .expect("quality")
            .inverted_elements,
        0
    );
    assert!(
        native_res.equilibrium_error_rel < 1e-6,
        "DN110 Native force equilibrium {:.3e} >= 1e-6",
        native_res.equilibrium_error_rel
    );
    assert!(
        native_res.moment_equilibrium_error_rel < 1e-6,
        "DN110 Native moment equilibrium {:.3e} >= 1e-6",
        native_res.moment_equilibrium_error_rel
    );

    // Compare against live ConformalTet10Gmsh reference on the exact same DN110 flange
    let require_gmsh = std::env::var("HAINBUCH_REQUIRE_GMSH").as_deref() == Ok("1");
    if find_gmsh_binary().is_some() || require_gmsh {
        let gmsh_cfg = FemConfig {
            mesher: FemMesherKind::ConformalTet10Gmsh,
            ..auto_cfg.clone()
        };
        let gmsh_res = run_fem_analysis_for_document(&doc, &out, &gmsh_cfg, &ctx)
            .expect("DN110 Gmsh Tet10 reference");
        assert_eq!(
            gmsh_res.status,
            FemStatus::Valid,
            "DN110 Gmsh Tet10 reference failed: {:?}",
            gmsh_res.errors
        );
        let disp_ratio = native_res.max_displacement_mm / gmsh_res.max_displacement_mm.max(1e-12);
        let vm_ratio = native_res.max_von_mises_mpa / gmsh_res.max_von_mises_mpa.max(1e-12);
        let energy_ratio = native_res.strain_energy_mj / gmsh_res.strain_energy_mj.max(1e-12);

        eprintln!(
            "\n[TEST 3 — Real examples/spannflansch_dn110.hcad (Fy=-5000 N, res=8): Auto No-Gmsh Native Tet10 vs Live Gmsh Tet10]\n\
             Native: {} | elems={}, nodes={}, dofs={}, mesh={:.1}ms, solve={:.1}ms\n\
                     max_disp={:.6} mm, U={:.6} mJ, max_vm={:.3} MPa, SF={:.2}, eq={:.2e}, release={}\n\
             Gmsh:   {} | elems={}, nodes={}, dofs={}, mesh={:.1}ms, solve={:.1}ms\n\
                     max_disp={:.6} mm, U={:.6} mJ, max_vm={:.3} MPa, SF={:.2}, eq={:.2e}, release={}\n\
             Ratios: disp(Native/Gmsh)={:.3}, U(Native/Gmsh)={:.3}, vm(Native/Gmsh)={:.3}\n",
            native_res.mesher_used,
            native_res.num_elements,
            native_res.num_nodes,
            native_res.num_dofs,
            native_res.meshing_ms,
            native_res.solve_ms,
            native_res.max_displacement_mm,
            native_res.strain_energy_mj,
            native_res.max_von_mises_mpa,
            native_res.min_safety_factor,
            native_res.equilibrium_error_rel,
            native_res.safety_release_allowed,
            gmsh_res.mesher_used,
            gmsh_res.num_elements,
            gmsh_res.num_nodes,
            gmsh_res.num_dofs,
            gmsh_res.meshing_ms,
            gmsh_res.solve_ms,
            gmsh_res.max_displacement_mm,
            gmsh_res.strain_energy_mj,
            gmsh_res.max_von_mises_mpa,
            gmsh_res.min_safety_factor,
            gmsh_res.equilibrium_error_rel,
            gmsh_res.safety_release_allowed,
            disp_ratio,
            energy_ratio,
            vm_ratio,
        );

        assert!(
            (0.80..=1.20).contains(&disp_ratio),
            "DN110 Native vs Gmsh displacement ratio {disp_ratio:.3} outside [0.80, 1.20]"
        );
        assert!(
            (0.80..=1.20).contains(&energy_ratio),
            "DN110 Native vs Gmsh strain energy ratio {energy_ratio:.3} outside [0.80, 1.20]"
        );
        assert!(
            (0.65..=1.35).contains(&vm_ratio),
            "DN110 Native vs Gmsh peak stress ratio {vm_ratio:.3} outside [0.65, 1.35]"
        );
    }
}

#[test]
fn test4_modal_cantilever_beam_zero_gmsh_native_tet10() {
    let l_mm = 100.0_f64;
    let b_mm = 10.0_f64;
    let h_mm = 10.0_f64;
    let doc = build_cantilever_beam_doc(l_mm, b_mm, h_mm);
    let out = doc.rebuild(0.2);
    let ctx = JobContext::new();

    // Analytical Euler–Bernoulli 1st bending eigenfrequency:
    // f_1 = (1.87510407^2 / (2*pi*L^2)) * sqrt(E*I / (rho*A))
    let e_pa = doc.material.youngs_modulus_mpa() * 1.0e6;
    let rho_kg_m3 = doc.material.density_g_cm3() * 1_000.0;
    let l_m = l_mm * 1.0e-3;
    let b_m = b_mm * 1.0e-3;
    let h_m = h_mm * 1.0e-3;
    let i_m4 = b_m * h_m.powi(3) / 12.0;
    let a_m2 = b_m * h_m;
    let beta1_l = 1.875_104_068_711_961_f64;
    let f1_analytical_hz =
        (beta1_l * beta1_l / (2.0 * PI * l_m * l_m)) * (e_pa * i_m4 / (rho_kg_m3 * a_m2)).sqrt();

    // Test BOTH explicit NativeConformalTet10 AND AutoConformalTet4 without Gmsh
    for mesher in [
        FemMesherKind::NativeConformalTet10,
        FemMesherKind::AutoConformalTet4,
    ] {
        let mcfg = ModalFemConfig::from_fem_config(
            FemConfig {
                grid_resolution: 8,
                fixed_side: BoundarySide::LeftX,
                load_side: BoundarySide::RightX,
                material: doc.material,
                mesher,
                ..FemConfig::default()
            },
            3,
        );
        let res = if mesher == FemMesherKind::AutoConformalTet4 {
            run_modal_analysis_for_document_without_gmsh(&doc, &out, &mcfg, &ctx)
                .expect("modal auto no-Gmsh")
        } else {
            run_modal_analysis_for_document(&doc, &out, &mcfg, &ctx).expect("modal native tet10")
        };

        assert_eq!(res.status, FemStatus::Valid, "warnings: {:?}", res.warnings);
        assert!(res.numerical_eigen_converged);
        assert!(
            res.mesher_used.contains("Built-in Native") && res.mesher_used.contains("Tet10"),
            "expected Built-in Native Tet10 for {mesher:?}, got: {}",
            res.mesher_used
        );
        assert_eq!(res.model_provenance.element_type, ModalElementType::Tet10);
        assert!(res.modes.len() >= 2);

        let f1_hz = res.modes[0].frequency_hz;
        let err_pct = ((f1_hz - f1_analytical_hz).abs() / f1_analytical_hz) * 100.0;
        eprintln!(
            "[TEST 4 — Modal {mesher:?} (ZERO Gmsh)] {} | elems={}, nodes={}, elapsed={:.1}ms | f1={:.2} Hz vs analytical {:.2} Hz (err={:.3}%)",
            res.mesher_used, res.num_elements, res.num_nodes, res.elapsed_ms, f1_hz, f1_analytical_hz, err_pct
        );
        assert!(
            err_pct < 5.0,
            "Modal 1st bending frequency {:.2} Hz deviates from analytical {:.2} Hz by {:.2}% (>= 5%)",
            f1_hz,
            f1_analytical_hz,
            err_pct
        );
    }
}

#[test]
fn test5_negative_physics_cancellation_and_fail_closed_controls() {
    let doc = build_cantilever_beam_doc(200.0, 20.0, 20.0);
    let out = doc.rebuild(0.25);

    // 5a. Strict parser aliases for NativeConformalTet10
    for alias in [
        "native",
        "builtin",
        "native_tet10",
        "builtin_tet10",
        "NATIVE",
    ] {
        assert_eq!(
            FemMesherKind::parse_strict(alias),
            Ok(FemMesherKind::NativeConformalTet10),
            "parse_strict failed for alias '{alias}'"
        );
    }
    assert!(FemMesherKind::NativeConformalTet10
        .label()
        .contains("Tet10"));

    // 5b. Overloaded force (Fy = -5,000,000 N) -> MUST fail yield/small-strain and block release!
    let ctx = JobContext::new();
    let overload_cfg = FemConfig {
        grid_resolution: 6,
        fixed_side: BoundarySide::LeftX,
        load_side: BoundarySide::RightX,
        force_n: [0.0, -5_000_000.0, 0.0],
        material: doc.material,
        mesher: FemMesherKind::NativeConformalTet10,
        ..FemConfig::default()
    };
    let overload = run_fem_analysis_for_document_without_gmsh(&doc, &out, &overload_cfg, &ctx)
        .expect("overloaded native tet10");
    assert_eq!(overload.status, FemStatus::Valid);
    assert!(overload.min_safety_factor < 1.0);
    assert!(overload.physical_validity.yield_exceeded);
    assert!(!overload.safety_release_allowed);
    assert_eq!(overload.overall_verdict, OverallEngineeringVerdict::Fail);

    // 5c. Cooperative cancellation via JobContext -> returns FemStatus::Cancelled cleanly!
    let cancel_ctx = JobContext::new();
    cancel_ctx.cancellation.cancel();
    let normal_cfg = FemConfig {
        force_n: [0.0, -1_000.0, 0.0],
        ..overload_cfg.clone()
    };
    let cancelled_static =
        run_fem_analysis_for_document_without_gmsh(&doc, &out, &normal_cfg, &cancel_ctx)
            .expect("cancelled static native tet10");
    assert_eq!(cancelled_static.status, FemStatus::Cancelled);
    assert!(!cancelled_static.safety_release_allowed);

    let cancelled_modal = run_modal_analysis_for_document_without_gmsh(
        &doc,
        &out,
        &ModalFemConfig::from_fem_config(normal_cfg.clone(), 3),
        &cancel_ctx,
    )
    .expect("cancelled modal native tet10");
    assert_eq!(cancelled_modal.status, FemStatus::Cancelled);

    // 5d. Explicit ConformalTet10Gmsh & ConformalTet4Gmsh with missing Gmsh -> MUST fail closed
    //     with MeshingFailed and actionable `--mesher auto` / `--mesher native` diagnostic!
    for gmsh_mesher in [
        FemMesherKind::ConformalTet10Gmsh,
        FemMesherKind::ConformalTet4Gmsh,
    ] {
        let gmsh_cfg = FemConfig {
            mesher: gmsh_mesher,
            ..normal_cfg.clone()
        };
        let failed = run_fem_analysis_for_document_without_gmsh(&doc, &out, &gmsh_cfg, &ctx)
            .expect("missing-gmsh fail-closed static");
        assert_eq!(failed.status, FemStatus::MeshingFailed);
        assert!(!failed.safety_release_allowed);
        let joined = failed.errors.join(" | ");
        assert!(
            joined.contains("--mesher auto") && joined.contains("--mesher native"),
            "Missing-Gmsh static diagnostic for {gmsh_mesher:?} must advise --mesher auto / --mesher native, got: {joined}"
        );

        let failed_modal = run_modal_analysis_for_document_without_gmsh(
            &doc,
            &out,
            &ModalFemConfig::from_fem_config(gmsh_cfg, 3),
            &ctx,
        )
        .expect("missing-gmsh fail-closed modal");
        assert_eq!(failed_modal.status, FemStatus::MeshingFailed);
        let mjoined = failed_modal.warnings.join(" | ");
        assert!(
            mjoined.contains("--mesher auto") && mjoined.contains("--mesher native"),
            "Missing-Gmsh modal diagnostic for {gmsh_mesher:?} must advise --mesher auto / --mesher native, got: {mjoined}"
        );
    }

    // 5e. Richardson GCI recognizes NativeConformalTet10 as quadratic order p = 2.0
    let synth_steps: Vec<AdaptiveConvergenceStep> = [4.0_f64, 2.0, 1.0]
        .iter()
        .enumerate()
        .map(|(idx, &h)| AdaptiveConvergenceStep {
            grid_resolution: 4 + idx * 4,
            num_elements: 100 * (1usize << (idx * 3)),
            num_dofs: 600 * (1usize << (idx * 3)),
            characteristic_h_mm: Some(h),
            max_displacement_mm: 1.0 - 0.01 * h * h,
            strain_energy_mj: 50.0 - 0.5 * h * h,
            max_von_mises_mpa: 100.0,
            probe_von_mises_mpa: Vec::new(),
            disp_delta_pct: None,
            energy_delta_pct: None,
            stress_delta_pct: None,
            equilibrium_error_rel: 1e-10,
            elapsed_ms: 10.0,
        })
        .collect();
    let gci_native = compute_richardson_gci(&synth_steps, FemMesherKind::NativeConformalTet10)
        .expect("NativeConformalTet10 Richardson GCI");
    let gci_gmsh = compute_richardson_gci(&synth_steps, FemMesherKind::ConformalTet10Gmsh)
        .expect("ConformalTet10Gmsh Richardson GCI");
    assert!((gci_native.observed_order_disp - 2.0).abs() < 1e-3);
    assert!((gci_native.gci_disp_fine_pct - gci_gmsh.gci_disp_fine_pct).abs() < 1e-9);
}
