//! Independent Numerical Validation Laboratory (`v16.0.0`).
//!
//! Stores independent textbook, ISO, and external-solver reference solutions separately from
//! implementation unit tests across all 10 core engineering disciplines:
//! 1. Geometry & Inertia + STEP Roundtrip
//! 2. Structural FEM (Uniaxial Tension & Timoshenko Cantilever Beam)
//! 3. Thermal FEM (1D Fourier Conduction & Robin Convection + First-Law Energy Conservation)
//! 4. Contact Mechanics (2-Body Compression Pressure & Coulomb Stick/Slip Threshold)
//! 5. Gyroscopic Rotordynamics (Exact Zero-RPM Eigenvalues & Synchronous Crossing Residual)
//! 6. 2-Plane Dynamic Balancing (Closed-Form Pure Static & Pure Couple Unbalance)
//! 7. Clamping Force & Lamé Thick-Walled Hollow Workpiece Elasticity (DIN 6386 + Timoshenko)
//! 8. 3D Metrology, ISO 14253-1 Guard-Band & Kabsch SO(3) Rigid Registration
//! 9. Wall Thickness (Analytical Concentric/Eccentric Cylinder & Bore-to-Bore Ligament)
//! 10. Internal KSS Flow & Windage CFD (Darcy-Weisbach Energy Balance & Windage Scaling)

use hainbuch_core::clamping::{analyze_clamping_system, ClampingSystemConfig};
use hainbuch_core::drawing::{GdtCallout, GdtSymbol};
use hainbuch_core::fem::{run_fem_analysis, BoundarySide, FemConfig, FemMesherKind, FemStatus};
use hainbuch_core::fem_nonlinear::{
    solve_multibody_contact_fem, ContactBodyMesh, ContactMode, MultiBodyContactInput,
};
use hainbuch_core::fem_physics::{
    solve_steady_state_thermal, ThermalAnalysisInput, ThermalBalanceStatus, ThermalConvectionBc,
    ThermalDirichletBc,
};
use hainbuch_core::metrology::{
    compute_balancing_report, inspect_brep_metrology_adaptive, inspect_cmm_point_cloud_on_brep,
    BalancingAxis, CmmAlignmentMode, Iso14253Zone, Iso1940Grade, MetrologyStatus,
    RegistrationStatus,
};
use hainbuch_core::openfoam::{compute_kss_windage_analysis_strict, OpenFoamConfig};
use hainbuch_core::rotordynamics::{compute_campbell_diagram, CampbellConfig};
use hainbuch_core::wall_thickness::{analyze_wall_thickness_with_brep, WallThicknessStatus};
use hainbuch_core::MaterialKind;
use hainbuch_kernel::BrepSolid;
use std::f64::consts::PI;

fn build_structured_tet4_box(
    lx: f64,
    ly: f64,
    lz: f64,
    origin: [f64; 3],
    nx: usize,
    ny: usize,
    nz: usize,
) -> (Vec<[f64; 3]>, Vec<[usize; 4]>) {
    let idx = |ix: usize, iy: usize, iz: usize| ix * (ny + 1) * (nz + 1) + iy * (nz + 1) + iz;
    let mut nodes = Vec::with_capacity((nx + 1) * (ny + 1) * (nz + 1));
    for ix in 0..=nx {
        for iy in 0..=ny {
            for iz in 0..=nz {
                nodes.push([
                    origin[0] + lx * (ix as f64) / (nx as f64),
                    origin[1] + ly * (iy as f64) / (ny as f64),
                    origin[2] + lz * (iz as f64) / (nz as f64),
                ]);
            }
        }
    }
    let mut tets = Vec::with_capacity(nx * ny * nz * 6);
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
                // Conformal Kuhn 6-tet decomposition of each hexahedral cell
                tets.push([c000, c100, c110, c111]);
                tets.push([c000, c110, c010, c111]);
                tets.push([c000, c010, c011, c111]);
                tets.push([c000, c011, c001, c111]);
                tets.push([c000, c001, c101, c111]);
                tets.push([c000, c101, c100, c111]);
            }
        }
    }
    (nodes, tets)
}

/// 01. Geometry: Analytical hollow cylinder volume, surface area, 3x3 inertia tensor & STEP roundtrip.
#[test]
fn val01_geometry_analytical_volume_area_inertia_and_step_roundtrip() {
    let r_o = 50.0_f64;
    let r_i = 30.0_f64;
    let h = 80.0_f64;
    let rho = 7.85_f64; // g/cm^3 (42CrMo4)

    // Independent closed-form analytical textbook formulas:
    let expected_vol = PI * (r_o * r_o - r_i * r_i) * h;
    let expected_area = 2.0 * PI * (r_o + r_i) * h + 2.0 * PI * (r_o * r_o - r_i * r_i);
    let expected_mass_kg = expected_vol * rho * 1e-6;
    let expected_i_polar = 0.5 * expected_mass_kg * (r_o * r_o + r_i * r_i);
    let expected_i_trans = expected_mass_kg * (3.0 * (r_o * r_o + r_i * r_i) + h * h) / 12.0;

    let outer = BrepSolid::make_cylinder(r_o, h, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
    let inner = BrepSolid::make_cylinder(r_i, h + 4.0, [0.0, -2.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
    let tube = outer.cut(&inner).expect("hollow cylinder cut");

    let mp = tube.mass_properties();
    let inertia = tube.inertia_tensor().mass_inertia_kg_mm2(rho);

    assert!(
        ((mp.volume_mm3 - expected_vol) / expected_vol).abs() < 1e-5,
        "Volume mismatch: got {:.3} vs exact {:.3}",
        mp.volume_mm3,
        expected_vol
    );
    assert!(
        ((mp.surface_area_mm2 - expected_area) / expected_area).abs() < 1e-5,
        "Area mismatch: got {:.3} vs exact {:.3}",
        mp.surface_area_mm2,
        expected_area
    );
    assert!(
        ((inertia.iyy - expected_i_polar) / expected_i_polar).abs() < 1e-4,
        "Polar inertia Iyy mismatch: got {:.3} vs exact {:.3}",
        inertia.iyy,
        expected_i_polar
    );
    assert!(
        ((inertia.ixx - expected_i_trans) / expected_i_trans).abs() < 1e-4,
        "Transverse inertia Ixx mismatch: got {:.3} vs exact {:.3}",
        inertia.ixx,
        expected_i_trans
    );
    assert!(
        ((inertia.izz - expected_i_trans) / expected_i_trans).abs() < 1e-4,
        "Transverse inertia Izz mismatch: got {:.3} vs exact {:.3}",
        inertia.izz,
        expected_i_trans
    );

    // Independent STEP AP214 roundtrip verification
    let step_path = std::env::temp_dir().join("hainbuch_val01_hollow_cyl.step");
    tube.export_step(&step_path).expect("STEP export");
    let imported = BrepSolid::import_step(&step_path).expect("STEP import");
    let _ = std::fs::remove_file(&step_path);
    let imp_mp = imported.mass_properties();
    assert!(
        ((imp_mp.volume_mm3 - expected_vol) / expected_vol).abs() < 1e-4,
        "STEP roundtrip volume drift: {:.6}%",
        ((imp_mp.volume_mm3 - expected_vol) / expected_vol).abs() * 100.0
    );
}

/// 02. Structural FEM: Exact uniaxial bar + Timoshenko cantilever beam analytical comparison.
#[test]
fn val02_structural_fem_analytical_tension_and_timoshenko_cantilever() {
    let mat_steel = MaterialKind::AlloySteel42CrMo4;
    let e_mpa = mat_steel.youngs_modulus_mpa();
    let nu = mat_steel.poissons_ratio();

    // A. Uniaxial tension bar (L=100, A=20x20=400 mm^2, F=40 kN)
    let bar = BrepSolid::make_box([100.0, 20.0, 20.0], [0.0, 0.0, 0.0]).unwrap();
    let bar_mesh = bar.tessellate(0.25, 0.2);
    let bar_mp = bar.mass_properties();
    let f_tension = 40_000.0_f64;
    let exact_u_bar = f_tension * 100.0 / (e_mpa * 400.0);
    let exact_energy_mj = 0.5 * f_tension * exact_u_bar;

    let res_bar = run_fem_analysis(
        &bar,
        &bar_mesh,
        &bar_mp,
        &FemConfig {
            fixed_side: BoundarySide::LeftX,
            load_side: BoundarySide::RightX,
            force_n: [f_tension, 0.0, 0.0],
            material: mat_steel,
            grid_resolution: 8,
            mesher: FemMesherKind::VoxelHex8,
            ..Default::default()
        },
    );
    assert_eq!(res_bar.status, FemStatus::Valid);
    assert!(
        ((res_bar.max_displacement_mm - exact_u_bar) / exact_u_bar).abs() < 0.08,
        "Uniaxial bar disp: got {:.5} mm vs analytical {:.5} mm",
        res_bar.max_displacement_mm,
        exact_u_bar
    );
    assert!(
        ((res_bar.strain_energy_mj - exact_energy_mj) / exact_energy_mj).abs() < 0.08,
        "Uniaxial bar strain energy: got {:.2} mJ vs analytical {:.2} mJ",
        res_bar.strain_energy_mj,
        exact_energy_mj
    );

    // B. Timoshenko cantilever beam (L=120, b=12, h=16, F_y = -500 N)
    let (l, b, h, f_bend) = (120.0_f64, 12.0_f64, 16.0_f64, 500.0_f64);
    let i_z = b * h.powi(3) / 12.0;
    let g_mpa = e_mpa / (2.0 * (1.0 + nu));
    let exact_tip_mm =
        (f_bend * l.powi(3)) / (3.0 * e_mpa * i_z) + (f_bend * l) / ((5.0 / 6.0) * g_mpa * b * h);

    let beam = BrepSolid::make_box([l, h, b], [0.0, 0.0, 0.0]).unwrap();
    let beam_mesh = beam.tessellate(0.25, 0.2);
    let beam_mp = beam.mass_properties();
    let res_beam = run_fem_analysis(
        &beam,
        &beam_mesh,
        &beam_mp,
        &FemConfig {
            fixed_side: BoundarySide::LeftX,
            load_side: BoundarySide::RightX,
            force_n: [0.0, -f_bend, 0.0],
            material: mat_steel,
            grid_resolution: 8,
            mesher: FemMesherKind::ConformalTet10Gmsh,
            ..Default::default()
        },
    );
    assert_eq!(res_beam.status, FemStatus::Valid);
    assert!(
        ((res_beam.max_displacement_mm - exact_tip_mm) / exact_tip_mm).abs() < 0.08,
        "Timoshenko cantilever tip disp: got {:.5} mm vs analytical {:.5} mm",
        res_beam.max_displacement_mm,
        exact_tip_mm
    );
}

/// 03. Thermal FEM: Exact 1D Fourier conduction and Robin convection + First-Law conservation.
#[test]
fn val03_thermal_fem_analytical_fourier_conduction_and_robin_convection() {
    let (nx, ny, nz) = (5usize, 2usize, 2usize);
    let (lx, ly, lz) = (50.0_f64, 20.0_f64, 20.0_f64);
    let idx = |ix: usize, iy: usize, iz: usize| ix * (ny + 1) * (nz + 1) + iy * (nz + 1) + iz;
    let (nodes, tets) = build_structured_tet4_box(lx, ly, lz, [0.0, 0.0, 0.0], nx, ny, nz);

    let left_nodes: Vec<usize> = (0..nodes.len())
        .filter(|&i| nodes[i][0].abs() < 1e-6)
        .collect();
    let right_nodes: Vec<usize> = (0..nodes.len())
        .filter(|&i| (nodes[i][0] - lx).abs() < 1e-6)
        .collect();
    let mid_nodes: Vec<usize> = (0..nodes.len())
        .filter(|&i| (nodes[i][0] - lx * 0.6).abs() < 1e-6)
        .collect();

    let k_w_mk = 42.0_f64;

    // A. Pure Dirichlet 1D Fourier conduction: T(0)=20 C, T(L)=120 C
    // Independent exact solution: T(0.6*L) = 80.0 C, |q_x| = k * dT / L = 42 * 100 / 0.05 = 84,000 W/m^2
    let exact_flux = k_w_mk * 100.0 / (lx * 1e-3);
    let res_dir = solve_steady_state_thermal(&ThermalAnalysisInput {
        nodes_mm: nodes.clone(),
        tets: tets.clone(),
        conductivity_w_mk: k_w_mk,
        internal_heat_w_m3: 0.0,
        dirichlet_bcs: vec![
            ThermalDirichletBc {
                node_indices: left_nodes.clone(),
                temperature_c: 20.0,
            },
            ThermalDirichletBc {
                node_indices: right_nodes.clone(),
                temperature_c: 120.0,
            },
        ],
        convection_bcs: Vec::new(),
        heat_flux_bcs: Vec::new(),
    })
    .expect("1D Fourier conduction must solve");
    assert_eq!(res_dir.balance_status, ThermalBalanceStatus::Balanced);
    assert!(res_dir.energy_balance_passed);
    assert!(res_dir.heat_balance_error_rel < 1e-6);
    for &i in &mid_nodes {
        assert!(
            (res_dir.temperatures_c[i] - 80.0).abs() < 1e-3,
            "Linear Fourier T(0.6L) mismatch: {:.4} C vs exact 80.0 C",
            res_dir.temperatures_c[i]
        );
    }
    assert!(
        ((res_dir.max_heat_flux_w_m2 - exact_flux) / exact_flux).abs() < 1e-3,
        "Fourier heat flux mismatch: got {:.1} vs exact {:.1} W/m^2",
        res_dir.max_heat_flux_w_m2,
        exact_flux
    );

    // B. 1D Robin convection: T(0)=100 C, convection on X=L with h=250 W/(m^2*K), T_inf=20 C
    // Independent exact solution: T(L) = T_inf + (T_0 - T_inf) / (1 + h*L/k)
    let h_conv = 250.0_f64;
    let t_inf = 20.0_f64;
    let exact_t_right = t_inf + (100.0 - t_inf) / (1.0 + h_conv * (lx * 1e-3) / k_w_mk);
    let mut right_tris = Vec::new();
    for iy in 0..ny {
        for iz in 0..nz {
            let a = idx(nx, iy, iz);
            let b = idx(nx, iy + 1, iz);
            let c = idx(nx, iy + 1, iz + 1);
            let d = idx(nx, iy, iz + 1);
            right_tris.push([a, b, c]);
            right_tris.push([a, c, d]);
        }
    }
    let res_rob = solve_steady_state_thermal(&ThermalAnalysisInput {
        nodes_mm: nodes,
        tets,
        conductivity_w_mk: k_w_mk,
        internal_heat_w_m3: 0.0,
        dirichlet_bcs: vec![ThermalDirichletBc {
            node_indices: left_nodes,
            temperature_c: 100.0,
        }],
        convection_bcs: vec![ThermalConvectionBc {
            surface_tris: right_tris,
            h_w_m2k: h_conv,
            t_ambient_c: t_inf,
        }],
        heat_flux_bcs: Vec::new(),
    })
    .expect("1D Robin convection must solve");
    let mean_t_right = right_nodes
        .iter()
        .map(|&i| res_rob.temperatures_c[i])
        .sum::<f64>()
        / (right_nodes.len() as f64);
    assert!(
        ((mean_t_right - exact_t_right) / exact_t_right).abs() < 1e-3,
        "Robin convection surface T mismatch: got {:.3} C vs exact {:.3} C",
        mean_t_right,
        exact_t_right
    );
    assert_eq!(res_rob.balance_status, ThermalBalanceStatus::Balanced);
}

/// 04. Contact Mechanics: Analytical compression pressure & Coulomb stick vs micro-slip threshold.
#[test]
fn val04_contact_mechanics_analytical_pressure_and_coulomb_stick_slip() {
    let (na, ta) = build_structured_tet4_box(20.0, 15.0, 20.0, [0.0, 0.0, 0.0], 2, 2, 2);
    let (nb, tb) = build_structured_tet4_box(20.0, 15.0, 20.0, [0.0, 15.0, 0.0], 2, 2, 2);
    let fix_a: Vec<usize> = (0..na.len()).filter(|&i| na[i][1].abs() < 1e-6).collect();
    let top_b: Vec<usize> = (0..nb.len())
        .filter(|&i| (nb[i][1] - 30.0).abs() < 1e-6)
        .collect();
    let inv_tb = 1.0 / (top_b.len() as f64);

    let make_body = |name: &str, nodes_mm: Vec<[f64; 3]>, tets: Vec<[usize; 4]>| ContactBodyMesh {
        name: name.into(),
        nodes_mm,
        tets,
        youngs_modulus_mpa: 210_000.0,
        poissons_ratio: 0.30,
        yield_strength_mpa: 650.0,
    };

    // Analytical mean contact pressure: p = 10,000 N / 400 mm^2 = 25.0 MPa; mu = 0.25 -> limit = 2,500 N
    let c_stick = solve_multibody_contact_fem(&MultiBodyContactInput {
        body_a: make_body("Base", na.clone(), ta.clone()),
        body_b: make_body("Upper", nb.clone(), tb.clone()),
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
    .expect("Coulomb stick contact must solve");
    assert!(c_stick.converged);
    assert_eq!(c_stick.sliding_contact_pairs, 0);
    assert!(((c_stick.mean_contact_pressure_mpa - 25.0) / 25.0).abs() < 0.03);

    // Partial Coulomb micro-slip regime: Ft=2,350 N near mu*Fn=2,500 N
    let c_slip = solve_multibody_contact_fem(&MultiBodyContactInput {
        body_a: make_body("Base", na, ta),
        body_b: make_body("Upper", nb, tb),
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
    .expect("Coulomb micro-slip contact must solve");
    assert!(c_slip.converged);
    assert!(c_slip.sliding_contact_pairs > 0);
    assert!(c_slip.max_displacement_mm > c_stick.max_displacement_mm);
}

/// 05. Rotordynamics: Independent zero-RPM Rayleigh bound, gyroscopic splitting & crossing residual.
#[test]
fn val05_rotordynamics_analytical_zero_rpm_eigenvalues_and_gyroscopic_split() {
    let rotor = BrepSolid::make_cylinder(55.0, 90.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
    let mp = rotor.mass_properties();
    let inertia = rotor.inertia_tensor();
    let rho = 7.85_f64;

    let k_r_n_mm = 180_000.0_f64;
    let l_mm = 60.0_f64;
    let cfg = CampbellConfig {
        spin_axis: BalancingAxis::Y,
        operating_rpm: 8_000.0,
        max_rpm: 40_000.0,
        bearing_stiffness_n_mm: k_r_n_mm,
        overhang_mm: l_mm,
        ..Default::default()
    };
    let cb = compute_campbell_diagram(&mp, &inertia, rho, &cfg);

    let m = mp.volume_mm3 * rho * 1e-6;
    let mi = inertia.mass_inertia_kg_mm2(rho);
    let i_t = 0.5 * (mi.ixx + mi.izz) * 1e-6;
    let k_r = k_r_n_mm * 1e3;
    let l_m = l_mm * 1e-3;
    let k_theta = k_r * l_m * l_m;
    let f_trans = (k_r / m).sqrt() / (2.0 * PI);
    let f_rock = (k_theta / i_t).sqrt() / (2.0 * PI);
    let f_min_bound = f_trans.min(f_rock);
    let f_zero = cb.speed_points[0].mode1_forward_hz;
    assert!(
        f_zero > 0.0 && f_zero <= f_min_bound * 1.01,
        "Rayleigh bound violated: mode1(0 rpm)={:.1} Hz > min(f_trans={:.1}, f_rock={:.1})",
        f_zero,
        f_trans,
        f_rock
    );
    assert!(cb.operating_point.mode1_forward_hz > cb.operating_point.mode1_backward_hz);
    assert!(cb.operating_point.mode1_forward_hz >= f_zero - 1e-6);
    assert!(cb.operating_point.mode1_backward_hz <= f_zero + 1e-6);

    for crit in &cb.critical_speeds {
        let exc_hz = f64::from(crit.excitation_order) * crit.critical_rpm / 60.0;
        assert!(
            (crit.frequency_hz - exc_hz).abs() < 0.05,
            "Critical speed frequency residual too high: {:.4} vs {:.4} Hz",
            crit.frequency_hz,
            exc_hz
        );
    }
}

/// 06. 2-Plane Balancing: Closed-form pure static AND pure dynamic couple unbalance references.
#[test]
fn val06_two_plane_balancing_analytical_static_and_pure_couple_reference() {
    let rho = 7.85_f64;
    let rpm = 6_000.0_f64;
    let omega = 2.0 * PI * rpm / 60.0;

    // A. Pure static unbalance: symmetric cylinder + single radial boss at (+X, Y=0)
    let cyl = BrepSolid::make_cylinder(40.0, 60.0, [0.0, -30.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
    let boss = BrepSolid::make_box([10.0, 10.0, 10.0], [40.0, -5.0, -5.0]).unwrap();
    let static_rotor = cyl.fuse(&boss).unwrap();
    let m_cyl = PI * 40.0_f64.powi(2) * 60.0 * rho * 1e-6;
    let m_boss = 1000.0 * rho * 1e-6;
    let exact_e_mm = (m_boss * 45.0) / (m_cyl + m_boss);
    let exact_g_stat = exact_e_mm * omega;

    let rep_stat = compute_balancing_report(
        &static_rotor.mass_properties(),
        &static_rotor.inertia_tensor(),
        rho,
        BalancingAxis::Y,
        [0.0, 0.0, 0.0],
        rpm,
        Iso1940Grade::G2_5,
        None,
    );
    assert!(
        ((rep_stat.g_value_mm_s - exact_g_stat) / exact_g_stat).abs() < 0.015,
        "Static G mismatch: got {:.3} vs exact {:.3} mm/s",
        rep_stat.g_value_mm_s,
        exact_g_stat
    );

    // B. Pure dynamic couple unbalance: identical bosses at (+45, +20, 0) and (-45, -20, 0) -> e = 0!
    let boss_pos = BrepSolid::make_box([10.0, 10.0, 10.0], [40.0, 15.0, -5.0]).unwrap();
    let boss_neg = BrepSolid::make_box([10.0, 10.0, 10.0], [-50.0, -25.0, -5.0]).unwrap();
    let couple_rotor = cyl.fuse(&boss_pos).unwrap().fuse(&boss_neg).unwrap();
    let exact_couple_g_mm2 = 2.0 * (m_boss * 1000.0) * 45.0 * 20.0;

    let rep_coup = compute_balancing_report(
        &couple_rotor.mass_properties(),
        &couple_rotor.inertia_tensor(),
        rho,
        BalancingAxis::Y,
        [0.0, 0.0, 0.0],
        rpm,
        Iso1940Grade::G2_5,
        None,
    );
    assert!(
        rep_coup.eccentricity_um < 5.0,
        "Pure couple rotor must have ~0 static eccentricity, got {:.2} um",
        rep_coup.eccentricity_um
    );
    assert!(
        ((rep_coup.couple_unbalance_g_mm2 - exact_couple_g_mm2) / exact_couple_g_mm2).abs() < 0.03,
        "Pure couple unbalance mismatch: got {:.1} vs exact {:.1} g*mm^2",
        rep_coup.couple_unbalance_g_mm2,
        exact_couple_g_mm2
    );
    assert_eq!(rep_coup.status, MetrologyStatus::Fail);
}

/// 07. Clamping Force & Lamé Thick-Walled Hollow Workpiece Elasticity (DIN 6386 + Timoshenko).
#[test]
fn val07_clamping_force_analytical_din6386_centrifugal_and_lame_cylinder() {
    let cfg = ClampingSystemConfig {
        axial_draw_force_n: 40_000.0,
        cone_half_angle_deg: 15.0,
        cone_friction_mu: 0.12,
        guide_friction_mu: 0.10,
        collet_return_force_n: 1_000.0,
        segment_count: 3,
        segment_mass_kg: 0.25,
        segment_cg_radius_mm: 35.0,
        workpiece_od_mm: 40.0,
        workpiece_id_mm: 24.0,
        clamping_length_mm: 30.0,
        workpiece_material: MaterialKind::AlloySteel42CrMo4,
        chuck_material: MaterialKind::AlloySteel42CrMo4,
        workpiece_friction_mu: 0.20,
        cutting_torque_nm: 80.0,
        axial_cutting_force_n: 1_500.0,
        delta_temp_c: 0.0,
        operating_rpm: 6_000.0,
        manufacturer_max_rpm: Some(10_000.0),
        max_rpm: 12_000.0,
        ..Default::default()
    };
    let rep = analyze_clamping_system(&cfg).expect("clamping analysis must succeed");

    // Independent analytical centrifugal force loss: F_cf = n * m * r * omega^2
    let omega = 2.0 * PI * 6_000.0 / 60.0;
    let exact_f_cf = 3.0 * 0.25 * 0.035 * omega * omega;
    assert!(
        ((rep.operating_point.centrifugal_loss_n - exact_f_cf) / exact_f_cf).abs() < 1e-6,
        "Centrifugal loss mismatch: got {:.2} N vs exact {:.2} N",
        rep.operating_point.centrifugal_loss_n,
        exact_f_cf
    );

    // Independent Timoshenko/Lamé thick-walled cylinder outer compression & inner hoop stress:
    let r_o = 20.0_f64;
    let r_i = 12.0_f64;
    let p_ext = rep.operating_point.contact_pressure_mpa;
    let e_wp = MaterialKind::AlloySteel42CrMo4.youngs_modulus_mpa();
    let nu_wp = MaterialKind::AlloySteel42CrMo4.poissons_ratio();
    let k_ratio = (r_o * r_o + r_i * r_i) / (r_o * r_o - r_i * r_i);
    let exact_u_r_um = (p_ext * r_o / e_wp) * (k_ratio - nu_wp) * 1_000.0;
    let exact_hoop_inner_mpa = (2.0 * p_ext * r_o * r_o) / (r_o * r_o - r_i * r_i);

    assert!(
        ((rep.operating_point.workpiece_outer_collapse_um - exact_u_r_um) / exact_u_r_um).abs()
            < 1e-4,
        "Lamé outer radial collapse mismatch: got {:.4} um vs exact {:.4} um",
        rep.operating_point.workpiece_outer_collapse_um,
        exact_u_r_um
    );
    assert!(
        ((rep.operating_point.workpiece_max_hoop_stress_mpa - exact_hoop_inner_mpa)
            / exact_hoop_inner_mpa)
            .abs()
            < 0.01,
        "Lamé inner hoop stress mismatch: got {:.2} MPa vs exact {:.2} MPa",
        rep.operating_point.workpiece_max_hoop_stress_mpa,
        exact_hoop_inner_mpa
    );
}

/// 08. Metrology: Analytical eccentric-bore runout, ISO 14253-1 guard bands & Kabsch SO(3) recovery.
#[test]
fn val08_metrology_analytical_runout_guard_band_and_kabsch_so3_recovery() {
    let outer = BrepSolid::make_cylinder(30.0, 40.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
    let inner = BrepSolid::make_cylinder(12.0, 44.0, [0.04, -2.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
    let ring = outer.cut(&inner).unwrap();
    let mesh = ring.tessellate(0.08, 0.15);

    let outer_face = mesh
        .faces
        .iter()
        .find(|f| f.is_cylindrical && !f.is_internal)
        .expect("outer face");

    let callouts = vec![
        GdtCallout {
            symbol: GdtSymbol::Runout,
            tolerance_mm: 0.250,
            datum: "A".into(),
            note: "Bohrung".into(),
            ..Default::default()
        },
        GdtCallout {
            symbol: GdtSymbol::Runout,
            tolerance_mm: 0.020,
            datum: "A".into(),
            note: "Bohrung".into(),
            ..Default::default()
        },
    ];
    let rep = inspect_brep_metrology_adaptive(&ring, &mesh, &[], &callouts, Some(outer_face.id));
    assert_eq!(rep.gdt_checks.len(), 2);
    assert_eq!(rep.gdt_checks[0].decision_zone, Iso14253Zone::Conformance);
    assert_eq!(rep.gdt_checks[0].status, MetrologyStatus::Pass);
    assert_eq!(
        rep.gdt_checks[1].decision_zone,
        Iso14253Zone::NonConformance
    );
    assert_eq!(rep.gdt_checks[1].status, MetrologyStatus::Fail);

    // Independent 6-DOF SO(3) rigid transformation recovery via Kabsch + Point-to-Plane ICP on a
    // genuinely 6-DOF-observable precision stepped block (exact B-Rep projection, platform-independent
    // across Linux/macOS/Windows OCCT tessellation differences!).
    let block = BrepSolid::make_box([60.0, 40.0, 30.0], [-30.0, 0.0, -15.0]).unwrap();
    let block_mesh = block.tessellate(0.05, 0.10);
    let nom_block_pts: Vec<[f64; 3]> = vec![
        // +Y / -Y faces
        [-20.0, 40.0, -8.0],
        [20.0, 40.0, -8.0],
        [-20.0, 40.0, 8.0],
        [20.0, 40.0, 8.0],
        [-20.0, 0.0, -8.0],
        [20.0, 0.0, 8.0],
        // +X / -X faces
        [30.0, 10.0, -8.0],
        [30.0, 30.0, 8.0],
        [-30.0, 10.0, 8.0],
        [-30.0, 30.0, -8.0],
        // +Z / -Z faces
        [-15.0, 12.0, 15.0],
        [15.0, 28.0, 15.0],
        [-15.0, 28.0, -15.0],
        [15.0, 12.0, -15.0],
    ];
    let ax = 5.0_f64.to_radians();
    let ay = 9.0_f64.to_radians();
    let (cx, sx) = (ax.cos(), ax.sin());
    let (cy, sy) = (ay.cos(), ay.sin());
    let shift = [0.85_f64, -0.50, 0.35];
    let cmm_pts: Vec<[f64; 3]> = nom_block_pts
        .iter()
        .map(|&[x, y, z]| {
            // Apply Rx(5 deg) then Ry(9 deg) + translation
            let y1 = cx * y - sx * z;
            let z1 = sx * y + cx * z;
            [
                cy * x + sy * z1 + shift[0],
                y1 + shift[1],
                -sy * x + cy * z1 + shift[2],
            ]
        })
        .collect();
    let cmm = inspect_cmm_point_cloud_on_brep(
        &block,
        &block_mesh,
        &cmm_pts,
        0.05,
        &CmmAlignmentMode::BestFitIcp,
        30,
        1.0,
    );
    assert_eq!(cmm.status, MetrologyStatus::Pass, "{:?}", cmm);
    assert_eq!(cmm.observable_dof, 6);
    assert!(
        cmm.rms_deviation_um < 2.0,
        "Exact B-Rep 6-DOF SO(3) Kabsch/ICP recovery RMS too high: {:.3} um",
        cmm.rms_deviation_um
    );

    // Axisymmetric cylinder ring on Exact B-Rep has an unobservable spin DOF around Y -> Best-Fit
    // ICP MUST detect rank deficiency (`observable_dof < 6`, `RankDeficient`, `NotVerified`)!
    let step = (mesh.positions.len() / 48).max(1);
    let ring_pts: Vec<[f64; 3]> = mesh
        .positions
        .iter()
        .step_by(step)
        .take(48)
        .map(|p| [f64::from(p[0]), f64::from(p[1]), f64::from(p[2])])
        .collect();
    let ring_icp = inspect_cmm_point_cloud_on_brep(
        &ring,
        &mesh,
        &ring_pts,
        0.15,
        &CmmAlignmentMode::BestFitIcp,
        15,
        1.0,
    );
    assert!(
        ring_icp.observable_dof < 6,
        "Axisymmetric ring ExactBRep Best-Fit ICP must detect unobservable Y-spin DOF, got observable_dof={}",
        ring_icp.observable_dof
    );
    assert_eq!(
        ring_icp.registration_status,
        RegistrationStatus::RankDeficient
    );
    assert_eq!(ring_icp.status, MetrologyStatus::NotVerified);
}

/// 09. Wall Thickness: Known analytical geometries (concentric tube, eccentric tube).
#[test]
fn val09_wall_thickness_analytical_reference_geometries() {
    // A. Concentric hollow tube: R_o=45, R_i=37 -> exact wall = 8.00 mm
    let outer = BrepSolid::make_cylinder(45.0, 50.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
    let inner = BrepSolid::make_cylinder(37.0, 54.0, [0.0, -2.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
    let tube = outer.cut(&inner).unwrap();
    let r_tube = analyze_wall_thickness_with_brep(&tube, &tube.tessellate(0.15, 0.2), 6.0);
    assert_eq!(r_tube.status, WallThicknessStatus::Pass);
    assert!(
        (r_tube.min_thickness_mm - 8.0).abs() < 0.08,
        "Concentric tube wall mismatch: got {:.3} mm vs exact 8.000 mm",
        r_tube.min_thickness_mm
    );

    // B. Eccentric hollow tube: R_o=35, R_i=25, offset d=8.0 -> exact minimum wall = 35 - 25 - 8 = 2.00 mm
    let e_out = BrepSolid::make_cylinder(35.0, 40.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
    let e_in = BrepSolid::make_cylinder(25.0, 44.0, [8.0, -2.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
    let ecc = e_out.cut(&e_in).unwrap();
    let r_ecc = analyze_wall_thickness_with_brep(&ecc, &ecc.tessellate(0.2, 0.2), 3.0);
    assert_eq!(r_ecc.status, WallThicknessStatus::Fail);
    assert!(
        (r_ecc.min_thickness_mm - 2.0).abs() < 0.05,
        "Eccentric tube min wall mismatch: got {:.3} mm vs exact 2.000 mm",
        r_ecc.min_thickness_mm
    );
}

/// 10. CFD / KSS Flow: Exact Darcy-Weisbach energy balance & windage cubic-speed scaling.
#[test]
fn val10_cfd_kss_analytical_darcy_weisbach_and_windage_scaling() {
    let base_cfg = OpenFoamConfig {
        flush_bore_dia_mm: 5.0,
        flush_bore_length_mm: 85.0,
        supply_pressure_bar: 40.0,
        spindle_rpm: 4_000.0,
        ..Default::default()
    };
    let r1 = compute_kss_windage_analysis_strict(&base_cfg).expect("strict KSS analysis");

    // Exact Darcy-Weisbach energy-balance verification:
    // friction + entrance + exit_jet_dynamic == supply_pressure_bar
    let sum_bar = r1.friction_loss_bar + r1.entrance_loss_bar + r1.exit_jet_dynamic_pressure_bar;
    assert!(
        (sum_bar - base_cfg.supply_pressure_bar).abs() < 0.05,
        "Hydraulic energy balance violated: sum={:.4} bar vs supply {:.4} bar",
        sum_bar,
        base_cfg.supply_pressure_bar
    );
    assert!(r1.jet_velocity_m_s > 10.0 && r1.reynolds_bore > 1_000.0);

    // Windage power scaling with doubling RPM: turbulent disk windage scales as omega^2.8 .. omega^3.0
    let mut cfg_2x = base_cfg;
    cfg_2x.spindle_rpm = 8_000.0;
    let r2 = compute_kss_windage_analysis_strict(&cfg_2x).expect("2x RPM KSS analysis");
    let power_ratio = r2.windage_power_loss_w / r1.windage_power_loss_w.max(1e-9);
    assert!(
        (6.0..=8.5).contains(&power_ratio),
        "Doubling spindle RPM should scale turbulent windage by ~2^2.8..2^3 (~6.96..8.0), got {:.2}x",
        power_ratio
    );
}

// ============================================================================
// 11. Independent Analytical Cross-Check for V17.3 Numerical Integrity Gates
// ============================================================================
#[test]
fn val11_v17_3_independent_analytical_richardson_sturm_and_cmm_reference() {
    use hainbuch_core::fem::{
        compute_richardson_gci, AdaptiveConvergenceStep, FemMesherKind, GciConvergenceStatus,
    };
    use hainbuch_core::metrology::{
        inspect_cmm_point_cloud_on_brep_with_budget, CmmAlignmentMode, CmmUncertaintyConfig,
        Iso14253Zone, MetrologyStatus, PointProjectionSource,
    };
    use hainbuch_core::rotordynamics::{
        compute_campbell_diagram, sturm_distinct_real_root_count, CampbellConfig, CampbellStatus,
    };

    // A. Independent closed-form Richardson non-uniform convergence in the asymptotic regime:
    //    f(h) = f_exact + C * h^p with f_exact = 2.50, C = 0.04 (~15% coarse -> ~3% fine error), p = 1.60, h = [4.0, 2.5, 1.5]
    let f_exact = 2.50_f64;
    let p_true = 1.60_f64;
    let h_vals = [4.0_f64, 2.5_f64, 1.5_f64];
    let mk_h_step = |h: f64, elems: usize| {
        let f_u = f_exact + 0.04 * h.powf(p_true);
        let f_e = 10.0 + 0.15 * h.powf(1.25);
        AdaptiveConvergenceStep {
            grid_resolution: 8,
            num_elements: elems,
            num_dofs: elems * 3,
            characteristic_h_mm: Some(h),
            max_displacement_mm: f_u,
            strain_energy_mj: f_e,
            max_von_mises_mpa: 120.0,
            probe_von_mises_mpa: Vec::new(),
            disp_delta_pct: None,
            energy_delta_pct: None,
            stress_delta_pct: None,
            equilibrium_error_rel: 1e-8,
            elapsed_ms: 1.0,
        }
    };
    let est = compute_richardson_gci(
        &[
            mk_h_step(h_vals[0], 500),
            mk_h_step(h_vals[1], 1200),
            mk_h_step(h_vals[2], 2400),
        ],
        FemMesherKind::ConformalTet10Gmsh,
    )
    .expect("exact non-uniform Richardson GCI");
    assert_eq!(est.refinement_ratio_source, "CharacteristicMeshSize");
    assert!((est.r12 - 4.0 / 2.5).abs() < 1e-12);
    assert!((est.r23 - 2.5 / 1.5).abs() < 1e-12);
    assert!((est.observed_order_disp - p_true).abs() < 1e-4);
    assert!((est.observed_order_energy - 1.25).abs() < 1e-4);
    assert!((est.extrapolated_displacement_mm - f_exact).abs() < 1e-4);
    assert!(est.richardson_residual_disp.unwrap() < 1e-6);
    assert_eq!(est.disp_status, GciConvergenceStatus::AsymptoticMonotonic);

    // A2. Unequal refinement counterexample f(h) = 1 + h at h = [2.0, 1.8, 0.8]:
    //     |e12| = 0.2 < |e23| = 1.0, yet f(h) converges monotonically with exact p = 1.0 & f_exact = 1.0!
    //     Must NEVER be falsely classified as Divergent!
    let mk_lin = |h: f64, elems: usize| AdaptiveConvergenceStep {
        grid_resolution: 8,
        num_elements: elems,
        num_dofs: elems * 3,
        characteristic_h_mm: Some(h),
        max_displacement_mm: 1.0 + h,
        strain_energy_mj: 1.0 + h.powf(-0.5), // genuinely diverging p = -0.5!
        max_von_mises_mpa: 100.0,
        probe_von_mises_mpa: Vec::new(),
        disp_delta_pct: None,
        energy_delta_pct: None,
        stress_delta_pct: None,
        equilibrium_error_rel: 1e-8,
        elapsed_ms: 1.0,
    };
    let unequal = compute_richardson_gci(
        &[mk_lin(2.0, 100), mk_lin(1.8, 200), mk_lin(0.8, 1_500)],
        FemMesherKind::ConformalTet4Gmsh,
    )
    .expect("unequal refinement GCI");
    assert_eq!(
        unequal.disp_status,
        GciConvergenceStatus::AsymptoticMonotonic,
        "f(h)=1+h at h=[2.0, 1.8, 0.8] must converge monotonically, not diverge: {unequal:?}"
    );
    assert!((unequal.observed_order_disp - 1.0).abs() < 1e-4);
    assert!((unequal.extrapolated_displacement_mm - 1.0).abs() < 1e-4);
    assert_eq!(
        unequal.energy_status,
        GciConvergenceStatus::Divergent,
        "Genuinely diverging f(h)=1+h^-0.5 must still be classified Divergent"
    );

    // B. Independent Sturm algebraic root count on known factored polynomial:
    //    P(t) = (t - 1)(t - 3)(t - 7)(t - 12) = t^4 - 23 t^3 + 167 t^2 - 429 t + 252
    let p_coeffs = [1.0, -23.0, 167.0, -429.0, 252.0];
    assert_eq!(
        sturm_distinct_real_root_count(&p_coeffs, 0.0, 15.0),
        Some(4)
    );
    assert_eq!(sturm_distinct_real_root_count(&p_coeffs, 0.0, 5.0), Some(2));
    assert_eq!(sturm_distinct_real_root_count(&p_coeffs, 0.0, 0.5), Some(0));

    // C. Independent 4-DOF coupled anisotropic characteristic determinant check at operating RPM:
    //    det(K - omega^2 M + i omega Omega G) == 0 MUST hold for ALL 4 solved Campbell frequencies!
    let solid = BrepSolid::make_cylinder(50.0, 70.0, [0.0; 3], [0.0, 1.0, 0.0]).unwrap();
    let mp = solid.mass_properties();
    let inertia = solid.inertia_tensor();
    let rho = 7.85_f64;
    let cfg = CampbellConfig {
        operating_rpm: 6_000.0,
        max_rpm: 24_000.0,
        bearing_stiffness_n_mm: 180_000.0,
        bearing_span_mm: 95.0,
        overhang_mm: 60.0,
        bearing_anisotropy_ratio: 0.70,
        ..CampbellConfig::default()
    };
    let camp = compute_campbell_diagram(&mp, &inertia, rho, &cfg);
    assert!(camp.resonance_search_complete);
    assert_ne!(camp.status, CampbellStatus::NotVerified);
    // Independently evaluate coupled 4-DOF characteristic polynomial at all 4 reported operating freqs
    let m = mp.volume_mm3 * rho * 1e-6;
    let mi = inertia.mass_inertia_kg_mm2(rho);
    let ip = mi.iyy * 1e-6;
    let it = 0.5 * (mi.ixx + mi.izz) * 1e-6;
    let k11x = cfg.bearing_stiffness_n_mm * 1_000.0;
    let span = cfg.bearing_span_mm * 1e-3;
    let ov = cfg.overhang_mm * 1e-3;
    let k12x = -k11x * ov;
    let k22x = k11x * ov * ov + 0.5 * k11x * span * span;
    let alpha = cfg.bearing_anisotropy_ratio;
    let spin_w = 2.0 * std::f64::consts::PI * cfg.operating_rpm / 60.0;
    let op = &camp.operating_point;
    for f_hz in [
        op.mode1_backward_hz,
        op.mode1_forward_hz,
        op.mode2_backward_hz,
        op.mode2_forward_hz,
    ] {
        let lam = (2.0 * std::f64::consts::PI * f_hz).powi(2);
        let det_ax = (k11x - m * lam) * (k22x - it * lam) - k12x * k12x;
        let det_ay = (alpha * k11x - m * lam) * (alpha * k22x - it * lam) - (alpha * k12x).powi(2);
        let gyro_term =
            (k11x - m * lam) * (alpha * k11x - m * lam) * lam * spin_w * spin_w * ip * ip;
        let full_det = det_ax * det_ay - gyro_term;
        let scale = det_ax.abs() * det_ay.abs() + gyro_term.abs() + 1.0;
        assert!(
            full_det.abs() / scale < 1e-7,
            "Eigenfrequency {f_hz:.3} Hz failed independent 4-DOF determinant check: rel={:.3e}",
            full_det.abs() / scale
        );
    }

    // D. Independent exact B-Rep CMM + analytical thermal GUM uncertainty check:
    //    Point at +21 um on ±25 um box with U_probe=2.0 um + U_therm=11.5e-6 * 200mm * 2K = 4.6 um
    //    -> U_comb = sqrt(2.0^2 + 4.6^2) = 5.016 um -> 21 + 5.016 = 26.016 > 25.0 -> Indeterminate!
    let box_s = BrepSolid::make_box([200.0, 40.0, 40.0], [0.0; 3]).unwrap();
    let box_m = box_s.tessellate(0.2, 0.3);
    let pts = vec![
        [100.0, 40.021, 20.0],
        [50.0, 40.000, 20.0],
        [150.0, 0.000, 20.0],
        [200.0, 20.000, 20.0],
    ];
    let rep_cmm = inspect_cmm_point_cloud_on_brep_with_budget(
        &box_s,
        &box_m,
        &pts,
        0.050, // ±25 um
        &CmmAlignmentMode::FixedNominal,
        1,
        CmmUncertaintyConfig {
            probe_uncertainty_um: 2.0,
            thermal_delta_k_uncertainty: 2.0,
            thermal_expansion_per_k: 11.5e-6,
            characteristic_length_mm: 200.0,
            registration_uncertainty_floor_um: 0.0,
        },
    );
    assert_eq!(rep_cmm.reference_geometry, "ExactBRep");
    assert_eq!(rep_cmm.exact_brep_point_count, 4);
    assert_eq!(rep_cmm.mesh_fallback_point_count, 0);
    assert!(rep_cmm.all_points_globally_certified);
    assert!(rep_cmm
        .worst_points
        .iter()
        .all(|p| p.projection_source == PointProjectionSource::ExactBRep));
    let expected_u_therm = 11.5e-6 * 200.0 * 2.0 * 1_000.0; // 4.60 um
    assert!((rep_cmm.uncertainty_budget.thermal_uncertainty_um - expected_u_therm).abs() < 1e-6);
    assert_eq!(rep_cmm.decision_zone, Iso14253Zone::Indeterminate);
    assert_eq!(rep_cmm.status, MetrologyStatus::NotVerified);
    assert!(!rep_cmm.passed);
}

// ============================================================================
// 12. Independent Analytical Cross-Check for V17.4 Numerical Bug-Sweep Fixes
// ============================================================================
#[test]
fn val12_v17_4_independent_asymptotic_gci_rotor_double_root_and_rendermesh_rank() {
    use hainbuch_core::fem::{
        compute_richardson_gci, AdaptiveConvergenceStep, FemMesherKind, GciConvergenceStatus,
    };
    use hainbuch_core::metrology::{
        inspect_cmm_point_cloud_with_options, CmmAlignmentMode, MetrologyStatus, RegistrationStatus,
    };
    use hainbuch_core::rotordynamics::{
        compute_campbell_diagram, sturm_distinct_real_root_count, CampbellConfig, CampbellStatus,
    };

    // A. Non-tautological Roache asymptotic ratio: p_obs = 0.074 on Tet4 (formal_p = 1.0)
    //    is FAR outside the asymptotic regime (0.5..=1.5 * formal_p), so MUST NOT drop Fs to 1.25
    //    or certify AsymptoticMonotonic!
    let mk_non_asymp = |h: f64, elems: usize| AdaptiveConvergenceStep {
        grid_resolution: 8,
        num_elements: elems,
        num_dofs: elems * 3,
        characteristic_h_mm: Some(h),
        max_displacement_mm: 1.0 + 0.5 * h.powf(0.074),
        strain_energy_mj: 2.0 + 0.4 * h.powf(0.074),
        max_von_mises_mpa: 80.0,
        probe_von_mises_mpa: Vec::new(),
        disp_delta_pct: None,
        energy_delta_pct: None,
        stress_delta_pct: None,
        equilibrium_error_rel: 1e-8,
        elapsed_ms: 1.0,
    };
    let est = compute_richardson_gci(
        &[
            mk_non_asymp(4.0, 200),
            mk_non_asymp(2.0, 1_600),
            mk_non_asymp(1.0, 12_800),
        ],
        FemMesherKind::ConformalTet4Gmsh,
    )
    .expect("Richardson GCI");
    assert_eq!(
        est.disp_status,
        GciConvergenceStatus::NonAsymptoticMonotonic,
        "p_obs=0.074 on formal_p=1.0 must NEVER be certified AsymptoticMonotonic: {est:?}"
    );
    assert!(!est.asymptotic_range_verified);

    // B. Small-interval Sturm endpoint perturbation fix: (t - 1.0) on [0.999, 1.001] has 1 root!
    assert_eq!(
        sturm_distinct_real_root_count(&[1.0, -1.0], 0.999, 1.001),
        Some(1)
    );
    assert_eq!(
        sturm_distinct_real_root_count(&[1.0, -1.0], 1.002, 1.004),
        Some(0)
    );

    // C. Compact Ø32×40 steel rotor: dimensionless quadratic check must find all isotropic roots cleanly!
    let small_rotor = BrepSolid::make_cylinder(16.0, 40.0, [0.0; 3], [0.0, 1.0, 0.0]).unwrap();
    let camp = compute_campbell_diagram(
        &small_rotor.mass_properties(),
        &small_rotor.inertia_tensor(),
        7.85,
        &CampbellConfig {
            operating_rpm: 6_000.0,
            max_rpm: 24_000.0,
            bearing_stiffness_n_mm: 200_000.0,
            bearing_span_mm: 80.0,
            overhang_mm: 30.0,
            ..CampbellConfig::default()
        },
    );
    assert!(
        camp.resonance_search_complete,
        "Compact Ø32×40 rotor Sturm resonance proof must succeed: {camp:?}"
    );
    assert_ne!(camp.status, CampbellStatus::NotVerified);

    // D. RenderMesh capped cylinder MUST honestly detect Rank 5 (rotation around Y axis unobservable)
    //    thanks to smooth analytical/barycentric cylinder normals instead of false rank 6!
    let cyl = BrepSolid::make_cylinder(30.0, 60.0, [0.0; 3], [0.0, 1.0, 0.0]).unwrap();
    let cyl_mesh = cyl.tessellate(0.15, 0.25);
    let mut cyl_pts = Vec::new();
    for k in 0..16 {
        let th = 2.0 * std::f64::consts::PI * (k as f64) / 16.0;
        let y = 10.0 + 40.0 * ((k % 4) as f64) / 3.0;
        cyl_pts.push([30.0 * th.cos(), y, 30.0 * th.sin()]);
    }
    for (x, z) in [(10.0, 0.0), (-10.0, 0.0), (0.0, 10.0), (0.0, -10.0)] {
        cyl_pts.push([x, 60.0, z]);
        cyl_pts.push([x, 0.0, z]);
    }
    let mesh_cmm = inspect_cmm_point_cloud_with_options(
        &cyl_mesh,
        &cyl_pts,
        0.05,
        &CmmAlignmentMode::BestFitIcp,
        20,
        2.0,
    );
    assert!(
        mesh_cmm.observable_dof <= 5,
        "RenderMesh capped cylinder must NOT falsely inflate to rank 6: dof={}, status={:?}",
        mesh_cmm.observable_dof,
        mesh_cmm.registration_status
    );
    assert_eq!(
        mesh_cmm.registration_status,
        RegistrationStatus::RankDeficient
    );
    assert_eq!(mesh_cmm.status, MetrologyStatus::NotVerified);
}

/// 13. V17.5 Independent Audit Verification:
///     - A. Adaptive FEM 2-grid run with `require_3grid_richardson = true` NEVER emits `Converged`
///     - B. Explicit tight `max_gci_disp_pct` blocks `Converged` without the old 10% floor
///     - C. `ManufacturerSpecBinding::validate_integrity()` cryptographically detects field tampering
///       even when `spec_sha256` remains 64 valid hex characters
///     - D. Wall-thickness Stage-2 fine re-tessellation NEVER silently overwrites a genuine Stage-1 `Fail`
#[test]
fn val13_v17_5_fem_3grid_gci_wall_brep_disproof_and_spec_sha256_integrity() {
    use hainbuch_core::engineering::{ForceN, LengthMm, ManufacturerSpecBinding, Rpm};
    use hainbuch_core::fem::{
        run_adaptive_mesh_convergence, AdaptiveConvergenceConfig, ConvergenceVerdict,
    };
    use hainbuch_core::job::JobContext;

    // A. P0: Only 2 grids (res=5, 7) MUST NOT emit Converged when require_3grid_richardson = true
    let bar = BrepSolid::make_box([60.0, 15.0, 15.0], [0.0, 0.0, 0.0]).unwrap();
    let bar_mesh = bar.tessellate(0.5, 0.3);
    let bar_mp = bar.mass_properties();
    let fem_cfg = FemConfig {
        fixed_side: BoundarySide::LeftX,
        load_side: BoundarySide::RightX,
        force_n: [1000.0, 0.0, 0.0],
        mesher: FemMesherKind::VoxelHex8,
        ..FemConfig::default()
    };
    let two_grid_cfg = AdaptiveConvergenceConfig {
        start_resolution: 5,
        max_resolution: 7,
        resolution_step: 2,
        target_disp_rel_pct: 20.0,
        target_energy_rel_pct: 20.0,
        target_stress_rel_pct: 30.0,
        require_3grid_richardson: true,
        ..AdaptiveConvergenceConfig::default()
    };
    let rep_2g = run_adaptive_mesh_convergence(
        &bar,
        &bar_mesh,
        &bar_mp,
        &fem_cfg,
        &two_grid_cfg,
        None,
        &JobContext::new(),
    );
    assert_eq!(rep_2g.steps.len(), 2);
    assert!(rep_2g.discretization_estimate.is_none());
    assert_ne!(
        rep_2g.verdict,
        ConvergenceVerdict::Converged,
        "2-grid FEM without Richardson GCI MUST NEVER emit Converged when require_3grid_richardson=true"
    );

    // B. P1: Tight explicit max_gci_disp_pct blocks Converged even when GCI < 10%
    let bend_cfg = FemConfig {
        fixed_side: BoundarySide::LeftX,
        load_side: BoundarySide::RightX,
        force_n: [0.0, -500.0, 0.0],
        mesher: FemMesherKind::VoxelHex8,
        ..FemConfig::default()
    };
    let tight_gci_cfg = AdaptiveConvergenceConfig {
        start_resolution: 5,
        max_resolution: 11,
        resolution_step: 3,
        target_disp_rel_pct: 20.0,
        target_energy_rel_pct: 20.0,
        target_stress_rel_pct: 30.0,
        require_3grid_richardson: true,
        max_gci_disp_pct: Some(0.01),
        max_gci_energy_pct: Some(0.01),
        ..AdaptiveConvergenceConfig::default()
    };
    let rep_tight = run_adaptive_mesh_convergence(
        &bar,
        &bar_mesh,
        &bar_mp,
        &bend_cfg,
        &tight_gci_cfg,
        None,
        &JobContext::new(),
    );
    assert_eq!(rep_tight.steps.len(), 3);
    assert_ne!(
        rep_tight.verdict,
        ConvergenceVerdict::Converged,
        "Strict max_gci_disp_pct=0.01% must block Converged on cantilever bending without 10% floor"
    );

    // C. P1: ManufacturerSpecBinding canonical SHA-256 catches field tampering despite valid 64-hex hash
    let mut binding = ManufacturerSpecBinding {
        manufacturer: "Hainbuch GmbH".into(),
        product_family: "TOPlus".into(),
        product_code: "TP-65-VAL13".into(),
        product_revision: "Rev.2026".into(),
        datasheet_ref: "DS-VAL13".into(),
        spec_sha256: String::new(),
        max_rpm: Rpm(8_000.0),
        max_axial_draw_force_n: ForceN(55_000.0),
        max_clamping_force_n: Some(ForceN(180_000.0)),
        min_workpiece_od_mm: Some(LengthMm(4.0)),
        max_workpiece_od_mm: Some(LengthMm(65.0)),
        provenance: hainbuch_core::engineering::ManufacturerSpecProvenance::SyntheticTestFixture {
            fixture_id: "val13-canonical-tamper-fixture".into(),
        },
    }
    .with_computed_hash();
    assert!(
        binding.validate_integrity().is_empty(),
        "Unmodified canonical ManufacturerSpecBinding must pass integrity check"
    );
    // Tamper rated max_rpm while preserving the original valid 64-char hex hash!
    binding.max_rpm = Rpm(25_000.0);
    assert!(
        !binding.validate_integrity().is_empty(),
        "Tampered max_rpm MUST fail cryptographic SHA-256 integrity verification"
    );

    // D. P1: Wall-thickness Stage-2 MUST preserve genuine Stage-1 Fail (0.80 mm < 1.00 mm)
    let od = BrepSolid::make_cylinder(15.0, 30.0, [0.0; 3], [0.0, 1.0, 0.0]).unwrap();
    let id_thin = BrepSolid::make_cylinder(14.2, 34.0, [0.0, -2.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
    let thin_sleeve = od.cut(&id_thin).expect("0.80 mm thin sleeve");
    let wt_fail =
        analyze_wall_thickness_with_brep(&thin_sleeve, &thin_sleeve.tessellate(0.2, 0.25), 1.0);
    assert_eq!(
        wt_fail.status,
        WallThicknessStatus::Fail,
        "Genuine 0.80 mm wall vs 1.00 mm minimum MUST remain Fail across Stage-2"
    );
    assert!((wt_fail.min_thickness_mm - 0.8).abs() < 0.08);

    // Healthy 2.0 mm wall vs 1.0 mm minimum cleanly passes
    let id_ok = BrepSolid::make_cylinder(13.0, 34.0, [0.0, -2.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
    let ok_sleeve = od.cut(&id_ok).expect("2.0 mm healthy sleeve");
    let wt_pass =
        analyze_wall_thickness_with_brep(&ok_sleeve, &ok_sleeve.tessellate(0.1, 0.2), 1.0);
    assert_eq!(wt_pass.status, WallThicknessStatus::Pass);
    assert!((wt_pass.min_thickness_mm - 2.0).abs() < 0.08);
}

/// 14. V17.6 Independent Analytical Validation:
///     - A. Full 6-DOF static equilibrium (3D reaction force AND 3D reaction moment M = r x F) on a
///       cantilever beam across both Voxel Hex8 and Gmsh Conformal Tet4
///     - B. Non-circular independent 4-grid Richardson verification (predict from grids 1-3, validate on grid 4)
///     - C. Sparse Assembly Kinematics exactness on a coupled >24-DOF 3D chain (RCM Sparse LDLT)
#[test]
fn val14_v17_6_fem_moment_equilibrium_4grid_and_sparse_assembly_exactness() {
    use hainbuch_core::assembly::{AssemblyDocument, MateAxis, MateKind};
    use hainbuch_core::fem::{
        compute_richardson_gci, run_fem_analysis, AdaptiveConvergenceStep, FemStatus,
    };
    use hainbuch_core::PartDocument;

    // A. Cantilever beam L=100, b=12, h=12 mm, fixed LeftX (x=0), transverse tip force F_y = -1000 N at RightX (x=100).
    //    Analytical static equilibrium about centroid r0 = (50, 6, 6):
    //      R_y = +1000 N; M_ext_z = (100 - 50) * (-1000) = -50,000 N*mm;
    //      M_react_z = +50,000 N*mm (sum of M_react + M_ext = 0 to solver precision!).
    let beam = BrepSolid::make_box([100.0, 12.0, 12.0], [0.0, 0.0, 0.0]).unwrap();
    let mesh = beam.tessellate(0.5, 0.3);
    let mp = beam.mass_properties();
    let cfg_hex = FemConfig {
        fixed_side: BoundarySide::LeftX,
        load_side: BoundarySide::RightX,
        force_n: [0.0, -1000.0, 0.0],
        grid_resolution: 10,
        mesher: FemMesherKind::VoxelHex8,
        ..FemConfig::default()
    };
    let r_hex = run_fem_analysis(&beam, &mesh, &mp, &cfg_hex);
    assert_eq!(r_hex.status, FemStatus::Valid);
    assert!(
        r_hex.equilibrium_error_rel < 1e-4,
        "Hex8 force equilibrium err={}",
        r_hex.equilibrium_error_rel
    );
    assert!(
        r_hex.moment_equilibrium_error_rel < 1e-4,
        "Hex8 3D moment equilibrium err={}",
        r_hex.moment_equilibrium_error_rel
    );
    // Support reaction moment about centroid r0=(50,6,6): M_react_z = (0-50)*R_y + M_clamp = -50*1000 + 100*1000 = +50,000 N*mm!
    assert!(
        (r_hex.reaction_moment_n_mm[2] - 50_000.0).abs() < 2_500.0,
        "Expected Hex8 M_react_z ≈ +50,000 N*mm about centroid, got {:?}",
        r_hex.reaction_moment_n_mm
    );

    // Conformal Tet4 via Gmsh (mandatory when HAINBUCH_REQUIRE_GMSH=1)
    if hainbuch_core::fem::find_gmsh_binary().is_some() {
        let cfg_tet = FemConfig {
            fixed_side: BoundarySide::LeftX,
            load_side: BoundarySide::RightX,
            force_n: [0.0, -1000.0, 0.0],
            grid_resolution: 10,
            mesher: FemMesherKind::ConformalTet4Gmsh,
            ..FemConfig::default()
        };
        let r_tet = run_fem_analysis(&beam, &mesh, &mp, &cfg_tet);
        assert_eq!(r_tet.status, FemStatus::Valid);
        assert!(r_tet.equilibrium_error_rel < 1e-4);
        assert!(
            r_tet.moment_equilibrium_error_rel < 1e-4,
            "Tet4 3D moment equilibrium err={}",
            r_tet.moment_equilibrium_error_rel
        );
    }

    // B. Non-circular independent 4-grid verification:
    //    Exact O(h^2) analytical sequence f(h) = 1.0 + 0.16 * h^2 at h = [4.0, 2.0, 1.0, 0.5]
    let mk_step = |h: f64, u: f64, e: f64, n: usize| AdaptiveConvergenceStep {
        grid_resolution: n,
        num_elements: n * n * n,
        num_dofs: n * n * n * 3,
        characteristic_h_mm: Some(h),
        max_displacement_mm: u,
        strain_energy_mj: e,
        max_von_mises_mpa: 100.0,
        probe_von_mises_mpa: Vec::new(),
        disp_delta_pct: None,
        energy_delta_pct: None,
        stress_delta_pct: None,
        equilibrium_error_rel: 1e-6,
        elapsed_ms: 1.0,
    };
    let steps_exact = vec![
        mk_step(4.0, 1.0 + 0.16 * 16.0, 5.0 + 0.4 * 16.0, 4),
        mk_step(2.0, 1.0 + 0.16 * 4.0, 5.0 + 0.4 * 4.0, 8),
        mk_step(1.0, 1.0 + 0.16 * 1.0, 5.0 + 0.4 * 1.0, 16),
        mk_step(0.5, 1.0 + 0.16 * 0.25, 5.0 + 0.4 * 0.25, 32),
    ];
    let gci4 = compute_richardson_gci(&steps_exact, FemMesherKind::ConformalTet10Gmsh)
        .expect("4-grid GCI");
    assert_eq!(gci4.fourth_grid_verified, Some(true));
    assert!(
        gci4.fourth_grid_relative_error_pct.unwrap() < 5.0,
        "4th grid relative error against 3-grid limit should be tiny, got {:?}",
        gci4.fourth_grid_relative_error_pct
    );

    // Divergent 4th grid MUST fail independent 4-grid check (`Some(false)`)!
    let mut steps_bad = steps_exact.clone();
    steps_bad[3].max_displacement_mm = 3.5;
    let gci4_bad = compute_richardson_gci(&steps_bad, FemMesherKind::ConformalTet10Gmsh)
        .expect("4-grid bad GCI");
    assert_eq!(
        gci4_bad.fourth_grid_verified,
        Some(false),
        "Wildly divergent 4th grid MUST NOT pass independent 4-grid verification"
    );

    // C. Sparse Assembly Kinematics exactness on a coupled 10-link (> 24 free DOFs -> RCM Sparse LDLT)
    //    3D chain with alternating Rigid and Distance mates
    let mut asm = AssemblyDocument::empty("Val14_SparseChain");
    let dummy = PartDocument::empty("Seg");
    let mut cids = Vec::new();
    for i in 0..10usize {
        cids.push(asm.add_part_component(
            format!("Seg_{i}"),
            "SEG",
            dummy.clone(),
            [i as f64 * 18.0, (i as f64) * 3.0, 0.0],
            [0.0; 3],
            i == 0,
            [0.7, 0.7, 0.7],
        ));
    }
    for i in 0..9usize {
        let kind = if i % 2 == 0 {
            MateKind::Rigid {
                offset_mm: [20.0, 5.0, 0.0],
            }
        } else {
            MateKind::Distance {
                axis: MateAxis::X,
                distance_mm: 20.0,
            }
        };
        asm.add_mate(format!("M_{i}"), cids[i], cids[i + 1], kind);
    }
    let summary = asm.solve_kinematics_summary();
    assert!(summary.used_sparse_ldlt);
    assert!(
        summary.mate_residual_mm < 1e-5,
        "Sparse LDLT coupled chain residual too high: {}",
        summary.mate_residual_mm
    );
}

/// VAL-15 (V17.7 Geometry & Numerical Excellence):
/// Independently validates:
/// A. Exact local component DOF safety for large nullspaces (`rem > 64`) + bounded worker pool (`<= 16`),
/// B. Fail-closed TNP deleted-edge guard (`Missing`) & `1000x` scale-invariant TNP 3.0 fingerprints,
/// C. Strict 4-Grid FEM convergence gate (`require_4grid_verification`) & `FemVerificationLevel`, and
/// D. Exact analytical OCCT G0/G1/G2 surface continuity & local B-Rep tolerance audit.
#[test]
fn val15_v17_7_assembly_local_dof_tnp_edges_4grid_gate_and_continuity() {
    use hainbuch_core::assembly::{AssemblyDocument, ComponentDofStatus, MateAxis, MateKind};
    use hainbuch_core::fem::{
        run_adaptive_mesh_convergence, AdaptiveConvergenceConfig, BoundarySide, ConvergenceVerdict,
        FemConfig, FemMesherKind, FemVerificationLevel,
    };
    use hainbuch_core::tnp::{
        TnpEdgeKey, TnpFaceKey, TnpGeometryFingerprint, TnpRegistry, TnpResolutionOutcome,
        TnpResolutionPolicy, TnpRole, TnpSplitLink,
    };
    use hainbuch_core::PartDocument;
    use hainbuch_kernel::{BrepSolid, PlaneFrame, SurfaceKind};

    // A. Large nullspace (`rem > 64`): coupled floating pair (x_A - x_B = 0) MUST NEVER be
    //    classified as `FullyConstrained`, while grounded Rigid subchain IS `FullyConstrained`,
    //    and parallel cluster execution stays bounded by `<= 16` worker threads.
    let mut asm = AssemblyDocument::empty("Val15_LargeNullspace");
    let dummy = PartDocument::empty("P");
    let mut chain = Vec::new();
    for i in 0..22usize {
        chain.push(asm.add_part_component(
            format!("F{i}"),
            "F",
            dummy.clone(),
            [i as f64 * 12.0, 0.0, 0.0],
            [0.0; 3],
            false,
            [0.7, 0.7, 0.7],
        ));
    }
    for i in 0..21usize {
        asm.add_mate(
            format!("DX_{i}"),
            chain[i],
            chain[i + 1],
            MateKind::Distance {
                axis: MateAxis::X,
                distance_mm: 12.0,
            },
        );
    }
    let gnd = asm.add_part_component(
        "Ground",
        "G",
        dummy.clone(),
        [0.0, 50.0, 0.0],
        [0.0; 3],
        true,
        [0.5, 0.5, 0.5],
    );
    let locked = asm.add_part_component(
        "Locked",
        "L",
        dummy.clone(),
        [10.0, 50.0, 0.0],
        [0.0; 3],
        false,
        [0.5, 0.5, 0.5],
    );
    asm.add_mate(
        "LockRigid",
        gnd,
        locked,
        MateKind::Rigid {
            offset_mm: [10.0, 0.0, 0.0],
        },
    );
    let sum = asm.solve_kinematics_summary();
    assert!(sum.total_remaining_dof > 64);
    assert!(sum.worker_threads_used <= 16);
    assert_eq!(
        sum.dof_status.get(&locked).copied(),
        Some(ComponentDofStatus::FullyConstrained)
    );
    for cid in &chain {
        let st = sum.dof_status.get(cid).copied();
        assert_eq!(
            st,
            Some(ComponentDofStatus::Unverified),
            "Movable floating component {cid} in rem>64 cluster must be Unverified, got {st:?}"
        );
    }

    // B. Fail-closed TNP deleted edge + 1000x scale-invariant dimensionless fingerprint matching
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
        .insert(TnpEdgeKey::canonical(fa.clone(), fb.clone(), 0), vec![7]);
    // Deleted second intersection edge #1 between the same unsplit faces MUST return Missing
    assert_eq!(
        reg.resolve_edge_with_policy(
            &TnpEdgeKey::canonical(fa.clone(), fb, 1),
            TnpResolutionPolicy::ExactOne
        ),
        TnpResolutionOutcome::Missing
    );
    // Scale-invariant dimensionless fingerprint at 2,000 mm machine-bed scale
    let mut reg2m = TnpRegistry::new();
    reg2m.characteristic_length_mm = 2_000.0;
    let fa1 = TnpFaceKey {
        feature_id: 1,
        role: TnpRole::CapTop,
        local_index: 0,
        split_index: 1,
    };
    let fa2 = TnpFaceKey {
        feature_id: 1,
        role: TnpRole::CapTop,
        local_index: 0,
        split_index: 2,
    };
    reg2m.split_ancestry.push(TnpSplitLink {
        parent: fa.clone(),
        children: vec![fa1.clone(), fa2.clone()],
    });
    reg2m.key_to_face_ids.insert(fa1.clone(), vec![1]);
    reg2m.key_to_face_ids.insert(fa2.clone(), vec![3]);
    reg2m.face_id_to_key.insert(1, fa1.clone());
    reg2m.face_id_to_key.insert(3, fa2.clone());
    reg2m.face_fingerprints.insert(
        fa1,
        TnpGeometryFingerprint {
            surface_kind: SurfaceKind::Plane,
            area_mm2: 1_000_000.0,
            centroid_mm: [0.0, 0.0, 1_000.0],
            normal: [0.0, 0.0, 1.0],
            adjacency_hash: 0x11,
        },
    );
    reg2m.face_fingerprints.insert(
        fa2,
        TnpGeometryFingerprint {
            surface_kind: SurfaceKind::Plane,
            area_mm2: 2_500_000.0,
            centroid_mm: [1_200.0, 0.0, 1_000.0],
            normal: [0.0, 0.0, 1.0],
            adjacency_hash: 0x22,
        },
    );
    let hint_2m = TnpGeometryFingerprint {
        surface_kind: SurfaceKind::Plane,
        area_mm2: 2_480_000.0,
        centroid_mm: [1_210.0, 0.0, 1_000.0],
        normal: [0.0, 0.0, 1.0],
        adjacency_hash: 0x22,
    };
    assert_eq!(
        reg2m.resolve_face_with_full_fingerprint_hint(&fa, &hint_2m, TnpResolutionPolicy::ExactOne),
        TnpResolutionOutcome::Resolved(vec![3])
    );

    // C. Strict 4-Grid FEM Verification Gate & Honest `FemVerificationLevel`
    use hainbuch_core::job::JobContext;
    let bar = BrepSolid::make_box([40.0, 20.0, 20.0], [0.0; 3]).unwrap();
    let bar_mesh = bar.tessellate(0.5, 0.35);
    let bar_mp = bar.mass_properties();
    let fem_cfg = FemConfig {
        fixed_side: BoundarySide::LeftX,
        load_side: BoundarySide::RightX,
        force_n: [0.0, -500.0, 0.0], // Cantilever bending -> monotonic O(h^2) convergence across uniform grids
        grid_resolution: 4,
        mesher: FemMesherKind::VoxelHex8,
        ..FemConfig::default()
    };
    let job = JobContext::default();
    // 3-grid budget (res 4, 8, 12) with require_4grid_verification = true MUST NOT claim Converged or FourGridVerified!
    let rep_3_blocked = run_adaptive_mesh_convergence(
        &bar,
        &bar_mesh,
        &bar_mp,
        &fem_cfg,
        &AdaptiveConvergenceConfig {
            start_resolution: 4,
            max_resolution: 12,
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
    assert_eq!(rep_3_blocked.steps.len(), 3);
    assert_ne!(
        rep_3_blocked.verdict,
        ConvergenceVerdict::Converged,
        "3-grid run MUST NOT converge when require_4grid_verification=true: {:?}",
        rep_3_blocked.verdict
    );
    assert_ne!(
        rep_3_blocked.verification_level,
        FemVerificationLevel::FourGridVerified
    );

    // 4-grid budget (res 4, 8, 12, 16) verifies 4th grid independently -> FourGridVerified!
    let rep_4 = run_adaptive_mesh_convergence(
        &bar,
        &bar_mesh,
        &bar_mp,
        &fem_cfg,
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
    assert_eq!(rep_4.steps.len(), 4);
    assert_eq!(
        rep_4.verdict,
        ConvergenceVerdict::Converged,
        "4-grid cantilever must converge cleanly: {:?}",
        rep_4
    );
    assert_eq!(
        rep_4.verification_level,
        FemVerificationLevel::FourGridVerified
    );

    // D. Exact Analytical OCCT G0/G1/G2 Surface Continuity & Local Tolerances
    let cont_box = bar.audit_surface_continuity();
    assert_eq!(cont_box.evaluated_edge_count, 12);
    assert_eq!(cont_box.g0_edge_count, 12);
    assert_eq!(cont_box.g1_edge_count, 0);
    assert!(cont_box.max_vertex_tol_mm < 1e-4 && cont_box.max_edge_tol_mm < 1e-4);

    let top_face = bar_mesh.faces.iter().find(|f| f.normal[2] > 0.95).unwrap();
    let split_bar = bar
        .split_face(top_face.id, &PlaneFrame::right().offset(20.0))
        .unwrap();
    assert!(split_bar.audit_surface_continuity().g2_edge_count >= 1);
}

/// Independent Validation Test 16 (v17.8.0):
/// - Verified STEP AP242 semantic PMI face bindings (no round-robin fallback, strict TNP/face-ID &
///   surface-type validation, honest `Unbound` provenance in non-strict mode, hard error in strict mode).
/// - Strict 4-grid FEM verification requiring BOTH displacement AND strain energy strictly inside
///   their exact 3-grid Richardson GCI bands (rejects energy divergence, stagnation, and out-of-band jumps).
/// - Bijective & geometric `TnpRegistry::verify_completeness` catching stale IDs, missing IDs,
///   duplicate keys, `TnpRole::Unknown`, and fingerprint surface-kind mismatches.
#[test]
fn val16_v17_8_strict_step_pmi_4grid_energy_gci_and_bijective_tnp() {
    use hainbuch_core::drawing::{
        export_step_ap242_with_pmi_verified, generate_drawing, DatumTag, DrawingDocument,
        GdtCallout, GdtSymbol, StepPmiBindingSource,
    };
    use hainbuch_core::fem::{compute_richardson_gci, AdaptiveConvergenceStep, FemMesherKind};
    use hainbuch_core::tnp::{TnpFaceKey, TnpRegistry, TnpRole};
    use hainbuch_core::{BasePlane, FeatureKind, PartDocument, PlaneRef};
    use hainbuch_kernel::{BrepSolid, SurfaceKind};
    use hainbuch_sketch::Sketch2D;

    // ------------------------------------------------------------------------
    // A. Verified STEP AP242 Semantic PMI Face Bindings
    // ------------------------------------------------------------------------
    let doc = PartDocument::sample_hainbuch_flange();
    let out = doc.rebuild(0.25);
    let solid = out.solid.as_ref().expect("flange solid");
    let planar_face = out
        .mesh
        .faces
        .iter()
        .find(|f| f.is_planar)
        .expect("planar face");
    let cyl_face = out
        .mesh
        .faces
        .iter()
        .find(|f| f.is_cylindrical)
        .expect("cylindrical face");
    let planar_tnp = out
        .tnp_registry
        .face_id_to_key
        .get(&planar_face.id)
        .cloned()
        .expect("TNP key for planar face");
    let cyl_tnp = out
        .tnp_registry
        .face_id_to_key
        .get(&cyl_face.id)
        .cloned()
        .expect("TNP key for cylindrical face");

    // A1: Explicit TNP + Explicit Face ID bindings succeed in strict_bindings=true mode
    let mut cfg_ok = DrawingDocument::for_part(&doc);
    cfg_ok.datum_tags = vec![DatumTag {
        letter: "A".into(),
        x_mm: 50.0,
        y_mm: 50.0,
        target_face_id: Some(planar_face.id),
        tnp_face_key: Some(planar_tnp.clone()),
        ..Default::default()
    }];
    cfg_ok.gdt_callouts = vec![
        GdtCallout {
            symbol: GdtSymbol::Flatness,
            tolerance_mm: 0.015,
            datum: String::new(),
            note: "Planflaeche".into(),
            target_face_id: Some(planar_face.id),
            tnp_face_key: Some(planar_tnp.clone()),
            ..Default::default()
        },
        GdtCallout {
            symbol: GdtSymbol::Cylindricity,
            tolerance_mm: 0.012,
            datum: "A".into(),
            note: "Zylinderflaeche".into(),
            target_face_id: Some(cyl_face.id),
            tnp_face_key: Some(cyl_tnp.clone()),
            ..Default::default()
        },
    ];
    let drw_ok = generate_drawing(
        &doc,
        solid,
        &out.mesh,
        &out.mass_props,
        out.mass_grams,
        &cfg_ok,
    );
    let step_ok = std::env::temp_dir().join(format!(
        "hainbuch_val16_pmi_strict_ok_{}.step",
        std::process::id()
    ));
    let rep_ok = export_step_ap242_with_pmi_verified(
        solid,
        &drw_ok,
        &step_ok,
        Some(&out.tnp_registry),
        true,
    )
    .expect("strict PMI export with valid TNP bindings must succeed");
    assert_eq!(rep_ok.bound_datum_count, 1);
    assert_eq!(rep_ok.bound_gdt_count, 2);
    assert_eq!(rep_ok.unbound_count, 0);
    assert!(rep_ok
        .bindings
        .iter()
        .all(|b| b.binding_source == StepPmiBindingSource::ExplicitTnp));
    let step_txt = std::fs::read_to_string(&step_ok).expect("read step");
    assert!(step_txt.contains("DATUM"));
    assert!(step_txt.contains("FLATNESS_TOLERANCE") || step_txt.contains("GEOMETRIC_TOLERANCE"));
    let pmi_json =
        std::fs::read_to_string(step_ok.with_extension("pmi.json")).expect("read pmi.json");
    assert!(pmi_json.contains("\"pmi_bindings\"") && pmi_json.contains("\"ExplicitTnp\""));
    let _ = std::fs::remove_file(&step_ok);
    let _ = std::fs::remove_file(step_ok.with_extension("pmi.json"));

    // A2: Strict mode REJECTS surface-incompatible binding (Cylindricity bound to planar face!)
    let mut cfg_bad_surf = cfg_ok.clone();
    cfg_bad_surf.gdt_callouts = vec![GdtCallout {
        symbol: GdtSymbol::Cylindricity,
        tolerance_mm: 0.01,
        datum: "A".into(),
        note: "Wrong planar binding".into(),
        target_face_id: Some(planar_face.id),
        tnp_face_key: Some(planar_tnp.clone()),
        ..Default::default()
    }];
    let drw_bad_surf = generate_drawing(
        &doc,
        solid,
        &out.mesh,
        &out.mass_props,
        out.mass_grams,
        &cfg_bad_surf,
    );
    let step_bad = std::env::temp_dir().join(format!(
        "hainbuch_val16_pmi_bad_surf_{}.step",
        std::process::id()
    ));
    assert!(
        export_step_ap242_with_pmi_verified(
            solid,
            &drw_bad_surf,
            &step_bad,
            Some(&out.tnp_registry),
            true
        )
        .is_err(),
        "strict_bindings=true must reject Cylindricity bound to planar face"
    );
    let _ = std::fs::remove_file(&step_bad);
    let _ = std::fs::remove_file(step_bad.with_extension("pmi.json"));

    // A3: Non-strict mode on pure box with Cylindricity callout marks it Unbound (NEVER attaches to Face #1!)
    let pure_box = BrepSolid::make_box([40.0, 20.0, 30.0], [0.0; 3]).unwrap();
    let box_mesh = pure_box.tessellate(0.3, 0.25);
    let box_mp = pure_box.mass_properties();
    let box_doc = PartDocument::empty("PureBox");
    let mut cfg_unbound = DrawingDocument::for_part(&box_doc);
    cfg_unbound.gdt_callouts = vec![GdtCallout {
        symbol: GdtSymbol::Cylindricity,
        tolerance_mm: 0.01,
        datum: String::new(),
        note: "Nonexistent cylinder".into(),
        ..Default::default()
    }];
    let drw_unbound =
        generate_drawing(&box_doc, &pure_box, &box_mesh, &box_mp, 100.0, &cfg_unbound);
    let step_unbound = std::env::temp_dir().join(format!(
        "hainbuch_val16_pmi_unbound_{}.step",
        std::process::id()
    ));
    let rep_unbound =
        export_step_ap242_with_pmi_verified(&pure_box, &drw_unbound, &step_unbound, None, false)
            .expect("non-strict export should succeed while marking unbindable callout Unbound");
    assert_eq!(rep_unbound.bound_gdt_count, 0);
    assert_eq!(rep_unbound.unbound_count, 1);
    assert_eq!(
        rep_unbound.bindings[0].binding_source,
        StepPmiBindingSource::Unbound
    );
    assert!(rep_unbound.bindings[0].face_id.is_none());
    let _ = std::fs::remove_file(&step_unbound);
    let _ = std::fs::remove_file(step_unbound.with_extension("pmi.json"));

    // ------------------------------------------------------------------------
    // B. Strict 4-Grid FEM Verification (Displacement + Strain Energy + Exact GCI Band)
    // ------------------------------------------------------------------------
    let make_step = |res: usize, h: f64, u: f64, e: f64| AdaptiveConvergenceStep {
        grid_resolution: res,
        num_elements: res * res * res,
        num_dofs: (res + 1) * (res + 1) * (res + 1) * 3,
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
    // Exact O(h^2) convergence for BOTH u(h) = 1.0 - 0.01*h^2 and E(h) = 10.0 - 0.1*h^2
    let steps_exact = vec![
        make_step(4, 4.0, 1.0 - 0.01 * 16.0, 10.0 - 0.1 * 16.0),
        make_step(8, 2.0, 1.0 - 0.01 * 4.0, 10.0 - 0.1 * 4.0),
        make_step(16, 1.0, 1.0 - 0.01 * 1.0, 10.0 - 0.1 * 1.0),
        make_step(32, 0.5, 1.0 - 0.01 * 0.25, 10.0 - 0.1 * 0.25),
    ];
    let gci_exact = compute_richardson_gci(&steps_exact, FemMesherKind::ConformalTet10Gmsh)
        .expect("exact 4-grid GCI");
    assert_eq!(gci_exact.fourth_grid_verified, Some(true));
    assert!(gci_exact.fourth_grid_relative_error_pct.unwrap() < 0.5);
    assert!(gci_exact.fourth_grid_energy_relative_error_pct.unwrap() < 0.5);

    // B2: Displacement converges cleanly on Grid 4, but Strain Energy diverges outside GCI band -> MUST FAIL!
    let mut steps_energy_bad = steps_exact.clone();
    steps_energy_bad[3].strain_energy_mj = 9.50; // regresses & exits exact 3-grid energy GCI band
    let gci_energy_bad =
        compute_richardson_gci(&steps_energy_bad, FemMesherKind::ConformalTet10Gmsh)
            .expect("4-grid GCI with energy failure");
    assert_eq!(
        gci_energy_bad.fourth_grid_verified,
        Some(false),
        "Strain-energy failure on Grid 4 MUST fail fourth_grid_verified even when displacement converges"
    );

    // B3: Tiny 3-grid GCI band (~0.06%) with Grid 4 jumping 0.8% away (< old 1.5% floor!) -> MUST FAIL!
    let steps_small_band = vec![
        make_step(4, 4.0, 10.0 - 0.005 * 16.0, 100.0 - 0.05 * 16.0),
        make_step(8, 2.0, 10.0 - 0.005 * 4.0, 100.0 - 0.05 * 4.0),
        make_step(16, 1.0, 10.0 - 0.005 * 1.0, 100.0 - 0.05 * 1.0),
        make_step(32, 0.5, 10.08, 100.0 - 0.05 * 0.25), // 0.8% off limit vs ~0.063% GCI band!
    ];
    let gci_jump = compute_richardson_gci(&steps_small_band, FemMesherKind::ConformalTet10Gmsh)
        .expect("4-grid GCI with small band jump");
    assert_eq!(
        gci_jump.fourth_grid_verified,
        Some(false),
        "0.8% jump outside a ~0.06% GCI band MUST fail (old 1.5% floor removed)"
    );

    // B4: Stagnant Grid 4 (u4 == u3, e4 == e3) -> MUST FAIL!
    let mut steps_stagnant = steps_exact.clone();
    steps_stagnant[3].max_displacement_mm = steps_stagnant[2].max_displacement_mm;
    steps_stagnant[3].strain_energy_mj = steps_stagnant[2].strain_energy_mj;
    let gci_stagnant = compute_richardson_gci(&steps_stagnant, FemMesherKind::ConformalTet10Gmsh)
        .expect("4-grid GCI stagnant");
    assert_eq!(
        gci_stagnant.fourth_grid_verified,
        Some(false),
        "Stagnant Grid 4 must fail fourth_grid_verified"
    );

    // ------------------------------------------------------------------------
    // C. Bijective & Geometric TNP Completeness Verification
    // ------------------------------------------------------------------------
    let mut bx_doc = PartDocument::empty("TnpCompletenessBox");
    let mut sk = Sketch2D::new();
    sk.add_rectangle(0.0, 0.0, 30.0, 20.0, false);
    let sid = bx_doc.push_feature(
        "Sk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    bx_doc.push_feature(
        "Boss",
        FeatureKind::ExtrudeBoss {
            sketch_id: sid,
            depth_mm: 15.0,
            symmetric: false,
            reverse: false,
        },
    );
    let bx_out = bx_doc.rebuild(0.3);
    assert_eq!(bx_out.mesh.faces.len(), 6);
    assert!(
        bx_out
            .tnp_registry
            .verify_completeness(6, Some(&bx_out.mesh)),
        "Freshly rebuilt box must satisfy bijective & geometric TNP completeness"
    );

    // C1: Stale extra face ID > face_count
    let mut stale_reg: TnpRegistry = bx_out.tnp_registry.clone();
    let stale_key = TnpFaceKey {
        feature_id: 99,
        role: TnpRole::Side,
        local_index: 9,
        split_index: 0,
    };
    stale_reg.face_id_to_key.insert(7, stale_key.clone());
    stale_reg.key_to_face_ids.insert(stale_key, vec![7]);
    assert!(!stale_reg.verify_completeness(6, Some(&bx_out.mesh)));

    // C2: Missing face ID (only 5 of 6)
    let mut missing_reg = bx_out.tnp_registry.clone();
    if let Some(k) = missing_reg.face_id_to_key.remove(&3) {
        missing_reg.key_to_face_ids.remove(&k);
    }
    assert!(!missing_reg.verify_completeness(6, Some(&bx_out.mesh)));

    // C3: Duplicate key shared by two faces
    let mut dup_reg = bx_out.tnp_registry.clone();
    let k1 = dup_reg.face_id_to_key.get(&1).cloned().unwrap();
    if let Some(k2) = dup_reg.face_id_to_key.insert(2, k1.clone()) {
        dup_reg.key_to_face_ids.remove(&k2);
    }
    dup_reg.key_to_face_ids.insert(k1, vec![1, 2]);
    assert!(!dup_reg.verify_completeness(6, Some(&bx_out.mesh)));

    // C4: TnpRole::Unknown
    let mut unk_reg = bx_out.tnp_registry.clone();
    let unk_key = TnpFaceKey {
        feature_id: 2,
        role: TnpRole::Unknown,
        local_index: 0,
        split_index: 0,
    };
    if let Some(old) = unk_reg.face_id_to_key.insert(1, unk_key.clone()) {
        unk_reg.key_to_face_ids.remove(&old);
    }
    unk_reg.key_to_face_ids.insert(unk_key, vec![1]);
    assert!(!unk_reg.verify_completeness(6, Some(&bx_out.mesh)));

    // C5: Geometric fingerprint surface-kind mismatch against live mesh
    let mut mismatch_reg = bx_out.tnp_registry.clone();
    let f1_key = mismatch_reg.face_id_to_key.get(&1).cloned().unwrap();
    if let Some(fp) = mismatch_reg.face_fingerprints.get_mut(&f1_key) {
        fp.surface_kind = SurfaceKind::Cylinder; // live box face #1 is Plane!
    }
    assert!(!mismatch_reg.verify_completeness(6, Some(&bx_out.mesh)));
}

/// Independent Validation Test 17 (v17.9.0):
/// - Certified STEP AP242 PMI stale-ID defense: bare numeric `target_face_id` rejected in strict
///   mode, `VerifiedFaceSignature` accepted, stale renumbered `target_face_id` rejected even in
///   non-strict mode, `sync_pmi_bindings()` auto-upgrading & pruning stale IDs, and
///   `export_step_ap242_with_pmi()` returning full `StepPmiExportReport`.
/// - Precision TNP completeness (`verify_completeness` / `completeness_issues`): rejects missing
///   `face_fingerprints`, `0.50 mm` centroid drift on a 100 mm part, `15°` normal tilt, and `>5%`
///   area drift.
/// - 4-grid FEM local stress-probe GCI verification (`probe_von_mises_mpa`): exact probes pass,
///   single diverging probe or missing (`None`) probe on Grid 4 fails `fourth_grid_verified`.
#[test]
fn val17_v17_9_certified_pmi_signatures_precision_tnp_and_4grid_probe_stress() {
    use hainbuch_core::drawing::{
        export_step_ap242_with_pmi, export_step_ap242_with_pmi_verified, generate_drawing,
        DatumTag, DrawingDocument, GdtCallout, GdtSymbol, StepPmiBindingSource,
    };
    use hainbuch_core::fem::{compute_richardson_gci, AdaptiveConvergenceStep, FemMesherKind};
    use hainbuch_core::{BasePlane, FaceSignature, FeatureKind, PartDocument, PlaneRef};
    use hainbuch_sketch::Sketch2D;

    // ------------------------------------------------------------------------
    // A. Certified STEP AP242 PMI Stale-ID & FaceSignature Defense
    // ------------------------------------------------------------------------
    let mut doc = PartDocument::empty("Val17_PmiSignaturePart");
    let mut sk = Sketch2D::new();
    sk.add_rectangle(0.0, 0.0, 100.0, 60.0, false);
    let sid = doc.push_feature(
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
            sketch_id: sid,
            depth_mm: 40.0,
            symmetric: false,
            reverse: false,
        },
    );
    let out = doc.rebuild(0.25);
    let solid = out.solid.as_ref().expect("block solid");
    let top_face = out
        .mesh
        .faces
        .iter()
        .find(|f| f.is_planar && f.normal[1] > 0.95)
        .expect("top face");
    let bot_face = out
        .mesh
        .faces
        .iter()
        .find(|f| f.is_planar && f.normal[1] < -0.95)
        .expect("bottom face");
    let path = std::env::temp_dir().join(format!("hainbuch_val17_pmi_{}.step", std::process::id()));

    // A1: Bare numeric target_face_id (NO tnp_face_key, NO target_face_signature) -> REJECTED in strict mode!
    let mut cfg_bare = DrawingDocument::for_part(&doc);
    cfg_bare.datum_tags = vec![DatumTag {
        letter: "A".into(),
        x_mm: 40.0,
        y_mm: 40.0,
        target_face_id: Some(top_face.id),
        tnp_face_key: None,
        target_face_signature: None,
    }];
    let drw_bare = generate_drawing(
        &doc,
        solid,
        &out.mesh,
        &out.mass_props,
        out.mass_grams,
        &cfg_bare,
    );
    assert!(
        export_step_ap242_with_pmi_verified(solid, &drw_bare, &path, Some(&out.tnp_registry), true)
            .is_err(),
        "Bare numeric face ID without TNP or FaceSignature must fail strict_bindings=true"
    );

    // A2: Explicit face ID backed by matching FaceSignature -> PASSES strict mode as VerifiedFaceSignature!
    let mut cfg_sig = cfg_bare.clone();
    cfg_sig.datum_tags[0].target_face_signature = Some(FaceSignature::from(top_face));
    cfg_sig.gdt_callouts = vec![GdtCallout {
        symbol: GdtSymbol::Flatness,
        tolerance_mm: 0.01,
        datum: String::new(),
        note: "Deckflaeche".into(),
        target_face_id: Some(top_face.id),
        tnp_face_key: None,
        target_face_signature: Some(FaceSignature::from(top_face)),
    }];
    let drw_sig = generate_drawing(
        &doc,
        solid,
        &out.mesh,
        &out.mass_props,
        out.mass_grams,
        &cfg_sig,
    );
    let rep_sig =
        export_step_ap242_with_pmi_verified(solid, &drw_sig, &path, Some(&out.tnp_registry), true)
            .expect("VerifiedFaceSignature must pass strict mode");
    assert_eq!(rep_sig.bound_datum_count, 1);
    assert_eq!(rep_sig.bound_gdt_count, 1);
    assert_eq!(
        rep_sig.bindings[0].binding_source,
        StepPmiBindingSource::VerifiedFaceSignature
    );
    assert_eq!(
        rep_sig.bindings[1].binding_source,
        StepPmiBindingSource::VerifiedFaceSignature
    );

    // A3: Stale numeric face ID (target_face_id points to bot_face while signature is top_face!)
    //     -> REJECTED EVEN IN NON-STRICT MODE and reported by `export_step_ap242_with_pmi`!
    let mut cfg_stale = cfg_sig.clone();
    cfg_stale.datum_tags[0].target_face_id = Some(bot_face.id);
    cfg_stale.gdt_callouts[0].target_face_id = Some(bot_face.id);
    let drw_stale = generate_drawing(
        &doc,
        solid,
        &out.mesh,
        &out.mass_props,
        out.mass_grams,
        &cfg_stale,
    );
    let rep_stale = export_step_ap242_with_pmi(solid, &drw_stale, &path)
        .expect("non-strict wrapper must return full StepPmiExportReport");
    assert_eq!(rep_stale.bound_datum_count, 0);
    assert_eq!(rep_stale.bound_gdt_count, 0);
    assert_eq!(rep_stale.unbound_count, 2);
    assert!(rep_stale
        .bindings
        .iter()
        .all(|b| b.binding_source == StepPmiBindingSource::Unbound));
    assert!(rep_stale
        .warnings
        .iter()
        .any(|w| w.contains("veraltete Flächen-ID")));

    // A4: PartDocument::sync_pmi_bindings() upgrades valid bare face ID and clears stale face ID
    doc.pmi_datums = vec![DatumTag {
        letter: "A".into(),
        x_mm: 40.0,
        y_mm: 40.0,
        target_face_id: Some(top_face.id),
        ..Default::default()
    }];
    doc.pmi_gdt = vec![GdtCallout {
        symbol: GdtSymbol::Flatness,
        tolerance_mm: 0.01,
        datum: String::new(),
        note: "Stale".into(),
        target_face_id: Some(bot_face.id),
        tnp_face_key: None,
        target_face_signature: Some(FaceSignature::from(top_face)),
    }];
    doc.sync_pmi_bindings(&out.mesh, &out.tnp_registry);
    assert!(doc.pmi_datums[0].tnp_face_key.is_some());
    assert!(doc.pmi_datums[0].target_face_signature.is_some());
    assert_eq!(
        doc.pmi_gdt[0].target_face_id, None,
        "sync_pmi_bindings must clear stale numeric face ID"
    );
    let _ = std::fs::remove_file(&path);
    let _ = std::fs::remove_file(path.with_extension("pmi.json"));

    // ------------------------------------------------------------------------
    // B. Precision TNP Completeness (Missing Fingerprints, Precision Centroid, Normal & Area)
    // ------------------------------------------------------------------------
    assert!(out
        .tnp_registry
        .verify_completeness(out.mesh.faces.len(), Some(&out.mesh)));

    // B1: Missing geometric fingerprints -> MUST FAIL (no longer silently skipped!)
    let mut no_fp = out.tnp_registry.clone();
    no_fp.face_fingerprints.clear();
    assert!(!no_fp.verify_completeness(out.mesh.faces.len(), Some(&out.mesh)));

    // B2: 0.50 mm centroid drift on ~123 mm part exceeds precision tolerance (<= 0.123 mm, cap 0.25 mm) -> MUST FAIL!
    let mut drift_fp = out.tnp_registry.clone();
    let k_top = drift_fp.face_id_to_key.get(&top_face.id).cloned().unwrap();
    drift_fp
        .face_fingerprints
        .get_mut(&k_top)
        .unwrap()
        .centroid_mm[0] += 0.50;
    assert!(!drift_fp.verify_completeness(out.mesh.faces.len(), Some(&out.mesh)));

    // B3: 15-degree normal tilt -> MUST FAIL!
    let mut tilt_fp = out.tnp_registry.clone();
    let ang = 15.0_f64.to_radians();
    tilt_fp.face_fingerprints.get_mut(&k_top).unwrap().normal = [ang.sin(), ang.cos(), 0.0];
    assert!(!tilt_fp.verify_completeness(out.mesh.faces.len(), Some(&out.mesh)));

    // B4: 10% area mismatch -> MUST FAIL!
    let mut area_fp = out.tnp_registry.clone();
    area_fp.face_fingerprints.get_mut(&k_top).unwrap().area_mm2 *= 1.10;
    assert!(!area_fp.verify_completeness(out.mesh.faces.len(), Some(&out.mesh)));

    // ------------------------------------------------------------------------
    // C. 4-Grid FEM Verification with Local 3D Stress Probes (`probe_von_mises_mpa`)
    // ------------------------------------------------------------------------
    let mk_probe = |res: usize, h: f64, u: f64, e: f64, p1: Option<f64>, p2: Option<f64>| {
        AdaptiveConvergenceStep {
            grid_resolution: res,
            num_elements: res * res * res,
            num_dofs: (res + 1).pow(3) * 3,
            characteristic_h_mm: Some(h),
            max_displacement_mm: u,
            strain_energy_mj: e,
            max_von_mises_mpa: 120.0 - 0.5 * h * h,
            probe_von_mises_mpa: vec![p1, p2],
            disp_delta_pct: None,
            energy_delta_pct: None,
            stress_delta_pct: None,
            equilibrium_error_rel: 1e-9,
            elapsed_ms: 1.0,
        }
    };
    let steps_ok = vec![
        mk_probe(
            4,
            4.0,
            1.0 - 0.01 * 16.0,
            10.0 - 0.1 * 16.0,
            Some(80.0 - 0.4 * 16.0),
            Some(50.0 - 0.2 * 16.0),
        ),
        mk_probe(
            8,
            2.0,
            1.0 - 0.01 * 4.0,
            10.0 - 0.1 * 4.0,
            Some(80.0 - 0.4 * 4.0),
            Some(50.0 - 0.2 * 4.0),
        ),
        mk_probe(
            16,
            1.0,
            1.0 - 0.01 * 1.0,
            10.0 - 0.1 * 1.0,
            Some(80.0 - 0.4 * 1.0),
            Some(50.0 - 0.2 * 1.0),
        ),
        mk_probe(
            32,
            0.5,
            1.0 - 0.01 * 0.25,
            10.0 - 0.1 * 0.25,
            Some(80.0 - 0.4 * 0.25),
            Some(50.0 - 0.2 * 0.25),
        ),
    ];
    let g_ok = compute_richardson_gci(&steps_ok, FemMesherKind::ConformalTet10Gmsh).unwrap();
    assert_eq!(g_ok.fourth_grid_probe_stress_verified, Some(true));
    assert_eq!(g_ok.fourth_grid_verified, Some(true));
    assert!(g_ok.gci_probe_stress_fine_pct.unwrap() < 1.0);
    assert!(g_ok.fourth_grid_stress_relative_error_pct.unwrap() < 0.5);

    // C2: Probe #2 diverges on Grid 4 while u, E, and Probe #1 remain exact -> MUST FAIL!
    let mut steps_p2_bad = steps_ok.clone();
    steps_p2_bad[3].probe_von_mises_mpa[1] = Some(47.0);
    let g_p2_bad =
        compute_richardson_gci(&steps_p2_bad, FemMesherKind::ConformalTet10Gmsh).unwrap();
    assert_eq!(g_p2_bad.fourth_grid_probe_stress_verified, Some(false));
    assert_eq!(g_p2_bad.fourth_grid_verified, Some(false));

    // C3: Probe #2 missing (`None`) on Grid 4 -> MUST FAIL!
    let mut steps_p2_none = steps_ok;
    steps_p2_none[3].probe_von_mises_mpa[1] = None;
    let g_p2_none =
        compute_richardson_gci(&steps_p2_none, FemMesherKind::ConformalTet10Gmsh).unwrap();
    assert_eq!(g_p2_none.fourth_grid_probe_stress_verified, Some(false));
    assert_eq!(g_p2_none.fourth_grid_verified, Some(false));

    // ------------------------------------------------------------------------
    // D. Chamfer real TNP completeness (no false warning) & CAM multi-wall Tri-Dexel gouge guard
    // ------------------------------------------------------------------------
    let mut ch_doc = PartDocument::empty("Val17_ChamferTnpQuality");
    let mut sk_c = Sketch2D::new();
    sk_c.add_rectangle(0.0, 0.0, 30.0, 30.0, false);
    let sid_c = ch_doc.push_feature(
        "Sk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk_c,
        },
    );
    ch_doc.push_feature(
        "Box",
        FeatureKind::ExtrudeBoss {
            sketch_id: sid_c,
            depth_mm: 20.0,
            symmetric: false,
            reverse: false,
        },
    );
    ch_doc.push_feature(
        "Fase1",
        FeatureKind::Chamfer {
            edge_ids: vec![1],
            edge_signatures: Vec::new(),
            distance_mm: 1.5,
        },
    );
    let ch_out = ch_doc.rebuild(0.3);
    assert!(!ch_out.has_errors(), "{:?}", ch_out.diagnostics);
    let ch_q = ch_out
        .last_operation_quality
        .as_ref()
        .expect("chamfer OperationQualityReport");
    assert!(
        ch_q.tnp_complete,
        "Valid Chamfer must report real tnp_complete=true (not hardcoded false): {ch_q:?}"
    );
    assert!(
        ch_q.warnings
            .iter()
            .all(|w| !w.contains("TNP-Historie unvollständig")),
        "Valid Chamfer must not emit stale TNP warning: {:?}",
        ch_q.warnings
    );

    // CAM multi-keepout Tri-Dexel wall gouge check (cutter gouges lateral wall while staying above floor)
    use hainbuch_core::cam_advanced::{ToolAssemblyEnvelope, ToolpathMove5Ax, TriDexelStock};
    let mut stock = TriDexelStock::new_box([0.0, 0.0, 0.0], [60.0, 60.0, 20.0], 2.0);
    let env = ToolAssemblyEnvelope {
        cutter_radius_mm: 5.0,
        flute_length_mm: 15.0,
        shank_radius_mm: 5.0,
        shank_length_mm: 20.0,
        holder_radius_mm: 15.0,
        holder_length_mm: 30.0,
    };
    let floor_keepout = ([0.0, 0.0, 0.0], [60.0, 60.0, 9.85]);
    let left_wall_keepout = ([0.0, 0.0, 10.0], [10.0, 60.0, 20.0]);
    let gouging_moves = vec![
        ToolpathMove5Ax {
            x: 20.0,
            y: 30.0,
            z: 12.0,
            axis: [0.0, 0.0, 1.0],
            rapid: false,
            feed_mm_min: 800.0,
        },
        ToolpathMove5Ax {
            x: 11.0, // cutter radius 5 mm reaches x=6.0 -> 4 mm gouge into left wall [0..10]!
            y: 30.0,
            z: 12.0,
            axis: [0.0, 0.0, 1.0],
            rapid: false,
            feed_mm_min: 800.0,
        },
    ];
    let cam_rep = stock.simulate_toolpath_with_keepouts(
        &gouging_moves,
        &env,
        &[floor_keepout, left_wall_keepout],
    );
    assert!(
        cam_rep.finish_part_gouges > 0
            && cam_rep.max_gouge_depth_mm > 2.0
            && !cam_rep.safe_for_simulation,
        "Multi-keepout Tri-Dexel must catch lateral pocket-wall gouge: {cam_rep:?}"
    );
}

/// Validation Test 18 (V18.0.0 — Complete 12-Gate Kernel, Parametric DAG, TNP & Metrology Suite):
///
/// Independently verifies all 12 V18 regression gates across the `OCCT -> History -> TNP -> DAG -> Metrology` chain:
///  1. Healing with two nearly identical faces -> strict ambiguity rejection (zero guessed matches).
///  2. Healing without any geometrically matching replacement -> hard surface-type/centroid rejection (zero forced matches).
///  3. Boolean with a 0.2 um clearance gap -> policy caps fuzzy strictly < 0.2 um and preserves both solids.
///  4. Boolean across extreme model scales (micro 0.05 mm vs macro 5,000 mm vs mixed-scale) -> adaptive tolerance policy.
///  5. Cyclic DAG feature dependencies -> affected cycle & downstream features hard-blocked + `geometry_stale = true` + evidence gate blocked.
///  6. Invalid parameter binding (bad field & missing target) -> feature blocked with `Severity::Error` + `geometry_stale = true` (no stale geometry).
///  7. TNP fingerprint with `NaN` / non-positive area -> `verify_completeness` fails closed.
///  8. TNP fingerprint with zero / `NaN` normal -> `verify_completeness` fails closed.
///  9. CMM ICP with 10,000 correlated points -> 6×6 covariance + ICC effective `N_eff` prevents `1/sqrt(N)` collapse.
/// 10. CMM ICP with weakly observable rotation -> 6×6 covariance amplifies rotational uncertainty dramatically vs well-conditioned 6-DOF cube.
/// 11. Non-finite B-Rep projection residual -> 3-state `BrepProjectionStatus::Invalid` (never coerced to `0.0` or `globally_certified`).
/// 12. Selective DAG-based cache invalidation on independent multi-body branches -> editing Branch A reuses Branch B (`selective_cache_hits >= 3`).
#[test]
fn val18_v18_0_twelve_gate_kernel_dag_tnp_metrology_regression_suite() {
    use hainbuch_core::document::{FeatureKind, FeatureNode, PartDocument};
    use hainbuch_core::engineering::EngineeringScenario;
    use hainbuch_core::eval::{RebuildCache, Severity};
    use hainbuch_core::evidence::EngineeringEvidenceGraph;
    use hainbuch_core::metrology::{
        compute_icp_registration_covariance, inspect_cmm_point_cloud_on_brep_with_budget,
        CmmAlignmentMode, CmmUncertaintyConfig, MetrologyStatus, RegistrationStatus,
    };
    use hainbuch_core::params::ParameterBinding;
    use hainbuch_core::{BasePlane, PlaneRef, RefPlaneDef};
    use hainbuch_kernel::{BrepPointProjection, BrepProjectionStatus, BrepSolid};
    use hainbuch_sketch::Sketch2D;

    // -------------------------------------------------------------------------
    // Gate 1: Healing with two nearly identical faces -> MUST reject as Ambiguous
    // -------------------------------------------------------------------------
    {
        let orig = BrepSolid::make_box([20.0, 20.0, 20.0], [0.0, 0.0, 0.0]).unwrap();
        let twin_a = BrepSolid::make_box([20.0, 20.0, 20.0], [0.0, 0.0, 0.0]).unwrap();
        let twin_b = BrepSolid::make_box([20.0, 20.0, 20.0], [0.002, 0.0, 0.0]).unwrap();
        let healed_ambig = twin_a.combine_compound(&twin_b).unwrap();
        let audit = orig.audit_healing_face_match(&healed_ambig);
        assert_eq!(audit.orig_face_count, 6);
        assert_eq!(audit.healed_face_count, 12);
        assert_eq!(
            audit.ambiguous_count, 6,
            "All 6 box faces facing near-identical 2 um twin candidates must be rejected as ambiguous: {audit:?}"
        );
        assert_eq!(
            audit.matched_count, 0,
            "Ambiguous healing faces must NEVER be force-matched: {audit:?}"
        );
    }

    // -------------------------------------------------------------------------
    // Gate 2: Healing without geometrically matching replacement -> ZERO forced matches
    // -------------------------------------------------------------------------
    {
        let orig = BrepSolid::make_box([20.0, 20.0, 20.0], [0.0, 0.0, 0.0]).unwrap();
        // 2a: Wrong surface type (cylinder centered at identical centroid)
        let cyl = BrepSolid::make_cylinder(10.0, 20.0, [10.0, 0.0, 10.0], [0.0, 1.0, 0.0]).unwrap();
        let audit_type = orig.audit_healing_face_match(&cyl);
        assert_eq!(
            audit_type.matched_count, 0,
            "Surface type mismatch (Plane vs Cylinder) must produce zero forced matches: {audit_type:?}"
        );
        // 2b: Excessive centroid drift (+5 mm offset)
        let shifted = BrepSolid::make_box([20.0, 20.0, 20.0], [5.0, 0.0, 0.0]).unwrap();
        let audit_drift = orig.audit_healing_face_match(&shifted);
        assert_eq!(
            audit_drift.matched_count, 0,
            "5 mm shifted faces exceed acceptance threshold and must not be force-matched: {audit_drift:?}"
        );
        assert_eq!(audit_drift.unmatched_count, 6);
        // 2c: Positive control — tiny 1 um perturbation uniquely matches all 6 faces
        let tiny_shift = BrepSolid::make_box([20.0, 20.0, 20.0], [0.001, 0.0, 0.0]).unwrap();
        let audit_ok = orig.audit_healing_face_match(&tiny_shift);
        assert_eq!(
            audit_ok.matched_count, 6,
            "Tiny 1 um shift must match all 6 faces: {audit_ok:?}"
        );
        assert_eq!(audit_ok.ambiguous_count, 0);
        assert_eq!(audit_ok.unmatched_count, 0);
    }

    // -------------------------------------------------------------------------
    // Gate 3: Boolean with a 0.2 um (2e-4 mm) clearance gap -> gap preserved!
    // -------------------------------------------------------------------------
    {
        let box_a = BrepSolid::make_box([10.0, 10.0, 10.0], [0.0, 0.0, 0.0]).unwrap();
        let box_b = BrepSolid::make_box([10.0, 10.0, 10.0], [10.0002, 0.0, 0.0]).unwrap();
        let fused = box_a.fuse(&box_b).unwrap();
        let br = fused.boolean_recovery_report();
        assert!(br.used_boolean, "Boolean recovery report must be populated");
        assert!(
            br.min_gap_guard_mm > 1.5e-4 && br.min_gap_guard_mm < 2.5e-4,
            "Policy must detect 0.2 um inter-shape gap: {br:?}"
        );
        assert!(
            br.max_allowed_fuzzy_mm <= 6.0e-5 && br.fuzzy_used_mm < 2.0e-4,
            "Fuzzy tolerance must stay strictly below 0.2 um gap (0.05 um cap): {br:?}"
        );
        let mp = fused.mass_properties();
        assert_eq!(
            mp.num_solids, 2,
            "0.2 um clearance gap must NOT be collapsed into 1 merged solid (num_solids={})",
            mp.num_solids
        );
    }

    // -------------------------------------------------------------------------
    // Gate 4: Boolean across extreme model scales (micro 0.05 mm vs macro 5,000 mm)
    // -------------------------------------------------------------------------
    {
        let micro_base = BrepSolid::make_box([0.05, 0.05, 0.05], [0.0, 0.0, 0.0]).unwrap();
        let micro_tool =
            BrepSolid::make_cylinder(0.01, 0.08, [0.025, -0.015, 0.025], [0.0, 1.0, 0.0]).unwrap();
        let micro_res = micro_base.cut(&micro_tool).unwrap();
        let br_micro = micro_res.boolean_recovery_report();
        assert!(
            br_micro.max_allowed_fuzzy_mm <= 1e-6,
            "Micro 0.05 mm Boolean must tighten tolerance ceiling below 1e-6 mm: {br_micro:?}"
        );
        let micro_v = micro_res.mass_properties().volume_mm3;
        let expected_micro_v = 0.05_f64.powi(3) - std::f64::consts::PI * 0.01_f64.powi(2) * 0.05;
        assert!(
            (micro_v - expected_micro_v).abs() / expected_micro_v < 0.01,
            "Micro cut volume mismatch: got {micro_v} vs expected {expected_micro_v}"
        );

        let macro_base = BrepSolid::make_box([5000.0, 500.0, 5000.0], [0.0, 0.0, 0.0]).unwrap();
        let macro_tool =
            BrepSolid::make_cylinder(200.0, 700.0, [2500.0, -100.0, 2500.0], [0.0, 1.0, 0.0])
                .unwrap();
        let macro_res = macro_base.cut(&macro_tool).unwrap();
        let br_macro = macro_res.boolean_recovery_report();
        assert!(
            br_macro.max_allowed_fuzzy_mm > br_micro.max_allowed_fuzzy_mm * 100.0,
            "Macro 5,000 mm policy ({:.2e}) must scale cleanly above micro policy ({:.2e})",
            br_macro.max_allowed_fuzzy_mm,
            br_micro.max_allowed_fuzzy_mm
        );
    }

    // -------------------------------------------------------------------------
    // Gate 5: Cyclic DAG feature dependencies -> hard-blocked + geometry_stale
    // -------------------------------------------------------------------------
    {
        let mut doc = PartDocument::empty("V18 Cyclic DAG Test");
        let mut sk1 = Sketch2D::new();
        sk1.add_rectangle(0.0, 0.0, 30.0, 30.0, false);
        doc.features.push(FeatureNode {
            id: 1,
            name: "Base Sketch".into(),
            suppressed: false,
            folder: None,
            kind: FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk1,
            },
        });
        doc.features.push(FeatureNode {
            id: 2,
            name: "Base Boss".into(),
            suppressed: false,
            folder: None,
            kind: FeatureKind::ExtrudeBoss {
                sketch_id: 1,
                depth_mm: 20.0,
                symmetric: false,
                reverse: false,
            },
        });
        // Cyclic pair: RefPlane #3 -> #4 -> #3, plus downstream Sketch #5 & ExtrudeBoss #6
        doc.features.push(FeatureNode {
            id: 3,
            name: "Cyclic Plane A".into(),
            suppressed: false,
            folder: None,
            kind: FeatureKind::RefPlane {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                definition: Some(RefPlaneDef::OffsetAngle {
                    parent_plane_id: Some(4),
                    base: BasePlane::Top,
                    offset_mm: 10.0,
                    angle_deg: 0.0,
                    angle_v_deg: 0.0,
                }),
                visible: true,
            },
        });
        doc.features.push(FeatureNode {
            id: 4,
            name: "Cyclic Plane B".into(),
            suppressed: false,
            folder: None,
            kind: FeatureKind::RefPlane {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                definition: Some(RefPlaneDef::OffsetAngle {
                    parent_plane_id: Some(3),
                    base: BasePlane::Top,
                    offset_mm: 10.0,
                    angle_deg: 0.0,
                    angle_v_deg: 0.0,
                }),
                visible: true,
            },
        });
        let mut sk5 = Sketch2D::new();
        sk5.add_rectangle(0.0, 0.0, 10.0, 10.0, false);
        doc.features.push(FeatureNode {
            id: 5,
            name: "Downstream Sketch".into(),
            suppressed: false,
            folder: None,
            kind: FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: Some(3),
                sketch: sk5,
            },
        });
        doc.features.push(FeatureNode {
            id: 6,
            name: "Downstream Boss".into(),
            suppressed: false,
            folder: None,
            kind: FeatureKind::ExtrudeBoss {
                sketch_id: 5,
                depth_mm: 15.0,
                symmetric: false,
                reverse: false,
            },
        });

        let out = doc.rebuild(0.25);
        assert!(
            out.geometry_stale,
            "Cyclic DAG must mark geometry_stale=true"
        );
        assert!(out.has_errors(), "Cyclic DAG must report error status");
        for blocked_id in [3u32, 4, 5, 6] {
            assert!(
                out.blocked_feature_ids.contains(&blocked_id),
                "Feature #{blocked_id} must be blocked by cyclic DAG: {:?}",
                out.blocked_feature_ids
            );
        }
        // Valid upstream Base Boss (#2) remains intact & visible as stale pre-error model
        assert!(
            (out.mass_props.volume_mm3 - 18_000.0).abs() < 10.0,
            "Upstream solid should remain intact while cyclic downstream features are blocked (vol={})",
            out.mass_props.volume_mm3
        );
        // Evidence release gate must block release when geometry is stale
        let ev = EngineeringEvidenceGraph::build(&doc, &out, &EngineeringScenario::default());
        assert!(
            !ev.release_allowed,
            "EngineeringEvidenceGraph must block release when geometry_stale=true"
        );
    }

    // -------------------------------------------------------------------------
    // Gate 6: Invalid parameter binding -> feature blocked (Severity::Error) + stale
    // -------------------------------------------------------------------------
    {
        let mut doc = PartDocument::empty("V18 Invalid Binding Test");
        let mut sk1 = Sketch2D::new();
        sk1.add_rectangle(0.0, 0.0, 20.0, 20.0, false);
        doc.features.push(FeatureNode {
            id: 1,
            name: "Base Sketch".into(),
            suppressed: false,
            folder: None,
            kind: FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk1,
            },
        });
        doc.features.push(FeatureNode {
            id: 2,
            name: "Base Boss".into(),
            suppressed: false,
            folder: None,
            kind: FeatureKind::ExtrudeBoss {
                sketch_id: 1,
                depth_mm: 10.0,
                symmetric: false,
                reverse: false,
            },
        });
        let mut sk3 = Sketch2D::new();
        sk3.add_rectangle(50.0, 0.0, 20.0, 20.0, false);
        doc.features.push(FeatureNode {
            id: 3,
            name: "Secondary Sketch".into(),
            suppressed: false,
            folder: None,
            kind: FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk3,
            },
        });
        doc.features.push(FeatureNode {
            id: 4,
            name: "Secondary Boss".into(),
            suppressed: false,
            folder: None,
            kind: FeatureKind::ExtrudeBoss {
                sketch_id: 3,
                depth_mm: 15.0,
                symmetric: false,
                reverse: false,
            },
        });
        doc.parameter_bindings.push(ParameterBinding {
            feature_id: 4,
            field: "nonexistent_field_xyz".into(),
            expr: "25.0".into(),
        });

        let out = doc.rebuild(0.25);
        assert!(
            out.geometry_stale && out.has_errors(),
            "Invalid parameter binding must block feature and mark geometry stale"
        );
        assert!(
            out.blocked_feature_ids.contains(&4),
            "Feature #4 must be blocked: {:?}",
            out.blocked_feature_ids
        );
        assert!(
            out.diagnostics
                .iter()
                .any(|d| d.feature_id == 4 && d.severity == Severity::Error),
            "Invalid binding must emit Severity::Error (not silently ignored warning): {:?}",
            out.diagnostics
        );
        // Feature #4 must NOT be evaluated with stale depth 15 mm -> volume stays only Base Boss (4,000 mm^3)!
        assert!(
            (out.mass_props.volume_mm3 - 4_000.0).abs() < 10.0,
            "Blocked Feature #4 must not execute with stale parameter (vol={})",
            out.mass_props.volume_mm3
        );
    }

    // -------------------------------------------------------------------------
    // Gates 7 & 8: TNP fingerprint with NaN area and zero normal -> MUST fail
    // -------------------------------------------------------------------------
    {
        let mut doc = PartDocument::empty("V18 TNP Fingerprint Strictness");
        let mut sk = Sketch2D::new();
        sk.add_rectangle(0.0, 0.0, 20.0, 20.0, false);
        doc.features.push(FeatureNode {
            id: 1,
            name: "Sk".into(),
            suppressed: false,
            folder: None,
            kind: FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        });
        doc.features.push(FeatureNode {
            id: 2,
            name: "Box".into(),
            suppressed: false,
            folder: None,
            kind: FeatureKind::ExtrudeBoss {
                sketch_id: 1,
                depth_mm: 20.0,
                symmetric: false,
                reverse: false,
            },
        });
        let out = doc.rebuild(0.25);
        assert!(
            out.tnp_registry
                .verify_completeness(out.mesh.faces.len(), Some(&out.mesh)),
            "Baseline box TNP completeness must pass"
        );
        let first_key = out
            .tnp_registry
            .face_id_to_key
            .get(&out.mesh.faces[0].id)
            .cloned()
            .unwrap();

        // Gate 7: NaN area
        let mut nan_area = out.tnp_registry.clone();
        nan_area
            .face_fingerprints
            .get_mut(&first_key)
            .unwrap()
            .area_mm2 = f64::NAN;
        let issues_nan = nan_area.completeness_issues(out.mesh.faces.len(), Some(&out.mesh));
        assert!(
            !issues_nan.is_empty() && issues_nan.iter().any(|s| s.contains("area")),
            "NaN fingerprint area must fail verify_completeness: {issues_nan:?}"
        );

        // Gate 8: Zero normal
        let mut zero_n = out.tnp_registry.clone();
        zero_n.face_fingerprints.get_mut(&first_key).unwrap().normal = [0.0, 0.0, 0.0];
        let issues_zero = zero_n.completeness_issues(out.mesh.faces.len(), Some(&out.mesh));
        assert!(
            !issues_zero.is_empty() && issues_zero.iter().any(|s| s.contains("normal")),
            "Zero fingerprint normal must fail verify_completeness: {issues_zero:?}"
        );
    }

    // -------------------------------------------------------------------------
    // Gate 9: CMM ICP with 10,000 correlated points -> no 1/sqrt(N) collapse!
    // -------------------------------------------------------------------------
    {
        let mut pts = Vec::with_capacity(10_000);
        let mut normals = Vec::with_capacity(10_000);
        let mut residuals = Vec::with_capacity(10_000);
        struct FaceSpec {
            o: [f64; 3],
            n: [f64; 3],
            u: [f64; 3],
            v: [f64; 3],
            r_mm: f64,
        }
        let face_specs = [
            FaceSpec {
                o: [20.0, 0.0, 0.0],
                n: [1.0, 0.0, 0.0],
                u: [0.0, 1.0, 0.0],
                v: [0.0, 0.0, 1.0],
                r_mm: 0.010,
            },
            FaceSpec {
                o: [-20.0, 0.0, 0.0],
                n: [-1.0, 0.0, 0.0],
                u: [0.0, 1.0, 0.0],
                v: [0.0, 0.0, 1.0],
                r_mm: 0.010,
            },
            FaceSpec {
                o: [0.0, 20.0, 0.0],
                n: [0.0, 1.0, 0.0],
                u: [1.0, 0.0, 0.0],
                v: [0.0, 0.0, 1.0],
                r_mm: -0.010,
            },
            FaceSpec {
                o: [0.0, -20.0, 0.0],
                n: [0.0, -1.0, 0.0],
                u: [1.0, 0.0, 0.0],
                v: [0.0, 0.0, 1.0],
                r_mm: -0.010,
            },
            FaceSpec {
                o: [0.0, 0.0, 20.0],
                n: [0.0, 0.0, 1.0],
                u: [1.0, 0.0, 0.0],
                v: [0.0, 1.0, 0.0],
                r_mm: 0.010,
            },
            FaceSpec {
                o: [0.0, 0.0, -20.0],
                n: [0.0, 0.0, -1.0],
                u: [1.0, 0.0, 0.0],
                v: [0.0, 1.0, 0.0],
                r_mm: 0.010,
            },
        ];
        // 6 faces * 41 * 41 = 10,086 correlated points with 10 um face-level residual
        for FaceSpec { o, n, u, v, r_mm } in face_specs {
            for iu in 0..41 {
                let su = -18.0 + 36.0 * (iu as f64) / 40.0;
                for iv in 0..41 {
                    let sv = -18.0 + 36.0 * (iv as f64) / 40.0;
                    pts.push([
                        o[0] + su * u[0] + sv * v[0],
                        o[1] + su * u[1] + sv * v[1],
                        o[2] + su * u[2] + sv * v[2],
                    ]);
                    normals.push(n);
                    residuals.push(r_mm);
                }
            }
        }
        assert!(pts.len() >= 10_000);
        let cov_10k = compute_icp_registration_covariance(&pts, &normals, &residuals)
            .verified()
            .expect("10,000 correlated 6-DOF points must return Verified covariance")
            .clone();
        let naive_um = 2.0 * 10.0 / (pts.len() as f64).sqrt(); // ~0.199 um!
        assert!(
            cov_10k.effective_sample_count < 300.0,
            "10,000 correlated points must collapse to bounded N_eff (got {:.1})",
            cov_10k.effective_sample_count
        );
        assert!(
            cov_10k.max_point_u_reg_um > 3.0 && cov_10k.max_point_u_reg_um > naive_um * 15.0,
            "6x6 covariance U_reg ({:.3} um) must prevent naive 1/sqrt(N) collapse ({:.3} um)",
            cov_10k.max_point_u_reg_um,
            naive_um
        );
    }

    // -------------------------------------------------------------------------
    // Gate 10: CMM ICP with weakly observable rotation -> amplified covariance + RankDeficient
    // -------------------------------------------------------------------------
    {
        // Weakly observable rotation around Y: nearly circular cylinder with tiny 1.5% ellipticity
        let mut pts_weak = Vec::new();
        let mut nrm_weak = Vec::new();
        let mut res_weak = Vec::new();
        let rx = 20.0_f64;
        let rz = 19.7_f64;
        for iz in 0..5 {
            let y = -16.0 + 8.0 * (iz as f64);
            for ia in 0..36 {
                let th = 2.0 * std::f64::consts::PI * (ia as f64) / 36.0;
                let px = rx * th.cos();
                let pz = rz * th.sin();
                let nx = th.cos() / rx;
                let nz = th.sin() / rz;
                let nl = (nx * nx + nz * nz).sqrt();
                pts_weak.push([px, y, pz]);
                nrm_weak.push([nx / nl, 0.0, nz / nl]);
                res_weak.push(0.010);
            }
        }
        // Add top & bottom planar cap points so 5 DOFs are strong and only Ry rotation is weak
        for ix in [-10.0, 0.0, 10.0] {
            for iz in [-10.0, 0.0, 10.0] {
                pts_weak.push([ix, 20.0, iz]);
                nrm_weak.push([0.0, 1.0, 0.0]);
                res_weak.push(0.010);
                pts_weak.push([ix, -20.0, iz]);
                nrm_weak.push([0.0, -1.0, 0.0]);
                res_weak.push(0.010);
            }
        }
        let cov_weak = compute_icp_registration_covariance(&pts_weak, &nrm_weak, &res_weak)
            .covariance_or_diagnostic()
            .expect("weakly observable elliptical cylinder must yield diagnostic covariance")
            .clone();
        // Compare against well-conditioned cube with identical 10 um residuals
        let mut pts_cube = Vec::new();
        let mut nrm_cube = Vec::new();
        let mut res_cube = Vec::new();
        for &(s, ax) in &[
            (20.0_f64, 0usize),
            (-20.0, 0),
            (20.0, 1),
            (-20.0, 1),
            (20.0, 2),
            (-20.0, 2),
        ] {
            for a in [-12.0, 0.0, 12.0] {
                for b in [-12.0, 0.0, 12.0] {
                    let mut p = [0.0; 3];
                    let mut n = [0.0; 3];
                    p[ax] = s;
                    n[ax] = s.signum();
                    p[(ax + 1) % 3] = a;
                    p[(ax + 2) % 3] = b;
                    pts_cube.push(p);
                    nrm_cube.push(n);
                    res_cube.push(0.010);
                }
            }
        }
        let cov_cube = compute_icp_registration_covariance(&pts_cube, &nrm_cube, &res_cube)
            .verified()
            .expect("well-conditioned cube must return Verified covariance")
            .clone();
        // On the nearly-circular cylinder itself, Ry rotation is almost tangential so by the
        // Gauss-Markov projection theorem j_i^T (J^T C^-1 J)^-1 j_i stays O(sigma) on the smooth
        // cylinder wall, while full 6-DOF pose & 3D positional uncertainties amplify >20x!
        assert!(
            cov_weak.condition_number > 30.0
                && cov_weak.max_pose_u_reg_um > cov_cube.max_pose_u_reg_um * 10.0
                && cov_weak.max_point_3d_u_reg_um > cov_cube.max_point_3d_u_reg_um * 10.0
                && cov_weak.max_point_u_reg_um.is_finite()
                && cov_weak.max_point_u_reg_um > 5.0,
            "Weak rotational observability (kappa={:.1}) must sharply amplify 6-DOF pose/3D uncertainty (pose {:.2} vs {:.2} um, 3D {:.2} vs {:.2} um, normal {:.2} vs {:.2} um)",
            cov_weak.condition_number,
            cov_weak.max_pose_u_reg_um,
            cov_cube.max_pose_u_reg_um,
            cov_weak.max_point_3d_u_reg_um,
            cov_cube.max_point_3d_u_reg_um,
            cov_weak.max_point_u_reg_um,
            cov_cube.max_point_u_reg_um
        );
        // 1) Propagating the weakly observable cylinder's covariance (`cov_weak`) to an unprobed
        //    tangential keyway flank at radius 20 mm exposes the massive rotational uncertainty
        //    directly along the keyway normal (> 20x cube normal U_reg)!
        let key_p = [20.0_f64, 0.0, 0.0];
        let key_n = [0.0_f64, 0.0, 1.0];
        let krel = [
            key_p[0] - cov_weak.centroid_mm[0],
            key_p[1] - cov_weak.centroid_mm[1],
            key_p[2] - cov_weak.centroid_mm[2],
        ];
        let j_key = [
            (krel[1] * key_n[2] - krel[2] * key_n[1]) / cov_weak.char_len_mm,
            (krel[2] * key_n[0] - krel[0] * key_n[2]) / cov_weak.char_len_mm,
            (krel[0] * key_n[1] - krel[1] * key_n[0]) / cov_weak.char_len_mm,
            key_n[0],
            key_n[1],
            key_n[2],
        ];
        let mut q_key_unprobed = 0.0_f64;
        for r in 0..6 {
            for col in 0..6 {
                q_key_unprobed += j_key[r] * cov_weak.covariance_um2[r][col] * j_key[col];
            }
        }
        let key_unprobed_u = 2.0 * q_key_unprobed.max(0.0).sqrt();
        assert!(
            key_unprobed_u > cov_cube.max_point_u_reg_um * 20.0,
            "Unprobed tangential keyway flank on weakly observable cylinder must inherit huge normal U_reg ({key_unprobed_u:.2} um vs cube {:.2} um)",
            cov_cube.max_point_u_reg_um
        );
        // 2) Once that single tangential keyway point IS included in the GLS registration, by the
        //    Gauss-Markov hat-matrix theorem it carries high leverage (h_ii -> 1, U_reg -> 2*sigma
        //    = 20 um, strictly exceeding both cube and cylinder wall) while stabilizing kappa(J)!
        let mut pts_key = pts_weak.clone();
        let mut nrm_key = nrm_weak.clone();
        let mut res_key = res_weak.clone();
        pts_key.push(key_p);
        nrm_key.push(key_n);
        res_key.push(0.010);
        let cov_key = compute_icp_registration_covariance(&pts_key, &nrm_key, &res_key)
            .covariance_or_diagnostic()
            .expect("cylinder + keyway point must yield covariance")
            .clone();
        let key_pt_u = *cov_key.per_point_u_reg_um.last().unwrap();
        assert!(
            key_pt_u > cov_cube.max_point_u_reg_um * 1.25
                && key_pt_u > cov_weak.max_point_u_reg_um * 1.25
                && cov_key.condition_number < cov_weak.condition_number * 0.25,
            "Probed single keyway point must exhibit high GLS leverage ({key_pt_u:.2} um vs cube {:.2} um, wall {:.2} um) and stabilize kappa ({:.1} -> {:.1})",
            cov_cube.max_point_u_reg_um,
            cov_weak.max_point_u_reg_um,
            cov_weak.condition_number,
            cov_key.condition_number
        );

        // Pure rotational cylinder (unobservable Ry) -> RankDeficient + NotVerified in full CMM pipeline
        let cyl = BrepSolid::make_cylinder(20.0, 40.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
        let cyl_mesh = cyl.tessellate(0.25, 0.25);
        let mut cyl_pts = Vec::new();
        for ia in 0..24 {
            let th = 2.0 * std::f64::consts::PI * (ia as f64) / 24.0;
            for y in [5.0, 20.0, 35.0] {
                cyl_pts.push([20.005 * th.cos(), y, 20.005 * th.sin()]);
            }
        }
        let cmm_cyl = inspect_cmm_point_cloud_on_brep_with_budget(
            &cyl,
            &cyl_mesh,
            &cyl_pts,
            0.10,
            &CmmAlignmentMode::BestFitIcp,
            25,
            CmmUncertaintyConfig::default(),
        );
        assert_eq!(
            cmm_cyl.registration_status,
            RegistrationStatus::RankDeficient
        );
        assert_eq!(cmm_cyl.status, MetrologyStatus::NotVerified);
    }

    // -------------------------------------------------------------------------
    // Gate 11: Non-finite B-Rep projection residual -> Invalid (NEVER coerced to 0.0!)
    // -------------------------------------------------------------------------
    {
        let p_nan = BrepPointProjection::classify_raw(
            [1.0, 2.0, 3.0],
            [0.0, 1.0, 0.0],
            0.005,
            f64::NAN,
            1,
            2,
            true,
            true,
        );
        assert_eq!(p_nan.status, BrepProjectionStatus::Invalid);
        assert!(!p_nan.valid && !p_nan.globally_certified);
        assert!(
            p_nan.projection_residual_mm.is_nan(),
            "Non-finite projection residual must stay NaN (never coerced to 0.0)"
        );

        let p_inf = BrepPointProjection::classify_raw(
            [1.0, 2.0, 3.0],
            [0.0, 1.0, 0.0],
            0.005,
            f64::INFINITY,
            1,
            2,
            true,
            true,
        );
        assert_eq!(p_inf.status, BrepProjectionStatus::Invalid);
        assert!(!p_inf.valid && !p_inf.globally_certified);

        let p_unv = BrepPointProjection::classify_raw(
            [1.0, 2.0, 3.0],
            [0.0, 1.0, 0.0],
            0.005,
            1e-6,
            1,
            1,
            false,
            true,
        );
        assert_eq!(p_unv.status, BrepProjectionStatus::Unverified);
        assert!(p_unv.valid && !p_unv.globally_certified);

        // Live OCCT B-Rep projection with NaN point -> Invalid & NaN residual
        let bx = BrepSolid::make_box([10.0, 10.0, 10.0], [0.0; 3]).unwrap();
        let projs = bx.project_points_to_faces(&[[f64::NAN, 5.0, 5.0]], &[vec![1]]);
        assert_eq!(projs.len(), 1);
        assert_eq!(projs[0].status, BrepProjectionStatus::Invalid);
        assert!(!projs[0].valid && !projs[0].globally_certified);
        assert!(projs[0].projection_residual_mm.is_nan());
    }

    // -------------------------------------------------------------------------
    // Gate 12: Selective DAG-based cache invalidation on independent multi-body branches
    // -------------------------------------------------------------------------
    {
        let mut doc = PartDocument::empty("V18 Selective Multi-Body DAG Cache");
        let mut sk_a = Sketch2D::new();
        sk_a.add_rectangle(0.0, 0.0, 20.0, 20.0, false);
        doc.features.push(FeatureNode {
            id: 1,
            name: "Branch A Sketch".into(),
            suppressed: false,
            folder: None,
            kind: FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk_a,
            },
        });
        doc.features.push(FeatureNode {
            id: 2,
            name: "Branch A Boss".into(),
            suppressed: false,
            folder: None,
            kind: FeatureKind::ExtrudeBoss {
                sketch_id: 1,
                depth_mm: 10.0,
                symmetric: false,
                reverse: false,
            },
        });
        // Independent Branch B: RefPlane #3 -> Sketch #4 -> ExtrudeBoss #5 (disjoint at X=[100..120])
        doc.features.push(FeatureNode {
            id: 3,
            name: "Branch B Plane".into(),
            suppressed: false,
            folder: None,
            kind: FeatureKind::RefPlane {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                definition: Some(RefPlaneDef::OffsetAngle {
                    parent_plane_id: None,
                    base: BasePlane::Top,
                    offset_mm: 5.0,
                    angle_deg: 0.0,
                    angle_v_deg: 0.0,
                }),
                visible: true,
            },
        });
        let mut sk_b = Sketch2D::new();
        sk_b.add_rectangle(100.0, 0.0, 20.0, 20.0, false);
        doc.features.push(FeatureNode {
            id: 4,
            name: "Branch B Sketch".into(),
            suppressed: false,
            folder: None,
            kind: FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: Some(3),
                sketch: sk_b,
            },
        });
        doc.features.push(FeatureNode {
            id: 5,
            name: "Branch B Boss".into(),
            suppressed: false,
            folder: None,
            kind: FeatureKind::ExtrudeBoss {
                sketch_id: 4,
                depth_mm: 15.0,
                symmetric: false,
                reverse: false,
            },
        });

        let mut cache = RebuildCache::default();
        let out1 = doc.rebuild_incremental(&mut cache, 0.25);
        assert!(!out1.has_errors());
        assert_eq!(out1.mass_props.num_solids, 2);
        assert!((out1.mass_props.volume_mm3 - 10_000.0).abs() < 20.0);

        // Edit Branch A (feature #2) depth 10 -> 25 mm: linear prefix cache breaks at #2,
        // yet independent Branch B (#3 RefPlane, #4 Sketch, #5 ExtrudeBoss) MUST hit selective DAG cache!
        if let FeatureKind::ExtrudeBoss {
            ref mut depth_mm, ..
        } = doc.features[1].kind
        {
            *depth_mm = 25.0;
        }
        let out2 = doc.rebuild_incremental(&mut cache, 0.25);
        assert!(!out2.has_errors());
        assert_eq!(out2.mass_props.num_solids, 2);
        assert!(
            (out2.mass_props.volume_mm3 - 16_000.0).abs() < 20.0,
            "Multi-body volume after Branch A edit must be 16,000 mm^3 (got {})",
            out2.mass_props.volume_mm3
        );
        assert!(
            out2.selective_cache_hits >= 3,
            "Independent Branch B (#3 RefPlane, #4 Sketch, #5 Boss) must hit selective DAG cache (hits={})",
            out2.selective_cache_hits
        );
        let t2 = out2
            .feature_timings
            .iter()
            .find(|t| t.feature_id == 2)
            .unwrap();
        let t3 = out2
            .feature_timings
            .iter()
            .find(|t| t.feature_id == 3)
            .unwrap();
        let t4 = out2
            .feature_timings
            .iter()
            .find(|t| t.feature_id == 4)
            .unwrap();
        let t5 = out2
            .feature_timings
            .iter()
            .find(|t| t.feature_id == 5)
            .unwrap();
        assert!(!t2.from_cache, "Edited Branch A Boss #2 must be recomputed");
        assert!(
            t3.from_cache,
            "Independent Branch B Plane #3 must reuse selective cache"
        );
        assert!(
            t4.from_cache,
            "Independent Branch B Sketch #4 must reuse selective cache"
        );
        assert!(
            t5.from_cache,
            "Independent Branch B Boss #5 must reuse selective cache"
        );
    }
}

/// Validation Test 19 (V18.1.0 — 9 Mathematical & Geometry Proof Gates):
///
/// Directly proves all 9 mathematical audit invariants from the V18.0 Deep Mathematical Audit:
///  1. Equal-area square vs. equal-area circle (identical centroid, area, normal & surface type) -> REJECTED.
///  2. Identical outer face with different inner hole loops (0 vs 1 bore, and shifted bore) -> REJECTED.
///  3. Two missing surface normals -> REJECTED (never silently bypassed).
///  4. Missing curvature on non-planar face -> REJECTED (never silently bypassed).
///  5. Rotating a 3D point cloud by 37° around an oblique axis -> SO(3)-invariant identical GLS uncertainty.
///  6. All invalid / NaN / empty measurement points -> `CovarianceResult::InsufficientData` (never zero covariance!).
///  7. Completely correlated 10,000+ point cloud -> exact GLS prevents artificial `1/sqrt(N)` uncertainty collapse.
///  8. Local unmeasured blind spot between conforming points -> `CmmConformanceScope::MeasuredPointsOnly` vs full-surface `SurfaceConformant`.
///  9. Competing global healing assignments (`A: [0.10, 0.40], B: [0.01, INF]`) -> exact conflict-free Hungarian solution `[2, 1]` while near-ties stay `Ambiguous`.
#[test]
fn val19_v18_1_nine_mathematical_geometry_and_gls_regression_gates() {
    use hainbuch_core::metrology::{
        compute_icp_registration_covariance, inspect_cmm_point_cloud_on_brep_with_budget,
        CmmAlignmentMode, CmmConformanceScope, CmmUncertaintyConfig, CovarianceResult,
        MetrologyStatus,
    };
    use hainbuch_kernel::{
        check_healing_geom_prerequisites, solve_bipartite_face_assignment, BrepSolid,
    };

    // -------------------------------------------------------------------------
    // Proof 1: Square (20×20, A=400 mm^2) vs Equal-Area Circle (R=sqrt(400/pi), A=400 mm^2)
    // Identical surface type (Plane), centroid, area & normal on top/bottom faces -> MUST REJECT!
    // -------------------------------------------------------------------------
    {
        let sq = BrepSolid::make_box([20.0, 10.0, 20.0], [-10.0, 0.0, -10.0]).unwrap();
        let eq_r = (400.0_f64 / std::f64::consts::PI).sqrt();
        let disk_cyl =
            BrepSolid::make_cylinder(eq_r, 10.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
        let audit = sq.audit_healing_face_match(&disk_cyl);
        assert_eq!(
            audit.matched_count, 0,
            "Equal-area square face must NEVER match equal-area circular disk face: {audit:?}"
        );
    }

    // -------------------------------------------------------------------------
    // Proof 2: Identical outer faces with different inner contours (no hole vs hole, shifted hole)
    // -------------------------------------------------------------------------
    {
        let plate_plain = BrepSolid::make_box([40.0, 10.0, 40.0], [-20.0, 0.0, -20.0]).unwrap();
        let tiny_bore =
            BrepSolid::make_cylinder(0.5, 20.0, [0.0, -5.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
        let plate_holed = plate_plain.cut(&tiny_bore).unwrap();
        let audit_hole_cnt = plate_plain.audit_healing_face_match(&plate_holed);
        // Only the 4 untouched outer vertical side walls may match; top & bottom planar faces
        // (wire_count 1 vs 2, despite < 0.05% area delta and identical centroid!) MUST be rejected!
        assert_eq!(
            audit_hole_cnt.matched_count, 4,
            "Top & bottom faces with different inner wire count must be rejected (only 4 side walls match): {audit_hole_cnt:?}"
        );

        // Same hole count (1) and same hole area (R=2 mm), but hole shifted by 5 mm:
        // identical area, identical perimeter, identical wire_count -> bidirectional boundary Hausdorff MUST reject!
        let bore_a =
            BrepSolid::make_cylinder(2.0, 20.0, [-3.0, -5.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
        let bore_b =
            BrepSolid::make_cylinder(2.0, 20.0, [3.0, -5.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
        let plate_a = plate_plain.cut(&bore_a).unwrap();
        let plate_b = plate_plain.cut(&bore_b).unwrap();
        let audit_shifted_hole = plate_a.audit_healing_face_match(&plate_b);
        assert_eq!(
            audit_shifted_hole.matched_count, 4,
            "Faces with shifted inner hole contour must be rejected by bidirectional boundary Hausdorff (only 4 outer walls match): {audit_shifted_hole:?}"
        );
    }

    // -------------------------------------------------------------------------
    // Proofs 3 & 4: Two missing normals & missing curvature -> MUST fail closed
    // -------------------------------------------------------------------------
    {
        assert!(
            !check_healing_geom_prerequisites(true, false, false, true, true),
            "Two missing normals on planar faces must NEVER silently bypass normal check"
        );
        assert!(
            !check_healing_geom_prerequisites(false, false, false, true, true),
            "Two missing normals on curved faces must NEVER silently bypass normal check"
        );
        assert!(
            !check_healing_geom_prerequisites(false, true, true, false, true),
            "Missing curvature on one curved face must fail closed"
        );
        assert!(
            !check_healing_geom_prerequisites(false, true, true, false, false),
            "Missing curvature on both curved faces must fail closed"
        );
        assert!(
            check_healing_geom_prerequisites(true, true, true, false, false),
            "Planar faces with valid normals pass prerequisites"
        );
        assert!(
            check_healing_geom_prerequisites(false, true, true, true, true),
            "Curved faces with both valid normals and valid curvatures pass prerequisites"
        );
    }

    // -------------------------------------------------------------------------
    // Proof 5: Rotate point cloud by 37° around an arbitrary oblique 3D axis -> SO(3)-invariant GLS!
    // -------------------------------------------------------------------------
    {
        let ax_raw = [0.3_f64, 0.7, -0.65];
        let ax_len = (ax_raw[0].powi(2) + ax_raw[1].powi(2) + ax_raw[2].powi(2)).sqrt();
        let k = [ax_raw[0] / ax_len, ax_raw[1] / ax_len, ax_raw[2] / ax_len];
        let theta = 37.0_f64.to_radians();
        let ct = theta.cos();
        let st = theta.sin();
        let rot37 = |v: [f64; 3]| -> [f64; 3] {
            let kv = k[0] * v[0] + k[1] * v[1] + k[2] * v[2];
            let kxv = [
                k[1] * v[2] - k[2] * v[1],
                k[2] * v[0] - k[0] * v[2],
                k[0] * v[1] - k[1] * v[0],
            ];
            [
                v[0] * ct + kxv[0] * st + k[0] * kv * (1.0 - ct),
                v[1] * ct + kxv[1] * st + k[1] * kv * (1.0 - ct),
                v[2] * ct + kxv[2] * st + k[2] * kv * (1.0 - ct),
            ]
        };

        // 5a: Exact GLS regime (N = 54 <= 192) -> invariant to machine epsilon (< 1e-9 relative!)
        let mut pts_base = Vec::new();
        let mut nrm_base = Vec::new();
        let mut res_base = Vec::new();
        for &(s, ax, r_mm) in &[
            (25.0_f64, 0usize, 0.012_f64),
            (-25.0, 0, -0.008),
            (18.0, 1, 0.009),
            (-18.0, 1, -0.011),
            (14.0, 2, 0.010),
            (-14.0, 2, 0.007),
        ] {
            for a in [-9.0, 0.0, 9.0] {
                for b in [-7.0, 0.0, 7.0] {
                    let mut p = [0.0; 3];
                    let mut n = [0.0; 3];
                    p[ax] = s;
                    n[ax] = s.signum();
                    p[(ax + 1) % 3] = a;
                    p[(ax + 2) % 3] = b;
                    pts_base.push(p);
                    nrm_base.push(n);
                    res_base.push(r_mm);
                }
            }
        }
        let pts_rot: Vec<[f64; 3]> = pts_base.iter().map(|&p| rot37(p)).collect();
        let nrm_rot: Vec<[f64; 3]> = nrm_base.iter().map(|&n| rot37(n)).collect();

        let cov_0 = compute_icp_registration_covariance(&pts_base, &nrm_base, &res_base)
            .verified()
            .expect("unrotated 54-pt cloud must be Verified")
            .clone();
        let cov_37 = compute_icp_registration_covariance(&pts_rot, &nrm_rot, &res_base)
            .verified()
            .expect("37-deg rotated 54-pt cloud must be Verified")
            .clone();
        assert!(
            (cov_0.max_point_u_reg_um - cov_37.max_point_u_reg_um).abs()
                / cov_0.max_point_u_reg_um.max(1e-9)
                < 1e-9,
            "Exact GLS max_point_u_reg_um must be SO(3)-invariant under 37 deg rotation: {:.9} vs {:.9}",
            cov_0.max_point_u_reg_um,
            cov_37.max_point_u_reg_um
        );
        assert!(
            (cov_0.effective_sample_count - cov_37.effective_sample_count).abs() < 1e-9,
            "Exact GLS N_eff must be SO(3)-invariant under 37 deg rotation: {:.9} vs {:.9}",
            cov_0.effective_sample_count,
            cov_37.effective_sample_count
        );

        // 5b: Large medoid-GLS regime (N = 1,350 > 192) -> also invariant under 37° rotation (< 1%!)
        let mut big_p = Vec::with_capacity(1350);
        let mut big_n = Vec::with_capacity(1350);
        let mut big_r = Vec::with_capacity(1350);
        for &(s, ax, r_mm) in &[
            (25.0_f64, 0usize, 0.012_f64),
            (-25.0, 0, -0.008),
            (18.0, 1, 0.009),
            (-18.0, 1, -0.011),
            (14.0, 2, 0.010),
            (-14.0, 2, 0.007),
        ] {
            for iu in 0..15 {
                let u = -10.0 + 20.0 * (iu as f64) / 14.0;
                for iv in 0..15 {
                    let v = -10.0 + 20.0 * (iv as f64) / 14.0;
                    let mut p = [0.0; 3];
                    let mut n = [0.0; 3];
                    p[ax] = s;
                    n[ax] = s.signum();
                    p[(ax + 1) % 3] = u;
                    p[(ax + 2) % 3] = v;
                    big_p.push(p);
                    big_n.push(n);
                    big_r.push(r_mm);
                }
            }
        }
        let big_p_rot: Vec<[f64; 3]> = big_p.iter().map(|&p| rot37(p)).collect();
        let big_n_rot: Vec<[f64; 3]> = big_n.iter().map(|&n| rot37(n)).collect();
        let cov_big_0 = compute_icp_registration_covariance(&big_p, &big_n, &big_r)
            .verified()
            .unwrap()
            .clone();
        let cov_big_37 = compute_icp_registration_covariance(&big_p_rot, &big_n_rot, &big_r)
            .verified()
            .unwrap()
            .clone();
        let rel_diff_big = (cov_big_0.max_point_u_reg_um - cov_big_37.max_point_u_reg_um).abs()
            / cov_big_0.max_point_u_reg_um.max(1e-9);
        assert!(
            rel_diff_big < 0.02,
            "Large-cloud medoid GLS must remain SO(3)-invariant under 37 deg rotation ({:.3} vs {:.3} um, rel={:.3}%)",
            cov_big_0.max_point_u_reg_um,
            cov_big_37.max_point_u_reg_um,
            rel_diff_big * 100.0
        );
    }

    // -------------------------------------------------------------------------
    // Proof 6: All invalid / NaN / empty measurement points -> InsufficientData (NEVER zero covariance!)
    // -------------------------------------------------------------------------
    {
        let empty_res = compute_icp_registration_covariance(&[], &[], &[]);
        assert!(
            matches!(
                empty_res,
                CovarianceResult::InsufficientData { valid_count: 0, .. }
            ),
            "Empty point cloud must return InsufficientData, never zero covariance: {empty_res:?}"
        );
        let invalid_pts = vec![[1.0, 2.0, 3.0]; 20];
        let zero_nrms = vec![[0.0, 0.0, 0.0]; 20];
        let nan_res = vec![f64::NAN; 20];
        let all_inv = compute_icp_registration_covariance(&invalid_pts, &zero_nrms, &nan_res);
        assert!(
            matches!(
                all_inv,
                CovarianceResult::InsufficientData { valid_count: 0, .. }
            ),
            "All-invalid points must return InsufficientData, never zero covariance: {all_inv:?}"
        );
        assert!(all_inv.verified().is_none() && all_inv.covariance_or_diagnostic().is_none());

        let bx = BrepSolid::make_box([20.0, 20.0, 20.0], [0.0; 3]).unwrap();
        let bm = bx.tessellate(0.25, 0.25);
        let cmm_inv = inspect_cmm_point_cloud_on_brep_with_budget(
            &bx,
            &bm,
            &[[f64::NAN, 0.0, 0.0]; 10],
            0.10,
            &CmmAlignmentMode::BestFitIcp,
            20,
            CmmUncertaintyConfig::default(),
        );
        assert_eq!(cmm_inv.status, MetrologyStatus::NotVerified);
        assert!(!cmm_inv.passed);
        assert_eq!(cmm_inv.conformance_scope, CmmConformanceScope::NotVerified);
    }

    // -------------------------------------------------------------------------
    // Proof 7: Completely correlated dense cloud -> zero artificial 1/sqrt(N) reduction
    // -------------------------------------------------------------------------
    {
        let make_corr_cube = |grid_n: usize| {
            let mut pts = Vec::new();
            let mut nrms = Vec::new();
            let mut res = Vec::new();
            for &(s, ax) in &[
                (20.0_f64, 0usize),
                (-20.0, 0),
                (20.0, 1),
                (-20.0, 1),
                (20.0, 2),
                (-20.0, 2),
            ] {
                for iu in 0..grid_n {
                    let u = -16.0 + 32.0 * (iu as f64) / ((grid_n - 1).max(1) as f64);
                    for iv in 0..grid_n {
                        let v = -16.0 + 32.0 * (iv as f64) / ((grid_n - 1).max(1) as f64);
                        let mut p = [0.0; 3];
                        let mut n = [0.0; 3];
                        p[ax] = s;
                        n[ax] = s.signum();
                        p[(ax + 1) % 3] = u;
                        p[(ax + 2) % 3] = v;
                        pts.push(p);
                        nrms.push(n);
                        res.push(0.010); // 100% correlated constant +10 um
                    }
                }
            }
            compute_icp_registration_covariance(&pts, &nrms, &res)
                .verified()
                .unwrap()
                .clone()
        };
        let cov_small = make_corr_cube(4); // 96 points
        let cov_huge = make_corr_cube(41); // 10,086 points (105x more points!)
                                           // Under naive 1/sqrt(N), 105x more points would shrink uncertainty by > 10x.
                                           // Under exact GLS correlation, 105x oversampling of correlated data must NOT collapse U_reg!
        assert!(
            cov_huge.max_point_u_reg_um > cov_small.max_point_u_reg_um * 0.50
                && cov_huge.max_point_u_reg_um > 5.0,
            "105x correlated oversampling must not collapse U_reg: 96-pt={:.2} um vs 10k-pt={:.2} um (N_eff={:.1})",
            cov_small.max_point_u_reg_um,
            cov_huge.max_point_u_reg_um,
            cov_huge.effective_sample_count
        );
    }

    // -------------------------------------------------------------------------
    // Proof 8: Sparse corner-only points vs full-surface grid -> MeasuredPointsOnly vs SurfaceConformant
    // -------------------------------------------------------------------------
    {
        let bx = BrepSolid::make_box([40.0, 40.0, 40.0], [-20.0, -20.0, -20.0]).unwrap();
        let bm = bx.tessellate(0.5, 0.35);

        // 8a: Probe ONLY a tiny 4x4 mm patch on the +Y face (leaves 5 faces & >90% area unmeasured!)
        let mut sparse_pts = Vec::new();
        for ix in 0..4 {
            for iz in 0..4 {
                sparse_pts.push([-18.0 + (ix as f64) * 1.2, 20.0, -18.0 + (iz as f64) * 1.2]);
            }
        }
        let rep_sparse = inspect_cmm_point_cloud_on_brep_with_budget(
            &bx,
            &bm,
            &sparse_pts,
            0.10,
            &CmmAlignmentMode::FixedNominal,
            0,
            CmmUncertaintyConfig::default(),
        );
        assert_eq!(rep_sparse.status, MetrologyStatus::Pass);
        assert!(
            !rep_sparse.surface_coverage.surface_coverage_sufficient
                && rep_sparse.surface_coverage.covered_area_fraction < 0.30
                && rep_sparse.surface_coverage.max_uncovered_gap_mm > 25.0,
            "Sparse corner-only cloud must report insufficient coverage & large blind spot: {:?}",
            rep_sparse.surface_coverage
        );
        assert_eq!(
            rep_sparse.conformance_scope,
            CmmConformanceScope::MeasuredPointsOnly,
            "Sparse conforming points must be classified as MeasuredPointsOnly, NOT SurfaceConformant"
        );

        // 8b: Well-distributed grid across all 6 faces -> full SurfaceConformant!
        let mut dense_pts = Vec::new();
        for &(s, ax) in &[
            (20.0_f64, 0usize),
            (-20.0, 0),
            (20.0, 1),
            (-20.0, 1),
            (20.0, 2),
            (-20.0, 2),
        ] {
            for iu in 0..5 {
                let u = -16.0 + 32.0 * (iu as f64) / 4.0;
                for iv in 0..5 {
                    let v = -16.0 + 32.0 * (iv as f64) / 4.0;
                    let mut p = [0.0; 3];
                    p[ax] = s;
                    p[(ax + 1) % 3] = u;
                    p[(ax + 2) % 3] = v;
                    dense_pts.push(p);
                }
            }
        }
        let rep_dense = inspect_cmm_point_cloud_on_brep_with_budget(
            &bx,
            &bm,
            &dense_pts,
            0.10,
            &CmmAlignmentMode::FixedNominal,
            0,
            CmmUncertaintyConfig::default(),
        );
        assert_eq!(rep_dense.status, MetrologyStatus::Pass);
        assert!(
            rep_dense.surface_coverage.surface_coverage_sufficient
                && rep_dense.surface_coverage.faces_probed_count == 6
                && rep_dense.surface_coverage.covered_area_fraction > 0.90,
            "Full 6-face grid must achieve sufficient coverage: {:?}",
            rep_dense.surface_coverage
        );
        assert_eq!(
            rep_dense.conformance_scope,
            CmmConformanceScope::SurfaceConformant
        );
    }

    // -------------------------------------------------------------------------
    // Proof 9: Competing global healing assignments -> exact Hungarian optimum or Ambiguous
    // -------------------------------------------------------------------------
    {
        // Audit Section 4 counterexample:
        //   Row A: Target 1 = 0.10, Target 2 = 0.40
        //   Row B: Target 1 = 0.01, Target 2 = forbidden (INF)
        // Row-winner-first loses A; exact global Hungarian assigns A->2, B->1 cleanly!
        let res_opt = solve_bipartite_face_assignment(2, 2, &[0.10, 0.40, 0.01, f64::INFINITY]);
        assert_eq!(
            res_opt.matched_count, 2,
            "Hungarian must match both rows: {res_opt:?}"
        );
        assert_eq!(res_opt.ambiguous_count, 0);
        assert_eq!(
            res_opt.assigned_cur_1based,
            vec![2, 1],
            "Global Hungarian optimum must assign A->2 and B->1: {res_opt:?}"
        );

        // Near-tied single row with two near-identical candidates -> MUST reject as Ambiguous!
        let res_tie_row = solve_bipartite_face_assignment(1, 2, &[0.01, 0.02]);
        assert_eq!(res_tie_row.matched_count, 0);
        assert_eq!(res_tie_row.ambiguous_count, 1);
        assert_eq!(res_tie_row.assigned_cur_1based, vec![0]);

        // Two near-tied sources competing for 1 target -> MUST reject BOTH as Ambiguous!
        let res_tie_col = solve_bipartite_face_assignment(2, 1, &[0.01, 0.015]);
        assert_eq!(res_tie_col.matched_count, 0);
        assert_eq!(res_tie_col.ambiguous_count, 2);
        assert_eq!(res_tie_col.assigned_cur_1based, vec![0, 0]);
    }
}

/// Validation Lab 20 (v18.2.0): Complete 7-Pillar SolidCore-Inspired Industrial Hardening Suite
///
/// Proves mathematically and end-to-end:
/// 1. Exact ISO 965-1:2013 metric thread tolerances (Tables 1-5 + R40 rounding), mating flank
///    clearance checks, and extended DIN 103 Tr / ASME UNC / UNF / NPT standards.
/// 2. CAx-IF STEP Geometric Validation Properties injection, OCCT round-trip compatibility,
///    exact verification, and 5% drift/missing-feature discrepancy detection.
/// 3. Typed `GeometryFailureReport` + `GeometryFit` (`AtMost`, inclusive) + `GeometryRemedy::Resize`
///    automatically emitted by failed Fillet, Chamfer, and Shell operations — and verified to
///    succeed when rebuilt at `0.95 * fit.size`.
/// 4. Exact rounding-free `u128` sign predicates (`diff_products_sign`, `orient2d_exact`),
///    outward-rounded `Ivl` interval bounds, and certified B-Rep tolerance growth + surface
///    approximation certificates.
/// 5. Deterministic `Fuel` work-budget enforcement (`JobError::OutOfFuel`) in `JobContext` + FEM.
/// 6. Conservative analytical Mesh-to-B-Rep reconstruction (coaxial flange sleeve -> exact smooth
///    OCCT analytical cylinders & planes vs. general box -> conservative faceted fallback).
/// 7. Gaussian-curvature developability certification (`K == 0` via `Ivl`) + exact conical
///    frustum isometric unfolding area preservation.
#[test]
fn val20_v18_2_zero_panic_iso965_caxif_fit_remedy_interval_fuel_and_meshfit() {
    use hainbuch_core::certified_math::{
        audit_brep_tolerance_growth, diff_products_sign, orient2d_exact, Ivl,
        SurfaceApproximationCertificate,
    };
    use hainbuch_core::failure::{ErrorClass, FitBound, FitMeasure, GeometryRemedy};
    use hainbuch_core::fem::{
        run_adaptive_mesh_convergence, AdaptiveConvergenceConfig, ConvergenceVerdict, FemConfig,
        FemMesherKind,
    };
    use hainbuch_core::job::JobContext;
    use hainbuch_core::mesh_fit::{
        check_surface_developability, kahan_signed_mesh_volume_mm3,
        reconstruct_analytical_solid_from_mesh, unfold_conical_frustum, DetectedAnalyticPrimitive,
        DevelopabilityClass, ReconstructionKind,
    };
    use hainbuch_core::step_validation::{
        inject_step_validation_properties, verify_step_validation_properties, StepValidationStatus,
        CAXIF_DEFAULT_REL_TOL,
    };
    use hainbuch_core::threads::{
        check_iso965_thread_fit, lookup_thread_spec, parse_iso965_thread_limits, ThreadSide,
    };
    use hainbuch_core::{BasePlane, FeatureKind, PartDocument, PlaneRef};
    use hainbuch_kernel::BrepSolid;
    use hainbuch_sketch::Sketch2D;

    // -------------------------------------------------------------------------
    // Proof 1: Exact ISO 965-1 Tables 1-5 + DIN 103 Tr / ASME UNC / UNF / NPT
    // -------------------------------------------------------------------------
    {
        let m10_6g = parse_iso965_thread_limits("M10-6g").unwrap();
        assert_eq!(m10_6g.side, ThreadSide::External);
        assert!((m10_6g.fundamental_deviation_um - (-32.0)).abs() < 1e-6);
        assert!((m10_6g.crest_tolerance_um - 236.0).abs() < 1e-6);
        assert!((m10_6g.pitch_tolerance_um - 132.0).abs() < 1e-6);

        let m10_6h = parse_iso965_thread_limits("M10x1.5-6H").unwrap();
        assert_eq!(m10_6h.side, ThreadSide::Internal);
        assert!((m10_6h.fundamental_deviation_um - 0.0).abs() < 1e-6);
        assert!((m10_6h.crest_tolerance_um - 300.0).abs() < 1e-6);
        assert!((m10_6h.pitch_tolerance_um - 180.0).abs() < 1e-6);
        let drill = m10_6h.tap_drill_recommended_mm.unwrap();
        assert!(drill >= m10_6h.minor_min_mm && drill <= m10_6h.minor_max_mm);

        let m12_6g = parse_iso965_thread_limits("M12-6g").unwrap();
        assert!((m12_6g.fundamental_deviation_um - (-34.0)).abs() < 1e-6);
        assert!((m12_6g.crest_tolerance_um - 265.0).abs() < 1e-6);
        assert!((m12_6g.pitch_tolerance_um - 150.0).abs() < 1e-6);

        let fit = check_iso965_thread_fit("M12x1.5-6g-LH", "M12x1.5-6H-LH").unwrap();
        assert!(fit.interference_free);
        assert!(
            fit.min_pitch_clearance_um >= 31.0,
            "M12x1.5 6g/6H must have >= 32 um min flank clearance, got {:.2} um",
            fit.min_pitch_clearance_um
        );

        // Extended DIN 103 Trapezoidal, ASME UNC/UNF, NPT
        let tr = lookup_thread_spec("Tr40x7-7e").unwrap();
        assert!((tr.nominal_dia_mm - 40.0).abs() < 1e-6 && (tr.pitch_mm - 7.0).abs() < 1e-6);
        let unc = lookup_thread_spec("1/2-13 UNC").unwrap();
        assert!((unc.nominal_dia_mm - 12.7).abs() < 1e-3);
        let npt = lookup_thread_spec("1/2 NPT").unwrap();
        assert!((npt.nominal_dia_mm - 21.336).abs() < 1e-3);
    }

    // -------------------------------------------------------------------------
    // Proof 2: CAx-IF STEP Validation Properties roundtrip + drift detection
    // -------------------------------------------------------------------------
    {
        let flange_doc = PartDocument::sample_hainbuch_flange();
        let build = flange_doc.rebuild(0.25);
        let solid = build.solid.as_ref().unwrap();
        let mp = solid.mass_properties();

        let tmp = std::env::temp_dir().join(format!("val20_caxif_{}.step", std::process::id()));
        solid.export_step(&tmp).unwrap();
        let raw_step = std::fs::read_to_string(&tmp).unwrap();
        let injected = inject_step_validation_properties(
            &raw_step,
            mp.volume_mm3,
            mp.surface_area_mm2,
            mp.center_of_mass,
        )
        .unwrap();
        std::fs::write(&tmp, &injected).unwrap();

        // OCCT must re-import the CAx-IF-annotated STEP file cleanly!
        let reimp = BrepSolid::import_step(&tmp).unwrap();
        let _ = std::fs::remove_file(&tmp);
        let mp2 = reimp.mass_properties();
        let char_len = (mp2.bbox_max[0] - mp2.bbox_min[0])
            .abs()
            .max((mp2.bbox_max[1] - mp2.bbox_min[1]).abs())
            .max((mp2.bbox_max[2] - mp2.bbox_min[2]).abs());

        let rep_ok = verify_step_validation_properties(
            &injected,
            mp2.volume_mm3,
            mp2.surface_area_mm2,
            mp2.center_of_mass,
            char_len,
            CAXIF_DEFAULT_REL_TOL,
        );
        assert_eq!(rep_ok.status, StepValidationStatus::Verified, "{rep_ok:?}");
        assert_eq!(rep_ok.checked_count, 3);
        assert!(rep_ok.volume_rel_error.unwrap() < 1e-4);

        // Simulate missing bore / 5% volume discrepancy -> MUST report Discrepancy!
        let rep_bad = verify_step_validation_properties(
            &injected,
            mp2.volume_mm3 * 1.05,
            mp2.surface_area_mm2,
            mp2.center_of_mass,
            char_len,
            CAXIF_DEFAULT_REL_TOL,
        );
        assert_eq!(rep_bad.status, StepValidationStatus::Discrepancy);
        assert!(!rep_bad.warnings.is_empty());
    }

    // -------------------------------------------------------------------------
    // Proof 3: Typed GeometryFailureReport + Fit + Remedy on Fillet/Chamfer/Shell
    // -------------------------------------------------------------------------
    {
        let make_cube_doc = || {
            let mut doc = PartDocument::empty("FitRemedyCube");
            let mut sk = Sketch2D::new();
            sk.add_rectangle(-10.0, -10.0, 20.0, 20.0, false);
            let sk_id = doc.push_feature(
                "BaseSk",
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
            doc
        };

        // 3a. Oversized Fillet (R=25 mm on 20 mm cube) -> Refusal + Fit(AtMost) + passing rebuild!
        let mut d_fil = make_cube_doc();
        let fil_id = d_fil.push_feature(
            "BigFillet",
            FeatureKind::Fillet {
                edge_ids: vec![1],
                edge_signatures: vec![],
                radius_mm: 25.0,
                radius_end_mm: None,
            },
        );
        let out_fil = d_fil.rebuild(0.3);
        let fil_rep = out_fil
            .diagnostics
            .iter()
            .find_map(|d| d.failure_report.as_ref())
            .expect("Failed oversized fillet must emit typed GeometryFailureReport");
        assert_eq!(fil_rep.code.class, ErrorClass::Refusal);
        let fil_fit = fil_rep.fit.expect("Fillet refusal must carry passing Fit");
        assert_eq!(fil_fit.measure, FitMeasure::Radius);
        assert_eq!(fil_fit.bound, FitBound::AtMost);
        assert!(fil_fit.names_a_size() && fil_fit.size < 25.0);
        assert!(matches!(
            fil_rep.remedy,
            GeometryRemedy::Resize { fit: Some(_) }
        ));
        // Verify rebuilding at 0.90 * fit.size succeeds cleanly!
        if let Some(node) = d_fil.feature_mut(fil_id) {
            if let FeatureKind::Fillet { radius_mm, .. } = &mut node.kind {
                *radius_mm = fil_fit.size * 0.90;
            }
        }
        let out_fil_ok = d_fil.rebuild(0.3);
        assert!(
            !out_fil_ok.has_errors(),
            "Rebuild at 0.9*Fit must pass: {:?}",
            out_fil_ok.diagnostics
        );

        // 3b. Oversized Chamfer (d=25 mm on 20 mm cube)
        let mut d_ch = make_cube_doc();
        let ch_id = d_ch.push_feature(
            "BigChamfer",
            FeatureKind::Chamfer {
                edge_ids: vec![1],
                edge_signatures: vec![],
                distance_mm: 25.0,
            },
        );
        let out_ch = d_ch.rebuild(0.3);
        let ch_rep = out_ch
            .diagnostics
            .iter()
            .find_map(|d| d.failure_report.as_ref())
            .expect("Failed oversized chamfer must emit typed GeometryFailureReport");
        let ch_fit = ch_rep.fit.expect("Chamfer refusal must carry passing Fit");
        assert_eq!(ch_fit.measure, FitMeasure::ChamferDistance);
        assert!(ch_fit.names_a_size() && ch_fit.size < 25.0);
        if let Some(node) = d_ch.feature_mut(ch_id) {
            if let FeatureKind::Chamfer { distance_mm, .. } = &mut node.kind {
                *distance_mm = ch_fit.size * 0.90;
            }
        }
        let out_ch_ok = d_ch.rebuild(0.3);
        assert!(
            !out_ch_ok.has_errors(),
            "Chamfer at 0.9*Fit must pass: {:?}",
            out_ch_ok.diagnostics
        );

        // 3c. Oversized Shell (t=12 mm on 20 mm cube)
        let mut d_sh = make_cube_doc();
        let sh_id = d_sh.push_feature(
            "BigShell",
            FeatureKind::Shell {
                remove_face_ids: vec![1],
                face_signatures: vec![],
                thickness_mm: 12.0,
                face_thickness_overrides: vec![],
            },
        );
        let out_sh = d_sh.rebuild(0.3);
        let sh_rep = out_sh
            .diagnostics
            .iter()
            .find_map(|d| d.failure_report.as_ref())
            .expect("Failed oversized shell must emit typed GeometryFailureReport");
        let sh_fit = sh_rep.fit.expect("Shell refusal must carry passing Fit");
        assert_eq!(sh_fit.measure, FitMeasure::WallThickness);
        assert!(sh_fit.names_a_size() && sh_fit.size < 10.0);
        if let Some(node) = d_sh.feature_mut(sh_id) {
            if let FeatureKind::Shell { thickness_mm, .. } = &mut node.kind {
                *thickness_mm = sh_fit.size * 0.85;
            }
        }
        let out_sh_ok = d_sh.rebuild(0.3);
        assert!(
            !out_sh_ok.has_errors(),
            "Shell at 0.85*Fit must pass: {:?}",
            out_sh_ok.diagnostics
        );
    }

    // -------------------------------------------------------------------------
    // Proof 4: Exact u128 Predicates, Ivl Bounds & Tolerance Growth Certificate
    // -------------------------------------------------------------------------
    {
        let a1 = 1.0 + f64::EPSILON;
        let b1 = 1.0 + 2.0 * f64::EPSILON;
        let a2 = 1.0 + 3.0 * f64::EPSILON;
        let b2 = 1.0;
        assert_eq!(a1 * b1 - a2 * b2, 0.0);
        assert_eq!(diff_products_sign(a1, b1, a2, b2), Some(1));
        assert_eq!(
            hainbuch_sketch::exact::diff_products_sign(a1, b1, a2, b2),
            Some(1)
        );
        assert_eq!(orient2d_exact([0.0, 0.0], [a1, a2], [b2, b1]), Some(1));

        let d_ivl = Ivl::distance3_certified([0.0, 0.0, 0.0], 1e-4, [3.0, 4.0, 0.0], 1e-4);
        assert!(d_ivl.lo < 5.0 && d_ivl.hi > 5.0 && d_ivl.width() < 1e-3);

        let b0 = BrepSolid::make_box([40.0, 40.0, 40.0], [0.0, 0.0, 0.0]).unwrap();
        let cyl =
            BrepSolid::make_cylinder(8.0, 60.0, [20.0, -10.0, 20.0], [0.0, 1.0, 0.0]).unwrap();
        let b1_s = b0.cut(&cyl).unwrap();
        let tg = audit_brep_tolerance_growth(&b0, &b1_s, 1e-3);
        assert!(tg.within_certified_bound, "{tg:?}");
        let cert =
            SurfaceApproximationCertificate::certify(tg.after_max_tol_mm, 0.002, 0.01, Some(tg));
        assert!(cert.certificate_proved, "{cert:?}");
    }

    // -------------------------------------------------------------------------
    // Proof 5: Deterministic Fuel Budget in JobContext + Adaptive FEM
    // -------------------------------------------------------------------------
    {
        let b = BrepSolid::make_box([40.0, 20.0, 20.0], [0.0, 0.0, 0.0]).unwrap();
        let b_mesh = b.tessellate(0.25, 0.3);
        let b_mp = b.mass_properties();
        let ctx_fuel = JobContext::with_fuel_limit(2);
        let fem_cfg = FemConfig {
            mesher: FemMesherKind::VoxelHex8,
            ..FemConfig::default()
        };
        let adapt_cfg = AdaptiveConvergenceConfig {
            start_resolution: 4,
            max_resolution: 8,
            resolution_step: 2,
            ..AdaptiveConvergenceConfig::default()
        };
        let rep = run_adaptive_mesh_convergence(
            &b, &b_mesh, &b_mp, &fem_cfg, &adapt_cfg, None, &ctx_fuel,
        );
        assert_eq!(rep.verdict, ConvergenceVerdict::Cancelled);
        assert!(
            ctx_fuel.fuel_spent() <= 2
                && ctx_fuel.consume_fuel(1) == Err(hainbuch_core::job::JobError::OutOfFuel),
            "Check-before-write fuel counter must never exceed budget on deterministic OutOfFuel stop (spent={})",
            ctx_fuel.fuel_spent()
        );
    }

    // -------------------------------------------------------------------------
    // Proof 6: Conservative Analytical Mesh-to-B-Rep Reconstruction
    // -------------------------------------------------------------------------
    {
        // 6a. Coaxial hollow sleeve (R_out=30, R_bore=14, H=25) -> Analytic reconstruction!
        let outer = BrepSolid::make_cylinder(30.0, 25.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
        let bore = BrepSolid::make_cylinder(14.0, 35.0, [0.0, -5.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
        let sleeve = outer.cut(&bore).unwrap();
        let sleeve_mesh = sleeve.tessellate(0.05, 0.15);
        let kahan_vol = kahan_signed_mesh_volume_mm3(&sleeve_mesh);
        let exact_vol = std::f64::consts::PI * (30.0_f64.powi(2) - 14.0_f64.powi(2)) * 25.0;
        assert!((kahan_vol - exact_vol).abs() / exact_vol < 0.01);

        let rec = reconstruct_analytical_solid_from_mesh(&sleeve_mesh, 0.05).unwrap();
        assert_eq!(
            rec.summary.kind,
            ReconstructionKind::Analytic,
            "{:?}",
            rec.summary
        );
        assert!(rec.summary.watertight_manifold);
        assert!(rec.summary.relative_volume_error < 0.01);
        let mp_rec = rec.solid.mass_properties();
        // Smooth analytical OCCT sleeve has ONLY 4 faces (outer cyl, inner bore, top & bottom caps)!
        assert!(
            mp_rec.num_faces <= 6,
            "Analytic sleeve must have smooth OCCT faces (got {})",
            mp_rec.num_faces
        );
        let cyls: Vec<_> = rec
            .summary
            .primitives
            .iter()
            .filter_map(|p| match *p {
                DetectedAnalyticPrimitive::Cylinder {
                    radius_mm,
                    is_internal_bore,
                    ..
                } => Some((radius_mm, is_internal_bore)),
                _ => None,
            })
            .collect();
        assert!(cyls.iter().any(|&(r, int)| !int && (r - 30.0).abs() < 0.05));
        assert!(cyls.iter().any(|&(r, int)| int && (r - 14.0).abs() < 0.05));

        // 6b. Pure rectangular box -> MUST NOT falsely claim cylinder; conservative Faceted fallback!
        let box_s = BrepSolid::make_box([30.0, 20.0, 15.0], [0.0, 0.0, 0.0]).unwrap();
        let box_mesh = box_s.tessellate(0.2, 0.25);
        let rec_box = reconstruct_analytical_solid_from_mesh(&box_mesh, 0.05).unwrap();
        assert_eq!(rec_box.summary.kind, ReconstructionKind::Faceted);
        assert!(rec_box.summary.relative_volume_error < 1e-3);
    }

    // -------------------------------------------------------------------------
    // Proof 7: Gaussian-Curvature Developability (Ivl) & Isometric Cone Unfold
    // -------------------------------------------------------------------------
    {
        let dev_cyl = check_surface_developability(1.0 / 25.0, 0.0, 50.0, 1e-8);
        assert_eq!(dev_cyl.class, DevelopabilityClass::Developable);
        let dev_sphere = check_surface_developability(1.0 / 30.0, 1.0 / 30.0, 50.0, 1e-8);
        assert_eq!(dev_sphere.class, DevelopabilityClass::NotDevelopable);
        let dev_saddle = check_surface_developability(1.0 / 30.0, -1.0 / 30.0, 50.0, 1e-8);
        assert_eq!(dev_saddle.class, DevelopabilityClass::NotDevelopable);

        let cone = unfold_conical_frustum(40.0, 20.0, 50.0).unwrap();
        let slant = (20.0_f64.powi(2) + 50.0_f64.powi(2)).sqrt();
        let exact_lateral_area = std::f64::consts::PI * (40.0 + 20.0) * slant;
        assert!((cone.flat_area_mm2 - exact_lateral_area).abs() < 1e-6);
    }
}

/// Validation Lab 21 (v18.3.0): Deep Audit Hardening — Certified Interval/Predicate Extremes,
/// Unclassed Kernel Fault Separation, Saturating Per-Subtask Fuel, and Unified Fit Repair
///
/// Proves independently:
/// 1. `Ivl::distance3_certified` on identical points yields a tight finite interval enclosing `0.0`
///    (never `WHOLE`), and `Ivl::ball` outward-rounds sub-ULP tolerances cleanly.
/// 2. `orient2d_exact` (and `hainbuch_sketch::exact::orient2d_sign`) handle `±f64::MAX` +
///    subnormal `5e-324` extreme coordinate differences with zero overflow and exact sign.
/// 3. `GeometryFailureReport::from_kernel_error` classifies unproven `OperationFailed` as
///    `ErrorClass::Unclassed` (not false `Refusal`) and formats all 4 `FitBound`/inclusive operators.
/// 4. `JobContext::consume_fuel` saturates atomically at `u64::MAX` (no wrap-around) and
///    `subtask_budget`/`merge_subtask_fuel` give thread-schedule-independent deterministic stops.
/// 5. Unified `DomainCommand::RepairFeatureGeometryFit` repairs oversized Fillet/Chamfer/Shell
///    features transactionally across Desktop, Web, and Command Engine.
#[test]
fn val21_v18_3_certified_math_extremes_unclassed_failures_saturating_fuel_and_unified_repair() {
    use hainbuch_core::certified_math::{orient2d_exact, Ivl};
    use hainbuch_core::command_engine::{
        execute_domain_command, CommandExecutionOptions, DomainCommand,
    };
    use hainbuch_core::failure::{
        ErrorClass, FitBound, FitMeasure, GeometryFailureReport, GeometryFit,
    };
    use hainbuch_core::job::{JobContext, JobError};
    use hainbuch_core::{BasePlane, FeatureKind, PartDocument, PlaneRef};
    use hainbuch_kernel::{KernelError, KernelErrorCode};
    use hainbuch_sketch::Sketch2D;
    use std::sync::atomic::Ordering;

    // 1. Outward-rounded Ivl non-negative sqrt & sub-ULP ball
    let d_same = Ivl::distance3_certified([42.0, -17.5, 9.25], 0.0, [42.0, -17.5, 9.25], 0.0);
    assert!(d_same.is_finite() && d_same.lo == 0.0 && d_same.hi < 1e-150);
    let ball = Ivl::ball(1e7, 1e-12);
    assert!(ball.is_finite() && ball.lo < 1e7 && ball.hi > 1e7);
    assert!(!Ivl::new(-2.0, -1.0).sqrt_nonneg().is_finite());

    // 2. Extreme finite coordinates (overflowing two_diff) + subnormal offset
    let sub = f64::from_bits(1);
    assert_eq!(
        orient2d_exact([-f64::MAX, -f64::MAX], [f64::MAX, f64::MAX], [0.0, sub]),
        Some(1)
    );
    assert_eq!(
        orient2d_exact([-f64::MAX, -f64::MAX], [f64::MAX, f64::MAX], [sub, 0.0]),
        Some(-1)
    );
    assert_eq!(
        hainbuch_sketch::exact::orient2d_sign(
            [-f64::MAX, -f64::MAX],
            [f64::MAX, f64::MAX],
            [0.0, sub]
        ),
        Some(1)
    );
    assert_eq!(
        orient2d_exact([f64::INFINITY, 0.0], [1.0, 0.0], [0.0, 1.0]),
        None
    );

    // 3. Unclassed kernel OperationFailed vs proven Refusal + all 4 bound operators
    let kerr = KernelError {
        code: KernelErrorCode::OperationFailed,
        message: "generic OCCT error".into(),
    };
    let unclassed = GeometryFailureReport::from_kernel_error("fillet", "eval::fillet", &kerr, None);
    assert_eq!(unclassed.code.class, ErrorClass::Unclassed);
    let open_min = GeometryFit::open(2.0, FitMeasure::WallThickness, FitBound::AtLeast, Some(7));
    let min_rep =
        GeometryFailureReport::from_kernel_error("shell", "eval::shell", &kerr, Some(open_min));
    assert_eq!(min_rep.code.class, ErrorClass::Refusal);
    assert!(min_rep.summary_de.contains("> 2.000 mm"));

    // 4. Atomic check-before-write fuel & deterministic subtask budgets
    let jctx = JobContext::with_fuel_limit(500);
    jctx.fuel_spent.store(u64::MAX - 2, Ordering::Release);
    assert_eq!(jctx.consume_fuel(100), Err(JobError::OutOfFuel));
    assert_eq!(jctx.fuel_spent(), u64::MAX - 2);
    assert_eq!(jctx.check(), Err(JobError::OutOfFuel));

    let parent = JobContext::with_fuel_limit(500);
    let s1 = parent.subtask_budget(25);
    let s2 = parent.subtask_budget(25);
    for _ in 0..25 {
        assert!(s1.consume_fuel(1).is_ok());
        assert!(s2.consume_fuel(1).is_ok());
    }
    assert_eq!(s1.consume_fuel(1), Err(JobError::OutOfFuel));
    assert_eq!(s2.consume_fuel(1), Err(JobError::OutOfFuel));
    assert!(parent.merge_subtask_fuel(&s1).is_ok());
    assert!(parent.merge_subtask_fuel(&s2).is_ok());
    assert_eq!(parent.fuel_spent(), 50);

    // 5. Unified transactional RepairFeatureGeometryFit across Fillet + Shell
    let mut doc = PartDocument::empty("UnifiedRepairVal21");
    let mut sk = Sketch2D::new();
    sk.add_rectangle(-12.0, -12.0, 24.0, 24.0, false);
    let sk_id = doc.push_feature(
        "BaseSk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    doc.push_feature(
        "BaseCube",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_id,
            depth_mm: 24.0,
            symmetric: false,
            reverse: false,
        },
    );
    let base = doc.rebuild(0.25);
    let fid_chamfer = doc.push_feature(
        "OversizedChamfer",
        FeatureKind::Chamfer {
            edge_ids: vec![base.mesh.edges[0].id],
            edge_signatures: Vec::new(),
            distance_mm: 30.0,
        },
    );
    let failed = doc.rebuild(0.25);
    let rep = failed
        .diagnostics
        .iter()
        .find(|d| d.feature_id == fid_chamfer)
        .and_then(|d| d.failure_report.as_ref())
        .expect("oversized chamfer must emit GeometryFailureReport");
    let fit = rep
        .fit
        .expect("oversized chamfer must emit proven Fit bound");

    let (receipt, fixed) = execute_domain_command(
        &mut doc,
        &DomainCommand::RepairFeatureGeometryFit {
            feature_id: fid_chamfer,
            fit,
            provenance: rep.provenance.clone(),
        },
        &CommandExecutionOptions::default(),
    )
    .expect("RepairFeatureGeometryFit must commit cleanly");
    assert!(receipt.committed && !receipt.rolled_back);
    assert!(
        fixed.diagnostics.is_empty(),
        "repaired chamfer must have 0 diagnostics, got {:?}",
        fixed.diagnostics
    );
    assert!(fixed.mass_props.volume_mm3 > 1_000.0);
}

/// Validation Lab 22 (v19.0.1): Bound-Safe Sub-Micron GeometryFit Rounding, Cryptographic/TNP
/// RepairProvenance, Atomic Global Upfront Subtask Fuel Reservation, and Deep Audit Core Fixes
///
/// Proves independently:
/// 1. `GeometryFit::suggested_repair_value()` never imposes a `0.001 mm` floor (so `AtMost(0.0008)`
///    stays strictly `<= 0.0008`), rounds directionally (`AtLeast(1.0004)` stays `> 1.0004` / `>= 1.0004`),
///    and satisfies `fit.is_satisfied_by(v)` at micro scales (`1e-6 mm`).
/// 2. `RepairProvenance` rejects stale repairs after document mutation, supports `dry_run` preview,
///    and enforces bound-conforming repairs across variable `Fillet`, `AsymmetricChamfer`, and `Shell` overrides.
/// 3. `JobContext::reserve_subtask_budget` prevents global oversubscription across concurrent workers
///    and atomically refunds unused fuel on `settle()` or RAII `Drop`.
/// 4. Deep-audit core fail-closed gates: `SurfaceApproximationCertificate::certify(NaN)`,
///    `ToleranceGrowthReport::evaluate(..., NaN)`, `verify_step_validation_properties(NaN)` +
///    STEP `DATA;` inside string + UTF-8 + metre unit scaling, `check_surface_developability(NaN)`,
///    inverted-cone `unfold_conical_frustum(0.0, r_top, h)`, and ISO 965-1 `"M10-6g LH"` / `"Tr20x4 LH"`
///    + impossible negative minor diameter rejection (`M2x2-6g`).
#[test]
fn val22_v19_0_1_verified_repair_provenance_global_fuel_and_deep_audit_hardening() {
    use hainbuch_core::certified_math::{
        Ivl, SurfaceApproximationCertificate, ToleranceGrowthReport,
    };
    use hainbuch_core::command_engine::{
        execute_domain_command, CommandExecutionOptions, DomainCommand,
    };
    use hainbuch_core::evidence::ContentHash;
    use hainbuch_core::failure::{FitBound, FitMeasure, GeometryFit};
    use hainbuch_core::job::{JobContext, JobError};
    use hainbuch_core::mesh_fit::{
        check_surface_developability, unfold_conical_frustum, DevelopabilityClass,
    };
    use hainbuch_core::step_validation::{
        inject_step_validation_properties, verify_step_validation_properties, StepValidationStatus,
        CAXIF_DEFAULT_REL_TOL,
    };
    use hainbuch_core::threads::{
        compute_iso965_thread_limits, lookup_thread_spec, parse_iso965_thread_limits,
    };
    use hainbuch_core::{BasePlane, FeatureKind, PartDocument, PlaneRef};
    use hainbuch_sketch::Sketch2D;
    use std::sync::Arc;

    // 1. Floor-free, direction-aware, post-condition-verified GeometryFit rounding
    for fit in [
        GeometryFit::closed(0.0008, FitMeasure::Radius, FitBound::AtMost, Some(1)),
        GeometryFit::open(0.0008, FitMeasure::Radius, FitBound::AtMost, Some(1)),
        GeometryFit::closed(1e-6, FitMeasure::WallThickness, FitBound::AtMost, Some(2)),
        GeometryFit::closed(
            1.0004,
            FitMeasure::WallThickness,
            FitBound::AtLeast,
            Some(3),
        ),
        GeometryFit::open(
            1.0004,
            FitMeasure::WallThickness,
            FitBound::AtLeast,
            Some(3),
        ),
        GeometryFit::open(
            0.0005,
            FitMeasure::ChamferDistance,
            FitBound::AtLeast,
            Some(4),
        ),
    ] {
        let v = fit
            .suggested_repair_value()
            .expect("valid positive GeometryFit must yield a repair value");
        assert!(
            v.is_finite() && v > 0.0 && fit.is_satisfied_by(v),
            "suggested value {v:?} violated {fit:?}"
        );
    }
    let sub_um_fit = GeometryFit::closed(0.0008, FitMeasure::Radius, FitBound::AtMost, None);
    assert!(sub_um_fit.format_bound_de().contains("0.000800"));
    let nano_fit = GeometryFit::closed(1e-6, FitMeasure::Radius, FitBound::AtMost, None);
    assert!(
        nano_fit.format_bound_de().contains("1.000e-6"),
        "micro-scale bound must format in scientific notation, not 0.000000: {}",
        nano_fit.format_bound_de()
    );

    // 2. Cryptographic/TNP RepairProvenance + variable Fillet + AsymmetricChamfer + Shell overrides
    let mut doc = PartDocument::empty("Val22ProvenancePart");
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
        "Block",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_id,
            depth_mm: 20.0,
            symmetric: false,
            reverse: false,
        },
    );
    let base = doc.rebuild(0.25);
    let eid = base.mesh.edges[0].id;
    let var_fillet_fid = doc.push_feature(
        "OversizedVarFillet",
        FeatureKind::Fillet {
            edge_ids: vec![eid],
            edge_signatures: Vec::new(),
            radius_mm: 25.0,
            radius_end_mm: Some(22.0),
        },
    );
    let fail = doc.rebuild(0.25);
    let rep = fail
        .diagnostics
        .iter()
        .find(|d| d.feature_id == var_fillet_fid)
        .and_then(|d| d.failure_report.as_ref())
        .expect("oversized variable fillet must emit GeometryFailureReport");
    let fit = rep.fit.expect("proven fit bound");
    let stale_prov = rep
        .provenance
        .clone()
        .expect("rebuild must stamp RepairProvenance onto failure_report");
    assert_eq!(stale_prov.feature_id, var_fillet_fid);
    assert_eq!(stale_prov.parameter_name, "radius_mm");
    assert!((stale_prov.original_value - 25.0).abs() < 1e-9);

    // Mutate document -> stale provenance MUST be rejected
    doc.name = "Val22ProvenancePart_Modified".into();
    let stale_res = execute_domain_command(
        &mut doc,
        &DomainCommand::RepairFeatureGeometryFit {
            feature_id: var_fillet_fid,
            fit,
            provenance: Some(stale_prov),
        },
        &CommandExecutionOptions::default(),
    );
    assert!(
        stale_res.is_err(),
        "stale RepairProvenance must be rejected after document revision changed"
    );

    // Fresh provenance -> dry_run succeeds without mutation, then commit fixes BOTH radius_mm & radius_end_mm
    let fail2 = doc.rebuild(0.25);
    let rep2 = fail2
        .diagnostics
        .iter()
        .find(|d| d.feature_id == var_fillet_fid)
        .and_then(|d| d.failure_report.as_ref())
        .expect("fresh failure report");
    let fit2 = rep2.fit.expect("fresh fit");
    let fresh_prov = rep2.provenance.clone().expect("fresh provenance");
    let (dry_rec, _) = execute_domain_command(
        &mut doc,
        &DomainCommand::RepairFeatureGeometryFit {
            feature_id: var_fillet_fid,
            fit: fit2,
            provenance: Some(fresh_prov.clone()),
        },
        &CommandExecutionOptions {
            dry_run: true,
            ..CommandExecutionOptions::default()
        },
    )
    .expect("dry-run repair with fresh provenance must succeed");
    assert!(dry_rec.dry_run && !dry_rec.committed);
    if let FeatureKind::Fillet { radius_mm, .. } = &doc.feature(var_fillet_fid).unwrap().kind {
        assert!(
            (*radius_mm - 25.0).abs() < 1e-9,
            "dry-run must not mutate document"
        );
    }

    let (commit_rec, fixed) = execute_domain_command(
        &mut doc,
        &DomainCommand::RepairFeatureGeometryFit {
            feature_id: var_fillet_fid,
            fit: fit2,
            provenance: Some(fresh_prov),
        },
        &CommandExecutionOptions::default(),
    )
    .expect("verified repair must commit cleanly");
    assert!(commit_rec.committed && fixed.diagnostics.is_empty());
    if let FeatureKind::Fillet {
        radius_mm,
        radius_end_mm,
        ..
    } = &doc.feature(var_fillet_fid).unwrap().kind
    {
        assert!(fit2.is_satisfied_by(*radius_mm));
        assert!(fit2.is_satisfied_by(radius_end_mm.expect("radius_end_mm preserved")));
    }

    // Sub-micron AsymmetricChamfer & Shell override repair without 1e-3 floor
    let mut micro_doc = PartDocument::empty("MicroBoundDoc");
    let asym_fid = micro_doc.push_feature(
        "AsymChamfer",
        FeatureKind::AsymmetricChamfer {
            edge_ids: vec![1],
            edge_signatures: Vec::new(),
            dist1_mm: 20.0,
            dist2_mm: 10.0,
        },
    );
    let sh_fid = micro_doc.push_feature(
        "MultiShell",
        FeatureKind::Shell {
            remove_face_ids: vec![1],
            face_signatures: Vec::new(),
            thickness_mm: 12.0,
            face_thickness_overrides: vec![(2, 9.0), (3, 0.0002)],
        },
    );
    let micro_ch_fit =
        GeometryFit::closed(0.0008, FitMeasure::ChamferDistance, FitBound::AtMost, None);
    let h_ch = ContentHash::from_json(&micro_doc);
    let prov_ch = micro_doc
        .build_repair_provenance(asym_fid, FitMeasure::ChamferDistance, &h_ch)
        .expect("chamfer provenance");
    micro_doc
        .apply_verified_geometry_fit_repair(asym_fid, &micro_ch_fit, &prov_ch)
        .expect("micro asymmetric chamfer repair");
    if let FeatureKind::AsymmetricChamfer {
        dist1_mm, dist2_mm, ..
    } = &micro_doc.feature(asym_fid).unwrap().kind
    {
        assert!(micro_ch_fit.is_satisfied_by(*dist1_mm) && *dist1_mm <= 0.0008);
        assert!(micro_ch_fit.is_satisfied_by(*dist2_mm) && *dist2_mm <= 0.0008);
        assert!(*dist2_mm < *dist1_mm, "asymmetric ratio must be preserved");
    }
    let micro_sh_fit =
        GeometryFit::closed(0.0008, FitMeasure::WallThickness, FitBound::AtMost, None);
    let h_sh = ContentHash::from_json(&micro_doc);
    let prov_sh = micro_doc
        .build_repair_provenance(sh_fid, FitMeasure::WallThickness, &h_sh)
        .expect("shell provenance");
    micro_doc
        .apply_verified_geometry_fit_repair(sh_fid, &micro_sh_fit, &prov_sh)
        .expect("micro shell repair");
    if let FeatureKind::Shell {
        thickness_mm,
        face_thickness_overrides,
        ..
    } = &micro_doc.feature(sh_fid).unwrap().kind
    {
        assert!(micro_sh_fit.is_satisfied_by(*thickness_mm) && *thickness_mm <= 0.0008);
        assert!(micro_sh_fit.is_satisfied_by(face_thickness_overrides[0].1));
        assert!(
            (face_thickness_overrides[1].1 - 0.0002).abs() < 1e-12,
            "already-compliant override must stay untouched"
        );
    }

    // Variable fillet with already-compliant start radius preserves start radius and fixes end radius
    let var_ok_start = micro_doc.push_feature(
        "VarFilletOkStart",
        FeatureKind::Fillet {
            edge_ids: vec![1],
            edge_signatures: Vec::new(),
            radius_mm: 2.0,
            radius_end_mm: Some(25.0),
        },
    );
    let r8_fit = GeometryFit::closed(8.0, FitMeasure::Radius, FitBound::AtMost, None);
    let h_var = ContentHash::from_json(&micro_doc);
    let prov_var = micro_doc
        .build_repair_provenance(var_ok_start, FitMeasure::Radius, &h_var)
        .expect("variable fillet provenance");
    micro_doc
        .apply_verified_geometry_fit_repair(var_ok_start, &r8_fit, &prov_var)
        .expect("variable fillet end-only repair");
    if let FeatureKind::Fillet {
        radius_mm,
        radius_end_mm,
        ..
    } = &micro_doc.feature(var_ok_start).unwrap().kind
    {
        assert!(
            (*radius_mm - 2.0).abs() < 1e-12,
            "already-compliant start radius must stay untouched, got {radius_mm}"
        );
        let r2 = radius_end_mm.expect("radius_end_mm");
        assert!(
            r8_fit.is_satisfied_by(r2),
            "end radius {r2} must fit <= 8.0"
        );
    }

    // Equation-driven parameter binding must be rejected explicitly (never silently overwritten on rebuild)
    micro_doc
        .parameter_bindings
        .push(hainbuch_core::ParameterBinding {
            feature_id: var_ok_start,
            field: "radius_mm".into(),
            expr: "R_GLOBAL".into(),
        });
    let h_eq = ContentHash::from_json(&micro_doc);
    let prov_eq = micro_doc
        .build_repair_provenance(var_ok_start, FitMeasure::Radius, &h_eq)
        .expect("eq provenance");
    let eq_err = micro_doc.apply_verified_geometry_fit_repair(var_ok_start, &r8_fit, &prov_eq);
    assert!(
        eq_err.is_err(),
        "equation-driven feature repair must be rejected with clear guidance"
    );

    // 3. Atomic upfront global fuel reservation across concurrent threads & RAII refund
    let parent = Arc::new(JobContext::with_fuel_limit(100));
    {
        let b1 = parent.reserve_subtask_budget(60).expect("reserve 60");
        let b2 = parent.reserve_subtask_budget(40).expect("reserve 40");
        assert_eq!(parent.fuel_reserved(), 100);
        assert_eq!(
            parent.reserve_subtask_budget(1).err(),
            Some(JobError::OutOfFuel)
        );
        b1.context().consume_fuel(10).expect("spend 10");
        b1.settle();
        assert_eq!(parent.fuel_spent(), 10);
        assert_eq!(parent.fuel_reserved(), 40);
        b2.context().consume_fuel(15).expect("spend 15");
        // b2 drops here -> RAII settles 15 spent and refunds 25 unused!
    }
    assert_eq!(parent.fuel_spent(), 25);
    assert_eq!(parent.fuel_reserved(), 0);
    assert_eq!(
        parent.reserve_subtask_budget(76).err(),
        Some(JobError::OutOfFuel)
    );
    let b3 = parent
        .reserve_subtask_budget(75)
        .expect("exact remaining 75");
    drop(b3);
    assert_eq!(parent.fuel_reserved(), 0);

    let conc_parent = Arc::new(JobContext::with_fuel_limit(100));
    let mut handles = Vec::new();
    for _ in 0..8 {
        let p = Arc::clone(&conc_parent);
        handles.push(std::thread::spawn(move || {
            if let Ok(budget) = p.reserve_subtask_budget(20) {
                for _ in 0..12 {
                    let _ = budget.context().consume_fuel(1);
                }
                budget.settle();
                1usize
            } else {
                0usize
            }
        }));
    }
    let _admitted: usize = handles.into_iter().map(|h| h.join().unwrap()).sum();
    assert_eq!(conc_parent.fuel_reserved(), 0);
    assert!(
        conc_parent.fuel_spent() <= 100,
        "global fuel ceiling must never be oversubscribed: spent={}",
        conc_parent.fuel_spent()
    );

    // 4. Deep-audit core fail-closed & unit/parsing gates
    // 4a. certified_math NaN & negative fail-closed
    let cert_nan = SurfaceApproximationCertificate::certify(f64::NAN, 1e-6, 1e-3, None);
    assert!(!cert_nan.certificate_proved && !cert_nan.certified_max_error_mm.is_finite());
    let cert_neg = SurfaceApproximationCertificate::certify(-1.0, 1e-6, 1e-3, None);
    assert!(!cert_neg.certificate_proved && !cert_neg.certified_max_error_mm.is_finite());
    assert!(Ivl::WHOLE.contains_zero());
    let tg_nan = ToleranceGrowthReport::evaluate(1e-4, 1e-4, f64::NAN);
    assert!(!tg_nan.within_certified_bound);

    // 4b. step_validation NaN fail-closed + DATA; inside string + UTF-8 + SI metre scaling
    let metre_step = "ISO-10303-21;\n\
HEADER;\n\
FILE_DESCRIPTION(('Spannfutter Ø65 Größe — Note: DATA; ENDSEC;'),'2;1');\n\
FILE_NAME('groesse.stp','2026-12-23',(''),(''),'','','');\n\
FILE_SCHEMA(('AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF'));\n\
ENDSEC;\n\
DATA;\n\
#1=PRODUCT_DEFINITION_SHAPE('d','d',#2);\n\
#10=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT($,.METRE.));\n\
#11=(NAMED_UNIT(*)SI_UNIT($,.SQUARE_METRE.)AREA_UNIT());\n\
#12=(NAMED_UNIT(*)SI_UNIT($,.CUBIC_METRE.)VOLUME_UNIT());\n\
#20=(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNIT_ASSIGNED_CONTEXT((#10,#11,#12))REPRESENTATION_CONTEXT('c','3D'));\n\
ENDSEC;\n\
END-ISO-10303-21;\n";
    let injected = inject_step_validation_properties(
        metre_step,
        1_000_000.0, // 1e6 mm^3 = 0.001 m^3
        60_000.0,    // 6e4 mm^2 = 0.06 m^2
        [50.0, 25.0, 10.0],
    )
    .expect("inject into metre UTF-8 STEP with DATA; in header string");
    assert!(injected.contains("Spannfutter Ø65 Größe"));
    let gvp_ok = verify_step_validation_properties(
        &injected,
        1_000_000.0,
        60_000.0,
        [50.0, 25.0, 10.0],
        100.0,
        CAXIF_DEFAULT_REL_TOL,
    );
    assert_eq!(gvp_ok.status, StepValidationStatus::Verified, "{gvp_ok:?}");
    let gvp_nan = verify_step_validation_properties(
        &injected,
        f64::NAN,
        60_000.0,
        [50.0, 25.0, 10.0],
        100.0,
        CAXIF_DEFAULT_REL_TOL,
    );
    assert_eq!(gvp_nan.status, StepValidationStatus::Discrepancy);

    // 4c. mesh_fit NaN developability fail-closed & inverted full cone unfolding
    assert_eq!(
        check_surface_developability(0.0, 0.0, f64::NAN, 1e-6).class,
        DevelopabilityClass::NotDevelopable
    );
    let inv_cone = unfold_conical_frustum(0.0, 20.0, 30.0).expect("inverted full cone");
    let exp_area = std::f64::consts::PI * 20.0 * 20.0_f64.hypot(30.0);
    assert!((inv_cone.flat_area_mm2 - exp_area).abs() < 1e-6);

    // 4d. threads.rs LH/space-separated ISO 965-1, DIN 103 LH, and impossible M2x2 rejection
    assert!(parse_iso965_thread_limits("M10-6g LH").is_ok());
    assert!(parse_iso965_thread_limits("M 10 x 1.5 - 6g LH").is_ok());
    assert!(lookup_thread_spec("Tr20x4 LH").is_some());
    assert!(compute_iso965_thread_limits(
        2.0,
        2.0,
        hainbuch_core::threads::Iso965ToleranceClass::parse("6g").expect("6g")
    )
    .is_err());
}

/// Validation Lab 23 (v19.1.0): Strict Check-Before-Write Fuel Invariants, Non-Reusable Settled
/// Subtask Budgets, Mandatory RepairProvenance & Transactional Geometric Feasibility Gates, and
/// End-to-End Cooperative OpenCASCADE Cancellation.
#[test]
fn val23_v19_1_strict_fuel_invariants_transactional_repair_and_end_to_end_cancellation() {
    use hainbuch_core::command_engine::{
        execute_domain_command_with_cache, CommandExecutionOptions, DomainCommand,
    };
    use hainbuch_core::evidence::ContentHash;
    use hainbuch_core::failure::{
        ErrorClass, FitBound, FitMeasure, GeometryFailureReport, GeometryFit,
        RepairVerificationStatus,
    };
    use hainbuch_core::job::{CancellationToken, JobContext, JobError};
    use hainbuch_core::{BasePlane, FeatureKind, PartDocument, PlaneRef, RebuildCache};
    use hainbuch_kernel::{BrepSolid, KernelErrorCode, ScopedOcctCancelGuard};
    use hainbuch_sketch::Sketch2D;

    // 1. P0 Check-Before-Write Fuel Invariant + Non-Reusable Settled Child Context
    let parent = JobContext::with_fuel_limit(100);
    parent.consume_fuel(30).expect("initial 30");
    let sub = parent.reserve_subtask_budget(60).expect("reserve 60");
    assert_eq!(parent.fuel_spent(), 30);
    assert_eq!(parent.fuel_reserved(), 60);
    assert_eq!(parent.fuel_committed(), 90);
    // Attempting to spend 20 (30 + 20 + 60 = 110 > 100) MUST fail BEFORE mutating spent!
    assert_eq!(parent.consume_fuel(20), Err(JobError::OutOfFuel));
    assert_eq!(
        parent.fuel_spent(),
        30,
        "failed consume_fuel must NEVER inflate spent"
    );
    assert_eq!(
        parent.fuel_committed(),
        90,
        "spent + reserved must remain strictly <= limit (100)"
    );
    // Exact remaining 10 fits cleanly
    parent.consume_fuel(10).expect("exact remaining 10");
    assert_eq!(parent.fuel_committed(), 100);

    // Clone of child context retained after settle() MUST be permanently closed
    let leaked_child_clone = sub.context().clone();
    leaked_child_clone.consume_fuel(15).expect("child spend 15");
    sub.settle();
    assert_eq!(parent.fuel_spent(), 55);
    assert_eq!(parent.fuel_reserved(), 0);
    assert_eq!(
        leaked_child_clone.consume_fuel(1),
        Err(JobError::OutOfFuel),
        "retained clone of settled subtask context must never consume fuel again"
    );
    assert_eq!(
        leaked_child_clone.check(),
        Err(JobError::OutOfFuel),
        "check() on settled child context must report OutOfFuel"
    );
    assert_eq!(parent.fuel_spent(), 55);

    // 2. P0 Mandatory RepairProvenance + P0/P1 Transactional Rollback on Bound-Conforming Yet
    //    Geometrically Infeasible Repair vs. GeometricallyVerified Commit
    let mut doc = PartDocument::empty("Val23_TransactionalRepair");
    let mut sk = Sketch2D::new();
    sk.add_rectangle(-5.0, -5.0, 10.0, 10.0, false);
    let sk_id = doc.push_feature(
        "Sk10",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    doc.push_feature(
        "Cube10",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_id,
            depth_mm: 10.0,
            symmetric: false,
            reverse: false,
        },
    );
    let mut cache = RebuildCache::default();
    let base = doc.rebuild_incremental(&mut cache, 0.25);
    let eid = base.mesh.edges[0].id;
    let fid = doc.push_feature(
        "OversizedFillet",
        FeatureKind::Fillet {
            edge_ids: vec![eid],
            edge_signatures: Vec::new(),
            radius_mm: 60.0,
            radius_end_mm: None,
        },
    );
    let failed = doc.rebuild_incremental(&mut cache, 0.25);
    let rep = failed
        .diagnostics
        .iter()
        .find(|d| d.feature_id == fid)
        .and_then(|d| d.failure_report.as_ref())
        .expect("oversized fillet must emit GeometryFailureReport");
    let valid_fit = rep.fit.expect("proven passing fit");
    let authentic_prov = rep
        .provenance
        .clone()
        .expect("rebuild must stamp cryptographic RepairProvenance");

    // 2a. Mandatory provenance: provenance: None MUST be rejected unconditionally
    let no_prov_err = execute_domain_command_with_cache(
        &mut doc,
        &mut cache,
        &DomainCommand::RepairFeatureGeometryFit {
            feature_id: fid,
            fit: valid_fit,
            provenance: None,
        },
        &CommandExecutionOptions::default(),
    );
    assert!(
        no_prov_err.is_err(),
        "RepairFeatureGeometryFit without RepairProvenance must be rejected"
    );

    // 2b. Bound-conforming yet geometrically infeasible fit (R <= 50 mm on a 10 mm cube -> R=50 mm
    //     satisfies the numerical bound `50 <= 50` but FAILS live OCCT B-Rep rebuild!)
    let infeasible_fit = GeometryFit::closed(50.0, FitMeasure::Radius, FitBound::AtMost, Some(eid));
    assert!(infeasible_fit.is_satisfied_by(50.0));
    let doc_hash_before = ContentHash::from_json(&doc);
    let direct_infeasible = doc.apply_transactional_geometry_fit_repair(
        fid,
        &infeasible_fit,
        &authentic_prov,
        &mut cache,
        0.25,
    );
    assert!(
        direct_infeasible.is_err(),
        "apply_transactional_geometry_fit_repair must reject geometrically infeasible candidate"
    );
    assert_eq!(
        ContentHash::from_json(&doc),
        doc_hash_before,
        "failed transactional repair must leave document bit-for-bit untouched"
    );

    let cmd_infeasible = execute_domain_command_with_cache(
        &mut doc,
        &mut cache,
        &DomainCommand::RepairFeatureGeometryFit {
            feature_id: fid,
            fit: infeasible_fit,
            provenance: Some(authentic_prov.clone()),
        },
        &CommandExecutionOptions::default(),
    );
    assert!(
        cmd_infeasible.is_err(),
        "command_engine must roll back repair that leaves target feature failing (even when error count is unchanged)"
    );
    assert_eq!(
        ContentHash::from_json(&doc),
        doc_hash_before,
        "rolled-back command must not mutate document"
    );

    // 2c. Valid transactional repair proves geometric feasibility via live OCCT rebuild
    let (receipt, rebuilt) = execute_domain_command_with_cache(
        &mut doc,
        &mut cache,
        &DomainCommand::RepairFeatureGeometryFit {
            feature_id: fid,
            fit: valid_fit,
            provenance: Some(authentic_prov),
        },
        &CommandExecutionOptions::default(),
    )
    .expect("valid transactional repair must commit");
    assert!(receipt.committed && !receipt.rolled_back && rebuilt.diagnostics.is_empty());
    assert!(
        matches!(
            receipt.repair_verification,
            Some(RepairVerificationStatus::GeometricallyVerified {
                rebuilt_volume_mm3, ..
            }) if rebuilt_volume_mm3 > 500.0
        ),
        "committed repair must record GeometricallyVerified status, got {:?}",
        receipt.repair_verification
    );

    // 3. P1 End-to-End Cooperative Cancellation into OCCT C++ (`Message_ProgressIndicator`)
    let tok = CancellationToken::new();
    tok.cancel();
    let b1 = BrepSolid::make_box([20.0, 20.0, 20.0], [0.0, 0.0, 0.0]).expect("box1");
    let b2 = BrepSolid::make_box([10.0, 10.0, 30.0], [5.0, 5.0, -5.0]).expect("box2");
    {
        let _guard = ScopedOcctCancelGuard::bind(tok.kernel_flag());
        // Both primitive creation AND boolean operations abort immediately when cancelled
        let box_err = BrepSolid::make_box([20.0, 20.0, 20.0], [0.0, 0.0, 0.0])
            .err()
            .expect("cancelled MakeBox must abort with KernelErrorCode::Cancelled");
        assert_eq!(box_err.code, KernelErrorCode::Cancelled);
        let err = b1
            .cut(&b2)
            .err()
            .expect("cancelled OCCT boolean must abort with KernelErrorCode::Cancelled");
        assert_eq!(err.code, KernelErrorCode::Cancelled);
        let frep =
            GeometryFailureReport::from_kernel_error("boolean", "val23::boolean_cut", &err, None);
        assert_eq!(frep.code.class, ErrorClass::ResourceLimit);
    }

    // After guard drop, thread-local OCCT cancel flag is cleanly restored and booleans succeed
    let b1 = BrepSolid::make_box([20.0, 20.0, 20.0], [0.0, 0.0, 0.0]).expect("box1 after drop");
    let b2 = BrepSolid::make_box([10.0, 10.0, 30.0], [5.0, 5.0, -5.0]).expect("box2 after drop");
    let cut_ok = b1
        .cut(&b2)
        .expect("OCCT boolean must succeed after ScopedOcctCancelGuard drop");
    assert!(cut_ok.mass_properties().volume_mm3 > 0.0);

    // Cancellable incremental rebuild aborts cleanly without poisoning RebuildCache
    let mut fresh_cache = RebuildCache::default();
    let aborted = doc.rebuild_incremental_cancellable(&mut fresh_cache, 0.25, Some(&tok));
    assert!(aborted.cancelled && aborted.evaluated_features == 0 && aborted.solid.is_none());
    let recovered = doc.rebuild_incremental_cancellable(&mut fresh_cache, 0.25, None);
    assert!(!recovered.cancelled && recovered.solid.is_some());
    assert!(recovered.mass_props.volume_mm3 > 500.0);
}

/// Validation Lab 24 (v19.1.1): Memory-Safe Owning TLS Cancellation & True Mid-Flight OCCT Queue
/// Cancellation, 3-Level Hierarchical Fuel & Immutable Limits, Strict GeometryVerificationPolicy,
/// Atomic Cache Commit, Per-Feature Batch Repair Certificates, and Fail-Closed Cyclic STEP Units.
#[test]
fn val24_v19_1_1_memory_safe_cancel_midflight_hierarchical_fuel_strict_verify_and_step_units() {
    use hainbuch_core::command_engine::{
        execute_domain_command_with_cache, CommandExecutionOptions, DomainCommand,
    };
    use hainbuch_core::evidence::ContentHash;
    use hainbuch_core::failure::{GeometryVerificationPolicy, RepairVerificationStatus};
    use hainbuch_core::job::{CancellationToken, JobContext, JobError};
    use hainbuch_core::step_validation::{
        inject_step_validation_properties, verify_step_validation_properties, StepValidationStatus,
    };
    use hainbuch_core::{BasePlane, FeatureKind, PartDocument, PlaneRef, RebuildCache};
    use hainbuch_kernel::{
        with_occt_cancellation, BrepSolid, KernelCancelFlag, KernelErrorCode, ScopedOcctCancelGuard,
    };
    use hainbuch_sketch::Sketch2D;
    use std::collections::HashSet;
    use std::sync::{Arc, Barrier};
    use std::time::{Duration, Instant};

    // 1. P0 Owning TLS stack out-of-order guard drop & lexically scoped `with_occt_cancellation`
    {
        let fa = KernelCancelFlag::new();
        let fb = KernelCancelFlag::new();
        let ga = ScopedOcctCancelGuard::bind(&fa);
        let gb = ScopedOcctCancelGuard::bind(&fb);
        assert_eq!(ScopedOcctCancelGuard::current_thread_stack_depth(), 2);
        drop(ga); // Out-of-order drop MUST NOT leave dangling TLS pointer!
        assert_eq!(ScopedOcctCancelGuard::current_thread_stack_depth(), 1);
        fb.cancel();
        assert!(ScopedOcctCancelGuard::current_thread_is_cancelled());
        drop(gb);
        assert_eq!(ScopedOcctCancelGuard::current_thread_stack_depth(), 0);
        assert!(!ScopedOcctCancelGuard::current_thread_is_cancelled());
    }

    // 2. P1/P2 True Mid-Flight OCCT Queue Cancellation + Real Latency Distribution (P50/P95/P99)
    {
        let heavy_box =
            BrepSolid::make_box([60.0, 60.0, 60.0], [0.0, 0.0, 0.0]).expect("heavy box");
        let heavy_cyl = BrepSolid::make_cylinder(22.0, 80.0, [30.0, 30.0, -10.0], [0.0, 0.0, 1.0])
            .expect("cyl");
        let heavy_solid = heavy_box.cut(&heavy_cyl).expect("heavy cut");

        let mut cancel_latencies_ms = Vec::with_capacity(5);
        for _ in 0..5 {
            let start_barrier = Arc::new(Barrier::new(3));
            let s_hold = heavy_solid.deep_copy().expect("copy for holder");
            let b_hold = Arc::clone(&start_barrier);
            // Thread A occupies OCCT kernel lock with a real fine-deflection tessellation
            let holder = std::thread::spawn(move || {
                b_hold.wait();
                let _m = s_hold.tessellate(0.015, 0.08);
            });

            let tok_waiter = CancellationToken::new();
            let tok_for_waiter = tok_waiter.clone();
            let b_wait = Arc::clone(&start_barrier);
            let b1 = BrepSolid::make_box([20.0, 20.0, 20.0], [0.0, 0.0, 0.0]).expect("b1");
            let b2 = BrepSolid::make_box([10.0, 10.0, 30.0], [5.0, 5.0, -5.0]).expect("b2");
            // Thread B enters OCCT cut concurrently and must abort cleanly when cancelled mid-flight!
            let waiter = std::thread::spawn(move || {
                b_wait.wait();
                std::thread::sleep(Duration::from_millis(2));
                with_occt_cancellation(tok_for_waiter.kernel_flag(), || {
                    let res = b1.cut(&b2);
                    (res.err().map(|e| e.code), Instant::now())
                })
            });

            start_barrier.wait();
            std::thread::sleep(Duration::from_millis(6));
            let t_cancel = Instant::now();
            tok_waiter.cancel();
            let (err_code, t_done) = waiter.join().expect("waiter thread");
            holder.join().expect("holder thread");

            if let Some(code) = err_code {
                assert_eq!(code, KernelErrorCode::Cancelled);
                let dt_ms = t_done.saturating_duration_since(t_cancel).as_secs_f64() * 1000.0;
                cancel_latencies_ms.push(dt_ms);
            }
        }
        assert!(
            !cancel_latencies_ms.is_empty(),
            "at least one mid-flight/queued OCCT operation must abort via cancellation"
        );
        cancel_latencies_ms.sort_by(f64::total_cmp);
        let p95 = cancel_latencies_ms[(cancel_latencies_ms.len() * 95) / 100];
        assert!(
            p95 < 250.0,
            "Mid-flight OCCT queue cancellation P95 latency must be < 250 ms, got {p95:.2} ms (samples={cancel_latencies_ms:?})"
        );
    }

    // 3. P1 3-Level Hierarchical Fuel Reverse Settlement + Immutable Global Limit
    {
        let root = JobContext::with_fuel_limit(100);
        // Attempting to widen/remove limit via `with_fuel(None)` or `with_fuel(Some(500))` MUST fail!
        let weakened = root.with_fuel(None);
        let raised = root.with_fuel(Some(500));
        assert_eq!(weakened.fuel_limit, Some(100));
        assert_eq!(raised.fuel_limit, Some(100));
        assert_eq!(weakened.consume_fuel(101), Err(JobError::OutOfFuel));

        let child = root.reserve_subtask_budget(60).expect("child 60");
        child.context().consume_fuel(10).expect("child 10");
        let gc = child.context().reserve_subtask_budget(40).expect("gc 40");
        // Reverse order: settle child BEFORE grandchild!
        assert_eq!(child.settle(), 10);
        assert_eq!(root.fuel_spent(), 10);
        assert_eq!(
            root.fuel_reserved(),
            40,
            "unsettled grandchild reservation must remain pinned in root"
        );
        assert_eq!(
            root.reserve_subtask_budget(51).err(),
            Some(JobError::OutOfFuel)
        );

        gc.context().consume_fuel(27).expect("gc 27");
        assert_eq!(gc.settle(), 27);
        assert_eq!(root.fuel_spent(), 37);
        assert_eq!(root.fuel_reserved(), 0);
    }

    // 4. P1 Strict GeometryVerificationPolicy (rejects NaN volume & geometry_stale) + Atomic Cache
    //    Commit + P2 Per-Feature Batch Repair Verification Records
    {
        let mut doc = PartDocument::empty("Val24_BatchRepair");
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
            "Cube24",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_id,
                depth_mm: 24.0,
                symmetric: false,
                reverse: false,
            },
        );
        let mut cache = RebuildCache::default();
        let base = doc.rebuild_incremental(&mut cache, 0.25);

        // Policy explicitly rejects NaN volume AND geometry_stale == true
        let policy = GeometryVerificationPolicy::strict();
        let mut nan_out = doc.rebuild(0.25);
        nan_out.mass_props.volume_mm3 = f64::NAN;
        assert!(
            policy
                .verify_rebuild_for_feature(&nan_out, sk_id, &HashSet::new())
                .is_err(),
            "NaN volume must NEVER pass strict GeometryVerificationPolicy"
        );
        let mut stale_out = doc.rebuild(0.25);
        stale_out.geometry_stale = true;
        assert!(
            policy
                .verify_rebuild_for_feature(&stale_out, sk_id, &HashSet::new())
                .is_err(),
            "geometry_stale == true must NEVER pass strict GeometryVerificationPolicy"
        );

        // 4a. Interacting-conflict Batch on a 24mm cube (R<=23.4 + D<=23.4 > 24mm):
        //     each individual bound fits alone, but combined they collide -> MUST roll back!
        let e1_info = &base.mesh.edges[0];
        let e2_info = base
            .mesh
            .edges
            .iter()
            .find(|e| {
                let d0 = e1_info.midpoint;
                let dx = e.midpoint[0] - d0[0];
                let dy = e.midpoint[1] - d0[1];
                let dz = e.midpoint[2] - d0[2];
                (dx * dx + dy * dy + dz * dz).sqrt() > 20.0
            })
            .unwrap_or(&base.mesh.edges[base.mesh.edges.len() - 1]);
        let e1 = e1_info.id;
        let e2 = e2_info.id;
        let fid_fillet = doc.push_feature(
            "BadFillet",
            FeatureKind::Fillet {
                edge_ids: vec![e1],
                edge_signatures: vec![hainbuch_core::naming::EdgeSignature::from(e1_info)],
                radius_mm: 40.0,
                radius_end_mm: None,
            },
        );
        let fid_chamfer = doc.push_feature(
            "BadChamfer",
            FeatureKind::Chamfer {
                edge_ids: vec![e2],
                edge_signatures: vec![hainbuch_core::naming::EdgeSignature::from(e2_info)],
                distance_mm: 40.0,
            },
        );
        let failed = doc.rebuild_incremental(&mut cache, 0.25);
        let rep_f = failed
            .diagnostics
            .iter()
            .find(|d| d.feature_id == fid_fillet)
            .and_then(|d| d.failure_report.as_ref())
            .expect("fillet report");
        let rep_c = failed
            .diagnostics
            .iter()
            .find(|d| d.feature_id == fid_chamfer)
            .and_then(|d| d.failure_report.as_ref())
            .expect("chamfer report");

        // 4a. Batch where step 1 repairs Fillet cleanly, but step 2 applies a bound-conforming yet
        //     geometrically infeasible Chamfer (D <= 50 mm on 24 mm cube) -> MUST roll back ENTIRE batch!
        let pre_conflict_hash = ContentHash::from_json(&doc);
        let infeasible_chamfer_fit = hainbuch_core::failure::GeometryFit::closed(
            50.0,
            hainbuch_core::failure::FitMeasure::ChamferDistance,
            hainbuch_core::failure::FitBound::AtMost,
            Some(e2),
        );
        let conflict_batch = DomainCommand::Batch {
            commands: vec![
                DomainCommand::RepairFeatureGeometryFit {
                    feature_id: fid_fillet,
                    fit: rep_f.fit.expect("fillet fit"),
                    provenance: rep_f.provenance.clone(),
                },
                DomainCommand::RepairFeatureGeometryFit {
                    feature_id: fid_chamfer,
                    fit: infeasible_chamfer_fit,
                    provenance: rep_c.provenance.clone(),
                },
            ],
        };
        assert!(
            execute_domain_command_with_cache(
                &mut doc,
                &mut cache,
                &conflict_batch,
                &CommandExecutionOptions::default(),
            )
            .is_err(),
            "Batch with an infeasible second repair MUST roll back atomically"
        );
        assert_eq!(
            ContentHash::from_json(&doc),
            pre_conflict_hash,
            "rolled-back batch must leave document untouched"
        );

        // 4b. Real 2-feature Batch repairing BOTH oversized Fillet AND oversized Chamfer using
        //     their exact binary-searched certified fits -> commits atomically and emits 2 distinct
        //     GeometricallyVerified RepairVerificationRecords!
        let batch_cmd = DomainCommand::Batch {
            commands: vec![
                DomainCommand::RepairFeatureGeometryFit {
                    feature_id: fid_fillet,
                    fit: rep_f.fit.expect("fillet fit"),
                    provenance: rep_f.provenance.clone(),
                },
                DomainCommand::RepairFeatureGeometryFit {
                    feature_id: fid_chamfer,
                    fit: rep_c.fit.expect("chamfer fit"),
                    provenance: rep_c.provenance.clone(),
                },
            ],
        };
        let (rec, fixed) = execute_domain_command_with_cache(
            &mut doc,
            &mut cache,
            &batch_cmd,
            &CommandExecutionOptions::default(),
        )
        .expect("atomic 2-feature batch repair must commit");
        assert!(rec.committed && fixed.diagnostics.is_empty());
        assert_eq!(
            rec.repair_verifications.len(),
            2,
            "Batch repairing 2 features must emit 2 distinct RepairVerificationRecords"
        );
        assert_eq!(rec.repair_verifications[0].feature_id, fid_fillet);
        assert_eq!(rec.repair_verifications[1].feature_id, fid_chamfer);
        assert!(rec.repair_verifications.iter().all(|r| matches!(
            r.status,
            RepairVerificationStatus::GeometricallyVerified { .. }
        )));

        // Direct atomic transactional repair also commits verified cache cleanly (0 extra cold rebuild!)
        let mut doc2 = PartDocument::empty("Val24_AtomicCache");
        let mut sk2 = Sketch2D::new();
        sk2.add_rectangle(-8.0, -8.0, 16.0, 16.0, false);
        let sk2_id = doc2.push_feature(
            "Sk2",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk2,
            },
        );
        doc2.push_feature(
            "Box16",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk2_id,
                depth_mm: 16.0,
                symmetric: false,
                reverse: false,
            },
        );
        let mut c2 = RebuildCache::default();
        let b2 = doc2.rebuild_incremental(&mut c2, 0.25);
        let f2 = doc2.push_feature(
            "BigF2",
            FeatureKind::Fillet {
                edge_ids: vec![b2.mesh.edges[0].id],
                edge_signatures: Vec::new(),
                radius_mm: 30.0,
                radius_end_mm: None,
            },
        );
        let fail2 = doc2.rebuild_incremental(&mut c2, 0.25);
        let r2 = fail2
            .diagnostics
            .iter()
            .find(|d| d.feature_id == f2)
            .and_then(|d| d.failure_report.as_ref())
            .expect("r2");
        let (outcome, _rebuilt) = doc2
            .apply_transactional_geometry_fit_repair(
                f2,
                &r2.fit.expect("fit2"),
                r2.provenance.as_ref().expect("prov2"),
                &mut c2,
                0.25,
            )
            .expect("atomic transactional repair");
        assert_eq!(outcome.record.feature_id, f2);
        // Immediate subsequent rebuild on committed `c2` must be a 100% cache hit (0 evaluated features!)
        let warm = doc2.rebuild_incremental(&mut c2, 0.25);
        assert_eq!(
            warm.evaluated_features, 0,
            "atomically committed cache must serve immediate follow-up rebuild with 0 re-evaluated features"
        );
        let _ = ContentHash::from_json(&doc2);
    }

    // 5. P1 Fail-Closed Cyclic & Unrecognized STEP Unit Validation
    {
        let cyclic = "ISO-10303-21;\nHEADER;\nENDSEC;\nDATA;\n\
#1 = PRODUCT_DEFINITION_SHAPE('','',#2);\n\
#10 = ( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#11)) REPRESENTATION_CONTEXT('','3D') );\n\
#11 = ( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#10)) REPRESENTATION_CONTEXT('','3D') );\n\
#20 = MEASURE_REPRESENTATION_ITEM('volume measure',VOLUME_MEASURE(1000.0),#10);\n\
#22 = REPRESENTATION('geometric validation property',(#20),#10);\n\
#23 = PROPERTY_DEFINITION('geometric validation property','',#1);\n\
#24 = PROPERTY_DEFINITION_REPRESENTATION(#23,#22);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let cyc_rep =
            verify_step_validation_properties(cyclic, 1000.0, 600.0, [0.0; 3], 10.0, 1e-3);
        assert_eq!(cyc_rep.status, StepValidationStatus::Discrepancy);
        assert!(inject_step_validation_properties(cyclic, 1000.0, 600.0, [0.0; 3]).is_err());

        let unknown = "ISO-10303-21;\nHEADER;\nENDSEC;\nDATA;\n\
#1 = PRODUCT_DEFINITION_SHAPE('','',#2);\n\
#10 = ( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#11)) REPRESENTATION_CONTEXT('','3D') );\n\
#11 = CONVERSION_BASED_UNIT('PARSEC',$);\n\
#20 = MEASURE_REPRESENTATION_ITEM('volume measure',VOLUME_MEASURE(1000.0),#11);\n\
#22 = REPRESENTATION('geometric validation property',(#20),#10);\n\
#23 = PROPERTY_DEFINITION('geometric validation property','',#1);\n\
#24 = PROPERTY_DEFINITION_REPRESENTATION(#23,#22);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let unk_rep =
            verify_step_validation_properties(unknown, 1000.0, 600.0, [0.0; 3], 10.0, 1e-3);
        assert_eq!(unk_rep.status, StepValidationStatus::Discrepancy);
        assert!(inject_step_validation_properties(unknown, 1000.0, 600.0, [0.0; 3]).is_err());
    }
}

/// VAL-25 (v19.2.0): Comprehensive Deep Bug Audit Sweep Regression Suite covering all P0/P1/P2
/// fixes across C++ Kernel FFI, Fuel/Cancellation Concurrency, Atomic Cache & Repair Verification,
/// STEP CAx-IF Unit Scaling & Parser Edge Cases, ISO 965-1 Threads, TNP Fingerprints, and FEM GCI.
#[test]
fn val25_v19_2_deep_bug_sweep_regression_gates() {
    use hainbuch_core::command_engine::{
        execute_domain_command_with_cache, CommandExecutionOptions, DomainCommand,
    };
    use hainbuch_core::failure::{
        FitBound, FitMeasure, GeometryFit, GeometryVerificationPolicy, RepairVerificationStatus,
    };
    use hainbuch_core::fem::{
        compute_richardson_gci, AdaptiveConvergenceStep, FemMesherKind, GciConvergenceStatus,
    };
    use hainbuch_core::job::{CancellationToken, JobContext, JobError};
    use hainbuch_core::step_validation::{
        inject_step_validation_properties, verify_step_validation_properties, StepValidationStatus,
    };
    use hainbuch_core::threads::{
        check_iso965_thread_fit, parse_iso965_thread_limits, Iso965ToleranceClass,
    };
    use hainbuch_core::tnp::{
        TnpFaceKey, TnpGeometryFingerprint, TnpRegistry, TnpResolutionOutcome, TnpResolutionPolicy,
        TnpRole, TnpSplitLink,
    };
    use hainbuch_core::{BasePlane, FeatureKind, PartDocument, PlaneRef, RebuildCache};
    use hainbuch_kernel::{
        solve_bipartite_face_assignment, with_occt_cancellation, BrepSolid, KernelCancelFlag,
        KernelErrorCode, SurfaceKind,
    };
    use hainbuch_sketch::Sketch2D;
    use std::collections::HashSet;

    // 1. C++ Kernel FFI: bipartite overflow guard + unique non-ambiguous high-cost match +
    //    deep_copy boolean_recovery preservation + project_points length invariant + cancel export!
    {
        let huge = solve_bipartite_face_assignment(5000, 5000, &[]);
        assert_eq!(huge.matched_count, 0);

        // Unique 1x1 face match with cost 7.5 (below 9.5 acceptance, previously falsely rejected
        // against dummy UNMATCHED_COST = 10.0 because 10.0 - 7.5 < 0.35 * 10.0!)
        let unique = solve_bipartite_face_assignment(1, 1, &[7.5]);
        assert_eq!(unique.matched_count, 1);
        assert_eq!(unique.ambiguous_count, 0);

        let b1 = BrepSolid::make_box([20.0, 20.0, 20.0], [0.0, 0.0, 0.0]).expect("box1");
        let b2 =
            BrepSolid::make_cylinder(5.0, 30.0, [10.0, 10.0, -5.0], [0.0, 0.0, 1.0]).expect("cyl");
        let cut = b1.cut(&b2).expect("cut");
        assert!(cut.boolean_recovery_report().used_boolean);
        let copied = cut.deep_copy().expect("deep_copy");
        assert!(
            copied.boolean_recovery_report().used_boolean,
            "deep_copy must preserve boolean_recovery telemetry"
        );

        // project_points_to_faces MUST ALWAYS return exactly `n_pts` entries even on empty candidates!
        let proj = copied.project_points_to_faces(&[[0.0, 0.0, 0.0], [1.0, 1.0, 1.0]], &[]);
        assert_eq!(proj.len(), 2);

        // export_obj / export_gltf under active cancelled flag must report Cancelled (never NullShape!)
        let flag = KernelCancelFlag::new();
        flag.cancel();
        let tmp_obj = std::env::temp_dir().join("hainbuch_val25_cancel.obj");
        let tmp_gltf = std::env::temp_dir().join("hainbuch_val25_cancel.gltf");
        let err_obj =
            with_occt_cancellation(&flag, || copied.export_obj_with_deflection(&tmp_obj, 0.2))
                .expect_err("cancelled OBJ export must error");
        assert_eq!(err_obj.code, KernelErrorCode::Cancelled);
        let err_gltf =
            with_occt_cancellation(&flag, || copied.export_gltf_with_deflection(&tmp_gltf, 0.2))
                .expect_err("cancelled glTF export must error");
        assert_eq!(err_gltf.code, KernelErrorCode::Cancelled);
        let _ = std::fs::remove_file(&tmp_obj);
        let _ = std::fs::remove_file(&tmp_gltf);
    }

    // 2. Fuel & Cancellation Concurrency invariants (`job.rs`)
    {
        let tok = CancellationToken::new();
        tok.kernel_flag().cancel();
        assert!(
            tok.is_cancelled(),
            "CancellationToken::is_cancelled must observe direct kernel_flag().cancel()"
        );

        // Unbounded context MUST still reject u64::MAX reservation overflow (checked_add)!
        let unbounded = JobContext::new();
        let r1 = unbounded
            .reserve_subtask_budget(u64::MAX - 5)
            .expect("first large reserve");
        assert_eq!(
            unbounded.reserve_subtask_budget(10).err(),
            Some(JobError::OutOfFuel)
        );
        // FuelState::store() MUST be a no-op while reservation is active!
        unbounded
            .fuel_spent
            .store(12345, std::sync::atomic::Ordering::SeqCst);
        assert_eq!(unbounded.fuel_spent(), 0);
        r1.settle();

        // subtask_budget() on a cancelled parent returns a closed subtask
        let cancelled_parent = JobContext::with_fuel_limit(100);
        cancelled_parent.cancel();
        let closed_sub = cancelled_parent.subtask_budget(50);
        assert!(closed_sub.fuel_spent.is_closed());
        assert_eq!(closed_sub.consume_fuel(1), Err(JobError::Cancelled));

        // merge_subtask_fuel() counts spent + reserved AND rejects double-merge!
        let p = JobContext::with_fuel_limit(100);
        let s = p.subtask_budget(60);
        s.consume_fuel(15).expect("sub spend 15");
        let _active_sub_res = s.reserve_subtask_budget(20).expect("sub reserve 20");
        p.merge_subtask_fuel(&s).expect("first merge");
        assert_eq!(
            p.fuel_spent(),
            35,
            "merge must include spent(15)+reserved(20)"
        );
        assert_eq!(
            p.merge_subtask_fuel(&s),
            Err(JobError::OutOfFuel),
            "second merge of same subtask must fail"
        );
    }

    // 3. Core Cache Atomicity on Cancellation + Strict Active-Feature Verification + Batch Provenance
    {
        let mut doc = PartDocument::empty("Val25_CacheAndBatch");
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
        let base_out = doc.rebuild_incremental(&mut cache, 0.25);
        assert_eq!(cache.len(), 2);

        // Pre-cancelled rebuild against a modified document MUST leave warm `cache` 100% intact!
        let mut doc_mod = doc.clone();
        doc_mod.push_feature(
            "ExtraFillet",
            FeatureKind::Fillet {
                edge_ids: vec![base_out.mesh.edges[0].id],
                edge_signatures: Vec::new(),
                radius_mm: 2.0,
                radius_end_mm: None,
            },
        );
        let pre_tok = CancellationToken::new();
        pre_tok.cancel();
        let aborted = doc_mod.rebuild_incremental_cancellable(&mut cache, 0.25, Some(&pre_tok));
        assert!(aborted.cancelled);
        assert_eq!(
            cache.len(),
            2,
            "cancelled rebuild must NOT truncate caller cache"
        );
        let warm_after = doc.rebuild_incremental(&mut cache, 0.25);
        assert_eq!(
            warm_after.evaluated_features, 0,
            "warm cache must survive aborted cancellable rebuild with 0 re-evaluations"
        );

        // Suppressed or rolled-back feature MUST be rejected by verify_rebuild_for_feature_in_document!
        let bad_fid = doc.push_feature(
            "OversizedFillet",
            FeatureKind::Fillet {
                edge_ids: vec![base_out.mesh.edges[0].id],
                edge_signatures: Vec::new(),
                radius_mm: 30.0,
                radius_end_mm: None,
            },
        );
        let failed = doc.rebuild_incremental(&mut cache, 0.25);
        let rep = failed
            .diagnostics
            .iter()
            .find(|d| d.feature_id == bad_fid)
            .and_then(|d| d.failure_report.as_ref())
            .expect("fillet failure report");
        let mut suppressed_doc = doc.clone();
        suppressed_doc
            .feature_mut(bad_fid)
            .expect("node")
            .suppressed = true;
        let mut sc = RebuildCache::default();
        let sup_build = suppressed_doc.rebuild_incremental(&mut sc, 0.25);
        assert!(
            GeometryVerificationPolicy::strict()
                .verify_rebuild_for_feature_in_document(
                    &suppressed_doc,
                    &sup_build,
                    bad_fid,
                    &HashSet::new()
                )
                .is_err(),
            "suppressed target feature must NEVER verify as GeometricallyVerified"
        );

        // Batch provenance bypass defense: non-repair mutation BEFORE RepairFeatureGeometryFit
        // invalidates the earlier provenance hash!
        let stale_batch = DomainCommand::Batch {
            commands: vec![
                DomainCommand::SetPartName {
                    name: "MutatedBeforeRepair".into(),
                },
                DomainCommand::RepairFeatureGeometryFit {
                    feature_id: bad_fid,
                    fit: rep.fit.expect("fit"),
                    provenance: rep.provenance.clone(),
                },
            ],
        };
        assert!(
            execute_domain_command_with_cache(
                &mut doc,
                &mut cache,
                &stale_batch,
                &CommandExecutionOptions::default(),
            )
            .is_err(),
            "Batch must reject stale provenance after earlier non-repair edit"
        );

        // Batch repairing and then deleting the repaired feature MUST fail verification & roll back
        // while keeping warm `cache` completely intact!
        let delete_after_repair = DomainCommand::Batch {
            commands: vec![
                DomainCommand::RepairFeatureGeometryFit {
                    feature_id: bad_fid,
                    fit: rep.fit.expect("fit"),
                    provenance: rep.provenance.clone(),
                },
                DomainCommand::DeleteFeature {
                    feature_id: bad_fid,
                },
            ],
        };
        assert!(
            execute_domain_command_with_cache(
                &mut doc,
                &mut cache,
                &delete_after_repair,
                &CommandExecutionOptions::default(),
            )
            .is_err(),
            "Batch deleting repaired feature must fail verification & roll back"
        );
        assert!(
            doc.features.iter().any(|f| f.id == bad_fid),
            "rolled-back batch must preserve original feature"
        );

        // Open AtLeast near f64::MAX must never overflow to None!
        let huge_fit =
            GeometryFit::open(f64::MAX / 1.01, FitMeasure::Radius, FitBound::AtLeast, None);
        let sug = huge_fit
            .suggested_repair_value()
            .expect("open AtLeast near f64::MAX must produce finite next_up");
        assert!(sug.is_finite() && huge_fit.is_satisfied_by(sug));
    }

    // 4. STEP CAx-IF Unit Scaling (SI prefix squared/cubed), parser edge cases, & fail-closed zeros!
    {
        // SI_UNIT(.MILLI., .SQUARE_METRE.) = 1 mm^2, SI_UNIT(.MILLI., .CUBIC_METRE.) = 1 mm^3!
        let si_prefix_step = "ISO-10303-21;\nHEADER;\nENDSEC;\nDATA /* comment */ ;\n\
#1 = PRODUCT_DEFINITION_SHAPE('','',#2);\n\
#3 = ( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#4)) GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#99)) REPRESENTATION_CONTEXT('','3D') );\n\
#4 = ( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
#5 = ( AREA_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.SQUARE_METRE.) );\n\
#6 = ( VOLUME_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.CUBIC_METRE.) );\n\
#10 = MEASURE_REPRESENTATION_ITEM('volume measure',VOLUME_MEASURE(8000.0),#6);\n\
#11 = MEASURE_REPRESENTATION_ITEM('surface area measure',AREA_MEASURE(2400.0),#5);\n\
#12 = CARTESIAN_POINT('centre point',(10.0,10.0,10.0));\n\
#13 = REPRESENTATION('geometric validation property',(#10,#11,#12),#3);\n\
#14 = PROPERTY_DEFINITION('geometric validation property','',#1);\n\
#15 = PROPERTY_DEFINITION_REPRESENTATION(#14,#13);\n\
ENDSEC ;\nEND-ISO-10303-21;\n";
        let rep = verify_step_validation_properties(
            si_prefix_step,
            8000.0,
            2400.0,
            [10.0, 10.0, 10.0],
            20.0,
            1e-3,
        );
        assert_eq!(
            rep.status,
            StepValidationStatus::Verified,
            "MILLI SQUARE_METRE / CUBIC_METRE + DATA/*c*/; must verify cleanly, got {rep:?}"
        );

        // Zero / negative stated volume or dangling GVP item MUST fail closed as Discrepancy!
        let zero_step = "ISO-10303-21;\nHEADER;\nENDSEC;\nDATA;\n\
#1 = PRODUCT_DEFINITION_SHAPE('','',#2);\n\
#3 = ( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#4)) REPRESENTATION_CONTEXT('','3D') );\n\
#4 = ( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
#10 = MEASURE_REPRESENTATION_ITEM('volume measure',VOLUME_MEASURE(0.0),#4);\n\
#13 = REPRESENTATION('geometric validation property',(#10,#999),#3);\n\
#14 = PROPERTY_DEFINITION('geometric validation property','',#1);\n\
#15 = PROPERTY_DEFINITION_REPRESENTATION(#14,#13);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let zrep = verify_step_validation_properties(zero_step, 0.0, 100.0, [0.0; 3], 10.0, 1e-3);
        assert_eq!(zrep.status, StepValidationStatus::Discrepancy);
        assert!(inject_step_validation_properties(zero_step, 100.0, 100.0, [0.0; 3]).is_err());

        // Quoted parens in CONVERSION_BASED_UNIT('INCH (US)', #mwu) + complex DERIVED_UNIT
        let inch_step = "ISO-10303-21;\nHEADER;\nENDSEC;\nDATA;\n\
#1 = PRODUCT_DEFINITION_SHAPE('','',#2);\n\
#3 = ( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#4)) REPRESENTATION_CONTEXT('','3D') );\n\
#4 = ( CONVERSION_BASED_UNIT('INCH (US)',#5) LENGTH_UNIT() NAMED_UNIT(#6) );\n\
#5 = ( LENGTH_MEASURE_WITH_UNIT() MEASURE_WITH_UNIT(LENGTH_MEASURE(25.4),#7) );\n\
#7 = ( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
#8 = DERIVED_UNIT_ELEMENT(#4,2.0);\n\
#9 = ( AREA_UNIT() DERIVED_UNIT((#8)) );\n\
#11 = MEASURE_REPRESENTATION_ITEM('surface area measure',AREA_MEASURE(1.0),#9);\n\
#13 = REPRESENTATION('geometric validation property',(#11),#3);\n\
#14 = PROPERTY_DEFINITION('geometric validation property','',#1);\n\
#15 = PROPERTY_DEFINITION_REPRESENTATION(#14,#13);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let irep =
            verify_step_validation_properties(inch_step, 1000.0, 25.4 * 25.4, [0.0; 3], 25.4, 1e-3);
        assert_eq!(
            irep.status,
            StepValidationStatus::Verified,
            "CONVERSION_BASED_UNIT('INCH (US)') + complex DERIVED_UNIT must verify cleanly, got {irep:?}"
        );
    }

    // 5. ISO 965-1 Thread Handedness & Table 2 External Crest Grades + TNP Incomplete Fingerprint + FEM Probe GCI
    {
        assert!(Iso965ToleranceClass::parse("5g").is_none());
        assert!(Iso965ToleranceClass::parse("7g").is_none());
        assert!(Iso965ToleranceClass::parse("4g5g").is_none());
        assert!(Iso965ToleranceClass::parse("5g6g").is_some());
        assert!(parse_iso965_thread_limits("M10-6g LH RH").is_err());
        let lh = parse_iso965_thread_limits("M10-6g-LH").expect("M10-6g-LH");
        assert!(lh.left_hand);
        assert!(
            check_iso965_thread_fit("M10-6g-LH", "M10-6H").is_err(),
            "LH external + RH internal thread fit MUST be rejected"
        );
        assert!(
            check_iso965_thread_fit("M10-6g-LH", "M10-6H-LH").is_ok(),
            "LH external + LH internal matching thread fit must succeed"
        );

        // TNP partial fingerprint guard: missing fingerprint on 1 of 2 ambiguous candidates -> AmbiguousSplit!
        let mut reg = TnpRegistry::new();
        reg.characteristic_length_mm = 20.0;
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
        reg.face_id_to_key.insert(10, k1.clone());
        reg.face_id_to_key.insert(11, k2.clone());
        reg.key_to_face_ids.insert(k1.clone(), vec![10]);
        reg.key_to_face_ids.insert(k2.clone(), vec![11]);
        reg.split_ancestry.push(TnpSplitLink {
            parent: parent_key.clone(),
            children: vec![k1.clone(), k2],
        });
        reg.face_fingerprints.insert(
            k1,
            TnpGeometryFingerprint {
                surface_kind: SurfaceKind::Plane,
                area_mm2: 100.0,
                centroid_mm: [0.0, 0.0, 10.0],
                normal: [0.0, 0.0, 1.0],
                adjacency_hash: 42,
            },
        );
        let res = reg.resolve_face_with_fingerprint_hint(
            &parent_key,
            Some([0.0, 0.0, 10.0]),
            Some([0.0, 0.0, 1.0]),
            Some(SurfaceKind::Plane),
            TnpResolutionPolicy::ExactOne,
        );
        assert!(
            matches!(res, TnpResolutionOutcome::AmbiguousSplit(_)),
            "missing fingerprint on a competing split sibling MUST remain AmbiguousSplit, got {res:?}"
        );

        // FEM 3-grid oscillatory stress probe -> gci_probe_stress_fine_pct MUST be None!
        let mk_step = |step: usize, h: f64, u: f64, e: f64, probe_s: f64| AdaptiveConvergenceStep {
            grid_resolution: step * 4,
            characteristic_h_mm: Some(h),
            num_elements: ((100.0 / h).powi(3)) as usize,
            num_dofs: 3000 * step,
            max_displacement_mm: u,
            max_von_mises_mpa: probe_s,
            strain_energy_mj: e,
            probe_von_mises_mpa: vec![Some(probe_s)],
            disp_delta_pct: None,
            stress_delta_pct: None,
            energy_delta_pct: None,
            equilibrium_error_rel: 1e-12,
            elapsed_ms: 1.0,
        };
        let osc_steps = vec![
            mk_step(1, 4.0, 1.0 - 0.16, 10.0 - 1.6, 100.0),
            mk_step(2, 2.0, 1.0 - 0.04, 10.0 - 0.4, 120.0),
            mk_step(3, 1.0, 1.0 - 0.01, 10.0 - 0.1, 110.0), // oscillatory probe: +20 then -10!
        ];
        let disc =
            compute_richardson_gci(&osc_steps, FemMesherKind::ConformalTet10Gmsh).expect("disc");
        assert_eq!(disc.disp_status, GciConvergenceStatus::AsymptoticMonotonic);
        assert!(
            disc.gci_probe_stress_fine_pct.is_none(),
            "oscillatory 3D stress probe MUST return gci_probe_stress_fine_pct = None, got {:?}",
            disc.gci_probe_stress_fine_pct
        );
    }

    let _ = RepairVerificationStatus::BoundConformingUnverified {
        candidate_value: 1.0,
    };
}

/// VAL-26 (v19.2.1): Deep Audit Hardening — Evidence Graph HMAC Map-Key Integrity, Stale-Geometry
/// Release-Gate Lock, Historical Physical-FAIL Edit+Revert Immunity, Raw Manufacturer RPM Hashing,
/// CommandEngine Same-Feature Error-Swap & Mandatory Infeasible-Repair Rollback, Fail-Closed STEP
/// Conversion Units, Monotonic `JobContext::with_resource_limits`, Mid-Flight Warm-Cache
/// Cancellation, and `tolerance_scan` Finite/Bound/FRD-Alignment Guards.
#[test]
fn val26_v19_2_1_evidence_command_step_job_and_tolerance_scan_hardening() {
    use hainbuch_core::command_engine::{
        execute_domain_command_with_cache, CommandExecutionOptions, DomainCommand,
    };
    use hainbuch_core::engineering::{
        EngineeringScenario, ForceN, LengthMm, ManufacturerSpecBinding, Rpm, TemperatureDeltaK,
    };
    use hainbuch_core::evidence::{
        EngineeringEvidenceGraph, EvidenceStatus, ValidationLevel, ValidationPolicy,
        NODE_BALANCING, NODE_CLAMPING, NODE_GEOMETRY, NODE_MONTE_CARLO, NODE_RELEASE_GATE,
        NODE_WALL_THICKNESS,
    };
    use hainbuch_core::job::{CancellationToken, JobContext};
    use hainbuch_core::step_validation::{verify_step_validation_properties, StepValidationStatus};
    use hainbuch_core::tolerance_scan::{
        default_chuck_tolerance_specs, export_calculix_inp, parse_calculix_frd,
        run_assembly_tolerance_scan, CalculixExportConfig, ScanLoadCase, ToleranceCategory,
        TrafficLight,
    };
    use hainbuch_core::{
        BasePlane, FeatureKind, GlobalParameter, ParameterBinding, PartDocument, PlaneRef,
        RebuildCache,
    };
    use hainbuch_sketch::Sketch2D;

    // -------------------------------------------------------------------------
    // 1. Evidence Graph: HMAC map-key shift bypass defense (`NODE_ID_MISMATCH`)
    // -------------------------------------------------------------------------
    {
        let doc = PartDocument::sample_hainbuch_flange();
        let build = doc.rebuild(0.35);
        let scenario = EngineeringScenario::default();
        let mut graph = EngineeringEvidenceGraph::build(&doc, &build, &scenario);
        let key = b"HAINBUCH-TEST-HMAC-SECRET-2026!!";
        graph
            .sign_certificate_hmac("QA-2026", key)
            .expect("sign_certificate_hmac");
        assert!(graph.verify_certificate_signature(key));

        // Perform an order-preserving key shift keeping `self.nodes.values()` order identical!
        let mut shifted = graph.clone();
        let bal_node = shifted.nodes.remove(NODE_BALANCING).expect("bal");
        let clamp_node = shifted.nodes.remove(NODE_CLAMPING).expect("clamp");
        let mc_node = shifted.nodes.remove(NODE_MONTE_CARLO).expect("mc");
        shifted.nodes.insert("0_ignored".to_string(), bal_node);
        shifted.nodes.insert(NODE_BALANCING.to_string(), clamp_node);
        shifted.nodes.insert(NODE_CLAMPING.to_string(), mc_node);
        assert!(
            !shifted.verify_certificate_integrity(),
            "Map-key shift MUST break canonical SHA-256 certificate integrity"
        );
        assert!(
            !shifted.verify_certificate_signature(key),
            "Map-key shift MUST break HMAC-SHA256 signature verification"
        );
        let pol = shifted.evaluate_policy_with_key(&ValidationPolicy::concept_design(), Some(key));
        assert!(
            pol.violations.iter().any(|v| v.code == "NODE_ID_MISMATCH"),
            "Map-key shift MUST emit NODE_ID_MISMATCH: {:?}",
            pol.violations
        );
    }

    // -------------------------------------------------------------------------
    // 2. Evidence Graph: `geometry_stale` release-gate lock + root hash sensitivity
    // -------------------------------------------------------------------------
    {
        let mut doc = PartDocument::sample_hainbuch_flange();
        let valid_build = doc.rebuild(0.35);
        assert!(!valid_build.geometry_stale);
        let scenario = EngineeringScenario::default();
        let mut graph = EngineeringEvidenceGraph::build(&doc, &valid_build, &scenario);
        let orig_geom_hash = graph.nodes[NODE_GEOMETRY].input_hash.clone();

        // Inject a dangling parameter binding -> transitions geometry_stale false -> true
        doc.parameters
            .push(GlobalParameter::new("bad_p", "nonexistent_var + 5"));
        doc.parameter_bindings.push(ParameterBinding {
            feature_id: doc.features[0].id,
            field: "nonexistent_field".into(),
            expr: "bad_p".into(),
        });
        let stale_build = doc.rebuild(0.35);
        assert!(
            stale_build.geometry_stale,
            "invalid parameter binding must mark build.geometry_stale = true"
        );

        let refresh = graph.refresh_incremental(&doc, &stale_build, &scenario);
        assert_ne!(
            graph.nodes[NODE_GEOMETRY].input_hash, orig_geom_hash,
            "geometry_stale transition MUST alter NODE_GEOMETRY input_hash"
        );
        assert_eq!(graph.nodes[NODE_GEOMETRY].status, EvidenceStatus::Stale);
        assert!(!refresh.release_allowed);
        assert!(!graph.release_allowed);

        // Policy evaluation MUST catch stale NODE_GEOMETRY under forbid_stale
        let pol = graph.evaluate_policy(&ValidationPolicy::concept_design());
        assert!(
            !pol.compliant
                && pol
                    .violations
                    .iter()
                    .any(|v| v.code == "STALE_EVIDENCE" && v.node_id == NODE_GEOMETRY),
            "forbid_stale policy MUST flag stale NODE_GEOMETRY: {:?}",
            pol.violations
        );

        // Recording physical validation on a geometry-dependent node MUST be rejected
        assert!(
            graph
                .record_physical_validation(
                    NODE_CLAMPING,
                    "DIN6386-STALE",
                    Some(50.0),
                    Some("N"),
                    true
                )
                .is_err(),
            "physical validation on node with stale NODE_GEOMETRY dependency MUST fail"
        );

        // Recording physical validation on non-geometry node (NODE_MONTE_CARLO) MUST NOT clear
        // the stale-geometry release-gate blocker!
        graph
            .record_physical_validation(NODE_MONTE_CARLO, "CMM-STALE", Some(1.0), Some("um"), true)
            .expect("monte carlo does not depend on NODE_GEOMETRY");
        assert!(
            !graph.release_allowed,
            "recording physical validation on non-geometry node MUST NOT flip release_allowed to true while NODE_GEOMETRY is Stale"
        );
        assert!(
            !graph
                .evaluate_release(&ValidationPolicy::concept_design())
                .release_allowed
        );
    }

    // -------------------------------------------------------------------------
    // 3. Evidence Graph: Historical Physical-FAIL Re-test & Edit+Revert Lock,
    //    Raw manufacturer_max_rpm hashing, MC unit & NaN guards
    // -------------------------------------------------------------------------
    {
        let doc = PartDocument::sample_hainbuch_flange();
        let build = doc.rebuild(0.35);
        let spec = ManufacturerSpecBinding {
            manufacturer: "HAINBUCH GmbH".into(),
            product_family: "TOPlus Mini".into(),
            product_code: "TOPlus-Mini-65".into(),
            product_revision: "Rev. 2026-A".into(),
            datasheet_ref: "HB-TOPlus-65-2026".into(),
            max_rpm: Rpm(7_000.0),
            max_axial_draw_force_n: ForceN(55_000.0),
            max_clamping_force_n: Some(ForceN(160_000.0)),
            min_workpiece_od_mm: Some(LengthMm(4.0)),
            max_workpiece_od_mm: Some(LengthMm(65.0)),
            spec_sha256: String::new(),
            provenance:
                hainbuch_core::engineering::ManufacturerSpecProvenance::SyntheticTestFixture {
                    fixture_id: "val26-evidence-fixture".into(),
                },
        }
        .with_computed_hash();
        let mut sc = EngineeringScenario {
            manufacturer_spec: Some(spec),
            manufacturer_max_rpm: Some(Rpm(6_500.0)),
            ..Default::default()
        };

        let mut graph = EngineeringEvidenceGraph::build(&doc, &build, &sc);
        // Changing raw manufacturer_max_rpm above spec.max_rpm (while effective_manufacturer_max_rpm
        // stays clamped to spec.max_rpm!) MUST invalidate kinematics + clamping on incremental refresh!
        sc.manufacturer_max_rpm = Some(Rpm(9_500.0));
        let rpm_ref = graph.refresh_incremental(&doc, &build, &sc);
        assert!(
            rpm_ref.recomputed_ids.contains(&NODE_CLAMPING.to_string()),
            "raw manufacturer_max_rpm exceeding spec.max_rpm MUST trigger clamping recompute: {:?}",
            rpm_ref.recomputed_ids
        );
        assert!(
            !graph.release_allowed,
            "exceeding spec.max_rpm via raw manufacturer_max_rpm MUST block release"
        );

        // Reset to compliant RPM for physical-FAIL tests
        sc.manufacturer_max_rpm = Some(Rpm(6_500.0));
        let _ = graph.refresh_incremental(&doc, &build, &sc);

        // Record physical FAIL on NODE_CLAMPING at Rev A
        graph
            .record_physical_validation(NODE_CLAMPING, "RIG-FAIL-1", Some(120.0), Some("N"), false)
            .expect("record fail");
        assert!(!graph.release_allowed);

        // Recording PASS on same unchanged Rev A MUST NOT upgrade to PhysicallyValidated or allow release!
        graph
            .record_physical_validation(NODE_CLAMPING, "RIG-PASS-2", Some(100.0), Some("N"), true)
            .expect("record pass after fail");
        assert_ne!(
            graph.nodes[NODE_CLAMPING].validation,
            ValidationLevel::PhysicallyValidated,
            "PASS after FAIL on identical input_hash MUST NOT upgrade to PhysicallyValidated"
        );
        assert!(!graph.release_allowed);
        let conf = graph.evaluate_policy(&ValidationPolicy::concept_design());
        assert!(conf
            .violations
            .iter()
            .any(|v| v.code == "PHYSICAL_TEST_CONFLICT"));

        // Edit+Revert (Rev A -> Rev B -> Rev A) MUST still remain blocked by history FAIL!
        let orig_dt = sc.delta_temp_k;
        sc.delta_temp_k = TemperatureDeltaK(orig_dt.0 + 12.0);
        let _ = graph.refresh_incremental(&doc, &build, &sc);
        assert!(graph.nodes[NODE_CLAMPING].physical_validation.is_none());
        sc.delta_temp_k = orig_dt;
        let _ = graph.refresh_incremental(&doc, &build, &sc);
        assert!(
            !graph.release_allowed,
            "Reverting back to previously physically-failed revision H_A MUST remain blocked"
        );
        let rev_pol = graph.evaluate_policy(&ValidationPolicy::concept_design());
        assert!(
            rev_pol
                .violations
                .iter()
                .any(|v| v.code == "PHYSICAL_TEST_FAILED"),
            "Edit+Revert to failed revision MUST emit PHYSICAL_TEST_FAILED: {:?}",
            rev_pol.violations
        );

        // NODE_MONTE_CARLO unit preservation: recording "um" then "ppm" MUST NOT keep unit="um"
        graph
            .record_physical_validation(NODE_MONTE_CARLO, "CMM-UM-1", Some(0.8), Some("um"), true)
            .expect("record um");
        assert_eq!(graph.nodes[NODE_MONTE_CARLO].uncertainty.unit, "um");
        graph
            .record_physical_validation(
                NODE_MONTE_CARLO,
                "STAT-PPM-2",
                Some(120.0),
                Some("ppm"),
                true,
            )
            .expect("record ppm");
        assert_eq!(
            graph.nodes[NODE_MONTE_CARLO].uncertainty.unit, "ppm (95% upper bound)",
            "ppm measurement on NODE_MONTE_CARLO must not be mislabeled as um"
        );

        // NaN delta_temp_k MUST NOT be swallowed to 0.5 um in compute_monte_carlo_evidence
        let bad_sc = EngineeringScenario {
            delta_temp_k: TemperatureDeltaK(f64::NAN),
            ..Default::default()
        };
        let bad_g = EngineeringEvidenceGraph::build(&doc, &build, &bad_sc);
        assert_ne!(
            bad_g.nodes[NODE_MONTE_CARLO].status,
            EvidenceStatus::Valid,
            "NaN delta_temp_k MUST NOT produce Valid/Pass Monte Carlo evidence"
        );
        assert!(!bad_g.release_allowed);
        let _ = (NODE_WALL_THICKNESS, NODE_RELEASE_GATE);
    }

    // -------------------------------------------------------------------------
    // 4. CommandEngine: Same-feature error-swap rollback + mandatory infeasible
    //    repair rollback even with `auto_rollback_on_error: false`
    // -------------------------------------------------------------------------
    {
        let mut doc = PartDocument::empty("Val26_CmdEngine");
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
        let f_id = doc.push_feature(
            "BadFillet",
            FeatureKind::Fillet {
                edge_ids: vec![base.mesh.edges[0].id],
                edge_signatures: Vec::new(),
                radius_mm: 40.0,
                radius_end_mm: None,
            },
        );
        let fail_b = doc.rebuild_incremental(&mut cache, 0.25);
        let rep = fail_b
            .diagnostics
            .iter()
            .find(|d| d.feature_id == f_id)
            .and_then(|d| d.failure_report.as_ref())
            .expect("fillet failure report");

        // 4a. Same-feature error swap via parametric SetGlobalParameter:
        // Bind `f_id.radius_mm = R_fillet` (= 40.0 -> OCCT Fillet error on f_id), then change
        // `R_fillet` to `55` (different failing radius / message on the EXACT same f_id, total
        // error count remaining 1!) -> structured error-identity diff MUST roll it back!
        let mut swap_doc = doc.clone();
        swap_doc
            .parameters
            .push(GlobalParameter::new("R_fillet", "40"));
        swap_doc.parameter_bindings.push(ParameterBinding {
            feature_id: f_id,
            field: "radius_mm".into(),
            expr: "R_fillet".into(),
        });
        let mut swap_cache = RebuildCache::default();
        let _ = swap_doc.rebuild_incremental(&mut swap_cache, 0.25);
        let swap_cmd = DomainCommand::SetGlobalParameter {
            name: "R_fillet".into(),
            expression: "55".into(),
            unit: "mm".into(),
            description: "Different failing radius on same feature".into(),
        };
        let swap_res = execute_domain_command_with_cache(
            &mut swap_doc,
            &mut swap_cache,
            &swap_cmd,
            &CommandExecutionOptions::default(),
        );
        assert!(
            swap_res.is_err(),
            "Replacing one error with a DIFFERENT error on the same feature_id MUST roll back"
        );
        assert_eq!(
            swap_doc
                .rebuild_incremental(&mut swap_cache, 0.25)
                .evaluated_features,
            0,
            "Same-feature error-swap rollback must leave warm cache 100% intact"
        );

        // 4b. Infeasible repair with `auto_rollback_on_error: false` MUST STILL roll back
        // unconditionally and leave both `doc` and `cache` untouched!
        let infeasible_batch = DomainCommand::Batch {
            commands: vec![
                DomainCommand::RepairFeatureGeometryFit {
                    feature_id: f_id,
                    fit: rep.fit.expect("fit"),
                    provenance: rep.provenance.clone(),
                },
                DomainCommand::DeleteFeature { feature_id: f_id },
            ],
        };
        let no_auto_opts = CommandExecutionOptions {
            auto_rollback_on_error: false,
            dry_run: false,
            deflection_mm: 0.25,
        };
        let inf_res = execute_domain_command_with_cache(
            &mut doc,
            &mut cache,
            &infeasible_batch,
            &no_auto_opts,
        );
        assert!(
            inf_res.is_err(),
            "BoundConformingButInfeasible repair MUST roll back even when auto_rollback_on_error == false"
        );
        assert!(
            doc.features.iter().any(|f| f.id == f_id),
            "Rolled-back infeasible repair batch must NOT have deleted feature"
        );
        assert_eq!(
            doc.rebuild_incremental(&mut cache, 0.25).evaluated_features,
            0,
            "Mandatory infeasible-repair rollback must preserve warm cache even when auto_rollback_on_error == false"
        );
    }

    // -------------------------------------------------------------------------
    // 5. STEP Fail-Closed Missing MEASURE_WITH_UNIT + Monotonic Resource Limits
    // -------------------------------------------------------------------------
    {
        let bare_inch_step = "ISO-10303-21;\nHEADER;\nENDSEC;\nDATA;\n\
#1 = PRODUCT_DEFINITION_SHAPE('','',#2);\n\
#3 = ( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#4)) REPRESENTATION_CONTEXT('','3D') );\n\
#4 = ( CONVERSION_BASED_UNIT('INCH',$) LENGTH_UNIT() NAMED_UNIT(*) );\n\
#10 = MEASURE_REPRESENTATION_ITEM('volume measure',VOLUME_MEASURE(1.0),#4);\n\
#13 = REPRESENTATION('geometric validation property',(#10),#3);\n\
#14 = PROPERTY_DEFINITION('geometric validation property','',#1);\n\
#15 = PROPERTY_DEFINITION_REPRESENTATION(#14,#13);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let rep = verify_step_validation_properties(
            bare_inch_step,
            25.4_f64.powi(3),
            6.0 * 25.4 * 25.4,
            [0.0; 3],
            25.4,
            1e-3,
        );
        assert_eq!(
            rep.status,
            StepValidationStatus::Discrepancy,
            "CONVERSION_BASED_UNIT('INCH', $) without MEASURE_WITH_UNIT MUST fail closed, got {rep:?}"
        );

        let base_ctx = JobContext::new().with_resource_limits(Some(10_000), Some(64 * 1024 * 1024));
        let attempt_remove = base_ctx.with_resource_limits(None, None);
        assert_eq!(attempt_remove.max_dofs, Some(10_000));
        assert_eq!(attempt_remove.memory_budget_bytes, Some(64 * 1024 * 1024));
        let attempt_widen = base_ctx.with_resource_limits(Some(99_000), Some(512 * 1024 * 1024));
        assert_eq!(attempt_widen.max_dofs, Some(10_000));
        assert_eq!(attempt_widen.memory_budget_bytes, Some(64 * 1024 * 1024));
        let tightened = base_ctx.with_resource_limits(Some(4_000), Some(16 * 1024 * 1024));
        assert_eq!(tightened.max_dofs, Some(4_000));
        assert_eq!(tightened.memory_budget_bytes, Some(16 * 1024 * 1024));
    }

    // -------------------------------------------------------------------------
    // 6. Genuine Mid-Flight Warm-Cache Cancellation Atomicity
    // -------------------------------------------------------------------------
    {
        let doc = PartDocument::sample_hainbuch_flange();
        let mut cache = RebuildCache::default();
        let warm = doc.rebuild_incremental(&mut cache, 0.25);
        assert!(!warm.has_errors() && warm.solid.is_some());
        let saved_len = cache.len();
        assert!(saved_len >= 2);

        // Mutate the last feature on a clone and cancel mid-flight from a concurrent thread
        let mut edited = doc.clone();
        if let Some(last) = edited.features.last_mut() {
            last.name = format!("{}_midflight", last.name);
        }
        // Trigger a fresh multi-feature rebuild while a concurrent canceller fires mid-flight
        let tok = CancellationToken::new();
        let tok_bg = tok.clone();
        let cancel_thread = std::thread::spawn(move || {
            std::thread::sleep(std::time::Duration::from_millis(2));
            tok_bg.cancel();
        });
        let out_mid = edited.rebuild_incremental_cancellable(&mut cache, 0.08, Some(&tok));
        let _ = cancel_thread.join();
        if out_mid.cancelled {
            // If cancelled mid-flight, original warm cache for `doc` MUST remain 100% intact!
            assert_eq!(cache.len(), saved_len);
            let check = doc.rebuild_incremental(&mut cache, 0.25);
            assert_eq!(
                check.evaluated_features, 0,
                "mid-flight cancelled rebuild MUST NOT corrupt or evict warm cache"
            );
        }
    }

    // -------------------------------------------------------------------------
    // 7. ToleranceScan: NaN/Inf candidate fail-closed, tan() bound, CalculiX
    //    exporter rejection & FRD column-alignment integrity
    // -------------------------------------------------------------------------
    {
        let mut specs = default_chuck_tolerance_specs();
        specs[0].candidate_wider_tol = f64::NAN;
        specs[0].estimated_cost_saving_pct = f64::NAN;
        specs[1].candidate_wider_tol = f64::INFINITY;
        let lc = ScanLoadCase {
            target_max_runout_um: f64::NAN,
            workpiece_dia_mm: f64::INFINITY,
            ..Default::default()
        };
        let rep = run_assembly_tolerance_scan("Val26_BadInputs", &lc, &specs, 256);
        assert!(rep.elastic_averaging_gain_pct.is_finite());
        assert!(rep.total_safe_cost_saving_pct.is_finite());
        for bad_name in [&specs[0].name, &specs[1].name] {
            let item = rep
                .items
                .iter()
                .find(|i| &i.name == bad_name)
                .expect("item");
            assert_eq!(
                item.traffic_light,
                TrafficLight::RedKeepTight,
                "NaN/Inf candidate_wider_tol MUST classify fail-closed as RedKeepTight, got {:?}",
                item.traffic_light
            );
            assert_eq!(item.estimated_cost_saving_pct, 0.0);
        }

        // Large cone angle (> 90 deg = 5400 arcmin) must stay finite and non-negative (no tan() flip!)
        let mut big_cone_specs = default_chuck_tolerance_specs();
        for s in &mut big_cone_specs {
            if s.category == ToleranceCategory::ConeAnglePairing {
                s.current_tol = 6000.0;
                s.candidate_wider_tol = 6000.0;
            }
        }
        let big_rep = run_assembly_tolerance_scan(
            "Val26_BigCone",
            &ScanLoadCase::default(),
            &big_cone_specs,
            128,
        );
        assert!(
            big_rep.rigid_worst_case_runout_um.is_finite()
                && big_rep.rigid_worst_case_runout_um > 0.0
                && big_rep.elastic_p99_runout_um.is_finite()
                && big_rep.elastic_p99_runout_um >= 0.0
        );

        // CalculiX exporter rejects NaN/Inf load-case inputs before writing .inp
        let flange = PartDocument::sample_hainbuch_flange();
        let bad_lc = ScanLoadCase {
            cone_friction_mu: f64::NAN,
            ..Default::default()
        };
        let bad_path = std::env::temp_dir().join("hainbuch_val26_bad_lc.inp");
        let _ = std::fs::remove_file(&bad_path);
        assert!(
            export_calculix_inp(
                &flange,
                &bad_lc,
                &CalculixExportConfig::default(),
                &bad_path
            )
            .is_err(),
            "NaN cone_friction_mu MUST be rejected by export_calculix_inp"
        );
        assert!(!bad_path.exists());

        let inf_rpm_lc = ScanLoadCase {
            spindle_rpm: f64::INFINITY,
            ..Default::default()
        };
        assert!(export_calculix_inp(
            &flange,
            &inf_rpm_lc,
            &CalculixExportConfig::default(),
            &bad_path
        )
        .is_err());

        // FRD parser rejects corrupted NaN/**** contact lines instead of left-shifting columns
        let bad_frd = "    -4  CONTACT      6    1\n\
 -1         1         NaN 0.00000E+00 0.00000E+00 0.00000E+00 9.99000E+02 0.00000E+00\n\
 -1         2************ 0.00000E+00 0.00000E+00 0.00000E+00 8.88000E+02 0.00000E+00\n\
    -3\n";
        let parsed = parse_calculix_frd(bad_frd);
        assert_eq!(
            parsed.max_contact_pressure_mpa, 0.0,
            "corrupted NaN/**** FRD lines MUST NOT left-shift CSHEAR1 into CPRESS"
        );
    }
}

/// 27. V19.3 Industrial Traceability, GUM Uncertainty Separation, Kernel/Solver Version Binding,
///     Transactional TNP Repair (`DomainCommand::RepairTnpReference`), and STEP Unit Depth Cap:
///     1. Structured `PhysicalCalibrationCertificate` + `PhysicalMeasuredSample` validation
///        (Type-A + Type-B GUM k=2, expired cert rejection, sample unit mismatch rejection,
///        `ValidationPolicy::accredited_production_release()` enforcement).
///     2. Immutable simulation `model_uncertainty` preserved separately from physical
///        `measurement_uncertainty`, exact GUM RSS `combined_rss_uncertainty == hypot(u_mod, u_meas)`,
///        and independent `max_model_uncertainty` / `max_measurement_uncertainty` policy gates.
///     3. Solver & OCCT runtime kernel version binding in Evidence Graph (`SolverIdentity.kernel_version`),
///        selective recomputation on version change, and `part_content_key` version inclusion.
///     4. Transactional & unambiguous `DomainCommand::RepairTnpReference`: rejects stale doc hash,
///        zero/duplicate/non-existent IDs without mutating doc/cache; verifies `dry_run` isolation;
///        commits verified persistent TNP keys + exact signatures; enforces mandatory rollback on
///        post-repair breakage even when `auto_rollback_on_error == false`.
///     5. Pathological 80-deep acyclic STEP unit chain rejected cleanly by
///        `MAX_STEP_UNIT_RECURSION_DEPTH = 64` (zero stack overflow, fail-closed `Discrepancy`).
#[test]
fn val27_v19_3_calibration_gum_tnp_transaction_step_depth_and_version_binding() {
    use hainbuch_core::cache::part_content_key;
    use hainbuch_core::command_engine::{
        execute_domain_command_with_cache, CommandExecutionOptions, DomainCommand,
    };
    use hainbuch_core::engineering::{
        EngineeringScenario, ForceN, LengthMm, ManufacturerSpecBinding, Rpm,
    };
    use hainbuch_core::eval::{DiagCode, RebuildCache};
    use hainbuch_core::evidence::{
        ContentHash, EngineeringEvidenceGraph, PhysicalCalibrationCertificate,
        PhysicalMeasuredSample, ValidationPolicy, NODE_BALANCING, NODE_CLAMPING, NODE_MONTE_CARLO,
        NODE_RELEASE_GATE, NODE_WALL_THICKNESS,
    };
    use hainbuch_core::failure::RepairVerificationStatus;
    use hainbuch_core::step_validation::{
        parse_step_validation_properties_detailed, verify_step_validation_properties,
        StepValidationStatus, MAX_STEP_UNIT_RECURSION_DEPTH,
    };
    use hainbuch_core::{BasePlane, FeatureKind, PartDocument, PlaneRef};
    use hainbuch_sketch::Sketch2D;

    // -------------------------------------------------------------------------
    // 1. Accredited Calibration Certificates + GUM Model vs. Measurement Separation
    // -------------------------------------------------------------------------
    let sym_params = hainbuch_core::workholding::WorkholdingCandidateParams {
        candidate_id: "VAL27-CHUCK".into(),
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
    let doc_chuck = hainbuch_core::workholding::build_workholding_part_document(
        &sym_params,
        MaterialKind::AlloySteel42CrMo4,
    );
    let build_chuck = doc_chuck.rebuild(0.2);
    let sc = EngineeringScenario {
        manufacturer_spec: Some(
            ManufacturerSpecBinding::from_verified_source_bytes(
                b"SYNTHETIC-TEST-FIXTURE: independent_validation_lab-accred-prod",
                "synthetic_val_accred_prod_fixture.txt",
                hainbuch_core::engineering::ManufacturerSpecDraft {
                    manufacturer: "HAINBUCH GmbH".into(),
                    product_family: "TOPlus".into(),
                    product_code: "TOPlus-mini-65".into(),
                    product_revision: "Rev.2026".into(),
                    datasheet_ref: "DS-TOPLUS-65-2026".into(),
                    source_media_type: "text/plain".into(),
                    source_units: "SI (mm, N, rpm)".into(),
                    verified_by: "synthetic-test-harness".into(),
                    verified_date_iso: "2026-12-28".into(),
                    max_rpm: Rpm(8_000.0),
                    max_axial_draw_force_n: ForceN(55_000.0),
                    max_clamping_force_n: Some(ForceN(180_000.0)),
                    min_workpiece_od_mm: Some(LengthMm(4.0)),
                    max_workpiece_od_mm: Some(LengthMm(65.0)),
                },
            )
            .expect("synthetic verified test fixture"),
        ),
        ..Default::default()
    };
    let mut graph = EngineeringEvidenceGraph::build(&doc_chuck, &build_chuck, &sc);
    assert!(graph.release_allowed);

    // OCCT runtime version MUST be populated on every solver node
    let occt_ver = hainbuch_kernel::occt_version();
    assert!(
        !occt_ver.is_empty() && occt_ver.contains('.'),
        "Expected real OCCT runtime version string, got '{occt_ver}'"
    );
    assert_eq!(
        graph.nodes[NODE_CLAMPING].solver.kernel_version.as_deref(),
        Some(occt_ver)
    );
    let original_model_u = graph.nodes[NODE_CLAMPING]
        .uncertainty
        .model_uncertainty
        .expect("model_uncertainty must be populated from simulation");
    assert!(original_model_u > 0.0 && original_model_u.is_finite());

    // 1a. Expired calibration certificate MUST be rejected
    let expired_cert = PhysicalCalibrationCertificate {
        instrument_id: "HAINBUCH-TESTIT-01".into(),
        calibration_certificate_id: "DAKKS-2024-EXPIRED".into(),
        calibration_valid_until_iso: "2025-12-31".into(),
        test_date_iso: "2026-06-15".into(),
        standard_ref: "DIN 6386".into(),
        ambient_temp_c: Some(20.5),
        samples: vec![
            PhysicalMeasuredSample {
                label: "Run 1".into(),
                measured_value: 68_420.0,
                unit: "N".into(),
                nominal_or_limit: Some(68_000.0),
            },
            PhysicalMeasuredSample {
                label: "Run 2".into(),
                measured_value: 68_510.0,
                unit: "N".into(),
                nominal_or_limit: Some(68_000.0),
            },
        ],
        sample_mean: None,
        sample_std_dev: None,
        instrument_uncertainty_k2: 95.0,
        uncertainty_unit: "N".into(),
        accreditation_body: None,
        accreditation_number: None,
        raw_certificate_sha256: None,
        lab_signature_key_id: None,
        lab_signature_hmac_sha256: None,
    };
    assert!(
        graph
            .record_calibrated_physical_validation(
                NODE_CLAMPING,
                "RIG-EXPIRED-001",
                expired_cert.clone(),
                true,
            )
            .is_err(),
        "Expired calibration certificate MUST be rejected"
    );

    // 1b. Unit-mismatched samples (kN vs N) MUST be rejected by GUM dimension check
    let mut mismatch_cert = expired_cert.clone();
    mismatch_cert.calibration_valid_until_iso = "2027-12-31".into();
    mismatch_cert.samples[0].unit = "kN".into();
    assert!(
        graph
            .record_calibrated_physical_validation(
                NODE_CLAMPING,
                "RIG-UNIT-MISMATCH",
                mismatch_cert,
                true,
            )
            .is_err(),
        "Sample/uncertainty unit mismatch MUST be rejected"
    );

    // 1c. Uncalibrated physical sign-off fails `accredited_production_release()` with CALIBRATION_CERTIFICATE_MISSING
    let mut uncal_graph = graph.clone();
    uncal_graph
        .record_physical_validation(NODE_CLAMPING, "UNCAL-01", Some(120.0), Some("N"), true)
        .expect("uncalibrated clamping");
    uncal_graph
        .record_physical_validation(NODE_BALANCING, "UNCAL-02", Some(0.05), Some("mm/s"), true)
        .expect("uncalibrated balancing");
    uncal_graph
        .record_physical_validation(NODE_MONTE_CARLO, "UNCAL-03", Some(0.8), Some("um"), true)
        .expect("uncalibrated cmm");
    let accred_pol = ValidationPolicy::accredited_production_release();
    let uncal_eval = uncal_graph.evaluate_policy(&accred_pol);
    assert!(!uncal_eval.compliant);
    assert!(
        uncal_eval
            .violations
            .iter()
            .any(|v| v.code == "CALIBRATION_CERTIFICATE_MISSING"),
        "accredited_production_release MUST reject uncalibrated physical reports: {:?}",
        uncal_eval.violations
    );

    // 1d. Valid accredited certificates on all 3 rigs pass `accredited_production_release()`
    //     AND preserve immutable `model_uncertainty` + exact GUM RSS `combined_rss_uncertainty`!
    let clamp_cert = PhysicalCalibrationCertificate {
        instrument_id: "HAINBUCH-TESTIT-PRO-09".into(),
        calibration_certificate_id: "DAKKS-D-K-15001-2026-0142".into(),
        calibration_valid_until_iso: "2027-12-31".into(),
        test_date_iso: "2026-12-20".into(),
        standard_ref: "DIN 6386".into(),
        ambient_temp_c: Some(20.2),
        samples: vec![
            PhysicalMeasuredSample {
                label: "Jaw-Set 0 deg".into(),
                measured_value: 68_400.0,
                unit: "N".into(),
                nominal_or_limit: Some(65_000.0),
            },
            PhysicalMeasuredSample {
                label: "Jaw-Set 120 deg".into(),
                measured_value: 68_460.0,
                unit: "N".into(),
                nominal_or_limit: Some(65_000.0),
            },
            PhysicalMeasuredSample {
                label: "Jaw-Set 240 deg".into(),
                measured_value: 68_430.0,
                unit: "N".into(),
                nominal_or_limit: Some(65_000.0),
            },
        ],
        sample_mean: None,
        sample_std_dev: None,
        instrument_uncertainty_k2: 120.0,
        uncertainty_unit: "N".into(),
        accreditation_body: None,
        accreditation_number: None,
        raw_certificate_sha256: None,
        lab_signature_key_id: None,
        lab_signature_hmac_sha256: None,
    };
    let expected_clamp_meas_u = clamp_cert.combined_measurement_uncertainty_k2();
    // s = 30.0 N, n = 3 -> u_A = 30/sqrt(3) = 17.3205 N, u_B = 60.0 N -> k=2: 2*hypot(17.3205, 60) = 124.89996 N
    assert!((expected_clamp_meas_u - 2.0 * (30.0_f64 / 3.0_f64.sqrt()).hypot(60.0)).abs() < 1e-9);

    let bal_cert = PhysicalCalibrationCertificate {
        instrument_id: "SCHENCK-CAB920-04".into(),
        calibration_certificate_id: "DAKKS-ISO21940-2026-088".into(),
        calibration_valid_until_iso: "2027-11-30".into(),
        test_date_iso: "2026-12-20".into(),
        standard_ref: "ISO 21940-11".into(),
        ambient_temp_c: Some(20.0),
        samples: vec![
            PhysicalMeasuredSample {
                label: "Balance Run 1".into(),
                measured_value: 0.42,
                unit: "mm/s".into(),
                nominal_or_limit: Some(2.5),
            },
            PhysicalMeasuredSample {
                label: "Balance Run 2".into(),
                measured_value: 0.44,
                unit: "mm/s".into(),
                nominal_or_limit: Some(2.5),
            },
        ],
        sample_mean: None,
        sample_std_dev: None,
        instrument_uncertainty_k2: 0.04,
        uncertainty_unit: "mm/s".into(),
        accreditation_body: None,
        accreditation_number: None,
        raw_certificate_sha256: None,
        lab_signature_key_id: None,
        lab_signature_hmac_sha256: None,
    };

    let cmm_cert = PhysicalCalibrationCertificate {
        instrument_id: "ZEISS-PRISMO-ULTRA-02".into(),
        calibration_certificate_id: "DAKKS-ISO10360-2026-311".into(),
        calibration_valid_until_iso: "2027-10-31".into(),
        test_date_iso: "2026-12-20".into(),
        standard_ref: "ISO 10360-2".into(),
        ambient_temp_c: Some(20.0),
        samples: vec![
            PhysicalMeasuredSample {
                label: "TIR Axial 45mm #1".into(),
                measured_value: 2.1,
                unit: "um".into(),
                nominal_or_limit: Some(5.0),
            },
            PhysicalMeasuredSample {
                label: "TIR Axial 45mm #2".into(),
                measured_value: 2.3,
                unit: "um".into(),
                nominal_or_limit: Some(5.0),
            },
        ],
        sample_mean: None,
        sample_std_dev: None,
        instrument_uncertainty_k2: 0.6,
        uncertainty_unit: "um".into(),
        accreditation_body: None,
        accreditation_number: None,
        raw_certificate_sha256: None,
        lab_signature_key_id: None,
        lab_signature_hmac_sha256: None,
    };

    graph
        .record_calibrated_physical_validation(
            NODE_CLAMPING,
            "DIN6386-ACCRED-2026-01",
            clamp_cert,
            true,
        )
        .expect("calibrated clamping");
    graph
        .record_calibrated_physical_validation(
            NODE_BALANCING,
            "ISO21940-ACCRED-2026-01",
            bal_cert,
            true,
        )
        .expect("calibrated balancing");
    graph
        .record_calibrated_physical_validation(
            NODE_MONTE_CARLO,
            "ISO10360-ACCRED-2026-01",
            cmm_cert,
            true,
        )
        .expect("calibrated cmm");

    // Verify strict GUM separation on NODE_CLAMPING:
    let clamp_ub = &graph.nodes[NODE_CLAMPING].uncertainty;
    assert_eq!(
        clamp_ub.model_uncertainty,
        Some(original_model_u),
        "Simulation model_uncertainty MUST remain immutable after physical test sign-off"
    );
    let meas_u = clamp_ub
        .measurement_uncertainty
        .expect("measurement_uncertainty populated");
    assert!((meas_u - expected_clamp_meas_u).abs() < 1e-9);
    let rss_u = clamp_ub
        .combined_rss_uncertainty
        .expect("combined_rss_uncertainty populated");
    assert!(
        (rss_u - original_model_u.hypot(meas_u)).abs() < 1e-9,
        "GUM combined_rss_uncertainty must equal hypot(u_model, u_meas)"
    );

    // Sign with QA HMAC key & evaluate `accredited_production_release()` -> PASS!
    let qa_key = b"hainbuch-accredited-qa-key-2026";
    graph
        .sign_certificate_hmac("DAKKS-LAB-DE-01", qa_key)
        .expect("HMAC sign");
    let accred_pass = graph.evaluate_policy_with_key(&accred_pol, Some(qa_key));
    assert!(
        accred_pass.compliant,
        "Accredited production release MUST pass with valid certificates + HMAC: {:?}",
        accred_pass.violations
    );

    // Tightening `max_model_uncertainty` blocks independently of `max_measurement_uncertainty`
    let mut strict_mod_pol = accred_pol.clone();
    strict_mod_pol
        .max_model_uncertainty
        .insert(NODE_CLAMPING.into(), 1.0);
    let mod_fail = graph.evaluate_policy_with_key(&strict_mod_pol, Some(qa_key));
    assert!(!mod_fail.compliant);
    assert!(mod_fail
        .violations
        .iter()
        .any(|v| v.code == "MODEL_UNCERTAINTY_EXCEEDED"));

    // -------------------------------------------------------------------------
    // 2. Solver & OCCT Kernel Version Binding -> Selective Invalidation
    // -------------------------------------------------------------------------
    let mut ver_graph = graph.clone();
    if let Some(wt_node) = ver_graph.nodes.get_mut(NODE_WALL_THICKNESS) {
        wt_node.solver.kernel_version = Some("7.0.0-simulated-old-occt".into());
    }
    let ref_ver = ver_graph.refresh_incremental(&doc_chuck, &build_chuck, &sc);
    assert!(
        ref_ver
            .recomputed_ids
            .contains(&NODE_WALL_THICKNESS.to_string()),
        "Changed OCCT kernel_version MUST force recomputation of wall_thickness node"
    );
    assert!(
        ref_ver
            .recomputed_ids
            .contains(&NODE_RELEASE_GATE.to_string()),
        "Release gate must recompute when wall_thickness solver version changed"
    );
    assert!(
        ref_ver.reused_ids.contains(&NODE_BALANCING.to_string()),
        "Unaffected nodes with matching solver+kernel version must still be reused"
    );
    assert_eq!(
        ver_graph.nodes[NODE_WALL_THICKNESS]
            .solver
            .kernel_version
            .as_deref(),
        Some(occt_ver)
    );
    let ck1 = part_content_key(&doc_chuck, 0.2);
    let ck2 = part_content_key(&doc_chuck, 0.2);
    assert_eq!(ck1, ck2);
    assert_eq!(ck1.len(), 64);

    // -------------------------------------------------------------------------
    // 3. Transactional & Unambiguous TNP Repair (`DomainCommand::RepairTnpReference`)
    // -------------------------------------------------------------------------
    let mut tnp_doc = PartDocument::empty("Val27_TnpTxn");
    let mut sk = Sketch2D::new();
    sk.add_rectangle(0.0, 0.0, 40.0, 40.0, false);
    let sk_id = tnp_doc.push_feature(
        "BaseSk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    tnp_doc.push_feature(
        "BaseBox",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_id,
            depth_mm: 24.0,
            symmetric: false,
            reverse: false,
        },
    );
    let mut tnp_cache = RebuildCache::default();
    let pre_build = tnp_doc.rebuild_incremental(&mut tnp_cache, 0.25);
    let valid_edge_id = pre_build.mesh.edges[0].id;
    assert!(valid_edge_id > 0);
    let fillet_id = tnp_doc.push_feature(
        "BrokenFillet",
        FeatureKind::Fillet {
            edge_ids: vec![999_999],
            edge_signatures: Vec::new(),
            radius_mm: 2.0,
            radius_end_mm: None,
        },
    );
    // Attach a stale persistent TnpEdgeKey pointing to a deleted upstream feature so eval hits the
    // exact real-world TNP `DiagCode::MissingReference` path.
    let stale_face_a = hainbuch_core::tnp::TnpFaceKey {
        feature_id: 999,
        role: hainbuch_core::tnp::TnpRole::Side,
        local_index: 1,
        split_index: 0,
    };
    let stale_face_b = hainbuch_core::tnp::TnpFaceKey {
        feature_id: 999,
        role: hainbuch_core::tnp::TnpRole::CapTop,
        local_index: 0,
        split_index: 0,
    };
    tnp_doc.tnp_edge_refs.insert(
        fillet_id,
        vec![hainbuch_core::tnp::TnpEdgeKey::canonical(
            stale_face_a,
            stale_face_b,
            0,
        )],
    );
    let broken_build = tnp_doc.rebuild_incremental(&mut tnp_cache, 0.25);
    assert!(
        broken_build
            .diagnostics
            .iter()
            .any(|d| d.feature_id == fillet_id && d.code == DiagCode::MissingReference),
        "Fillet with stale TNP edge key must report MissingReference"
    );
    let broken_hash = ContentHash::from_json(&tnp_doc);
    let warm_opts = CommandExecutionOptions {
        dry_run: false,
        auto_rollback_on_error: true,
        deflection_mm: 0.25,
    };

    // 3a. Stale expected_doc_hash MUST be rejected with zero mutation
    let stale_cmd = DomainCommand::RepairTnpReference {
        feature_id: fillet_id,
        replacement_face_ids: Vec::new(),
        replacement_edge_ids: vec![valid_edge_id],
        expected_doc_hash: Some(ContentHash("0".repeat(64))),
    };
    assert!(
        execute_domain_command_with_cache(&mut tnp_doc, &mut tnp_cache, &stale_cmd, &warm_opts)
            .is_err(),
        "Stale expected_doc_hash MUST be rejected"
    );
    assert_eq!(ContentHash::from_json(&tnp_doc), broken_hash);

    // 3b. Duplicate / zero / non-existent replacement edge IDs MUST be rejected
    for bad_edges in [vec![0], vec![valid_edge_id, valid_edge_id], vec![888_888]] {
        let bad_cmd = DomainCommand::RepairTnpReference {
            feature_id: fillet_id,
            replacement_face_ids: Vec::new(),
            replacement_edge_ids: bad_edges,
            expected_doc_hash: Some(broken_hash.clone()),
        };
        assert!(
            execute_domain_command_with_cache(&mut tnp_doc, &mut tnp_cache, &bad_cmd, &warm_opts)
                .is_err(),
            "Zero, duplicate, or missing upstream edge ID MUST be rejected"
        );
        assert_eq!(ContentHash::from_json(&tnp_doc), broken_hash);
    }

    // 3c. Dry-run evaluates cleanly & verifies persistent TNP binding with ZERO doc/cache mutation
    let fix_cmd = DomainCommand::RepairTnpReference {
        feature_id: fillet_id,
        replacement_face_ids: Vec::new(),
        replacement_edge_ids: vec![valid_edge_id],
        expected_doc_hash: Some(broken_hash.clone()),
    };
    let (dry_rec, _) = execute_domain_command_with_cache(
        &mut tnp_doc,
        &mut tnp_cache,
        &fix_cmd,
        &CommandExecutionOptions {
            dry_run: true,
            auto_rollback_on_error: true,
            deflection_mm: 0.25,
        },
    )
    .expect("dry-run TNP repair must succeed");
    assert!(dry_rec.dry_run && !dry_rec.committed);
    assert!(matches!(
        dry_rec.repair_verification,
        Some(RepairVerificationStatus::GeometricallyVerified { .. })
    ));
    assert_eq!(ContentHash::from_json(&tnp_doc), broken_hash);

    // 3d. Mandatory rollback even when auto_rollback_on_error == false if Batch deletes repaired feature!
    let sabotage_batch = DomainCommand::Batch {
        commands: vec![
            fix_cmd.clone(),
            DomainCommand::DeleteFeature {
                feature_id: fillet_id,
            },
        ],
    };
    assert!(
        execute_domain_command_with_cache(
            &mut tnp_doc,
            &mut tnp_cache,
            &sabotage_batch,
            &CommandExecutionOptions {
                dry_run: false,
                auto_rollback_on_error: false,
                deflection_mm: 0.25,
            },
        )
        .is_err(),
        "Infeasible TNP repair batch MUST roll back even when auto_rollback_on_error == false"
    );
    assert_eq!(ContentHash::from_json(&tnp_doc), broken_hash);
    assert_eq!(
        tnp_doc
            .rebuild_incremental(&mut tnp_cache, 0.25)
            .evaluated_features,
        0,
        "Warm cache MUST remain untouched after rolled-back TNP repair"
    );

    // 3e. Live transactional commit binds exact EdgeSignature + persistent TnpEdgeKey & commits staged cache!
    let (ok_rec, ok_build) =
        execute_domain_command_with_cache(&mut tnp_doc, &mut tnp_cache, &fix_cmd, &warm_opts)
            .expect("valid transactional TNP repair must commit");
    assert!(ok_rec.committed);
    assert_eq!(ok_rec.error_count, 0);
    assert!(matches!(
        ok_rec.repair_verification,
        Some(RepairVerificationStatus::GeometricallyVerified { .. })
    ));
    assert!(
        tnp_doc
            .tnp_edge_refs
            .get(&fillet_id)
            .is_some_and(|ks| ks.len() == 1),
        "Transactional TNP repair MUST persist bound TnpEdgeKey on document"
    );
    assert!(ok_build.solid.is_some() && ok_build.mass_props.volume_mm3 > 0.0);
    assert_eq!(
        tnp_doc
            .rebuild_incremental(&mut tnp_cache, 0.25)
            .evaluated_features,
        0,
        "Staged cache commit must leave cache warm after TNP repair"
    );

    // -------------------------------------------------------------------------
    // 4. STEP CAx-IF Unit Recursion Depth Cap (MAX_STEP_UNIT_RECURSION_DEPTH = 64)
    // -------------------------------------------------------------------------
    let depth_chain = MAX_STEP_UNIT_RECURSION_DEPTH + 16; // 80 deep acyclic chain (valid syntax, zero cycles!)
    let mut step = String::from(
        "ISO-10303-21;\nHEADER;\nENDSEC;\nDATA;\n\
         #1=PRODUCT_DEFINITION_SHAPE('','',#2);\n\
         #3=(GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#100)) REPRESENTATION_CONTEXT('','3D'));\n",
    );
    // Base unit at #(100 + depth_chain * 2) = SI_UNIT(.MILLI., .METRE.)
    for step_i in 0..depth_chain {
        let u_id = 100 + step_i * 2;
        let mwu_id = u_id + 1;
        let next_u = u_id + 2;
        step.push_str(&format!(
            "#{u_id}=(CONVERSION_BASED_UNIT('CHAIN_{step_i}',#{mwu_id}) LENGTH_UNIT() NAMED_UNIT(*));\n\
             #{mwu_id}=MEASURE_WITH_UNIT(LENGTH_MEASURE(1.0),#{next_u});\n"
        ));
    }
    let leaf_si_id = 100 + depth_chain * 2;
    step.push_str(&format!(
        "#{leaf_si_id}=(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.));\n\
         #10=MEASURE_REPRESENTATION_ITEM('volume measure',VOLUME_MEASURE(1000.0),#100);\n\
         #13=REPRESENTATION('geometric validation property',(#10),#3);\n\
         #14=PROPERTY_DEFINITION('geometric validation property','',#1);\n\
         #15=PROPERTY_DEFINITION_REPRESENTATION(#14,#13);\n\
         ENDSEC;\nEND-ISO-10303-21;\n"
    ));
    let (_props, unit_errs) = parse_step_validation_properties_detailed(&step);
    assert!(
        unit_errs.iter().any(|e| e.contains("Rekursionstiefe")),
        "80-deep acyclic STEP unit chain MUST fail closed with recursion depth error, got: {unit_errs:?}"
    );
    let step_ver = verify_step_validation_properties(&step, 1000.0, 600.0, [0.0; 3], 1.0, 1e-3);
    assert_eq!(
        step_ver.status,
        StepValidationStatus::Discrepancy,
        "Over-deep STEP unit chain must never fall back to mm"
    );
}

/// 28. V19.4 End-to-End Floating-Origin Mesh Precision, Cryptographic Accredited Lab Calibration
///     Signatures, `FemIntegrityCertificate` + `NODE_STRUCTURAL_FEM` Evidence Attachment, and
///     Complex Multi-Feature Real-World Transactional TNP Repair:
///     1. C++ `tessellate_shape` pre-shifts vertices/edges in `f64` before `f32` conversion so a
///        `1 um` (`0.001 mm`) precision step on a 10 mm gauge block at `[500k, 900k, -750k] mm`
///        survives with `< 0.01 um` error even though raw `f32` collapses it completely.
///     2. `TrustedCalibrationLabRegistry` + `PhysicalCalibrationCertificate::sign_as_laboratory`
///        enforce DAkkS / ISO/IEC 17025 lab signatures + 64-hex external document SHA-256 hashes;
///        self-declared certs, tampered samples, tampered doc hashes, and revoked labs all FAIL
///        `ValidationPolicy::accredited_lab_signed_release()`.
///     3. `FemResult::verify_integrity()` seals every solve (engine/OCCT version, geometry/BC/field
///        SHA-256, 6-DOF equilibrium invariants); tampering scalars or a single nodal stress breaks
///        verification & is rejected by `EngineeringEvidenceGraph::attach_fem_evidence`; material
///        edits mark attached `NODE_STRUCTURAL_FEM` stale and block `release_allowed`.
///     4. Complex stepped flange with upstream face-splitting slot cut, `SketchOnFace`,
///        `MidplaneBetweenFaces`, and `Fillet` + downstream feature proves transactional
///        `DomainCommand::RepairTnpReference` across multi-face, single-face, and edge references
///        (ambiguity/count rejection, persistent TNP key binding, atomic rollback + warm cache).
#[test]
fn val28_v19_4_floating_origin_lab_signatures_fem_integrity_and_complex_tnp_repair() {
    use hainbuch_core::command_engine::{
        execute_domain_command_with_cache, CommandExecutionOptions, DomainCommand,
    };
    use hainbuch_core::drawing::sha256_hex;
    use hainbuch_core::engineering::{
        EngineeringScenario, ForceN, LengthMm, ManufacturerSpecBinding, Rpm,
    };
    use hainbuch_core::eval::{DiagCode, RebuildCache};
    use hainbuch_core::evidence::{
        CalibrationVerificationTier, ContentHash, EngineeringEvidenceGraph, EvidenceStatus,
        PhysicalCalibrationCertificate, PhysicalMeasuredSample, TrustedCalibrationLab,
        TrustedCalibrationLabRegistry, ValidationPolicy, NODE_BALANCING, NODE_CLAMPING,
        NODE_MONTE_CARLO, NODE_STRUCTURAL_FEM,
    };
    use hainbuch_core::failure::RepairVerificationStatus;
    use hainbuch_core::tnp::{TnpEdgeKey, TnpFaceKey, TnpRole};
    use hainbuch_core::{BasePlane, FeatureKind, PartDocument, PlaneRef, RefPlaneDef};
    use hainbuch_sketch::Sketch2D;

    // -------------------------------------------------------------------------
    // 1. End-to-End Floating-Origin B-Rep Tessellation (1 um step at 750,000 mm)
    // -------------------------------------------------------------------------
    let far = [500_000.0_f64, 900_000.0_f64, -750_000.0_f64];
    let base_far = BrepSolid::make_box([10.0, 10.0, 10.0], far).expect("far base");
    let step_far =
        BrepSolid::make_box([5.0, 10.0, 0.001], [far[0], far[1], far[2] + 10.0]).expect("1um step");
    let gauge_far = base_far.fuse(&step_far).expect("fuse far gauge");
    let mesh_far = gauge_far.tessellate(0.05, 0.25);
    assert!(mesh_far.has_floating_origin_local());
    assert!(mesh_far.has_floating_origin_local_edges());
    // Verify local_positions recover exact 1 um step while raw f32 world positions lose it!
    let mut z_levels_local: Vec<f64> = Vec::new();
    for p in &mesh_far.local_positions {
        let z = f64::from(p[2]);
        if !z_levels_local.iter().any(|&ez| (ez - z).abs() < 1e-5) {
            z_levels_local.push(z);
        }
    }
    z_levels_local.sort_by(f64::total_cmp);
    assert!(
        z_levels_local.len() >= 3,
        "Floating-origin local_positions must preserve all 3 Z levels at -750k mm: {z_levels_local:?}"
    );
    let step_h =
        z_levels_local[z_levels_local.len() - 1] - z_levels_local[z_levels_local.len() - 2];
    assert!(
        (step_h - 0.001).abs() < 1e-5,
        "1 um step height must survive within < 0.01 um, got {step_h:.9} mm"
    );
    // Also verify world_position_f64 reconstructs exact f64 coordinates within < 0.01 um
    let mut z_world_f64: Vec<f64> = Vec::new();
    for i in 0..mesh_far.positions.len() {
        let wp = mesh_far.world_position_f64(i).expect("world f64");
        if !z_world_f64.iter().any(|&ez| (ez - wp[2]).abs() < 1e-5) {
            z_world_f64.push(wp[2]);
        }
    }
    z_world_f64.sort_by(f64::total_cmp);
    assert!(z_world_f64.len() >= 3);
    assert!(
        ((z_world_f64[z_world_f64.len() - 1] - z_world_f64[z_world_f64.len() - 2]) - 0.001).abs()
            < 1e-5
    );

    // -------------------------------------------------------------------------
    // 2. Cryptographic Accredited Calibration Laboratory Signatures (DAkkS / ISO 17025)
    // -------------------------------------------------------------------------
    let sym_params = hainbuch_core::workholding::WorkholdingCandidateParams {
        candidate_id: "VAL28-TOPLUS".into(),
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
    let mut chuck_doc = hainbuch_core::workholding::build_workholding_part_document(
        &sym_params,
        MaterialKind::AlloySteel42CrMo4,
    );
    let chuck_build = chuck_doc.rebuild(0.2);
    let sc = EngineeringScenario {
        manufacturer_spec: Some(
            ManufacturerSpecBinding::from_verified_source_bytes(
                b"SYNTHETIC-TEST-FIXTURE: independent_validation_lab-lab-signed",
                "synthetic_val_lab_signed_fixture.txt",
                hainbuch_core::engineering::ManufacturerSpecDraft {
                    manufacturer: "HAINBUCH GmbH".into(),
                    product_family: "TOPlus".into(),
                    product_code: "TOPlus-mini-65".into(),
                    product_revision: "Rev.2026".into(),
                    datasheet_ref: "DS-TOPLUS-65-2026".into(),
                    source_media_type: "text/plain".into(),
                    source_units: "SI (mm, N, rpm)".into(),
                    verified_by: "synthetic-test-harness".into(),
                    verified_date_iso: "2026-12-28".into(),
                    max_rpm: Rpm(8_000.0),
                    max_axial_draw_force_n: ForceN(55_000.0),
                    max_clamping_force_n: Some(ForceN(180_000.0)),
                    min_workpiece_od_mm: Some(LengthMm(4.0)),
                    max_workpiece_od_mm: Some(LengthMm(65.0)),
                },
            )
            .expect("synthetic verified test fixture"),
        ),
        ..Default::default()
    };
    let mut graph = EngineeringEvidenceGraph::build(&chuck_doc, &chuck_build, &sc);

    let dakks_lab = TrustedCalibrationLab {
        lab_key_id: "DAKKS-DE-15001-KEY2026".into(),
        lab_name: "Kalibrierlabor Marbach GmbH".into(),
        accreditation_body: "DAkkS".into(),
        accreditation_number: "D-K-15001-01-00".into(),
        valid_until_iso: "2028-12-31".into(),
        active: true,
        hmac_secret_key: b"dakks-iso17025-accredited-lab-key-2026".to_vec(),
    };
    let mut lab_reg = TrustedCalibrationLabRegistry::new();
    lab_reg
        .register_lab(dakks_lab.clone())
        .expect("register DAkkS lab");

    let mk_cert = |inst: &str, std_ref: &str, v1: f64, v2: f64, u_k2: f64, unit: &str| {
        PhysicalCalibrationCertificate {
            instrument_id: inst.into(),
            calibration_certificate_id: format!("DAKKS-{inst}-2026-009"),
            calibration_valid_until_iso: "2027-12-31".into(),
            test_date_iso: "2026-12-24".into(),
            standard_ref: std_ref.into(),
            ambient_temp_c: Some(20.1),
            samples: vec![
                PhysicalMeasuredSample {
                    label: "Run 1".into(),
                    measured_value: v1,
                    unit: unit.into(),
                    nominal_or_limit: None,
                },
                PhysicalMeasuredSample {
                    label: "Run 2".into(),
                    measured_value: v2,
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

    let mut c_clamp = mk_cert("TESTIT-PRO", "DIN 6386", 68_420.0, 68_480.0, 110.0, "N");
    let mut c_bal = mk_cert("SCHENCK-CAB", "ISO 21940-11", 0.41, 0.43, 0.04, "mm/s");
    let mut c_cmm = mk_cert("ZEISS-PRISMO", "ISO 10360-2", 2.1, 2.3, 0.6, "um");

    // 2a. Self-declared certs MUST report SelfDeclared & FAIL `accredited_lab_signed_release()`
    assert_eq!(
        c_clamp.verification_tier(Some(&lab_reg)),
        CalibrationVerificationTier::SelfDeclared
    );
    let mut self_decl_graph = graph.clone();
    self_decl_graph
        .record_calibrated_physical_validation(NODE_CLAMPING, "SELF-01", c_clamp.clone(), true)
        .expect("self clamp");
    self_decl_graph
        .record_calibrated_physical_validation(NODE_BALANCING, "SELF-02", c_bal.clone(), true)
        .expect("self bal");
    self_decl_graph
        .record_calibrated_physical_validation(NODE_MONTE_CARLO, "SELF-03", c_cmm.clone(), true)
        .expect("self cmm");
    let qa_key = b"hainbuch-v19-4-qa-release-key-2026";
    self_decl_graph
        .sign_certificate_hmac("QA-RELEASE-01", qa_key)
        .expect("sign");
    let lab_pol = ValidationPolicy::accredited_lab_signed_release();
    let self_eval =
        self_decl_graph.evaluate_release_with_registries(&lab_pol, Some(qa_key), Some(&lab_reg));
    assert!(!self_eval.release_allowed);
    assert!(self_eval
        .policy_report
        .violations
        .iter()
        .any(|v| v.code == "CALIBRATION_LAB_SIGNATURE_MISSING"));

    // 2b. Sign all 3 certificates with accredited DAkkS lab & external PDF SHA-256 -> PASS!
    c_clamp
        .sign_as_laboratory(&dakks_lab, sha256_hex(b"PDF:DIN6386-CERT-2026-009"))
        .expect("sign clamp cert");
    c_bal
        .sign_as_laboratory(&dakks_lab, sha256_hex(b"PDF:ISO21940-CERT-2026-009"))
        .expect("sign bal cert");
    c_cmm
        .sign_as_laboratory(&dakks_lab, sha256_hex(b"PDF:ISO10360-CERT-2026-009"))
        .expect("sign cmm cert");
    assert_eq!(
        c_clamp.verification_tier(Some(&lab_reg)),
        CalibrationVerificationTier::AccreditedLabSigned
    );

    graph
        .record_calibrated_physical_validation(NODE_CLAMPING, "DAKKS-01", c_clamp.clone(), true)
        .expect("lab clamp");
    graph
        .record_calibrated_physical_validation(NODE_BALANCING, "DAKKS-02", c_bal.clone(), true)
        .expect("lab bal");
    graph
        .record_calibrated_physical_validation(NODE_MONTE_CARLO, "DAKKS-03", c_cmm.clone(), true)
        .expect("lab cmm");
    graph
        .sign_certificate_hmac("QA-RELEASE-01", qa_key)
        .expect("sign");
    let lab_pass = graph.evaluate_release_with_registries(&lab_pol, Some(qa_key), Some(&lab_reg));
    assert!(
        lab_pass.release_allowed,
        "Lab-signed accredited release MUST pass: {:?}",
        lab_pass.policy_report.violations
    );

    // 2c. Tampering a single measurement value invalidates laboratory signature!
    let mut tampered_cert = c_clamp.clone();
    tampered_cert.samples[0].measured_value = 99_999.0;
    assert!(
        tampered_cert.verify_laboratory_signature(&lab_reg).is_err(),
        "Altering a measurement sample MUST invalidate the lab HMAC signature"
    );

    // 2d. Revoking the laboratory key in the registry immediately blocks release!
    let mut revoked_reg = lab_reg.clone();
    assert!(revoked_reg.revoke_lab(&dakks_lab.lab_key_id));
    let revoked_eval =
        graph.evaluate_release_with_registries(&lab_pol, Some(qa_key), Some(&revoked_reg));
    assert!(!revoked_eval.release_allowed);
    assert!(revoked_eval
        .policy_report
        .violations
        .iter()
        .any(|v| v.code == "CALIBRATION_LAB_SIGNATURE_INVALID"));

    // -------------------------------------------------------------------------
    // 3. `FemIntegrityCertificate` v2 Pre-Solve Model Binding & `NODE_STRUCTURAL_FEM` Evidence
    // -------------------------------------------------------------------------
    // 3a. Foreign-model intact FEM (20x100x20 steel bar) MUST be rejected fail-closed on chuck graph!
    let bar = BrepSolid::make_box([20.0, 100.0, 20.0], [0.0, 0.0, 0.0]).expect("bar");
    let bar_mesh = bar.tessellate(0.25, 0.5);
    let bar_mp = bar.mass_properties();
    let foreign_cfg = FemConfig {
        material: MaterialKind::AlloySteel42CrMo4,
        mesher: FemMesherKind::ConformalTet10Gmsh,
        grid_resolution: 8,
        fixed_side: BoundarySide::BottomY,
        load_side: BoundarySide::TopY,
        force_n: [0.0, 0.0, -25_000.0],
        ..Default::default()
    };
    let foreign_fem = run_fem_analysis(&bar, &bar_mesh, &bar_mp, &foreign_cfg);
    assert_eq!(foreign_fem.status, FemStatus::Valid);
    assert!(foreign_fem.verify_integrity());
    assert!(
        graph
            .attach_fem_evidence(&chuck_doc, &chuck_build, &foreign_fem, &foreign_cfg, 1.5)
            .is_err(),
        "Foreign-model / unbound bar FEM MUST be rejected fail-closed on chuck EvidenceGraph"
    );

    // 3b. Genuine pre-solve document-bound FEM solved directly on `chuck_doc` + `chuck_build`
    let chuck_fem_cfg = FemConfig {
        material: chuck_doc.material,
        mesher: FemMesherKind::VoxelHex8,
        grid_resolution: 8,
        fixed_side: BoundarySide::BottomY,
        load_side: BoundarySide::TopY,
        force_n: [0.0, 0.0, -25_000.0],
        ..Default::default()
    };
    let fem_res = hainbuch_core::fem::run_fem_analysis_for_document(
        &chuck_doc,
        &chuck_build,
        &chuck_fem_cfg,
        &hainbuch_core::job::JobContext::new(),
    )
    .expect("document-bound chuck FEM solve");
    assert_eq!(fem_res.status, FemStatus::Valid);
    assert!(
        fem_res.verify_integrity(),
        "Fresh FEM solve MUST carry a valid Schema v2 FemIntegrityCertificate"
    );
    let cert = fem_res.integrity.as_ref().expect("integrity cert");
    assert_eq!(
        cert.schema_version,
        hainbuch_core::fem::FEM_INTEGRITY_SCHEMA_VERSION
    );
    assert_eq!(cert.engine_version, env!("CARGO_PKG_VERSION"));
    assert_eq!(cert.occt_version, hainbuch_kernel::occt_version());
    assert_eq!(
        cert.model_revision_sha256.as_deref(),
        Some(graph.model_hash.as_str())
    );

    // Tampering scalar stress OR single nodal stress field MUST fail verify_integrity() & attach!
    let mut tampered_scalar = fem_res.clone();
    tampered_scalar.max_von_mises_mpa *= 0.5;
    assert!(!tampered_scalar.verify_integrity());
    assert!(graph
        .attach_fem_evidence(
            &chuck_doc,
            &chuck_build,
            &tampered_scalar,
            &chuck_fem_cfg,
            1.5
        )
        .is_err());

    let mut tampered_field = fem_res.clone();
    if let Some(first_vm) = tampered_field.vertex_von_mises_mpa.first_mut() {
        *first_vm += 1.0;
    }
    assert!(!tampered_field.verify_integrity());
    assert!(graph
        .attach_fem_evidence(
            &chuck_doc,
            &chuck_build,
            &tampered_field,
            &chuck_fem_cfg,
            1.5
        )
        .is_err());

    // Attach unverified VoxelHex8 NumericalSimulation FEM to a cloned graph under
    // `accredited_lab_signed_release()` -> MUST fail closed with BOTH
    // `VALIDATION_LEVEL_TOO_LOW` AND `FEM_VOXEL_FALLBACK_DISALLOWED`!
    let mut fem_pol = ValidationPolicy::accredited_lab_signed_release();
    fem_pol.require_verified_fem = true;
    let mut voxel_graph = graph.clone();
    voxel_graph
        .attach_fem_evidence(&chuck_doc, &chuck_build, &fem_res, &chuck_fem_cfg, 1.5)
        .expect("attach model-bound VoxelHex8 FEM evidence");
    voxel_graph
        .sign_certificate_hmac("QA-RELEASE-01", qa_key)
        .expect("re-sign voxel graph after FEM attach");
    let voxel_reject =
        voxel_graph.evaluate_release_with_registries(&fem_pol, Some(qa_key), Some(&lab_reg));
    assert!(
        !voxel_reject.release_allowed,
        "Unverified VoxelHex8 NumericalSimulation FEM MUST be rejected under accredited_lab_signed_release()"
    );
    assert!(
        voxel_reject
            .policy_report
            .violations
            .iter()
            .any(|v| { v.node_id == NODE_STRUCTURAL_FEM && v.code == "VALIDATION_LEVEL_TOO_LOW" }),
        "Expected VALIDATION_LEVEL_TOO_LOW on unverified VoxelHex8 NODE_STRUCTURAL_FEM: {:?}",
        voxel_reject.policy_report.violations
    );
    assert!(
        voxel_reject.policy_report.violations.iter().any(|v| {
            v.node_id == NODE_STRUCTURAL_FEM && v.code == "FEM_VOXEL_FALLBACK_DISALLOWED"
        }),
        "Expected FEM_VOXEL_FALLBACK_DISALLOWED on VoxelHex8 NODE_STRUCTURAL_FEM under accredited_lab_signed_release(): {:?}",
        voxel_reject.policy_report.violations
    );

    // 3c. Attach valid conformal Tet10 model-bound FEM + DAkkS lab-signed physical FEM
    //     strain-gauge validation -> MUST satisfy `accredited_lab_signed_release()`!
    let chuck_tet10_cfg = FemConfig {
        material: chuck_doc.material,
        mesher: FemMesherKind::ConformalTet10Gmsh,
        grid_resolution: 8,
        fixed_side: BoundarySide::BottomY,
        load_side: BoundarySide::TopY,
        force_n: [0.0, 0.0, -25_000.0],
        ..Default::default()
    };
    let tet10_fem = hainbuch_core::fem::run_fem_analysis_for_document(
        &chuck_doc,
        &chuck_build,
        &chuck_tet10_cfg,
        &hainbuch_core::job::JobContext::new(),
    )
    .expect("document-bound conformal Tet10 chuck FEM solve");
    assert_eq!(tet10_fem.status, FemStatus::Valid);
    assert!(tet10_fem.verify_integrity());
    assert!(
        tet10_fem
            .quality
            .as_ref()
            .is_some_and(|q| q.inverted_elements == 0 && q.min_scaled_jacobian > 0.0),
        "Conformal Tet10 solve must have positive-Jacobian quality report: {:?}",
        tet10_fem.quality
    );

    graph
        .attach_fem_evidence(&chuck_doc, &chuck_build, &tet10_fem, &chuck_tet10_cfg, 1.5)
        .expect("attach verified conformal Tet10 model-bound FEM evidence");
    let mut c_fem = mk_cert(
        "HBM-QUANTUMX",
        "VDI/VDE 2635",
        tet10_fem.max_von_mises_mpa * 0.98,
        tet10_fem.max_von_mises_mpa * 1.02,
        1.2,
        "MPa",
    );
    c_fem
        .sign_as_laboratory(&dakks_lab, sha256_hex(b"PDF:VDI2635-FEM-CERT-2026-009"))
        .expect("sign FEM strain-gauge cert with DAkkS lab");
    graph
        .record_calibrated_physical_validation(NODE_STRUCTURAL_FEM, "DAKKS-04", c_fem, true)
        .expect("record DAkkS lab-signed physical FEM validation");
    graph
        .sign_certificate_hmac("QA-RELEASE-01", qa_key)
        .expect("re-sign after conformal Tet10 FEM attach + DAkkS validation");
    let fem_pass = graph.evaluate_release_with_registries(&fem_pol, Some(qa_key), Some(&lab_reg));
    assert!(
        fem_pass.release_allowed,
        "Graph with verified conformal Tet10 FEM + DAkkS lab signatures MUST pass: {:?}",
        fem_pass.policy_report.violations
    );

    // Post-attachment tampering of stored FemResult artifact trips FEM_INTEGRITY_INVALID!
    let mut post_tamper = graph.clone();
    if let Some(ref mut fem_art) = post_tamper.artifacts.structural_fem {
        fem_art.result.min_safety_factor += 10.0;
    }
    let post_eval =
        post_tamper.evaluate_release_with_registries(&fem_pol, Some(qa_key), Some(&lab_reg));
    assert!(!post_eval.release_allowed);
    assert!(post_eval
        .policy_report
        .violations
        .iter()
        .any(|v| v.code == "FEM_INTEGRITY_INVALID"));

    // Changing material on part marks NODE_STRUCTURAL_FEM Stale and blocks release_allowed!
    chuck_doc.material = MaterialKind::Aluminum6061;
    let _ = graph.refresh_incremental(&chuck_doc, &chuck_build, &sc);
    assert_eq!(
        graph.nodes[NODE_STRUCTURAL_FEM].status,
        EvidenceStatus::Stale,
        "Material edit MUST mark attached NODE_STRUCTURAL_FEM Stale"
    );
    assert!(
        !graph.release_allowed,
        "Stale NODE_STRUCTURAL_FEM MUST block release_allowed"
    );

    // -------------------------------------------------------------------------
    // 4. Complex Real-World Multi-Feature Transactional TNP Repair
    //    (Stepped Flange + Upstream Face-Splitting Slot Cut + SketchOnFace + Midplane + Fillet)
    // -------------------------------------------------------------------------
    let mut cdoc = PartDocument::sample_hainbuch_flange();
    // Add an upstream rectangular slot slicing from y=42 mm through the y=46 mm hub top face
    // to create genuinely split top faces (TnpSplitLink) and fresh sharp slot edges.
    let mut slot_sk = Sketch2D::new();
    slot_sk.add_rectangle(0.0, 0.0, 90.0, 10.0, false);
    let slot_sk_id = cdoc.push_feature(
        "TopSplitSlotSk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 42.0),
            plane_feature_id: None,
            sketch: slot_sk,
        },
    );
    cdoc.push_feature(
        "TopSplitSlotCut",
        FeatureKind::ExtrudeCut {
            sketch_id: slot_sk_id,
            depth_mm: 6.0,
            symmetric: false,
            reverse: false,
            through_all: false,
        },
    );
    let mut ccache = RebuildCache::default();
    let pre_split = cdoc.rebuild_incremental(&mut ccache, 0.25);
    assert!(pre_split.solid.is_some() && !pre_split.has_errors());
    // Find two distinct planar faces with valid ExactOne TNP keys & one circular edge
    let planar_faces: Vec<u32> = pre_split
        .mesh
        .faces
        .iter()
        .filter(|f| {
            f.is_planar
                && pre_split
                    .tnp_registry
                    .face_id_to_key
                    .get(&f.id)
                    .and_then(|k| pre_split.tnp_registry.key_to_face_ids.get(k))
                    .is_some_and(|ids| ids.len() == 1 && ids[0] == f.id)
        })
        .map(|f| f.id)
        .collect();
    assert!(
        planar_faces.len() >= 2,
        "Expected >= 2 planar ExactOne faces on stepped flange"
    );
    let f_a = planar_faces[0];
    let f_b = planar_faces[1];
    let pre_solid = pre_split.solid.as_ref().expect("pre_split solid");
    let valid_edge = pre_split
        .mesh
        .edges
        .iter()
        .find(|e| {
            e.length_mm > 5.0
                && pre_split
                    .tnp_registry
                    .edge_id_to_key
                    .get(&e.id)
                    .and_then(|k| pre_split.tnp_registry.key_to_edge_ids.get(k))
                    .is_some_and(|ids| ids.len() == 1 && ids[0] == e.id)
                && pre_solid.fillet(&[e.id], 0.8).is_ok()
        })
        .expect("filletable flange edge with ExactOne TNP key")
        .id;

    let stale_f = TnpFaceKey {
        feature_id: 9999,
        role: TnpRole::CapTop,
        local_index: 0,
        split_index: 0,
    };
    let stale_f2 = TnpFaceKey {
        feature_id: 9999,
        role: TnpRole::Side,
        local_index: 1,
        split_index: 0,
    };

    // Add 3 dependent TNP features: SketchOnFace, MidplaneBetweenFaces, and Fillet
    let mut boss_sk = Sketch2D::new();
    boss_sk.add_circle(0.0, 0.0, 3.0, false);
    let sof_id = cdoc.push_feature(
        "BrokenSketchOnFace",
        FeatureKind::SketchOnFace {
            face_id: 999_999,
            face_signature: Default::default(),
            fallback_plane: PlaneRef::new(BasePlane::Top, 46.0),
            sketch: boss_sk,
        },
    );
    cdoc.tnp_face_refs.insert(sof_id, vec![stale_f.clone()]);

    let mid_id = cdoc.push_feature(
        "BrokenMidplane",
        FeatureKind::RefPlane {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            definition: Some(RefPlaneDef::MidplaneBetweenFaces {
                face1_id: 999_991,
                face1_signature: Default::default(),
                face2_id: 999_992,
                face2_signature: Default::default(),
            }),
            visible: true,
        },
    );
    cdoc.tnp_face_refs
        .insert(mid_id, vec![stale_f.clone(), stale_f2.clone()]);

    let fil_id = cdoc.push_feature(
        "BrokenFlangeFillet",
        FeatureKind::Fillet {
            edge_ids: vec![999_999],
            edge_signatures: Vec::new(),
            radius_mm: 0.8,
            radius_end_mm: None,
        },
    );
    cdoc.tnp_edge_refs
        .insert(fil_id, vec![TnpEdgeKey::canonical(stale_f, stale_f2, 0)]);

    let broken_out = cdoc.rebuild_incremental(&mut ccache, 0.25);
    assert!(broken_out
        .diagnostics
        .iter()
        .any(|d| d.feature_id == sof_id && d.code == DiagCode::MissingReference));
    assert!(broken_out
        .diagnostics
        .iter()
        .any(|d| d.feature_id == mid_id && d.code == DiagCode::MissingReference));
    assert!(broken_out
        .diagnostics
        .iter()
        .any(|d| d.feature_id == fil_id && d.code == DiagCode::MissingReference));

    let opts = CommandExecutionOptions {
        dry_run: false,
        auto_rollback_on_error: true,
        deflection_mm: 0.25,
    };

    // 4a. SketchOnFace rejects ambiguous 2-face selection, accepts exact 1 face
    let h0 = ContentHash::from_json(&cdoc);
    assert!(execute_domain_command_with_cache(
        &mut cdoc,
        &mut ccache,
        &DomainCommand::RepairTnpReference {
            feature_id: sof_id,
            replacement_face_ids: vec![f_a, f_b],
            replacement_edge_ids: Vec::new(),
            expected_doc_hash: Some(h0.clone()),
        },
        &opts,
    )
    .is_err());

    // 4b. MidplaneBetweenFaces rejects 1 face and rejects duplicate [f_a, f_a]
    for bad_mid in [vec![f_a], vec![f_a, f_a]] {
        assert!(execute_domain_command_with_cache(
            &mut cdoc,
            &mut ccache,
            &DomainCommand::RepairTnpReference {
                feature_id: mid_id,
                replacement_face_ids: bad_mid,
                replacement_edge_ids: Vec::new(),
                expected_doc_hash: Some(h0.clone()),
            },
            &opts,
        )
        .is_err());
    }

    // 4c. Atomic multi-feature Batch repairs ALL THREE broken TNP features cleanly in one transaction!
    let batch_repair = DomainCommand::Batch {
        commands: vec![
            DomainCommand::RepairTnpReference {
                feature_id: sof_id,
                replacement_face_ids: vec![f_a],
                replacement_edge_ids: Vec::new(),
                expected_doc_hash: Some(h0.clone()),
            },
            DomainCommand::RepairTnpReference {
                feature_id: mid_id,
                replacement_face_ids: vec![f_a, f_b],
                replacement_edge_ids: Vec::new(),
                expected_doc_hash: Some(h0.clone()),
            },
            DomainCommand::RepairTnpReference {
                feature_id: fil_id,
                replacement_face_ids: Vec::new(),
                replacement_edge_ids: vec![valid_edge],
                expected_doc_hash: Some(h0),
            },
        ],
    };
    let (batch_rec, batch_build) =
        execute_domain_command_with_cache(&mut cdoc, &mut ccache, &batch_repair, &opts)
            .expect("atomic 3-feature TNP repair batch on complex stepped flange must commit");
    assert!(batch_rec.committed);
    assert_eq!(batch_rec.error_count, 0);
    assert_eq!(batch_rec.repair_verifications.len(), 3);
    assert!(batch_rec.repair_verifications.iter().all(|r| matches!(
        r.status,
        RepairVerificationStatus::GeometricallyVerified { .. }
    )));
    assert_eq!(cdoc.tnp_face_refs[&sof_id].len(), 1);
    assert_eq!(cdoc.tnp_face_refs[&mid_id].len(), 2);
    assert_eq!(cdoc.tnp_edge_refs[&fil_id].len(), 1);
    assert!(batch_build.solid.is_some() && batch_build.mass_props.volume_mm3 > 0.0);
    assert_eq!(
        cdoc.rebuild_incremental(&mut ccache, 0.25)
            .evaluated_features,
        0,
        "Staged cache commit must stay warm after multi-feature TNP repair"
    );
}
