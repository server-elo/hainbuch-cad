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
    compute_balancing_report, inspect_brep_metrology_adaptive, inspect_cmm_point_cloud,
    BalancingAxis, Iso14253Zone, Iso1940Grade, MetrologyStatus,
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
        },
        GdtCallout {
            symbol: GdtSymbol::Runout,
            tolerance_mm: 0.020,
            datum: "A".into(),
            note: "Bohrung".into(),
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

    // Independent SO(3) rigid transformation recovery via Kabsch + Point-to-Plane ICP
    let angle = 12.0_f64.to_radians();
    let (ca, sa) = (angle.cos(), angle.sin());
    let shift = [0.85_f64, -0.50, 0.35];
    let step = (mesh.positions.len() / 48).max(1);
    let mut cmm_pts = Vec::new();
    for p in mesh.positions.iter().step_by(step).take(48) {
        let (x, y, z) = (f64::from(p[0]), f64::from(p[1]), f64::from(p[2]));
        cmm_pts.push([
            ca * x + sa * z + shift[0],
            y + shift[1],
            -sa * x + ca * z + shift[2],
        ]);
    }
    let cmm = inspect_cmm_point_cloud(&mesh, &cmm_pts, 0.15, true, 30);
    assert_eq!(cmm.status, MetrologyStatus::Pass);
    assert!(
        cmm.rms_deviation_um < 50.0,
        "SO(3) Kabsch/ICP recovery RMS too high: {:.2} um",
        cmm.rms_deviation_um
    );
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
