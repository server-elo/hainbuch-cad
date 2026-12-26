//! Solver identity helpers and per-discipline evidence computation nodes.

use super::*;

pub(super) fn wall_thickness_solver_identity() -> SolverIdentity {
    SolverIdentity::current(
        "hainbuch-core::wall_thickness::analyze_wall_thickness_with_brep",
        "2-stage 3D DDA ray-cast + OCCT BRepExtrema/SolidClassifier analytical ligament check",
    )
}

pub(super) fn balancing_solver_identity() -> SolverIdentity {
    SolverIdentity::current(
        "hainbuch-core::metrology::compute_balancing_report",
        "OCCT 3x3 inertia tensor + ISO 21940-11 2-plane static & couple balance",
    )
}

pub(super) fn rotordynamics_solver_identity() -> SolverIdentity {
    SolverIdentity::current(
        "hainbuch-core::rotordynamics::compute_campbell_diagram",
        "4-DOF gyroscopic rigid-rotor eigenvalue quadratic + bidirectional crossing search",
    )
}

pub(super) fn clamping_solver_identity() -> SolverIdentity {
    SolverIdentity::current(
        "hainbuch-core::clamping::analyze_clamping_system",
        "DIN 6386 wedge + centrifugal loss + Lamé thick-wall elasticity + operating envelope",
    )
}

pub(super) fn monte_carlo_solver_identity() -> SolverIdentity {
    SolverIdentity::current(
        "hainbuch-core::metrology::run_3d_tolerance_monte_carlo",
        "Deterministic PRNG 3D TIR vector stack-up + Wilson/one-sided 95% CI + ISO 22514-2 Cpk",
    )
}

pub(super) fn release_gate_solver_identity() -> SolverIdentity {
    SolverIdentity::current(
        "hainbuch-core::evidence::release_gate",
        "Strict worst-case verdict + certificate SHA-256 + policy validation",
    )
}

pub(super) fn compute_wall_thickness_evidence(
    build: &RebuildOutput,
    scenario: &EngineeringScenario,
    input_hash: &ContentHash,
    model_hash: &ContentHash,
) -> (
    EvidenceNodeRecord,
    Option<EngineeringEvidence<WallThicknessReport>>,
) {
    let deps = vec![
        EvidenceId::new(NODE_GEOMETRY),
        EvidenceId::new(NODE_REQUIREMENTS),
    ];
    let solver = wall_thickness_solver_identity();
    let assumptions = vec![ModelAssumption {
        id: "ASM-WT-COVERAGE".into(),
        description: "Globales PASS nur bei >=99% Stichproben-, >=80% Flaechenabdeckung und positivem Unsicherheits-Guard-Band.".into(),
        conservative: true,
    }];
    let Some(ref solid) = build.solid else {
        let rec = EvidenceNodeRecord {
            id: EvidenceId::new(NODE_WALL_THICKNESS),
            input_hash: input_hash.clone(),
            model_hash: model_hash.clone(),
            solver,
            dependencies: deps,
            uncertainty: UncertaintyBudget::from_model(
                None,
                "mm",
                2.0,
                vec!["Kein aktiver B-Rep-Koerper".into()],
            ),
            assumptions,
            validation: ValidationLevel::IndependentlyBenchmarked,
            status: EvidenceStatus::NotVerified,
            solver_verdict: VerificationVerdict::NotVerified,
            verdict: VerificationVerdict::NotVerified,
            key_metrics: BTreeMap::new(),
            physical_validation: None,
            physical_validation_history: Vec::new(),
            summary_de: "NOT_VERIFIED: Kein gueltiger B-Rep-Koerper vorhanden.".into(),
        };
        return (rec, None);
    };

    let wt = analyze_wall_thickness_with_brep(solid, &build.mesh, scenario.min_wall.0);
    let verdict = match wt.status {
        WallThicknessStatus::Pass => VerificationVerdict::Pass,
        WallThicknessStatus::Fail => VerificationVerdict::Fail,
        WallThicknessStatus::NotVerified => VerificationVerdict::NotVerified,
    };
    let status = verdict_to_status(verdict);
    let uncertainty = UncertaintyBudget::from_model(
        Some(wt.uncertainty_mm),
        "mm",
        2.0,
        vec![
            "Measured curved-face chordal sag".into(),
            "OCCT BRepExtrema cylinder-ligament cross-check".into(),
        ],
    );
    let metrics = BTreeMap::from([
        ("min_thickness_mm".into(), wt.min_thickness_mm),
        ("uncertainty_mm".into(), wt.uncertainty_mm),
        ("area_coverage_pct".into(), wt.area_coverage_pct),
        ("sampling_coverage_pct".into(), wt.sampling_coverage_pct),
    ]);
    let summary_de = wt.summary_de.clone();
    let rec = EvidenceNodeRecord {
        id: EvidenceId::new(NODE_WALL_THICKNESS),
        input_hash: input_hash.clone(),
        model_hash: model_hash.clone(),
        solver: solver.clone(),
        dependencies: deps.clone(),
        uncertainty: uncertainty.clone(),
        assumptions: assumptions.clone(),
        validation: ValidationLevel::IndependentlyBenchmarked,
        status,
        solver_verdict: verdict,
        verdict,
        key_metrics: metrics,
        physical_validation: None,
        physical_validation_history: Vec::new(),
        summary_de: summary_de.clone(),
    };
    let art = EngineeringEvidence {
        id: EvidenceId::new(NODE_WALL_THICKNESS),
        result: wt,
        input_hash: input_hash.clone(),
        model_hash: model_hash.clone(),
        solver,
        dependencies: deps,
        uncertainty,
        assumptions,
        validation: ValidationLevel::IndependentlyBenchmarked,
        status,
        verdict,
        summary_de,
    };
    (rec, Some(art))
}

pub(super) fn compute_balancing_evidence(
    doc: &PartDocument,
    build: &RebuildOutput,
    scenario: &EngineeringScenario,
    input_hash: &ContentHash,
    model_hash: &ContentHash,
) -> (
    EvidenceNodeRecord,
    Option<EngineeringEvidence<BalancingReport>>,
) {
    let deps = vec![
        EvidenceId::new(NODE_GEOMETRY),
        EvidenceId::new(NODE_MATERIAL),
        EvidenceId::new(NODE_KINEMATICS),
    ];
    let solver = balancing_solver_identity();
    let assumptions = vec![ModelAssumption {
        id: "ASM-BAL-RIGID".into(),
        description: "Starrer Rotor nach ISO 21940-11 bei homogener Werkstoffdichte.".into(),
        conservative: true,
    }];
    let Some(ref solid) = build.solid else {
        let rec = EvidenceNodeRecord {
            id: EvidenceId::new(NODE_BALANCING),
            input_hash: input_hash.clone(),
            model_hash: model_hash.clone(),
            solver,
            dependencies: deps,
            uncertainty: UncertaintyBudget::from_model(
                None,
                "mm/s",
                2.0,
                vec!["Kein aktiver B-Rep-Koerper".into()],
            ),
            assumptions,
            validation: ValidationLevel::IndependentlyBenchmarked,
            status: EvidenceStatus::NotVerified,
            solver_verdict: VerificationVerdict::NotVerified,
            verdict: VerificationVerdict::NotVerified,
            key_metrics: BTreeMap::new(),
            physical_validation: None,
            physical_validation_history: Vec::new(),
            summary_de: "NOT_VERIFIED: Kein gueltiger B-Rep-Koerper vorhanden.".into(),
        };
        return (rec, None);
    };

    let inertia = solid.inertia_tensor();
    let target_grade = Iso1940Grade::G2_5;
    let rep = compute_balancing_report(
        &build.mass_props,
        &inertia,
        doc.material.density_g_cm3(),
        scenario.spin_axis,
        [0.0, 0.0, 0.0],
        scenario.operating_rpm.0,
        target_grade,
        None,
    );
    let verdict = match rep.status {
        MetrologyStatus::Pass => VerificationVerdict::Pass,
        MetrologyStatus::Fail => VerificationVerdict::Fail,
        MetrologyStatus::NotVerified => VerificationVerdict::NotVerified,
    };
    let status = verdict_to_status(verdict);
    let g_unc_mm_s = (rep.numerical_uncertainty_um * 1e-3) * rep.omega_rad_s;
    let uncertainty = UncertaintyBudget::from_model(
        Some(g_unc_mm_s),
        "mm/s",
        2.0,
        vec!["OCCT volume/inertia integration numerical tolerance".into()],
    );
    let metrics = BTreeMap::from([
        ("mass_kg".into(), rep.mass_kg),
        ("dynamic_g_value_mm_s".into(), rep.dynamic_g_value_mm_s),
        ("g_limit_mm_s".into(), target_grade.max_mm_s()),
        (
            "numerical_uncertainty_um".into(),
            rep.numerical_uncertainty_um,
        ),
    ]);
    let summary_de = format!(
        "{:?}: G_dyn={:.3} mm/s (Grenze {:.2} mm/s, Masse {:.3} kg)",
        rep.status,
        rep.dynamic_g_value_mm_s,
        target_grade.max_mm_s(),
        rep.mass_kg
    );
    let rec = EvidenceNodeRecord {
        id: EvidenceId::new(NODE_BALANCING),
        input_hash: input_hash.clone(),
        model_hash: model_hash.clone(),
        solver: solver.clone(),
        dependencies: deps.clone(),
        uncertainty: uncertainty.clone(),
        assumptions: assumptions.clone(),
        validation: ValidationLevel::IndependentlyBenchmarked,
        status,
        solver_verdict: verdict,
        verdict,
        key_metrics: metrics,
        physical_validation: None,
        physical_validation_history: Vec::new(),
        summary_de: summary_de.clone(),
    };
    let art = EngineeringEvidence {
        id: EvidenceId::new(NODE_BALANCING),
        result: rep,
        input_hash: input_hash.clone(),
        model_hash: model_hash.clone(),
        solver,
        dependencies: deps,
        uncertainty,
        assumptions,
        validation: ValidationLevel::IndependentlyBenchmarked,
        status,
        verdict,
        summary_de,
    };
    (rec, Some(art))
}

pub(super) fn compute_rotordynamics_evidence(
    doc: &PartDocument,
    build: &RebuildOutput,
    scenario: &EngineeringScenario,
    input_hash: &ContentHash,
    model_hash: &ContentHash,
) -> (
    EvidenceNodeRecord,
    Option<EngineeringEvidence<CampbellReport>>,
) {
    let deps = vec![
        EvidenceId::new(NODE_GEOMETRY),
        EvidenceId::new(NODE_MATERIAL),
        EvidenceId::new(NODE_KINEMATICS),
    ];
    let solver = rotordynamics_solver_identity();
    let assumptions = vec![ModelAssumption {
        id: "ASM-ROTOR-4DOF".into(),
        description:
            "4-DOF-Kreiselmodell mit isotroper Lagersteifigkeit ohne innere Strukturdaempfung."
                .into(),
        conservative: false,
    }];
    let Some(ref solid) = build.solid else {
        let rec = EvidenceNodeRecord {
            id: EvidenceId::new(NODE_ROTORDYNAMICS),
            input_hash: input_hash.clone(),
            model_hash: model_hash.clone(),
            solver,
            dependencies: deps,
            uncertainty: UncertaintyBudget::from_model(
                None,
                "Hz",
                2.0,
                vec!["Kein aktiver B-Rep-Koerper".into()],
            ),
            assumptions,
            validation: ValidationLevel::IndependentlyBenchmarked,
            status: EvidenceStatus::NotVerified,
            solver_verdict: VerificationVerdict::NotVerified,
            verdict: VerificationVerdict::NotVerified,
            key_metrics: BTreeMap::new(),
            physical_validation: None,
            physical_validation_history: Vec::new(),
            summary_de: "NOT_VERIFIED: Kein gueltiger B-Rep-Koerper vorhanden.".into(),
        };
        return (rec, None);
    };

    let inertia = solid.inertia_tensor();
    let max_rpm = scenario
        .effective_manufacturer_max_rpm()
        .unwrap_or(scenario.operating_rpm.0 * 2.0)
        .max(scenario.operating_rpm.0 * 2.0);
    let camp_cfg = CampbellConfig {
        spin_axis: scenario.spin_axis,
        operating_rpm: scenario.operating_rpm.0,
        max_rpm,
        bearing_stiffness_n_mm: scenario.bearing_stiffness_n_mm,
        overhang_mm: scenario.overhang.0,
        ..Default::default()
    };
    let cb = compute_campbell_diagram(
        &build.mass_props,
        &inertia,
        doc.material.density_g_cm3(),
        &camp_cfg,
    );
    let verdict = match cb.status {
        CampbellStatus::Pass => VerificationVerdict::Pass,
        CampbellStatus::Fail => VerificationVerdict::Fail,
        CampbellStatus::NotVerified => VerificationVerdict::NotVerified,
    };
    let status = verdict_to_status(verdict);
    let uncertainty = UncertaintyBudget::from_model(
        Some(cb.operating_point.mode1_backward_hz * 0.05),
        "Hz",
        2.0,
        vec!["Bearing stiffness uncertainty (+/-10% k -> ~5% f_n)".into()],
    );
    let mut metrics = BTreeMap::from([
        ("rotor_mass_kg".into(), cb.rotor_mass_kg),
        ("mode1_bwd_hz".into(), cb.operating_point.mode1_backward_hz),
        ("mode1_fwd_hz".into(), cb.operating_point.mode1_forward_hz),
        (
            "verified_clearance_pct".into(),
            cb.verified_clearance_above_op_pct,
        ),
    ]);
    if let Some(m) = cb.separation_margin_pct {
        metrics.insert("separation_margin_pct".into(), m);
    }
    let summary_de = cb.summary_de.clone();
    let rec = EvidenceNodeRecord {
        id: EvidenceId::new(NODE_ROTORDYNAMICS),
        input_hash: input_hash.clone(),
        model_hash: model_hash.clone(),
        solver: solver.clone(),
        dependencies: deps.clone(),
        uncertainty: uncertainty.clone(),
        assumptions: assumptions.clone(),
        validation: ValidationLevel::IndependentlyBenchmarked,
        status,
        solver_verdict: verdict,
        verdict,
        key_metrics: metrics,
        physical_validation: None,
        physical_validation_history: Vec::new(),
        summary_de: summary_de.clone(),
    };
    let art = EngineeringEvidence {
        id: EvidenceId::new(NODE_ROTORDYNAMICS),
        result: cb,
        input_hash: input_hash.clone(),
        model_hash: model_hash.clone(),
        solver,
        dependencies: deps,
        uncertainty,
        assumptions,
        validation: ValidationLevel::IndependentlyBenchmarked,
        status,
        verdict,
        summary_de,
    };
    (rec, Some(art))
}

pub(super) fn compute_clamping_evidence(
    doc: &PartDocument,
    build: &RebuildOutput,
    scenario: &EngineeringScenario,
    input_hash: &ContentHash,
    model_hash: &ContentHash,
) -> (
    EvidenceNodeRecord,
    Option<EngineeringEvidence<ClampingAnalysisReport>>,
) {
    let deps = vec![
        EvidenceId::new(NODE_GEOMETRY),
        EvidenceId::new(NODE_MATERIAL),
        EvidenceId::new(NODE_THERMAL),
        EvidenceId::new(NODE_KINEMATICS),
        EvidenceId::new(NODE_CLAMPING_LOADS),
    ];
    let solver = clamping_solver_identity();
    let assumptions = vec![
        ModelAssumption {
            id: "ASM-CLAMP-FRIC".into(),
            description: format!(
                "Konservative Reibwert-Unsicherheit +/-{:.1}% im unteren Grenzsicherheitsfaktor beruecksichtigt.",
                scenario.friction_uncertainty_pct
            ),
            conservative: true,
        },
        ModelAssumption {
            id: "ASM-CLAMP-LAME".into(),
            description: "Achsensymmetrische ebene Lamé-Pressung am zylindrischen Werkstueck.".into(),
            conservative: false,
        },
    ];
    let eff_mfg_rpm = scenario.effective_manufacturer_max_rpm();
    // Infer actual chuck dimensions, segment mass & CG radius from the live part geometry
    // (matching `evaluate_coupled_engineering_envelope` so both engines agree 100%).
    let mut ccfg = crate::clamping::infer_clamping_config_from_part(doc, build);
    ccfg.axial_draw_force_n = scenario.axial_draw_force.0;
    ccfg.cone_half_angle_deg = scenario.cone_half_angle_deg;
    ccfg.operating_rpm = scenario.operating_rpm.0;
    ccfg.manufacturer_max_rpm = eff_mfg_rpm;
    ccfg.max_rpm = eff_mfg_rpm
        .map(|r| (r * 1.25).max(scenario.operating_rpm.0 * 1.5))
        .unwrap_or((scenario.operating_rpm.0 * 2.0).max(12_000.0));
    ccfg.workpiece_od_mm = scenario.workpiece_od.0;
    ccfg.workpiece_id_mm = scenario.workpiece_id.0;
    ccfg.workpiece_friction_mu = scenario.workpiece_friction_mu;
    ccfg.friction_uncertainty_pct = scenario.friction_uncertainty_pct;
    ccfg.cutting_torque_nm = scenario.cutting_torque.0;
    ccfg.axial_cutting_force_n = scenario.axial_cutting_force.0;
    ccfg.delta_temp_c = scenario.delta_temp_k.0;
    ccfg.chuck_material = doc.material;
    ccfg.workpiece_material = scenario.workpiece_material;
    let spec_violations: Vec<String> = scenario
        .manufacturer_spec
        .as_ref()
        .map(|spec| spec.check_scenario_compliance(scenario))
        .unwrap_or_default();
    match analyze_clamping_system(&ccfg) {
        Ok(rep) => {
            let mut extra_spec_violations = spec_violations;
            if let Some(ref spec) = scenario.manufacturer_spec {
                if let Some(fmax) = spec.max_clamping_force_n {
                    let static_peak_n =
                        (rep.static_radial_force_n + rep.thermal_radial_shift_n).max(0.0);
                    let peak_radial_n = rep
                        .operating_point
                        .effective_radial_force_n
                        .max(static_peak_n);
                    if peak_radial_n > fmax.0 + 1e-6 {
                        extra_spec_violations.push(format!(
                            "Herstellerspezifikation {} Rev. {}: Maximale Spannkraft {:.0} N (Statisch/Betrieb) > max_clamping_force_n {:.0} N.",
                            spec.product_code,
                            spec.product_revision,
                            peak_radial_n,
                            fmax.0
                        ));
                    }
                }
            }
            let verdict = if !extra_spec_violations.is_empty() {
                VerificationVerdict::Fail
            } else {
                match rep.verdict {
                    ClampingVerdict::Pass => VerificationVerdict::Pass,
                    ClampingVerdict::Fail => VerificationVerdict::Fail,
                    ClampingVerdict::NotVerified => VerificationVerdict::NotVerified,
                }
            };
            let status = verdict_to_status(verdict);
            let unc_force = (rep.operating_point.effective_radial_force_n
                * (scenario.friction_uncertainty_pct / 100.0))
                .abs();
            let uncertainty = UncertaintyBudget::from_model(
                Some(unc_force),
                "N",
                2.0,
                vec!["Wedge & workpiece friction variation".into()],
            );
            let mut metrics = BTreeMap::from([
                (
                    "radial_force_n".into(),
                    rep.operating_point.effective_radial_force_n,
                ),
                (
                    "grip_safety_factor".into(),
                    rep.operating_point.grip_safety_factor,
                ),
                (
                    "conservative_grip_safety_factor".into(),
                    rep.operating_point.conservative_grip_safety_factor,
                ),
                (
                    "crush_safety_factor".into(),
                    rep.operating_point.crush_safety_factor,
                ),
                (
                    "estimated_grip_limit_rpm".into(),
                    rep.estimated_grip_limit_rpm,
                ),
            ]);
            if let Some(max_env) = rep.operating_envelope.max_safe_envelope_rpm {
                metrics.insert("max_safe_envelope_rpm".into(), max_env);
            }
            let summary_de = if extra_spec_violations.is_empty() {
                rep.summary_de.clone()
            } else {
                format!(
                    "FAIL: {} | {}",
                    extra_spec_violations.join("; "),
                    rep.summary_de
                )
            };
            let rec = EvidenceNodeRecord {
                id: EvidenceId::new(NODE_CLAMPING),
                input_hash: input_hash.clone(),
                model_hash: model_hash.clone(),
                solver: solver.clone(),
                dependencies: deps.clone(),
                uncertainty: uncertainty.clone(),
                assumptions: assumptions.clone(),
                validation: ValidationLevel::IndependentlyBenchmarked,
                status,
                solver_verdict: verdict,
                verdict,
                key_metrics: metrics,
                physical_validation: None,
                physical_validation_history: Vec::new(),
                summary_de: summary_de.clone(),
            };
            let art = EngineeringEvidence {
                id: EvidenceId::new(NODE_CLAMPING),
                result: rep,
                input_hash: input_hash.clone(),
                model_hash: model_hash.clone(),
                solver,
                dependencies: deps,
                uncertainty,
                assumptions,
                validation: ValidationLevel::IndependentlyBenchmarked,
                status,
                verdict,
                summary_de,
            };
            (rec, Some(art))
        }
        Err(e) => {
            let rec = EvidenceNodeRecord {
                id: EvidenceId::new(NODE_CLAMPING),
                input_hash: input_hash.clone(),
                model_hash: model_hash.clone(),
                solver,
                dependencies: deps,
                uncertainty: UncertaintyBudget::from_model(None, "N", 2.0, vec![e.clone()]),
                assumptions,
                validation: ValidationLevel::IndependentlyBenchmarked,
                status: EvidenceStatus::SolverError,
                solver_verdict: VerificationVerdict::SolverError,
                verdict: VerificationVerdict::SolverError,
                key_metrics: BTreeMap::new(),
                physical_validation: None,
                physical_validation_history: Vec::new(),
                summary_de: format!("SolverError: {e}"),
            };
            (rec, None)
        }
    }
}

pub(super) fn compute_monte_carlo_evidence(
    doc: &PartDocument,
    scenario: &EngineeringScenario,
    input_hash: &ContentHash,
    model_hash: &ContentHash,
) -> (EvidenceNodeRecord, EngineeringEvidence<MonteCarlo3DReport>) {
    let deps = vec![
        EvidenceId::new(NODE_MATERIAL),
        EvidenceId::new(NODE_THERMAL),
        EvidenceId::new(NODE_KINEMATICS),
        EvidenceId::new(NODE_CLAMPING_LOADS),
        EvidenceId::new(NODE_REQUIREMENTS),
    ];
    let solver = monte_carlo_solver_identity();
    let alpha = doc.material.thermal_expansion_per_k();
    let wp_od_mm = scenario.workpiece_od.0;
    let delta_t = scenario.delta_temp_k.0;
    let thermal_drift_um = if alpha.is_finite()
        && alpha >= 0.0
        && wp_od_mm.is_finite()
        && wp_od_mm > 0.0
        && delta_t.is_finite()
    {
        let raw = alpha * scenario.workpiece_od.micrometers() * 0.5 * delta_t.abs() * 0.35;
        if raw.is_finite() {
            raw.max(0.5)
        } else {
            f64::NAN
        }
    } else {
        f64::NAN
    };
    let mut mc_cfg = MonteCarlo3DConfig {
        eval_overhang_mm: scenario.overhang.0,
        target_max_tir_um: scenario.target_max_tir_um,
        ..Default::default()
    };
    for src in &mut mc_cfg.sources {
        if src.kind == Tolerance3DKind::ThermalDrift {
            src.tol_3sigma_um = thermal_drift_um;
        }
    }
    let mc = run_3d_tolerance_monte_carlo(&mc_cfg);
    let verdict = match mc.status {
        MetrologyStatus::Pass => VerificationVerdict::Pass,
        MetrologyStatus::Fail => VerificationVerdict::Fail,
        MetrologyStatus::NotVerified => VerificationVerdict::NotVerified,
    };
    let status = verdict_to_status(verdict);
    let assumptions = vec![ModelAssumption {
        id: "ASM-MC-INDEP".into(),
        description: "Unabhaengige zentrierte Fertigungsverteilungen; 95%-Ausschuss-Obergrenze dokumentiert Nachweisgrenze bei N Stichproben.".into(),
        conservative: true,
    }];
    let uncertainty = UncertaintyBudget::from_model(
        Some(mc.reject_ppm_upper_95),
        "ppm (95% upper bound)",
        1.96,
        vec![format!(
            "Finite Monte-Carlo sample size N={}",
            mc.sample_count
        )],
    );
    let metrics = BTreeMap::from([
        ("p9973_tir_um".into(), mc.p9973_tir_um),
        ("cpk_quantile".into(), mc.cpk_quantile),
        ("reject_ppm_upper_95".into(), mc.reject_ppm_upper_95),
        ("coupled_thermal_drift_um".into(), thermal_drift_um),
    ]);
    let summary_de = mc.summary_de.clone();
    let rec = EvidenceNodeRecord {
        id: EvidenceId::new(NODE_MONTE_CARLO),
        input_hash: input_hash.clone(),
        model_hash: model_hash.clone(),
        solver: solver.clone(),
        dependencies: deps.clone(),
        uncertainty: uncertainty.clone(),
        assumptions: assumptions.clone(),
        validation: ValidationLevel::AnalyticalEstimate,
        status,
        solver_verdict: verdict,
        verdict,
        key_metrics: metrics,
        physical_validation: None,
        physical_validation_history: Vec::new(),
        summary_de: summary_de.clone(),
    };
    let art = EngineeringEvidence {
        id: EvidenceId::new(NODE_MONTE_CARLO),
        result: mc,
        input_hash: input_hash.clone(),
        model_hash: model_hash.clone(),
        solver,
        dependencies: deps,
        uncertainty,
        assumptions,
        validation: ValidationLevel::AnalyticalEstimate,
        status,
        verdict,
        summary_de,
    };
    (rec, art)
}

pub(super) fn build_structural_fem_evidence(
    fem_res: &crate::fem::FemResult,
    binding: &crate::fem::FemModelBindingContext,
    expected_bc_sha256: &str,
    model_hash: &ContentHash,
    min_required_sf: f64,
) -> Result<
    (
        EvidenceNodeRecord,
        EngineeringEvidence<crate::fem::FemResult>,
    ),
    String,
> {
    if !min_required_sf.is_finite() || min_required_sf <= 0.0 {
        return Err("min_required_sf muss endlich und > 0 sein.".into());
    }
    let integ = fem_res.verify_integrity_detailed();
    if !integ.valid {
        return Err(format!(
            "FEM-Integritaetspruefung fehlgeschlagen (Pillar 1): {}",
            integ.errors.join(" | ")
        ));
    }
    let Some(ref cert) = fem_res.integrity else {
        return Err("FemIntegrityCertificate fehlt.".into());
    };
    if cert.schema_version < crate::fem::FEM_INTEGRITY_SCHEMA_VERSION {
        return Err(format!(
            "Veraltetes FemIntegrityCertificate Schema v{} abgelehnt (erforderlich >= v{}).",
            cert.schema_version,
            crate::fem::FEM_INTEGRITY_SCHEMA_VERSION
        ));
    }
    if cert.model_revision_sha256.as_deref() != Some(model_hash.as_str())
        || cert.model_revision_sha256.as_deref() != Some(binding.model_hash())
        || cert.brep_solid_sha256 != binding.brep_solid_sha256()
        || cert.input_geometry_sha256 != binding.geometry_sha256()
        || cert.material_sha256 != binding.material_sha256()
        || cert.tnp_registry_sha256 != binding.tnp_registry_sha256()
        || cert.bc_provenance_sha256 != expected_bc_sha256
    {
        return Err(
            "FEM-Modellbindung (Pillar 1b) verletzt: Zertifikatshashes stimmen nicht mit der aktuellen Dokument-/B-Rep-/Geometrie-/Werkstoff-/TNP-/Lastfall-Revision ueberein."
                .into(),
        );
    }
    if fem_res.status == crate::fem::FemStatus::Valid
        && (cert.volume_mesh_sha256.is_none() || cert.discrete_bc_sha256.is_none())
    {
        return Err(
            "FEM-Modellbindung (Pillar 1b) verletzt: Diskrete Volumennetz-/DOF-Hashes fehlen bei gueltigem Solve."
                .into(),
        );
    }
    // Pillar 2: Separate internal numerical verification (6-DOF force/moment equilibrium)
    let num_ver = fem_res.verify_numerical_invariants();
    if fem_res.status == crate::fem::FemStatus::Valid && !num_ver.valid {
        return Err(format!(
            "Interne numerische FEM-Verifikation fehlgeschlagen (Pillar 2): {}",
            num_ver.errors.join(" | ")
        ));
    }

    let deps = vec![
        EvidenceId::new(NODE_GEOMETRY),
        EvidenceId::new(NODE_MATERIAL),
    ];
    let solver = SolverIdentity {
        name: "hainbuch-core::fem::run_fem_analysis_for_document".into(),
        engine_version: cert.engine_version.clone(),
        kernel_version: Some(cert.occt_version.clone()),
        method: format!(
            "{} + Schema-v{} Pre-Solve Model/BRep/Volume/BC Binding + 6-DOF Equilibrium (no external physical validation)",
            fem_res.mesher_used, cert.schema_version
        ),
    };
    let input_hash = ContentHash::from_bytes(
        format!(
            "schema=v{};model={};brep={};fem_geom={};fem_mat={};fem_tnp={};fem_bc={};vol_mesh={};disc_bc={};solver={}",
            cert.schema_version,
            binding.model_hash(),
            cert.brep_solid_sha256,
            cert.input_geometry_sha256,
            cert.material_sha256,
            cert.tnp_registry_sha256,
            cert.bc_provenance_sha256,
            cert.volume_mesh_sha256.as_deref().unwrap_or(""),
            cert.discrete_bc_sha256.as_deref().unwrap_or(""),
            solver.fingerprint().as_str()
        )
        .as_bytes(),
    );
    let verdict = match fem_res.status {
        crate::fem::FemStatus::Valid => {
            if fem_res.min_safety_factor >= min_required_sf {
                VerificationVerdict::Pass
            } else {
                VerificationVerdict::Fail
            }
        }
        crate::fem::FemStatus::Cancelled
        | crate::fem::FemStatus::ResourceBudgetExceeded
        | crate::fem::FemStatus::InvalidBoundaryReference
        | crate::fem::FemStatus::InvalidZeroForce
        | crate::fem::FemStatus::InvalidEmptyMesh
        | crate::fem::FemStatus::InvalidNoFixedNodes
        | crate::fem::FemStatus::InvalidInsufficientSupports
        | crate::fem::FemStatus::InvalidNoLoadNodes => VerificationVerdict::NotVerified,
        crate::fem::FemStatus::MeshingFailed | crate::fem::FemStatus::NotConverged => {
            VerificationVerdict::SolverError
        }
    };
    let status = verdict_to_status(verdict);
    let eq_margin = fem_res
        .equilibrium_error_rel
        .max(fem_res.moment_equilibrium_error_rel)
        .max(0.0);
    let stress_u_mpa = if fem_res.max_von_mises_mpa.is_finite() {
        (fem_res.max_von_mises_mpa * eq_margin.max(0.02)).abs()
    } else {
        0.0
    };
    let uncertainty = UncertaintyBudget::from_model(
        Some(stress_u_mpa),
        "MPa",
        2.0,
        vec![
            format!("6-DOF equilibrium residual ({:.3}%)", eq_margin * 100.0),
            format!(
                "Discretization ({} elems, {} DOFs)",
                fem_res.num_elements, fem_res.num_dofs
            ),
        ],
    );
    let assumptions = vec![
        ModelAssumption {
            id: "ASM-FEM-LIN-ELASTIC".into(),
            description: "Linear-elastische 3D-FEM mit Pre-Solve-Modellbindung (Schema v3: B-Rep-Solid/Volumennetz/DOF-Lastvektor/Geometrie/Werkstoff/TNP/BC) und 6-DOF-Kraft-/Momentengleichgewicht.".into(),
            conservative: false,
        },
        ModelAssumption {
            id: "ASM-FEM-THREE-PILLARS".into(),
            description: "Kryptografische Integritaet & Modellbindung (Saeule 1) sowie internes numerisches Gleichgewicht/GCI (Saeule 2) ersetzen KEINE externe physische Pruefstand-Validierung oder Akkreditierung (Saeule 3).".into(),
            conservative: true,
        },
    ];
    let metrics = BTreeMap::from([
        (
            "integrity_schema_version".into(),
            cert.schema_version as f64,
        ),
        ("max_displacement_mm".into(), fem_res.max_displacement_mm),
        ("max_von_mises_mpa".into(), fem_res.max_von_mises_mpa),
        ("min_safety_factor".into(), fem_res.min_safety_factor),
        ("min_required_sf".into(), min_required_sf),
        ("strain_energy_mj".into(), fem_res.strain_energy_mj),
        (
            "equilibrium_error_rel".into(),
            fem_res.equilibrium_error_rel,
        ),
        (
            "moment_equilibrium_error_rel".into(),
            fem_res.moment_equilibrium_error_rel,
        ),
        ("num_elements".into(), fem_res.num_elements as f64),
        ("num_dofs".into(), fem_res.num_dofs as f64),
        ("meshing_ms".into(), fem_res.meshing_ms),
        ("solve_ms".into(), fem_res.solve_ms),
    ]);
    let summary_de = format!(
        "{:?}: FEM {} [v{} modellgebunden, numerisch geprueft, nicht physisch validiert] (max_vm={:.2} MPa, u_max={:.4} mm, SF={:.2} vs. >= {:.2}, eq={:.2}%/{:.2}%)",
        verdict,
        fem_res.mesher_used,
        cert.schema_version,
        fem_res.max_von_mises_mpa,
        fem_res.max_displacement_mm,
        fem_res.min_safety_factor,
        min_required_sf,
        fem_res.equilibrium_error_rel * 100.0,
        fem_res.moment_equilibrium_error_rel * 100.0,
    );
    let rec = EvidenceNodeRecord {
        id: EvidenceId::new(NODE_STRUCTURAL_FEM),
        input_hash: input_hash.clone(),
        model_hash: model_hash.clone(),
        solver: solver.clone(),
        dependencies: deps.clone(),
        uncertainty: uncertainty.clone(),
        assumptions: assumptions.clone(),
        validation: ValidationLevel::NumericalSimulation,
        status,
        solver_verdict: verdict,
        verdict,
        key_metrics: metrics,
        physical_validation: None,
        physical_validation_history: Vec::new(),
        summary_de: summary_de.clone(),
    };
    let art = EngineeringEvidence {
        id: EvidenceId::new(NODE_STRUCTURAL_FEM),
        result: fem_res.clone(),
        input_hash,
        model_hash: model_hash.clone(),
        solver,
        dependencies: deps,
        uncertainty,
        assumptions,
        validation: ValidationLevel::NumericalSimulation,
        status,
        verdict,
        summary_de,
    };
    Ok((rec, art))
}
