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
        "DIN 6386 wedge + centrifugal loss + Lamé thick-wall elasticity + GUM-RSS vs. deterministic simultaneous worst-case corner bounds",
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
                "Statistisches GUM-RSS (+/-{:.1}% Reibwert-Unsicherheit) wird getrennt ausgewiesen und ist KEINE garantierte simultane Worst-Case-Schranke.",
                scenario.friction_uncertainty_pct
            ),
            conservative: false,
        },
        ModelAssumption {
            id: "ASM-CLAMP-WORSTCASE".into(),
            description: format!(
                "Deterministische simultane Worst-Case-Eckfallpruefung ueber alle 3 Reibkontakte (+/-{:.1}% Werkstueck/Kegel/Fuehrung), Drehzahl [0..n_op], Zugkraft- und Temperaturhuellkurve entscheidet fail-closed ueber die Freigabe.",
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
    ccfg.max_clamping_force_n = scenario
        .manufacturer_spec
        .as_ref()
        .and_then(|spec| spec.max_clamping_force_n.map(|f| f.0));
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
                    let static_peak_nom_n =
                        (rep.static_radial_force_n + rep.thermal_radial_shift_n).max(0.0);
                    let peak_radial_n = rep
                        .worst_case_static_radial_force_n
                        .max(rep.operating_point.effective_radial_force_n)
                        .max(static_peak_nom_n);
                    if peak_radial_n > fmax.0 + 1e-6 {
                        extra_spec_violations.push(format!(
                            "Herstellerspezifikation {} Rev. {}: Deterministische Worst-Case-Spannkraft {:.0} N (nominal {:.0} N, GUM-RSS {:.0} N) > max_clamping_force_n {:.0} N.",
                            spec.product_code,
                            spec.product_revision,
                            peak_radial_n,
                            static_peak_nom_n,
                            rep.gum_rss_static_radial_force_upper_n,
                            fmax.0
                        ));
                    }
                }
            }
            let worst_case_verified = rep.worst_case_passed
                && rep.worst_case_grip_passed
                && rep.worst_case_crush_passed
                && rep.worst_case_force_limit_passed
                && !rep.rss_pass_but_worst_case_fail
                && rep.worst_case_grip_safety_factor.is_finite()
                && rep.worst_case_crush_safety_factor.is_finite();
            let verdict = if !extra_spec_violations.is_empty() || !worst_case_verified {
                VerificationVerdict::Fail
            } else {
                match rep.verdict {
                    ClampingVerdict::Pass => VerificationVerdict::Pass,
                    ClampingVerdict::Fail => VerificationVerdict::Fail,
                    ClampingVerdict::NotVerified => VerificationVerdict::NotVerified,
                }
            };
            let status = verdict_to_status(verdict);
            let static_nom_n = (rep.static_radial_force_n + rep.thermal_radial_shift_n).max(0.0);
            let wc_drop_n = (rep.operating_point.effective_radial_force_n
                - rep.worst_case_min_radial_force_n)
                .abs();
            let wc_surge_n = (rep.worst_case_static_radial_force_n - static_nom_n).abs();
            let nom_frac_u = (rep.operating_point.effective_radial_force_n
                * (scenario.friction_uncertainty_pct / 100.0))
                .abs();
            let unc_force = nom_frac_u.max(wc_drop_n).max(wc_surge_n);
            let uncertainty = UncertaintyBudget::from_model(
                Some(unc_force),
                "N",
                2.0,
                vec![
                    "Statistical GUM-RSS friction/actuation/thermal sensitivity (informational)".into(),
                    "Deterministic simultaneous worst-case corner envelope across mu_wp/mu_cone/mu_guide, rpm [0..n_op], drawbar force & delta_T (authoritative gate)".into(),
                ],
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
                    "gum_rss_grip_safety_factor".into(),
                    rep.gum_rss_grip_safety_factor,
                ),
                (
                    "gum_rss_crush_safety_factor".into(),
                    rep.gum_rss_crush_safety_factor,
                ),
                (
                    "gum_rss_static_radial_force_upper_n".into(),
                    rep.gum_rss_static_radial_force_upper_n,
                ),
                (
                    "gum_rss_grip_passed".into(),
                    if rep.gum_rss_grip_passed { 1.0 } else { 0.0 },
                ),
                (
                    "gum_rss_crush_passed".into(),
                    if rep.gum_rss_crush_passed { 1.0 } else { 0.0 },
                ),
                (
                    "crush_safety_factor".into(),
                    rep.operating_point.crush_safety_factor,
                ),
                (
                    "worst_case_grip_safety_factor".into(),
                    rep.worst_case_grip_safety_factor,
                ),
                (
                    "worst_case_min_radial_force_n".into(),
                    rep.worst_case_min_radial_force_n,
                ),
                (
                    "worst_case_required_radial_force_n".into(),
                    rep.worst_case_required_radial_force_n,
                ),
                (
                    "worst_case_static_radial_force_n".into(),
                    rep.worst_case_static_radial_force_n,
                ),
                (
                    "worst_case_crush_safety_factor".into(),
                    rep.worst_case_crush_safety_factor,
                ),
                (
                    "worst_case_grip_passed".into(),
                    if rep.worst_case_grip_passed { 1.0 } else { 0.0 },
                ),
                (
                    "worst_case_crush_passed".into(),
                    if rep.worst_case_crush_passed {
                        1.0
                    } else {
                        0.0
                    },
                ),
                (
                    "worst_case_force_limit_passed".into(),
                    if rep.worst_case_force_limit_passed {
                        1.0
                    } else {
                        0.0
                    },
                ),
                (
                    "worst_case_passed".into(),
                    if rep.worst_case_passed { 1.0 } else { 0.0 },
                ),
                (
                    "rss_pass_but_worst_case_fail".into(),
                    if rep.rss_pass_but_worst_case_fail {
                        1.0
                    } else {
                        0.0
                    },
                ),
                (
                    "estimated_grip_limit_rpm".into(),
                    rep.estimated_grip_limit_rpm,
                ),
            ]);
            if let Some(rss_rpm) = rep.gum_rss_max_safe_rpm {
                metrics.insert("gum_rss_max_safe_rpm".into(), rss_rpm);
            }
            if let Some(wc_rpm) = rep.worst_case_max_safe_rpm {
                metrics.insert("worst_case_max_safe_rpm".into(), wc_rpm);
            }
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

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum FemMesherFidelity {
    ConformalTet10,
    ConformalTet4,
    VoxelHex8,
    Unknown,
}

impl FemMesherFidelity {
    pub(super) fn is_voxel_or_unverified_fallback(self) -> bool {
        matches!(self, Self::VoxelHex8 | Self::Unknown)
    }

    pub(super) fn tier_code(self) -> f64 {
        match self {
            Self::Unknown => 0.0,
            Self::VoxelHex8 => 1.0,
            Self::ConformalTet4 => 2.0,
            Self::ConformalTet10 => 3.0,
        }
    }

    pub(super) fn label(self) -> &'static str {
        match self {
            Self::ConformalTet10 => "ConformalTet10",
            Self::ConformalTet4 => "ConformalTet4",
            Self::VoxelHex8 => "VoxelHex8",
            Self::Unknown => "UnknownMesher",
        }
    }
}

pub(super) fn classify_fem_mesher(mesher_used: &str) -> FemMesherFidelity {
    let lower = mesher_used.to_ascii_lowercase();
    if lower.contains("voxel") || lower.contains("hex8") {
        FemMesherFidelity::VoxelHex8
    } else if lower.contains("tet10") || lower.contains("order=2") {
        FemMesherFidelity::ConformalTet10
    } else if lower.contains("tet4") {
        FemMesherFidelity::ConformalTet4
    } else {
        FemMesherFidelity::Unknown
    }
}

#[derive(Debug, Clone)]
pub(super) struct FemStressAssessment {
    pub mesher_fidelity: FemMesherFidelity,
    pub total_stress_uncertainty_rel: f64,
    pub stress_u_mpa: f64,
    pub sigma_upper_mpa: f64,
    pub guard_banded_sf: f64,
    pub discretization_gci_verified: Option<bool>,
    pub verdict: VerificationVerdict,
    pub sources: Vec<String>,
}

/// Evaluates physically honest expanded stress uncertainty ($k=2$), guard-banded safety factor
/// (`sigma_upper = max_von_mises_mpa + stress_u_mpa`), and fail-closed mesh quality & equilibrium
/// gates for a structural [`crate::fem::FemResult`].
pub(super) fn assess_fem_stress_uncertainty_and_verdict(
    fem_res: &crate::fem::FemResult,
    min_required_sf: f64,
    discretization_gci_verified: Option<bool>,
) -> Result<FemStressAssessment, String> {
    if !min_required_sf.is_finite() || min_required_sf <= 0.0 {
        return Err("min_required_sf muss endlich und > 0 sein.".into());
    }
    if fem_res.status == crate::fem::FemStatus::Valid {
        let num_ver = fem_res.verify_numerical_invariants();
        if !num_ver.valid {
            return Err(format!(
                "Interne numerische FEM-Verifikation fehlgeschlagen (Pillar 2): {}",
                num_ver.errors.join(" | ")
            ));
        }
        if fem_res.num_elements == 0 {
            return Err(
                "FEM-Netzqualitaetspruefung fehlgeschlagen: num_elements == 0 bei Status Valid."
                    .into(),
            );
        }
        if !fem_res.max_von_mises_mpa.is_finite() || fem_res.max_von_mises_mpa < 0.0 {
            return Err(format!(
                "FEM-Spannungspruefung fehlgeschlagen: ungueltiges max_von_mises_mpa ({}).",
                fem_res.max_von_mises_mpa
            ));
        }
        if !fem_res.yield_strength_mpa.is_finite() || fem_res.yield_strength_mpa <= 0.0 {
            return Err(format!(
                "FEM-Werkstoffpruefung fehlgeschlagen: ungueltige Streckgrenze yield_strength_mpa ({}).",
                fem_res.yield_strength_mpa
            ));
        }
        if !fem_res.min_safety_factor.is_finite() || fem_res.min_safety_factor < 0.0 {
            return Err(format!(
                "FEM-Sicherheitspruefung fehlgeschlagen: ungueltiges min_safety_factor ({}).",
                fem_res.min_safety_factor
            ));
        }
        if let Some(ref q) = fem_res.quality {
            if q.inverted_elements > 0 {
                return Err(format!(
                    "FEM-Netzqualitaetspruefung fehlgeschlagen: {} invertierte Elemente (negativer Jacobian) abgelehnt.",
                    q.inverted_elements
                ));
            }
            if !q.min_scaled_jacobian.is_finite() || q.min_scaled_jacobian < 0.0 {
                return Err(format!(
                    "FEM-Netzqualitaetspruefung fehlgeschlagen: ungueltiger min_scaled_jacobian ({}).",
                    q.min_scaled_jacobian
                ));
            }
        }
    }

    let mesher_fidelity = classify_fem_mesher(&fem_res.mesher_used);
    let gci_ok = discretization_gci_verified == Some(true);
    let gci_failed = discretization_gci_verified == Some(false);

    // 1. Element formulation & single-mesh (unverified GCI) discretization base floor.
    let elem_fidelity_base_rel = match (mesher_fidelity, gci_ok) {
        (FemMesherFidelity::ConformalTet10, true) => 0.05,
        (FemMesherFidelity::ConformalTet10, false) => 0.12,
        (FemMesherFidelity::ConformalTet4, true) => 0.15,
        (FemMesherFidelity::ConformalTet4, false) => 0.25,
        (FemMesherFidelity::VoxelHex8, true) => 0.30,
        (FemMesherFidelity::VoxelHex8, false) => 0.40,
        (FemMesherFidelity::Unknown, _) => 0.40,
    };

    // 2. Coarse-mesh element-count discretization penalty scaling with h ~ N^(-1/3) and stress order.
    let (n_ref, coarse_scale, dim_exp, coarse_cap) = match mesher_fidelity {
        FemMesherFidelity::ConformalTet10 => (500.0_f64, 0.04_f64, 2.0 / 3.0, 0.40_f64),
        FemMesherFidelity::ConformalTet4 => (2_000.0_f64, 0.10_f64, 1.0 / 3.0, 0.45_f64),
        FemMesherFidelity::VoxelHex8 | FemMesherFidelity::Unknown => {
            (2_000.0_f64, 0.10_f64, 1.0 / 3.0, 0.45_f64)
        }
    };
    let coarse_mesh_penalty_rel = if fem_res.num_elements == 0 {
        coarse_cap
    } else if (fem_res.num_elements as f64) < n_ref {
        let ratio = n_ref / (fem_res.num_elements as f64);
        (coarse_scale * (ratio.powf(dim_exp) - 1.0)).clamp(0.0, coarse_cap)
    } else {
        0.0
    };

    // 3. Zienkiewicz-Zhu nodal stress recovery error & scaled Jacobian element quality penalty.
    let (zz_stress_error_rel, jacobian_quality_penalty_rel, zz_source, jac_source) =
        if let Some(ref q) = fem_res.quality {
            let zz_rel = if q.zz_stress_error_pct.is_finite() && q.zz_stress_error_pct >= 0.0 {
                (q.zz_stress_error_pct / 100.0).min(2.0)
            } else {
                0.25
            };
            let mut jac_pen = if q.min_scaled_jacobian < 0.20 {
                0.20 * ((0.20 - q.min_scaled_jacobian.max(0.0)) / 0.20)
            } else {
                0.0
            };
            if q.degenerate_elements > 0 {
                let deg_frac = (q.degenerate_elements as f64) / (q.num_elements.max(1) as f64);
                jac_pen = jac_pen.max((0.10 + 0.20 * deg_frac).min(0.30));
            }
            let zz_lbl = if q.zz_stress_error_pct.is_finite() && q.zz_stress_error_pct >= 0.0 {
                format!(
                    "Zienkiewicz-Zhu nodal stress recovery error ({:.2}%)",
                    q.zz_stress_error_pct
                )
            } else {
                "Zienkiewicz-Zhu stress error non-finite/unavailable (+25.0% conservative)".into()
            };
            let jac_lbl = format!(
                "Element shape quality (min_scaled_jacobian={:.3}, degenerate={}, penalty={:.2}%)",
                q.min_scaled_jacobian,
                q.degenerate_elements,
                jac_pen * 100.0
            );
            (zz_rel, jac_pen, zz_lbl, jac_lbl)
        } else {
            let missing_q_pen = match mesher_fidelity {
                FemMesherFidelity::VoxelHex8 | FemMesherFidelity::Unknown => 0.0,
                FemMesherFidelity::ConformalTet4 | FemMesherFidelity::ConformalTet10 => 0.15,
            };
            (
                0.0,
                missing_q_pen,
                format!(
                    "No FemQualityReport/ZZ estimate ({} mesher)",
                    mesher_fidelity.label()
                ),
                if missing_q_pen > 0.0 {
                    format!(
                        "Missing FemQualityReport on conformal mesh (+{:.1}% conservative penalty)",
                        missing_q_pen * 100.0
                    )
                } else {
                    "Non-conformal voxel discretization (stair-stepped boundary stress penalty)"
                        .into()
                },
            )
        };

    // 4. 6-DOF static force & moment equilibrium residuals (expanded k = 2).
    let force_eq = if fem_res.equilibrium_error_rel.is_finite() {
        fem_res.equilibrium_error_rel.max(0.0)
    } else {
        1.0
    };
    let moment_eq = if fem_res.moment_equilibrium_error_rel.is_finite() {
        fem_res.moment_equilibrium_error_rel.max(0.0)
    } else {
        1.0
    };
    let eq_margin = force_eq.max(moment_eq);
    let equilibrium_residual_rel = 2.0 * eq_margin;
    let gci_failed_penalty_rel = if gci_failed { 0.35 } else { 0.0 };

    let total_stress_uncertainty_rel = zz_stress_error_rel.hypot(elem_fidelity_base_rel)
        + coarse_mesh_penalty_rel
        + jacobian_quality_penalty_rel
        + equilibrium_residual_rel
        + gci_failed_penalty_rel;

    let stress_u_mpa = if fem_res.max_von_mises_mpa.is_finite() && fem_res.max_von_mises_mpa >= 0.0
    {
        fem_res.max_von_mises_mpa * total_stress_uncertainty_rel
    } else {
        0.0
    };
    let sigma_upper_mpa = if fem_res.max_von_mises_mpa.is_finite() && stress_u_mpa.is_finite() {
        fem_res.max_von_mises_mpa + stress_u_mpa
    } else {
        f64::INFINITY
    };
    let guard_banded_sf = if fem_res.yield_strength_mpa.is_finite()
        && fem_res.yield_strength_mpa > 0.0
        && sigma_upper_mpa.is_finite()
        && sigma_upper_mpa > 0.0
        && fem_res.min_safety_factor.is_finite()
        && fem_res.min_safety_factor >= 0.0
    {
        let sf_upper = (fem_res.yield_strength_mpa / sigma_upper_mpa).min(999.0);
        fem_res.min_safety_factor.min(sf_upper)
    } else {
        0.0
    };

    let verdict = match fem_res.status {
        crate::fem::FemStatus::Valid => {
            if gci_failed {
                VerificationVerdict::NotVerified
            } else if guard_banded_sf.is_finite() && guard_banded_sf >= min_required_sf {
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

    let gci_label = match discretization_gci_verified {
        Some(true) => "3-grid Richardson/GCI verified",
        Some(false) => "3-grid Richardson/GCI FAILED (+35.0% penalty, verdict NotVerified)",
        None => "single-mesh unverified (no 3-grid GCI)",
    };
    let sources = vec![
        zz_source,
        format!(
            "Element fidelity & GCI ({}, {}, base={:.1}%, coarse_penalty={:.2}%, {} elems, {} DOFs)",
            mesher_fidelity.label(),
            gci_label,
            elem_fidelity_base_rel * 100.0,
            coarse_mesh_penalty_rel * 100.0,
            fem_res.num_elements,
            fem_res.num_dofs
        ),
        jac_source,
        format!(
            "6-DOF force/moment equilibrium residual (force={:.3}%, moment={:.3}%, k=2 -> {:.3}%)",
            force_eq * 100.0,
            moment_eq * 100.0,
            equilibrium_residual_rel * 100.0
        ),
    ];

    Ok(FemStressAssessment {
        mesher_fidelity,
        total_stress_uncertainty_rel,
        stress_u_mpa,
        sigma_upper_mpa,
        guard_banded_sf,
        discretization_gci_verified,
        verdict,
        sources,
    })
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
    // Pillar 2: Separate internal numerical verification (6-DOF equilibrium, invariants, quality, GCI status)
    let pillars = fem_res.verification_pillars(None, None);
    let assessment = assess_fem_stress_uncertainty_and_verdict(
        fem_res,
        min_required_sf,
        pillars.discretization_gci_verified,
    )?;

    let deps = vec![
        EvidenceId::new(NODE_GEOMETRY),
        EvidenceId::new(NODE_MATERIAL),
    ];
    let solver = SolverIdentity {
        name: "hainbuch-core::fem::run_fem_analysis_for_document".into(),
        engine_version: cert.engine_version.clone(),
        kernel_version: Some(cert.occt_version.clone()),
        method: format!(
            "{} + Schema-v{} Pre-Solve Model/BRep/Volume/BC Binding + 6-DOF Equilibrium + Guard-Banded Stress Uncertainty (no external physical validation)",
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
    let verdict = assessment.verdict;
    let status = verdict_to_status(verdict);
    let uncertainty = UncertaintyBudget::from_model(
        Some(assessment.stress_u_mpa),
        "MPa",
        2.0,
        assessment.sources,
    );
    let mut assumptions = vec![
        ModelAssumption {
            id: "ASM-FEM-LIN-ELASTIC".into(),
            description: "Linear-elastische 3D-FEM mit Pre-Solve-Modellbindung (Schema v3: B-Rep-Solid/Volumennetz/DOF-Lastvektor/Geometrie/Werkstoff/TNP/BC) und 6-DOF-Kraft-/Momentengleichgewicht.".into(),
            conservative: false,
        },
        ModelAssumption {
            id: "ASM-FEM-STRESS-GUARDBAND".into(),
            description: format!(
                "Sicherheitsfaktor konservativ guard-banded mit sigma_upper = max_vm + U_stress ({:.2} + {:.2} = {:.2} MPa -> SF_guard={:.2} vs. >= {:.2}).",
                fem_res.max_von_mises_mpa,
                assessment.stress_u_mpa,
                assessment.sigma_upper_mpa,
                assessment.guard_banded_sf,
                min_required_sf
            ),
            conservative: true,
        },
        ModelAssumption {
            id: "ASM-FEM-THREE-PILLARS".into(),
            description: "Kryptografische Integritaet & Modellbindung (Saeule 1) sowie internes numerisches Gleichgewicht/GCI (Saeule 2) ersetzen KEINE externe physische Pruefstand-Validierung oder Akkreditierung (Saeule 3).".into(),
            conservative: true,
        },
    ];
    if assessment.mesher_fidelity.is_voxel_or_unverified_fallback() {
        assumptions.push(ModelAssumption {
            id: "ASM-FEM-VOXEL-SCREENING".into(),
            description: format!(
                "Nicht-konformes Voxel-Ersatznetz ({}) dient nur zur Konzept-Vorpruefung und ist fuer freigaberelevante Richtlinien (industrial/production/accredited) fail-closed gesperrt.",
                fem_res.mesher_used
            ),
            conservative: false,
        });
    }
    let mut metrics = BTreeMap::from([
        (
            "integrity_schema_version".into(),
            cert.schema_version as f64,
        ),
        ("max_displacement_mm".into(), fem_res.max_displacement_mm),
        ("max_von_mises_mpa".into(), fem_res.max_von_mises_mpa),
        ("stress_uncertainty_mpa".into(), assessment.stress_u_mpa),
        (
            "stress_uncertainty_rel_pct".into(),
            assessment.total_stress_uncertainty_rel * 100.0,
        ),
        ("sigma_upper_bound_mpa".into(), assessment.sigma_upper_mpa),
        ("min_safety_factor".into(), fem_res.min_safety_factor),
        (
            "guard_banded_safety_factor".into(),
            assessment.guard_banded_sf,
        ),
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
        (
            "mesher_fidelity_tier".into(),
            assessment.mesher_fidelity.tier_code(),
        ),
        (
            "discretization_gci_verified".into(),
            match assessment.discretization_gci_verified {
                Some(true) => 1.0,
                Some(false) => -1.0,
                None => 0.0,
            },
        ),
        ("num_elements".into(), fem_res.num_elements as f64),
        ("num_dofs".into(), fem_res.num_dofs as f64),
        ("meshing_ms".into(), fem_res.meshing_ms),
        ("solve_ms".into(), fem_res.solve_ms),
    ]);
    if let Some(ref q) = fem_res.quality {
        metrics.insert("zz_stress_error_pct".into(), q.zz_stress_error_pct);
        metrics.insert("min_scaled_jacobian".into(), q.min_scaled_jacobian);
        metrics.insert("inverted_elements".into(), q.inverted_elements as f64);
        metrics.insert("degenerate_elements".into(), q.degenerate_elements as f64);
    }
    let summary_de = format!(
        "{:?}: FEM {} [v{} modellgebunden, numerisch geprueft, nicht physisch validiert] (max_vm={:.2} +/- {:.2} MPa [{:.1}%], SF_nom={:.2}, SF_guard={:.2} vs. >= {:.2}, u_max={:.4} mm, eq={:.2}%/{:.2}%)",
        verdict,
        fem_res.mesher_used,
        cert.schema_version,
        fem_res.max_von_mises_mpa,
        assessment.stress_u_mpa,
        assessment.total_stress_uncertainty_rel * 100.0,
        fem_res.min_safety_factor,
        assessment.guard_banded_sf,
        min_required_sf,
        fem_res.max_displacement_mm,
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
