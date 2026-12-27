//! Unified Engineering Domain Model:
//! - Strongly typed physical units (`LengthMm`, `ForceN`, `TorqueNm`, `Rpm`, `TemperatureDeltaK`)
//!   to prevent mm/m and unit-confusion defects at engine boundaries,
//! - Shared conservative uncertainty & guard-band verification gate (`VerificationVerdict`,
//!   `evaluate_upper_limit`, `evaluate_lower_limit`),
//! - Coupled `EngineeringScenario` evaluating Clamping Operating Envelope, Two-Stage B-Rep
//!   3D Wall Thickness, Gyroscopic Campbell Rotordynamics, and 3D Statistical TIR Monte-Carlo
//!   from a SINGLE synchronized physical operating point (shared temperature, RPM, loads, material).

use crate::clamping::{
    analyze_clamping_system, infer_clamping_config_from_part, ClampingAnalysisReport,
    ClampingVerdict,
};
use crate::eval::RebuildOutput;
use crate::metrology::{
    run_3d_tolerance_monte_carlo, BalancingAxis, MetrologyStatus, MonteCarlo3DConfig,
    MonteCarlo3DReport, Tolerance3DKind,
};
use crate::rotordynamics::{
    compute_campbell_diagram, CampbellConfig, CampbellReport, CampbellStatus,
};
use crate::wall_thickness::{
    analyze_wall_thickness_with_brep, WallThicknessReport, WallThicknessStatus,
};
use crate::{MaterialKind, PartDocument};
use serde::{Deserialize, Serialize};
use std::f64::consts::PI;

// ============================================================================
// 1. Typed Physical Quantities (Compile-Time Unit Safety at Engine Boundaries)
// ============================================================================

#[derive(Debug, Clone, Copy, PartialEq, PartialOrd, Serialize, Deserialize)]
#[serde(transparent)]
pub struct LengthMm(pub f64);

impl LengthMm {
    pub fn meters(self) -> f64 {
        self.0 * 1.0e-3
    }
    pub fn micrometers(self) -> f64 {
        self.0 * 1_000.0
    }
}

#[derive(Debug, Clone, Copy, PartialEq, PartialOrd, Serialize, Deserialize)]
#[serde(transparent)]
pub struct ForceN(pub f64);

#[derive(Debug, Clone, Copy, PartialEq, PartialOrd, Serialize, Deserialize)]
#[serde(transparent)]
pub struct TorqueNm(pub f64);

#[derive(Debug, Clone, Copy, PartialEq, PartialOrd, Serialize, Deserialize)]
#[serde(transparent)]
pub struct Rpm(pub f64);

impl Rpm {
    pub fn omega_rad_s(self) -> f64 {
        2.0 * PI * self.0 / 60.0
    }
}

#[derive(Debug, Clone, Copy, PartialEq, PartialOrd, Serialize, Deserialize)]
#[serde(transparent)]
pub struct TemperatureDeltaK(pub f64);

// ============================================================================
// 2. Unified Conservative Uncertainty & Guard-Band Decision Gate
// ============================================================================

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "SCREAMING_SNAKE_CASE")]
pub enum VerificationVerdict {
    Pass,
    Fail,
    NotVerified,
    SolverError,
}

/// Conservative ISO 14253-1 upper-limit decision rule:
/// - `value + U <= upper_limit` -> `Pass`
/// - `value - U > upper_limit`  -> `Fail`
/// - Otherwise (uncertainty band overlaps tolerance boundary, or invalid inputs) -> `NotVerified`.
pub fn evaluate_upper_limit(
    value: f64,
    expanded_uncertainty: f64,
    upper_limit: f64,
) -> VerificationVerdict {
    if !value.is_finite()
        || !expanded_uncertainty.is_finite()
        || expanded_uncertainty < 0.0
        || !upper_limit.is_finite()
    {
        return VerificationVerdict::NotVerified;
    }
    if value + expanded_uncertainty <= upper_limit + 1e-12 {
        VerificationVerdict::Pass
    } else if value - expanded_uncertainty > upper_limit + 1e-12 {
        VerificationVerdict::Fail
    } else {
        VerificationVerdict::NotVerified
    }
}

/// Conservative ISO 14253-1 lower-limit decision rule:
/// - `value - U >= lower_limit` -> `Pass`
/// - `value + U < lower_limit`  -> `Fail`
/// - Otherwise -> `NotVerified`.
pub fn evaluate_lower_limit(
    value: f64,
    expanded_uncertainty: f64,
    lower_limit: f64,
) -> VerificationVerdict {
    if !value.is_finite()
        || !expanded_uncertainty.is_finite()
        || expanded_uncertainty < 0.0
        || !lower_limit.is_finite()
    {
        return VerificationVerdict::NotVerified;
    }
    if value - expanded_uncertainty >= lower_limit - 1e-12 {
        VerificationVerdict::Pass
    } else if value + expanded_uncertainty < lower_limit - 1e-12 {
        VerificationVerdict::Fail
    } else {
        VerificationVerdict::NotVerified
    }
}

// ============================================================================
// 3. Coupled Engineering Scenario & Joint Operating Envelope Gate
// ============================================================================

/// Revision-bound manufacturer product specification (e.g. Hainbuch TOPlus mini 65, Rev. 2026-A)
/// cryptographically binding normative catalog limits (max speed, max axial draw force,
/// clamping force ceiling, and permissible workpiece diameter range) to a specific product
/// revision and datasheet SHA-256 hash.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ManufacturerSpecBinding {
    pub manufacturer: String,
    pub product_family: String,
    pub product_code: String,
    pub product_revision: String,
    pub datasheet_ref: String,
    /// 64-hex SHA-256 digest of the authoritative manufacturer specification / datasheet.
    pub spec_sha256: String,
    pub max_rpm: Rpm,
    pub max_axial_draw_force_n: ForceN,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_clamping_force_n: Option<ForceN>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub min_workpiece_od_mm: Option<LengthMm>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_workpiece_od_mm: Option<LengthMm>,
}

impl ManufacturerSpecBinding {
    /// Computes a deterministic canonical SHA-256 digest over all normative specification fields.
    pub fn compute_canonical_spec_sha256(&self) -> String {
        let payload = serde_json::json!({
            "manufacturer": self.manufacturer.trim(),
            "product_family": self.product_family.trim(),
            "product_code": self.product_code.trim(),
            "product_revision": self.product_revision.trim(),
            "datasheet_ref": self.datasheet_ref.trim(),
            "max_rpm": self.max_rpm.0,
            "max_axial_draw_force_n": self.max_axial_draw_force_n.0,
            "max_clamping_force_n": self.max_clamping_force_n.map(|f| f.0),
            "min_workpiece_od_mm": self.min_workpiece_od_mm.map(|l| l.0),
            "max_workpiece_od_mm": self.max_workpiece_od_mm.map(|l| l.0),
        });
        let mut out = String::new();
        crate::cache::write_canonical_json(&payload, &mut out);
        crate::drawing::sha256_hex(out.as_bytes())
    }

    /// Populates `spec_sha256` with [`Self::compute_canonical_spec_sha256`].
    pub fn with_computed_hash(mut self) -> Self {
        self.spec_sha256 = self.compute_canonical_spec_sha256();
        self
    }

    /// Validates structural & provenance integrity of the revision binding itself.
    pub fn validate_integrity(&self) -> Vec<String> {
        let mut errs = Vec::new();
        if self.manufacturer.trim().is_empty() {
            errs.push("Herstellername (manufacturer) fehlt.".into());
        }
        if self.product_code.trim().is_empty() {
            errs.push("Produktkennung (product_code) fehlt.".into());
        }
        if self.product_revision.trim().is_empty() {
            errs.push("Produktrevision (product_revision) fehlt.".into());
        }
        if self.datasheet_ref.trim().is_empty() {
            errs.push("Datenblatt-Referenz (datasheet_ref) fehlt.".into());
        }
        if self.spec_sha256.len() != 64 || !self.spec_sha256.bytes().all(|b| b.is_ascii_hexdigit())
        {
            errs.push(
                "Ungueltiger spec_sha256-Hash (erwartet 64 Hex-Zeichen fuer Herstellerdatenblatt)."
                    .into(),
            );
        } else {
            let expected_sha = self.compute_canonical_spec_sha256();
            if !self.spec_sha256.eq_ignore_ascii_case(&expected_sha) {
                errs.push(format!(
                    "Herstellerspezifikation spec_sha256 stimmt nicht mit den kanonischen Datenblattwerten ueberein (erwartet {}..., erhalten {}...) — Datenblattbindung moeglicherweise manipuliert.",
                    &expected_sha[..16],
                    &self.spec_sha256[..16]
                ));
            }
        }
        if !self.max_rpm.0.is_finite() || self.max_rpm.0 <= 0.0 {
            errs.push("Hersteller-Grenzdrehzahl max_rpm muss endlich und > 0 sein.".into());
        }
        if !self.max_axial_draw_force_n.0.is_finite() || self.max_axial_draw_force_n.0 <= 0.0 {
            errs.push(
                "Hersteller-Maximalzugkraft max_axial_draw_force_n muss endlich und > 0 sein."
                    .into(),
            );
        }
        if let Some(fmax) = self.max_clamping_force_n {
            if !fmax.0.is_finite() || fmax.0 <= 0.0 {
                errs.push(
                    "Hersteller-Maximalspannkraft max_clamping_force_n muss endlich und > 0 sein."
                        .into(),
                );
            }
        }
        if let Some(dmin) = self.min_workpiece_od_mm {
            if !dmin.0.is_finite() || dmin.0 <= 0.0 {
                errs.push("min_workpiece_od_mm muss endlich und > 0 sein.".into());
            }
        }
        if let Some(dmax) = self.max_workpiece_od_mm {
            if !dmax.0.is_finite() || dmax.0 <= 0.0 {
                errs.push("max_workpiece_od_mm muss endlich und > 0 sein.".into());
            }
        }
        if let (Some(dmin), Some(dmax)) = (self.min_workpiece_od_mm, self.max_workpiece_od_mm) {
            if dmin.0.is_finite() && dmax.0.is_finite() && dmin.0 > dmax.0 {
                errs.push("Ungueltiger Werkstueck-Spannbereich (min_workpiece_od_mm > max_workpiece_od_mm).".into());
            }
        }
        errs
    }

    /// Checks whether an [`EngineeringScenario`] operates strictly within this bound product revision's limits.
    pub fn check_scenario_compliance(&self, scenario: &EngineeringScenario) -> Vec<String> {
        let mut violations = self.validate_integrity();
        let tag = format!(
            "{} {} Rev. {} ({})",
            self.manufacturer.trim(),
            self.product_code.trim(),
            self.product_revision.trim(),
            self.datasheet_ref.trim()
        );
        if scenario.operating_rpm.0 > self.max_rpm.0 + 1e-6 {
            violations.push(format!(
                "Herstellerspezifikation {tag}: Betriebsdrehzahl {:.0} rpm ueberschreitet max_rpm {:.0} rpm.",
                scenario.operating_rpm.0, self.max_rpm.0
            ));
        }
        if let Some(sc_mfg) = scenario.manufacturer_max_rpm {
            if sc_mfg.0 > self.max_rpm.0 + 1e-6 {
                violations.push(format!(
                    "Herstellerspezifikation {tag}: Szenario manufacturer_max_rpm {:.0} rpm ueberschreitet revidierte Datenblattgrenze {:.0} rpm.",
                    sc_mfg.0, self.max_rpm.0
                ));
            }
        }
        if scenario.axial_draw_force.0 > self.max_axial_draw_force_n.0 + 1e-6 {
            violations.push(format!(
                "Herstellerspezifikation {tag}: Zugkraft {:.0} N ueberschreitet max_axial_draw_force_n {:.0} N.",
                scenario.axial_draw_force.0, self.max_axial_draw_force_n.0
            ));
        }
        if let Some(dmin) = self.min_workpiece_od_mm {
            if scenario.workpiece_od.0 < dmin.0 - 1e-6 {
                violations.push(format!(
                    "Herstellerspezifikation {tag}: Werkstueck-AD {:.2} mm unterhalb min_workpiece_od_mm {:.2} mm.",
                    scenario.workpiece_od.0, dmin.0
                ));
            }
        }
        if let Some(dmax) = self.max_workpiece_od_mm {
            if scenario.workpiece_od.0 > dmax.0 + 1e-6 {
                violations.push(format!(
                    "Herstellerspezifikation {tag}: Werkstueck-AD {:.2} mm oberhalb max_workpiece_od_mm {:.2} mm.",
                    scenario.workpiece_od.0, dmax.0
                ));
            }
        }
        violations
    }
}

/// Shared multi-physics operating scenario synchronizing speed, temperature, clamping loads,
/// overhang, material, and minimum wall/runout criteria across all Hainbuch precision engines.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct EngineeringScenario {
    pub operating_rpm: Rpm,
    #[serde(default)]
    pub manufacturer_max_rpm: Option<Rpm>,
    /// Optional revision-bound manufacturer specification (datasheet SHA-256 + product revision).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub manufacturer_spec: Option<ManufacturerSpecBinding>,
    pub delta_temp_k: TemperatureDeltaK,
    pub axial_draw_force: ForceN,
    #[serde(default = "default_scenario_cone_half_angle_deg")]
    pub cone_half_angle_deg: f64,
    pub cutting_torque: TorqueNm,
    pub axial_cutting_force: ForceN,
    pub workpiece_od: LengthMm,
    pub workpiece_id: LengthMm,
    pub workpiece_material: MaterialKind,
    pub workpiece_friction_mu: f64,
    #[serde(default = "default_scenario_friction_uncertainty_pct")]
    pub friction_uncertainty_pct: f64,
    pub min_wall: LengthMm,
    pub target_max_tir_um: f64,
    pub overhang: LengthMm,
    pub bearing_stiffness_n_mm: f64,
    pub spin_axis: BalancingAxis,
    /// Optional authoritative 3D structural FEM load case bound into `EngineeringEvidenceGraph`.
    /// When set, `attach_fem_evidence` and `evaluate_release` enforce that the attached FEM result
    /// matches this exact load case, and any change to forces, supports, faces, or mesher
    /// invalidates `NODE_STRUCTURAL_FEM` automatically.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub structural_fem_load_case: Option<crate::fem::FemConfig>,
}

fn default_scenario_friction_uncertainty_pct() -> f64 {
    15.0
}

fn default_scenario_cone_half_angle_deg() -> f64 {
    15.0
}

impl EngineeringScenario {
    /// Returns the strictest applicable manufacturer maximum rotational speed (rpm), enforcing
    /// any revision-bound [`ManufacturerSpecBinding`] ceiling over an ad-hoc override.
    pub fn effective_manufacturer_max_rpm(&self) -> Option<f64> {
        match (
            self.manufacturer_max_rpm.map(|r| r.0),
            self.manufacturer_spec.as_ref().map(|s| s.max_rpm.0),
        ) {
            (Some(a), Some(b)) => Some(a.min(b)),
            (Some(a), None) => Some(a),
            (None, Some(b)) => Some(b),
            (None, None) => None,
        }
    }
}

impl Default for EngineeringScenario {
    fn default() -> Self {
        Self {
            operating_rpm: Rpm(6_000.0),
            manufacturer_max_rpm: Some(Rpm(8_000.0)),
            manufacturer_spec: None,
            delta_temp_k: TemperatureDeltaK(15.0),
            axial_draw_force: ForceN(42_000.0),
            cone_half_angle_deg: default_scenario_cone_half_angle_deg(),
            cutting_torque: TorqueNm(110.0),
            axial_cutting_force: ForceN(2_000.0),
            workpiece_od: LengthMm(40.0),
            workpiece_id: LengthMm(0.0),
            workpiece_material: MaterialKind::AlloySteel42CrMo4,
            workpiece_friction_mu: 0.22,
            friction_uncertainty_pct: default_scenario_friction_uncertainty_pct(),
            min_wall: LengthMm(2.0),
            target_max_tir_um: 18.0,
            overhang: LengthMm(55.0),
            bearing_stiffness_n_mm: 220_000.0,
            spin_axis: BalancingAxis::Y,
            structural_fem_load_case: None,
        }
    }
}

/// Joint multi-physics engineering release report produced from a single [`EngineeringScenario`].
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CoupledEnvelopeReport {
    pub overall_verdict: VerificationVerdict,
    pub passed: bool,
    pub clamping_verdict: VerificationVerdict,
    pub wall_thickness_verdict: VerificationVerdict,
    pub rotordynamics_verdict: VerificationVerdict,
    pub monte_carlo_verdict: VerificationVerdict,
    pub limiting_factors: Vec<String>,
    pub coupled_thermal_drift_um: f64,
    pub clamping: Option<ClampingAnalysisReport>,
    pub wall_thickness: Option<WallThicknessReport>,
    pub rotordynamics: Option<CampbellReport>,
    pub monte_carlo_3d: MonteCarlo3DReport,
    pub summary_de: String,
}

/// Evaluates Clamping, Two-Stage B-Rep Wall Thickness, Campbell Rotordynamics, and 3D TIR
/// Monte-Carlo together from one synchronized [`EngineeringScenario`].
pub fn evaluate_coupled_engineering_envelope(
    doc: &PartDocument,
    build: &RebuildOutput,
    scenario: &EngineeringScenario,
) -> CoupledEnvelopeReport {
    let mut limiting_factors = Vec::new();

    // 1. Clamping system coupled to shared operating_rpm, manufacturer_max_rpm, delta_temp_k & loads
    let mut ccfg = infer_clamping_config_from_part(doc, build);
    ccfg.axial_draw_force_n = scenario.axial_draw_force.0;
    ccfg.cutting_torque_nm = scenario.cutting_torque.0;
    ccfg.axial_cutting_force_n = scenario.axial_cutting_force.0;
    ccfg.workpiece_od_mm = scenario.workpiece_od.0;
    ccfg.workpiece_id_mm = scenario.workpiece_id.0;
    ccfg.workpiece_material = scenario.workpiece_material;
    ccfg.workpiece_friction_mu = scenario.workpiece_friction_mu;
    ccfg.friction_uncertainty_pct = scenario.friction_uncertainty_pct;
    ccfg.cone_half_angle_deg = scenario.cone_half_angle_deg;
    ccfg.delta_temp_c = scenario.delta_temp_k.0;
    ccfg.operating_rpm = scenario.operating_rpm.0;
    let eff_mfg_max_rpm = scenario.effective_manufacturer_max_rpm();
    ccfg.manufacturer_max_rpm = eff_mfg_max_rpm;
    ccfg.max_clamping_force_n = scenario
        .manufacturer_spec
        .as_ref()
        .and_then(|spec| spec.max_clamping_force_n.map(|f| f.0));
    ccfg.max_rpm = eff_mfg_max_rpm
        .map(|r| (r * 1.35).max(scenario.operating_rpm.0 * 1.25))
        .unwrap_or(scenario.operating_rpm.0 * 2.0)
        .max(6_000.0);

    let spec_violations: Vec<String> = scenario
        .manufacturer_spec
        .as_ref()
        .map(|spec| spec.check_scenario_compliance(scenario))
        .unwrap_or_default();

    let (clamping_opt, mut clamping_verdict) = match analyze_clamping_system(&ccfg) {
        Ok(rep) => {
            let v = match rep.verdict {
                ClampingVerdict::Pass => VerificationVerdict::Pass,
                ClampingVerdict::Fail => {
                    limiting_factors.push(format!(
                        "Spannkraft: {}",
                        rep.operating_envelope.limiting_factor
                    ));
                    VerificationVerdict::Fail
                }
                ClampingVerdict::NotVerified => VerificationVerdict::NotVerified,
            };
            (Some(rep), v)
        }
        Err(e) => {
            limiting_factors.push(format!("Spannkraft-Eingabefehler: {e}"));
            (None, VerificationVerdict::SolverError)
        }
    };
    if !spec_violations.is_empty() {
        for sv in spec_violations {
            limiting_factors.push(sv);
        }
        if clamping_verdict != VerificationVerdict::SolverError {
            clamping_verdict = VerificationVerdict::Fail;
        }
    }
    if let (Some(ref spec), Some(ref rep)) = (&scenario.manufacturer_spec, &clamping_opt) {
        if let Some(fmax) = spec.max_clamping_force_n {
            let static_peak_nom_n =
                (rep.static_radial_force_n + rep.thermal_radial_shift_n).max(0.0);
            let peak_radial_n = rep
                .worst_case_static_radial_force_n
                .max(rep.operating_point.effective_radial_force_n)
                .max(static_peak_nom_n);
            if peak_radial_n > fmax.0 + 1e-6 {
                limiting_factors.push(format!(
                    "Herstellerspezifikation {} Rev. {}: Deterministische Worst-Case-Spannkraft {:.0} N (nominal {:.0} N, GUM-RSS {:.0} N) > max_clamping_force_n {:.0} N.",
                    spec.product_code,
                    spec.product_revision,
                    peak_radial_n,
                    static_peak_nom_n,
                    rep.gum_rss_static_radial_force_upper_n,
                    fmax.0
                ));
                if clamping_verdict != VerificationVerdict::SolverError {
                    clamping_verdict = VerificationVerdict::Fail;
                }
            }
        }
    }

    // 2. Two-stage B-Rep wall thickness + 4-DOF gyroscopic Campbell diagram from active solid
    let (wall_opt, wall_verdict, rotor_opt, rotor_verdict) = if let Some(ref solid) = build.solid {
        let wt = analyze_wall_thickness_with_brep(solid, &build.mesh, scenario.min_wall.0);
        let wv = match wt.status {
            WallThicknessStatus::Pass => VerificationVerdict::Pass,
            WallThicknessStatus::Fail => {
                limiting_factors.push(format!(
                    "Wandstaerke: t_min={:.2} mm < {:.2} mm",
                    wt.min_thickness_mm, scenario.min_wall.0
                ));
                VerificationVerdict::Fail
            }
            WallThicknessStatus::NotVerified => {
                limiting_factors.push("Wandstaerke: NOT_VERIFIED (Abdeckung/Unsicherheit)".into());
                VerificationVerdict::NotVerified
            }
        };

        let inertia = solid.inertia_tensor();
        let camp_cfg = CampbellConfig {
            spin_axis: scenario.spin_axis,
            operating_rpm: scenario.operating_rpm.0,
            max_rpm: ccfg.max_rpm.max(scenario.operating_rpm.0 * 2.0),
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
        let rv = match cb.status {
            CampbellStatus::Pass => VerificationVerdict::Pass,
            CampbellStatus::Fail => {
                limiting_factors.push("Rotordynamik: Resonanzabstand unterschritten".into());
                VerificationVerdict::Fail
            }
            CampbellStatus::NotVerified => {
                limiting_factors.push("Rotordynamik: NOT_VERIFIED".into());
                VerificationVerdict::NotVerified
            }
        };
        (Some(wt), wv, Some(cb), rv)
    } else {
        limiting_factors.push("Kein gueltiger 3D-B-Rep-Koerper vorhanden".into());
        (
            None,
            VerificationVerdict::NotVerified,
            None,
            VerificationVerdict::NotVerified,
        )
    };

    // 3. Coupled 3D TIR Monte-Carlo: thermal drift scales directly with scenario.delta_temp_k
    let thermal_drift_um = (doc.material.thermal_expansion_per_k()
        * scenario.workpiece_od.micrometers()
        * 0.5
        * scenario.delta_temp_k.0.abs()
        * 0.35)
        .max(0.5);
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
    let mc_verdict = match mc.status {
        MetrologyStatus::Pass => VerificationVerdict::Pass,
        MetrologyStatus::Fail => {
            limiting_factors.push(format!(
                "3D-Rundlauf: P99.73={:.1} um > {:.1} um (Cpk_q={:.2})",
                mc.p9973_tir_um, scenario.target_max_tir_um, mc.cpk_quantile
            ));
            VerificationVerdict::Fail
        }
        MetrologyStatus::NotVerified => VerificationVerdict::NotVerified,
    };

    let all_verdicts = [clamping_verdict, wall_verdict, rotor_verdict, mc_verdict];
    let overall_verdict = if all_verdicts
        .iter()
        .any(|&v| matches!(v, VerificationVerdict::SolverError))
    {
        VerificationVerdict::SolverError
    } else if all_verdicts
        .iter()
        .any(|&v| matches!(v, VerificationVerdict::Fail))
    {
        VerificationVerdict::Fail
    } else if all_verdicts
        .iter()
        .any(|&v| matches!(v, VerificationVerdict::NotVerified))
    {
        VerificationVerdict::NotVerified
    } else {
        VerificationVerdict::Pass
    };
    let passed = overall_verdict == VerificationVerdict::Pass;

    let summary_de = format!(
        "{:?} (Gekoppeltes Szenario n={:.0} rpm, dT={:+.1} K): Spannkraft={:?}, Wandstaerke={:?}, Rotordynamik={:?}, 3D-TIR={:?}.",
        overall_verdict,
        scenario.operating_rpm.0,
        scenario.delta_temp_k.0,
        clamping_verdict,
        wall_verdict,
        rotor_verdict,
        mc_verdict,
    );

    CoupledEnvelopeReport {
        overall_verdict,
        passed,
        clamping_verdict,
        wall_thickness_verdict: wall_verdict,
        rotordynamics_verdict: rotor_verdict,
        monte_carlo_verdict: mc_verdict,
        limiting_factors,
        coupled_thermal_drift_um: thermal_drift_um,
        clamping: clamping_opt,
        wall_thickness: wall_opt,
        rotordynamics: rotor_opt,
        monte_carlo_3d: mc,
        summary_de,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn typed_units_guard_band_and_coupled_scenario_propagate_temperature_and_rpm() {
        assert!((LengthMm(50.0).meters() - 0.05).abs() < 1e-12);
        assert!((Rpm(6_000.0).omega_rad_s() - 200.0 * PI).abs() < 1e-9);

        // Conservative ISO 14253-1 guard-band gate: 8 +/- 3 um vs 10 um limit -> NotVerified!
        assert_eq!(
            evaluate_upper_limit(8.0, 3.0, 10.0),
            VerificationVerdict::NotVerified
        );
        assert_eq!(
            evaluate_upper_limit(6.5, 3.0, 10.0),
            VerificationVerdict::Pass
        );
        assert_eq!(
            evaluate_upper_limit(13.5, 3.0, 10.0),
            VerificationVerdict::Fail
        );
        assert_eq!(
            evaluate_lower_limit(2.0, 0.2, 1.5),
            VerificationVerdict::Pass
        );
        assert_eq!(
            evaluate_lower_limit(1.6, 0.2, 1.5),
            VerificationVerdict::NotVerified
        );

        let doc = PartDocument::sample_hainbuch_flange();
        let build = doc.rebuild(0.2);
        let ok_sc = EngineeringScenario::default();
        let rep_ok = evaluate_coupled_engineering_envelope(&doc, &build, &ok_sc);
        assert_eq!(
            rep_ok.overall_verdict,
            VerificationVerdict::Pass,
            "{}",
            rep_ok.summary_de
        );

        // Exceeding manufacturer max RPM must fail the coupled envelope immediately
        let mut over_sc = ok_sc;
        over_sc.operating_rpm = Rpm(9_500.0);
        over_sc.manufacturer_max_rpm = Some(Rpm(8_000.0));
        let rep_over = evaluate_coupled_engineering_envelope(&doc, &build, &over_sc);
        assert_eq!(rep_over.overall_verdict, VerificationVerdict::Fail);
        assert_eq!(rep_over.clamping_verdict, VerificationVerdict::Fail);
    }
}
