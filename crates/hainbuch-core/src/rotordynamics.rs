//! Speed-Dependent Gyroscopic Rotordynamics & Campbell Diagram Engine.
//!
//! Solves the coupled 4-DOF overhung Jeffcott / Stodola-Green gyroscopic rotor model
//! directly from exact OpenCASCADE B-Rep `MassProperties` and `InertiaTensor`:
//! - Polar mass moment of inertia `I_p` and transverse moment `I_t` along the chosen spin axis,
//! - Spindle nose radial bearing stiffness `k_r`, angular bearing span `S` (`k_theta`), and
//!   CoM overhang `L`,
//! - Exact forward-whirl (`+`) and backward-whirl (`-`) natural frequency branches `f1-, f1+, f2-, f2+`
//!   via guaranteed bracketed root isolation (`P_s(0) > 0`, `P_s(sqrt(k_r/m)) <= 0`, `P_s(+inf) > 0`),
//! - Exact bisection-refined critical speed crossings for `1X` unbalance, `2X` misalignment,
//!   and optional `Z*X` cutter tooth-pass harmonics,
//! - API 610 / ISO 21940 separation margin audit at `operating_rpm`.

use crate::metrology::BalancingAxis;
use crate::verify::OverallEngineeringVerdict;
use hainbuch_kernel::{InertiaTensor, MassProperties};
use serde::{Deserialize, Serialize};
use std::f64::consts::PI;

pub use crate::fem::{
    evaluate_combined_modal_campbell_verdict, CombinedModalCampbellVerdict,
    ModalCampbellFrequencyDiscrepancy,
};

/// Maximum physically credible rotor rim tangential velocity (m/s) for linear rigid-rotor
/// metallic shaft-bearing Campbell analysis (Mach ~1.3 in air; steel thin-ring hoop stress
/// already reaches ~1,590 MPa at 450 m/s, exceeding structural steel yield/UTS).
pub const CAMPBELL_MAX_PHYSICAL_TIP_SPEED_M_S: f64 = 450.0;

/// Maximum physically credible thin-ring centrifugal hoop stress reference `rho * v_tip^2` (MPa)
/// before a linear shaft-bearing model is unequivocally outside metallic rotor burst validity.
pub const CAMPBELL_MAX_PHYSICAL_HOOP_STRESS_MPA: f64 = 1_500.0;

/// Upper physical operating-speed envelope (RPM) for mechanical spindle/rotor Campbell screening.
pub const CAMPBELL_MAX_PHYSICAL_OPERATING_RPM: f64 = 500_000.0;

/// Upper physical resonance search window ceiling (RPM) preventing unphysical sweep overflow
/// (e.g. `1e9 rpm` -> `2.5e9 rpm` search window).
pub const CAMPBELL_MAX_PHYSICAL_SEARCH_RPM: f64 = 1_250_000.0;

/// Strict validated Campbell RPM inputs returned by [`validate_campbell_rpm_inputs`].
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct ValidatedCampbellRpmInputs {
    pub operating_rpm: f64,
    pub max_rpm: f64,
    pub max_rpm_was_defaulted: bool,
}

/// Strictly validates Campbell diagram RPM inputs without silent clamping or fallback.
///
/// - Rejects non-finite, zero, or negative `operating_rpm`.
/// - Rejects `operating_rpm > CAMPBELL_MAX_PHYSICAL_OPERATING_RPM` (e.g. `1e9 rpm`).
/// - When `max_rpm` is `Some(m)`, rejects non-finite, `<= 0`, `< operating_rpm`, or
///   `> CAMPBELL_MAX_PHYSICAL_SEARCH_RPM`.
/// - When `max_rpm` is `None`, derives a documented default window `(2.5 * operating_rpm).max(24_000)`
///   capped cleanly at `CAMPBELL_MAX_PHYSICAL_SEARCH_RPM`.
pub fn validate_campbell_rpm_inputs(
    operating_rpm: f64,
    max_rpm: Option<f64>,
) -> Result<ValidatedCampbellRpmInputs, String> {
    if !operating_rpm.is_finite() || operating_rpm <= 0.0 {
        return Err(format!(
            "Invalid Campbell operating_rpm={operating_rpm}: must be finite and > 0 rpm."
        ));
    }
    if operating_rpm > CAMPBELL_MAX_PHYSICAL_OPERATING_RPM {
        return Err(format!(
            "Invalid Campbell operating_rpm={operating_rpm:.3e} rpm: exceeds physical spindle/rotor operating-speed validity ceiling ({CAMPBELL_MAX_PHYSICAL_OPERATING_RPM:.0} rpm)."
        ));
    }
    match max_rpm {
        Some(m) => {
            if !m.is_finite() || m <= 0.0 {
                return Err(format!(
                    "Invalid Campbell max_rpm={m}: must be finite and > 0 rpm."
                ));
            }
            if m < operating_rpm {
                return Err(format!(
                    "Invalid Campbell max_rpm={m:.2} rpm: must be >= operating_rpm ({operating_rpm:.2} rpm)."
                ));
            }
            if m > CAMPBELL_MAX_PHYSICAL_SEARCH_RPM {
                return Err(format!(
                    "Invalid Campbell max_rpm={m:.3e} rpm: exceeds physical resonance search ceiling ({CAMPBELL_MAX_PHYSICAL_SEARCH_RPM:.0} rpm)."
                ));
            }
            Ok(ValidatedCampbellRpmInputs {
                operating_rpm,
                max_rpm: m,
                max_rpm_was_defaulted: false,
            })
        }
        None => {
            let derived = (operating_rpm * 2.5)
                .max(default_max_rpm())
                .min(CAMPBELL_MAX_PHYSICAL_SEARCH_RPM);
            Ok(ValidatedCampbellRpmInputs {
                operating_rpm,
                max_rpm: derived,
                max_rpm_was_defaulted: true,
            })
        }
    }
}

fn default_operating_rpm() -> f64 {
    8_000.0
}
fn default_max_rpm() -> f64 {
    24_000.0
}
fn default_rpm_steps() -> usize {
    49
}
fn default_bearing_stiffness_n_mm() -> f64 {
    250_000.0 // 250 N/um typical HSK-A63 / precision angular-contact spindle nose stiffness
}
fn default_bearing_span_mm() -> f64 {
    90.0
}
fn default_overhang_mm() -> f64 {
    55.0
}
fn default_min_separation_margin_pct() -> f64 {
    20.0
}
fn default_bearing_damping_ratio() -> f64 {
    0.04 // Typical precision angular-contact spindle bearing viscous damping ratio zeta
}
fn default_bearing_anisotropy_ratio() -> f64 {
    1.0 // 1.0 = isotropic; < 1.0 = orthotropic bearing housing k_minor / k_major
}

/// Configuration for speed-dependent gyroscopic Campbell diagram analysis.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CampbellConfig {
    #[serde(default)]
    pub spin_axis: BalancingAxis,
    /// Target operating spindle speed in RPM.
    #[serde(default = "default_operating_rpm")]
    pub operating_rpm: f64,
    /// Upper RPM limit of the Campbell diagram sweep.
    #[serde(default = "default_max_rpm")]
    pub max_rpm: f64,
    /// Number of RPM sweep samples (`9..=241`).
    #[serde(default = "default_rpm_steps")]
    pub rpm_steps: usize,
    /// Radial spindle-nose bearing stiffness `k_r` in N/mm (`250_000` N/mm = `250` N/um).
    #[serde(default = "default_bearing_stiffness_n_mm")]
    pub bearing_stiffness_n_mm: f64,
    /// Effective front-to-rear spindle bearing support span `S` in mm (sets angular stiffness `k_theta = 0.5 * k_r * S^2`).
    #[serde(default = "default_bearing_span_mm")]
    pub bearing_span_mm: f64,
    /// Axial overhang `L` from front spindle nose bearing to rotor center of mass in mm.
    #[serde(default = "default_overhang_mm")]
    pub overhang_mm: f64,
    /// Optional cutter flute / jaw-lobe harmonic count (`0` = disabled; e.g. `3` for 3-segment collet or 4-flute mill).
    #[serde(default)]
    pub harmonic_order: u32,
    /// Minimum required speed separation margin from critical speeds at `operating_rpm` in `%` (typically `20%`).
    #[serde(default = "default_min_separation_margin_pct")]
    pub min_separation_margin_pct: f64,
    /// Modal viscous bearing damping ratio `zeta` in `[0.0, 0.7)` (default `0.04`).
    #[serde(default = "default_bearing_damping_ratio")]
    pub bearing_damping_ratio: f64,
    /// Orthotropic bearing stiffness ratio `k_minor / k_major` in `[0.2, 1.0]` (`1.0` = isotropic).
    #[serde(default = "default_bearing_anisotropy_ratio")]
    pub bearing_anisotropy_ratio: f64,
    /// Optional residual static unbalance `U = m * e` in `g·mm` for synchronous 1X orbit response prediction.
    #[serde(default)]
    pub residual_unbalance_g_mm: f64,
}

impl Default for CampbellConfig {
    fn default() -> Self {
        Self {
            spin_axis: BalancingAxis::Y,
            operating_rpm: default_operating_rpm(),
            max_rpm: default_max_rpm(),
            rpm_steps: default_rpm_steps(),
            bearing_stiffness_n_mm: default_bearing_stiffness_n_mm(),
            bearing_span_mm: default_bearing_span_mm(),
            overhang_mm: default_overhang_mm(),
            harmonic_order: 0,
            min_separation_margin_pct: default_min_separation_margin_pct(),
            bearing_damping_ratio: default_bearing_damping_ratio(),
            bearing_anisotropy_ratio: default_bearing_anisotropy_ratio(),
            residual_unbalance_g_mm: 0.0,
        }
    }
}

/// Explicit 3-state verification verdict for rotordynamics Campbell analysis.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum CampbellStatus {
    Pass,
    Fail,
    NotVerified,
}

/// Physical operating-envelope validity classification for a Campbell rotordynamics evaluation.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "SCREAMING_SNAKE_CASE")]
pub enum CampbellPhysicalValidityVerdict {
    ValidWithinPhysicalEnvelope,
    OutOfPhysicalValidity,
    InvalidInput,
    #[default]
    NotVerified,
}

/// Transparent physical-envelope diagnostics (rim velocity, thin-ring centrifugal hoop stress,
/// and speed/search-window validity ceilings) preventing unphysical `PASS` claims (e.g. `1e9 rpm`).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CampbellPhysicalValidity {
    pub verdict: CampbellPhysicalValidityVerdict,
    pub bounding_outer_radius_mm: f64,
    pub v_tip_m_s: f64,
    pub centrifugal_hoop_stress_mpa: f64,
    pub max_allowed_tip_speed_m_s: f64,
    pub max_allowed_hoop_stress_mpa: f64,
    pub max_allowed_operating_rpm: f64,
    pub max_allowed_search_rpm: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub validity_limit_reason: Option<String>,
}

impl Default for CampbellPhysicalValidity {
    fn default() -> Self {
        Self {
            verdict: CampbellPhysicalValidityVerdict::NotVerified,
            bounding_outer_radius_mm: 0.0,
            v_tip_m_s: 0.0,
            centrifugal_hoop_stress_mpa: 0.0,
            max_allowed_tip_speed_m_s: CAMPBELL_MAX_PHYSICAL_TIP_SPEED_M_S,
            max_allowed_hoop_stress_mpa: CAMPBELL_MAX_PHYSICAL_HOOP_STRESS_MPA,
            max_allowed_operating_rpm: CAMPBELL_MAX_PHYSICAL_OPERATING_RPM,
            max_allowed_search_rpm: CAMPBELL_MAX_PHYSICAL_SEARCH_RPM,
            validity_limit_reason: Some("Physical validity envelope not yet evaluated.".into()),
        }
    }
}

/// Explicit physical model formulation class for [`CampbellReport`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum RotorModelKind {
    /// Reduced 4-DOF rigid-rotor lumped-inertia gyroscopic shaft-bearing model (overhung
    /// Jeffcott / Stodola-Green with discrete spindle bearing stiffness `k_r`, span `S`, overhang `L`).
    #[default]
    Reduced1DLumpedTimoshenkoShaftBearing,
}

/// Explicit provenance & modeling-assumption record attached to every [`CampbellReport`],
/// preventing false equivalence with 3D continuum elastic modal FEM frequencies.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RotorModelProvenance {
    pub model_kind: RotorModelKind,
    pub geometry_source: String,
    pub spin_axis: BalancingAxis,
    pub mass_kg: f64,
    pub polar_inertia_ip_kg_m2: f64,
    pub transverse_inertia_it_kg_m2: f64,
    pub bearing_stiffness_n_mm: f64,
    pub bearing_span_mm: f64,
    pub overhang_mm: f64,
    pub bearing_damping_ratio: f64,
    pub bearing_anisotropy_ratio: f64,
    /// Always `true`: reduced 1D shaft-bearing critical speeds are NOT equivalent to 3D continuum
    /// rigidly-clamped elastic body eigenfrequencies.
    pub not_equivalent_to_3d_continuum_modal: bool,
    /// Always `false`: analytical shaft-bearing model alone is not an experimental spin test.
    pub externally_physically_validated: bool,
    pub explanation: String,
}

impl Default for RotorModelProvenance {
    fn default() -> Self {
        Self {
            model_kind: RotorModelKind::Reduced1DLumpedTimoshenkoShaftBearing,
            geometry_source: "OCCT B-Rep MassProperties + InertiaTensor".into(),
            spin_axis: BalancingAxis::Y,
            mass_kg: 0.0,
            polar_inertia_ip_kg_m2: 0.0,
            transverse_inertia_it_kg_m2: 0.0,
            bearing_stiffness_n_mm: 0.0,
            bearing_span_mm: 0.0,
            overhang_mm: 0.0,
            bearing_damping_ratio: 0.0,
            bearing_anisotropy_ratio: 1.0,
            not_equivalent_to_3d_continuum_modal: true,
            externally_physically_validated: false,
            explanation: "Reduced 4-DOF overhung lumped-inertia gyroscopic shaft-bearing model (rigid rotor mass/inertia on elastic spindle bearings); NOT equivalent to 3D continuum elastic modal FEM with rigid clamping.".into(),
        }
    }
}

/// Whirl direction of a gyroscopic rotor mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum WhirlDirection {
    Forward,
    Backward,
}

/// One RPM point on the Campbell diagram containing all 4 coupled natural frequency branches.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CampbellSpeedPoint {
    pub rpm: f64,
    pub sync_1x_hz: f64,
    pub sync_2x_hz: f64,
    pub mode1_backward_hz: f64,
    pub mode1_forward_hz: f64,
    pub mode2_backward_hz: f64,
    pub mode2_forward_hz: f64,
}

/// Exact critical speed crossing between a rotor whirl branch and an excitation order line (`order * RPM / 60`).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CriticalSpeedCrossing {
    pub mode_number: u8,
    pub whirl: WhirlDirection,
    pub excitation_order: u32,
    pub critical_rpm: f64,
    pub frequency_hz: f64,
    pub separation_from_operating_pct: f64,
}

/// Complete speed-dependent gyroscopic rotordynamics & Campbell diagram report.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CampbellReport {
    pub status: CampbellStatus,
    pub passed: bool,
    pub rotor_mass_kg: f64,
    pub polar_inertia_kg_m2: f64,
    pub transverse_inertia_kg_m2: f64,
    pub gyroscopic_ratio_ip_over_it: f64,
    pub static_mode1_hz: f64,
    pub static_mode2_hz: f64,
    pub operating_rpm: f64,
    pub operating_point: CampbellSpeedPoint,
    pub first_1x_forward_critical_rpm: Option<f64>,
    pub nearest_critical_rpm: Option<f64>,
    /// Exact separation margin (%) to the nearest detected critical speed within `[0, search_max_rpm]`.
    /// `None` when NO critical speed exists inside the searched RPM range (never fabricated as `100%`!).
    pub separation_margin_pct: Option<f64>,
    /// Upper RPM limit of the searched resonance window.
    #[serde(default)]
    pub search_max_rpm: f64,
    /// Lower-bound clearance (%) verified resonance-free above `operating_rpm` up to `search_max_rpm`.
    #[serde(default)]
    pub verified_clearance_above_op_pct: f64,
    pub min_separation_margin_pct: f64,
    /// Modal damping ratio `zeta` applied to the bearing support model.
    #[serde(default)]
    pub bearing_damping_ratio: f64,
    /// Exact logarithmic decrement `delta = 2*pi*zeta / sqrt(1 - zeta^2)`.
    #[serde(default)]
    pub logarithmic_decrement: f64,
    /// Resonance amplification factor `Q = 1 / (2*zeta)` (API 610 stability metric; `None` if undamped).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub amplification_factor_q: Option<f64>,
    /// Damped 1st forward natural frequency `f_d = f_n * sqrt(1 - zeta^2)` at `operating_rpm` in Hz.
    #[serde(default)]
    pub damped_mode1_forward_hz: f64,
    /// Minor-axis Mode 1 frequency at `0 rpm` when `bearing_anisotropy_ratio < 1.0` (else `None`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub anisotropic_minor_static_mode1_hz: Option<f64>,
    /// `true` when operating directly on an undamped singular resonance (linear steady-state orbit
    /// amplitude is mathematically unbounded -> `synchronous_orbit_amplitude_um == None`).
    #[serde(default)]
    pub orbit_singular_resonance: bool,
    /// Predicted synchronous 1X unbalance elliptical orbit semi-major radius at `operating_rpm` in `µm`
    /// solved from the coupled 4-DOF complex system `[K - Omega^2 M + i Omega (C + Omega G)] q = F`.
    /// `None` at an undamped singular resonance (NEVER fabricated by clamping a zero denominator!).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub synchronous_orbit_amplitude_um: Option<f64>,
    /// Predicted synchronous 1X elliptical orbit semi-minor radius in `µm` (`== major` for isotropic bearings).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub synchronous_orbit_minor_um: Option<f64>,
    /// `true` if the coupled anisotropic synchronous 1X orbit precesses backward (`r_- > r_+`).
    #[serde(default)]
    pub synchronous_orbit_backward_whirl: bool,
    /// `true` iff algebraic Sturm-chain + polynomial-residual verification proved that ALL
    /// critical speed crossings inside `(0, search_max_rpm]` were found with zero fabricated modes.
    #[serde(default)]
    pub resonance_search_complete: bool,
    /// Explicit description of the resonance completeness proof method used.
    #[serde(default)]
    pub resonance_search_method: String,
    /// Worst frequency residual `|f_branch(rpm_crit) - order * rpm_crit / 60|` across all detected critical speeds (Hz).
    #[serde(default)]
    pub resonance_residual_max_hz: f64,
    pub critical_speeds: Vec<CriticalSpeedCrossing>,
    pub speed_points: Vec<CampbellSpeedPoint>,
    pub warnings: Vec<String>,
    pub summary_de: String,
    /// Authoritative fail-closed physical operating-envelope audit (tip speed, hoop stress, RPM bounds).
    #[serde(default)]
    pub physical_validity: CampbellPhysicalValidity,
    /// `true` iff the reduced 1D shaft-bearing Timoshenko model stays within its physical envelope,
    /// completed Sturm resonance verification, and satisfied the required critical-speed separation
    /// margin (exploratory 1D screening telemetry — distinct from `operational_release_allowed`).
    #[serde(default)]
    pub within_reduced_1d_operating_envelope: bool,
    /// Explicit operational-release gate: ALWAYS `false` for a standalone reduced 1D lumped
    /// Campbell screening calculation without external 3D/physical validation, and `false` whenever
    /// out of physical validity, resonance failed, singular orbit, or incomplete Sturm search.
    #[serde(default)]
    pub operational_release_allowed: bool,
    /// Explicit reduced-model provenance & boundary-assumption record (never conflated with 3D modal FEM).
    #[serde(default)]
    pub model_provenance: RotorModelProvenance,
    /// Authoritative typed overall verdict (`PASS` | `FAIL` | `NOT_VERIFIED`).
    #[serde(default)]
    pub overall_verdict: OverallEngineeringVerdict,
}

/// Evaluates a real polynomial given in descending powers `[c_d, ..., c_0]` and its magnitude bound.
#[inline]
fn eval_poly_and_scale(coeffs: &[f64], x: f64) -> (f64, f64) {
    let mut val = 0.0_f64;
    let mut mag = 0.0_f64;
    let ax = x.abs();
    for &c in coeffs {
        val = val * x + c;
        mag = mag * ax + c.abs();
    }
    (val, mag.max(1e-30))
}

/// Counts the exact number of distinct real roots of polynomial `coeffs_desc` on the half-open
/// interval `(a, b]` using Sturm's Theorem with normalized remainder polynomials.
/// Returns `None` if coefficients are non-finite or an endpoint sits ambiguously on a root.
pub fn sturm_distinct_real_root_count(coeffs_desc: &[f64], a: f64, b: f64) -> Option<usize> {
    if !a.is_finite() || !b.is_finite() || b <= a {
        return None;
    }
    if coeffs_desc.iter().any(|c| !c.is_finite()) {
        return None;
    }
    let scale = coeffs_desc.iter().fold(0.0_f64, |acc, &c| acc.max(c.abs()));
    if scale <= 0.0 {
        return None;
    }
    let mut p0: Vec<f64> = coeffs_desc.iter().map(|&c| c / scale).collect();
    while p0.len() > 1 && p0[0].abs() <= 1e-14 {
        p0.remove(0);
    }
    if p0.len() <= 1 {
        return Some(0);
    }
    // Check that neither endpoint is an exact root of p0 (scale perturbation strictly by (b - a)
    // so tiny intervals never overshoot `a_eval >= b_eval`).
    let (fa, ma) = eval_poly_and_scale(&p0, a);
    let (fb, mb) = eval_poly_and_scale(&p0, b);
    let eps = 1e-11 * (b - a);
    let a_eval = if fa.abs() <= 1e-13 * ma { a + eps } else { a };
    let b_eval = if fb.abs() <= 1e-13 * mb { b + eps } else { b };
    if a_eval >= b_eval {
        return None;
    }

    // Build normalized Sturm chain: P_0, P_1 = P_0', P_{k+1} = -rem(P_{k-1}, P_k)
    let deg0 = p0.len() - 1;
    let mut p1 = Vec::with_capacity(deg0);
    for (idx, &c) in p0[..deg0].iter().enumerate() {
        p1.push(c * ((deg0 - idx) as f64));
    }
    let p1_scale = p1.iter().fold(0.0_f64, |acc, &c| acc.max(c.abs()));
    if p1_scale <= 0.0 {
        return Some(0);
    }
    for c in &mut p1 {
        *c /= p1_scale;
    }

    let mut chain: Vec<Vec<f64>> = vec![p0, p1];
    while chain.last().is_some_and(|p| p.len() > 1) && chain.len() <= deg0 + 1 {
        let prev = &chain[chain.len() - 2];
        let curr = &chain[chain.len() - 1];
        if curr[0].abs() <= 1e-14 {
            break;
        }
        // Polynomial long division: rem = prev mod curr
        let mut rem = prev.clone();
        let d_curr = curr.len() - 1;
        while rem.len() >= curr.len() {
            let lead = rem[0] / curr[0];
            if !lead.is_finite() {
                return None;
            }
            for j in 0..=d_curr {
                rem[j] -= lead * curr[j];
            }
            rem.remove(0);
        }
        let rem_scale = rem.iter().fold(0.0_f64, |acc, &c| acc.max(c.abs()));
        if !rem_scale.is_finite() {
            return None;
        }
        if rem_scale <= 1e-14 {
            // Exact divisor found (repeated root -> GCD stops Sturm chain; V(a) - V(b) still exact!)
            break;
        }
        let mut next: Vec<f64> = rem.into_iter().map(|c| -c / rem_scale).collect();
        while next.len() > 1 && next[0].abs() <= 1e-13 {
            next.remove(0);
        }
        if next.is_empty() {
            break;
        }
        chain.push(next);
    }

    let sign_variations = |x: f64| -> Option<usize> {
        let mut prev_sign: i8 = 0;
        let mut changes = 0usize;
        for poly in &chain {
            let (v, m) = eval_poly_and_scale(poly, x);
            if !v.is_finite() {
                return None;
            }
            if v.abs() <= 1e-13 * m {
                continue;
            }
            let s = if v > 0.0 { 1i8 } else { -1i8 };
            if prev_sign != 0 && s != prev_sign {
                changes += 1;
            }
            prev_sign = s;
        }
        Some(changes)
    };

    let va = sign_variations(a_eval)?;
    let vb = sign_variations(b_eval)?;
    Some(va.saturating_sub(vb))
}

struct CheckedQuarticRoots {
    /// Positive real roots in ascending order (with exact multiplicity when `include_multiplicity` is set).
    roots: Vec<f64>,
    /// `true` iff every returned root passed its relative polynomial residual check and Sturm completeness check.
    complete_and_verified: bool,
}

/// Solves all positive real roots of `c4*t^4 + c3*t^3 + c2*t^2 + c1*t + c0 = 0` using exact variable
/// scaling `t = s * tau`, Rolle-interlaced Cardano cubic derivative brackets, 84-step bisection,
/// explicit polynomial-residual verification, and Sturm's Theorem root-count certification.
fn solve_positive_quartic_roots_checked(
    c4: f64,
    c3: f64,
    c2: f64,
    c1: f64,
    c0: f64,
    window_max_t: Option<f64>,
    include_double_root_multiplicity: bool,
) -> CheckedQuarticRoots {
    let fail = CheckedQuarticRoots {
        roots: Vec::new(),
        complete_and_verified: false,
    };
    if !c4.is_finite() || !c3.is_finite() || !c2.is_finite() || !c1.is_finite() || !c0.is_finite() {
        return fail;
    }
    // Dimensionally consistent degeneracy check (|c4| * s_cubic has identical units to |c3|!)
    let quartic_degenerate = if c4 == 0.0 {
        true
    } else if c3 != 0.0 {
        let s3 = (c2 / c3)
            .abs()
            .max((c1 / c3).abs().sqrt())
            .max((c0 / c3).abs().cbrt())
            .max(1e-30);
        c4.abs() * s3 <= 1e-12 * c3.abs()
    } else {
        false
    };
    if quartic_degenerate {
        let raw_roots = solve_positive_cubic_roots(c3, c2, c1, c0);
        let mut distinct_roots: Vec<f64> = Vec::with_capacity(raw_roots.len());
        for &r in &raw_roots {
            if !distinct_roots
                .iter()
                .any(|&p| (p - r).abs() <= 1e-9 * r.max(1.0))
            {
                distinct_roots.push(r);
            }
        }
        let coeffs = [c3, c2, c1, c0];
        let residuals_ok = distinct_roots.iter().all(|&r| {
            let (v, m) = eval_poly_and_scale(&coeffs, r);
            v.is_finite() && v.abs() <= 1e-6 * m
        });
        let sturm_ok = if let Some(umax) = window_max_t {
            let (sc, s_scale): (Vec<f64>, f64) = if c3.abs() > 1e-30 {
                let s3 = (c2 / c3)
                    .abs()
                    .max((c1 / c3).abs().sqrt())
                    .max((c0 / c3).abs().cbrt())
                    .max(1.0);
                (vec![c3, c2 / s3, c1 / (s3 * s3), c0 / (s3 * s3 * s3)], s3)
            } else if c2.abs() > 1e-30 {
                let s2 = (c1 / c2).abs().max((c0 / c2).abs().sqrt()).max(1.0);
                (vec![c2, c1 / s2, c0 / (s2 * s2)], s2)
            } else {
                let s1 = (c0 / c1.abs().max(1e-30)).abs().max(1.0);
                (vec![c1, c0 / s1], s1)
            };
            let found_in_win = distinct_roots
                .iter()
                .filter(|&&r| r > 0.0 && r <= umax + 1e-10 * umax.max(1.0))
                .count();
            sturm_distinct_real_root_count(&sc, 0.0, umax / s_scale)
                .is_some_and(|exp| exp == found_in_win)
        } else {
            true
        };
        let roots_out = if include_double_root_multiplicity {
            raw_roots
        } else {
            distinct_roots
        };
        return CheckedQuarticRoots {
            roots: roots_out,
            complete_and_verified: residuals_ok && sturm_ok,
        };
    }

    // Normalize monic: t^4 + a*t^3 + b*t^2 + c*t + d = 0
    let a = c3 / c4;
    let b = c2 / c4;
    let c = c1 / c4;
    let d = c0 / c4;

    // Characteristic scale s so transformed coefficients of tau = t / s all have |coeff| <= 1
    let s = a
        .abs()
        .max(b.abs().sqrt())
        .max(c.abs().cbrt())
        .max(d.abs().powf(0.25))
        .max(1.0);
    let a1 = a / s;
    let b1 = b / (s * s);
    let c1s = c / (s * s * s);
    let d1 = d / (s * s * s * s);
    let scaled_coeffs = [1.0, a1, b1, c1s, d1];
    let eval_p = |tau: f64| -> f64 { (((tau + a1) * tau + b1) * tau + c1s) * tau + d1 };

    // Exact closed-form real roots of derivative p'(tau) = 4*tau^3 + 3*a1*tau^2 + 2*b1*tau + c1s = 0
    let mut crit_pts = solve_real_cubic_roots(4.0, 3.0 * a1, 2.0 * b1, c1s);
    crit_pts.retain(|&r| r.is_finite() && r > 0.0);
    crit_pts.sort_by(|x, y| x.total_cmp(y));

    let tau_max = 1.0 + a1.abs().max(b1.abs()).max(c1s.abs()).max(d1.abs()) + 0.5;
    let mut brackets: Vec<f64> = Vec::with_capacity(crit_pts.len() + 2);
    brackets.push(0.0);
    for r in crit_pts {
        if r < tau_max && brackets.last().is_none_or(|&last| r > last + 1e-13) {
            brackets.push(r);
        }
    }
    brackets.push(tau_max);

    let mut distinct_taus = Vec::with_capacity(4);
    let mut roots_with_mult = Vec::with_capacity(4);
    let push_root = |distinct: &mut Vec<f64>, with_mult: &mut Vec<f64>, tau: f64, mult: usize| {
        if !tau.is_finite() || tau <= 0.0 {
            return;
        }
        let tol = 1e-8 * tau.max(1.0);
        if let Some(prev_idx) = distinct.iter().position(|&prev| (prev - tau).abs() <= tol) {
            // Allow Pass-2 tangential double-root detector to upgrade an existing single entry
            // from multiplicity 1 -> 2 when floating-point zero/opposite-sign noise triggered Pass 1.
            if mult > 1 {
                let prev_tau = distinct[prev_idx];
                let existing_count = with_mult
                    .iter()
                    .filter(|&&v| (v - prev_tau).abs() <= tol)
                    .count();
                for _ in existing_count..mult {
                    with_mult.push(prev_tau);
                }
            }
            return;
        }
        distinct.push(tau);
        for _ in 0..mult {
            with_mult.push(tau);
        }
    };

    // Pass 1: exact sign-change bisection across every Rolle-monotone bracket [brackets[i], brackets[i+1]].
    for win in brackets.windows(2) {
        let (mut lo, mut hi) = (win[0], win[1]);
        let flo = eval_p(lo);
        let fhi = eval_p(hi);
        if !flo.is_finite() || !fhi.is_finite() {
            continue;
        }
        if flo == 0.0 && lo > 0.0 {
            push_root(&mut distinct_taus, &mut roots_with_mult, lo, 1);
            continue;
        }
        if fhi == 0.0 {
            push_root(&mut distinct_taus, &mut roots_with_mult, hi, 1);
            continue;
        }
        if (flo > 0.0 && fhi < 0.0) || (flo < 0.0 && fhi > 0.0) {
            let flo_pos = flo > 0.0;
            for _ in 0..84 {
                let mid = 0.5 * (lo + hi);
                let fm = eval_p(mid);
                if (fm > 0.0) == flo_pos {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            push_root(&mut distinct_taus, &mut roots_with_mult, 0.5 * (lo + hi), 1);
        }
    }

    // Pass 2: check interior extrema for tangential even-multiplicity (double) roots — handles
    // both exact zero `eval_p(r) == 0.0` and tiny opposite-sign floating-point roundoff at `r`
    // where adjacent neighbors `f_prev` and `f_next` share the same sign!
    if roots_with_mult.len() < 4 {
        for k in 1..(brackets.len() - 1) {
            let r = brackets[k];
            let f_prev = eval_p(brackets[k - 1]);
            let f_curr = eval_p(r);
            let f_next = eval_p(brackets[k + 1]);
            let same_outer_sign = (f_prev > 0.0 && f_next > 0.0) || (f_prev < 0.0 && f_next < 0.0);
            if same_outer_sign {
                let p2 = (12.0 * r * r + 6.0 * a1 * r + 2.0 * b1).abs() * r * r;
                if f_curr.abs() <= 1e-10 * p2.max(1e-12) {
                    let mult = if include_double_root_multiplicity {
                        2
                    } else {
                        1
                    };
                    push_root(&mut distinct_taus, &mut roots_with_mult, r, mult);
                }
            }
        }
    }
    roots_with_mult.sort_by(|x, y| x.total_cmp(y));

    // Verify polynomial residual for every found root
    let residuals_ok = distinct_taus.iter().all(|&tau| {
        let (v, m) = eval_poly_and_scale(&scaled_coeffs, tau);
        v.is_finite() && v.abs() <= 1e-6 * m
    });

    // Verify exact root-count completeness via Sturm's Theorem on `(0, tau_upper]`
    let tau_upper = match window_max_t {
        Some(umax) if umax.is_finite() && umax > 0.0 => (umax / s).min(tau_max),
        _ => tau_max,
    };
    let found_distinct_in_upper = distinct_taus
        .iter()
        .filter(|&&tau| tau > 0.0 && tau <= tau_upper + 1e-10 * tau_upper.max(1.0))
        .count();
    let sturm_ok = sturm_distinct_real_root_count(&scaled_coeffs, 0.0, tau_upper)
        .is_some_and(|expected| expected == found_distinct_in_upper);

    let out_taus = if include_double_root_multiplicity {
        roots_with_mult
    } else {
        distinct_taus
    };
    let mut roots: Vec<f64> = out_taus.into_iter().map(|tau| tau * s).collect();
    roots.sort_by(|x, y| x.total_cmp(y));

    CheckedQuarticRoots {
        roots,
        complete_and_verified: residuals_ok && sturm_ok,
    }
}

/// Exact closed-form real roots of `a*x^3 + b*x^2 + c*x + d = 0` via scaled depressed-cubic Cardano/trig.
fn solve_real_cubic_roots(a: f64, b: f64, c: f64, d: f64) -> Vec<f64> {
    let scale = a.abs().max(b.abs()).max(c.abs()).max(d.abs());
    if !scale.is_finite() || scale <= 0.0 {
        return Vec::new();
    }
    let (a, b, c, d) = (a / scale, b / scale, c / scale, d / scale);
    if a.abs() <= 1e-15 {
        if b.abs() <= 1e-15 {
            return if c.abs() > 1e-15 {
                vec![-d / c]
            } else {
                Vec::new()
            };
        }
        let disc = c * c - 4.0 * b * d;
        return if disc < 0.0 {
            Vec::new()
        } else {
            let sq = disc.sqrt();
            // Citardauq cancellation-free quadratic roots
            let q = -0.5 * (c + if c >= 0.0 { sq } else { -sq });
            if q.abs() > 1e-15 {
                let mut out = vec![q / b, d / q];
                out.sort_by(|x, y| x.total_cmp(y));
                out
            } else {
                vec![(-c - sq) / (2.0 * b), (-c + sq) / (2.0 * b)]
            }
        };
    }
    let p_a = b / a;
    let p_b = c / a;
    let p_c = d / a;
    let shift = p_a / 3.0;
    let p = p_b - p_a * p_a / 3.0;
    let q = (2.0 * p_a * p_a * p_a) / 27.0 - (p_a * p_b) / 3.0 + p_c;
    let disc = (0.5 * q) * (0.5 * q) + (p / 3.0).powi(3);
    let disc_scale = (0.25 * q * q + (p / 3.0).abs().powi(3)).max(1.0);

    if disc > 1e-15 * disc_scale {
        let sq = disc.sqrt();
        let u = (-0.5 * q + sq).cbrt();
        let v = (-0.5 * q - sq).cbrt();
        vec![u + v - shift]
    } else {
        let r = (-p / 3.0).max(0.0).sqrt();
        if r <= 1e-15 {
            vec![-shift]
        } else {
            let cos_arg = (-q / (2.0 * r * r * r)).clamp(-1.0, 1.0);
            let phi = cos_arg.acos();
            let mut out = vec![
                2.0 * r * (phi / 3.0).cos() - shift,
                2.0 * r * ((phi + 2.0 * PI) / 3.0).cos() - shift,
                2.0 * r * ((phi + 4.0 * PI) / 3.0).cos() - shift,
            ];
            out.sort_by(|x, y| x.total_cmp(y));
            out
        }
    }
}

fn solve_positive_cubic_roots(a: f64, b: f64, c: f64, d: f64) -> Vec<f64> {
    let mut r = solve_real_cubic_roots(a, b, c, d);
    r.retain(|&x| x.is_finite() && x > 0.0);
    r.sort_by(|x, y| x.total_cmp(y));
    r
}

/// Solves an `8 x 8` real linear system `A x = b` via Gaussian elimination with partial pivoting,
/// returning `None` if the matrix is singular or ill-conditioned (`min_pivot <= 1e-11 * max_entry`).
fn solve_8x8_checked(mut a: [[f64; 8]; 8], mut b: [f64; 8]) -> Option<[f64; 8]> {
    let mut max_entry = 0.0_f64;
    for row in &a {
        for &v in row {
            if !v.is_finite() {
                return None;
            }
            max_entry = max_entry.max(v.abs());
        }
    }
    if max_entry <= 0.0 {
        return None;
    }
    let pivot_tol = max_entry * 1e-11;

    for col in 0..8 {
        let mut pivot = col;
        let mut max_abs = a[col][col].abs();
        for (row, rvals) in a.iter().enumerate().skip(col + 1) {
            if rvals[col].abs() > max_abs {
                max_abs = rvals[col].abs();
                pivot = row;
            }
        }
        if !max_abs.is_finite() || max_abs <= pivot_tol {
            return None;
        }
        if pivot != col {
            a.swap(col, pivot);
            b.swap(col, pivot);
        }
        let diag = a[col][col];
        for row in (col + 1)..8 {
            let factor = a[row][col] / diag;
            a[row][col] = 0.0;
            for k in (col + 1)..8 {
                a[row][k] -= factor * a[col][k];
            }
            b[row] -= factor * b[col];
        }
    }
    let mut x = [0.0_f64; 8];
    for row in (0..8).rev() {
        let mut sum = b[row];
        for k in (row + 1)..8 {
            sum -= a[row][k] * x[k];
        }
        let val = sum / a[row][row];
        if !val.is_finite() {
            return None;
        }
        x[row] = val;
    }
    Some(x)
}

/// Coupled 4-DOF gyroscopic & anisotropic rotor physical parameters in strict SI units (`kg`, `m`, `N`, `rad/s`).
#[derive(Clone, Copy)]
struct RotorSi {
    m: f64,
    ip: f64,
    it: f64,
    k11: f64,
    k12: f64,
    k22: f64,
    /// Bearing anisotropy ratio `k_y / k_x` in `[0.2, 1.0]` (`1.0` = isotropic).
    alpha_k: f64,
}

enum CoupledOrbitResult {
    ZeroUnbalance,
    SingularResonance,
    Elliptical {
        major_um: f64,
        minor_um: f64,
        backward_whirl: bool,
    },
}

impl RotorSi {
    #[inline]
    fn is_isotropic(&self) -> bool {
        self.alpha_k >= 0.999_999
    }

    /// Evaluates isotropic characteristic polynomial `P_s(omega)` for `s = +1.0` (Forward) or `s = -1.0` (Backward).
    #[inline]
    fn char_poly(&self, omega: f64, spin_omega: f64, sign: f64) -> f64 {
        let a = self.k11 - self.m * omega * omega;
        let b = self.k22 - self.it * omega * omega + sign * self.ip * spin_omega * omega;
        a * b - self.k12 * self.k12
    }

    /// Computes exact positive angular whirl frequencies `(omega1, omega2)` in rad/s for the
    /// isotropic limit (`alpha_k == 1.0`), verifying bracket validity and residual.
    fn solve_whirl_pair(&self, spin_omega: f64, sign: f64) -> Result<(f64, f64), String> {
        let omega_a = (self.k11 / self.m).sqrt();
        if !omega_a.is_finite() || omega_a <= 0.0 {
            return Err("Isotroper Rotor: degenerierte Translationsfrequenz.".into());
        }

        if self.k12.abs() <= 1e-12 * self.k11.max(1.0) {
            let disc = ((self.ip * spin_omega).powi(2) + 4.0 * self.it * self.k22).max(0.0);
            let omega_tilt = (sign * self.ip * spin_omega + disc.sqrt()) / (2.0 * self.it);
            if !omega_tilt.is_finite() || omega_tilt <= 0.0 {
                return Err("Isotroper Rotor: Kipp-Eigenfrequenz nicht positiv/endlich.".into());
            }
            return Ok(if omega_a <= omega_tilt {
                (omega_a, omega_tilt)
            } else {
                (omega_tilt, omega_a)
            });
        }

        let mut lo1 = 0.0_f64;
        let mut hi1 = omega_a;
        if self.char_poly(lo1, spin_omega, sign) <= 0.0
            || self.char_poly(hi1, spin_omega, sign) > 0.0
        {
            return Err(
                "Isotroper Rotor: Mode-1-Eigenfrequenz konnte nicht eingeklammert werden.".into(),
            );
        }
        for _ in 0..72 {
            let mid = 0.5 * (lo1 + hi1);
            if self.char_poly(mid, spin_omega, sign) > 0.0 {
                lo1 = mid;
            } else {
                hi1 = mid;
            }
        }
        let w1 = 0.5 * (lo1 + hi1);

        let mut lo2 = omega_a;
        let mut hi2 = (omega_a * 2.0)
            + (self.k22 / self.it).sqrt() * 2.0
            + (self.ip * spin_omega / self.it).abs()
            + 10.0;
        while self.char_poly(hi2, spin_omega, sign) <= 0.0 && hi2 < 1e9 {
            hi2 *= 2.0;
        }
        if self.char_poly(hi2, spin_omega, sign) <= 0.0 {
            return Err("Isotroper Rotor: Mode-2-Eigenfrequenz ueberschreitet Suchklammer.".into());
        }
        for _ in 0..72 {
            let mid = 0.5 * (lo2 + hi2);
            if self.char_poly(mid, spin_omega, sign) < 0.0 {
                lo2 = mid;
            } else {
                hi2 = mid;
            }
        }
        let w2 = 0.5 * (lo2 + hi2);
        if !w1.is_finite() || !w2.is_finite() || w1 <= 0.0 || w2 <= 0.0 {
            return Err("Isotroper Rotor: nicht-endliche Eigenfrequenzen.".into());
        }
        Ok((w1, w2))
    }

    /// Exact coupled 4-DOF anisotropic gyroscopic natural angular frequencies `[w1, w2, w3, w4]` (rad/s)
    /// solved directly from `det(K - omega^2 M + i omega Omega G) = 0`.
    /// NEVER pads or duplicates missing roots — returns `Err(...)` if all 4 positive real eigenvalues
    /// cannot be solved, residual-verified, and Vieta-checked!
    fn solve_coupled_4dof_freqs(&self, spin_omega: f64) -> Result<[f64; 4], String> {
        if self.is_isotropic() {
            let (w1_bwd, w2_bwd) = self.solve_whirl_pair(spin_omega, -1.0)?;
            let (w1_fwd, w2_fwd) = self.solve_whirl_pair(spin_omega, 1.0)?;
            return Ok([w1_bwd, w1_fwd, w2_bwd, w2_fwd]);
        }
        let k11x = self.k11;
        let k12x = self.k12;
        let k22x = self.k22;
        let k11y = self.alpha_k * self.k11;
        let k12y = self.alpha_k * self.k12;
        let k22y = self.alpha_k * self.k22;

        let dx2 = self.m * self.it;
        let dx1 = -(self.m * k22x + self.it * k11x);
        let dx0 = k11x * k22x - k12x * k12x;

        let dy2 = self.m * self.it;
        let dy1 = -(self.m * k22y + self.it * k11y);
        let dy0 = k11y * k22y - k12y * k12y;

        let gc = spin_omega * spin_omega * self.ip * self.ip;
        let c4 = dx2 * dy2;
        let c3 = dx2 * dy1 + dx1 * dy2 - gc * self.m * self.m;
        let c2 = dx2 * dy0 + dx1 * dy1 + dx0 * dy2 + gc * self.m * (k11x + k11y);
        let c1 = dx1 * dy0 + dx0 * dy1 - gc * k11x * k11y;
        let c0 = dx0 * dy0;

        let checked = solve_positive_quartic_roots_checked(c4, c3, c2, c1, c0, None, true);
        if !checked.complete_and_verified || checked.roots.len() != 4 {
            return Err(format!(
                "Gekoppelter 4-DOF-Eigenwertloeser fand nur {} von 4 verifizierten Eigenwerten (complete={}) bei Omega={:.2} rad/s — keine kuenstliche Ergaenzung zulaessig.",
                checked.roots.len(),
                checked.complete_and_verified,
                spin_omega
            ));
        }
        // Vieta sum-of-roots invariant: sum(lambda_i) == -c3 / c4
        let expected_sum = -c3 / c4;
        let actual_sum: f64 = checked.roots.iter().sum();
        if !expected_sum.is_finite()
            || !actual_sum.is_finite()
            || (actual_sum - expected_sum).abs() > 1e-4 * expected_sum.abs().max(1.0)
        {
            return Err(format!(
                "4-DOF-Eigenwert-Vieta-Pruefung fehlgeschlagen (sum={actual_sum:.6e} vs erwartet {expected_sum:.6e})."
            ));
        }
        let freqs = [
            checked.roots[0].sqrt(),
            checked.roots[1].sqrt(),
            checked.roots[2].sqrt(),
            checked.roots[3].sqrt(),
        ];
        if !freqs.iter().all(|w| w.is_finite() && *w > 0.0) {
            return Err("4-DOF-Eigenfrequenzen enthalten nicht-endliche oder <= 0 Werte.".into());
        }
        Ok(freqs)
    }

    /// Exact closed-form analytical critical speeds (RPM) for the coupled 4-DOF anisotropic rotor
    /// at harmonic excitation `omega = order * Omega`, obtained by solving the exact quartic
    /// `Q_n(u) = det(K - n^2 u M + i n u G) = 0` in `u = Omega^2`, with Sturm completeness certification.
    fn analytical_coupled_critical_rpms_checked(
        &self,
        order: u32,
        search_max_rpm: f64,
    ) -> (Vec<f64>, bool) {
        let u_max = (2.0 * PI * search_max_rpm / 60.0).powi(2);
        if self.is_isotropic() {
            let (mut rpms, ok_bwd) = self.analytical_critical_rpms_iso(order, -1.0);
            let (fwd, ok_fwd) = self.analytical_critical_rpms_iso(order, 1.0);
            rpms.extend(fwd);
            rpms.sort_by(|x, y| x.total_cmp(y));
            return (rpms, ok_bwd && ok_fwd);
        }
        let n = f64::from(order);
        let n2 = n * n;
        let n4 = n2 * n2;
        let n6 = n4 * n2;
        let n8 = n4 * n4;

        let k11x = self.k11;
        let k12x = self.k12;
        let k22x = self.k22;
        let k11y = self.alpha_k * self.k11;
        let k12y = self.alpha_k * self.k12;
        let k22y = self.alpha_k * self.k22;

        let dx2 = self.m * self.it;
        let dx1 = -(self.m * k22x + self.it * k11x);
        let dx0 = k11x * k22x - k12x * k12x;

        let dy2 = self.m * self.it;
        let dy1 = -(self.m * k22y + self.it * k11y);
        let dy0 = k11y * k22y - k12y * k12y;

        let ip2 = self.ip * self.ip;
        let q4 = dx2 * dy2 * n8 - ip2 * self.m * self.m * n6;
        let q3 = (dx2 * dy1 + dx1 * dy2) * n6 + ip2 * self.m * (k11x + k11y) * n4;
        let q2 = (dx2 * dy0 + dx1 * dy1 + dx0 * dy2) * n4 - ip2 * k11x * k11y * n2;
        let q1 = (dx1 * dy0 + dx0 * dy1) * n2;
        let q0 = dx0 * dy0;

        let checked = solve_positive_quartic_roots_checked(q4, q3, q2, q1, q0, Some(u_max), false);
        let mut rpms: Vec<f64> = checked
            .roots
            .into_iter()
            .map(|u| u.sqrt() * 60.0 / (2.0 * PI))
            .filter(|r| r.is_finite() && *r > 0.0)
            .collect();
        rpms.sort_by(|x, y| x.total_cmp(y));
        (rpms, checked.complete_and_verified)
    }

    fn analytical_critical_rpms_iso(&self, order: u32, sign: f64) -> (Vec<f64>, bool) {
        let n = f64::from(order);
        let n2 = n * n;
        let g_eff = self.it * n2 - sign * self.ip * n;
        let a = self.m * n2 * g_eff;
        let b = self.m * n2 * self.k22 + self.k11 * g_eff;
        let c = self.k11 * self.k22 - self.k12 * self.k12;

        if !a.is_finite() || !b.is_finite() || !c.is_finite() {
            return (Vec::new(), false);
        }
        let mut omega_sq_roots = Vec::new();
        // Exact dimensionless quadratic degeneracy criterion: 4*|a*c| <= 1e-12 * b^2 (unit-invariant!).
        if a == 0.0 || (b != 0.0 && 4.0 * (a * c).abs() <= 1e-12 * b * b) {
            if b.abs() > 1e-30 {
                let x = c / b;
                if x.is_finite() && x > 0.0 {
                    omega_sq_roots.push(x);
                }
            }
        } else {
            let disc = b * b - 4.0 * a * c;
            if !disc.is_finite() {
                return (Vec::new(), false);
            }
            if disc >= 0.0 {
                let sq = disc.sqrt();
                let (x1, x2) = if b >= 0.0 {
                    let denom = b + sq;
                    (
                        if denom > 1e-30 { 2.0 * c / denom } else { 0.0 },
                        denom / (2.0 * a),
                    )
                } else {
                    let denom = b - sq;
                    (
                        denom / (2.0 * a),
                        if denom.abs() > 1e-30 {
                            2.0 * c / denom
                        } else {
                            0.0
                        },
                    )
                };
                for x in [x1, x2] {
                    if x.is_finite() && x > 0.0 {
                        omega_sq_roots.push(x);
                    }
                }
            }
        }
        // Verify exact quadratic residual for every positive root
        let residuals_ok = omega_sq_roots.iter().all(|&x| {
            let val = a * x * x - b * x + c;
            let mag = (a.abs() * x * x + b.abs() * x + c.abs()).max(1e-30);
            val.is_finite() && val.abs() <= 1e-6 * mag
        });
        let mut rpms: Vec<f64> = omega_sq_roots
            .into_iter()
            .map(|x| x.sqrt() * 60.0 / (2.0 * PI))
            .filter(|r| r.is_finite() && *r > 0.0)
            .collect();
        rpms.sort_by(|x, y| x.total_cmp(y));
        (rpms, residuals_ok)
    }

    /// Solves the coupled 4-DOF damped & anisotropic complex synchronous 1X unbalance frequency
    /// response `[ (K - Omega^2 M) + i * Omega * (C + Omega G) ] q = U * Omega^2 * [1, 0, -i, 0]^T`,
    /// explicitly detecting singular undamped resonances without artificial denominator clamping.
    fn solve_coupled_synchronous_orbit(
        &self,
        spin_omega: f64,
        zeta: f64,
        unbalance_kg_m: f64,
        omega1_ref_rad_s: f64,
        is_exact_undamped_resonance: bool,
    ) -> CoupledOrbitResult {
        if unbalance_kg_m <= 0.0 {
            return CoupledOrbitResult::ZeroUnbalance;
        }
        if is_exact_undamped_resonance && zeta <= 1e-9 {
            return CoupledOrbitResult::SingularResonance;
        }

        // Proportional viscous bearing damping matrix C = beta_c * K (exact damping ratio zeta at Mode 1)
        let beta_c = if zeta > 0.0 && omega1_ref_rad_s > 1e-9 {
            2.0 * zeta / omega1_ref_rad_s
        } else {
            0.0
        };

        let k11x = self.k11;
        let k12x = self.k12;
        let k22x = self.k22;
        let k11y = self.alpha_k * self.k11;
        let k12y = self.alpha_k * self.k12;
        let k22y = self.alpha_k * self.k22;

        let w = spin_omega;
        let w2 = w * w;

        // In the strictly isotropic limit (alpha_k == 1), forward 1X unbalance ONLY excites the
        // forward whirl subspace (q_y = -i q_x, theta_y = -i theta_x); solve the exact decoupled
        // 2x2 complex forward-whirl system so an undamped backward critical speed never triggers
        // a false singular resonance in the full 8x8 system.
        if self.is_isotropic() {
            let r00 = self.k11 - self.m * w2;
            let r01 = self.k12;
            let r11 = self.k22 - (self.it - self.ip) * w2;
            let i00 = w * beta_c * self.k11;
            let i01 = w * beta_c * self.k12;
            let i11 = w * beta_c * self.k22;
            // Complex determinant: det = (r00 + i i00)(r11 + i i11) - (r01 + i i01)^2
            let dr = (r00 * r11 - i00 * i11) - (r01 * r01 - i01 * i01);
            let di = (r00 * i11 + i00 * r11) - 2.0 * r01 * i01;
            let det_sq = dr * dr + di * di;
            let scale_sq = (r00.abs() + i00.abs() + self.k11) * (r11.abs() + i11.abs() + self.k22);
            if !det_sq.is_finite() || det_sq <= (1e-11 * scale_sq).powi(2) {
                return CoupledOrbitResult::SingularResonance;
            }
            // x_hat = (r11 + i i11) * (U * w^2) / (dr + i di)
            let f_mag = unbalance_kg_m * w2;
            let num_r = r11 * f_mag;
            let num_i = i11 * f_mag;
            let xr = (num_r * dr + num_i * di) / det_sq;
            let xi = (num_i * dr - num_r * di) / det_sq;
            let amp_m = xr.hypot(xi);
            if !amp_m.is_finite() {
                return CoupledOrbitResult::SingularResonance;
            }
            return CoupledOrbitResult::Elliptical {
                major_um: amp_m * 1.0e6,
                minor_um: amp_m * 1.0e6,
                backward_whirl: false,
            };
        }

        // Real part: R = K - Omega^2 M
        let mut r_mat = [[0.0_f64; 4]; 4];
        r_mat[0][0] = k11x - self.m * w2;
        r_mat[0][1] = k12x;
        r_mat[1][0] = k12x;
        r_mat[1][1] = k22x - self.it * w2;
        r_mat[2][2] = k11y - self.m * w2;
        r_mat[2][3] = k12y;
        r_mat[3][2] = k12y;
        r_mat[3][3] = k22y - self.it * w2;

        // Imaginary part: I = Omega * (C + Omega * G)
        let mut i_mat = [[0.0_f64; 4]; 4];
        i_mat[0][0] = w * beta_c * k11x;
        i_mat[0][1] = w * beta_c * k12x;
        i_mat[1][0] = w * beta_c * k12x;
        i_mat[1][1] = w * beta_c * k22x;
        i_mat[2][2] = w * beta_c * k11y;
        i_mat[2][3] = w * beta_c * k12y;
        i_mat[3][2] = w * beta_c * k12y;
        i_mat[3][3] = w * beta_c * k22y;
        // Coupled skew-symmetric gyroscopic matrix G: G[1][3] = +Ip, G[3][1] = -Ip
        i_mat[1][3] += w2 * self.ip;
        i_mat[3][1] -= w2 * self.ip;

        // Expand (R + i I)(q_re + i q_im) = (f_re + i f_im) into 8x8 real linear system
        let mut mat8 = [[0.0_f64; 8]; 8];
        for r in 0..4 {
            for c in 0..4 {
                mat8[r][c] = r_mat[r][c];
                mat8[r][c + 4] = -i_mat[r][c];
                mat8[r + 4][c] = i_mat[r][c];
                mat8[r + 4][c + 4] = r_mat[r][c];
            }
        }
        // Rotating 1X unbalance force: F_x = U*w^2 (real), F_y = -i * U*w^2 (imag)
        let f_mag = unbalance_kg_m * w2;
        let mut rhs8 = [0.0_f64; 8];
        rhs8[0] = f_mag; // Re(F_x)
        rhs8[6] = -f_mag; // Im(F_y)

        let Some(sol) = solve_8x8_checked(mat8, rhs8) else {
            return CoupledOrbitResult::SingularResonance;
        };

        // Complex lateral orbit displacement: x_hat = sol[0] + i*sol[4], y_hat = sol[2] + i*sol[6]
        let (xr, xi) = (sol[0], sol[4]);
        let (yr, yi) = (sol[2], sol[6]);
        // Forward & backward circular whirl components:
        // r_+ = 0.5 * |x_hat + i * y_hat| = 0.5 * |(xr - yi) + i*(xi + yr)|
        // r_- = 0.5 * |x_hat - i * y_hat| = 0.5 * |(xr + yi) + i*(xi - yr)|
        let r_fwd = 0.5 * ((xr - yi).hypot(xi + yr));
        let r_bwd = 0.5 * ((xr + yi).hypot(xi - yr));
        let major_m = r_fwd + r_bwd;
        let minor_m = (r_fwd - r_bwd).abs();
        if !major_m.is_finite() || !minor_m.is_finite() {
            return CoupledOrbitResult::SingularResonance;
        }
        CoupledOrbitResult::Elliptical {
            major_um: major_m * 1.0e6,
            minor_um: minor_m * 1.0e6,
            backward_whirl: r_bwd > r_fwd + 1e-12,
        }
    }

    fn eval_point(&self, rpm: f64) -> Result<CampbellSpeedPoint, String> {
        let spin_omega = 2.0 * PI * rpm / 60.0;
        let [w1_lo, w1_hi, w2_lo, w2_hi] = self.solve_coupled_4dof_freqs(spin_omega)?;
        let inv_2pi = 1.0 / (2.0 * PI);
        Ok(CampbellSpeedPoint {
            rpm,
            sync_1x_hz: rpm / 60.0,
            sync_2x_hz: 2.0 * rpm / 60.0,
            mode1_backward_hz: w1_lo * inv_2pi,
            mode1_forward_hz: w1_hi * inv_2pi,
            mode2_backward_hz: w2_lo * inv_2pi,
            mode2_forward_hz: w2_hi * inv_2pi,
        })
    }
}

/// Bidirectional adaptive crossing & near-tangential touch finder on `[x_min, x_max]`.
/// Detects BOTH `+ -> -` and `- -> +` sign crossings (refined via 50-step bisection) as well as
/// near-tangential local minima where `|f(x)|` approaches zero (refined via golden-section search).
pub fn find_bidirectional_crossings<F>(f: F, x_min: f64, x_max: f64, samples: usize) -> Vec<f64>
where
    F: Fn(f64) -> f64,
{
    if !x_min.is_finite() || !x_max.is_finite() || x_max <= x_min {
        return Vec::new();
    }
    let steps = samples.clamp(32, 4096);
    let mut xs = Vec::with_capacity(steps + 1);
    let mut ys = Vec::with_capacity(steps + 1);
    let mut max_abs_y = 0.0_f64;
    for k in 0..=steps {
        let x = x_min + (x_max - x_min) * (k as f64) / (steps as f64);
        let y = f(x);
        if y.is_finite() {
            max_abs_y = max_abs_y.max(y.abs());
        }
        xs.push(x);
        ys.push(y);
    }

    let mut roots: Vec<f64> = Vec::new();
    let mut push_unique = |root: f64| {
        if !root.is_finite() {
            return;
        }
        let merge_tol = ((x_max - x_min) * 1e-4).max(1e-3);
        if !roots.iter().any(|&r| (r - root).abs() <= merge_tol) {
            roots.push(root);
        }
    };

    for k in 0..steps {
        let y0 = ys[k];
        let y1 = ys[k + 1];
        if !y0.is_finite() || !y1.is_finite() {
            continue;
        }
        if y0 == 0.0 {
            push_unique(xs[k]);
            continue;
        }
        // Detect BOTH crossing directions: (+ -> -) AND (- -> +)
        if (y0 > 0.0 && y1 <= 0.0) || (y0 < 0.0 && y1 >= 0.0) {
            let mut a = xs[k];
            let mut b = xs[k + 1];
            let fa = y0;
            for _ in 0..50 {
                let m = 0.5 * (a + b);
                let fm = f(m);
                if (fa > 0.0 && fm > 0.0) || (fa < 0.0 && fm < 0.0) {
                    a = m;
                } else {
                    b = m;
                }
            }
            push_unique(0.5 * (a + b));
        }
    }

    // Check interior local minima of |f(x)| for tangential touches (no sign flip)
    let tangent_tol = (max_abs_y * 1e-3).max(1e-4);
    let inv_phi = 0.618_033_988_749_894_9_f64;
    for k in 1..steps {
        let ym = ys[k].abs();
        if ym < ys[k - 1].abs() && ym <= ys[k + 1].abs() && ym < (max_abs_y * 0.05).max(1.0) {
            let mut a = xs[k - 1];
            let mut b = xs[k + 1];
            for _ in 0..40 {
                let c = b - (b - a) * inv_phi;
                let d = a + (b - a) * inv_phi;
                if f(c).abs() < f(d).abs() {
                    b = d;
                } else {
                    a = c;
                }
            }
            let x_star = 0.5 * (a + b);
            if f(x_star).abs() <= tangent_tol {
                push_unique(x_star);
            }
        }
    }

    roots.sort_by(|a, b| a.total_cmp(b));
    roots
}

fn compute_bounding_outer_radius_mm(mp: &MassProperties, spin_axis: BalancingAxis) -> f64 {
    let valid_vec = |v: [f64; 3]| v.iter().all(|x| x.is_finite());
    if !valid_vec(mp.bbox_min) || !valid_vec(mp.bbox_max) || !valid_vec(mp.center_of_mass) {
        return 0.0;
    }
    let axis_ext = |idx: usize| -> f64 {
        let d_max = (mp.bbox_max[idx] - mp.center_of_mass[idx]).abs();
        let d_min = (mp.bbox_min[idx] - mp.center_of_mass[idx]).abs();
        let half_span = 0.5 * (mp.bbox_max[idx] - mp.bbox_min[idx]).abs();
        d_max.max(d_min).max(half_span)
    };
    let (a, b) = match spin_axis {
        BalancingAxis::X => (1usize, 2usize),
        BalancingAxis::Y => (0usize, 2usize),
        BalancingAxis::Z => (0usize, 1usize),
    };
    axis_ext(a).max(axis_ext(b))
}

fn assess_campbell_physical_validity(
    mp: &MassProperties,
    density_g_cm3: f64,
    cfg: &CampbellConfig,
    search_max_rpm: f64,
) -> CampbellPhysicalValidity {
    let r_outer_mm = compute_bounding_outer_radius_mm(mp, cfg.spin_axis);
    if !cfg.operating_rpm.is_finite()
        || cfg.operating_rpm <= 0.0
        || !cfg.max_rpm.is_finite()
        || cfg.max_rpm <= 0.0
        || !density_g_cm3.is_finite()
        || density_g_cm3 <= 0.0
        || !r_outer_mm.is_finite()
        || r_outer_mm <= 0.0
    {
        return CampbellPhysicalValidity {
            verdict: CampbellPhysicalValidityVerdict::InvalidInput,
            bounding_outer_radius_mm: if r_outer_mm.is_finite() {
                r_outer_mm
            } else {
                0.0
            },
            v_tip_m_s: 0.0,
            centrifugal_hoop_stress_mpa: 0.0,
            max_allowed_tip_speed_m_s: CAMPBELL_MAX_PHYSICAL_TIP_SPEED_M_S,
            max_allowed_hoop_stress_mpa: CAMPBELL_MAX_PHYSICAL_HOOP_STRESS_MPA,
            max_allowed_operating_rpm: CAMPBELL_MAX_PHYSICAL_OPERATING_RPM,
            max_allowed_search_rpm: CAMPBELL_MAX_PHYSICAL_SEARCH_RPM,
            validity_limit_reason: Some(
                "Invalid or non-finite rotor geometry/density/RPM input for physical validity check."
                    .into(),
            ),
        };
    }

    let omega_rad_s = 2.0 * PI * cfg.operating_rpm / 60.0;
    let r_outer_m = r_outer_mm * 1.0e-3;
    let v_tip_m_s = omega_rad_s * r_outer_m;
    let rho_kg_m3 = density_g_cm3 * 1_000.0;
    let centrifugal_hoop_stress_mpa = rho_kg_m3 * v_tip_m_s * v_tip_m_s * 1.0e-6;

    let mut violations: Vec<String> = Vec::new();
    if cfg.operating_rpm > CAMPBELL_MAX_PHYSICAL_OPERATING_RPM {
        violations.push(format!(
            "operating_rpm={:.3e} rpm > physical spindle ceiling {:.0} rpm",
            cfg.operating_rpm, CAMPBELL_MAX_PHYSICAL_OPERATING_RPM
        ));
    }
    if !search_max_rpm.is_finite() || search_max_rpm > CAMPBELL_MAX_PHYSICAL_SEARCH_RPM {
        violations.push(format!(
            "search_max_rpm={:.3e} rpm > physical resonance search ceiling {:.0} rpm",
            search_max_rpm, CAMPBELL_MAX_PHYSICAL_SEARCH_RPM
        ));
    }
    if !v_tip_m_s.is_finite() || v_tip_m_s > CAMPBELL_MAX_PHYSICAL_TIP_SPEED_M_S {
        violations.push(format!(
            "rim tip velocity v_tip={:.2} m/s (R_outer={:.2} mm) > physical limit {:.1} m/s",
            v_tip_m_s, r_outer_mm, CAMPBELL_MAX_PHYSICAL_TIP_SPEED_M_S
        ));
    }
    if !centrifugal_hoop_stress_mpa.is_finite()
        || centrifugal_hoop_stress_mpa > CAMPBELL_MAX_PHYSICAL_HOOP_STRESS_MPA
    {
        violations.push(format!(
            "thin-ring centrifugal hoop stress sigma_hoop={:.2} MPa > metallic burst validity limit {:.1} MPa",
            centrifugal_hoop_stress_mpa, CAMPBELL_MAX_PHYSICAL_HOOP_STRESS_MPA
        ));
    }

    if violations.is_empty() {
        CampbellPhysicalValidity {
            verdict: CampbellPhysicalValidityVerdict::ValidWithinPhysicalEnvelope,
            bounding_outer_radius_mm: r_outer_mm,
            v_tip_m_s,
            centrifugal_hoop_stress_mpa,
            max_allowed_tip_speed_m_s: CAMPBELL_MAX_PHYSICAL_TIP_SPEED_M_S,
            max_allowed_hoop_stress_mpa: CAMPBELL_MAX_PHYSICAL_HOOP_STRESS_MPA,
            max_allowed_operating_rpm: CAMPBELL_MAX_PHYSICAL_OPERATING_RPM,
            max_allowed_search_rpm: CAMPBELL_MAX_PHYSICAL_SEARCH_RPM,
            validity_limit_reason: None,
        }
    } else {
        CampbellPhysicalValidity {
            verdict: CampbellPhysicalValidityVerdict::OutOfPhysicalValidity,
            bounding_outer_radius_mm: r_outer_mm,
            v_tip_m_s: if v_tip_m_s.is_finite() {
                v_tip_m_s
            } else {
                f64::MAX
            },
            centrifugal_hoop_stress_mpa: if centrifugal_hoop_stress_mpa.is_finite() {
                centrifugal_hoop_stress_mpa
            } else {
                f64::MAX
            },
            max_allowed_tip_speed_m_s: CAMPBELL_MAX_PHYSICAL_TIP_SPEED_M_S,
            max_allowed_hoop_stress_mpa: CAMPBELL_MAX_PHYSICAL_HOOP_STRESS_MPA,
            max_allowed_operating_rpm: CAMPBELL_MAX_PHYSICAL_OPERATING_RPM,
            max_allowed_search_rpm: CAMPBELL_MAX_PHYSICAL_SEARCH_RPM,
            validity_limit_reason: Some(format!(
                "Out of physical validity envelope: {}",
                violations.join("; ")
            )),
        }
    }
}

fn build_rotor_model_provenance(
    cfg: &CampbellConfig,
    mass_kg: f64,
    ip_kg_m2: f64,
    it_kg_m2: f64,
) -> RotorModelProvenance {
    RotorModelProvenance {
        model_kind: RotorModelKind::Reduced1DLumpedTimoshenkoShaftBearing,
        geometry_source: "OCCT B-Rep MassProperties + InertiaTensor".into(),
        spin_axis: cfg.spin_axis,
        mass_kg,
        polar_inertia_ip_kg_m2: ip_kg_m2,
        transverse_inertia_it_kg_m2: it_kg_m2,
        bearing_stiffness_n_mm: cfg.bearing_stiffness_n_mm,
        bearing_span_mm: cfg.bearing_span_mm,
        overhang_mm: cfg.overhang_mm,
        bearing_damping_ratio: cfg.bearing_damping_ratio,
        bearing_anisotropy_ratio: cfg.bearing_anisotropy_ratio,
        not_equivalent_to_3d_continuum_modal: true,
        externally_physically_validated: false,
        explanation: format!(
            "Reduced 4-DOF overhung lumped-inertia gyroscopic shaft-bearing model (m={mass_kg:.4} kg, Ip={ip_kg_m2:.4e} kg*m^2, It={it_kg_m2:.4e} kg*m^2, k_r={:.0} N/mm, span={:.1} mm, overhang={:.1} mm); rigid rotor on elastic spindle bearings — NOT equivalent to 3D continuum elastic modal FEM with rigid base clamping.",
            cfg.bearing_stiffness_n_mm, cfg.bearing_span_mm, cfg.overhang_mm
        ),
    }
}

/// Computes a full speed-dependent gyroscopic Campbell diagram from B-Rep mass & inertia properties.
pub fn compute_campbell_diagram(
    mp: &MassProperties,
    inertia: &InertiaTensor,
    density_g_cm3: f64,
    cfg: &CampbellConfig,
) -> CampbellReport {
    let invalid = |msg: String| {
        let mut pv = assess_campbell_physical_validity(mp, density_g_cm3, cfg, 0.0);
        pv.verdict = CampbellPhysicalValidityVerdict::InvalidInput;
        pv.validity_limit_reason = Some(msg.clone());
        CampbellReport {
            status: CampbellStatus::NotVerified,
            passed: false,
            rotor_mass_kg: 0.0,
            polar_inertia_kg_m2: 0.0,
            transverse_inertia_kg_m2: 0.0,
            gyroscopic_ratio_ip_over_it: 0.0,
            static_mode1_hz: 0.0,
            static_mode2_hz: 0.0,
            operating_rpm: if cfg.operating_rpm.is_finite() {
                cfg.operating_rpm
            } else {
                0.0
            },
            operating_point: CampbellSpeedPoint {
                rpm: 0.0,
                sync_1x_hz: 0.0,
                sync_2x_hz: 0.0,
                mode1_backward_hz: 0.0,
                mode1_forward_hz: 0.0,
                mode2_backward_hz: 0.0,
                mode2_forward_hz: 0.0,
            },
            first_1x_forward_critical_rpm: None,
            nearest_critical_rpm: None,
            separation_margin_pct: None,
            search_max_rpm: 0.0,
            verified_clearance_above_op_pct: 0.0,
            min_separation_margin_pct: cfg.min_separation_margin_pct,
            bearing_damping_ratio: 0.0,
            logarithmic_decrement: 0.0,
            amplification_factor_q: None,
            damped_mode1_forward_hz: 0.0,
            anisotropic_minor_static_mode1_hz: None,
            orbit_singular_resonance: false,
            synchronous_orbit_amplitude_um: None,
            synchronous_orbit_minor_um: None,
            synchronous_orbit_backward_whirl: false,
            resonance_search_complete: false,
            resonance_search_method: "Unverified".into(),
            resonance_residual_max_hz: 0.0,
            critical_speeds: Vec::new(),
            speed_points: Vec::new(),
            warnings: vec![msg.clone()],
            summary_de: format!("NOT_VERIFIED: {msg}"),
            physical_validity: pv,
            within_reduced_1d_operating_envelope: false,
            operational_release_allowed: false,
            model_provenance: build_rotor_model_provenance(cfg, 0.0, 0.0, 0.0),
            overall_verdict: OverallEngineeringVerdict::NotVerified,
        }
    };

    if !density_g_cm3.is_finite()
        || density_g_cm3 <= 0.0
        || !mp.volume_mm3.is_finite()
        || mp.volume_mm3 <= 1e-6
    {
        return invalid("Ungueltige Bauteilmasse oder Dichte fuer Rotordynamik.".into());
    }
    if !inertia.valid {
        return invalid("Ungueltiger Traegheitstensor (OCCT InertiaTensor invalid).".into());
    }
    if !cfg.operating_rpm.is_finite() || cfg.operating_rpm <= 0.0 {
        return invalid(
            "Ungueltige Betriebsdrehzahl: operating_rpm muss endlich und > 0 sein.".into(),
        );
    }
    if !cfg.max_rpm.is_finite() || cfg.max_rpm <= 0.0 {
        return invalid("Ungueltige Maximaldrehzahl: max_rpm muss endlich und > 0 sein.".into());
    }
    if !cfg.bearing_stiffness_n_mm.is_finite() || cfg.bearing_stiffness_n_mm <= 0.0 {
        return invalid(
            "Ungueltige Lagersteifigkeit: bearing_stiffness_n_mm muss > 0 N/mm sein.".into(),
        );
    }
    if !cfg.bearing_span_mm.is_finite() || cfg.bearing_span_mm <= 1.0 {
        return invalid("Ungueltiger Lagerabstand: bearing_span_mm muss > 1 mm sein.".into());
    }
    if !cfg.overhang_mm.is_finite() || cfg.overhang_mm < 0.0 {
        return invalid("Ungueltige Auskragung: overhang_mm muss >= 0 mm sein.".into());
    }
    if !cfg.min_separation_margin_pct.is_finite() || cfg.min_separation_margin_pct < 0.0 {
        return invalid(
            "Ungueltiger Sicherheitsabstand: min_separation_margin_pct muss >= 0% sein.".into(),
        );
    }
    if !cfg.bearing_damping_ratio.is_finite()
        || cfg.bearing_damping_ratio < 0.0
        || cfg.bearing_damping_ratio >= 0.7
    {
        return invalid(
            "Ungueltiges Lager-Daempfungsmass: bearing_damping_ratio muss in [0.0, 0.7) liegen."
                .into(),
        );
    }
    if !cfg.bearing_anisotropy_ratio.is_finite()
        || cfg.bearing_anisotropy_ratio < 0.2
        || cfg.bearing_anisotropy_ratio > 1.0
    {
        return invalid(
            "Ungueltiges Lager-Anisotropieverhaeltnis: bearing_anisotropy_ratio muss in [0.2, 1.0] liegen."
                .into(),
        );
    }
    if !cfg.residual_unbalance_g_mm.is_finite() || cfg.residual_unbalance_g_mm < 0.0 {
        return invalid(
            "Ungueltige Restunwucht: residual_unbalance_g_mm muss endlich und >= 0 sein.".into(),
        );
    }

    let rotor_mass_kg = mp.volume_mm3 * density_g_cm3 * 1.0e-6;
    let mi = inertia.mass_inertia_kg_mm2(density_g_cm3);
    // Convert kg*mm^2 -> kg*m^2 (1e-6)
    let (ip_kg_m2, it_kg_m2) = match cfg.spin_axis {
        BalancingAxis::X => (mi.ixx * 1.0e-6, 0.5 * (mi.iyy + mi.izz) * 1.0e-6),
        BalancingAxis::Y => (mi.iyy * 1.0e-6, 0.5 * (mi.ixx + mi.izz) * 1.0e-6),
        BalancingAxis::Z => (mi.izz * 1.0e-6, 0.5 * (mi.ixx + mi.iyy) * 1.0e-6),
    };
    if !ip_kg_m2.is_finite() || ip_kg_m2 <= 1e-12 || !it_kg_m2.is_finite() || it_kg_m2 <= 1e-12 {
        return invalid("Traegheitsmomente I_p / I_t sind degeneriert oder nicht endlich.".into());
    }

    let k_r = cfg.bearing_stiffness_n_mm * 1_000.0; // N/mm -> N/m
    let span_m = cfg.bearing_span_mm * 1.0e-3;
    let overhang_m = cfg.overhang_mm * 1.0e-3;
    let k_theta = 0.5 * k_r * span_m * span_m; // N*m/rad for dual-bearing span S
    let rotor = RotorSi {
        m: rotor_mass_kg,
        ip: ip_kg_m2,
        it: it_kg_m2,
        k11: k_r,
        k12: -k_r * overhang_m,
        k22: k_r * overhang_m * overhang_m + k_theta,
        alpha_k: cfg.bearing_anisotropy_ratio,
    };

    let sweep_max = cfg.max_rpm.max(cfg.operating_rpm * 1.25);
    let search_max_rpm = sweep_max.max(cfg.operating_rpm * 2.5);
    let physical_validity =
        assess_campbell_physical_validity(mp, density_g_cm3, cfg, search_max_rpm);
    let model_provenance = build_rotor_model_provenance(cfg, rotor_mass_kg, ip_kg_m2, it_kg_m2);

    // Hard fail-closed block for unphysical/overflow RPM regimes (e.g. 1e9 rpm -> 2.5e9 search window):
    // NEVER sweep bogus 1e9+ RPM ranges and NEVER return PASS or claim operational release!
    if !sweep_max.is_finite()
        || !search_max_rpm.is_finite()
        || cfg.operating_rpm > CAMPBELL_MAX_PHYSICAL_OPERATING_RPM
        || search_max_rpm > CAMPBELL_MAX_PHYSICAL_SEARCH_RPM
    {
        let reason = physical_validity
            .validity_limit_reason
            .clone()
            .unwrap_or_else(|| {
                format!(
                    "Unphysical operating/search RPM envelope (operating_rpm={:.3e}, search_max_rpm={:.3e}).",
                    cfg.operating_rpm, search_max_rpm
                )
            });
        let static_pt = rotor.eval_point(0.0).unwrap_or(CampbellSpeedPoint {
            rpm: 0.0,
            sync_1x_hz: 0.0,
            sync_2x_hz: 0.0,
            mode1_backward_hz: 0.0,
            mode1_forward_hz: 0.0,
            mode2_backward_hz: 0.0,
            mode2_forward_hz: 0.0,
        });
        let gyro_ratio = ip_kg_m2 / it_kg_m2;
        return CampbellReport {
            status: CampbellStatus::Fail,
            passed: false,
            rotor_mass_kg,
            polar_inertia_kg_m2: ip_kg_m2,
            transverse_inertia_kg_m2: it_kg_m2,
            gyroscopic_ratio_ip_over_it: gyro_ratio,
            static_mode1_hz: static_pt.mode1_forward_hz,
            static_mode2_hz: static_pt.mode2_forward_hz,
            operating_rpm: cfg.operating_rpm,
            operating_point: CampbellSpeedPoint {
                rpm: cfg.operating_rpm,
                sync_1x_hz: cfg.operating_rpm / 60.0,
                sync_2x_hz: 2.0 * cfg.operating_rpm / 60.0,
                mode1_backward_hz: 0.0,
                mode1_forward_hz: 0.0,
                mode2_backward_hz: 0.0,
                mode2_forward_hz: 0.0,
            },
            first_1x_forward_critical_rpm: None,
            nearest_critical_rpm: None,
            separation_margin_pct: None,
            search_max_rpm: if search_max_rpm.is_finite() {
                search_max_rpm
            } else {
                0.0
            },
            verified_clearance_above_op_pct: 0.0,
            min_separation_margin_pct: cfg.min_separation_margin_pct,
            bearing_damping_ratio: cfg.bearing_damping_ratio,
            logarithmic_decrement: 0.0,
            amplification_factor_q: (cfg.bearing_damping_ratio > 1e-9)
                .then_some(1.0 / (2.0 * cfg.bearing_damping_ratio)),
            damped_mode1_forward_hz: 0.0,
            anisotropic_minor_static_mode1_hz: if !rotor.is_isotropic() {
                Some(static_pt.mode1_backward_hz)
            } else {
                None
            },
            orbit_singular_resonance: false,
            synchronous_orbit_amplitude_um: None,
            synchronous_orbit_minor_um: None,
            synchronous_orbit_backward_whirl: false,
            resonance_search_complete: false,
            resonance_search_method: "BlockedOutOfPhysicalValidity".into(),
            resonance_residual_max_hz: 0.0,
            critical_speeds: Vec::new(),
            speed_points: Vec::new(),
            warnings: vec![reason.clone()],
            summary_de: format!(
                "FAIL [OUT_OF_PHYSICAL_VALIDITY]: {reason} (v_tip={:.2} m/s, sigma_hoop={:.2} MPa; Freigabe blockiert).",
                physical_validity.v_tip_m_s, physical_validity.centrifugal_hoop_stress_mpa
            ),
            physical_validity,
            within_reduced_1d_operating_envelope: false,
            operational_release_allowed: false,
            model_provenance,
            overall_verdict: OverallEngineeringVerdict::Fail,
        };
    }

    let steps = cfg.rpm_steps.clamp(9, 241);
    let mut speed_points = Vec::with_capacity(steps);
    for i in 0..steps {
        let rpm = sweep_max * (i as f64) / ((steps - 1) as f64);
        match rotor.eval_point(rpm) {
            Ok(pt) => speed_points.push(pt),
            Err(err) => {
                return invalid(format!(
                    "Eigenfrequenzloesung bei {rpm:.1} rpm fehlgeschlagen: {err}"
                ));
            }
        }
    }

    let static_pt = speed_points[0].clone();
    let operating_point = match rotor.eval_point(cfg.operating_rpm) {
        Ok(pt) => pt,
        Err(err) => {
            return invalid(format!(
                "Eigenfrequenzloesung bei Betriebsdrehzahl {:.1} rpm fehlgeschlagen: {err}",
                cfg.operating_rpm
            ));
        }
    };
    let anisotropic_minor_static_mode1_hz = if !rotor.is_isotropic() {
        Some(static_pt.mode1_backward_hz)
    } else {
        None
    };

    let mut orders = vec![1u32, 2u32];
    if cfg.harmonic_order >= 3 && !orders.contains(&cfg.harmonic_order) {
        orders.push(cfg.harmonic_order);
    }

    type BranchDef = (u8, WhirlDirection, fn(&CampbellSpeedPoint) -> f64);
    let branches: [BranchDef; 4] = [
        (1, WhirlDirection::Backward, |p| p.mode1_backward_hz),
        (1, WhirlDirection::Forward, |p| p.mode1_forward_hz),
        (2, WhirlDirection::Backward, |p| p.mode2_backward_hz),
        (2, WhirlDirection::Forward, |p| p.mode2_forward_hz),
    ];

    let mut critical_speeds: Vec<CriticalSpeedCrossing> = Vec::new();
    let mut resonance_search_complete = true;
    let mut resonance_residual_max_hz = 0.0_f64;
    let mut search_warnings: Vec<String> = Vec::new();
    for &order in &orders {
        let ord_f = f64::from(order);
        let (all_analytical, order_complete) =
            rotor.analytical_coupled_critical_rpms_checked(order, search_max_rpm);
        if !order_complete {
            resonance_search_complete = false;
            search_warnings.push(format!(
                "Vollstaendigkeitsnachweis (Sturm-Kette / Residuum) der kritischen Drehzahlsuche fuer Ordnung {order}X fehlgeschlagen (NOT_VERIFIED)."
            ));
        }
        let analytical_rpms: Vec<f64> = all_analytical
            .into_iter()
            .filter(|&r| r > 0.0 && r <= search_max_rpm)
            .collect();
        let mut matched_analytical = vec![false; analytical_rpms.len()];

        for &(mode_num, whirl, getter) in &branches {
            let mut cand_rpms = analytical_rpms.clone();
            let scanned = find_bidirectional_crossings(
                |rpm| {
                    rotor
                        .eval_point(rpm)
                        .map(|p| getter(&p) - ord_f * rpm / 60.0)
                        .unwrap_or(f64::NAN)
                },
                0.0,
                search_max_rpm,
                320,
            );
            cand_rpms.extend(scanned);
            cand_rpms.sort_by(|a, b| a.total_cmp(b));

            for crit_rpm in cand_rpms {
                if crit_rpm <= 0.0 || crit_rpm > search_max_rpm {
                    continue;
                }
                if critical_speeds.iter().any(|c| {
                    c.mode_number == mode_num
                        && c.whirl == whirl
                        && c.excitation_order == order
                        && (c.critical_rpm - crit_rpm).abs() < 0.5
                }) {
                    continue;
                }
                let Ok(pt) = rotor.eval_point(crit_rpm) else {
                    resonance_search_complete = false;
                    continue;
                };
                let branch_hz = getter(&pt);
                let exc_hz = ord_f * crit_rpm / 60.0;
                let res_hz = (branch_hz - exc_hz).abs();
                let res_tol = (exc_hz * 1e-3).max(0.05);
                if res_hz <= res_tol {
                    if res_hz > resonance_residual_max_hz {
                        resonance_residual_max_hz = res_hz;
                    }
                    for (idx, &a_rpm) in analytical_rpms.iter().enumerate() {
                        if (a_rpm - crit_rpm).abs() <= (a_rpm * 1e-3).max(0.5) {
                            matched_analytical[idx] = true;
                        }
                    }
                    let sep_pct =
                        ((crit_rpm - cfg.operating_rpm).abs() / cfg.operating_rpm) * 100.0;
                    critical_speeds.push(CriticalSpeedCrossing {
                        mode_number: mode_num,
                        whirl,
                        excitation_order: order,
                        critical_rpm: crit_rpm,
                        frequency_hz: exc_hz,
                        separation_from_operating_pct: sep_pct,
                    });
                }
            }
        }
        // Every algebraic Sturm-certified root inside `(0, search_max_rpm]` MUST match a verified branch crossing!
        if matched_analytical.iter().any(|&m| !m) {
            resonance_search_complete = false;
            search_warnings.push(format!(
                "Analytische kritische Drehzahl fuer Ordnung {order}X konnte keinem Eigenfrequenz-Ast zugeordnet werden (NOT_VERIFIED)."
            ));
        }
    }
    critical_speeds.sort_by(|a, b| a.critical_rpm.total_cmp(&b.critical_rpm));

    // Exact modal damping & coupled 4-DOF complex synchronous 1X unbalance orbit response
    let zeta = cfg.bearing_damping_ratio;
    let damp_root = (1.0 - zeta * zeta).max(1e-6).sqrt();
    let logarithmic_decrement = (2.0 * PI * zeta) / damp_root;
    let amplification_factor_q = (zeta > 1e-9).then_some(1.0 / (2.0 * zeta));
    let damped_mode1_forward_hz = operating_point.mode1_forward_hz * damp_root;

    let is_exact_undamped_1x_resonance = zeta <= 1e-9
        && cfg.residual_unbalance_g_mm > 0.0
        && critical_speeds.iter().any(|c| {
            c.excitation_order == 1
                && c.separation_from_operating_pct < 0.05
                && (!rotor.is_isotropic() || c.whirl == WhirlDirection::Forward)
        });
    let omega_op = 2.0 * PI * cfg.operating_rpm / 60.0;
    // Use true Mode-1 major-axis static natural frequency (immune to anisotropic mode-2 minor sorting)
    let omega1_ref = match rotor.solve_whirl_pair(0.0, 1.0) {
        Ok((w1, _)) => w1,
        Err(err) => return invalid(err),
    };
    let u_kg_m = cfg.residual_unbalance_g_mm * 1.0e-6;
    let (
        orbit_singular_resonance,
        synchronous_orbit_amplitude_um,
        synchronous_orbit_minor_um,
        synchronous_orbit_backward_whirl,
    ) = match rotor.solve_coupled_synchronous_orbit(
        omega_op,
        zeta,
        u_kg_m,
        omega1_ref,
        is_exact_undamped_1x_resonance,
    ) {
        CoupledOrbitResult::ZeroUnbalance => (false, Some(0.0), Some(0.0), false),
        CoupledOrbitResult::SingularResonance => (true, None, None, false),
        CoupledOrbitResult::Elliptical {
            major_um,
            minor_um,
            backward_whirl,
        } => (false, Some(major_um), Some(minor_um), backward_whirl),
    };

    let first_1x_forward_critical_rpm = critical_speeds
        .iter()
        .find(|c| c.excitation_order == 1 && c.whirl == WhirlDirection::Forward)
        .map(|c| c.critical_rpm);

    // Evaluate separation margin honestly: NEVER invent `100%` if no crossing occurred in the window!
    let nearest = critical_speeds.iter().min_by(|a, b| {
        a.separation_from_operating_pct
            .total_cmp(&b.separation_from_operating_pct)
    });
    let (nearest_critical_rpm, separation_margin_pct) = match nearest {
        Some(c) => (Some(c.critical_rpm), Some(c.separation_from_operating_pct)),
        None => (None, None),
    };
    let verified_clearance_above_op_pct =
        ((search_max_rpm - cfg.operating_rpm) / cfg.operating_rpm * 100.0).max(0.0);

    let physical_ok =
        physical_validity.verdict == CampbellPhysicalValidityVerdict::ValidWithinPhysicalEnvelope;
    let margin_ok = !orbit_singular_resonance
        && match separation_margin_pct {
            Some(sm) => sm >= cfg.min_separation_margin_pct,
            None => verified_clearance_above_op_pct >= cfg.min_separation_margin_pct,
        };
    let within_reduced_1d_operating_envelope =
        physical_ok && resonance_search_complete && margin_ok;
    // Reduced 1D lumped Timoshenko Campbell screening without external 3D/physical validation MUST
    // NEVER falsely grant operational release (`operational_release_allowed` stays `false`!).
    let operational_release_allowed = false;
    let (status, passed, overall_verdict) = if !physical_ok {
        (CampbellStatus::Fail, false, OverallEngineeringVerdict::Fail)
    } else if !resonance_search_complete {
        (
            CampbellStatus::NotVerified,
            false,
            OverallEngineeringVerdict::NotVerified,
        )
    } else if margin_ok {
        (
            CampbellStatus::Pass,
            true,
            OverallEngineeringVerdict::NotVerified,
        )
    } else {
        (CampbellStatus::Fail, false, OverallEngineeringVerdict::Fail)
    };
    let resonance_search_method = if rotor.is_isotropic() {
        "ClosedFormQuadratic+ResidualVerified+BidirectionalScan".to_string()
    } else {
        "ScaledRolleQuartic+SturmTheoremCertified+BidirectionalScan".to_string()
    };

    let mut warnings = search_warnings;
    if !physical_ok {
        if let Some(ref reason) = physical_validity.validity_limit_reason {
            warnings.push(format!("PHYSIKALISCHE GUELTIGKEITSGRENZE: {reason}"));
        }
    }
    if orbit_singular_resonance {
        warnings.push(format!(
            "SINGULAERE RESONANZ bei {:.0} rpm (ungedaempft, zeta={:.4}): Stationaeres lineares Modell ist mathematisch singulaer — keine endliche Orbit-Amplitude berechenbar.",
            cfg.operating_rpm, zeta
        ));
    }
    if let Some(c) = nearest {
        if c.separation_from_operating_pct < cfg.min_separation_margin_pct {
            let dir_lbl = match c.whirl {
                WhirlDirection::Forward => "Vorwaerts-Gleichlauf",
                WhirlDirection::Backward => "Rueckwaerts-Gegenlauf",
            };
            warnings.push(format!(
                "Kritische Resonanznaehe bei {:.0} rpm: Mode {} ({}, {}X) liegt bei {:.0} rpm ({:.1} Hz) -> Abstand {:.1}% < {:.1}%.",
                cfg.operating_rpm,
                c.mode_number,
                dir_lbl,
                c.excitation_order,
                c.critical_rpm,
                c.frequency_hz,
                c.separation_from_operating_pct,
                cfg.min_separation_margin_pct
            ));
        }
    } else {
        warnings.push(format!(
            "Keine Resonanzkreuzung im Suchbereich 0..{:.0} rpm gefunden (Abstand zum Suchfensterende >={:.1}%; Sicherheitsabstand nicht erfunden).",
            search_max_rpm, verified_clearance_above_op_pct
        ));
    }

    if within_reduced_1d_operating_envelope && !model_provenance.externally_physically_validated {
        warnings.push(
            "REDUZIERTES 1D-MODELL (operational_release_allowed=false): Betriebspunkt liegt innerhalb der reduzierten 1D-Huellkurve (within_reduced_1d_operating_envelope=true), jedoch keine Betriebsfreigabe ohne 3D-Modal-FEM / physikalische Validierung.".into(),
        );
    }

    let gyro_ratio = ip_kg_m2 / it_kg_m2;
    let margin_txt = match separation_margin_pct {
        Some(sm) => format!("{sm:.1}%"),
        None => format!("keine Kreuzung <= {search_max_rpm:.0} rpm"),
    };
    let validity_tag = if !physical_ok {
        format!(
            " [OUT_OF_PHYSICAL_VALIDITY: v_tip={:.1} m/s, sigma_hoop={:.1} MPa]",
            physical_validity.v_tip_m_s, physical_validity.centrifugal_hoop_stress_mpa
        )
    } else {
        String::new()
    };
    let summary_de = format!(
        "{}{}: m={:.2} kg, I_p/I_t={:.2}, f_1(0)={:.1} Hz -> [{:.1} BWD / {:.1} FWD Hz bei {:.0} rpm], {} kritische Kreuzung(en), Sicherheitsabstand={} (Soll >= {:.0}%).",
        match status {
            CampbellStatus::Pass => "PASS",
            CampbellStatus::Fail => "FAIL",
            CampbellStatus::NotVerified => "NOT_VERIFIED",
        },
        validity_tag,
        rotor_mass_kg,
        gyro_ratio,
        static_pt.mode1_forward_hz,
        operating_point.mode1_backward_hz,
        operating_point.mode1_forward_hz,
        cfg.operating_rpm,
        critical_speeds.len(),
        margin_txt,
        cfg.min_separation_margin_pct,
    );

    CampbellReport {
        status,
        passed,
        rotor_mass_kg,
        polar_inertia_kg_m2: ip_kg_m2,
        transverse_inertia_kg_m2: it_kg_m2,
        gyroscopic_ratio_ip_over_it: gyro_ratio,
        static_mode1_hz: static_pt.mode1_forward_hz,
        static_mode2_hz: static_pt.mode2_forward_hz,
        operating_rpm: cfg.operating_rpm,
        operating_point,
        first_1x_forward_critical_rpm,
        nearest_critical_rpm,
        separation_margin_pct,
        search_max_rpm,
        verified_clearance_above_op_pct,
        min_separation_margin_pct: cfg.min_separation_margin_pct,
        bearing_damping_ratio: zeta,
        logarithmic_decrement,
        amplification_factor_q,
        damped_mode1_forward_hz,
        anisotropic_minor_static_mode1_hz,
        orbit_singular_resonance,
        synchronous_orbit_amplitude_um,
        synchronous_orbit_minor_um,
        synchronous_orbit_backward_whirl,
        resonance_search_complete,
        resonance_search_method,
        resonance_residual_max_hz,
        critical_speeds,
        speed_points,
        warnings,
        summary_de,
        physical_validity,
        within_reduced_1d_operating_envelope,
        operational_release_allowed,
        model_provenance,
        overall_verdict,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hainbuch_kernel::BrepSolid;

    #[test]
    fn campbell_diagram_matches_zero_rpm_limit_and_gyroscopic_whirl_splitting() {
        // Solid steel rotor Ø120 mm x L=80 mm (classic chuck body geometry)
        let rotor =
            BrepSolid::make_cylinder(60.0, 80.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]).expect("rotor");
        let mp = rotor.mass_properties();
        let inertia = rotor.inertia_tensor();
        let density = 7.85;

        // 1. Zero-overhang analytical limit: exact decoupling into sqrt(k_r/m) and sqrt(k_theta/I_t)
        let cfg_zero_l = CampbellConfig {
            spin_axis: BalancingAxis::Y,
            operating_rpm: 12_000.0,
            max_rpm: 24_000.0,
            bearing_stiffness_n_mm: 50_000.0,
            bearing_span_mm: 80.0,
            overhang_mm: 0.0,
            ..CampbellConfig::default()
        };
        let rep0 = compute_campbell_diagram(&mp, &inertia, density, &cfg_zero_l);
        let k_r = 50_000.0 * 1_000.0;
        let k_theta = 0.5 * k_r * 0.08 * 0.08;
        let f_trans = (k_r / rep0.rotor_mass_kg).sqrt() / (2.0 * PI);
        let f_tilt = (k_theta / rep0.transverse_inertia_kg_m2).sqrt() / (2.0 * PI);
        let expected_f1 = f_trans.min(f_tilt);
        let expected_f2 = f_trans.max(f_tilt);
        assert!(
            (rep0.static_mode1_hz - expected_f1).abs() < 1e-4
                && (rep0.static_mode2_hz - expected_f2).abs() < 1e-4,
            "Zero-overhang static modes must match exact analytical frequencies: got ({:.3}, {:.3}), expected ({:.3}, {:.3})",
            rep0.static_mode1_hz,
            rep0.static_mode2_hz,
            expected_f1,
            expected_f2
        );

        // 2. Coupled overhung gyroscopic whirl splitting: Forward whirl rises, Backward whirl drops
        let cfg_coupled = CampbellConfig {
            spin_axis: BalancingAxis::Y,
            operating_rpm: 15_000.0,
            max_rpm: 40_000.0,
            bearing_stiffness_n_mm: 18_000.0, // Softened spindle so critical speeds fall inside 0..40k RPM
            bearing_span_mm: 70.0,
            overhang_mm: 65.0,
            ..CampbellConfig::default()
        };
        let rep = compute_campbell_diagram(&mp, &inertia, density, &cfg_coupled);
        assert!(
            rep.operating_point.mode1_forward_hz > rep.static_mode1_hz
                && rep.operating_point.mode1_backward_hz < rep.static_mode1_hz,
            "Gyroscopic splitting violated on Mode 1: bwd={:.2}, static={:.2}, fwd={:.2}",
            rep.operating_point.mode1_backward_hz,
            rep.static_mode1_hz,
            rep.operating_point.mode1_forward_hz
        );
        assert!(
            rep.operating_point.mode2_forward_hz > rep.static_mode2_hz
                && rep.operating_point.mode2_backward_hz < rep.static_mode2_hz,
            "Gyroscopic splitting violated on Mode 2: bwd={:.2}, static={:.2}, fwd={:.2}",
            rep.operating_point.mode2_backward_hz,
            rep.static_mode2_hz,
            rep.operating_point.mode2_forward_hz
        );
        assert!(
            !rep.critical_speeds.is_empty(),
            "Softened overhung rotor must cross critical speeds within 0..40k RPM"
        );

        // 3. Operating directly on top of a critical speed MUST FAIL separation margin
        let crit_rpm = rep.critical_speeds[0].critical_rpm;
        let mut cfg_resonance = cfg_coupled.clone();
        cfg_resonance.operating_rpm = crit_rpm;
        let rep_res = compute_campbell_diagram(&mp, &inertia, density, &cfg_resonance);
        assert_eq!(rep_res.status, CampbellStatus::Fail);
        assert!(!rep_res.passed);
        assert!(rep_res.separation_margin_pct.is_some_and(|sm| sm < 1.0));

        // 4. Reverse-direction (- -> +) and tangential crossing detection verified explicitly
        let rev_roots = find_bidirectional_crossings(|x| x - 3500.0, 0.0, 10_000.0, 200);
        assert_eq!(rev_roots.len(), 1);
        assert!((rev_roots[0] - 3500.0).abs() < 1e-2);
        let tan_roots =
            find_bidirectional_crossings(|x| ((x - 4200.0) / 1000.0).powi(2), 0.0, 10_000.0, 200);
        assert_eq!(tan_roots.len(), 1);
        assert!((tan_roots[0] - 4200.0).abs() < 5.0);

        // 5. Super-stiff rotor with NO resonance inside search interval MUST NOT invent 100% margin
        let cfg_stiff = CampbellConfig {
            spin_axis: BalancingAxis::Y,
            operating_rpm: 3_000.0,
            max_rpm: 6_000.0,
            bearing_stiffness_n_mm: 5_000_000.0,
            bearing_span_mm: 120.0,
            overhang_mm: 10.0,
            ..CampbellConfig::default()
        };
        let rep_stiff = compute_campbell_diagram(&mp, &inertia, density, &cfg_stiff);
        assert!(rep_stiff.nearest_critical_rpm.is_none());
        assert!(
            rep_stiff.separation_margin_pct.is_none(),
            "No resonance in search window must report separation_margin_pct=None, never fabricated 100%"
        );

        // 6. Invalid RPM returns NotVerified (never Pass!)
        let mut cfg_bad = cfg_coupled.clone();
        cfg_bad.operating_rpm = -100.0;
        let rep_bad = compute_campbell_diagram(&mp, &inertia, density, &cfg_bad);
        assert_eq!(rep_bad.status, CampbellStatus::NotVerified);
        assert!(!rep_bad.passed);

        // 7. V17.1 Coupled 4-DOF damped & anisotropic bearing model + elliptical orbit + singularity gate
        let mut cfg_aniso = cfg_coupled;
        cfg_aniso.bearing_damping_ratio = 0.05;
        cfg_aniso.bearing_anisotropy_ratio = 0.64; // sqrt(0.64) == 0.80 exact static split!
        cfg_aniso.residual_unbalance_g_mm = 15.0;
        let rep_aniso = compute_campbell_diagram(&mp, &inertia, density, &cfg_aniso);
        assert!((rep_aniso.amplification_factor_q.unwrap() - 10.0).abs() < 1e-9);
        assert!(
            (rep_aniso.damped_mode1_forward_hz
                - rep_aniso.operating_point.mode1_forward_hz * (1.0 - 0.05_f64.powi(2)).sqrt())
            .abs()
                < 1e-6
        );
        let f_minor = rep_aniso
            .anisotropic_minor_static_mode1_hz
            .expect("anisotropic minor static mode1");
        assert!(
            ((f_minor / rep_aniso.static_mode1_hz) - 0.80).abs() < 1e-4,
            "Anisotropic stiffness ratio 0.64 must yield exact 0.80x static mode1 frequency: got {:.4}",
            f_minor / rep_aniso.static_mode1_hz
        );
        assert!(!rep_aniso.orbit_singular_resonance);
        let orbit_maj = rep_aniso
            .synchronous_orbit_amplitude_um
            .expect("damped elliptical major orbit");
        let orbit_min = rep_aniso
            .synchronous_orbit_minor_um
            .expect("damped elliptical minor orbit");
        assert!(
            orbit_maj > 0.0 && orbit_min >= 0.0 && orbit_min < orbit_maj,
            "Anisotropic bearing must produce a genuine elliptical orbit (minor={orbit_min:.3} < major={orbit_maj:.3})"
        );
        // Verify coupled 4-DOF characteristic determinant residual at operating_rpm is ~0!
        let f_aniso_1x = rep_aniso
            .critical_speeds
            .iter()
            .find(|c| c.excitation_order == 1)
            .expect("anisotropic 1X critical speed");
        let f_iso_1x = rep
            .critical_speeds
            .iter()
            .find(|c| c.excitation_order == 1)
            .expect("isotropic 1X critical speed");
        assert!(
            f_aniso_1x.critical_rpm < f_iso_1x.critical_rpm,
            "Softened anisotropic Y-bearing must shift 1st 1X critical speed downward ({:.1} < {:.1})",
            f_aniso_1x.critical_rpm,
            f_iso_1x.critical_rpm
        );

        // 8. FIX-05: Undamped exact resonance MUST report singular state (orbit == None, NEVER fake finite clamp!)
        let mut cfg_singular = cfg_aniso.clone();
        cfg_singular.bearing_damping_ratio = 0.0;
        cfg_singular.operating_rpm = f_aniso_1x.critical_rpm;
        let rep_sing = compute_campbell_diagram(&mp, &inertia, density, &cfg_singular);
        assert!(
            rep_sing.orbit_singular_resonance,
            "Undamped exact resonance MUST set orbit_singular_resonance=true"
        );
        assert!(
            rep_sing.synchronous_orbit_amplitude_um.is_none(),
            "Undamped exact resonance MUST NOT return a clamped finite amplitude"
        );
        assert_eq!(rep_sing.status, CampbellStatus::Fail);
        assert!(!rep_sing.passed);
    }
}
