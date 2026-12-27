//! Nonlinear Clamping Force, Centrifugal Drop, Thick-Wall Lamé Workpiece Deformation
//! & High-Speed RPM Clamping Curve Analyzer for precision collet chucks and mandrels.
//!
//! Combines:
//! - Tapered wedge / collet cone force transfer with cone & endstop friction (`alpha`, `mu_cone`, `mu_guide`),
//!   return-spring/elastomer preload loss, and self-locking detection.
//! - DIN 6386 / ISO 16156 dynamic centrifugal clamping-force loss (`N_seg * m_seg * r_cg * omega^2`).
//! - Differential thermal expansion interference shift (`(alpha_wp - alpha_chuck) * R * dT`).
//! - Exact Timoshenko & Goodier Lamé thick-walled cylinder elasticity for solid bars and
//!   thin-walled hollow tubes (outer/inner radial collapse, peak hoop & von Mises stress,
//!   workpiece crush safety factor).
//! - Combined cutting-torque + axial-thrust slip safety factor, analytical `max_safe_rpm`,
//!   `zero_force_rpm`, and full RPM operating speed curve.

use crate::eval::RebuildOutput;
use crate::{MaterialKind, PartDocument};
use serde::{Deserialize, Serialize};
use std::f64::consts::PI;

fn default_draw_force_n() -> f64 {
    40_000.0
}
fn default_cone_half_angle_deg() -> f64 {
    15.0
}
fn default_cone_friction_mu() -> f64 {
    0.10
}
fn default_guide_friction_mu() -> f64 {
    0.08
}
fn default_collet_return_force_n() -> f64 {
    1_200.0
}
fn default_chuck_radial_stiffness_n_mm() -> f64 {
    1_500_000.0
}
fn default_segment_count() -> u32 {
    3
}
fn default_segment_mass_kg() -> f64 {
    0.35
}
fn default_segment_cg_radius_mm() -> f64 {
    42.0
}
fn default_workpiece_od_mm() -> f64 {
    40.0
}
fn default_clamping_length_mm() -> f64 {
    35.0
}
fn default_workpiece_material() -> MaterialKind {
    MaterialKind::AlloySteel42CrMo4
}
fn default_chuck_material() -> MaterialKind {
    MaterialKind::AlloySteel42CrMo4
}
fn default_workpiece_friction_mu() -> f64 {
    0.16
}
fn default_cutting_torque_nm() -> f64 {
    180.0
}
fn default_axial_cutting_force_n() -> f64 {
    2_000.0
}
fn default_operating_rpm() -> f64 {
    6_000.0
}
fn default_max_rpm() -> f64 {
    12_000.0
}
fn default_speed_steps() -> usize {
    25
}
fn default_min_safety_factor() -> f64 {
    2.0
}
fn default_friction_uncertainty_pct() -> f64 {
    15.0
}

/// Complete physical configuration for nonlinear chuck/collet clamping-force analysis.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ClampingSystemConfig {
    /// Axial draw-tube actuation force `F_ax` in Newtons.
    #[serde(default = "default_draw_force_n")]
    pub axial_draw_force_n: f64,
    /// Clamping cone half-angle `alpha` in degrees (e.g. `15.0` deg Hainbuch standard).
    #[serde(default = "default_cone_half_angle_deg")]
    pub cone_half_angle_deg: f64,
    /// Sliding friction coefficient `mu_cone` on the tapered clamping cone.
    #[serde(default = "default_cone_friction_mu")]
    pub cone_friction_mu: f64,
    /// Radial endstop / guide sliding friction coefficient `mu_guide`.
    #[serde(default = "default_guide_friction_mu")]
    pub guide_friction_mu: f64,
    /// Axial force consumed by collet vulcanized elastomer / return springs in Newtons.
    #[serde(default = "default_collet_return_force_n")]
    pub collet_return_force_n: f64,
    /// Combined chuck body + collet radial stiffness `k_chuck` in N/mm (used for thermal shift).
    #[serde(default = "default_chuck_radial_stiffness_n_mm")]
    pub chuck_radial_stiffness_n_mm: f64,
    /// Number of clamping segments / jaws (typically 3 or 6).
    #[serde(default = "default_segment_count")]
    pub segment_count: u32,
    /// Mass of ONE clamping segment / jaw in kg.
    #[serde(default = "default_segment_mass_kg")]
    pub segment_mass_kg: f64,
    /// Radial distance from spindle axis to segment center of gravity `r_cg` in mm.
    #[serde(default = "default_segment_cg_radius_mm")]
    pub segment_cg_radius_mm: f64,
    /// Clamped workpiece outer diameter `D_od` in mm.
    #[serde(default = "default_workpiece_od_mm")]
    pub workpiece_od_mm: f64,
    /// Optional workpiece inner bore diameter `D_id` in mm (`0.0` = solid bar; `0 < D_id < D_od` = hollow tube).
    #[serde(default)]
    pub workpiece_id_mm: f64,
    /// Axial clamping engagement length `L_c` in mm.
    #[serde(default = "default_clamping_length_mm")]
    pub clamping_length_mm: f64,
    /// Workpiece material (drives Lamé elasticity, crush yield limit, and thermal expansion).
    #[serde(default = "default_workpiece_material")]
    pub workpiece_material: MaterialKind,
    /// Chuck / collet body material (drives differential thermal expansion vs workpiece).
    #[serde(default = "default_chuck_material")]
    pub chuck_material: MaterialKind,
    /// Friction coefficient `mu_wp` at the collet-to-workpiece clamping interface.
    #[serde(default = "default_workpiece_friction_mu")]
    pub workpiece_friction_mu: f64,
    /// Peak machining cutting torque `M_cut` in Nm.
    #[serde(default = "default_cutting_torque_nm")]
    pub cutting_torque_nm: f64,
    /// Peak axial cutting thrust / pull-out load `F_ax_cut` in N.
    #[serde(default = "default_axial_cutting_force_n")]
    pub axial_cutting_force_n: f64,
    /// Operating temperature rise `delta_T` in K / degC above room clamping temperature.
    #[serde(default)]
    pub delta_temp_c: f64,
    /// Target operating spindle speed in RPM.
    #[serde(default = "default_operating_rpm")]
    pub operating_rpm: f64,
    /// Maximum spindle speed swept in the clamping speed curve in RPM.
    #[serde(default = "default_max_rpm")]
    pub max_rpm: f64,
    /// Number of sample points along `[0, max_rpm]` (clamped `5..=121`).
    #[serde(default = "default_speed_steps")]
    pub speed_steps: usize,
    /// Minimum required grip safety factor (ISO 16156 / DIN 6386 typically `2.0`).
    #[serde(default = "default_min_safety_factor")]
    pub min_safety_factor: f64,
    /// Optional manufacturer nameplate maximum permissible chuck speed in RPM.
    /// Operating above this limit ALWAYS rejects release approval regardless of grip reserve.
    #[serde(default)]
    pub manufacturer_max_rpm: Option<f64>,
    /// Optional manufacturer maximum permissible radial clamping force in Newtons (`F_r_max`).
    /// Both nominal 0-RPM static radial force and the low-friction upper-force envelope
    /// (`-friction_uncertainty_pct` on cone & guide friction) are verified against this ceiling.
    #[serde(default)]
    pub max_clamping_force_n: Option<f64>,
    /// Relative uncertainty (+/- %) propagated across workpiece (`mu_wp`), cone (`mu_cone`),
    /// and guide (`mu_guide`) friction coefficients (default `15%`).
    #[serde(default = "default_friction_uncertainty_pct")]
    pub friction_uncertainty_pct: f64,
    /// Optional relative uncertainty (+/- %) on axial drawbar actuation force `axial_draw_force_n`
    /// (e.g. hydraulic pressure droop/surge +/- 5%; `None` = 0%).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub drawbar_force_uncertainty_pct: Option<f64>,
    /// Optional symmetric temperature uncertainty (+/- K or degC) around `delta_temp_c`
    /// defining the thermal operating envelope together with room-temperature clamping (`0 K`).
    /// (`None` = 0 K extra uncertainty beyond `[min(0, delta_temp_c), max(0, delta_temp_c)]`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub temp_uncertainty_c: Option<f64>,
    /// Optional additional chuck/drawbar radial thermal preload sensitivity in `N/K` (`N/degC`),
    /// added linearly to the Lamé differential workpiece/chuck thermal expansion shift
    /// (`None` = 0 N/K, pure Lamé differential expansion only).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub thermal_preload_sensitivity_n_per_c: Option<f64>,
    /// Optional relative upper spindle speed tolerance / overshoot (+/- %) on `operating_rpm`
    /// evaluated in the deterministic worst-case centrifugal lower-grip corner (`None` = 0%).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rpm_uncertainty_pct: Option<f64>,
}

impl Default for ClampingSystemConfig {
    fn default() -> Self {
        Self {
            axial_draw_force_n: default_draw_force_n(),
            cone_half_angle_deg: default_cone_half_angle_deg(),
            cone_friction_mu: default_cone_friction_mu(),
            guide_friction_mu: default_guide_friction_mu(),
            collet_return_force_n: default_collet_return_force_n(),
            chuck_radial_stiffness_n_mm: default_chuck_radial_stiffness_n_mm(),
            segment_count: default_segment_count(),
            segment_mass_kg: default_segment_mass_kg(),
            segment_cg_radius_mm: default_segment_cg_radius_mm(),
            workpiece_od_mm: default_workpiece_od_mm(),
            workpiece_id_mm: 0.0,
            clamping_length_mm: default_clamping_length_mm(),
            workpiece_material: default_workpiece_material(),
            chuck_material: default_chuck_material(),
            workpiece_friction_mu: default_workpiece_friction_mu(),
            cutting_torque_nm: default_cutting_torque_nm(),
            axial_cutting_force_n: default_axial_cutting_force_n(),
            delta_temp_c: 0.0,
            operating_rpm: default_operating_rpm(),
            max_rpm: default_max_rpm(),
            speed_steps: default_speed_steps(),
            min_safety_factor: default_min_safety_factor(),
            manufacturer_max_rpm: None,
            max_clamping_force_n: None,
            friction_uncertainty_pct: default_friction_uncertainty_pct(),
            drawbar_force_uncertainty_pct: None,
            temp_uncertainty_c: None,
            thermal_preload_sensitivity_n_per_c: None,
            rpm_uncertainty_pct: None,
        }
    }
}

/// Exact physical parameter corner realizing a deterministic simultaneous worst-case clamping bound.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct ClampingWorstCaseCorner {
    /// Human-readable label summarizing the active worst-case perturbation signs.
    pub label: String,
    pub workpiece_friction_mu: f64,
    pub cone_friction_mu: f64,
    pub guide_friction_mu: f64,
    pub axial_draw_force_n: f64,
    pub delta_temp_c: f64,
    pub rpm: f64,
    pub wedge_amplification_ratio: f64,
    pub thermal_radial_shift_n: f64,
    pub centrifugal_loss_n: f64,
    pub effective_radial_force_n: f64,
}

fn default_clamping_verdict_not_verified() -> ClampingVerdict {
    ClampingVerdict::NotVerified
}

/// One RPM operating point on the nonlinear clamping force curve.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ClampingSpeedPoint {
    pub rpm: f64,
    pub omega_rad_s: f64,
    pub centrifugal_loss_n: f64,
    pub effective_radial_force_n: f64,
    pub contact_pressure_mpa: f64,
    pub transmittable_torque_nm: f64,
    pub transmittable_axial_force_n: f64,
    pub workpiece_outer_collapse_um: f64,
    pub workpiece_bore_collapse_um: f64,
    /// Radial elastic expansion of the chuck body under radial clamping load (`F_r / k_chuck`) in `µm`.
    #[serde(default)]
    pub chuck_radial_expansion_um: f64,
    pub workpiece_max_hoop_stress_mpa: f64,
    pub workpiece_von_mises_mpa: f64,
    pub grip_safety_factor: f64,
    /// Statistical GUM-RSS lower-bound grip safety factor (quadrature combination of individual
    /// sensitivities; NOT a guaranteed simultaneous worst-case corner bound!).
    #[serde(default)]
    pub conservative_grip_safety_factor: f64,
    /// Deterministic simultaneous worst-case effective radial force at this speed corner in N.
    #[serde(default)]
    pub worst_case_effective_radial_force_n: f64,
    /// Deterministic simultaneous worst-case grip safety factor at this speed corner
    /// (`+u` cone & guide friction, `-u` workpiece friction, lower drawbar force, worst thermal loss).
    #[serde(default)]
    pub worst_case_grip_safety_factor: f64,
    pub crush_safety_factor: f64,
    /// Deterministic simultaneous upper-force crush safety factor at this speed
    /// (`-u` cone & guide friction, upper drawbar force, worst thermal gain).
    #[serde(default)]
    pub worst_case_crush_safety_factor: f64,
    pub safe: bool,
}

/// Explicit 3-state verification verdict for clamping analysis.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum ClampingVerdict {
    Pass,
    Fail,
    NotVerified,
}

/// Validated clamping operating speed window considering grip loss, workpiece crush/buckling,
/// friction uncertainty, and manufacturer nameplate speed limits.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ClampingOperatingEnvelope {
    /// Minimum permissible RPM (`Some(0.0)` when stationary 0-RPM clamping is safe; `None` if 0-RPM crush/buckling fails).
    pub min_safe_rpm: Option<f64>,
    /// Maximum permissible RPM bounded jointly by grip limit, friction uncertainty, and manufacturer nameplate.
    pub max_safe_envelope_rpm: Option<f64>,
    /// `true` iff a non-empty permissible speed window `[min_safe_rpm, max_safe_envelope_rpm]` exists.
    pub has_valid_window: bool,
    /// `true` if `operating_rpm` exceeds `manufacturer_max_rpm`.
    pub manufacturer_limit_exceeded: bool,
    /// Dominant physical or nameplate limit governing the upper/lower boundary.
    pub limiting_factor: String,
    /// Mandatory engineering disclaimer (analytical software check never replaces manufacturer rating).
    pub disclaimer_de: String,
}

/// Complete nonlinear clamping force & speed-curve engineering report, explicitly separating:
/// - **Statistical GUM-RSS** uncertainty (`gum_rss_*` and `operating_point.conservative_grip_safety_factor`),
///   which combines sensitivities in quadrature and is NOT a guaranteed simultaneous worst-case bound;
/// - **Deterministic Simultaneous Worst-Case** corner bounds (`worst_case_*`), which evaluate all
///   simultaneously unfavorable combinations of workpiece/cone/guide friction, rotational speed,
///   drawbar actuation force, and thermal preload/expansion and strictly govern release approval.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ClampingAnalysisReport {
    pub verdict: ClampingVerdict,
    pub passed: bool,
    pub wedge_amplification_ratio: f64,
    pub ideal_wedge_ratio: f64,
    pub wedge_efficiency_pct: f64,
    pub is_self_locking: bool,
    pub static_radial_force_n: f64,
    /// Upper-envelope 0-RPM static wedge radial force under low cone/guide friction (`-u_f`)
    /// and upper drawbar actuation force (`+u_draw`) in N.
    #[serde(default)]
    pub static_radial_force_upper_n: f64,
    /// Stationary 0-RPM crush/buckling safety factor evaluated at `worst_case_static_radial_force_n`.
    #[serde(default)]
    pub static_crush_safety_factor: f64,
    /// Workpiece radial outer-wall stiffness `k_wp = 1 / C_wp` from Lamé elasticity in `N/mm`.
    #[serde(default)]
    pub workpiece_radial_stiffness_n_mm: f64,
    /// Coupled chuck + workpiece series radial stiffness `k_eff = (k_chuck * k_wp) / (k_chuck + k_wp)` in `N/mm`.
    #[serde(default)]
    pub series_radial_stiffness_n_mm: f64,
    pub thermal_radial_shift_n: f64,
    pub thermal_radial_interference_um: f64,
    pub operating_point: ClampingSpeedPoint,
    pub required_radial_force_n: f64,
    pub resultant_cutting_friction_demand_n: f64,
    /// Analytical nominal centrifugal grip-loss speed limit ONLY (does NOT include uncertainty or manufacturer rating).
    #[serde(alias = "max_safe_rpm")]
    pub estimated_grip_limit_rpm: f64,
    /// Optional manufacturer chuck nameplate maximum speed limit in RPM.
    #[serde(default)]
    pub manufacturer_max_rpm: Option<f64>,
    /// Joint operating window incorporating deterministic simultaneous worst-case grip, stationary
    /// worst-case workpiece Lamé yield/buckling, force limit, and nameplate rating.
    pub operating_envelope: ClampingOperatingEnvelope,
    pub zero_force_rpm: f64,
    pub clamping_force_loss_at_op_pct: f64,
    // --- Statistical GUM-RSS Uncertainty Summary (informational; NOT a deterministic worst-case bound!) ---
    /// Statistical GUM-RSS grip safety factor at `operating_rpm` (mirrors `operating_point.conservative_grip_safety_factor`).
    #[serde(default)]
    pub gum_rss_grip_safety_factor: f64,
    /// Statistical GUM-RSS 0-RPM upper radial clamping force (sensitivities combined in quadrature) in N.
    #[serde(default)]
    pub gum_rss_static_radial_force_upper_n: f64,
    /// Statistical GUM-RSS 0-RPM crush/buckling safety factor at `gum_rss_static_radial_force_upper_n`.
    #[serde(default)]
    pub gum_rss_crush_safety_factor: f64,
    /// Statistical GUM-RSS analytical upper speed limit in RPM (`None` if infeasible at 0 RPM).
    #[serde(default)]
    pub gum_rss_max_safe_rpm: Option<f64>,
    /// `true` iff the statistical GUM-RSS grip check passes (`gum_rss_grip_safety_factor >= min_safety_factor`).
    #[serde(default)]
    pub gum_rss_grip_passed: bool,
    /// `true` iff the statistical GUM-RSS 0-RPM crush & force-limit check passes.
    #[serde(default)]
    pub gum_rss_crush_passed: bool,
    /// Informational statistical GUM-RSS verdict ONLY (never overrides deterministic `worst_case_passed`).
    #[serde(default = "default_clamping_verdict_not_verified")]
    pub gum_rss_verdict: ClampingVerdict,
    // --- Deterministic Simultaneous Worst-Case Corner Bounds (Authoritative Release Gate!) ---
    /// Deterministic simultaneous worst-case grip safety factor (`+u` cone/guide, `-u` workpiece,
    /// lower actuation force, worst thermal loss, upper operating speed).
    #[serde(default)]
    pub worst_case_grip_safety_factor: f64,
    /// Minimum effective radial clamping force at the simultaneous lower-grip corner in N.
    #[serde(default)]
    pub worst_case_min_radial_force_n: f64,
    /// Required radial clamping force at minimum workpiece friction `mu_wp * (1 - u_f)` in N.
    #[serde(default)]
    pub worst_case_required_radial_force_n: f64,
    /// Exact analytical maximum nominal RPM guaranteeing `worst_case_grip_safety_factor >= min_safety_factor`
    /// (`None` if the simultaneous lower-grip corner already fails at 0 RPM).
    #[serde(default)]
    pub worst_case_max_safe_rpm: Option<f64>,
    /// `true` iff the simultaneous lower-grip corner meets `min_safety_factor` with positive radial force.
    #[serde(default)]
    pub worst_case_grip_passed: bool,
    /// Exact parameter corner realizing the deterministic lower-grip worst case.
    #[serde(default)]
    pub worst_case_grip_corner: ClampingWorstCaseCorner,
    /// Maximum 0-RPM static radial clamping force at the simultaneous upper-crush corner
    /// (`-u` cone/guide, upper actuation force, worst thermal expansion gain) in N.
    #[serde(default)]
    pub worst_case_static_radial_force_n: f64,
    /// Deterministic simultaneous worst-case 0-RPM crush/buckling safety factor.
    #[serde(default)]
    pub worst_case_crush_safety_factor: f64,
    /// `true` iff `worst_case_static_radial_force_n <= max_clamping_force_n` (or no ceiling configured).
    #[serde(default)]
    pub worst_case_force_limit_passed: bool,
    /// `true` iff `worst_case_static_radial_force_n` stays within Lamé yield & elastic ring buckling limits (`>= 1.25`).
    #[serde(default)]
    pub worst_case_crush_passed: bool,
    /// Exact parameter corner realizing the deterministic upper-crush / force-limit worst case.
    #[serde(default)]
    pub worst_case_crush_corner: ClampingWorstCaseCorner,
    /// Combined authoritative deterministic simultaneous worst-case gate (`true` only when lower-grip,
    /// upper-crush, force-limit, positive static grip, and manufacturer speed limits ALL pass).
    #[serde(default)]
    pub worst_case_passed: bool,
    /// Diagnostic flag: `true` when statistical GUM-RSS would have returned `Pass` even though
    /// deterministic simultaneous worst-case safety FAILS (`verdict` MUST be `Fail`!).
    #[serde(default)]
    pub rss_pass_but_worst_case_fail: bool,
    pub speed_curve: Vec<ClampingSpeedPoint>,
    pub warnings: Vec<String>,
    pub summary_de: String,
}

/// Infers realistic initial clamping parameters from the active CAD part's B-Rep bounding box and material.
pub fn infer_clamping_config_from_part(
    doc: &PartDocument,
    build: &RebuildOutput,
) -> ClampingSystemConfig {
    let mut cfg = ClampingSystemConfig {
        chuck_material: doc.material,
        ..ClampingSystemConfig::default()
    };
    let mp = &build.mass_props;
    let dx = (mp.bbox_max[0] - mp.bbox_min[0]).abs();
    let dy = (mp.bbox_max[1] - mp.bbox_min[1]).abs();
    let dz = (mp.bbox_max[2] - mp.bbox_min[2]).abs();
    let outer_d = dx.max(dz);
    if outer_d.is_finite() && outer_d >= 20.0 {
        cfg.segment_cg_radius_mm = (outer_d * 0.34).clamp(15.0, 220.0);
        cfg.workpiece_od_mm = (outer_d * 0.42).clamp(10.0, 200.0);
    }
    if dy.is_finite() && dy >= 10.0 {
        cfg.clamping_length_mm = (dy * 0.45).clamp(12.0, 120.0);
    }
    // Estimate per-segment mass as ~12% of total part mass divided over 3 segments (clamped sensibly)
    let mass_kg = (mp.volume_mm3 * doc.material.density_g_cm3() * 1.0e-6).max(0.0);
    if mass_kg.is_finite() && mass_kg > 0.05 {
        cfg.segment_mass_kg = (mass_kg * 0.08).clamp(0.05, 8.0);
    }
    cfg
}

/// Strictly validates clamping inputs and computes the full nonlinear clamping force curve,
/// thick-wall Lamé workpiece deformation, thermal interference shift, and safe RPM envelope.
pub fn analyze_clamping_system(
    cfg: &ClampingSystemConfig,
) -> Result<ClampingAnalysisReport, String> {
    if !cfg.axial_draw_force_n.is_finite() || cfg.axial_draw_force_n <= 0.0 {
        return Err(
            "Ungültige Betätigungskraft: axial_draw_force_n muss endlich und > 0 N sein.".into(),
        );
    }
    if !cfg.cone_half_angle_deg.is_finite()
        || cfg.cone_half_angle_deg < 1.0
        || cfg.cone_half_angle_deg > 45.0
    {
        return Err(
            "Ungültiger Keilwinkel: cone_half_angle_deg muss im Bereich 1.0°..=45.0° liegen."
                .into(),
        );
    }
    if !cfg.cone_friction_mu.is_finite()
        || cfg.cone_friction_mu < 0.0
        || cfg.cone_friction_mu >= 1.5
    {
        return Err("Ungültiger Kegel-Reibwert: cone_friction_mu muss in [0, 1.5) liegen.".into());
    }
    if !cfg.guide_friction_mu.is_finite()
        || cfg.guide_friction_mu < 0.0
        || cfg.guide_friction_mu >= 1.5
    {
        return Err(
            "Ungültiger Führungs-Reibwert: guide_friction_mu muss in [0, 1.5) liegen.".into(),
        );
    }
    if !cfg.collet_return_force_n.is_finite() || cfg.collet_return_force_n < 0.0 {
        return Err("Ungültige Rückstellkraft: collet_return_force_n muss >= 0 N sein.".into());
    }
    if !cfg.chuck_radial_stiffness_n_mm.is_finite() || cfg.chuck_radial_stiffness_n_mm <= 0.0 {
        return Err(
            "Ungültige Futter-Radialsteifigkeit: chuck_radial_stiffness_n_mm muss > 0 N/mm sein."
                .into(),
        );
    }
    if cfg.segment_count == 0 {
        return Err("segment_count muss >= 1 sein.".into());
    }
    if !cfg.segment_mass_kg.is_finite() || cfg.segment_mass_kg < 0.0 {
        return Err("segment_mass_kg muss endlich und >= 0 kg sein.".into());
    }
    if !cfg.segment_cg_radius_mm.is_finite() || cfg.segment_cg_radius_mm < 0.0 {
        return Err("segment_cg_radius_mm muss endlich und >= 0 mm sein.".into());
    }
    if !cfg.workpiece_od_mm.is_finite() || cfg.workpiece_od_mm <= 0.5 {
        return Err("workpiece_od_mm muss endlich und > 0.5 mm sein.".into());
    }
    if !cfg.workpiece_id_mm.is_finite()
        || cfg.workpiece_id_mm < 0.0
        || cfg.workpiece_id_mm >= cfg.workpiece_od_mm - 0.1
    {
        return Err(
            "workpiece_id_mm muss in [0, workpiece_od_mm - 0.1) liegen (Wandstärke >= 0.05 mm)."
                .into(),
        );
    }
    if !cfg.clamping_length_mm.is_finite() || cfg.clamping_length_mm <= 0.5 {
        return Err("clamping_length_mm muss endlich und > 0.5 mm sein.".into());
    }
    if !cfg.workpiece_friction_mu.is_finite() || cfg.workpiece_friction_mu <= 0.0 {
        return Err("workpiece_friction_mu muss endlich und > 0 sein.".into());
    }
    if !cfg.cutting_torque_nm.is_finite() || cfg.cutting_torque_nm < 0.0 {
        return Err("cutting_torque_nm muss endlich und >= 0 Nm sein.".into());
    }
    if !cfg.axial_cutting_force_n.is_finite() || cfg.axial_cutting_force_n < 0.0 {
        return Err("axial_cutting_force_n muss endlich und >= 0 N sein.".into());
    }
    if !cfg.delta_temp_c.is_finite() || cfg.delta_temp_c.abs() > 400.0 {
        return Err("delta_temp_c muss endlich und in [-400, +400] K liegen.".into());
    }
    if !cfg.operating_rpm.is_finite() || cfg.operating_rpm < 0.0 {
        return Err("operating_rpm muss endlich und >= 0 sein.".into());
    }
    if !cfg.max_rpm.is_finite() || cfg.max_rpm <= 0.0 {
        return Err("max_rpm muss endlich und > 0 sein.".into());
    }
    if !cfg.min_safety_factor.is_finite() || cfg.min_safety_factor <= 0.0 {
        return Err("min_safety_factor muss endlich und > 0 sein.".into());
    }
    if let Some(mfg_rpm) = cfg.manufacturer_max_rpm {
        if !mfg_rpm.is_finite() || mfg_rpm <= 0.0 {
            return Err("manufacturer_max_rpm muss endlich und > 0 rpm sein.".into());
        }
    }
    if let Some(fmax) = cfg.max_clamping_force_n {
        if !fmax.is_finite() || fmax <= 0.0 {
            return Err("max_clamping_force_n muss endlich und > 0 N sein.".into());
        }
    }
    if !cfg.friction_uncertainty_pct.is_finite()
        || cfg.friction_uncertainty_pct < 0.0
        || cfg.friction_uncertainty_pct >= 80.0
    {
        return Err("friction_uncertainty_pct muss im Bereich [0, 80)% liegen.".into());
    }
    if let Some(u_draw) = cfg.drawbar_force_uncertainty_pct {
        if !u_draw.is_finite() || !(0.0..=50.0).contains(&u_draw) {
            return Err("drawbar_force_uncertainty_pct muss im Bereich [0, 50]% liegen.".into());
        }
    }
    if let Some(u_temp) = cfg.temp_uncertainty_c {
        if !u_temp.is_finite() || !(0.0..=200.0).contains(&u_temp) {
            return Err("temp_uncertainty_c muss im Bereich [0, 200] K liegen.".into());
        }
    }
    if let Some(k_th_pre) = cfg.thermal_preload_sensitivity_n_per_c {
        if !k_th_pre.is_finite() {
            return Err("thermal_preload_sensitivity_n_per_c muss endlich sein.".into());
        }
    }
    if let Some(u_rpm) = cfg.rpm_uncertainty_pct {
        if !u_rpm.is_finite() || !(0.0..=25.0).contains(&u_rpm) {
            return Err("rpm_uncertainty_pct muss im Bereich [0, 25]% liegen.".into());
        }
    }

    let mut warnings = Vec::new();

    // 1. Wedge amplification with cone & radial endstop friction
    let alpha_rad = cfg.cone_half_angle_deg.to_radians();
    let rho_cone = cfg.cone_friction_mu.atan();
    let is_self_locking = alpha_rad <= rho_cone;
    if is_self_locking {
        warnings.push(format!(
            "Selbsthemmender Kegel (alpha={:.2}° <= rho={:.2}°): Loesekraft am Zugrohr erforderlich.",
            cfg.cone_half_angle_deg,
            rho_cone.to_degrees()
        ));
    }

    let compute_wedge_ratio = |mu_cone: f64, mu_guide: f64| -> f64 {
        let rho = mu_cone.max(0.0).atan();
        let denom = (alpha_rad + rho).tan();
        if denom > 1e-9 {
            ((1.0 / denom) - mu_guide.max(0.0)).max(0.0)
        } else {
            0.0
        }
    };

    let ideal_wedge_ratio = 1.0 / alpha_rad.tan();
    let wedge_amplification_ratio =
        compute_wedge_ratio(cfg.cone_friction_mu, cfg.guide_friction_mu);
    let wedge_efficiency_pct = if ideal_wedge_ratio > 1e-9 {
        (wedge_amplification_ratio / ideal_wedge_ratio * 100.0).clamp(0.0, 100.0)
    } else {
        0.0
    };
    if wedge_amplification_ratio <= 1e-6 {
        warnings.push(
            "Keil-Reibungsverluste uebersteigen die Keiluebersetzung — keine effektive Radialspannkraft."
                .into(),
        );
    }

    let effective_axial_n = (cfg.axial_draw_force_n - cfg.collet_return_force_n).max(0.0);
    if cfg.collet_return_force_n >= cfg.axial_draw_force_n {
        warnings.push(
            "Rueckstellkraft >= Betaetigungskraft: Spannzange schliesst nicht vollstaendig.".into(),
        );
    }
    let static_radial_force_n = effective_axial_n * wedge_amplification_ratio;

    // 2. Lamé thick-walled cylinder radial compliance (for both thermal shift & stress/collapse)
    let b = cfg.workpiece_od_mm * 0.5; // outer radius [mm]
    let a = cfg.workpiece_id_mm * 0.5; // inner radius [mm] (0.0 for solid bar)
    let e_wp = cfg.workpiece_material.youngs_modulus_mpa();
    let nu_wp = cfg.workpiece_material.poissons_ratio();
    let yield_wp = cfg.workpiece_material.yield_strength_mpa();
    let contact_area_mm2 = 2.0 * PI * b * cfg.clamping_length_mm;
    let b2 = b * b;
    let a2 = a * a;
    let lame_outer_factor = ((b2 + a2) / (b2 - a2) - nu_wp).max(1e-6);

    // Radial outer-wall compliance C_wp = |u_r(b)| / F_r [mm / N]
    // p_o = F_r / (2*pi*b*L), |u_r(b)| = (p_o * b / E) * lame_outer_factor = F_r * lame_outer_factor / (2*pi*L*E)
    let c_wp_mm_per_n = lame_outer_factor / (2.0 * PI * cfg.clamping_length_mm * e_wp);
    let c_chuck_mm_per_n = 1.0 / cfg.chuck_radial_stiffness_n_mm;
    let workpiece_radial_stiffness_n_mm = 1.0 / c_wp_mm_per_n.max(1e-12);
    let series_radial_stiffness_n_mm = 1.0 / (c_wp_mm_per_n + c_chuck_mm_per_n).max(1e-12);

    // 3. Differential thermal expansion shift + optional linear preload sensitivity
    let alpha_wp = cfg.workpiece_material.thermal_expansion_per_k();
    let alpha_chuck = cfg.chuck_material.thermal_expansion_per_k();
    let delta_r_th_mm = (alpha_wp - alpha_chuck) * b * cfg.delta_temp_c;
    let thermal_radial_interference_um = delta_r_th_mm * 1_000.0;
    let k_th_lame_n_per_c = ((alpha_wp - alpha_chuck) * b) / (c_wp_mm_per_n + c_chuck_mm_per_n);
    let k_th_preload_n_per_c = cfg.thermal_preload_sensitivity_n_per_c.unwrap_or(0.0);
    let k_th_total_n_per_c = k_th_lame_n_per_c + k_th_preload_n_per_c;
    let thermal_radial_shift_n = k_th_total_n_per_c * cfg.delta_temp_c;
    if thermal_radial_shift_n < -0.10 * static_radial_force_n.max(1.0) {
        warnings.push(format!(
            "Thermischer Spannkraftverlust von {:.0} N bei dT={:+.1} K ({} in {}).",
            -thermal_radial_shift_n,
            cfg.delta_temp_c,
            cfg.workpiece_material.name(),
            cfg.chuck_material.name()
        ));
    }

    // 4. Cutting demand, statistical GUM-RSS sensitivities, AND deterministic simultaneous
    //    worst-case corner bounds across (mu_wp, mu_cone, mu_guide, F_ax, delta_T, rpm).
    let radius_m = b * 1.0e-3;
    let tangential_cutting_n = if radius_m > 1e-9 {
        cfg.cutting_torque_nm / radius_m
    } else {
        0.0
    };
    let resultant_cutting_friction_demand_n = (tangential_cutting_n * tangential_cutting_n
        + cfg.axial_cutting_force_n * cfg.axial_cutting_force_n)
        .sqrt();
    let unc_frac = (cfg.friction_uncertainty_pct / 100.0).clamp(0.0, 0.8);
    let unc_draw = (cfg.drawbar_force_uncertainty_pct.unwrap_or(0.0) / 100.0).clamp(0.0, 0.5);
    let unc_temp_c = cfg.temp_uncertainty_c.unwrap_or(0.0).max(0.0);
    let unc_rpm = (cfg.rpm_uncertainty_pct.unwrap_or(0.0) / 100.0).clamp(0.0, 0.25);

    let mu_unc_lo = (1.0 - unc_frac).max(0.2);
    let mu_unc_hi = 1.0 + unc_frac;
    let mu_wp_min = cfg.workpiece_friction_mu * mu_unc_lo;
    let mu_cone_min = cfg.cone_friction_mu * mu_unc_lo;
    let mu_cone_max = cfg.cone_friction_mu * mu_unc_hi;
    let mu_guide_min = cfg.guide_friction_mu * mu_unc_lo;
    let mu_guide_max = cfg.guide_friction_mu * mu_unc_hi;

    let f_ax_min_n = cfg.axial_draw_force_n * (1.0 - unc_draw);
    let f_ax_max_n = cfg.axial_draw_force_n * (1.0 + unc_draw);
    let effective_axial_min_n = (f_ax_min_n - cfg.collet_return_force_n).max(0.0);
    let effective_axial_max_n = (f_ax_max_n - cfg.collet_return_force_n).max(0.0);

    // Thermal envelope always spans room-temperature standstill clamping (0 K) AND
    // [delta_temp_c - unc_temp_c, delta_temp_c + unc_temp_c].
    let temp_env_min_c = (cfg.delta_temp_c - unc_temp_c).min(0.0);
    let temp_env_max_c = (cfg.delta_temp_c + unc_temp_c).max(0.0);
    let th_shift_at_tmin_n = k_th_total_n_per_c * temp_env_min_c;
    let th_shift_at_tmax_n = k_th_total_n_per_c * temp_env_max_c;
    let (grip_worst_temp_c, thermal_shift_grip_worst_n) =
        if th_shift_at_tmin_n <= th_shift_at_tmax_n {
            (temp_env_min_c, th_shift_at_tmin_n)
        } else {
            (temp_env_max_c, th_shift_at_tmax_n)
        };
    let (crush_worst_temp_c, thermal_shift_crush_worst_n) =
        if th_shift_at_tmax_n >= th_shift_at_tmin_n {
            (temp_env_max_c, th_shift_at_tmax_n)
        } else {
            (temp_env_min_c, th_shift_at_tmin_n)
        };

    let base_radial_n = (static_radial_force_n + thermal_radial_shift_n).max(0.0);

    // Simultaneous upper-force / crush corner (-u_f cone & guide, +u_draw actuation, worst thermal gain, 0 RPM)
    let wedge_ratio_upper = compute_wedge_ratio(mu_cone_min, mu_guide_min);
    let static_radial_force_upper_n = effective_axial_max_n * wedge_ratio_upper;
    let worst_case_static_radial_force_n =
        (static_radial_force_upper_n + thermal_shift_crush_worst_n).max(0.0);

    // Simultaneous lower-grip corner (+u_f cone & guide, -u_f workpiece, -u_draw actuation, worst thermal loss)
    let wedge_ratio_wc_low = compute_wedge_ratio(mu_cone_max, mu_guide_max);
    let base_radial_wc_min_n =
        (effective_axial_min_n * wedge_ratio_wc_low + thermal_shift_grip_worst_n).max(0.0);

    // Individual 1-at-a-time sensitivities for Statistical GUM-RSS (lower-grip AND upper-crush)
    let wedge_ratio_hi_cone = compute_wedge_ratio(mu_cone_max, cfg.guide_friction_mu);
    let wedge_ratio_hi_guide = compute_wedge_ratio(cfg.cone_friction_mu, mu_guide_max);
    let wedge_ratio_lo_cone = compute_wedge_ratio(mu_cone_min, cfg.guide_friction_mu);
    let wedge_ratio_lo_guide = compute_wedge_ratio(cfg.cone_friction_mu, mu_guide_min);

    let base_radial_hi_cone_n =
        (effective_axial_n * wedge_ratio_hi_cone + thermal_radial_shift_n).max(0.0);
    let base_radial_hi_guide_n =
        (effective_axial_n * wedge_ratio_hi_guide + thermal_radial_shift_n).max(0.0);
    let base_radial_lo_draw_n =
        (effective_axial_min_n * wedge_amplification_ratio + thermal_radial_shift_n).max(0.0);
    let base_radial_lo_temp_n = (static_radial_force_n + thermal_shift_grip_worst_n).max(0.0);

    let delta_f_cone_n = (base_radial_n - base_radial_hi_cone_n).max(0.0);
    let delta_f_guide_n = (base_radial_n - base_radial_hi_guide_n).max(0.0);
    let delta_f_draw_lo_n = (base_radial_n - base_radial_lo_draw_n).max(0.0);
    let delta_f_temp_lo_n = (base_radial_n - base_radial_lo_temp_n).max(0.0);
    let delta_f_static_lo_rss_n = (delta_f_cone_n * delta_f_cone_n
        + delta_f_guide_n * delta_f_guide_n
        + delta_f_draw_lo_n * delta_f_draw_lo_n
        + delta_f_temp_lo_n * delta_f_temp_lo_n)
        .sqrt();

    let base_radial_lo_cone_n =
        (effective_axial_n * wedge_ratio_lo_cone + thermal_radial_shift_n).max(0.0);
    let base_radial_lo_guide_n =
        (effective_axial_n * wedge_ratio_lo_guide + thermal_radial_shift_n).max(0.0);
    let base_radial_hi_draw_n =
        (effective_axial_max_n * wedge_amplification_ratio + thermal_radial_shift_n).max(0.0);
    let base_radial_hi_temp_n = (static_radial_force_n + thermal_shift_crush_worst_n).max(0.0);

    let delta_f_up_cone_n = (base_radial_lo_cone_n - base_radial_n).max(0.0);
    let delta_f_up_guide_n = (base_radial_lo_guide_n - base_radial_n).max(0.0);
    let delta_f_up_draw_n = (base_radial_hi_draw_n - base_radial_n).max(0.0);
    let delta_f_up_temp_n = (base_radial_hi_temp_n - base_radial_n).max(0.0);
    let delta_f_static_up_rss_n = (delta_f_up_cone_n * delta_f_up_cone_n
        + delta_f_up_guide_n * delta_f_up_guide_n
        + delta_f_up_draw_n * delta_f_up_draw_n
        + delta_f_up_temp_n * delta_f_up_temp_n)
        .sqrt();
    let gum_rss_static_radial_force_upper_n = base_radial_n + delta_f_static_up_rss_n;

    let required_radial_force_n =
        cfg.min_safety_factor * resultant_cutting_friction_demand_n / cfg.workpiece_friction_mu;
    let worst_case_required_radial_force_n =
        cfg.min_safety_factor * resultant_cutting_friction_demand_n / mu_wp_min;
    // Closed-form inverse of Statistical GUM-RSS lower grip (at u_rpm == 0):
    //   F_r - sqrt((unc_frac * F_r)^2 + delta_f_static_lo_rss_n^2) >= required_radial_force_n
    let required_radial_force_gum_rss_n = if unc_frac > 0.0 || delta_f_static_lo_rss_n > 0.0 {
        let one_minus_d2 = (1.0 - unc_frac * unc_frac).max(1e-6);
        let r_nom = required_radial_force_n;
        let disc = (unc_frac * unc_frac * r_nom * r_nom
            + one_minus_d2 * delta_f_static_lo_rss_n * delta_f_static_lo_rss_n)
            .max(0.0);
        (r_nom + disc.sqrt()) / one_minus_d2
    } else {
        required_radial_force_n
    };

    // Optional thin-wall elastic ring buckling pressure check (Bresse/Timoshenko p_cr = E/(4*(1-nu^2))*(t/R_m)^3)
    let thin_wall_buckling_p_cr_mpa = if a > 1e-6 {
        let wall_t = b - a;
        let r_mean = 0.5 * (a + b);
        if wall_t / r_mean < 0.25 {
            Some((e_wp / (4.0 * (1.0 - nu_wp * nu_wp))) * (wall_t / r_mean).powi(3))
        } else {
            None
        }
    } else {
        None
    };

    // Maximum radial force permitted before hollow/solid workpiece hits yield OR elastic ring
    // buckling safety limit (S_crush = min(S_yield, S_buckling) >= 1.25).
    let lame_stress_per_mpa = if a > 1e-6 { 2.0 * b2 / (b2 - a2) } else { 1.0 };
    let max_allowable_radial_yield_n = (yield_wp / 1.25) * contact_area_mm2 / lame_stress_per_mpa;
    let max_allowable_radial_crush_n = match thin_wall_buckling_p_cr_mpa {
        Some(p_cr) => max_allowable_radial_yield_n.min((p_cr / 1.25) * contact_area_mm2),
        None => max_allowable_radial_yield_n,
    };

    let crush_sf_for_radial_force = |radial_n: f64| -> f64 {
        let p_mpa = radial_n.max(0.0) / contact_area_mm2;
        let vm_mpa = p_mpa * lame_stress_per_mpa;
        let sf_y = if vm_mpa > 1e-9 {
            yield_wp / vm_mpa
        } else {
            999.0
        };
        let sf_b = match thin_wall_buckling_p_cr_mpa {
            Some(p_cr) if p_mpa > 1e-9 => p_cr / p_mpa,
            _ => 999.0,
        };
        sf_y.min(sf_b)
    };

    // Stationary 0-RPM crush/buckling & manufacturer max_clamping_force_n fail-closed gates:
    // Clamping physically occurs at 0 rpm before spindle acceleration; centrifugal unloading
    // at operating speed can NEVER rescue a workpiece crushed/buckled at standstill!
    let static_crush_sf_nominal = crush_sf_for_radial_force(base_radial_n);
    let gum_rss_crush_safety_factor =
        crush_sf_for_radial_force(gum_rss_static_radial_force_upper_n);
    let worst_case_crush_safety_factor =
        crush_sf_for_radial_force(worst_case_static_radial_force_n);
    let static_crush_safety_factor = worst_case_crush_safety_factor;

    let nominal_static_crush_failed = base_radial_n > max_allowable_radial_crush_n;
    let gum_rss_crush_passed = gum_rss_static_radial_force_upper_n <= max_allowable_radial_crush_n
        && cfg
            .max_clamping_force_n
            .is_none_or(|fmax| gum_rss_static_radial_force_upper_n <= fmax + 1e-6);
    let worst_case_crush_passed = worst_case_static_radial_force_n <= max_allowable_radial_crush_n;
    let worst_case_force_limit_passed = cfg
        .max_clamping_force_n
        .is_none_or(|fmax| worst_case_static_radial_force_n <= fmax + 1e-6);

    let upper_env_static_crush_failed = !worst_case_crush_passed && !nominal_static_crush_failed;
    let static_crush_failed = nominal_static_crush_failed || !worst_case_crush_passed;
    let max_force_limit_exceeded = !worst_case_force_limit_passed;

    // Centrifugal coefficient K_cf such that F_cf(omega) = K_cf * omega^2
    let k_cf_n_s2 =
        (cfg.segment_count as f64) * cfg.segment_mass_kg * (cfg.segment_cg_radius_mm * 1.0e-3);
    let rpm_overshoot_factor = 1.0 + unc_rpm;
    let manufacturer_max_nominal_rpm = cfg
        .manufacturer_max_rpm
        .map(|lim| lim / rpm_overshoot_factor);

    let eval_gum_rss_grip_sf = |rpm: f64| -> f64 {
        let omega = 2.0 * PI * rpm / 60.0;
        let centrifugal_loss_n = k_cf_n_s2 * omega * omega;
        let effective_radial_force_n = (base_radial_n - centrifugal_loss_n).max(0.0);
        let transmittable_axial_force_n = cfg.workpiece_friction_mu * effective_radial_force_n;
        let omega_hi = omega * rpm_overshoot_factor;
        let delta_f_rpm_n = (k_cf_n_s2 * (omega_hi * omega_hi - omega * omega)).max(0.0);

        let df_t_wp = unc_frac * transmittable_axial_force_n;
        let df_t_cone = cfg.workpiece_friction_mu * delta_f_cone_n.min(effective_radial_force_n);
        let df_t_guide = cfg.workpiece_friction_mu * delta_f_guide_n.min(effective_radial_force_n);
        let df_t_draw = cfg.workpiece_friction_mu * delta_f_draw_lo_n.min(effective_radial_force_n);
        let df_t_temp = cfg.workpiece_friction_mu * delta_f_temp_lo_n.min(effective_radial_force_n);
        let df_t_rpm = cfg.workpiece_friction_mu * delta_f_rpm_n.min(effective_radial_force_n);
        let df_t_rss = (df_t_wp * df_t_wp
            + df_t_cone * df_t_cone
            + df_t_guide * df_t_guide
            + df_t_draw * df_t_draw
            + df_t_temp * df_t_temp
            + df_t_rpm * df_t_rpm)
            .sqrt();
        let conservative_transmittable_n = (transmittable_axial_force_n - df_t_rss).max(0.0);
        if resultant_cutting_friction_demand_n > 1e-9 {
            conservative_transmittable_n / resultant_cutting_friction_demand_n
        } else if effective_radial_force_n > delta_f_static_lo_rss_n.hypot(delta_f_rpm_n)
            && effective_radial_force_n > 0.0
        {
            999.0
        } else {
            0.0
        }
    };

    let eval_point = |rpm: f64| -> ClampingSpeedPoint {
        let omega = 2.0 * PI * rpm / 60.0;
        let centrifugal_loss_n = k_cf_n_s2 * omega * omega;
        let effective_radial_force_n = (base_radial_n - centrifugal_loss_n).max(0.0);
        let contact_pressure_mpa = effective_radial_force_n / contact_area_mm2;
        let transmittable_axial_force_n = cfg.workpiece_friction_mu * effective_radial_force_n;
        let transmittable_torque_nm = transmittable_axial_force_n * radius_m;

        // Exact Timoshenko Lamé radial collapse and stresses
        let outer_collapse_mm = (contact_pressure_mpa * b / e_wp) * lame_outer_factor;
        let bore_collapse_mm = if a > 1e-6 {
            (2.0 * contact_pressure_mpa * b2 * a) / (e_wp * (b2 - a2))
        } else {
            0.0
        };
        let max_hoop_stress_mpa = contact_pressure_mpa * lame_stress_per_mpa;
        let von_mises_mpa = max_hoop_stress_mpa;

        let grip_safety_factor = if resultant_cutting_friction_demand_n > 1e-9 {
            transmittable_axial_force_n / resultant_cutting_friction_demand_n
        } else if effective_radial_force_n > 0.0 {
            999.0
        } else {
            0.0
        };
        let conservative_grip_safety_factor = eval_gum_rss_grip_sf(rpm);

        // Deterministic simultaneous worst-case lower grip at rpm * (1 + u_rpm)
        let omega_wc = omega * rpm_overshoot_factor;
        let cf_loss_wc_n = k_cf_n_s2 * omega_wc * omega_wc;
        let worst_case_effective_radial_force_n = (base_radial_wc_min_n - cf_loss_wc_n).max(0.0);
        let worst_case_transmittable_n = mu_wp_min * worst_case_effective_radial_force_n;
        let worst_case_grip_safety_factor = if resultant_cutting_friction_demand_n > 1e-9 {
            worst_case_transmittable_n / resultant_cutting_friction_demand_n
        } else if worst_case_effective_radial_force_n > 0.0 {
            999.0
        } else {
            0.0
        };

        let crush_safety_factor = crush_sf_for_radial_force(effective_radial_force_n);
        let effective_radial_upper_n =
            (worst_case_static_radial_force_n - centrifugal_loss_n).max(0.0);
        let worst_case_crush_safety_factor = crush_sf_for_radial_force(effective_radial_upper_n);

        let within_mfg_limit = cfg
            .manufacturer_max_rpm
            .is_none_or(|lim| rpm * rpm_overshoot_factor <= lim + 1e-9);
        let safe = grip_safety_factor >= cfg.min_safety_factor
            && conservative_grip_safety_factor >= cfg.min_safety_factor
            && worst_case_grip_safety_factor >= cfg.min_safety_factor
            && worst_case_effective_radial_force_n > 0.0
            && crush_safety_factor >= 1.25
            && worst_case_crush_safety_factor >= 1.25
            && within_mfg_limit
            && !static_crush_failed
            && !max_force_limit_exceeded;

        ClampingSpeedPoint {
            rpm,
            omega_rad_s: omega,
            centrifugal_loss_n,
            effective_radial_force_n,
            contact_pressure_mpa,
            transmittable_torque_nm,
            transmittable_axial_force_n,
            workpiece_outer_collapse_um: outer_collapse_mm * 1_000.0,
            workpiece_bore_collapse_um: bore_collapse_mm * 1_000.0,
            chuck_radial_expansion_um: effective_radial_force_n * c_chuck_mm_per_n * 1_000.0,
            workpiece_max_hoop_stress_mpa: max_hoop_stress_mpa,
            workpiece_von_mises_mpa: von_mises_mpa,
            grip_safety_factor,
            conservative_grip_safety_factor,
            worst_case_effective_radial_force_n,
            worst_case_grip_safety_factor,
            crush_safety_factor,
            worst_case_crush_safety_factor,
            safe,
        }
    };

    // 5. Analytical centrifugal grip limits (Nominal, Statistical GUM-RSS, Deterministic Simultaneous Worst-Case),
    //    stationary 0-RPM crush/force-limit gate, and unified operating envelope.
    let grip_limit_opt = if base_radial_n < required_radial_force_n || base_radial_n <= 0.0 {
        None
    } else if k_cf_n_s2 <= 1e-12 {
        Some(cfg.max_rpm)
    } else {
        let omega_safe = ((base_radial_n - required_radial_force_n) / k_cf_n_s2)
            .max(0.0)
            .sqrt();
        Some((omega_safe * 60.0 / (2.0 * PI)).max(0.0))
    };

    let gum_rss_max_safe_rpm = if base_radial_n < required_radial_force_gum_rss_n
        || base_radial_n <= 0.0
        || eval_gum_rss_grip_sf(0.0) < cfg.min_safety_factor
    {
        None
    } else if k_cf_n_s2 <= 1e-12 {
        Some(cfg.max_rpm)
    } else if unc_rpm <= 0.0 {
        let omega_c = ((base_radial_n - required_radial_force_gum_rss_n) / k_cf_n_s2)
            .max(0.0)
            .sqrt();
        Some((omega_c * 60.0 / (2.0 * PI)).max(0.0))
    } else {
        // Exact monotone bisection when speed overshoot adds an omega-dependent RSS term
        let hi_bound = grip_limit_opt.unwrap_or(cfg.max_rpm);
        let mut lo = 0.0_f64;
        let mut hi = hi_bound;
        for _ in 0..64 {
            let mid = 0.5 * (lo + hi);
            if eval_gum_rss_grip_sf(mid) >= cfg.min_safety_factor {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        Some(lo)
    };

    let worst_case_max_safe_rpm = if base_radial_wc_min_n < worst_case_required_radial_force_n
        || base_radial_wc_min_n <= 0.0
    {
        None
    } else if k_cf_n_s2 <= 1e-12 {
        Some(cfg.max_rpm)
    } else {
        let omega_wc = ((base_radial_wc_min_n - worst_case_required_radial_force_n) / k_cf_n_s2)
            .max(0.0)
            .sqrt();
        let rpm_at_corner = (omega_wc * 60.0 / (2.0 * PI)).max(0.0);
        Some(rpm_at_corner / rpm_overshoot_factor)
    };

    let estimated_grip_limit_rpm = grip_limit_opt.unwrap_or(0.0);

    // Stationary 0-RPM crush/buckling fails closed: clamping occurs at 0 rpm before spin-up,
    // so centrifugal unloading at high speed can never create a valid operating window!
    let min_crush_safe_rpm = if static_crush_failed { None } else { Some(0.0) };

    // Bound upper operating-envelope speed authoritatively by deterministic simultaneous worst-case
    // (never weaker than GUM-RSS or nominal) and manufacturer nameplate speed limits.
    let (effective_grip_opt, grip_limiter_label) = match (worst_case_max_safe_rpm, gum_rss_max_safe_rpm) {
        (Some(wc), Some(rss)) if wc <= rss + 1e-9 => (
            Some(wc),
            "Deterministischer simultaner Worst-Case-Griff (S_grip_wc ueber alle Reib-/Kraft-/Temperatur-Eckfaelle)".to_string(),
        ),
        (Some(_wc), Some(rss)) => (
            Some(rss),
            "Statistischer GUM-RSS-Griff (S_grip_rss)".to_string(),
        ),
        (None, _) => (
            None,
            "Deterministischer simultaner Worst-Case-Griff unzureichend (S_grip_wc < Ziel bereits bei 0 rpm)".to_string(),
        ),
        (Some(_), None) => (
            None,
            "Statische Spannkraft unzureichend (S_grip < Ziel bei 0 rpm)".to_string(),
        ),
    };
    let (upper_bound_opt, limiting_factor) = match effective_grip_opt {
        Some(grip_hi) => match manufacturer_max_nominal_rpm {
            Some(mfg) if mfg < grip_hi => (
                Some(mfg),
                "Hersteller-Grenzdrehzahl (Typenschild)".to_string(),
            ),
            _ => (Some(grip_hi), grip_limiter_label),
        },
        None => (None, grip_limiter_label),
    };
    let (min_safe_rpm, max_safe_envelope_rpm, has_valid_window, env_limiter) =
        if static_crush_failed {
            let reason = if nominal_static_crush_failed {
                format!(
                    "Stationaerer 0-RPM Werkstueck-Quetsch-/Beulfehler (S_crush(0 rpm)={static_crush_sf_nominal:.2} < 1.25; F_r(0)={:.1} kN > F_crush_max={:.1} kN)",
                    base_radial_n / 1_000.0,
                    max_allowable_radial_crush_n / 1_000.0
                )
            } else {
                format!(
                    "Stationaerer 0-RPM Deterministischer Worst-Case-Quetsch-/Beulfehler (S_crush_wc(0 rpm)={worst_case_crush_safety_factor:.2} < 1.25; F_r_wc_max(0)={:.1} kN > F_crush_max={:.1} kN; GUM-RSS S_crush_rss={gum_rss_crush_safety_factor:.2})",
                    worst_case_static_radial_force_n / 1_000.0,
                    max_allowable_radial_crush_n / 1_000.0
                )
            };
            (None, None, false, reason)
        } else if max_force_limit_exceeded {
            let fmax = cfg.max_clamping_force_n.unwrap_or(0.0);
            (
                None,
                None,
                false,
                format!(
                    "Maximalspannkraft im deterministischen 0-RPM Worst-Case ueberschritten (F_r_wc_max(0)={:.1} kN > max_clamping_force_n {:.1} kN; GUM-RSS={:.1} kN)",
                    worst_case_static_radial_force_n / 1_000.0,
                    fmax / 1_000.0,
                    gum_rss_static_radial_force_upper_n / 1_000.0
                ),
            )
        } else {
            match (min_crush_safe_rpm, upper_bound_opt) {
                (Some(lo), Some(hi))
                    if lo <= hi && base_radial_n > 0.0 && base_radial_wc_min_n > 0.0 =>
                {
                    (Some(lo), Some(hi), true, limiting_factor)
                }
                (_, None) => (None, None, false, limiting_factor),
                _ => (
                    None,
                    None,
                    false,
                    "Werkstueck-Quetsch-/Beulgrenze / kein gueltiges Betriebsfenster".to_string(),
                ),
            }
        };
    let worst_case_eval_rpm = cfg.operating_rpm * rpm_overshoot_factor;
    let manufacturer_limit_exceeded = cfg
        .manufacturer_max_rpm
        .is_some_and(|lim| worst_case_eval_rpm > lim + 1e-9);

    let zero_force_rpm = if base_radial_n <= 0.0 {
        0.0
    } else if k_cf_n_s2 <= 1e-12 {
        f64::INFINITY
    } else {
        let omega_zero = (base_radial_n / k_cf_n_s2).sqrt();
        (omega_zero * 60.0 / (2.0 * PI)).max(0.0)
    };

    let operating_point = eval_point(cfg.operating_rpm);
    let clamping_force_loss_at_op_pct = if base_radial_n > 1e-9 {
        (operating_point.centrifugal_loss_n / base_radial_n * 100.0).clamp(0.0, 100.0)
    } else {
        100.0
    };

    let worst_case_min_radial_force_n = operating_point.worst_case_effective_radial_force_n;
    let worst_case_grip_safety_factor = operating_point.worst_case_grip_safety_factor;
    let worst_case_grip_passed = worst_case_grip_safety_factor >= cfg.min_safety_factor
        && worst_case_min_radial_force_n > 0.0;

    let gum_rss_grip_safety_factor = operating_point.conservative_grip_safety_factor;
    let gum_rss_grip_passed = gum_rss_grip_safety_factor >= cfg.min_safety_factor
        && operating_point.effective_radial_force_n > 0.0;
    let gum_rss_verdict = if gum_rss_grip_passed
        && gum_rss_crush_passed
        && operating_point.grip_safety_factor >= cfg.min_safety_factor
        && operating_point.crush_safety_factor >= 1.25
        && !nominal_static_crush_failed
        && !manufacturer_limit_exceeded
        && base_radial_n > 0.0
    {
        ClampingVerdict::Pass
    } else {
        ClampingVerdict::Fail
    };

    let worst_case_passed = worst_case_grip_passed
        && worst_case_crush_passed
        && worst_case_force_limit_passed
        && !manufacturer_limit_exceeded
        && base_radial_wc_min_n > 0.0;
    let rss_pass_but_worst_case_fail =
        gum_rss_verdict == ClampingVerdict::Pass && !worst_case_passed;

    let omega_wc_op = 2.0 * PI * worst_case_eval_rpm / 60.0;
    let cf_loss_wc_op_n = k_cf_n_s2 * omega_wc_op * omega_wc_op;
    let worst_case_grip_corner = ClampingWorstCaseCorner {
        label: format!(
            "Grip-Worst-Case: mu_wp={mu_wp_min:.4} (-{:.1}%), mu_cone={mu_cone_max:.4} (+{:.1}%), mu_guide={mu_guide_max:.4} (+{:.1}%), F_ax={:.0} N (-{:.1}%), dT={:+.1} K, n={:.0} rpm (+{:.1}%)",
            unc_frac * 100.0,
            unc_frac * 100.0,
            unc_frac * 100.0,
            f_ax_min_n,
            unc_draw * 100.0,
            grip_worst_temp_c,
            worst_case_eval_rpm,
            unc_rpm * 100.0
        ),
        workpiece_friction_mu: mu_wp_min,
        cone_friction_mu: mu_cone_max,
        guide_friction_mu: mu_guide_max,
        axial_draw_force_n: f_ax_min_n,
        delta_temp_c: grip_worst_temp_c,
        rpm: worst_case_eval_rpm,
        wedge_amplification_ratio: wedge_ratio_wc_low,
        thermal_radial_shift_n: thermal_shift_grip_worst_n,
        centrifugal_loss_n: cf_loss_wc_op_n,
        effective_radial_force_n: worst_case_min_radial_force_n,
    };
    let worst_case_crush_corner = ClampingWorstCaseCorner {
        label: format!(
            "Crush/Force-Worst-Case (0 rpm): mu_cone={mu_cone_min:.4} (-{:.1}%), mu_guide={mu_guide_min:.4} (-{:.1}%), F_ax={:.0} N (+{:.1}%), dT={:+.1} K, n=0 rpm",
            unc_frac * 100.0,
            unc_frac * 100.0,
            f_ax_max_n,
            unc_draw * 100.0,
            crush_worst_temp_c
        ),
        workpiece_friction_mu: cfg.workpiece_friction_mu,
        cone_friction_mu: mu_cone_min,
        guide_friction_mu: mu_guide_min,
        axial_draw_force_n: f_ax_max_n,
        delta_temp_c: crush_worst_temp_c,
        rpm: 0.0,
        wedge_amplification_ratio: wedge_ratio_upper,
        thermal_radial_shift_n: thermal_shift_crush_worst_n,
        centrifugal_loss_n: 0.0,
        effective_radial_force_n: worst_case_static_radial_force_n,
    };

    if manufacturer_limit_exceeded {
        if let Some(mfg) = cfg.manufacturer_max_rpm {
            warnings.push(format!(
                "KEINE BETRIEBSFREIGABE: Betriebsdrehzahl {:.0} rpm (Worst-Case {:.0} rpm) ueberschreitet Hersteller-Grenzdrehzahl {:.0} rpm.",
                cfg.operating_rpm, worst_case_eval_rpm, mfg
            ));
        }
    }
    if nominal_static_crush_failed {
        warnings.push(format!(
            "KEINE BETRIEBSFREIGABE (Stillstand 0 rpm): Statische Spannkraft F_r(0 rpm)={:.1} kN ueberschreitet Werkstueck-Quetsch-/Beulgrenze {:.1} kN (S_crush(0 rpm)={:.2} < 1.25). Fliehkraft-Entlastung bei {:.0} rpm verhindert Stillstand-Verformung/-Beulen nicht.",
            base_radial_n / 1_000.0,
            max_allowable_radial_crush_n / 1_000.0,
            static_crush_sf_nominal,
            cfg.operating_rpm
        ));
    } else if upper_env_static_crush_failed {
        warnings.push(format!(
            "KEINE BETRIEBSFREIGABE (Stillstand 0 rpm, deterministischer simultaner Worst-Case): Maximale Spannkraft F_r_wc_max(0 rpm)={:.1} kN ueberschreitet Werkstueck-Quetsch-/Beulgrenze {:.1} kN (S_crush_wc={:.2} < 1.25 vs. GUM-RSS S_crush_rss={:.2}).",
            worst_case_static_radial_force_n / 1_000.0,
            max_allowable_radial_crush_n / 1_000.0,
            worst_case_crush_safety_factor,
            gum_rss_crush_safety_factor
        ));
    }
    if max_force_limit_exceeded {
        if let Some(fmax) = cfg.max_clamping_force_n {
            warnings.push(format!(
                "KEINE BETRIEBSFREIGABE (0 rpm): Deterministische Worst-Case-Spannkraft {:.1} kN (nominal {:.1} kN, GUM-RSS {:.1} kN) ueberschreitet max_clamping_force_n {:.1} kN.",
                worst_case_static_radial_force_n / 1_000.0,
                base_radial_n / 1_000.0,
                gum_rss_static_radial_force_upper_n / 1_000.0,
                fmax / 1_000.0
            ));
        }
    }
    if operating_point.grip_safety_factor < cfg.min_safety_factor {
        warnings.push(format!(
            "Spannsicherheit bei {:.0} rpm zu gering: S_grip_nom={:.2} < S_min={:.2} (geschaetztes nominales Fliehkraft-Grifflimit: {:.0} rpm).",
            cfg.operating_rpm,
            operating_point.grip_safety_factor,
            cfg.min_safety_factor,
            estimated_grip_limit_rpm
        ));
    } else if !worst_case_grip_passed {
        warnings.push(format!(
            "KEINE BETRIEBSFREIGABE (Deterministischer simultaner Worst-Case Grip): S_grip_wc={:.2} < S_min={:.2} (F_r_wc={:.1} kN < F_req_wc={:.1} kN, Worst-Case-Grifflimit {:.0} rpm) — statistisches GUM-RSS S_grip_rss={:.2} (Limit {:.0} rpm) ist KEINE garantierte simultane Schranke!",
            worst_case_grip_safety_factor,
            cfg.min_safety_factor,
            worst_case_min_radial_force_n / 1_000.0,
            worst_case_required_radial_force_n / 1_000.0,
            worst_case_max_safe_rpm.unwrap_or(0.0),
            gum_rss_grip_safety_factor,
            gum_rss_max_safe_rpm.unwrap_or(0.0)
        ));
    } else if !gum_rss_grip_passed {
        warnings.push(format!(
            "Statistische GUM-RSS Griffsicherheit bei {:.0} rpm unter Zielwert: S_grip_rss={:.2} < S_min={:.2} (GUM-RSS-Limit {:.0} rpm).",
            cfg.operating_rpm,
            gum_rss_grip_safety_factor,
            cfg.min_safety_factor,
            gum_rss_max_safe_rpm.unwrap_or(0.0)
        ));
    }
    if rss_pass_but_worst_case_fail {
        warnings.push(format!(
            "WARNUNG GUM-RSS PASS vs. WORST-CASE FAIL: Statistisches GUM-RSS meldet PASS (S_grip_rss={gum_rss_grip_safety_factor:.2}, S_crush_rss={gum_rss_crush_safety_factor:.2}), aber der deterministische simultane Worst-Case versagt (S_grip_wc={worst_case_grip_safety_factor:.2}, S_crush_wc={worst_case_crush_safety_factor:.2}, Kraftlimit={}) -> Verdict zwingend FAIL. [{} | {}]",
            if worst_case_force_limit_passed { "OK" } else { "UEBERSCHRITTEN" },
            worst_case_grip_corner.label,
            worst_case_crush_corner.label
        ));
    }
    if operating_point.crush_safety_factor < 1.25 {
        warnings.push(format!(
            "Werkstueck-Verformung / Fliessgrenze kritisch: sigma_vM={:.1} MPa vs Rp0.2={:.0} MPa (S_crush={:.2}, d_r={:.1} um).",
            operating_point.workpiece_von_mises_mpa,
            yield_wp,
            operating_point.crush_safety_factor,
            operating_point.workpiece_outer_collapse_um
        ));
    }
    if let Some(p_cr) = thin_wall_buckling_p_cr_mpa {
        if operating_point.contact_pressure_mpa > 0.5 * p_cr {
            warnings.push(format!(
                "Duennwand-Rohrbeulrisiko: Spanndruck {:.1} MPa vs. elastischer Ringbeuldruck p_cr={:.1} MPa.",
                operating_point.contact_pressure_mpa, p_cr
            ));
        }
    }
    if clamping_force_loss_at_op_pct > 45.0 {
        warnings.push(format!(
            "Hoher Fliehkraft-Spannkraftverlust bei {:.0} rpm: {:.1}% der statischen Spannkraft gehen verloren.",
            cfg.operating_rpm, clamping_force_loss_at_op_pct
        ));
    }

    let steps = cfg.speed_steps.clamp(5, 121);
    let sweep_max = cfg.max_rpm.max(cfg.operating_rpm);
    let mut speed_curve = Vec::with_capacity(steps);
    for i in 0..steps {
        let frac = (i as f64) / ((steps - 1) as f64);
        speed_curve.push(eval_point(frac * sweep_max));
    }

    // Honest authoritative verdict: NEVER Pass when deterministic simultaneous worst-case fails!
    let passed = worst_case_passed
        && operating_point.safe
        && has_valid_window
        && !static_crush_failed
        && !max_force_limit_exceeded
        && base_radial_n > 0.0
        && !manufacturer_limit_exceeded;
    let verdict = if passed {
        ClampingVerdict::Pass
    } else {
        ClampingVerdict::Fail
    };

    let operating_envelope = ClampingOperatingEnvelope {
        min_safe_rpm,
        max_safe_envelope_rpm,
        has_valid_window,
        manufacturer_limit_exceeded,
        limiting_factor: env_limiter,
        disclaimer_de: "Analytische Vorberechnung (inkl. deterministischer simultaner Worst-Case-Eckfaelle vs. statistischem GUM-RSS) ersetzt keine Hersteller-Drehzahlfreigabe oder reale Spannkraftmessung (DIN 6386 / ISO 16156).".into(),
    };

    let env_txt = match (min_safe_rpm, max_safe_envelope_rpm) {
        (Some(lo), Some(hi)) => format!("[{lo:.0}..{hi:.0}] rpm"),
        _ => "kein gueltiges Fenster".to_string(),
    };
    let rss_wc_note = if rss_pass_but_worst_case_fail {
        " [GUM-RSS PASS != WORST-CASE FAIL -> BLOCKIERT]"
    } else {
        ""
    };
    let summary_de = format!(
        "{}{}: F_r(0)={:.1} kN (WC-Max {:.1} kN) -> F_r({:.0} rpm)={:.1} kN (WC-Min {:.1} kN, -{:.1}% Fliehkraft), M_max={:.0} Nm, S_grip(nom/rss/wc)={:.2}/{:.2}/{:.2}, S_crush(0_wc/rss/op)={:.2}/{:.2}/{:.2}, Betriebsfenster={}, WC-Grifflimit={:.0} rpm (nom {:.0} rpm), Lame-Einfall={:.1} um.",
        if passed { "PASS" } else { "FAIL" },
        rss_wc_note,
        base_radial_n / 1000.0,
        worst_case_static_radial_force_n / 1000.0,
        cfg.operating_rpm,
        operating_point.effective_radial_force_n / 1000.0,
        worst_case_min_radial_force_n / 1000.0,
        clamping_force_loss_at_op_pct,
        operating_point.transmittable_torque_nm,
        operating_point.grip_safety_factor,
        gum_rss_grip_safety_factor,
        worst_case_grip_safety_factor,
        worst_case_crush_safety_factor,
        gum_rss_crush_safety_factor,
        operating_point.crush_safety_factor,
        env_txt,
        worst_case_max_safe_rpm.unwrap_or(0.0),
        estimated_grip_limit_rpm,
        operating_point.workpiece_outer_collapse_um,
    );

    Ok(ClampingAnalysisReport {
        verdict,
        passed,
        wedge_amplification_ratio,
        ideal_wedge_ratio,
        wedge_efficiency_pct,
        is_self_locking,
        static_radial_force_n,
        static_radial_force_upper_n,
        static_crush_safety_factor,
        workpiece_radial_stiffness_n_mm,
        series_radial_stiffness_n_mm,
        thermal_radial_shift_n,
        thermal_radial_interference_um,
        operating_point,
        required_radial_force_n,
        resultant_cutting_friction_demand_n,
        estimated_grip_limit_rpm,
        manufacturer_max_rpm: cfg.manufacturer_max_rpm,
        operating_envelope,
        zero_force_rpm: if zero_force_rpm.is_finite() {
            zero_force_rpm
        } else {
            999_999.0
        },
        clamping_force_loss_at_op_pct,
        gum_rss_grip_safety_factor,
        gum_rss_static_radial_force_upper_n,
        gum_rss_crush_safety_factor,
        gum_rss_max_safe_rpm,
        gum_rss_grip_passed,
        gum_rss_crush_passed,
        gum_rss_verdict,
        worst_case_grip_safety_factor,
        worst_case_min_radial_force_n,
        worst_case_required_radial_force_n,
        worst_case_max_safe_rpm,
        worst_case_grip_passed,
        worst_case_grip_corner,
        worst_case_static_radial_force_n,
        worst_case_crush_safety_factor,
        worst_case_force_limit_passed,
        worst_case_crush_passed,
        worst_case_crush_corner,
        worst_case_passed,
        rss_pass_but_worst_case_fail,
        speed_curve,
        warnings,
        summary_de,
    })
}

/// Explicit calibration quality & physical-validity classification for measured clamping curves.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum CalibrationStatus {
    /// Full calibration (`>= 2` distinct speeds): both cone friction `mu` and centrifugal `K_cf`
    /// identified and reproduced cleanly by the physical clamping model.
    Full,
    /// Partial calibration (single speed): static cone friction `mu` identified while `K_cf`
    /// stays at the base configuration assumption.
    Partial,
    /// Insufficient valid measurement points to fit the model.
    #[default]
    InsufficientData,
    /// Measurements violate physical clamping laws (e.g. force rising with RPM, implied negative
    /// friction above frictionless wedge limit, or clamped physical model fails to fit data).
    PhysicallyInvalid,
}

/// Result of calibrating the analytical clamping model against physical DIN 6386 clamping-force
/// gauge measurements `(rpm_i, measured_radial_force_n_i)`.
///
/// Fit residuals (`rms_fit_error_n`, `max_fit_error_pct`, `r_squared`) are ALWAYS computed by
/// re-evaluating the returned `calibrated_config` through [`analyze_clamping_system`], never from
/// an unclamped linear proxy.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ClampingCalibrationReport {
    #[serde(default)]
    pub status: CalibrationStatus,
    #[serde(default)]
    pub accepted: bool,
    pub sample_count: usize,
    #[serde(default)]
    pub distinct_speed_count: usize,
    pub calibrated_static_radial_force_n: f64,
    pub calibrated_cone_friction_mu: f64,
    /// Estimated 1-sigma parameter uncertainty on `calibrated_cone_friction_mu` (`None` if `dof <= 0`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mu_uncertainty: Option<f64>,
    pub calibrated_k_cf_n_s2: f64,
    /// Estimated 1-sigma parameter uncertainty on `calibrated_k_cf_n_s2` (`None` if `dof <= 0`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub k_cf_uncertainty: Option<f64>,
    /// True RMS error (N) between measured forces and actual [`analyze_clamping_system`] predictions.
    pub rms_fit_error_n: f64,
    /// True max relative error (%) between measured forces and actual [`analyze_clamping_system`] predictions.
    pub max_fit_error_pct: f64,
    /// Coefficient of determination `R^2` against actual physical model predictions (`None` when
    /// measured forces have zero variance — never fabricated as `1.0`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub r_squared: Option<f64>,
    #[serde(default)]
    pub warnings: Vec<String>,
    pub calibrated_config: ClampingSystemConfig,
    pub summary_de: String,
}

/// Calibrates `cone_friction_mu` (and dynamic centrifugal coefficient `k_cf` / `segment_mass_kg`
/// when `>= 2` distinct speeds are provided) directly from measured shop-floor clamping-force
/// gauge readings `[(rpm, radial_force_n)]` via linear least-squares on `F_r = F_0 - K_cf * omega^2`,
/// followed by mandatory re-evaluation of the returned physical [`ClampingSystemConfig`] through
/// [`analyze_clamping_system`].
pub fn calibrate_clamping_from_measurements(
    base_cfg: &ClampingSystemConfig,
    measured_rpm_force_n: &[(f64, f64)],
) -> Result<ClampingCalibrationReport, String> {
    if measured_rpm_force_n.is_empty() {
        return Err("Mindestens ein Messpunkt (rpm, radial_force_n) erforderlich.".into());
    }
    for &(rpm, force_n) in measured_rpm_force_n {
        if !rpm.is_finite() || rpm < 0.0 || !force_n.is_finite() || force_n <= 0.0 {
            return Err(
                "Alle Messpunkte muessen endliche Drehzahl >= 0 rpm und Spannkraft > 0 N besitzen."
                    .into(),
            );
        }
    }
    let effective_axial_n = (base_cfg.axial_draw_force_n - base_cfg.collet_return_force_n).max(0.0);
    if effective_axial_n <= 1e-6 {
        return Err(
            "Effektive Zugkraft (axial_draw_force_n - collet_return_force_n) muss > 0 sein.".into(),
        );
    }

    // Validate base_cfg upfront and capture deterministic thermal interference shift so invalid
    // base configurations are never silently swallowed.
    let base_thermal_shift_n = analyze_clamping_system(base_cfg)?.thermal_radial_shift_n;

    // Count distinct speed stations (tolerance 1e-3 rpm)
    let mut distinct_rpms: Vec<f64> = Vec::new();
    for &(rpm, _) in measured_rpm_force_n {
        if !distinct_rpms.iter().any(|&r| (r - rpm).abs() <= 1e-3) {
            distinct_rpms.push(rpm);
        }
    }
    let distinct_speed_count = distinct_rpms.len();

    // Regress y = F_r against x = omega^2: y = a - b * x (where a = F_0_total, b = K_cf)
    let pts: Vec<(f64, f64, f64)> = measured_rpm_force_n
        .iter()
        .map(|&(rpm, f)| {
            let omega = 2.0 * PI * rpm / 60.0;
            (rpm, omega * omega, f)
        })
        .collect();
    let n = pts.len() as f64;
    let mean_x = pts.iter().map(|p| p.1).sum::<f64>() / n;
    let mean_y = pts.iter().map(|p| p.2).sum::<f64>() / n;
    let sxx: f64 = pts.iter().map(|p| (p.1 - mean_x).powi(2)).sum();
    let sxy: f64 = pts.iter().map(|p| (p.1 - mean_x) * (p.2 - mean_y)).sum();

    let default_k_cf = (base_cfg.segment_count as f64)
        * base_cfg.segment_mass_kg
        * (base_cfg.segment_cg_radius_mm * 1.0e-3);

    let mut warnings: Vec<String> = Vec::new();
    let mut physically_invalid = false;

    let (f0_total_fit, k_cf_fit) = if distinct_speed_count >= 2 && sxx > 1e-6 {
        let raw_k_cf = -sxy / sxx;
        if !raw_k_cf.is_finite() || raw_k_cf < -1e-6 {
            physically_invalid = true;
            warnings.push(format!(
                "Physikalisch unzulaessige Kraftkurve: Spannkraft steigt ueber Drehzahl (K_cf_roh={raw_k_cf:.5} N*s^2 < 0)."
            ));
            let k_cf_clamped = 0.0;
            (mean_y.max(1.0), k_cf_clamped)
        } else {
            let k_cf = raw_k_cf.max(0.0);
            let f0 = (mean_y + k_cf * mean_x).max(1.0);
            (f0, k_cf)
        }
    } else {
        warnings.push(
            "Teilkalibrierung (nur 1 Drehzahlstufe): Fliehkraftkoeffizient K_cf bleibt auf Basis-Konfiguration (mindestens 2 Drehzahlen fuer Vollkalibrierung erforderlich)."
                .into(),
        );
        let f0 = (mean_y + default_k_cf * mean_x).max(1.0);
        (f0, default_k_cf)
    };

    // Invert static wedge relation after removing thermal interference shift:
    // F_0_wedge / F_ax_eff = 1/tan(alpha + rho_c) - mu_guide
    let f0_wedge_fit = f0_total_fit - base_thermal_shift_n;
    let ratio = f0_wedge_fit / effective_axial_n;
    let inv_tan = ratio + base_cfg.guide_friction_mu;
    let alpha_rad = base_cfg.cone_half_angle_deg.to_radians();
    let mu_cone_cal = if !inv_tan.is_finite() || inv_tan <= 1e-6 {
        physically_invalid = true;
        warnings.push(
            "Implizierte statische Spannkraft ist nicht mit Keilwinkel und Fuehrungsreibung vereinbar."
                .into(),
        );
        1.2
    } else {
        let rho_cone = (1.0 / inv_tan).atan() - alpha_rad;
        let raw_mu = rho_cone.tan();
        if !raw_mu.is_finite() || raw_mu < -1e-4 || raw_mu > 1.2 {
            physically_invalid = true;
            warnings.push(format!(
                "Implizierter Kegel-Reibwert mu_roh={raw_mu:.4} ausserhalb physikalischer Grenzen [0.0, 1.2] (auf gueltigen Bereich begrenzt)."
            ));
        }
        if raw_mu.is_finite() {
            raw_mu.clamp(0.0, 1.2)
        } else {
            1.2
        }
    };

    // Construct physical calibrated_config and RE-EVALUATE EVERY measured RPM through the REAL
    // `analyze_clamping_system()` model so fit residuals & R^2 ALWAYS reflect true physical output!
    let mut calibrated_config = base_cfg.clone();
    calibrated_config.cone_friction_mu = mu_cone_cal;
    let k_cf_calibrated = distinct_speed_count >= 2
        && sxx > 1e-6
        && !physically_invalid
        && base_cfg.segment_count > 0
        && base_cfg.segment_cg_radius_mm > 1e-3;
    if k_cf_calibrated {
        calibrated_config.segment_mass_kg =
            k_cf_fit / ((base_cfg.segment_count as f64) * (base_cfg.segment_cg_radius_mm * 1.0e-3));
    } else if distinct_speed_count >= 2 && !physically_invalid {
        warnings.push(
            "Teilkalibrierung: segment_count == 0 oder segment_cg_radius_mm <= 1e-3 mm — Fliehkraftkoeffizient K_cf konnte nicht kalibriert werden."
                .into(),
        );
    }

    let mut ss_res_actual = 0.0_f64;
    let mut ss_tot = 0.0_f64;
    let mut max_err_pct = 0.0_f64;
    let mut actual_static_force_n = f0_total_fit;
    let mut actual_k_cf_n_s2 = k_cf_fit;

    // Query static (0 rpm) physical model once for accurate reported static radial force & k_cf
    {
        let mut c0 = calibrated_config.clone();
        c0.operating_rpm = 0.0;
        c0.max_rpm = c0.max_rpm.max(1_000.0);
        if let Ok(r0) = analyze_clamping_system(&c0) {
            actual_static_force_n = r0.operating_point.effective_radial_force_n;
            actual_k_cf_n_s2 = (calibrated_config.segment_count as f64)
                * calibrated_config.segment_mass_kg
                * (calibrated_config.segment_cg_radius_mm * 1.0e-3);
        }
    }

    for &(rpm, _x, y_meas) in &pts {
        let mut eval_cfg = calibrated_config.clone();
        eval_cfg.operating_rpm = rpm;
        eval_cfg.max_rpm = eval_cfg.max_rpm.max(rpm).max(100.0);
        let y_hat_actual = match analyze_clamping_system(&eval_cfg) {
            Ok(rep) => rep.operating_point.effective_radial_force_n,
            Err(e) => {
                physically_invalid = true;
                warnings.push(format!(
                    "Physikalische Nachpruefung bei {rpm:.0} rpm fehlgeschlagen: {e}"
                ));
                0.0
            }
        };
        let err = (y_meas - y_hat_actual).abs();
        ss_res_actual += err * err;
        ss_tot += (y_meas - mean_y).powi(2);
        max_err_pct = max_err_pct.max((err / y_meas.max(1e-6)) * 100.0);
    }

    let rms_fit_error_n = (ss_res_actual / n).sqrt();
    // Do NOT fabricate R^2 = 1.0 when measured values are constant (zero variance -> None),
    // and do NOT hide negative R^2 when a clamped physical model fails to reproduce measurements!
    let r_squared = if ss_tot > 1e-9 {
        Some(1.0 - ss_res_actual / ss_tot)
    } else {
        None
    };

    // Propagate 1-sigma parameter uncertainties when residual degrees of freedom > 0
    let (mu_uncertainty, k_cf_uncertainty) = if pts.len() >= 3 && sxx > 1e-6 && inv_tan > 1e-6 {
        let dof = (pts.len() - 2) as f64;
        let sigma2 = ss_res_actual / dof;
        let se_k_cf = (sigma2 / sxx).sqrt();
        let se_f0 = (sigma2 * (1.0 / n + (mean_x * mean_x) / sxx)).sqrt();
        // Exact analytical derivative |d(mu)/d(F_0)| = (1 + mu^2) / ((1 + inv_tan^2) * F_ax_eff)
        let dmu_df0 =
            (1.0 + mu_cone_cal * mu_cone_cal) / ((1.0 + inv_tan * inv_tan) * effective_axial_n);
        let se_mu = (dmu_df0 * se_f0).abs();
        (
            se_mu.is_finite().then_some(se_mu),
            se_k_cf.is_finite().then_some(se_k_cf),
        )
    } else {
        (None, None)
    };

    if max_err_pct > 20.0 && !physically_invalid {
        physically_invalid = true;
        warnings.push(format!(
            "Abweichung zwischen physikalischem Modell und Messwerten zu gross (Max={max_err_pct:.1}% > 20%)."
        ));
    }

    let (status, accepted) = if physically_invalid {
        (CalibrationStatus::PhysicallyInvalid, false)
    } else if distinct_speed_count < 2 || !k_cf_calibrated {
        (CalibrationStatus::Partial, true)
    } else {
        (CalibrationStatus::Full, true)
    };

    let status_lbl = match status {
        CalibrationStatus::Full => "VOLLKALIBRIERT",
        CalibrationStatus::Partial => "TEILKALIBRIERT",
        CalibrationStatus::InsufficientData => "UNZUREICHENDE DATEN",
        CalibrationStatus::PhysicallyInvalid => "PHYSIKALISCH UNZULAESSIG",
    };
    let r2_txt = match r_squared {
        Some(r2) => format!("{r2:.4}"),
        None => "n/a".into(),
    };
    let summary_de = format!(
        "{status_lbl} ({} Pkt, {} Drehzahlen): mu_Kegel={:.4}, F_r(0)={:.1} kN, K_cf={:.4} N*s^2, Modell-RMS={:.1} N (max {:.2}%, R^2={r2_txt}).",
        pts.len(),
        distinct_speed_count,
        mu_cone_cal,
        actual_static_force_n / 1_000.0,
        actual_k_cf_n_s2,
        rms_fit_error_n,
        max_err_pct,
    );

    Ok(ClampingCalibrationReport {
        status,
        accepted,
        sample_count: pts.len(),
        distinct_speed_count,
        calibrated_static_radial_force_n: actual_static_force_n,
        calibrated_cone_friction_mu: mu_cone_cal,
        mu_uncertainty,
        calibrated_k_cf_n_s2: actual_k_cf_n_s2,
        k_cf_uncertainty,
        rms_fit_error_n,
        max_fit_error_pct: max_err_pct,
        r_squared,
        warnings,
        calibrated_config,
        summary_de,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn clamping_wedge_centrifugal_lame_and_thermal_physics_match_analytical_formulas() {
        // 1. Frictionless wedge ratio = cot(15 deg) = 3.7320508
        let frictionless = ClampingSystemConfig {
            axial_draw_force_n: 30_000.0,
            cone_half_angle_deg: 15.0,
            cone_friction_mu: 0.0,
            guide_friction_mu: 0.0,
            collet_return_force_n: 0.0,
            segment_mass_kg: 0.5,
            segment_count: 3,
            segment_cg_radius_mm: 40.0,
            operating_rpm: 6_000.0,
            ..ClampingSystemConfig::default()
        };
        let rep0 = analyze_clamping_system(&frictionless).expect("frictionless");
        let expected_cot = 1.0 / 15.0_f64.to_radians().tan();
        assert!((rep0.wedge_amplification_ratio - expected_cot).abs() < 1e-6);
        assert!((rep0.static_radial_force_n - 30_000.0 * expected_cot).abs() < 1e-3);

        // Exact centrifugal loss F_cf = 3 * 0.5 * 0.04 * omega^2
        let omega = 2.0 * PI * 6_000.0 / 60.0;
        let expected_cf = 3.0 * 0.5 * 0.04 * omega * omega;
        assert!(
            (rep0.operating_point.centrifugal_loss_n - expected_cf).abs() < 1e-3,
            "centrifugal loss mismatch: got {}, expected {}",
            rep0.operating_point.centrifugal_loss_n,
            expected_cf
        );
        // Quadratic scaling: loss at 12,000 rpm must be exactly 4x loss at 6,000 rpm
        let pt_12k = rep0.speed_curve.last().expect("12k point");
        assert!((pt_12k.centrifugal_loss_n - 4.0 * expected_cf).abs() < 1e-2);

        // 2. Hollow thin-walled aluminum tube Lamé hoop stress & crush failure detection
        let hollow_tube = ClampingSystemConfig {
            axial_draw_force_n: 45_000.0,
            workpiece_od_mm: 50.0,
            workpiece_id_mm: 46.0, // 2 mm thin wall!
            clamping_length_mm: 20.0,
            workpiece_material: MaterialKind::Aluminum6061,
            chuck_material: MaterialKind::AlloySteel42CrMo4,
            delta_temp_c: 30.0,
            operating_rpm: 3_000.0,
            ..ClampingSystemConfig::default()
        };
        let rep_tube = analyze_clamping_system(&hollow_tube).expect("hollow tube");
        // Aluminum expands faster than steel at +30 K -> positive thermal clamping force shift
        assert!(
            rep_tube.thermal_radial_shift_n > 0.0,
            "Alu in Steel at +30K must gain radial interference force"
        );
        // Verify exact Lamé formula: sigma_theta_max = 2 * p_o * b^2 / (b^2 - a^2)
        let b = 25.0_f64;
        let a = 23.0_f64;
        let expected_hoop =
            2.0 * rep_tube.operating_point.contact_pressure_mpa * b * b / (b * b - a * a);
        assert!(
            (rep_tube.operating_point.workpiece_max_hoop_stress_mpa - expected_hoop).abs() < 1e-4
        );
        // Thin 2 mm Al6061 wall under 45 kN draw force should crush/warn (S_crush < 1.25)
        assert!(
            rep_tube.operating_point.crush_safety_factor < 1.25 && !rep_tube.passed,
            "2 mm Al6061 thin tube under 45 kN draw must fail crush safety: S_crush={:.2}",
            rep_tube.operating_point.crush_safety_factor
        );

        // 3. Invalid inputs rejected strictly
        let mut bad = ClampingSystemConfig::default();
        bad.workpiece_id_mm = bad.workpiece_od_mm;
        assert!(analyze_clamping_system(&bad).is_err());
        bad.workpiece_id_mm = 0.0;
        bad.axial_draw_force_n = f64::NAN;
        assert!(analyze_clamping_system(&bad).is_err());

        // 4. V17.1 Independent hand-computed DIN 6386 clamping-force calibration (NOT circular!)
        //    Ground truth from closed-form textbook physics:
        //    F_ax_eff = 42_000 - 1_500 = 40_500 N, alpha = 15 deg, mu_cone = 0.145, mu_guide = 0.08
        //    F_0 = 40_500 * (1 / tan(15 deg + atan(0.145)) - 0.08)
        //    K_cf = 3 * 0.42 kg * 0.038 m = 0.04788 kg*m
        let base_cfg = ClampingSystemConfig {
            axial_draw_force_n: 42_000.0,
            collet_return_force_n: 1_500.0,
            cone_half_angle_deg: 15.0,
            cone_friction_mu: 0.09, // intentionally wrong initial guess
            guide_friction_mu: 0.08,
            segment_count: 3,
            segment_mass_kg: 0.25, // intentionally wrong initial guess
            segment_cg_radius_mm: 38.0,
            delta_temp_c: 0.0,
            ..ClampingSystemConfig::default()
        };
        let true_rep = analyze_clamping_system(&base_cfg).expect("base stiffness");
        assert!(true_rep.series_radial_stiffness_n_mm > 0.0);
        assert!(true_rep.series_radial_stiffness_n_mm < true_rep.workpiece_radial_stiffness_n_mm);
        assert!(true_rep.operating_point.chuck_radial_expansion_um > 0.0);

        let f_ax_eff_gt = 42_000.0 - 1_500.0;
        let f0_gt = f_ax_eff_gt * (1.0 / (15.0_f64.to_radians() + 0.145_f64.atan()).tan() - 0.08);
        let k_cf_gt = 3.0 * 0.42 * 0.038;
        let samples: Vec<(f64, f64)> = [0.0, 3_000.0, 6_000.0, 9_000.0]
            .into_iter()
            .map(|rpm| {
                let w = 2.0 * PI * rpm / 60.0;
                (rpm, f0_gt - k_cf_gt * w * w)
            })
            .collect();
        let cal = calibrate_clamping_from_measurements(&base_cfg, &samples)
            .expect("calibration must succeed");
        assert_eq!(cal.status, CalibrationStatus::Full);
        assert!(cal.accepted);
        assert!(
            (cal.calibrated_cone_friction_mu - 0.145).abs() < 1e-4,
            "Calibrated mu_cone mismatch: {:.5} vs 0.145",
            cal.calibrated_cone_friction_mu
        );
        assert!(
            (cal.calibrated_config.segment_mass_kg - 0.42).abs() < 1e-4,
            "Calibrated segment mass mismatch: {:.5} vs 0.42",
            cal.calibrated_config.segment_mass_kg
        );
        assert!(cal.rms_fit_error_n < 1e-3);
        assert!(cal.r_squared.unwrap() > 0.999_999);
        assert!(cal.mu_uncertainty.is_some() && cal.k_cf_uncertainty.is_some());

        // 4b. Single-point measurement MUST return Partial (never Full!) and R^2 = None (never 1.0!)
        let single_cal = calibrate_clamping_from_measurements(&base_cfg, &[(0.0, f0_gt)])
            .expect("single point returns Partial");
        assert_eq!(single_cal.status, CalibrationStatus::Partial);
        assert!(single_cal.accepted);
        assert!(single_cal.r_squared.is_none());

        // 4c. Physically impossible rising clamping force curve MUST return PhysicallyInvalid!
        let rising_cal = calibrate_clamping_from_measurements(
            &base_cfg,
            &[(0.0, 80_000.0), (6_000.0, 95_000.0)],
        )
        .expect("returns PhysicallyInvalid report");
        assert_eq!(rising_cal.status, CalibrationStatus::PhysicallyInvalid);
        assert!(!rising_cal.accepted);

        // 4d. Clamped frictionless-limit exceedance MUST expose true physical RMS discrepancy
        //     (NEVER report 0 N RMS from unclamped linear regression!)
        let impossible_high_f = 40_500.0 * (1.0 / 15.0_f64.to_radians().tan()) * 1.30;
        let clamped_cal = calibrate_clamping_from_measurements(
            &base_cfg,
            &[
                (0.0, impossible_high_f),
                (4_000.0, impossible_high_f - 8_000.0),
            ],
        )
        .expect("returns PhysicallyInvalid report");
        assert_eq!(clamped_cal.status, CalibrationStatus::PhysicallyInvalid);
        assert!(!clamped_cal.accepted);
        assert!(
            clamped_cal.rms_fit_error_n > 10_000.0,
            "Physical re-evaluation MUST expose > 10 kN mismatch when mu is clamped, got {:.1} N",
            clamped_cal.rms_fit_error_n
        );
    }

    #[test]
    fn stationary_zero_rpm_crush_fails_closed_even_when_high_rpm_unloads_below_limit() {
        // Thin-walled Al6061 sleeve (OD=50, ID=46, L=35 mm):
        // Buckles at 0 rpm (S_crush(0) < 1.0) under 30 kN draw, while at 6,000 rpm
        // centrifugal unloading lowers radial force so S_crush(6000) >= 1.25.
        // Because clamping occurs at 0 rpm before spin-up, this MUST return Fail!
        let cfg = ClampingSystemConfig {
            axial_draw_force_n: 30_000.0,
            workpiece_od_mm: 50.0,
            workpiece_id_mm: 46.0,
            clamping_length_mm: 35.0,
            workpiece_material: MaterialKind::Aluminum6061,
            chuck_material: MaterialKind::AlloySteel42CrMo4,
            segment_count: 3,
            segment_mass_kg: 0.65,
            segment_cg_radius_mm: 45.0,
            workpiece_friction_mu: 0.22,
            cutting_torque_nm: 50.0,
            axial_cutting_force_n: 500.0,
            operating_rpm: 6_000.0,
            max_rpm: 12_000.0,
            friction_uncertainty_pct: 15.0,
            ..ClampingSystemConfig::default()
        };
        let rep = analyze_clamping_system(&cfg).expect("thin-wall 0-rpm crush analysis");
        // Running crush SF at 6000 rpm is >= 1.25 thanks to centrifugal unloading
        assert!(
            rep.operating_point.crush_safety_factor >= 1.25,
            "Test setup expects S_crush(6000 rpm) >= 1.25, got {:.3}",
            rep.operating_point.crush_safety_factor
        );
        // 0-rpm speed_curve point crushes/buckles (< 1.0)
        let pt0 = rep.speed_curve.first().expect("0 rpm point");
        assert!(
            pt0.crush_safety_factor < 1.0,
            "Test setup expects S_crush(0 rpm) < 1.0, got {:.3}",
            pt0.crush_safety_factor
        );
        // MUST fail closed — NEVER Pass via high-RPM centrifugal unloading!
        assert_eq!(
            rep.verdict,
            ClampingVerdict::Fail,
            "Stationary 0-rpm crush/buckling must return ClampingVerdict::Fail, got {:?} ({})",
            rep.verdict,
            rep.summary_de
        );
        assert!(!rep.passed);
        assert!(!rep.operating_envelope.has_valid_window);
        assert!(
            rep.warnings
                .iter()
                .any(|w| w.contains("0 rpm") || w.contains("0 RPM") || w.contains("Stillstand")),
            "Expected explicit stationary 0-RPM crush/buckling warning, got: {:?}",
            rep.warnings
        );
    }

    #[test]
    fn friction_uncertainty_propagates_to_cone_and_guide_and_bounds_upper_crush_envelope() {
        // 1. Grip lower bound: two configs with identical nominal static radial force & mu_wp,
        //    one with zero wedge friction vs one with real cone+guide friction.
        //    With friction_uncertainty_pct = 20%, wedge friction uncertainty MUST lower
        //    conservative_grip_safety_factor strictly below the workpiece-only bound.
        let cfg_wedge = ClampingSystemConfig {
            axial_draw_force_n: 40_000.0,
            collet_return_force_n: 0.0,
            cone_half_angle_deg: 15.0,
            cone_friction_mu: 0.12,
            guide_friction_mu: 0.10,
            workpiece_friction_mu: 0.20,
            friction_uncertainty_pct: 20.0,
            operating_rpm: 4_000.0,
            cutting_torque_nm: 100.0,
            axial_cutting_force_n: 1_000.0,
            ..ClampingSystemConfig::default()
        };
        let rep_wedge = analyze_clamping_system(&cfg_wedge).expect("wedge friction eval");
        let wp_only_cons_sf = rep_wedge.operating_point.grip_safety_factor * 0.80;
        assert!(
            rep_wedge.operating_point.conservative_grip_safety_factor < wp_only_cons_sf - 1e-3,
            "Cone/guide friction uncertainty must strictly lower conservative_grip_safety_factor ({:.4}) below workpiece-only ({:.4})",
            rep_wedge.operating_point.conservative_grip_safety_factor,
            wp_only_cons_sf
        );

        // 2. Low-friction upper-force crush envelope: nominal 0-rpm crush passes marginally
        //    (S_crush_nom(0) ~ 1.32 >= 1.25), but -25% wedge friction spikes radial clamping force
        //    above max_allowable_radial_crush_n -> MUST fail closed!
        //    Al6061 tube OD=50, ID=46, L=35 -> max_allowable_radial_crush_n ~ 49,200 N.
        //    With alpha=15 deg, mu_cone=0.14, mu_guide=0.10 -> nominal ratio = 2.189.
        //    With F_ax_eff = 21,000 N -> F_r_nom(0) = 45,970 N < 49,200 N (nominal S_crush = 1.34 >= 1.25).
        //    At -25% wedge friction (mu_cone=0.105, mu_guide=0.075) -> upper ratio = 2.523 ->
        //    F_r_upper(0) = 52,980 N > 49,200 N (S_crush_upper = 1.16 < 1.25) -> MUST FAIL!
        let cfg_upper_crush = ClampingSystemConfig {
            axial_draw_force_n: 21_000.0,
            collet_return_force_n: 0.0,
            cone_half_angle_deg: 15.0,
            cone_friction_mu: 0.14,
            guide_friction_mu: 0.10,
            workpiece_od_mm: 50.0,
            workpiece_id_mm: 46.0,
            clamping_length_mm: 35.0,
            workpiece_material: MaterialKind::Aluminum6061,
            chuck_material: MaterialKind::AlloySteel42CrMo4,
            workpiece_friction_mu: 0.25,
            cutting_torque_nm: 30.0,
            axial_cutting_force_n: 200.0,
            operating_rpm: 1_000.0,
            friction_uncertainty_pct: 25.0,
            ..ClampingSystemConfig::default()
        };
        let rep_uc = analyze_clamping_system(&cfg_upper_crush).expect("upper crush eval");
        assert!(
            rep_uc.speed_curve[0].crush_safety_factor >= 1.25,
            "Setup expects nominal 0-rpm S_crush >= 1.25, got {:.3}",
            rep_uc.speed_curve[0].crush_safety_factor
        );
        assert_eq!(
            rep_uc.verdict,
            ClampingVerdict::Fail,
            "Low-friction upper-force envelope violating crush limit must return Fail ({})",
            rep_uc.summary_de
        );
        assert!(!rep_uc.passed);

        // 3. Low-friction upper-force envelope vs max_clamping_force_n:
        //    Nominal 0-RPM static radial force stays below max_clamping_force_n, while low-friction
        //    upper-force envelope (-20% cone/guide friction) exceeds max_clamping_force_n -> MUST FAIL!
        let mut cfg_max_f = ClampingSystemConfig {
            axial_draw_force_n: 40_000.0,
            collet_return_force_n: 0.0,
            cone_half_angle_deg: 15.0,
            cone_friction_mu: 0.12,
            guide_friction_mu: 0.10,
            workpiece_friction_mu: 0.25,
            cutting_torque_nm: 60.0,
            operating_rpm: 3_000.0,
            friction_uncertainty_pct: 20.0,
            max_clamping_force_n: None,
            ..ClampingSystemConfig::default()
        };
        let rep_base = analyze_clamping_system(&cfg_max_f).expect("baseline upper force");
        assert!(rep_base.static_radial_force_upper_n > rep_base.static_radial_force_n);
        assert_eq!(rep_base.verdict, ClampingVerdict::Pass);
        // Set ceiling strictly between nominal and low-friction upper-envelope force
        let midpoint_limit =
            0.5 * (rep_base.static_radial_force_n + rep_base.static_radial_force_upper_n);
        cfg_max_f.max_clamping_force_n = Some(midpoint_limit);
        let rep_over = analyze_clamping_system(&cfg_max_f).expect("max_clamping_force_n check");
        assert_eq!(
            rep_over.verdict,
            ClampingVerdict::Fail,
            "Low-friction upper-force envelope exceeding max_clamping_force_n must Fail ({})",
            rep_over.summary_de
        );
        assert!(!rep_over.passed);
        assert!(!rep_over.operating_envelope.has_valid_window);

        // 4. Invalid max_clamping_force_n rejected cleanly
        let mut cfg_bad_f = cfg_max_f.clone();
        cfg_bad_f.max_clamping_force_n = Some(f64::NAN);
        assert!(analyze_clamping_system(&cfg_bad_f).is_err());
        cfg_bad_f.max_clamping_force_n = Some(-500.0);
        assert!(analyze_clamping_system(&cfg_bad_f).is_err());

        // 5. Analytical consistency of conservative grip envelope RPM under 3-interface uncertainty:
        //    just below max_safe_envelope_rpm passes; just above fails.
        let env_hi = rep_wedge
            .operating_envelope
            .max_safe_envelope_rpm
            .expect("valid upper envelope rpm");
        let mut cfg_below = cfg_wedge.clone();
        cfg_below.operating_rpm = (env_hi - 5.0).max(0.0);
        cfg_below.max_rpm = env_hi + 2_000.0;
        let rep_below = analyze_clamping_system(&cfg_below).expect("below envelope");
        assert_eq!(rep_below.verdict, ClampingVerdict::Pass);
        let mut cfg_above = cfg_wedge;
        cfg_above.operating_rpm = env_hi + 25.0;
        cfg_above.max_rpm = env_hi + 2_000.0;
        let rep_above = analyze_clamping_system(&cfg_above).expect("above envelope");
        assert_eq!(rep_above.verdict, ClampingVerdict::Fail);
    }

    #[test]
    fn repro_baseline_rss_pass_but_simultaneous_worst_case_fail_grip() {
        // Realistic Hainbuch TOPlus/Spanntop 3-segment collet chuck configuration where:
        // - Nominal grip SF >= 2.0 (PASS)
        // - Statistical GUM-RSS conservative_grip_safety_factor >= 2.0 (Baseline misleadingly returns Pass!)
        // - Simultaneous deterministic worst-case corner (+u on cone & guide, -u on workpiece)
        //   has SF_wc < 2.0 -> MUST NEVER return ClampingVerdict::Pass!
        let cfg = ClampingSystemConfig {
            axial_draw_force_n: 40_000.0,
            collet_return_force_n: 1_200.0,
            cone_half_angle_deg: 15.0,
            cone_friction_mu: 0.12,
            guide_friction_mu: 0.10,
            segment_count: 3,
            segment_mass_kg: 0.35,
            segment_cg_radius_mm: 42.0,
            workpiece_od_mm: 40.0,
            workpiece_id_mm: 0.0,
            clamping_length_mm: 35.0,
            workpiece_material: MaterialKind::AlloySteel42CrMo4,
            chuck_material: MaterialKind::AlloySteel42CrMo4,
            workpiece_friction_mu: 0.18,
            cutting_torque_nm: 96.0,
            axial_cutting_force_n: 1_500.0,
            delta_temp_c: 0.0,
            operating_rpm: 6_000.0,
            max_rpm: 12_000.0,
            min_safety_factor: 2.0,
            friction_uncertainty_pct: 20.0,
            ..ClampingSystemConfig::default()
        };
        let rep = analyze_clamping_system(&cfg).expect("clamping analysis");

        // Independent exact simultaneous worst-case corner calculation:
        // mu_c_max = 0.144, mu_g_max = 0.120, mu_w_min = 0.144 at 6,000 rpm.
        let alpha = 15.0_f64.to_radians();
        let w_wc = (1.0 / (alpha + 0.144_f64.atan()).tan()) - 0.120;
        let omega = 2.0 * PI * 6_000.0 / 60.0;
        let f_cf = 3.0 * 0.35 * 0.042 * omega * omega;
        let f_r_wc = (38_800.0 * w_wc - f_cf).max(0.0);
        let demand = (96.0_f64 / 0.02).hypot(1_500.0);
        let sf_wc_exact = (0.144 * f_r_wc) / demand;

        eprintln!(
            "[REPRO GRIP] SF_nom={:.4} | SF_gum_rss={:.4} | SF_wc={:.4} (exact={:.4}) | verdict={:?} | gum_rss_verdict={:?} | wc_passed={} | rss_pass_wc_fail={}",
            rep.operating_point.grip_safety_factor,
            rep.gum_rss_grip_safety_factor,
            rep.worst_case_grip_safety_factor,
            sf_wc_exact,
            rep.verdict,
            rep.gum_rss_verdict,
            rep.worst_case_passed,
            rep.rss_pass_but_worst_case_fail
        );
        assert!(rep.operating_point.grip_safety_factor >= 2.0);
        assert!(rep.gum_rss_grip_safety_factor >= 2.0);
        assert!(rep.gum_rss_grip_passed);
        assert_eq!(rep.gum_rss_verdict, ClampingVerdict::Pass);
        assert!(sf_wc_exact < 2.0);
        assert!((rep.worst_case_grip_safety_factor - sf_wc_exact).abs() < 1e-12);
        assert!(!rep.worst_case_grip_passed);
        assert!(!rep.worst_case_passed);
        assert!(rep.rss_pass_but_worst_case_fail);
        assert_eq!(
            rep.verdict,
            ClampingVerdict::Fail,
            "Simultaneous worst-case grip failure (SF_wc={sf_wc_exact:.4} < 2.0) MUST return Fail even though GUM-RSS ({:.4}) >= 2.0!",
            rep.gum_rss_grip_safety_factor
        );
        assert!(!rep.passed);
        assert!(
            rep.worst_case_max_safe_rpm.expect("wc rpm") < cfg.operating_rpm
                && cfg.operating_rpm < rep.gum_rss_max_safe_rpm.expect("rss rpm")
                && rep.gum_rss_max_safe_rpm.expect("rss rpm") < rep.estimated_grip_limit_rpm
        );
        assert!(
            rep.warnings
                .iter()
                .any(|w| w.contains("GUM-RSS") && w.contains("WORST-CASE")),
            "Expected explicit diagnostic warning contrasting GUM-RSS vs Worst-Case: {:?}",
            rep.warnings
        );
    }

    #[test]
    fn repro_rss_pass_but_simultaneous_worst_case_fail_crush_and_force_limit() {
        // 1. Crush-limited RSS-Pass / Simultaneous Worst-Case Fail on thin-walled Al6061 tube:
        //    Nominal S_crush >= 1.25 AND statistical GUM-RSS S_crush >= 1.25 (quadrature sum),
        //    but simultaneous -15% cone/guide friction + +6% drawbar surge + +15 K thermal expansion
        //    drives S_crush_wc < 1.25 -> MUST return ClampingVerdict::Fail!
        let cfg_crush = ClampingSystemConfig {
            axial_draw_force_n: 18_500.0,
            collet_return_force_n: 0.0,
            cone_half_angle_deg: 15.0,
            cone_friction_mu: 0.14,
            guide_friction_mu: 0.10,
            workpiece_od_mm: 50.0,
            workpiece_id_mm: 46.0, // 2 mm thin Al6061 tube
            clamping_length_mm: 35.0,
            workpiece_material: MaterialKind::Aluminum6061,
            chuck_material: MaterialKind::AlloySteel42CrMo4,
            workpiece_friction_mu: 0.25,
            cutting_torque_nm: 25.0,
            axial_cutting_force_n: 200.0,
            delta_temp_c: 0.0,
            operating_rpm: 1_500.0,
            max_rpm: 8_000.0,
            min_safety_factor: 2.0,
            friction_uncertainty_pct: 15.0,
            drawbar_force_uncertainty_pct: Some(6.0),
            temp_uncertainty_c: Some(15.0),
            ..ClampingSystemConfig::default()
        };
        let rep_crush = analyze_clamping_system(&cfg_crush).expect("crush rss vs wc analysis");
        eprintln!(
            "[REPRO CRUSH] F_r0_nom={:.1} N | F_r0_rss={:.1} N (S_crush_rss={:.4}) | F_r0_wc={:.1} N (S_crush_wc={:.4}) | gum_rss_verdict={:?} | verdict={:?}",
            rep_crush.static_radial_force_n,
            rep_crush.gum_rss_static_radial_force_upper_n,
            rep_crush.gum_rss_crush_safety_factor,
            rep_crush.worst_case_static_radial_force_n,
            rep_crush.worst_case_crush_safety_factor,
            rep_crush.gum_rss_verdict,
            rep_crush.verdict
        );
        assert!(rep_crush.speed_curve[0].crush_safety_factor >= 1.25);
        assert!(rep_crush.gum_rss_crush_safety_factor >= 1.25);
        assert!(rep_crush.gum_rss_crush_passed);
        assert_eq!(rep_crush.gum_rss_verdict, ClampingVerdict::Pass);
        assert!(rep_crush.worst_case_grip_passed);
        assert!(rep_crush.worst_case_crush_safety_factor < 1.25);
        assert!(!rep_crush.worst_case_crush_passed);
        assert!(!rep_crush.worst_case_passed);
        assert!(rep_crush.rss_pass_but_worst_case_fail);
        assert_eq!(rep_crush.verdict, ClampingVerdict::Fail);
        assert!(!rep_crush.passed);
        assert!(!rep_crush.operating_envelope.has_valid_window);

        // 2. Manufacturer max_clamping_force_n RSS-Pass / Simultaneous Worst-Case Fail:
        //    Ceiling placed strictly between GUM-RSS upper 0-RPM force and simultaneous worst-case 0-RPM force.
        let mut cfg_force = ClampingSystemConfig {
            axial_draw_force_n: 40_000.0,
            collet_return_force_n: 1_200.0,
            cone_half_angle_deg: 15.0,
            cone_friction_mu: 0.12,
            guide_friction_mu: 0.10,
            workpiece_friction_mu: 0.25,
            cutting_torque_nm: 60.0,
            axial_cutting_force_n: 1_000.0,
            operating_rpm: 3_000.0,
            friction_uncertainty_pct: 20.0,
            drawbar_force_uncertainty_pct: Some(5.0),
            max_clamping_force_n: None,
            ..ClampingSystemConfig::default()
        };
        let rep_base = analyze_clamping_system(&cfg_force).expect("base force limit");
        assert_eq!(rep_base.verdict, ClampingVerdict::Pass);
        assert!(
            rep_base.worst_case_static_radial_force_n
                > rep_base.gum_rss_static_radial_force_upper_n
        );
        let limit_between = 0.5
            * (rep_base.gum_rss_static_radial_force_upper_n
                + rep_base.worst_case_static_radial_force_n);
        cfg_force.max_clamping_force_n = Some(limit_between);
        let rep_fl = analyze_clamping_system(&cfg_force).expect("force limit rss vs wc");
        eprintln!(
            "[REPRO FORCE-LIMIT] F_r0_nom={:.1} N | F_r0_rss={:.1} N | limit={:.1} N | F_r0_wc={:.1} N | gum_rss_verdict={:?} | verdict={:?}",
            rep_fl.static_radial_force_n,
            rep_fl.gum_rss_static_radial_force_upper_n,
            limit_between,
            rep_fl.worst_case_static_radial_force_n,
            rep_fl.gum_rss_verdict,
            rep_fl.verdict
        );
        assert_eq!(rep_fl.gum_rss_verdict, ClampingVerdict::Pass);
        assert!(rep_fl.gum_rss_crush_passed);
        assert!(rep_fl.worst_case_grip_passed);
        assert!(rep_fl.worst_case_crush_passed);
        assert!(!rep_fl.worst_case_force_limit_passed);
        assert!(!rep_fl.worst_case_passed);
        assert!(rep_fl.rss_pass_but_worst_case_fail);
        assert_eq!(rep_fl.verdict, ClampingVerdict::Fail);
        assert!(!rep_fl.passed);
    }

    #[test]
    fn analytical_worst_case_matches_exhaustive_2_to_k_corner_grid_within_1e_9() {
        // Exhaustive 2^6 = 64 corner sweep across (mu_w, mu_c, mu_g, F_ax, delta_T, rpm)
        // for 3 distinct thermal/elasticity regimes:
        //   1. Al6061 hollow tube in Steel chuck (k_th > 0 + positive preload sensitivity)
        //   2. Steel hollow tube in Al6061 chuck (k_th < 0: hot loses grip, cold raises crush)
        //   3. Steel solid bar in Steel chuck with negative thermal preload sensitivity
        let cases: [(&str, ClampingSystemConfig); 3] = [
            (
                "Al6061-tube-in-Steel (k_th > 0)",
                ClampingSystemConfig {
                    axial_draw_force_n: 28_000.0,
                    collet_return_force_n: 1_200.0,
                    cone_half_angle_deg: 15.0,
                    cone_friction_mu: 0.12,
                    guide_friction_mu: 0.09,
                    segment_count: 3,
                    segment_mass_kg: 0.32,
                    segment_cg_radius_mm: 40.0,
                    workpiece_od_mm: 50.0,
                    workpiece_id_mm: 40.0,
                    clamping_length_mm: 35.0,
                    workpiece_material: MaterialKind::Aluminum6061,
                    chuck_material: MaterialKind::AlloySteel42CrMo4,
                    workpiece_friction_mu: 0.22,
                    cutting_torque_nm: 65.0,
                    axial_cutting_force_n: 1_200.0,
                    delta_temp_c: 15.0,
                    operating_rpm: 4_500.0,
                    max_rpm: 12_000.0,
                    friction_uncertainty_pct: 20.0,
                    drawbar_force_uncertainty_pct: Some(7.5),
                    temp_uncertainty_c: Some(20.0),
                    thermal_preload_sensitivity_n_per_c: Some(85.0),
                    rpm_uncertainty_pct: Some(5.0),
                    ..ClampingSystemConfig::default()
                },
            ),
            (
                "Steel-tube-in-Al6061 (k_th < 0)",
                ClampingSystemConfig {
                    axial_draw_force_n: 36_000.0,
                    collet_return_force_n: 1_000.0,
                    cone_half_angle_deg: 14.0,
                    cone_friction_mu: 0.11,
                    guide_friction_mu: 0.08,
                    segment_count: 6,
                    segment_mass_kg: 0.18,
                    segment_cg_radius_mm: 38.0,
                    workpiece_od_mm: 44.0,
                    workpiece_id_mm: 34.0,
                    clamping_length_mm: 32.0,
                    workpiece_material: MaterialKind::AlloySteel42CrMo4,
                    chuck_material: MaterialKind::Aluminum6061,
                    workpiece_friction_mu: 0.19,
                    cutting_torque_nm: 90.0,
                    axial_cutting_force_n: 1_500.0,
                    delta_temp_c: 25.0,
                    operating_rpm: 5_500.0,
                    max_rpm: 12_000.0,
                    friction_uncertainty_pct: 18.0,
                    drawbar_force_uncertainty_pct: Some(5.0),
                    temp_uncertainty_c: Some(10.0),
                    thermal_preload_sensitivity_n_per_c: None,
                    rpm_uncertainty_pct: Some(4.0),
                    ..ClampingSystemConfig::default()
                },
            ),
            (
                "Steel-bar-in-Steel (negative preload sensitivity)",
                ClampingSystemConfig {
                    axial_draw_force_n: 42_000.0,
                    collet_return_force_n: 1_500.0,
                    cone_half_angle_deg: 16.0,
                    cone_friction_mu: 0.13,
                    guide_friction_mu: 0.10,
                    segment_count: 3,
                    segment_mass_kg: 0.40,
                    segment_cg_radius_mm: 44.0,
                    workpiece_od_mm: 38.0,
                    workpiece_id_mm: 0.0,
                    clamping_length_mm: 30.0,
                    workpiece_material: MaterialKind::AlloySteel42CrMo4,
                    chuck_material: MaterialKind::AlloySteel42CrMo4,
                    workpiece_friction_mu: 0.17,
                    cutting_torque_nm: 85.0,
                    axial_cutting_force_n: 1_800.0,
                    delta_temp_c: -10.0,
                    operating_rpm: 5_000.0,
                    max_rpm: 12_000.0,
                    friction_uncertainty_pct: 22.0,
                    drawbar_force_uncertainty_pct: Some(6.0),
                    temp_uncertainty_c: Some(15.0),
                    thermal_preload_sensitivity_n_per_c: Some(-120.0),
                    rpm_uncertainty_pct: Some(3.0),
                    ..ClampingSystemConfig::default()
                },
            ),
        ];

        for (name, cfg) in &cases {
            let rep = analyze_clamping_system(cfg).expect("analytical worst-case report");
            let u_f = cfg.friction_uncertainty_pct / 100.0;
            let u_d = cfg.drawbar_force_uncertainty_pct.unwrap_or(0.0) / 100.0;
            let u_t = cfg.temp_uncertainty_c.unwrap_or(0.0);
            let u_r = cfg.rpm_uncertainty_pct.unwrap_or(0.0) / 100.0;

            let mu_w_vals = [
                cfg.workpiece_friction_mu * (1.0 - u_f),
                cfg.workpiece_friction_mu * (1.0 + u_f),
            ];
            let mu_c_vals = [
                cfg.cone_friction_mu * (1.0 - u_f),
                cfg.cone_friction_mu * (1.0 + u_f),
            ];
            let mu_g_vals = [
                cfg.guide_friction_mu * (1.0 - u_f),
                cfg.guide_friction_mu * (1.0 + u_f),
            ];
            let f_ax_vals = [
                cfg.axial_draw_force_n * (1.0 - u_d),
                cfg.axial_draw_force_n * (1.0 + u_d),
            ];
            let dt_vals = [
                (cfg.delta_temp_c - u_t).min(0.0),
                (cfg.delta_temp_c + u_t).max(0.0),
            ];
            let rpm_vals = [0.0, cfg.operating_rpm * (1.0 + u_r)];

            // Independent textbook physics evaluation on all 64 corners
            let alpha = cfg.cone_half_angle_deg.to_radians();
            let b = cfg.workpiece_od_mm * 0.5;
            let a = cfg.workpiece_id_mm * 0.5;
            let b2 = b * b;
            let a2 = a * a;
            let e_wp = cfg.workpiece_material.youngs_modulus_mpa();
            let nu_wp = cfg.workpiece_material.poissons_ratio();
            let yield_wp = cfg.workpiece_material.yield_strength_mpa();
            let area = 2.0 * PI * b * cfg.clamping_length_mm;
            let lame_outer = ((b2 + a2) / (b2 - a2) - nu_wp).max(1e-6);
            let c_wp = lame_outer / (2.0 * PI * cfg.clamping_length_mm * e_wp);
            let c_ch = 1.0 / cfg.chuck_radial_stiffness_n_mm;
            let k_th = ((cfg.workpiece_material.thermal_expansion_per_k()
                - cfg.chuck_material.thermal_expansion_per_k())
                * b)
                / (c_wp + c_ch)
                + cfg.thermal_preload_sensitivity_n_per_c.unwrap_or(0.0);
            let k_cf = (cfg.segment_count as f64)
                * cfg.segment_mass_kg
                * (cfg.segment_cg_radius_mm * 1.0e-3);
            let demand = (cfg.cutting_torque_nm / (b * 1.0e-3)).hypot(cfg.axial_cutting_force_n);
            let lame_stress = if a > 1e-6 { 2.0 * b2 / (b2 - a2) } else { 1.0 };
            let p_cr_opt = if a > 1e-6 && (b - a) / (0.5 * (a + b)) < 0.25 {
                Some((e_wp / (4.0 * (1.0 - nu_wp * nu_wp))) * ((b - a) / (0.5 * (a + b))).powi(3))
            } else {
                None
            };

            let mut bf_min_grip_sf = f64::INFINITY;
            let mut bf_min_radial_n = f64::INFINITY;
            let mut bf_max_radial_n = f64::NEG_INFINITY;
            let mut bf_min_crush_sf = f64::INFINITY;
            let mut corner_count = 0usize;

            for &mu_w in &mu_w_vals {
                for &mu_c in &mu_c_vals {
                    for &mu_g in &mu_g_vals {
                        let w = ((1.0 / (alpha + mu_c.atan()).tan()) - mu_g).max(0.0);
                        for &f_ax in &f_ax_vals {
                            let f_ax_eff = (f_ax - cfg.collet_return_force_n).max(0.0);
                            for &dt in &dt_vals {
                                let f_r0 = (f_ax_eff * w + k_th * dt).max(0.0);
                                for &rpm in &rpm_vals {
                                    corner_count += 1;
                                    let omega = 2.0 * PI * rpm / 60.0;
                                    let f_r = (f_r0 - k_cf * omega * omega).max(0.0);
                                    let grip_sf = (mu_w * f_r) / demand;
                                    let p = f_r / area;
                                    let sf_y = if p * lame_stress > 1e-9 {
                                        yield_wp / (p * lame_stress)
                                    } else {
                                        999.0
                                    };
                                    let sf_b = match p_cr_opt {
                                        Some(p_cr) if p > 1e-9 => p_cr / p,
                                        _ => 999.0,
                                    };
                                    let crush_sf = sf_y.min(sf_b);

                                    bf_min_grip_sf = bf_min_grip_sf.min(grip_sf);
                                    bf_min_radial_n = bf_min_radial_n.min(f_r);
                                    bf_max_radial_n = bf_max_radial_n.max(f_r);
                                    bf_min_crush_sf = bf_min_crush_sf.min(crush_sf);
                                }
                            }
                        }
                    }
                }
            }
            assert_eq!(corner_count, 64);

            let rel_err = |a: f64, b: f64| -> f64 { (a - b).abs() / b.abs().max(1e-12) };
            let e_grip = rel_err(rep.worst_case_grip_safety_factor, bf_min_grip_sf);
            let e_rmin = rel_err(rep.worst_case_min_radial_force_n, bf_min_radial_n);
            let e_rmax = rel_err(rep.worst_case_static_radial_force_n, bf_max_radial_n);
            let e_crush = rel_err(rep.worst_case_crush_safety_factor, bf_min_crush_sf);
            eprintln!(
                "[2^6 SWEEP {name}] corners={corner_count} | err(grip={e_grip:.2e}, F_min={e_rmin:.2e}, F_max={e_rmax:.2e}, crush={e_crush:.2e}) | SF_wc={:.4} vs SF_rss={:.4} vs SF_nom={:.4}",
                rep.worst_case_grip_safety_factor,
                rep.gum_rss_grip_safety_factor,
                rep.operating_point.grip_safety_factor
            );
            assert!(
                e_grip < 1e-9,
                "{name}: grip SF mismatch rel_err={e_grip:.3e}"
            );
            assert!(
                e_rmin < 1e-9,
                "{name}: min radial force mismatch rel_err={e_rmin:.3e}"
            );
            assert!(
                e_rmax < 1e-9,
                "{name}: max static radial force mismatch rel_err={e_rmax:.3e}"
            );
            assert!(
                e_crush < 1e-9,
                "{name}: crush SF mismatch rel_err={e_crush:.3e}"
            );

            // Verify analytical worst_case_max_safe_rpm reproduces exact min_safety_factor
            if let Some(wc_rpm) = rep.worst_case_max_safe_rpm {
                let mut at_limit = cfg.clone();
                at_limit.operating_rpm = wc_rpm;
                at_limit.max_rpm = wc_rpm.max(cfg.max_rpm) + 1_000.0;
                let rep_lim = analyze_clamping_system(&at_limit).expect("eval at wc_max_rpm");
                let e_rpm_sf =
                    rel_err(rep_lim.worst_case_grip_safety_factor, cfg.min_safety_factor);
                assert!(
                    e_rpm_sf < 1e-9,
                    "{name}: at worst_case_max_safe_rpm={wc_rpm:.3}, SF_wc={:.9} != S_min={:.9}",
                    rep_lim.worst_case_grip_safety_factor,
                    cfg.min_safety_factor
                );
            }
        }
    }

    #[test]
    fn positive_control_properly_sized_hainbuch_passes_both_gum_rss_and_worst_case_and_serde_backcompat(
    ) {
        // Properly sized Hainbuch clamping system with full uncertainty tolerances:
        let cfg = ClampingSystemConfig {
            axial_draw_force_n: 48_000.0,
            collet_return_force_n: 1_200.0,
            cone_half_angle_deg: 15.0,
            cone_friction_mu: 0.10,
            guide_friction_mu: 0.08,
            workpiece_od_mm: 40.0,
            workpiece_id_mm: 20.0,
            clamping_length_mm: 35.0,
            workpiece_material: MaterialKind::AlloySteel42CrMo4,
            chuck_material: MaterialKind::AlloySteel42CrMo4,
            workpiece_friction_mu: 0.22,
            cutting_torque_nm: 100.0,
            axial_cutting_force_n: 1_500.0,
            delta_temp_c: 15.0,
            operating_rpm: 5_000.0,
            max_rpm: 12_000.0,
            min_safety_factor: 2.0,
            manufacturer_max_rpm: Some(8_000.0),
            max_clamping_force_n: Some(180_000.0),
            friction_uncertainty_pct: 15.0,
            drawbar_force_uncertainty_pct: Some(5.0),
            temp_uncertainty_c: Some(15.0),
            thermal_preload_sensitivity_n_per_c: Some(60.0),
            rpm_uncertainty_pct: Some(2.0),
            ..ClampingSystemConfig::default()
        };
        let rep = analyze_clamping_system(&cfg).expect("positive control");
        eprintln!(
            "[POSITIVE CONTROL] SF_wc={:.4} < SF_rss={:.4} < SF_nom={:.4} | S_crush_wc={:.4} < S_crush_rss={:.4} | RPM_wc={:.1} < RPM_rss={:.1} < RPM_nom={:.1} | verdict={:?}",
            rep.worst_case_grip_safety_factor,
            rep.gum_rss_grip_safety_factor,
            rep.operating_point.grip_safety_factor,
            rep.worst_case_crush_safety_factor,
            rep.gum_rss_crush_safety_factor,
            rep.worst_case_max_safe_rpm.unwrap_or(0.0),
            rep.gum_rss_max_safe_rpm.unwrap_or(0.0),
            rep.estimated_grip_limit_rpm,
            rep.verdict
        );
        assert_eq!(rep.verdict, ClampingVerdict::Pass);
        assert!(rep.passed);
        assert_eq!(rep.gum_rss_verdict, ClampingVerdict::Pass);
        assert!(rep.gum_rss_grip_passed);
        assert!(rep.gum_rss_crush_passed);
        assert!(rep.worst_case_passed);
        assert!(rep.worst_case_grip_passed);
        assert!(rep.worst_case_crush_passed);
        assert!(rep.worst_case_force_limit_passed);
        assert!(!rep.rss_pass_but_worst_case_fail);
        assert!(rep.operating_envelope.has_valid_window);
        // Transparent strict margin ordering: SF_worst_case < SF_gum_rss < SF_nominal
        assert!(rep.worst_case_grip_safety_factor >= 2.0);
        assert!(rep.worst_case_grip_safety_factor < rep.gum_rss_grip_safety_factor);
        assert!(rep.gum_rss_grip_safety_factor < rep.operating_point.grip_safety_factor);
        assert!(rep.worst_case_crush_safety_factor < rep.gum_rss_crush_safety_factor);
        assert!(
            rep.worst_case_max_safe_rpm.expect("wc rpm")
                < rep.gum_rss_max_safe_rpm.expect("rss rpm")
                && rep.gum_rss_max_safe_rpm.expect("rss rpm") < rep.estimated_grip_limit_rpm
        );

        // Serde backwards compatibility: legacy JSON without new optional tolerance fields
        let legacy_json = r#"{"axial_draw_force_n":42000.0,"operating_rpm":5000.0}"#;
        let parsed: ClampingSystemConfig =
            serde_json::from_str(legacy_json).expect("legacy JSON must deserialize cleanly");
        assert_eq!(parsed.axial_draw_force_n, 42_000.0);
        assert!(parsed.drawbar_force_uncertainty_pct.is_none());
        assert!(parsed.temp_uncertainty_c.is_none());
        assert!(parsed.thermal_preload_sensitivity_n_per_c.is_none());
        assert!(parsed.rpm_uncertainty_pct.is_none());
        assert!(analyze_clamping_system(&parsed).is_ok());

        // Validation rejects invalid new tolerance inputs cleanly
        let mut bad = cfg.clone();
        bad.drawbar_force_uncertainty_pct = Some(60.0);
        assert!(analyze_clamping_system(&bad).is_err());
        bad.drawbar_force_uncertainty_pct = None;
        bad.temp_uncertainty_c = Some(-5.0);
        assert!(analyze_clamping_system(&bad).is_err());
        bad.temp_uncertainty_c = None;
        bad.thermal_preload_sensitivity_n_per_c = Some(f64::NAN);
        assert!(analyze_clamping_system(&bad).is_err());
        bad.thermal_preload_sensitivity_n_per_c = None;
        bad.rpm_uncertainty_pct = Some(30.0);
        assert!(analyze_clamping_system(&bad).is_err());
    }
}
