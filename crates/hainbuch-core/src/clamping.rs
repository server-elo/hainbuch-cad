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
    /// Relative uncertainty (+/- %) on workpiece clamping friction coefficient `mu_wp` (default `15%`).
    #[serde(default = "default_friction_uncertainty_pct")]
    pub friction_uncertainty_pct: f64,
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
            friction_uncertainty_pct: default_friction_uncertainty_pct(),
        }
    }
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
    /// Conservative lower-bound grip safety factor accounting for `-friction_uncertainty_pct`.
    #[serde(default)]
    pub conservative_grip_safety_factor: f64,
    pub crush_safety_factor: f64,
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
    /// Minimum permissible RPM (can be > 0 for thin-walled tubes that crush statically at 0 rpm).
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

/// Complete nonlinear clamping force & speed-curve engineering report.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ClampingAnalysisReport {
    pub verdict: ClampingVerdict,
    pub passed: bool,
    pub wedge_amplification_ratio: f64,
    pub ideal_wedge_ratio: f64,
    pub wedge_efficiency_pct: f64,
    pub is_self_locking: bool,
    pub static_radial_force_n: f64,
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
    /// Analytical centrifugal grip-loss speed limit ONLY (does NOT include manufacturer rating or resonances!).
    #[serde(alias = "max_safe_rpm")]
    pub estimated_grip_limit_rpm: f64,
    /// Optional manufacturer chuck nameplate maximum speed limit in RPM.
    #[serde(default)]
    pub manufacturer_max_rpm: Option<f64>,
    /// Joint operating window incorporating grip safety, workpiece Lamé yield, and nameplate rating.
    pub operating_envelope: ClampingOperatingEnvelope,
    pub zero_force_rpm: f64,
    pub clamping_force_loss_at_op_pct: f64,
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
    if !cfg.friction_uncertainty_pct.is_finite()
        || cfg.friction_uncertainty_pct < 0.0
        || cfg.friction_uncertainty_pct >= 80.0
    {
        return Err("friction_uncertainty_pct muss im Bereich [0, 80)% liegen.".into());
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

    let ideal_wedge_ratio = 1.0 / alpha_rad.tan();
    let denom = (alpha_rad + rho_cone).tan();
    let raw_ratio = if denom > 1e-9 {
        (1.0 / denom) - cfg.guide_friction_mu
    } else {
        0.0
    };
    let wedge_amplification_ratio = raw_ratio.max(0.0);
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

    // 3. Differential thermal expansion shift
    let alpha_wp = cfg.workpiece_material.thermal_expansion_per_k();
    let alpha_chuck = cfg.chuck_material.thermal_expansion_per_k();
    let delta_r_th_mm = (alpha_wp - alpha_chuck) * b * cfg.delta_temp_c;
    let thermal_radial_interference_um = delta_r_th_mm * 1_000.0;
    let thermal_radial_shift_n = delta_r_th_mm / (c_wp_mm_per_n + c_chuck_mm_per_n);
    if thermal_radial_shift_n < -0.10 * static_radial_force_n.max(1.0) {
        warnings.push(format!(
            "Thermischer Spannkraftverlust von {:.0} N bei dT={:+.1} K ({} in {}).",
            -thermal_radial_shift_n,
            cfg.delta_temp_c,
            cfg.workpiece_material.name(),
            cfg.chuck_material.name()
        ));
    }

    // 4. Cutting demand at workpiece clamping radius
    let radius_m = b * 1.0e-3;
    let tangential_cutting_n = if radius_m > 1e-9 {
        cfg.cutting_torque_nm / radius_m
    } else {
        0.0
    };
    let resultant_cutting_friction_demand_n = (tangential_cutting_n * tangential_cutting_n
        + cfg.axial_cutting_force_n * cfg.axial_cutting_force_n)
        .sqrt();
    let mu_unc_factor = (1.0 - cfg.friction_uncertainty_pct / 100.0).max(0.2);
    let mu_wp_conservative = cfg.workpiece_friction_mu * mu_unc_factor;
    let required_radial_force_n =
        cfg.min_safety_factor * resultant_cutting_friction_demand_n / cfg.workpiece_friction_mu;
    let required_radial_force_conservative_n =
        cfg.min_safety_factor * resultant_cutting_friction_demand_n / mu_wp_conservative;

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

    // Centrifugal coefficient K_cf such that F_cf(omega) = K_cf * omega^2
    let k_cf_n_s2 =
        (cfg.segment_count as f64) * cfg.segment_mass_kg * (cfg.segment_cg_radius_mm * 1.0e-3);
    let base_radial_n = (static_radial_force_n + thermal_radial_shift_n).max(0.0);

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
        let conservative_grip_safety_factor = grip_safety_factor * mu_unc_factor;
        let yield_safety_factor = if von_mises_mpa > 1e-9 {
            yield_wp / von_mises_mpa
        } else {
            999.0
        };
        let buckling_safety_factor = match thin_wall_buckling_p_cr_mpa {
            Some(p_cr) if contact_pressure_mpa > 1e-9 => p_cr / contact_pressure_mpa,
            _ => 999.0,
        };
        let crush_safety_factor = yield_safety_factor.min(buckling_safety_factor);
        let within_mfg_limit = cfg.manufacturer_max_rpm.is_none_or(|lim| rpm <= lim);
        let eff_grip_sf = if cfg.friction_uncertainty_pct > 0.0 {
            conservative_grip_safety_factor
        } else {
            grip_safety_factor
        };
        let safe =
            eff_grip_sf >= cfg.min_safety_factor && crush_safety_factor >= 1.25 && within_mfg_limit;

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
            crush_safety_factor,
            safe,
        }
    };

    // 5. Analytical centrifugal grip limit, crush lower-RPM bound, and unified operating envelope.
    //    Use `Option<f64>` (`None` when static 0 rpm clamping cannot meet required grip force)
    //    so statically infeasible setups NEVER produce a fake `[0..0] rpm` valid window!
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
    let conservative_grip_limit_opt =
        if base_radial_n < required_radial_force_conservative_n || base_radial_n <= 0.0 {
            None
        } else if k_cf_n_s2 <= 1e-12 {
            Some(cfg.max_rpm)
        } else {
            let omega_c = ((base_radial_n - required_radial_force_conservative_n) / k_cf_n_s2)
                .max(0.0)
                .sqrt();
            Some((omega_c * 60.0 / (2.0 * PI)).max(0.0))
        };
    let estimated_grip_limit_rpm = grip_limit_opt.unwrap_or(0.0);
    let conservative_grip_limit_rpm = conservative_grip_limit_opt.unwrap_or(0.0);

    let min_crush_safe_rpm = if base_radial_n <= max_allowable_radial_crush_n {
        Some(0.0)
    } else if k_cf_n_s2 <= 1e-12 {
        None
    } else {
        let omega_min = ((base_radial_n - max_allowable_radial_crush_n) / k_cf_n_s2).sqrt();
        Some((omega_min * 60.0 / (2.0 * PI)).max(0.0))
    };

    // Bound upper operating-envelope speed conservatively by friction uncertainty whenever
    // `friction_uncertainty_pct > 0`, as well as manufacturer speed limits.
    let (effective_grip_opt, grip_limiter_label) = if cfg.friction_uncertainty_pct > 0.0 {
        (
            conservative_grip_limit_opt,
            "Konservative Fliehkraft-Griffsicherheit (S_grip inkl. Reibunsicherheit)".to_string(),
        )
    } else {
        (
            grip_limit_opt,
            "Fliehkraft-Griffsicherheit (S_grip)".to_string(),
        )
    };
    let (upper_bound_opt, limiting_factor) = match effective_grip_opt {
        Some(grip_hi) => match cfg.manufacturer_max_rpm {
            Some(mfg) if mfg < grip_hi => (
                Some(mfg),
                "Hersteller-Grenzdrehzahl (Typenschild)".to_string(),
            ),
            _ => (Some(grip_hi), grip_limiter_label),
        },
        None => (
            None,
            "Statische Spannkraft unzureichend (S_grip < Ziel bei 0 rpm)".to_string(),
        ),
    };
    let (min_safe_rpm, max_safe_envelope_rpm, has_valid_window, env_limiter) =
        match (min_crush_safe_rpm, upper_bound_opt) {
            (Some(lo), Some(hi)) if lo <= hi && base_radial_n > 0.0 => {
                (Some(lo), Some(hi), true, limiting_factor)
            }
            (_, None) => (None, None, false, limiting_factor),
            _ => (
                None,
                None,
                false,
                "Werkstueck-Quetsch-/Beulgrenze / kein gueltiges Betriebsfenster".to_string(),
            ),
        };
    let manufacturer_limit_exceeded = cfg
        .manufacturer_max_rpm
        .is_some_and(|lim| cfg.operating_rpm > lim);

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

    if manufacturer_limit_exceeded {
        if let Some(mfg) = cfg.manufacturer_max_rpm {
            warnings.push(format!(
                "KEINE BETRIEBSFREIGABE: Betriebsdrehzahl {:.0} rpm ueberschreitet Hersteller-Grenzdrehzahl {:.0} rpm.",
                cfg.operating_rpm, mfg
            ));
        }
    }
    if operating_point.grip_safety_factor < cfg.min_safety_factor {
        warnings.push(format!(
            "Spannsicherheit bei {:.0} rpm zu gering: S_grip={:.2} < S_min={:.2} (geschaetztes Fliehkraft-Grifflimit: {:.0} rpm).",
            cfg.operating_rpm,
            operating_point.grip_safety_factor,
            cfg.min_safety_factor,
            estimated_grip_limit_rpm
        ));
    } else if cfg.friction_uncertainty_pct > 0.0
        && operating_point.conservative_grip_safety_factor < cfg.min_safety_factor
    {
        warnings.push(format!(
            "Reibwert-Unsicherheit (±{:.0}%): konservative Griffsicherheit S_grip_min={:.2} < S_min={:.2} (konservatives Grifflimit {:.0} rpm).",
            cfg.friction_uncertainty_pct,
            operating_point.conservative_grip_safety_factor,
            cfg.min_safety_factor,
            conservative_grip_limit_rpm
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

    let passed = operating_point.safe
        && has_valid_window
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
        disclaimer_de: "Analytische Vorberechnung ersetzt keine Hersteller-Drehzahlfreigabe oder reale Spannkraftmessung (DIN 6386 / ISO 16156).".into(),
    };

    let env_txt = match (min_safe_rpm, max_safe_envelope_rpm) {
        (Some(lo), Some(hi)) => format!("[{lo:.0}..{hi:.0}] rpm"),
        _ => "kein gueltiges Fenster".to_string(),
    };
    let summary_de = format!(
        "{}: F_r(0)={:.1} kN -> F_r({:.0} rpm)={:.1} kN (-{:.1}% Fliehkraft), M_max={:.0} Nm, S_grip={:.2}, S_crush={:.2}, Betriebsfenster={}, Grifflimit={:.0} rpm, Lame-Einfall={:.1} um.",
        if passed { "PASS" } else { "FAIL" },
        base_radial_n / 1000.0,
        cfg.operating_rpm,
        operating_point.effective_radial_force_n / 1000.0,
        clamping_force_loss_at_op_pct,
        operating_point.transmittable_torque_nm,
        operating_point.grip_safety_factor,
        operating_point.crush_safety_factor,
        env_txt,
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
}
