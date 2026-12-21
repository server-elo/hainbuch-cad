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
use hainbuch_kernel::{InertiaTensor, MassProperties};
use serde::{Deserialize, Serialize};
use std::f64::consts::PI;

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
    /// Predicted synchronous 1X unbalance radial orbit amplitude at `operating_rpm` in `µm`.
    #[serde(default)]
    pub synchronous_orbit_amplitude_um: f64,
    pub critical_speeds: Vec<CriticalSpeedCrossing>,
    pub speed_points: Vec<CampbellSpeedPoint>,
    pub warnings: Vec<String>,
    pub summary_de: String,
}

/// Coupled 4-DOF gyroscopic rotor physical parameters in strict SI units (`kg`, `m`, `N`, `rad/s`).
#[derive(Clone, Copy)]
struct RotorSi {
    m: f64,
    ip: f64,
    it: f64,
    k11: f64,
    k12: f64,
    k22: f64,
}

impl RotorSi {
    /// Evaluates characteristic polynomial `P_s(omega)` for `s = +1.0` (Forward) or `s = -1.0` (Backward).
    #[inline]
    fn char_poly(&self, omega: f64, spin_omega: f64, sign: f64) -> f64 {
        let a = self.k11 - self.m * omega * omega;
        let b = self.k22 - self.it * omega * omega + sign * self.ip * spin_omega * omega;
        a * b - self.k12 * self.k12
    }

    /// Computes exact positive angular whirl frequencies `(omega1, omega2)` in rad/s for
    /// `sign = +1.0` (Forward whirl) or `sign = -1.0` (Backward whirl) at shaft speed `spin_omega`.
    fn solve_whirl_pair(&self, spin_omega: f64, sign: f64) -> (f64, f64) {
        let omega_a = (self.k11 / self.m).sqrt();

        // Decoupled case (zero overhang L == 0): exact closed-form roots!
        if self.k12.abs() <= 1e-12 * self.k11.max(1.0) {
            let disc = ((self.ip * spin_omega).powi(2) + 4.0 * self.it * self.k22).max(0.0);
            let omega_tilt = (sign * self.ip * spin_omega + disc.sqrt()) / (2.0 * self.it);
            return if omega_a <= omega_tilt {
                (omega_a, omega_tilt)
            } else {
                (omega_tilt, omega_a)
            };
        }

        // Coupled case (L > 0): P_s(0) = k11*k22 - k12^2 > 0, P_s(omega_a) = -k12^2 < 0, P_s(+inf) = +inf.
        // Guaranteed interlacing: exactly one root in (0, omega_a) and one root in (omega_a, +inf)!
        let mut lo1 = 0.0_f64;
        let mut hi1 = omega_a;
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
        for _ in 0..72 {
            let mid = 0.5 * (lo2 + hi2);
            if self.char_poly(mid, spin_omega, sign) < 0.0 {
                lo2 = mid;
            } else {
                hi2 = mid;
            }
        }
        let w2 = 0.5 * (lo2 + hi2);
        (w1, w2)
    }

    /// Exact closed-form analytical critical speeds (RPM) for excitation order `order` (`omega = order * Omega`)
    /// and whirl direction `sign` (`+1.0` Forward, `-1.0` Backward), obtained directly from the
    /// characteristic quadratic `A * (Omega^2)^2 - B * (Omega^2) + C = 0`.
    fn analytical_critical_rpms(&self, order: u32, sign: f64) -> Vec<f64> {
        let n = f64::from(order);
        let n2 = n * n;
        let g_eff = self.it * n2 - sign * self.ip * n;
        let a = self.m * n2 * g_eff;
        let b = self.m * n2 * self.k22 + self.k11 * g_eff;
        let c = self.k11 * self.k22 - self.k12 * self.k12;

        let mut omega_sq_roots = Vec::new();
        if a.abs() < 1e-18 {
            if b.abs() > 1e-18 {
                let x = c / b;
                if x.is_finite() && x > 0.0 {
                    omega_sq_roots.push(x);
                }
            }
        } else {
            let disc = b * b - 4.0 * a * c;
            if disc >= 0.0 {
                let sq = disc.sqrt();
                for x in [(b - sq) / (2.0 * a), (b + sq) / (2.0 * a)] {
                    if x.is_finite() && x > 0.0 {
                        omega_sq_roots.push(x);
                    }
                }
            }
        }
        let mut rpms: Vec<f64> = omega_sq_roots
            .into_iter()
            .map(|x| x.sqrt() * 60.0 / (2.0 * PI))
            .filter(|r| r.is_finite() && *r > 0.0)
            .collect();
        rpms.sort_by(|x, y| x.total_cmp(y));
        rpms
    }

    fn eval_point(&self, rpm: f64) -> CampbellSpeedPoint {
        let spin_omega = 2.0 * PI * rpm / 60.0;
        let (w1_bwd, w2_bwd) = self.solve_whirl_pair(spin_omega, -1.0);
        let (w1_fwd, w2_fwd) = self.solve_whirl_pair(spin_omega, 1.0);
        let inv_2pi = 1.0 / (2.0 * PI);
        CampbellSpeedPoint {
            rpm,
            sync_1x_hz: rpm / 60.0,
            sync_2x_hz: 2.0 * rpm / 60.0,
            mode1_backward_hz: w1_bwd * inv_2pi,
            mode1_forward_hz: w1_fwd * inv_2pi,
            mode2_backward_hz: w2_bwd * inv_2pi,
            mode2_forward_hz: w2_fwd * inv_2pi,
        }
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

/// Computes a full speed-dependent gyroscopic Campbell diagram from B-Rep mass & inertia properties.
pub fn compute_campbell_diagram(
    mp: &MassProperties,
    inertia: &InertiaTensor,
    density_g_cm3: f64,
    cfg: &CampbellConfig,
) -> CampbellReport {
    let invalid = |msg: String| CampbellReport {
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
        synchronous_orbit_amplitude_um: 0.0,
        critical_speeds: Vec::new(),
        speed_points: Vec::new(),
        warnings: vec![msg.clone()],
        summary_de: format!("NOT_VERIFIED: {msg}"),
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
    };

    let sweep_max = cfg.max_rpm.max(cfg.operating_rpm * 1.25);
    let steps = cfg.rpm_steps.clamp(9, 241);
    let mut speed_points = Vec::with_capacity(steps);
    for i in 0..steps {
        let rpm = sweep_max * (i as f64) / ((steps - 1) as f64);
        speed_points.push(rotor.eval_point(rpm));
    }

    let static_pt = speed_points[0].clone();
    let operating_point = rotor.eval_point(cfg.operating_rpm);

    // Search exact critical speed crossings up to max(sweep_max, 2.5 * operating_rpm) so
    // separation margin is always accurate even if critical speed is just above max_rpm!
    let search_max_rpm = sweep_max.max(cfg.operating_rpm * 2.5);
    let mut orders = vec![1u32, 2u32];
    if cfg.harmonic_order >= 3 && !orders.contains(&cfg.harmonic_order) {
        orders.push(cfg.harmonic_order);
    }

    type BranchDef = (u8, WhirlDirection, f64, fn(&CampbellSpeedPoint) -> f64);
    let branches: [BranchDef; 4] = [
        (1, WhirlDirection::Backward, -1.0, |p| p.mode1_backward_hz),
        (1, WhirlDirection::Forward, 1.0, |p| p.mode1_forward_hz),
        (2, WhirlDirection::Backward, -1.0, |p| p.mode2_backward_hz),
        (2, WhirlDirection::Forward, 1.0, |p| p.mode2_forward_hz),
    ];

    let mut critical_speeds: Vec<CriticalSpeedCrossing> = Vec::new();
    let mut active_rotors: Vec<RotorSi> = vec![rotor];
    let anisotropic_minor_static_mode1_hz = if cfg.bearing_anisotropy_ratio < 0.999 {
        let k_minor = k_r * cfg.bearing_anisotropy_ratio;
        let k_theta_minor = 0.5 * k_minor * span_m * span_m;
        let r_minor = RotorSi {
            m: rotor_mass_kg,
            ip: ip_kg_m2,
            it: it_kg_m2,
            k11: k_minor,
            k12: -k_minor * overhang_m,
            k22: k_minor * overhang_m * overhang_m + k_theta_minor,
        };
        let minor_pt0 = r_minor.eval_point(0.0);
        active_rotors.push(r_minor);
        Some(minor_pt0.mode1_forward_hz)
    } else {
        None
    };

    for active_rotor in &active_rotors {
        for &order in &orders {
            let ord_f = f64::from(order);
            for &(mode_num, whirl, sign, getter) in &branches {
                // 1. Exact closed-form analytical roots from A*(Omega^2)^2 - B*(Omega^2) + C = 0
                let mut cand_rpms: Vec<f64> = active_rotor
                    .analytical_critical_rpms(order, sign)
                    .into_iter()
                    .filter(|&r| r <= search_max_rpm)
                    .collect();
                // 2. Bidirectional adaptive scan (+->-, -->+, and tangential touches) as cross-check
                let scanned = find_bidirectional_crossings(
                    |rpm| getter(&active_rotor.eval_point(rpm)) - ord_f * rpm / 60.0,
                    0.0,
                    search_max_rpm,
                    320,
                );
                cand_rpms.extend(scanned);
                cand_rpms.sort_by(|a, b| a.total_cmp(b));

                // Deduplicate and verify exact frequency residual on THIS specific whirl branch!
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
                    let pt = active_rotor.eval_point(crit_rpm);
                    let branch_hz = getter(&pt);
                    let exc_hz = ord_f * crit_rpm / 60.0;
                    let res_tol = (exc_hz * 1e-3).max(0.05);
                    if (branch_hz - exc_hz).abs() <= res_tol {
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
        }
    }
    critical_speeds.sort_by(|a, b| a.critical_rpm.total_cmp(&b.critical_rpm));

    // Exact modal damping & synchronous 1X unbalance orbit response at operating_rpm
    let zeta = cfg.bearing_damping_ratio;
    let damp_root = (1.0 - zeta * zeta).max(1e-6).sqrt();
    let logarithmic_decrement = (2.0 * PI * zeta) / damp_root;
    let amplification_factor_q = (zeta > 1e-9).then_some(1.0 / (2.0 * zeta));
    let damped_mode1_forward_hz = operating_point.mode1_forward_hz * damp_root;
    let synchronous_orbit_amplitude_um = if cfg.residual_unbalance_g_mm > 0.0 {
        // Use the most compliant stiffness axis (minor if anisotropic) for conservative orbit prediction
        let f_ref_hz = anisotropic_minor_static_mode1_hz
            .map(|f_min| f_min.min(operating_point.mode1_forward_hz))
            .unwrap_or(operating_point.mode1_forward_hz)
            .max(1e-6);
        let r_freq = operating_point.sync_1x_hz / f_ref_hz;
        let omega_op = 2.0 * PI * cfg.operating_rpm / 60.0;
        let u_kg_m = cfg.residual_unbalance_g_mm * 1.0e-6; // g*mm -> kg*m
        let k_eff_n_m = rotor_mass_kg * (2.0 * PI * f_ref_hz).powi(2);
        let dyn_denom = ((1.0 - r_freq * r_freq).powi(2) + (2.0 * zeta * r_freq).powi(2))
            .sqrt()
            .max(1e-6);
        let amp_m = (u_kg_m * omega_op * omega_op) / (k_eff_n_m * dyn_denom);
        amp_m * 1.0e6 // m -> um
    } else {
        0.0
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

    let passed = match separation_margin_pct {
        Some(sm) => sm >= cfg.min_separation_margin_pct,
        None => verified_clearance_above_op_pct >= cfg.min_separation_margin_pct,
    };
    let status = if passed {
        CampbellStatus::Pass
    } else {
        CampbellStatus::Fail
    };

    let mut warnings = Vec::new();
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

    let gyro_ratio = ip_kg_m2 / it_kg_m2;
    let margin_txt = match separation_margin_pct {
        Some(sm) => format!("{sm:.1}%"),
        None => format!("keine Kreuzung <= {search_max_rpm:.0} rpm"),
    };
    let summary_de = format!(
        "{}: m={:.2} kg, I_p/I_t={:.2}, f_1(0)={:.1} Hz -> [{:.1} BWD / {:.1} FWD Hz bei {:.0} rpm], {} kritische Kreuzung(en), Sicherheitsabstand={} (Soll >= {:.0}%).",
        if passed { "PASS" } else { "FAIL" },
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
        synchronous_orbit_amplitude_um,
        critical_speeds,
        speed_points,
        warnings,
        summary_de,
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

        // 7. V17 Damped & Anisotropic bearing model: exact sqrt(1-zeta^2), Q=1/(2*zeta), and sqrt(alpha_k) split
        let mut cfg_aniso = cfg_coupled;
        cfg_aniso.bearing_damping_ratio = 0.05;
        cfg_aniso.bearing_anisotropy_ratio = 0.64; // sqrt(0.64) == 0.80 exact frequency ratio!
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
        assert!(rep_aniso.synchronous_orbit_amplitude_um > 0.0);
        assert!(
            rep_aniso.critical_speeds.len() > rep.critical_speeds.len(),
            "Anisotropic bearing must reveal additional minor-axis split critical speeds"
        );
    }
}
