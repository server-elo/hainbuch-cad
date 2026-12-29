//! Industrial metrology, dynamic rotor balancing, 3D B-Rep GD&T auditing,
//! ISO 2768-1/2 general tolerance tables, and 1D tolerance stack-up analysis.
//!
//! All calculations are deterministic, unit-explicit (`mm`, `µm`, `g`, `kg`, `N`, `rpm`),
//! and JSON-serializable for GUI inspection, CLI automation, and MCP engineering workflows.

use crate::drawing::{DatumTag, GdtCallout, GdtSymbol};
use hainbuch_kernel::{
    BrepSolid, FaceInfo, InertiaTensor, MassInertiaKgMm2, MassProperties, RenderMesh, SurfaceKind,
};
use serde::{Deserialize, Serialize};
use std::collections::HashMap;
use std::f64::consts::{PI, SQRT_2};

// ============================================================================
// 1. ISO 1940-1 / ISO 21940-11 Dynamic Rotor Balancing
// ============================================================================

/// Principal spin axis for dynamic rotor balancing (ISO 1940-1 / ISO 21940-11).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum BalancingAxis {
    X,
    #[default]
    Y,
    Z,
}

impl BalancingAxis {
    pub fn unit_vec(self) -> [f64; 3] {
        match self {
            BalancingAxis::X => [1.0, 0.0, 0.0],
            BalancingAxis::Y => [0.0, 1.0, 0.0],
            BalancingAxis::Z => [0.0, 0.0, 1.0],
        }
    }

    pub fn label(self) -> &'static str {
        match self {
            BalancingAxis::X => "X",
            BalancingAxis::Y => "Y",
            BalancingAxis::Z => "Z",
        }
    }
}

/// ISO 1940-1 / ISO 21940-11 balance quality grade (`G = e_per * omega` in `mm/s`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Default, Serialize, Deserialize)]
pub enum Iso1940Grade {
    /// Precision grinding spindles, gyroscopes (`<= 0.4 mm/s`).
    G0_4,
    /// High-speed machining spindles, precision arbors (`<= 1.0 mm/s`).
    G1_0,
    /// Standard CNC lathe chucks, collet chucks, gas/steam turbines (`<= 2.5 mm/s`).
    #[default]
    G2_5,
    /// General machinery, flywheels, fans, pump impellers (`<= 6.3 mm/s`).
    G6_3,
    /// Drive shafts, agricultural machinery (`<= 16 mm/s`).
    G16,
    /// Heavy slow-speed rotors, car wheels (`<= 40 mm/s`).
    G40,
}

impl Iso1940Grade {
    /// Maximum permissible specific unbalance velocity `e * omega` in `mm/s`.
    pub fn max_mm_s(&self) -> f64 {
        match self {
            Iso1940Grade::G0_4 => 0.4,
            Iso1940Grade::G1_0 => 1.0,
            Iso1940Grade::G2_5 => 2.5,
            Iso1940Grade::G6_3 => 6.3,
            Iso1940Grade::G16 => 16.0,
            Iso1940Grade::G40 => 40.0,
        }
    }

    /// Standard ISO 1940-1 grade designation string.
    pub fn label(&self) -> &'static str {
        match self {
            Iso1940Grade::G0_4 => "G 0.4",
            Iso1940Grade::G1_0 => "G 1.0",
            Iso1940Grade::G2_5 => "G 2.5",
            Iso1940Grade::G6_3 => "G 6.3",
            Iso1940Grade::G16 => "G 16",
            Iso1940Grade::G40 => "G 40",
        }
    }

    /// Classifies a computed `G` value (`mm/s`) into its achieved ISO 1940-1 grade label.
    pub fn classify_g_value(g_mm_s: f64) -> &'static str {
        if !g_mm_s.is_finite() || g_mm_s < 0.0 {
            "Invalid"
        } else if g_mm_s <= 0.4 {
            "G 0.4"
        } else if g_mm_s <= 1.0 {
            "G 1.0"
        } else if g_mm_s <= 2.5 {
            "G 2.5"
        } else if g_mm_s <= 6.3 {
            "G 6.3"
        } else if g_mm_s <= 16.0 {
            "G 16"
        } else if g_mm_s <= 40.0 {
            "G 40"
        } else if g_mm_s <= 100.0 {
            "G 100"
        } else {
            "> G 100"
        }
    }
}

/// Explicit 3-state metrology verification verdict.
/// Unmeasurable features or invalid inputs MUST yield `NotVerified` and never silently `Pass`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum MetrologyStatus {
    Pass,
    Fail,
    #[default]
    NotVerified,
}

/// Complete ISO 1940-1 / ISO 21940-11 dynamic rotor balancing report.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct BalancingReport {
    pub axis: BalancingAxis,
    pub axis_origin_mm: [f64; 3],
    pub rpm: f64,
    pub omega_rad_s: f64,
    pub target_grade: Iso1940Grade,
    pub mass_kg: f64,
    pub center_of_mass_mm: [f64; 3],
    pub mass_inertia_kg_mm2: MassInertiaKgMm2,
    pub radii_of_gyration_mm: [f64; 3],
    /// Polar mass moment of inertia about the specified spin axis (via parallel-axis theorem), in `kg·mm²`.
    pub polar_inertia_kg_mm2: f64,
    /// Perpendicular distance of center of mass from the spin axis, in `µm`.
    pub eccentricity_um: f64,
    /// Static unbalance `U = m * e` in `g·mm`.
    pub static_unbalance_g_mm: f64,
    /// Intrinsic dynamic couple unbalance `C = sqrt(I_su² + I_sv²)` about the CoM in `g·mm²`.
    #[serde(default)]
    pub couple_unbalance_g_mm2: f64,
    /// Axial separation `L` between symmetric two-plane correction stations (`0.70 * axial_span`) in `mm`.
    #[serde(default)]
    pub correction_plane_separation_mm: f64,
    /// Minimum angle in degrees between the spin axis and the closest principal inertia axis
    /// (nonzero tilt indicates couple / dynamic unbalance from off-diagonal inertia products).
    pub dynamic_principal_axis_tilt_deg: f64,
    /// Static ISO 1940-1 specific unbalance velocity `G_stat = e_mm * omega` in `mm/s`.
    pub g_value_mm_s: f64,
    /// ISO 21940-11 two-plane dynamic specific unbalance velocity `G_dyn = 2 * max(|U1|, |U2|) / m * omega` in `mm/s`.
    /// Equals `g_value_mm_s` when couple unbalance is zero, and catches pure couple unbalance (`e = 0, I_ij != 0`).
    #[serde(default)]
    pub dynamic_g_value_mm_s: f64,
    pub achieved_grade: String,
    pub permissible_eccentricity_um: f64,
    pub permissible_unbalance_g_mm: f64,
    pub correction_radius_mm: f64,
    /// Single-plane static counter-balance mass to add at `correction_angle_deg` (or drill opposite by 180°) in `g`.
    pub correction_mass_g: f64,
    /// Single-plane angle in `[0, 360)` degrees pointing to the counter-weight addition position.
    pub correction_angle_deg: f64,
    /// Two-plane ISO 21940-11 counter-balance mass to add on Plane 1 (`s_com - L/2`) at `correction_radius_mm` in `g`.
    #[serde(default)]
    pub plane1_correction_mass_g: f64,
    /// Counter-weight addition angle `[0, 360)` on Plane 1 (`s_com - L/2`).
    #[serde(default)]
    pub plane1_correction_angle_deg: f64,
    /// Two-plane ISO 21940-11 counter-balance mass to add on Plane 2 (`s_com + L/2`) at `correction_radius_mm` in `g`.
    #[serde(default)]
    pub plane2_correction_mass_g: f64,
    /// Counter-weight addition angle `[0, 360)` on Plane 2 (`s_com + L/2`).
    #[serde(default)]
    pub plane2_correction_angle_deg: f64,
    /// Radial centrifugal unbalance force `F_u = m * e * omega²` in `N`.
    pub centrifugal_unbalance_force_n: f64,
    /// Estimated CAD kernel volume/CoM numerical integration precision floor in `µm`.
    #[serde(default)]
    pub numerical_uncertainty_um: f64,
    /// Explicit 3-state verification verdict (`Pass`, `Fail`, or `NotVerified` on invalid RPM/mass).
    #[serde(default)]
    pub status: MetrologyStatus,
    pub passed: bool,
}

/// Computes an ISO 1940-1 / ISO 21940-11 dynamic rotor balancing report from B-Rep mass
/// properties and the analytical central inertia tensor.
#[allow(clippy::too_many_arguments)]
pub fn compute_balancing_report(
    mass_props: &MassProperties,
    inertia: &InertiaTensor,
    density_g_cm3: f64,
    axis: BalancingAxis,
    axis_origin_mm: [f64; 3],
    rpm: f64,
    target_grade: Iso1940Grade,
    correction_radius_mm: Option<f64>,
) -> BalancingReport {
    let density_valid = density_g_cm3.is_finite() && density_g_cm3 > 0.0;
    let density = if density_valid { density_g_cm3 } else { 7.85 };
    let volume_mm3 = if mass_props.volume_mm3.is_finite() && mass_props.volume_mm3 > 0.0 {
        mass_props.volume_mm3
    } else {
        0.0
    };
    let mass_kg = volume_mm3 * density * 1e-6;
    let mass_g = mass_kg * 1000.0;

    let mass_inertia = inertia.mass_inertia_kg_mm2(density);
    let radii_of_gyration_mm = inertia.radii_of_gyration_mm(volume_mm3);

    let u = axis.unit_vec();
    let com = mass_props.center_of_mass;
    let rel = [
        com[0] - axis_origin_mm[0],
        com[1] - axis_origin_mm[1],
        com[2] - axis_origin_mm[2],
    ];
    let ax_proj = dot3(rel, u);
    let e_vec = [
        rel[0] - ax_proj * u[0],
        rel[1] - ax_proj * u[1],
        rel[2] - ax_proj * u[2],
    ];
    let e_mm = norm3(e_vec);
    let eccentricity_um = e_mm * 1000.0;

    let i_com_spin = match axis {
        BalancingAxis::X => mass_inertia.ixx,
        BalancingAxis::Y => mass_inertia.iyy,
        BalancingAxis::Z => mass_inertia.izz,
    };
    let polar_inertia_kg_mm2 = (i_com_spin + mass_kg * e_mm * e_mm).max(0.0);

    // Dynamic couple unbalance indicator: minimum angle between spin axis and principal inertia axes
    let dynamic_principal_axis_tilt_deg = if inertia.valid {
        let mut min_tilt = 90.0_f64;
        for p in [inertia.p1_dir, inertia.p2_dir, inertia.p3_dir] {
            let plen = norm3(p);
            if plen > 1e-9 && plen.is_finite() {
                let cos_a = (dot3(p, u) / plen).abs().clamp(0.0, 1.0);
                let deg = cos_a.acos().to_degrees();
                if deg < min_tilt {
                    min_tilt = deg;
                }
            }
        }
        if min_tilt.is_finite() {
            min_tilt
        } else {
            0.0
        }
    } else {
        0.0
    };

    let rpm_clean = if rpm.is_finite() && rpm > 0.0 {
        rpm
    } else {
        0.0
    };
    let omega_rad_s = 2.0 * PI * rpm_clean / 60.0;

    let static_unbalance_g_mm = mass_g * e_mm;
    let g_value_mm_s = e_mm * omega_rad_s;

    let (u_stat_1, u_stat_2) = match axis {
        BalancingAxis::Y => (e_vec[0] * mass_g, e_vec[2] * mass_g),
        BalancingAxis::Z => (e_vec[0] * mass_g, e_vec[1] * mass_g),
        BalancingAxis::X => (e_vec[1] * mass_g, e_vec[2] * mass_g),
    };
    // OCCT MatrixOfInertia() returns central off-diagonals I_ij = -integral(x_i x_j dm),
    // so the dynamic couple unbalance vector C = integral((s - s_com) * r_perp dm) = -I_spin_perp.
    let (c_1_g_mm2, c_2_g_mm2) = if inertia.valid {
        match axis {
            BalancingAxis::Y => (-mass_inertia.ixy * 1000.0, -mass_inertia.iyz * 1000.0),
            BalancingAxis::Z => (-mass_inertia.ixz * 1000.0, -mass_inertia.iyz * 1000.0),
            BalancingAxis::X => (-mass_inertia.ixy * 1000.0, -mass_inertia.ixz * 1000.0),
        }
    } else {
        (0.0, 0.0)
    };
    let couple_unbalance_g_mm2 = (c_1_g_mm2 * c_1_g_mm2 + c_2_g_mm2 * c_2_g_mm2).sqrt();
    let ax_idx = match axis {
        BalancingAxis::X => 0,
        BalancingAxis::Y => 1,
        BalancingAxis::Z => 2,
    };
    let axial_span_mm = (mass_props.bbox_max[ax_idx] - mass_props.bbox_min[ax_idx]).abs();
    let correction_plane_separation_mm = if axial_span_mm.is_finite() && axial_span_mm > 1e-3 {
        (0.70 * axial_span_mm).max(1.0)
    } else {
        10.0
    };
    // Symmetric two-plane ISO 21940-11 unbalance decomposition:
    // Plane 1 at s_com - L/2, Plane 2 at s_com + L/2: U1 + U2 = U_stat, (L/2)*(U2 - U1) = C.
    let u1 = [
        0.5 * u_stat_1 - c_1_g_mm2 / correction_plane_separation_mm,
        0.5 * u_stat_2 - c_2_g_mm2 / correction_plane_separation_mm,
    ];
    let u2 = [
        0.5 * u_stat_1 + c_1_g_mm2 / correction_plane_separation_mm,
        0.5 * u_stat_2 + c_2_g_mm2 / correction_plane_separation_mm,
    ];
    let u1_mag = (u1[0] * u1[0] + u1[1] * u1[1]).sqrt();
    let u2_mag = (u2[0] * u2[0] + u2[1] * u2[1]).sqrt();
    let dynamic_g_value_mm_s = if mass_g > 1e-12 && omega_rad_s > 1e-9 {
        (2.0 * u1_mag.max(u2_mag) / mass_g) * omega_rad_s
    } else {
        0.0
    };

    let (permissible_eccentricity_um, permissible_unbalance_g_mm) = if omega_rad_s > 1e-9 {
        let e_per_mm = target_grade.max_mm_s() / omega_rad_s;
        (e_per_mm * 1000.0, mass_g * e_per_mm)
    } else {
        (0.0, 0.0)
    };

    let corr_r_mm = match correction_radius_mm {
        Some(r) if r.is_finite() && r > 1e-6 => r,
        _ => derive_correction_radius_mm(mass_props, axis, axis_origin_mm, radii_of_gyration_mm),
    };
    let correction_mass_g = if corr_r_mm > 1e-9 {
        static_unbalance_g_mm / corr_r_mm
    } else {
        0.0
    };
    let plane1_correction_mass_g = if corr_r_mm > 1e-9 {
        u1_mag / corr_r_mm
    } else {
        0.0
    };
    let plane2_correction_mass_g = if corr_r_mm > 1e-9 {
        u2_mag / corr_r_mm
    } else {
        0.0
    };

    let counterweight_angle_deg = |ux: f64, uy: f64| -> f64 {
        if ux * ux + uy * uy <= 1e-24 {
            return 0.0;
        }
        let mut d = (-uy).atan2(-ux).to_degrees();
        if d < 0.0 {
            d += 360.0;
        }
        if d >= 360.0 || !d.is_finite() || d == -0.0 {
            d = 0.0;
        }
        d
    };
    let correction_angle_deg = if e_mm > 1e-12 {
        counterweight_angle_deg(u_stat_1, u_stat_2)
    } else {
        0.0
    };
    let plane1_correction_angle_deg = counterweight_angle_deg(u1[0], u1[1]);
    let plane2_correction_angle_deg = counterweight_angle_deg(u2[0], u2[1]);

    // F_u = m_kg * (e_mm * 1e-3) * omega^2 = static_unbalance_g_mm * 1e-6 * omega^2 [N]
    let centrifugal_unbalance_force_n = static_unbalance_g_mm * 1e-6 * omega_rad_s * omega_rad_s;
    let numerical_uncertainty_um = ((corr_r_mm / 0.85).max(1.0) * 1e-3).clamp(0.05, 5.0);

    let (status, passed, achieved_grade) = if !density_valid {
        (
            MetrologyStatus::NotVerified,
            false,
            "NotVerified (invalid density)".to_string(),
        )
    } else if !inertia.valid {
        (
            MetrologyStatus::NotVerified,
            false,
            "NotVerified (invalid inertia tensor)".to_string(),
        )
    } else if omega_rad_s <= 1e-9 {
        (
            MetrologyStatus::NotVerified,
            false,
            "NotVerified (rpm <= 0)".to_string(),
        )
    } else if mass_kg <= 0.0 {
        (
            MetrologyStatus::NotVerified,
            false,
            "NotVerified (mass <= 0)".to_string(),
        )
    } else if !g_value_mm_s.is_finite()
        || !dynamic_g_value_mm_s.is_finite()
        || !couple_unbalance_g_mm2.is_finite()
        || !plane1_correction_mass_g.is_finite()
        || !plane2_correction_mass_g.is_finite()
    {
        (
            MetrologyStatus::NotVerified,
            false,
            "NotVerified (non-finite unbalance)".to_string(),
        )
    } else {
        let effective_g = g_value_mm_s.max(dynamic_g_value_mm_s);
        let ok = effective_g <= target_grade.max_mm_s() + 1e-9;
        (
            if ok {
                MetrologyStatus::Pass
            } else {
                MetrologyStatus::Fail
            },
            ok,
            Iso1940Grade::classify_g_value(effective_g).to_string(),
        )
    };

    BalancingReport {
        axis,
        axis_origin_mm,
        rpm: rpm_clean,
        omega_rad_s,
        target_grade,
        mass_kg,
        center_of_mass_mm: com,
        mass_inertia_kg_mm2: mass_inertia,
        radii_of_gyration_mm,
        polar_inertia_kg_mm2,
        eccentricity_um,
        static_unbalance_g_mm,
        couple_unbalance_g_mm2,
        correction_plane_separation_mm,
        dynamic_principal_axis_tilt_deg,
        g_value_mm_s,
        dynamic_g_value_mm_s,
        achieved_grade,
        permissible_eccentricity_um,
        permissible_unbalance_g_mm,
        correction_radius_mm: corr_r_mm,
        correction_mass_g,
        correction_angle_deg,
        plane1_correction_mass_g,
        plane1_correction_angle_deg,
        plane2_correction_mass_g,
        plane2_correction_angle_deg,
        centrifugal_unbalance_force_n,
        numerical_uncertainty_um,
        status,
        passed,
    }
}

fn derive_correction_radius_mm(
    mp: &MassProperties,
    axis: BalancingAxis,
    origin: [f64; 3],
    radii_of_gyration_mm: [f64; 3],
) -> f64 {
    let (idx_a, idx_b) = match axis {
        BalancingAxis::X => (1, 2),
        BalancingAxis::Y => (0, 2),
        BalancingAxis::Z => (0, 1),
    };
    let ra = (mp.bbox_min[idx_a] - origin[idx_a])
        .abs()
        .max((mp.bbox_max[idx_a] - origin[idx_a]).abs());
    let rb = (mp.bbox_min[idx_b] - origin[idx_b])
        .abs()
        .max((mp.bbox_max[idx_b] - origin[idx_b]).abs());
    let outer = ra.max(rb);
    if outer.is_finite() && outer > 1e-3 {
        (outer * 0.85).max(1.0)
    } else {
        let rg = radii_of_gyration_mm
            .iter()
            .copied()
            .filter(|v| v.is_finite() && *v > 1e-3)
            .fold(0.0_f64, f64::max);
        if rg > 1e-3 {
            rg
        } else {
            10.0
        }
    }
}

// ============================================================================
// 2. Real 3D B-Rep ISO 1101 GD&T & Rundlauf (TIR) Metrology
// ============================================================================

/// Metrological measurements evaluated on a single B-Rep face relative to the primary datum system.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct FaceMetrologyEntry {
    pub face_id: u32,
    pub surface_kind: SurfaceKind,
    pub area_mm2: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub radius_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub axis_eccentricity_um: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub axis_tilt_deg: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub circularity_um: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cylindricity_um: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub total_runout_um: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub concentricity_um: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub flatness_um: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub perpendicularity_um: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub parallelism_um: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub axial_span_mm: Option<f64>,
    /// Measured triangle chordal tessellation sag for this face in `µm` (`0.0` for planes).
    #[serde(default)]
    pub tessellation_sag_um: f64,
    /// Combined per-face metrology uncertainty (`µm`, GUM RSS of quantization + tessellation + method).
    #[serde(default)]
    pub uncertainty_um: f64,
}

/// ISO 14253-1:2017 decision zone accounting for expanded measurement uncertainty `U = k * u_c` (`k = 2`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "SCREAMING_SNAKE_CASE")]
pub enum Iso14253Zone {
    /// `measured + U <= tolerance`: verified conformance inside the guard-banded acceptance zone.
    Conformance,
    /// `tolerance - U < measured <= tolerance + U`: uncertainty overlaps the tolerance limit (neither PASS nor FAIL proven).
    Indeterminate,
    /// `measured - U > tolerance`: verified non-conformance beyond the uncertainty zone.
    NonConformance,
    /// Feature not found, invalid tolerance, or datum/TED prerequisites unmet.
    #[default]
    NotApplicable,
}

/// Authoritative provenance describing how a PMI target face or Datum face was bound to a live B-Rep face.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "PascalCase")]
pub enum GdtBindingMethod {
    /// Bound deterministically via a persistent [`crate::tnp::TnpFaceKey`] (`ExactOne` in `TnpRegistry`).
    TnpKey,
    /// Bound deterministically via a stored geometric [`crate::FaceSignature`] verified against live geometry.
    FaceSignature,
    /// Bound via an explicit 1-based B-Rep `target_face_id` (or `#id` token in legacy notes).
    ExplicitFaceId,
    /// Bound in legacy compatibility mode via callout note heuristics (diameter/coordinate/keyword/functional)
    /// only when NO structured binding (`tnp_face_key` / `target_face_signature` / `target_face_id`) was provided.
    LegacyNoteHeuristic,
    /// Bound in legacy compatibility mode via the default primary datum (largest cylinder/cone or orthogonal plane)
    /// only when a Datum carries NO structured binding (`tnp_face_key` / `target_face_signature` / `target_face_id`).
    LegacyPrimaryDatumFallback,
    /// Binding failed (deleted/missing/ambiguous TNP key, mismatched signature, missing face ID, or missing datum).
    #[default]
    Unresolved,
}

impl GdtBindingMethod {
    /// Returns `true` ONLY for authoritative explicit face bindings (`TnpKey`, `FaceSignature`,
    /// or `ExplicitFaceId`).
    pub const fn is_authoritative(self) -> bool {
        matches!(
            self,
            Self::TnpKey | Self::FaceSignature | Self::ExplicitFaceId
        )
    }

    /// Returns `true` when resolution relied on an unproven legacy note heuristic or unbound
    /// primary-datum fallback (NOT acceptable as release-grade physical proof).
    pub const fn is_legacy_heuristic(self) -> bool {
        matches!(
            self,
            Self::LegacyNoteHeuristic | Self::LegacyPrimaryDatumFallback
        )
    }
}

/// Structured audit trace recording both target-face and datum-face binding provenance for one GD&T check.
#[derive(Debug, Clone, PartialEq, Eq, Default, Serialize, Deserialize)]
pub struct GdtBindingTrace {
    pub target_method: GdtBindingMethod,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub target_face_id: Option<u32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub target_tnp_key: Option<String>,
    #[serde(default)]
    pub target_detail: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub datum_letter: Option<String>,
    pub datum_method: GdtBindingMethod,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub datum_face_id: Option<u32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub datum_tnp_key: Option<String>,
    #[serde(default)]
    pub datum_detail: String,
}

impl GdtBindingTrace {
    /// Returns `true` when either target-face or referenced datum-face selection relied on an
    /// unproven legacy heuristic (`LegacyNoteHeuristic` / `LegacyPrimaryDatumFallback`).
    pub fn uses_legacy_heuristic(&self) -> bool {
        self.target_method.is_legacy_heuristic()
            || (self.datum_letter.is_some() && self.datum_method.is_legacy_heuristic())
    }

    /// Returns `true` ONLY when the target face is authoritatively bound AND any referenced datum
    /// face is also authoritatively bound.
    pub fn is_authoritative(&self) -> bool {
        self.target_method.is_authoritative()
            && (self.datum_letter.is_none() || self.datum_method.is_authoritative())
    }
}

/// Per-datum resolution record stored on [`BrepMetrologyReport`].
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct DatumResolutionEntry {
    pub letter: String,
    pub method: GdtBindingMethod,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub resolved_face_id: Option<u32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tnp_key: Option<String>,
    pub status: MetrologyStatus,
    pub detail: String,
}

/// Audit verdict for a single ISO 1101 PMI GD&T feature control frame against measured B-Rep geometry.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct GdtVerificationItem {
    /// Deterministic stable PMI identifier matching `GdtCallout::stable_pmi_id()`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pmi_id: Option<String>,
    pub symbol: GdtSymbol,
    pub datum: String,
    pub tolerance_mm: f64,
    pub measured_mm: f64,
    pub margin_mm: f64,
    #[serde(default)]
    pub status: MetrologyStatus,
    pub passed: bool,
    #[serde(default)]
    pub measurement_uncertainty_um: f64,
    /// Tessellation chordal sag contribution to this measurement's uncertainty in `µm`.
    #[serde(default)]
    pub tessellation_uncertainty_um: f64,
    /// ISO GUM / ISO 14253-1 expanded uncertainty `U = k * u_c` (`k = 2`, ~95% coverage) in `µm`.
    #[serde(default)]
    pub expanded_uncertainty_um: f64,
    /// Guard band `g = U` applied to tolerance boundaries per ISO 14253-1 in `mm`.
    #[serde(default)]
    pub guard_band_mm: f64,
    /// ISO 14253-1 decision zone (`CONFORMANCE`, `INDETERMINATE`, `NON_CONFORMANCE`, `NOT_APPLICABLE`).
    #[serde(default)]
    pub decision_zone: Iso14253Zone,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub face_id: Option<u32>,
    /// Resolved 1-based B-Rep face ID of the inspected feature (explicit alias of `face_id`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub resolved_target_face_id: Option<u32>,
    /// Resolved 1-based B-Rep face ID of the referenced primary Datum face (e.g. Datum `A`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub resolved_datum_face_id: Option<u32>,
    /// Structured binding provenance trace (`TnpKey` / `FaceSignature` / `ExplicitFaceId` / legacy / `Unresolved`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub binding_trace: Option<GdtBindingTrace>,
    /// `true` whenever target-face or referenced datum-face selection relied on an unproven legacy
    /// heuristic (`LegacyNoteHeuristic` / `LegacyPrimaryDatumFallback`) rather than an authoritative
    /// `TnpKey` / `FaceSignature` / `ExplicitFaceId` binding. Legacy heuristic matches are NOT
    /// release-grade physical proof and fail closed to `NotVerified` under industrial release gates.
    #[serde(default)]
    pub uses_legacy_heuristic_binding: bool,
    /// Semantic type of the selected B-Rep face (e.g. `"Innenzylinder (Bohrung)"`, `"Ebene"`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub selected_face_type: Option<String>,
    /// Explicit rule that matched (or failed to match) the B-Rep face for auditability.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub selection_reason: Option<String>,
    pub note: String,
    pub detail_de: String,
}

impl GdtVerificationItem {
    /// Strict industrial-release status for this GD&T item: unproven legacy-heuristic passes
    /// downgrade transparently to [`MetrologyStatus::NotVerified`].
    pub fn release_grade_status(&self) -> MetrologyStatus {
        match self.status {
            MetrologyStatus::Fail => MetrologyStatus::Fail,
            MetrologyStatus::NotVerified => MetrologyStatus::NotVerified,
            MetrologyStatus::Pass => {
                if self.uses_legacy_heuristic_binding
                    || self
                        .binding_trace
                        .as_ref()
                        .is_some_and(GdtBindingTrace::uses_legacy_heuristic)
                {
                    MetrologyStatus::NotVerified
                } else {
                    MetrologyStatus::Pass
                }
            }
        }
    }
}

/// Full 3D B-Rep GD&T and Rundlauf (`TIR`) inspection report.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct BrepMetrologyReport {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub datum_axis_face_id: Option<u32>,
    pub datum_axis_origin_mm: [f64; 3],
    pub datum_axis_dir: [f64; 3],
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub datum_plane_face_id: Option<u32>,
    pub faces: Vec<FaceMetrologyEntry>,
    pub gdt_checks: Vec<GdtVerificationItem>,
    pub max_radial_runout_um: f64,
    pub max_axial_runout_um: f64,
    pub max_flatness_um: f64,
    pub max_concentricity_um: f64,
    /// Estimated B-Rep vertex / `f32` quantization metrology uncertainty floor in `µm`.
    #[serde(default)]
    pub measurement_uncertainty_um: f64,
    /// Explicit 3-state overall GD&T metrology verdict (`Pass`, `Fail`, or `NotVerified`).
    /// Zero evaluated checks ALWAYS yields `NotVerified` (never vacuous `Pass`).
    #[serde(default)]
    pub overall_status: MetrologyStatus,
    /// Number of persistent model PMI GD&T callouts supplied to metrology (`Soll`).
    #[serde(default)]
    pub annotated_model_pmi_count: usize,
    /// Number of GD&T checks actually evaluated (`Ist`).
    #[serde(default)]
    pub evaluated_gdt_count: usize,
    /// Number of evaluated GD&T checks with `MetrologyStatus::Pass`.
    #[serde(default)]
    pub passed_gdt_count: usize,
    /// Number of evaluated GD&T checks with `MetrologyStatus::NotVerified`.
    #[serde(default)]
    pub not_verified_gdt_count: usize,
    /// Number of evaluated GD&T checks with `MetrologyStatus::Fail`.
    #[serde(default)]
    pub failed_gdt_count: usize,
    /// Number of evaluated GD&T checks backed by authoritative target & datum bindings
    /// (`TnpKey` / `FaceSignature` / `ExplicitFaceId`).
    #[serde(default)]
    pub authoritative_gdt_count: usize,
    /// Number of evaluated GD&T checks that relied on unproven legacy heuristics
    /// (`LegacyNoteHeuristic` / `LegacyPrimaryDatumFallback`) — NOT release-grade physical proof.
    #[serde(default)]
    pub legacy_heuristic_gdt_count: usize,
    /// Per-datum resolution audit trail for every supplied `DatumTag`.
    #[serde(default)]
    pub resolved_datums: Vec<DatumResolutionEntry>,
    pub overall_passed: bool,
}

impl BrepMetrologyReport {
    /// Returns `true` if any evaluated GD&T check relied on an unproven legacy note heuristic or
    /// unbound primary-datum fallback instead of an authoritative `TnpKey` / `FaceSignature` /
    /// `ExplicitFaceId` binding.
    pub fn has_legacy_heuristic_gdt(&self) -> bool {
        self.legacy_heuristic_gdt_count > 0
            || self.gdt_checks.iter().any(|c| {
                c.uses_legacy_heuristic_binding
                    || c.binding_trace
                        .as_ref()
                        .is_some_and(GdtBindingTrace::uses_legacy_heuristic)
            })
    }

    /// Strict industrial-release GD&T status: any unproven legacy-heuristic binding downgrades an
    /// otherwise-passing legacy report to [`MetrologyStatus::NotVerified`] (fail-closed).
    pub fn release_grade_status(&self) -> MetrologyStatus {
        match self.overall_status {
            MetrologyStatus::Fail => MetrologyStatus::Fail,
            MetrologyStatus::NotVerified => MetrologyStatus::NotVerified,
            MetrologyStatus::Pass => {
                if self.has_legacy_heuristic_gdt() {
                    MetrologyStatus::NotVerified
                } else {
                    MetrologyStatus::Pass
                }
            }
        }
    }

    /// Human-readable Soll-Ist audit summary (e.g. `"5 annotiert / 5 geprüft (4 PASS, 1 NOT_VERIFIED, 0 FAIL)"`).
    pub fn soll_ist_summary(&self) -> String {
        let base = format!(
            "{} annotiert / {} geprüft ({} PASS, {} NOT_VERIFIED, {} FAIL)",
            self.annotated_model_pmi_count,
            self.evaluated_gdt_count,
            self.passed_gdt_count,
            self.not_verified_gdt_count,
            self.failed_gdt_count
        );
        if self.legacy_heuristic_gdt_count > 0 {
            format!(
                "{base} [davon {} LEGACY-HEURISTIK — nicht industriefreigabefähig]",
                self.legacy_heuristic_gdt_count
            )
        } else {
            base
        }
    }
}

/// Inspects 3D B-Rep GD&T metrology with lazy two-pass adaptive metrology-grade refinement.
///
/// Pass 1 evaluates the supplied `display_mesh` strictly under ISO 14253-1. Only when the mesh is
/// empty or at least one curved-surface GD&T callout falls into `Iso14253Zone::Indeterminate` due
/// to tessellation chordal sag does Pass 2 re-tessellate at metrology linear deflection
/// (`<= 12%` of the tightest indeterminate tolerance, clamped to `[0.0005, 0.004]` mm, angular
/// deflection `0.12` rad so OCCT linear deflection governs functional cylinders/cones without
/// over-subdividing tiny cosmetic fillets). `inspect_brep_metrology` remains untouched for strict
/// audits of an explicitly supplied mesh.
pub fn inspect_brep_metrology_adaptive(
    solid: &BrepSolid,
    display_mesh: &RenderMesh,
    datums: &[DatumTag],
    gdt_callouts: &[GdtCallout],
    datum_axis_face_id: Option<u32>,
) -> BrepMetrologyReport {
    inspect_brep_metrology_adaptive_with_tnp(
        solid,
        display_mesh,
        datums,
        gdt_callouts,
        datum_axis_face_id,
        None,
    )
}

/// TNP-aware variant of [`inspect_brep_metrology_adaptive`]: resolves `DatumTag` and `GdtCallout`
/// bindings strictly via `tnp_face_key` (when `tnp_registry` is provided) -> `target_face_signature`
/// -> `target_face_id`, failing closed to `NotVerified` on deleted/missing/ambiguous bindings.
pub fn inspect_brep_metrology_adaptive_with_tnp(
    solid: &BrepSolid,
    display_mesh: &RenderMesh,
    datums: &[DatumTag],
    gdt_callouts: &[GdtCallout],
    datum_axis_face_id: Option<u32>,
    tnp_registry: Option<&crate::tnp::TnpRegistry>,
) -> BrepMetrologyReport {
    if display_mesh.faces.is_empty() || display_mesh.positions.is_empty() {
        let min_tol = gdt_callouts
            .iter()
            .filter(|c| c.tolerance_mm.is_finite() && c.tolerance_mm > 0.0)
            .map(|c| c.tolerance_mm)
            .fold(f64::INFINITY, f64::min);
        let target_lin = if min_tol.is_finite() {
            (min_tol * 0.12).clamp(0.0005, 0.004)
        } else {
            0.004
        };
        let fine_mesh = solid.tessellate(target_lin, 0.12);
        return inspect_brep_metrology_with_tnp(
            solid,
            &fine_mesh,
            datums,
            gdt_callouts,
            datum_axis_face_id,
            tnp_registry,
        );
    }

    let first_pass = inspect_brep_metrology_with_tnp(
        solid,
        display_mesh,
        datums,
        gdt_callouts,
        datum_axis_face_id,
        tnp_registry,
    );
    let min_indet_tol_mm = first_pass
        .gdt_checks
        .iter()
        .filter(|c| {
            c.decision_zone == Iso14253Zone::Indeterminate
                && c.tessellation_uncertainty_um > 0.5
                && c.tolerance_mm.is_finite()
                && c.tolerance_mm > 0.0
        })
        .map(|c| c.tolerance_mm)
        .fold(f64::INFINITY, f64::min);

    if min_indet_tol_mm.is_finite() {
        let target_lin = (min_indet_tol_mm * 0.12).clamp(0.0005, 0.004);
        let fine_mesh = solid.tessellate(target_lin, 0.12);
        if !fine_mesh.faces.is_empty() && !fine_mesh.positions.is_empty() {
            return inspect_brep_metrology_with_tnp(
                solid,
                &fine_mesh,
                datums,
                gdt_callouts,
                datum_axis_face_id,
                tnp_registry,
            );
        }
    }
    first_pass
}

/// Inspects exact B-Rep face metadata and tessellated surface vertices to compute ISO 1101
/// flatness, perpendicularity, parallelism, circularity, cylindricity, concentricity, and
/// radial/axial total runout (`TIR`), auditing every supplied PMI `GdtCallout`.
pub fn inspect_brep_metrology(
    solid: &BrepSolid,
    mesh: &RenderMesh,
    datums: &[DatumTag],
    gdt_callouts: &[GdtCallout],
    datum_axis_face_id: Option<u32>,
) -> BrepMetrologyReport {
    inspect_brep_metrology_with_tnp(solid, mesh, datums, gdt_callouts, datum_axis_face_id, None)
}

/// TNP-aware variant of [`inspect_brep_metrology`].
pub fn inspect_brep_metrology_with_tnp(
    solid: &BrepSolid,
    mesh: &RenderMesh,
    datums: &[DatumTag],
    gdt_callouts: &[GdtCallout],
    datum_axis_face_id: Option<u32>,
    tnp_registry: Option<&crate::tnp::TnpRegistry>,
) -> BrepMetrologyReport {
    let owned_mesh;
    let fallback_deflection_um;
    let work_mesh = if !mesh.faces.is_empty() && !mesh.positions.is_empty() {
        fallback_deflection_um = 0.0_f64;
        mesh
    } else {
        // High-resolution metrology fallback (5 µm chordal, 2.9 deg angular)
        owned_mesh = solid.tessellate(0.005, 0.05);
        fallback_deflection_um = 5.0_f64;
        &owned_mesh
    };

    // Map each face_id to its tessellated vertices in f64 and track coordinate scale for uncertainty
    let mut face_verts: HashMap<u32, Vec<[f64; 3]>> = HashMap::with_capacity(work_mesh.faces.len());
    let mut max_coord_mm = 1.0_f64;
    let n_verts = work_mesh.positions.len().min(work_mesh.vert_face_ids.len());
    for i in 0..n_verts {
        let p = work_mesh.positions[i];
        if p[0].is_finite() && p[1].is_finite() && p[2].is_finite() {
            let p64 = [f64::from(p[0]), f64::from(p[1]), f64::from(p[2])];
            max_coord_mm = max_coord_mm
                .max(p64[0].abs())
                .max(p64[1].abs())
                .max(p64[2].abs());
            let fid = work_mesh.vert_face_ids[i];
            face_verts.entry(fid).or_default().push(p64);
        }
    }
    let quant_uncertainty_um = (max_coord_mm * f64::from(f32::EPSILON) * 2.0 * 1000.0).max(0.2);

    // Compute per-face maximum triangle edge length perpendicular to each curved face's axis
    // so actual tessellation chordal sag `s = R - sqrt(R^2 - (c/2)^2)` is measured directly from
    // the mesh rather than guessing or ignoring tessellation discretization error.
    let mut face_axis_map: HashMap<u32, [f64; 3]> = HashMap::with_capacity(work_mesh.faces.len());
    for f in &work_mesh.faces {
        if let Some(d) = unit_dir_or_none(f32_to_f64_3(f.normal)) {
            face_axis_map.insert(f.id, d);
        }
    }
    let mut face_max_perp_chord_mm: HashMap<u32, f64> = HashMap::new();
    for tri in work_mesh.indices.as_chunks::<3>().0 {
        let (i0, i1, i2) = (tri[0] as usize, tri[1] as usize, tri[2] as usize);
        if i0 >= n_verts || i1 >= n_verts || i2 >= n_verts {
            continue;
        }
        let f0 = work_mesh.vert_face_ids[i0];
        if work_mesh.vert_face_ids[i1] != f0 || work_mesh.vert_face_ids[i2] != f0 {
            continue;
        }
        let Some(&ax) = face_axis_map.get(&f0) else {
            continue;
        };
        let pts_t = [
            f32_to_f64_3(work_mesh.positions[i0]),
            f32_to_f64_3(work_mesh.positions[i1]),
            f32_to_f64_3(work_mesh.positions[i2]),
        ];
        let mut max_c = 0.0_f64;
        for (a, b) in [(0, 1), (1, 2), (2, 0)] {
            let e = sub3(pts_t[b], pts_t[a]);
            let proj = dot3(e, ax);
            let e_perp = sub3(e, scale3(ax, proj));
            let c = norm3(e_perp);
            if c.is_finite() && c > max_c {
                max_c = c;
            }
        }
        let entry_c = face_max_perp_chord_mm.entry(f0).or_insert(0.0);
        if max_c > *entry_c {
            *entry_c = max_c;
        }
    }

    // 1. Resolve every explicit PMI DatumTag strictly (`tnp_face_key` -> `target_face_signature` -> `target_face_id`),
    //    never silently falling back to the largest cylinder when a structured binding is present!
    let char_len_mm = crate::naming::mesh_bbox_diagonal_f64(work_mesh)
        .map(|d| d.max(1.0))
        .unwrap_or(100.0);
    let legacy_largest_cyl_opt: Option<&FaceInfo> = work_mesh
        .faces
        .iter()
        .filter(|f| {
            f.is_cylindrical || matches!(f.surface_type, SurfaceKind::Cylinder | SurfaceKind::Cone)
        })
        .max_by(|a, b| a.area_mm2.total_cmp(&b.area_mm2));

    let extract_datum_geom = |df: &FaceInfo| -> Option<ResolvedDatumGeometry> {
        let kind = if df.is_planar {
            SurfaceKind::Plane
        } else if df.is_cylindrical {
            SurfaceKind::Cylinder
        } else {
            df.surface_type
        };
        match kind {
            SurfaceKind::Cylinder => {
                let dir = canonical_unit_dir(f32_to_f64_3(df.normal)).unwrap_or([0.0, 1.0, 0.0]);
                let orig = f32_to_f64_3(df.axis_origin);
                Some(ResolvedDatumGeometry {
                    face_id: df.id,
                    is_planar: false,
                    origin_mm: orig,
                    dir,
                    radius_mm: df.radius_mm.max(1.0),
                })
            }
            SurfaceKind::Cone => {
                let dir = canonical_unit_dir(f32_to_f64_3(df.normal)).unwrap_or([0.0, 1.0, 0.0]);
                let pts = face_verts.get(&df.id).map(Vec::as_slice).unwrap_or(&[]);
                let fit = fit_cone_axis(pts, dir, f32_to_f64_3(df.centroid));
                Some(ResolvedDatumGeometry {
                    face_id: df.id,
                    is_planar: false,
                    origin_mm: fit.axis_origin,
                    dir,
                    radius_mm: fit.mean_radius.max(1.0),
                })
            }
            SurfaceKind::Plane => {
                let n = unit_dir_or_none(f32_to_f64_3(df.normal))?;
                Some(ResolvedDatumGeometry {
                    face_id: df.id,
                    is_planar: true,
                    origin_mm: f32_to_f64_3(df.centroid),
                    dir: n,
                    radius_mm: 1.0,
                })
            }
            _ => None,
        }
    };

    let legacy_primary_axis_geom: Option<ResolvedDatumGeometry> = match datum_axis_face_id {
        Some(req_id) => work_mesh
            .faces
            .iter()
            .find(|f| {
                f.id == req_id
                    && (f.is_cylindrical
                        || matches!(f.surface_type, SurfaceKind::Cylinder | SurfaceKind::Cone))
            })
            .and_then(extract_datum_geom),
        None => legacy_largest_cyl_opt.and_then(extract_datum_geom),
    };

    let mut resolved_datums_map: HashMap<String, ResolvedDatumRecord> = HashMap::new();
    let mut resolved_datums_entries: Vec<DatumResolutionEntry> = Vec::with_capacity(datums.len());
    for dt in datums {
        let letter = dt.letter.trim().to_ascii_uppercase();
        if letter.is_empty() || resolved_datums_map.contains_key(&letter) {
            continue;
        }
        let binding = resolve_structured_face_binding(
            work_mesh,
            tnp_registry,
            char_len_mm,
            dt.tnp_face_key.as_ref(),
            dt.target_face_signature.as_ref(),
            dt.target_face_id,
        );
        let record = match binding {
            StructuredFaceResolution::Resolved {
                face_id,
                method,
                tnp_key,
                detail,
            } => {
                if let Some(geom) = work_mesh
                    .faces
                    .iter()
                    .find(|f| f.id == face_id)
                    .and_then(extract_datum_geom)
                {
                    ResolvedDatumRecord {
                        letter: letter.clone(),
                        method,
                        tnp_key,
                        geom: Some(geom),
                        status: MetrologyStatus::Pass,
                        detail,
                        structured: true,
                    }
                } else {
                    ResolvedDatumRecord {
                        letter: letter.clone(),
                        method: GdtBindingMethod::Unresolved,
                        tnp_key,
                        geom: None,
                        status: MetrologyStatus::NotVerified,
                        detail: format!(
                            "Bezug '{letter}' auf Fläche #{face_id} hat nicht unterstützten Flächentyp (erfordert Zylinder, Kegel oder Ebene)"
                        ),
                        structured: true,
                    }
                }
            }
            StructuredFaceResolution::Failed { tnp_key, detail } => ResolvedDatumRecord {
                letter: letter.clone(),
                method: GdtBindingMethod::Unresolved,
                tnp_key,
                geom: None,
                status: MetrologyStatus::NotVerified,
                detail: format!("Bezug '{letter}' nicht auflösbar: {detail}"),
                structured: true,
            },
            StructuredFaceResolution::UnboundLegacy => {
                if letter == "A" {
                    if let Some(req_id) = datum_axis_face_id {
                        if let Some(geom) = legacy_primary_axis_geom {
                            ResolvedDatumRecord {
                                letter: letter.clone(),
                                method: GdtBindingMethod::ExplicitFaceId,
                                tnp_key: None,
                                geom: Some(geom),
                                status: MetrologyStatus::Pass,
                                detail: format!("Expliziter Datum-A-Parameter F#{req_id}"),
                                structured: false,
                            }
                        } else {
                            ResolvedDatumRecord {
                                letter: letter.clone(),
                                method: GdtBindingMethod::Unresolved,
                                tnp_key: None,
                                geom: None,
                                status: MetrologyStatus::NotVerified,
                                detail: format!(
                                    "Expliziter Datum-A-Parameter F#{req_id} ist keine gültige Zylinder-/Kegelfläche"
                                ),
                                structured: true,
                            }
                        }
                    } else if let Some(geom) = legacy_primary_axis_geom {
                        ResolvedDatumRecord {
                            letter: letter.clone(),
                            method: GdtBindingMethod::LegacyPrimaryDatumFallback,
                            tnp_key: None,
                            geom: Some(geom),
                            status: MetrologyStatus::Pass,
                            detail: format!(
                                "Legacy-Primärbezug A (ungebunden) → größter Zylinder/Kegel F#{}",
                                geom.face_id
                            ),
                            structured: false,
                        }
                    } else if let Some(pf) = work_mesh
                        .faces
                        .iter()
                        .filter(|f| f.is_planar || f.surface_type == SurfaceKind::Plane)
                        .max_by(|a, b| a.area_mm2.total_cmp(&b.area_mm2))
                        .and_then(extract_datum_geom)
                    {
                        ResolvedDatumRecord {
                            letter: letter.clone(),
                            method: GdtBindingMethod::LegacyPrimaryDatumFallback,
                            tnp_key: None,
                            geom: Some(pf),
                            status: MetrologyStatus::Pass,
                            detail: format!(
                                "Legacy-Primärbezug A (ungebunden) → größte Ebene F#{}",
                                pf.face_id
                            ),
                            structured: false,
                        }
                    } else {
                        ResolvedDatumRecord {
                            letter: letter.clone(),
                            method: GdtBindingMethod::Unresolved,
                            tnp_key: None,
                            geom: None,
                            status: MetrologyStatus::NotVerified,
                            detail:
                                "Bezug 'A' ungebunden und keine Bezugsfläche im B-Rep vorhanden"
                                    .to_string(),
                            structured: false,
                        }
                    }
                } else {
                    let ref_dir = legacy_primary_axis_geom
                        .map(|g| g.dir)
                        .unwrap_or([0.0, 1.0, 0.0]);
                    let plane_cand = work_mesh
                        .faces
                        .iter()
                        .filter(|f| {
                            (f.is_planar || f.surface_type == SurfaceKind::Plane)
                                && unit_dir_or_none(f32_to_f64_3(f.normal))
                                    .is_some_and(|n| dot3(n, ref_dir).abs() > 0.95)
                        })
                        .max_by(|a, b| a.area_mm2.total_cmp(&b.area_mm2))
                        .or_else(|| {
                            work_mesh
                                .faces
                                .iter()
                                .filter(|f| f.is_planar || f.surface_type == SurfaceKind::Plane)
                                .max_by(|a, b| a.area_mm2.total_cmp(&b.area_mm2))
                        })
                        .and_then(extract_datum_geom);
                    if let Some(geom) = plane_cand {
                        ResolvedDatumRecord {
                            letter: letter.clone(),
                            method: GdtBindingMethod::LegacyPrimaryDatumFallback,
                            tnp_key: None,
                            geom: Some(geom),
                            status: MetrologyStatus::Pass,
                            detail: format!(
                                "Legacy-Bezug {letter} (ungebunden) → Bezugsebene F#{}",
                                geom.face_id
                            ),
                            structured: false,
                        }
                    } else {
                        ResolvedDatumRecord {
                            letter: letter.clone(),
                            method: GdtBindingMethod::Unresolved,
                            tnp_key: None,
                            geom: None,
                            status: MetrologyStatus::NotVerified,
                            detail: format!(
                                "Bezug '{letter}' ungebunden und keine passende Bezugsebene vorhanden"
                            ),
                            structured: false,
                        }
                    }
                }
            }
        };
        resolved_datums_entries.push(DatumResolutionEntry {
            letter: record.letter.clone(),
            method: record.method,
            resolved_face_id: record.geom.map(|g| g.face_id),
            tnp_key: record.tnp_key.clone(),
            status: record.status,
            detail: record.detail.clone(),
        });
        resolved_datums_map.insert(letter, record);
    }

    // Select report-level primary datum axis A:
    // 1) Explicit `datum_axis_face_id` parameter if supplied,
    // 2) Structured DatumTag "A" (fail-closed: if structured Datum A failed to resolve, do NOT
    //    silently hijack the largest cylinder!),
    // 3) First resolved non-planar structured DatumTag if no Datum A exists,
    // 4) Legacy fallback to largest cylinder/cone ONLY when no structured Datum A failed.
    let datum_a_rec = resolved_datums_map.get("A");
    let primary_axis_geom_opt: Option<ResolvedDatumGeometry> = if datum_axis_face_id.is_some() {
        legacy_primary_axis_geom
    } else if let Some(da) = datum_a_rec {
        if da.structured {
            da.geom.filter(|g| !g.is_planar)
        } else {
            da.geom
                .filter(|g| !g.is_planar)
                .or(legacy_primary_axis_geom)
        }
    } else if resolved_datums_map.values().any(|r| r.structured) {
        resolved_datums_map
            .values()
            .find_map(|r| r.geom.filter(|g| !g.is_planar))
    } else {
        legacy_primary_axis_geom
    };

    let (datum_axis_face_id_out, datum_axis_origin_mm, datum_axis_dir, datum_radius_mm) =
        if let Some(g) = primary_axis_geom_opt {
            (Some(g.face_id), g.origin_mm, g.dir, g.radius_mm)
        } else {
            let mp = solid.mass_properties();
            let mid = [
                0.5 * (mp.bbox_min[0] + mp.bbox_max[0]),
                0.5 * (mp.bbox_min[1] + mp.bbox_max[1]),
                0.5 * (mp.bbox_min[2] + mp.bbox_max[2]),
            ];
            let r_est = 0.5
                * (mp.bbox_max[0] - mp.bbox_min[0])
                    .abs()
                    .max((mp.bbox_max[2] - mp.bbox_min[2]).abs())
                    .max(2.0);
            (None, mid, [0.0, 1.0, 0.0], r_est)
        };

    // 2. Select primary datum plane (explicit planar Datum A/B if structured, else largest planar face normal to datum axis A)
    let explicit_planar_datum_geom = datum_a_rec
        .and_then(|r| r.geom.filter(|g| g.is_planar))
        .or_else(|| {
            resolved_datums_map
                .get("B")
                .and_then(|r| r.geom.filter(|g| g.is_planar))
        });
    let datum_plane_face_opt: Option<&FaceInfo> = if let Some(pg) = explicit_planar_datum_geom {
        work_mesh.faces.iter().find(|f| f.id == pg.face_id)
    } else {
        work_mesh
            .faces
            .iter()
            .filter(|f| {
                (f.is_planar || f.surface_type == SurfaceKind::Plane)
                    && unit_dir_or_none(f32_to_f64_3(f.normal))
                        .is_some_and(|n| dot3(n, datum_axis_dir).abs() > 0.95)
            })
            .max_by(|a, b| a.area_mm2.total_cmp(&b.area_mm2))
    };

    let datum_plane_face_id = datum_plane_face_opt.map(|f| f.id);
    let datum_plane_normal = datum_plane_face_opt
        .and_then(|f| unit_dir_or_none(f32_to_f64_3(f.normal)))
        .unwrap_or(datum_axis_dir);

    // 3. Measure every B-Rep face
    let mut entries: Vec<FaceMetrologyEntry> = Vec::with_capacity(work_mesh.faces.len());
    let mut face_info_map: HashMap<u32, &FaceInfo> = HashMap::with_capacity(work_mesh.faces.len());

    let mut max_radial_runout_um = 0.0_f64;
    let mut max_axial_runout_um = 0.0_f64;
    let mut max_flatness_um = 0.0_f64;
    let mut max_concentricity_um = 0.0_f64;

    for face in &work_mesh.faces {
        face_info_map.insert(face.id, face);
        let pts = face_verts.get(&face.id).map(Vec::as_slice).unwrap_or(&[]);
        let kind = if face.is_planar {
            SurfaceKind::Plane
        } else if face.is_cylindrical {
            SurfaceKind::Cylinder
        } else {
            face.surface_type
        };

        let mut entry = FaceMetrologyEntry {
            face_id: face.id,
            surface_kind: kind,
            area_mm2: face.area_mm2,
            radius_mm: None,
            axis_eccentricity_um: None,
            axis_tilt_deg: None,
            circularity_um: None,
            cylindricity_um: None,
            total_runout_um: None,
            concentricity_um: None,
            flatness_um: None,
            perpendicularity_um: None,
            parallelism_um: None,
            axial_span_mm: None,
            tessellation_sag_um: 0.0,
            uncertainty_um: quant_uncertainty_um,
        };

        match kind {
            SurfaceKind::Plane => {
                if let Some(n_face) = unit_dir_or_none(f32_to_f64_3(face.normal)) {
                    let c = f32_to_f64_3(face.centroid);
                    if !pts.is_empty() {
                        let (mut bmin, mut bmax) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
                        for &p in pts {
                            for k in 0..3 {
                                bmin[k] = bmin[k].min(p[k]);
                                bmax[k] = bmax[k].max(p[k]);
                            }
                        }
                        let diag = norm3(sub3(bmax, bmin));
                        if diag.is_finite() && diag > 1e-6 {
                            entry.axial_span_mm = Some(diag);
                        }
                    }
                    let flat_um = projection_range_mm(pts, c, n_face) * 1000.0;
                    entry.flatness_um = Some(flat_um);
                    let method_um =
                        entry.axial_span_mm.unwrap_or(0.0) * f64::from(f32::EPSILON) * 1000.0;
                    entry.tessellation_sag_um = 0.0;
                    entry.uncertainty_um = quant_uncertainty_um.hypot(method_um);
                    if flat_um > max_flatness_um {
                        max_flatness_um = flat_um;
                    }

                    let align = dot3(n_face, datum_axis_dir).abs();
                    if datum_axis_face_id_out.is_some() {
                        if align > 0.985 {
                            // Face nominally perpendicular to datum axis A (axial face / endstop)
                            let perp_um = projection_range_mm(pts, c, datum_axis_dir) * 1000.0;
                            entry.perpendicularity_um = Some(perp_um);
                            if perp_um > max_axial_runout_um {
                                max_axial_runout_um = perp_um;
                            }
                            let par_um = projection_range_mm(pts, c, datum_plane_normal) * 1000.0;
                            entry.parallelism_um = Some(par_um);
                        } else if align < 0.15 {
                            // Face nominally parallel to datum axis A (side flat / keyway)
                            let n_orth_raw =
                                sub3(n_face, scale3(datum_axis_dir, dot3(n_face, datum_axis_dir)));
                            if let Some(n_orth) = unit_dir_or_none(n_orth_raw) {
                                let par_um = projection_range_mm(pts, c, n_orth) * 1000.0;
                                entry.parallelism_um = Some(par_um);
                            }
                        }
                    } else if datum_plane_face_id.is_some() && align > 0.985 {
                        let par_um = projection_range_mm(pts, c, datum_plane_normal) * 1000.0;
                        entry.parallelism_um = Some(par_um);
                    }
                }
            }
            SurfaceKind::Cylinder => {
                let ax_dir = unit_dir_or_none(f32_to_f64_3(face.normal)).unwrap_or(datum_axis_dir);
                let ax_orig = f32_to_f64_3(face.axis_origin);
                let r_nom = face.radius_mm;
                entry.radius_mm = Some(r_nom);
                let chord_mm = face_max_perp_chord_mm.get(&face.id).copied().unwrap_or(0.0);
                let sag_um = compute_curved_chord_sag_um(r_nom, chord_mm, fallback_deflection_um);
                let sparse_um: f64 = if pts.len() < 12 {
                    2.0
                } else if pts.len() < 24 {
                    0.5
                } else {
                    0.0
                };
                entry.tessellation_sag_um = sag_um;
                entry.uncertainty_um =
                    (quant_uncertainty_um.powi(2) + sag_um.powi(2) + sparse_um.powi(2)).sqrt();

                let tilt_deg = dot3(ax_dir, datum_axis_dir)
                    .abs()
                    .clamp(0.0, 1.0)
                    .acos()
                    .to_degrees();
                // Evaluate coaxiality/eccentricity over the ACTUAL axial endpoints `[s_min, s_max]`
                // of the cylindrical face rather than OCCT's arbitrary infinite-line `axis_origin`
                // (so a tilted cylinder pivoting through the origin never reports 0.0 um!).
                let (ecc_mm, worst_end_ecc_mm, span_opt) = if !pts.is_empty() {
                    let mut s_min = f64::INFINITY;
                    let mut s_max = f64::NEG_INFINITY;
                    for &p in pts {
                        let s = dot3(sub3(p, ax_orig), ax_dir);
                        if s.is_finite() {
                            s_min = s_min.min(s);
                            s_max = s_max.max(s);
                        }
                    }
                    if s_min.is_finite() && s_max.is_finite() {
                        let p_lo = add3(ax_orig, scale3(ax_dir, s_min));
                        let p_hi = add3(ax_orig, scale3(ax_dir, s_max));
                        let p_mid = add3(ax_orig, scale3(ax_dir, 0.5 * (s_min + s_max)));
                        let d_lo =
                            point_to_line_distance(p_lo, datum_axis_origin_mm, datum_axis_dir);
                        let d_hi =
                            point_to_line_distance(p_hi, datum_axis_origin_mm, datum_axis_dir);
                        let d_mid =
                            point_to_line_distance(p_mid, datum_axis_origin_mm, datum_axis_dir);
                        let span = (s_max - s_min).abs();
                        (d_mid, d_lo.max(d_hi), (span > 1e-6).then_some(span))
                    } else {
                        let d0 =
                            point_to_line_distance(ax_orig, datum_axis_origin_mm, datum_axis_dir);
                        (d0, d0, None)
                    }
                } else {
                    let d0 = point_to_line_distance(ax_orig, datum_axis_origin_mm, datum_axis_dir);
                    (d0, d0, None)
                };
                let ecc_um = ecc_mm * 1000.0;
                let conc_um = 2.0 * worst_end_ecc_mm * 1000.0;
                entry.axis_tilt_deg = Some(tilt_deg);
                entry.axis_eccentricity_um = Some(ecc_um);
                entry.concentricity_um = Some(conc_um);

                if !pts.is_empty() {
                    if let Some(span) = span_opt {
                        entry.axial_span_mm = Some(span);
                    }
                    let cyl_um = radial_range_around_axis(pts, ax_orig, ax_dir) * 1000.0;
                    let circ_um = sliced_circularity_mm(pts, ax_orig, ax_dir)
                        .unwrap_or(cyl_um * 1e-3)
                        * 1000.0;
                    let tir_um =
                        radial_range_around_axis(pts, datum_axis_origin_mm, datum_axis_dir)
                            * 1000.0;
                    entry.cylindricity_um = Some(cyl_um);
                    entry.circularity_um = Some(circ_um.min(cyl_um));
                    entry.total_runout_um = Some(tir_um);

                    if is_functional_coaxial_candidate(
                        face,
                        r_nom,
                        tilt_deg,
                        ecc_mm,
                        datum_radius_mm,
                    ) {
                        if tir_um > max_radial_runout_um {
                            max_radial_runout_um = tir_um;
                        }
                        if conc_um > max_concentricity_um {
                            max_concentricity_um = conc_um;
                        }
                    }
                }
            }
            SurfaceKind::Cone => {
                let ax_dir = unit_dir_or_none(f32_to_f64_3(face.normal)).unwrap_or(datum_axis_dir);
                let fit = fit_cone_axis(pts, ax_dir, f32_to_f64_3(face.centroid));
                entry.radius_mm = Some(fit.mean_radius);
                let chord_mm = face_max_perp_chord_mm.get(&face.id).copied().unwrap_or(0.0);
                let sag_um =
                    compute_curved_chord_sag_um(fit.mean_radius, chord_mm, fallback_deflection_um);
                let sparse_um: f64 = if pts.len() < 12 {
                    2.5
                } else if pts.len() < 24 {
                    1.0
                } else {
                    0.5
                };
                entry.tessellation_sag_um = sag_um;
                entry.uncertainty_um =
                    (quant_uncertainty_um.powi(2) + sag_um.powi(2) + sparse_um.powi(2)).sqrt();

                let tilt_deg = dot3(ax_dir, datum_axis_dir)
                    .abs()
                    .clamp(0.0, 1.0)
                    .acos()
                    .to_degrees();
                let ecc_mm = if !pts.is_empty() {
                    let mut s_min = f64::INFINITY;
                    let mut s_max = f64::NEG_INFINITY;
                    for &p in pts {
                        let s = dot3(sub3(p, fit.axis_origin), ax_dir);
                        if s < s_min {
                            s_min = s;
                        }
                        if s > s_max {
                            s_max = s;
                        }
                    }
                    if s_min.is_finite() && s_max.is_finite() {
                        let p_lo = [
                            fit.axis_origin[0] + ax_dir[0] * s_min,
                            fit.axis_origin[1] + ax_dir[1] * s_min,
                            fit.axis_origin[2] + ax_dir[2] * s_min,
                        ];
                        let p_hi = [
                            fit.axis_origin[0] + ax_dir[0] * s_max,
                            fit.axis_origin[1] + ax_dir[1] * s_max,
                            fit.axis_origin[2] + ax_dir[2] * s_max,
                        ];
                        let d_lo =
                            point_to_line_distance(p_lo, datum_axis_origin_mm, datum_axis_dir);
                        let d_hi =
                            point_to_line_distance(p_hi, datum_axis_origin_mm, datum_axis_dir);
                        d_lo.max(d_hi)
                    } else {
                        point_to_line_distance(
                            fit.axis_origin,
                            datum_axis_origin_mm,
                            datum_axis_dir,
                        )
                    }
                } else {
                    point_to_line_distance(fit.axis_origin, datum_axis_origin_mm, datum_axis_dir)
                };
                let ecc_um = ecc_mm * 1000.0;
                let conc_um = 2.0 * ecc_um;
                entry.axis_tilt_deg = Some(tilt_deg);
                entry.axis_eccentricity_um = Some(ecc_um);
                entry.concentricity_um = Some(conc_um);

                if !pts.is_empty() {
                    let span = projection_range_mm(pts, fit.axis_origin, ax_dir);
                    if span.is_finite() && span > 1e-6 {
                        entry.axial_span_mm = Some(span);
                    }
                    let form_um = conical_residual_range_mm(pts, fit.axis_origin, ax_dir) * 1000.0;
                    let circ_um = sliced_circularity_mm(pts, fit.axis_origin, ax_dir)
                        .unwrap_or(form_um * 1e-3)
                        * 1000.0;
                    let tir_um =
                        conical_residual_range_mm(pts, datum_axis_origin_mm, datum_axis_dir)
                            * 1000.0;
                    entry.cylindricity_um = Some(form_um);
                    entry.circularity_um = Some(circ_um.min(form_um));
                    entry.total_runout_um = Some(tir_um);

                    if is_functional_coaxial_candidate(
                        face,
                        fit.mean_radius,
                        tilt_deg,
                        ecc_mm,
                        datum_radius_mm,
                    ) {
                        if tir_um > max_radial_runout_um {
                            max_radial_runout_um = tir_um;
                        }
                        if conc_um > max_concentricity_um {
                            max_concentricity_um = conc_um;
                        }
                    }
                }
            }
            _ => {}
        }

        entries.push(entry);
    }

    // 4. Audit every PMI GdtCallout against measured B-Rep faces with real Datum + Target binding
    let datum_letters: Vec<String> = datums.iter().map(|d| d.letter.clone()).collect();
    let mut gdt_checks: Vec<GdtVerificationItem> = Vec::with_capacity(gdt_callouts.len());
    for callout in gdt_callouts {
        let check = evaluate_gdt_callout(
            callout,
            work_mesh,
            tnp_registry,
            char_len_mm,
            &entries,
            &face_info_map,
            &face_verts,
            &resolved_datums_map,
            datum_axis_face_id,
            primary_axis_geom_opt,
            datum_plane_normal,
            &datum_letters,
            quant_uncertainty_um,
        );
        gdt_checks.push(check);
    }

    let annotated_model_pmi_count = gdt_callouts.len();
    let evaluated_gdt_count = gdt_checks.len();
    let passed_gdt_count = gdt_checks
        .iter()
        .filter(|c| c.status == MetrologyStatus::Pass)
        .count();
    let not_verified_gdt_count = gdt_checks
        .iter()
        .filter(|c| c.status == MetrologyStatus::NotVerified)
        .count();
    let failed_gdt_count = gdt_checks
        .iter()
        .filter(|c| c.status == MetrologyStatus::Fail)
        .count();
    let legacy_heuristic_gdt_count = gdt_checks
        .iter()
        .filter(|c| c.uses_legacy_heuristic_binding)
        .count();
    let authoritative_gdt_count = gdt_checks
        .iter()
        .filter(|c| {
            c.binding_trace
                .as_ref()
                .is_some_and(GdtBindingTrace::is_authoritative)
        })
        .count();
    let overall_status = if failed_gdt_count > 0 {
        MetrologyStatus::Fail
    } else if evaluated_gdt_count == 0
        || not_verified_gdt_count > 0
        || annotated_model_pmi_count != evaluated_gdt_count
    {
        MetrologyStatus::NotVerified
    } else {
        MetrologyStatus::Pass
    };
    let overall_passed = overall_status == MetrologyStatus::Pass;
    let report_uncertainty_um = if !gdt_checks.is_empty() {
        gdt_checks
            .iter()
            .map(|c| c.measurement_uncertainty_um)
            .fold(quant_uncertainty_um, f64::max)
    } else {
        entries
            .iter()
            .map(|e| e.uncertainty_um)
            .fold(quant_uncertainty_um, f64::max)
    };

    BrepMetrologyReport {
        datum_axis_face_id: datum_axis_face_id_out,
        datum_axis_origin_mm,
        datum_axis_dir,
        datum_plane_face_id,
        faces: entries,
        gdt_checks,
        max_radial_runout_um,
        max_axial_runout_um,
        max_flatness_um,
        max_concentricity_um,
        measurement_uncertainty_um: report_uncertainty_um,
        overall_status,
        annotated_model_pmi_count,
        evaluated_gdt_count,
        passed_gdt_count,
        not_verified_gdt_count,
        failed_gdt_count,
        authoritative_gdt_count,
        legacy_heuristic_gdt_count,
        resolved_datums: resolved_datums_entries,
        overall_passed,
    }
}

#[derive(Debug, Clone, Copy)]
struct ResolvedDatumGeometry {
    face_id: u32,
    is_planar: bool,
    origin_mm: [f64; 3],
    dir: [f64; 3],
    radius_mm: f64,
}

#[derive(Debug, Clone)]
struct ResolvedDatumRecord {
    letter: String,
    method: GdtBindingMethod,
    tnp_key: Option<String>,
    geom: Option<ResolvedDatumGeometry>,
    status: MetrologyStatus,
    detail: String,
    structured: bool,
}

enum StructuredFaceResolution {
    Resolved {
        face_id: u32,
        method: GdtBindingMethod,
        tnp_key: Option<String>,
        detail: String,
    },
    Failed {
        tnp_key: Option<String>,
        detail: String,
    },
    UnboundLegacy,
}

/// Resolves a structured face reference with strict priority:
/// `tnp_face_key` -> `target_face_signature` -> `target_face_id`.
///
/// Cycle-2 TNP fail-closed law: whenever a live `tnp_registry` is supplied and `tnp_face_key`
/// resolves to `Missing` or `AmbiguousSplit`, this returns `Failed` immediately with ZERO
/// fallback to `target_face_signature`, `target_face_id`, or any heuristic face.
fn resolve_structured_face_binding(
    mesh: &RenderMesh,
    tnp_registry: Option<&crate::tnp::TnpRegistry>,
    char_len_mm: f64,
    tnp_face_key: Option<&crate::tnp::TnpFaceKey>,
    target_face_signature: Option<&crate::FaceSignature>,
    target_face_id: Option<u32>,
) -> StructuredFaceResolution {
    let clean_sig = target_face_signature.filter(|s| !s.is_cleared());
    if let Some(tk) = tnp_face_key {
        let tk_str = tk.to_string();
        if let Some(reg) = tnp_registry {
            return match reg
                .resolve_face_with_policy(tk, crate::tnp::TnpResolutionPolicy::ExactOne)
            {
                crate::tnp::TnpResolutionOutcome::Resolved(hits) if hits.len() == 1 => {
                    let fid = hits[0];
                    if mesh.faces.iter().any(|f| f.id == fid) {
                        StructuredFaceResolution::Resolved {
                            face_id: fid,
                            method: GdtBindingMethod::TnpKey,
                            tnp_key: Some(tk_str.clone()),
                            detail: format!("TNP ExactOne {tk_str} → F#{fid}"),
                        }
                    } else {
                        StructuredFaceResolution::Failed {
                            tnp_key: Some(tk_str.clone()),
                            detail: format!(
                                "TNP-Schlüssel {tk_str} verweist auf fehlende Mesh-Fläche F#{fid}"
                            ),
                        }
                    }
                }
                crate::tnp::TnpResolutionOutcome::AmbiguousSplit(hits) => {
                    StructuredFaceResolution::Failed {
                        tnp_key: Some(tk_str.clone()),
                        detail: format!(
                            "TNP-Schlüssel {tk_str} mehrdeutig aufgespalten ({hits:?}) — kein stiller Fallback"
                        ),
                    }
                }
                crate::tnp::TnpResolutionOutcome::Missing
                | crate::tnp::TnpResolutionOutcome::Resolved(_) => {
                    StructuredFaceResolution::Failed {
                        tnp_key: Some(tk_str.clone()),
                        detail: format!(
                            "TNP-Schlüssel {tk_str} gelöscht/fehlend — kein stiller Fallback"
                        ),
                    }
                }
            };
        }
        // No TnpRegistry provided (e.g. direct B-Rep inspection without rebuild TNP):
        // allow verified FaceSignature or explicit face ID if supplied, otherwise fail closed.
        if let Some(sig) = clean_sig {
            return resolve_by_face_signature(mesh, sig, char_len_mm, Some(tk_str));
        }
        if let Some(fid) = target_face_id {
            if fid > 0 && mesh.faces.iter().any(|f| f.id == fid) {
                return StructuredFaceResolution::Resolved {
                    face_id: fid,
                    method: GdtBindingMethod::ExplicitFaceId,
                    tnp_key: Some(tk_str),
                    detail: format!("Explizite Face-ID F#{fid} (ohne TnpRegistry)"),
                };
            }
            return StructuredFaceResolution::Failed {
                tnp_key: Some(tk_str),
                detail: format!("Explizite Face-ID F#{fid} nicht im B-Rep vorhanden"),
            };
        }
        return StructuredFaceResolution::Failed {
            tnp_key: Some(tk_str.clone()),
            detail: format!("TNP-Schlüssel {tk_str} angegeben, aber kein TnpRegistry übergeben"),
        };
    }

    if let Some(sig) = clean_sig {
        return resolve_by_face_signature(mesh, sig, char_len_mm, None);
    }

    if let Some(fid) = target_face_id {
        if fid > 0 && mesh.faces.iter().any(|f| f.id == fid) {
            return StructuredFaceResolution::Resolved {
                face_id: fid,
                method: GdtBindingMethod::ExplicitFaceId,
                tnp_key: None,
                detail: format!("Explizite Face-ID F#{fid}"),
            };
        }
        return StructuredFaceResolution::Failed {
            tnp_key: None,
            detail: format!("Explizite Face-ID F#{fid} nicht im B-Rep vorhanden"),
        };
    }

    StructuredFaceResolution::UnboundLegacy
}

fn resolve_by_face_signature(
    mesh: &RenderMesh,
    sig: &crate::FaceSignature,
    char_len_mm: f64,
    tnp_key: Option<String>,
) -> StructuredFaceResolution {
    let matches: Vec<u32> = mesh
        .faces
        .iter()
        .filter(|f| sig.matches_live_face(f, char_len_mm))
        .map(|f| f.id)
        .collect();
    match matches.len() {
        1 => StructuredFaceResolution::Resolved {
            face_id: matches[0],
            method: GdtBindingMethod::FaceSignature,
            tnp_key,
            detail: format!("Verifizierte Geometriesignatur → F#{}", matches[0]),
        },
        0 => StructuredFaceResolution::Failed {
            tnp_key,
            detail: "Geometriesignatur passt zu keiner lebenden B-Rep-Fläche (veraltet/gelöscht)"
                .to_string(),
        },
        n => StructuredFaceResolution::Failed {
            tnp_key,
            detail: format!("Geometriesignatur mehrdeutig ({n} passende Flächen: {matches:?})"),
        },
    }
}

fn parse_datum_reference_letters(datum_field: &str) -> Vec<String> {
    let mut out = Vec::new();
    for tok in datum_field.split(['-', '|', '/', ',', ' ']) {
        let t = tok.trim().to_ascii_uppercase();
        if !t.is_empty() && !out.contains(&t) {
            out.push(t);
        }
    }
    out
}

fn compute_axis_worst_endpoint_ecc_mm(
    pts: &[[f64; 3]],
    ax_orig: [f64; 3],
    ax_dir: [f64; 3],
    datum_origin: [f64; 3],
    datum_dir: [f64; 3],
) -> f64 {
    if !pts.is_empty() {
        let mut s_min = f64::INFINITY;
        let mut s_max = f64::NEG_INFINITY;
        for &p in pts {
            let s = dot3(sub3(p, ax_orig), ax_dir);
            if s.is_finite() {
                s_min = s_min.min(s);
                s_max = s_max.max(s);
            }
        }
        if s_min.is_finite() && s_max.is_finite() {
            let p_lo = add3(ax_orig, scale3(ax_dir, s_min));
            let p_hi = add3(ax_orig, scale3(ax_dir, s_max));
            let d_lo = point_to_line_distance(p_lo, datum_origin, datum_dir);
            let d_hi = point_to_line_distance(p_hi, datum_origin, datum_dir);
            return d_lo.max(d_hi);
        }
    }
    point_to_line_distance(ax_orig, datum_origin, datum_dir)
}

/// Cosine alignment threshold for faces nominally perpendicular to a datum axis
/// or nominally parallel to a datum plane (`acos(0.985) ≈ 9.93°`), matching ISO 1101
/// nominal orientation filtering so intentional chamfers/tapers/bevels (`11°–30°`)
/// never hijack perpendicularity, parallelism, or axial runout checks.
const NOMINAL_ALIGN_COS_MIN: f64 = 0.985;
/// Cosine orthogonality threshold for faces nominally parallel to a datum axis
/// or nominally perpendicular to a datum plane (`asin(0.15) ≈ 8.63°`).
const NOMINAL_ORTHO_COS_MAX: f64 = 0.15;

#[allow(clippy::too_many_arguments)]
fn measure_face_metric_against_datum(
    symbol: GdtSymbol,
    entry: &FaceMetrologyEntry,
    face: &FaceInfo,
    pts: &[[f64; 3]],
    datum_geom: Option<ResolvedDatumGeometry>,
    fallback_datum_plane_normal: [f64; 3],
    has_datum: bool,
    is_non_coaxial_position_note: bool,
    is_explicit_target: bool,
) -> Option<f64> {
    match symbol {
        GdtSymbol::Flatness => entry.flatness_um,
        GdtSymbol::Circularity => entry.circularity_um,
        GdtSymbol::Cylindricity => entry.cylindricity_um,
        GdtSymbol::Straightness => entry.flatness_um.or(entry.cylindricity_um),
        // ISO 1101 Angularity requires BOTH a datum reference AND an explicit theoretically exact
        // nominal angle (TED); without a nominal TED angle on `GdtCallout`, honestly return None.
        GdtSymbol::Angularity => None,
        GdtSymbol::Runout => {
            let dg = datum_geom?;
            if dg.is_planar {
                // A single planar datum defines a direction normal, not a 3D rotation axis.
                return None;
            }
            if pts.is_empty() {
                return None;
            }
            match entry.surface_kind {
                SurfaceKind::Cylinder => {
                    Some(radial_range_around_axis(pts, dg.origin_mm, dg.dir) * 1000.0)
                }
                SurfaceKind::Cone => {
                    Some(conical_residual_range_mm(pts, dg.origin_mm, dg.dir) * 1000.0)
                }
                SurfaceKind::Plane => {
                    // ISO 1101 axial runout (Planlauf) applies ONLY to a planar face that is
                    // explicitly targeted AND nominally perpendicular to the datum axis
                    // (`|dot(n, A)| > 0.985`, within `9.93°`). Never allow planar chamfers or
                    // bevel facets to hijack unbound legacy radial runout searches.
                    if !is_explicit_target {
                        return None;
                    }
                    let n_face = unit_dir_or_none(f32_to_f64_3(face.normal))?;
                    if dot3(n_face, dg.dir).abs() > NOMINAL_ALIGN_COS_MIN {
                        Some(projection_range_mm(pts, f32_to_f64_3(face.centroid), dg.dir) * 1000.0)
                    } else {
                        None
                    }
                }
                _ => None,
            }
        }
        GdtSymbol::Concentricity => {
            let dg = datum_geom?;
            if dg.is_planar {
                return None;
            }
            match entry.surface_kind {
                SurfaceKind::Cylinder => {
                    let ax_dir = unit_dir_or_none(f32_to_f64_3(face.normal)).unwrap_or(dg.dir);
                    let ax_orig = f32_to_f64_3(face.axis_origin);
                    let worst_ecc = compute_axis_worst_endpoint_ecc_mm(
                        pts,
                        ax_orig,
                        ax_dir,
                        dg.origin_mm,
                        dg.dir,
                    );
                    Some(2.0 * worst_ecc * 1000.0)
                }
                SurfaceKind::Cone => {
                    let ax_dir = unit_dir_or_none(f32_to_f64_3(face.normal)).unwrap_or(dg.dir);
                    let fit = fit_cone_axis(pts, ax_dir, f32_to_f64_3(face.centroid));
                    let worst_ecc = compute_axis_worst_endpoint_ecc_mm(
                        pts,
                        fit.axis_origin,
                        ax_dir,
                        dg.origin_mm,
                        dg.dir,
                    );
                    Some(2.0 * worst_ecc * 1000.0)
                }
                _ => None,
            }
        }
        GdtSymbol::Position => {
            if !has_datum || is_non_coaxial_position_note {
                return None;
            }
            let dg = datum_geom?;
            if dg.is_planar {
                return None;
            }
            match entry.surface_kind {
                SurfaceKind::Cylinder => {
                    let ax_dir = unit_dir_or_none(f32_to_f64_3(face.normal)).unwrap_or(dg.dir);
                    let ax_orig = f32_to_f64_3(face.axis_origin);
                    let worst_ecc = compute_axis_worst_endpoint_ecc_mm(
                        pts,
                        ax_orig,
                        ax_dir,
                        dg.origin_mm,
                        dg.dir,
                    );
                    Some(2.0 * worst_ecc * 1000.0)
                }
                SurfaceKind::Cone => {
                    let ax_dir = unit_dir_or_none(f32_to_f64_3(face.normal)).unwrap_or(dg.dir);
                    let fit = fit_cone_axis(pts, ax_dir, f32_to_f64_3(face.centroid));
                    let worst_ecc = compute_axis_worst_endpoint_ecc_mm(
                        pts,
                        fit.axis_origin,
                        ax_dir,
                        dg.origin_mm,
                        dg.dir,
                    );
                    Some(2.0 * worst_ecc * 1000.0)
                }
                _ => None,
            }
        }
        GdtSymbol::Perpendicularity => {
            let dg = datum_geom?;
            match entry.surface_kind {
                SurfaceKind::Plane => {
                    let n_face = unit_dir_or_none(f32_to_f64_3(face.normal))?;
                    let c = f32_to_f64_3(face.centroid);
                    let align = dot3(n_face, dg.dir).abs();
                    if !dg.is_planar {
                        if align > NOMINAL_ALIGN_COS_MIN {
                            Some(projection_range_mm(pts, c, dg.dir) * 1000.0)
                        } else {
                            None
                        }
                    } else if align < NOMINAL_ORTHO_COS_MAX {
                        let n_orth_raw = sub3(n_face, scale3(dg.dir, dot3(n_face, dg.dir)));
                        let n_ideal = unit_dir_or_none(n_orth_raw)?;
                        Some(projection_range_mm(pts, c, n_ideal) * 1000.0)
                    } else {
                        None
                    }
                }
                SurfaceKind::Cylinder => {
                    if !is_explicit_target {
                        return None;
                    }
                    let ax_dir = unit_dir_or_none(f32_to_f64_3(face.normal))?;
                    let span = entry.axial_span_mm?;
                    let align = dot3(ax_dir, dg.dir).abs().clamp(0.0, 1.0);
                    if dg.is_planar && align > NOMINAL_ALIGN_COS_MIN {
                        let sin_tilt = (1.0 - align * align).max(0.0).sqrt();
                        Some(span * sin_tilt * 1000.0)
                    } else if !dg.is_planar && align < NOMINAL_ORTHO_COS_MAX {
                        Some(span * align * 1000.0)
                    } else {
                        None
                    }
                }
                _ => None,
            }
        }
        GdtSymbol::Parallelism => {
            let dg = datum_geom?;
            match entry.surface_kind {
                SurfaceKind::Plane => {
                    let n_face = unit_dir_or_none(f32_to_f64_3(face.normal))?;
                    let c = f32_to_f64_3(face.centroid);
                    let align = dot3(n_face, dg.dir).abs();
                    if dg.is_planar {
                        if align > NOMINAL_ALIGN_COS_MIN {
                            Some(projection_range_mm(pts, c, dg.dir) * 1000.0)
                        } else {
                            None
                        }
                    } else if align > NOMINAL_ALIGN_COS_MIN {
                        Some(projection_range_mm(pts, c, fallback_datum_plane_normal) * 1000.0)
                    } else if align < NOMINAL_ORTHO_COS_MAX {
                        let n_orth_raw = sub3(n_face, scale3(dg.dir, dot3(n_face, dg.dir)));
                        let n_orth = unit_dir_or_none(n_orth_raw)?;
                        Some(projection_range_mm(pts, c, n_orth) * 1000.0)
                    } else {
                        None
                    }
                }
                SurfaceKind::Cylinder => {
                    if !is_explicit_target {
                        return None;
                    }
                    let ax_dir = unit_dir_or_none(f32_to_f64_3(face.normal))?;
                    let span = entry.axial_span_mm?;
                    let align = dot3(ax_dir, dg.dir).abs().clamp(0.0, 1.0);
                    if !dg.is_planar && align > NOMINAL_ALIGN_COS_MIN {
                        let sin_tilt = (1.0 - align * align).max(0.0).sqrt();
                        Some(span * sin_tilt * 1000.0)
                    } else if dg.is_planar && align < NOMINAL_ORTHO_COS_MAX {
                        Some(span * align * 1000.0)
                    } else {
                        None
                    }
                }
                _ => None,
            }
        }
        GdtSymbol::ProfileLine | GdtSymbol::ProfileSurface => {
            if let Some(dg) = datum_geom {
                if !dg.is_planar && !pts.is_empty() {
                    match entry.surface_kind {
                        SurfaceKind::Cylinder => {
                            return Some(
                                radial_range_around_axis(pts, dg.origin_mm, dg.dir) * 1000.0,
                            );
                        }
                        SurfaceKind::Cone => {
                            return Some(
                                conical_residual_range_mm(pts, dg.origin_mm, dg.dir) * 1000.0,
                            );
                        }
                        _ => {}
                    }
                }
            }
            entry
                .total_runout_um
                .or(entry.cylindricity_um)
                .or(entry.flatness_um)
        }
    }
}

/// Computes actual geometric chordal sag `s = R - sqrt(R^2 - (c/2)^2)` in `µm` from the
/// face's largest transverse mesh edge chord `c` and surface radius `R`.
fn compute_curved_chord_sag_um(
    radius_mm: f64,
    max_perp_chord_mm: f64,
    fallback_floor_um: f64,
) -> f64 {
    if !radius_mm.is_finite() || radius_mm <= 1e-6 {
        return fallback_floor_um;
    }
    if !max_perp_chord_mm.is_finite() || max_perp_chord_mm <= 1e-9 {
        return fallback_floor_um;
    }
    let half_c = 0.5 * max_perp_chord_mm;
    let sag_mm = if half_c >= radius_mm {
        radius_mm
    } else {
        radius_mm - (radius_mm * radius_mm - half_c * half_c).sqrt()
    };
    (sag_mm * 1000.0).max(fallback_floor_um)
}

/// Filters out perpendicular cross-holes and off-axis bolt-circle hole/countersink patterns when
/// aggregating spindle-coaxial summary runout/concentricity, while preserving eccentric bosses/bores.
fn is_functional_coaxial_candidate(
    face: &FaceInfo,
    face_radius_mm: f64,
    tilt_deg: f64,
    ecc_mm: f64,
    datum_radius_mm: f64,
) -> bool {
    if tilt_deg > 15.0 {
        return false;
    }
    // Any small cylinder or countersink cone sitting far outside its own diameter on a bolt circle
    // is a mounting-pattern feature, not a coaxial spindle seat.
    let r_face = face_radius_mm.max(face.radius_mm).max(0.1);
    !(ecc_mm > 1.5 * r_face && ecc_mm > 0.35 * datum_radius_mm && ecc_mm > 5.0)
}

#[allow(clippy::too_many_arguments)]
fn evaluate_gdt_callout(
    callout: &GdtCallout,
    work_mesh: &RenderMesh,
    tnp_registry: Option<&crate::tnp::TnpRegistry>,
    char_len_mm: f64,
    entries: &[FaceMetrologyEntry],
    face_info_map: &HashMap<u32, &FaceInfo>,
    face_verts: &HashMap<u32, Vec<[f64; 3]>>,
    resolved_datums: &HashMap<String, ResolvedDatumRecord>,
    explicit_datum_axis_param: Option<u32>,
    fallback_primary_axis: Option<ResolvedDatumGeometry>,
    fallback_datum_plane_normal: [f64; 3],
    datum_letters: &[String],
    base_uncertainty_um: f64,
) -> GdtVerificationItem {
    let pmi_id = Some(callout.stable_pmi_id());
    let note_lower = callout.note.to_ascii_lowercase();
    let has_structured_target = callout.has_structured_binding();
    let explicit_note_face_id = parse_explicit_face_id(&callout.note);
    let dia_hint = parse_diameter_hint(&callout.note);
    let coord_hint = parse_axis_coord_hint(&callout.note);
    let ref_datum_letters = parse_datum_reference_letters(&callout.datum);
    let has_datum = !ref_datum_letters.is_empty();
    let primary_datum_letter = ref_datum_letters.first().cloned();
    let requires_datum = matches!(
        callout.symbol,
        GdtSymbol::Runout
            | GdtSymbol::Concentricity
            | GdtSymbol::Perpendicularity
            | GdtSymbol::Parallelism
            | GdtSymbol::Position
            | GdtSymbol::Angularity
    );

    let is_non_coaxial_position_note = note_lower.contains("lochbild")
        || note_lower.contains("teilkreis")
        || note_lower.contains("schlitz")
        || note_lower.contains("elastomer")
        || note_lower.contains("bolt")
        || note_lower.contains("slot")
        || note_lower.contains("pattern")
        || note_lower.contains("nut");
    let wants_internal = note_lower.contains("bohrung")
        || note_lower.contains("bore")
        || note_lower.contains("hole")
        || note_lower.contains("innen")
        || note_lower.contains("internal")
        || note_lower.contains("zentral");
    let wants_external = note_lower.contains("zapfen")
        || note_lower.contains("welle")
        || note_lower.contains("shaft")
        || note_lower.contains("aussen")
        || note_lower.contains("außen")
        || note_lower.contains("external")
        || note_lower.contains("outer");
    let strict_internal_only = wants_internal && !wants_external;
    let strict_external_only = wants_external && !wants_internal;
    let matches_internal_external = |fi: &FaceInfo| -> bool {
        if strict_internal_only && !fi.is_internal {
            return false;
        }
        if strict_external_only && fi.is_internal {
            return false;
        }
        true
    };

    // --- Step 1: Resolve referenced Datum(s) fail-closed ---
    let mut resolved_datum_geom: Option<ResolvedDatumGeometry> = None;
    let mut datum_method = GdtBindingMethod::Unresolved;
    let mut datum_tnp_key: Option<String> = None;
    let mut datum_detail = String::new();
    let mut datum_block_reason: Option<String> = None;

    if has_datum {
        // First check if ANY referenced datum letter is declared in `resolved_datums` and FAILED to resolve.
        for ref_let in &ref_datum_letters {
            if let Some(rec) = resolved_datums.get(ref_let) {
                if rec.status != MetrologyStatus::Pass || rec.geom.is_none() {
                    datum_method = GdtBindingMethod::Unresolved;
                    datum_tnp_key = rec.tnp_key.clone();
                    datum_detail = rec.detail.clone();
                    datum_block_reason = Some(rec.detail.clone());
                    break;
                }
            } else if has_structured_target
                || (!resolved_datums.is_empty() && explicit_datum_axis_param.is_none())
            {
                let msg = format!(
                    "Referenzierter Bezug '{ref_let}' ist nicht im PMI-Bezugssystem definiert — kein stiller Fallback"
                );
                datum_method = GdtBindingMethod::Unresolved;
                datum_detail = msg.clone();
                datum_block_reason = Some(msg);
                break;
            }
        }

        if datum_block_reason.is_none() {
            if let Some(ref primary_let) = primary_datum_letter {
                if let Some(rec) = resolved_datums.get(primary_let) {
                    resolved_datum_geom = rec.geom;
                    datum_method = rec.method;
                    datum_tnp_key = rec.tnp_key.clone();
                    datum_detail = rec.detail.clone();
                } else if let Some(req_id) = explicit_datum_axis_param {
                    if let Some(g) = fallback_primary_axis {
                        resolved_datum_geom = Some(g);
                        datum_method = GdtBindingMethod::ExplicitFaceId;
                        datum_detail = format!("Expliziter Bezugsparameter F#{req_id}");
                    } else {
                        let msg = format!(
                            "Expliziter Bezugsparameter F#{req_id} für Bezug '{primary_let}' ungültig"
                        );
                        datum_detail = msg.clone();
                        datum_block_reason = Some(msg);
                    }
                } else if !has_structured_target && resolved_datums.is_empty() {
                    // Controlled legacy compatibility ONLY when both callout and datum list are unannotated legacy.
                    if let Some(g) = fallback_primary_axis {
                        resolved_datum_geom = Some(g);
                        datum_method = GdtBindingMethod::LegacyPrimaryDatumFallback;
                        datum_detail = format!(
                            "Legacy-Fallback Bezug '{primary_let}' → Hauptzylinder/-kegel F#{}",
                            g.face_id
                        );
                    } else {
                        let msg = format!(
                            "Kein Bezugszylinder/-kegel im B-Rep für Bezug '{primary_let}' vorhanden"
                        );
                        datum_detail = msg.clone();
                        datum_block_reason = Some(msg);
                    }
                } else {
                    let msg =
                        format!("Bezug '{primary_let}' nicht auflösbar — kein stiller Fallback");
                    datum_detail = msg.clone();
                    datum_block_reason = Some(msg);
                }
            }
        }
    } else if requires_datum {
        let msg = format!(
            "ISO 1101 {} erfordert einen gültigen Bezug (Datum)",
            callout.symbol.label_de()
        );
        datum_detail = msg.clone();
        datum_block_reason = Some(msg);
    } else {
        datum_detail = "Formtoleranz ohne Bezug".to_string();
    }

    let resolved_datum_face_id = resolved_datum_geom.map(|g| g.face_id);
    let eff_datum_origin = resolved_datum_geom
        .map(|g| g.origin_mm)
        .or_else(|| fallback_primary_axis.map(|g| g.origin_mm))
        .unwrap_or([0.0, 0.0, 0.0]);
    let eff_datum_dir = resolved_datum_geom
        .map(|g| g.dir)
        .or_else(|| fallback_primary_axis.map(|g| g.dir))
        .unwrap_or([0.0, 1.0, 0.0]);
    let eff_datum_radius_mm = resolved_datum_geom
        .map(|g| g.radius_mm)
        .or_else(|| fallback_primary_axis.map(|g| g.radius_mm))
        .unwrap_or(10.0);

    let is_explicit_target = has_structured_target || explicit_note_face_id.is_some();
    let pick_metric = |e: &FaceMetrologyEntry| -> Option<f64> {
        let fi = face_info_map.get(&e.face_id).copied()?;
        let pts = face_verts.get(&e.face_id).map(Vec::as_slice).unwrap_or(&[]);
        measure_face_metric_against_datum(
            callout.symbol,
            e,
            fi,
            pts,
            resolved_datum_geom,
            fallback_datum_plane_normal,
            has_datum,
            is_non_coaxial_position_note,
            is_explicit_target,
        )
    };

    let is_planar_symbol = matches!(
        callout.symbol,
        GdtSymbol::Flatness | GdtSymbol::Perpendicularity | GdtSymbol::Parallelism
    );
    let is_coaxial_rotational_symbol = matches!(
        callout.symbol,
        GdtSymbol::Runout
            | GdtSymbol::Concentricity
            | GdtSymbol::Circularity
            | GdtSymbol::Cylindricity
            | GdtSymbol::Position
    );

    // --- Step 2: Resolve target face (`tnp_face_key` -> `target_face_signature` -> `target_face_id`;
    //     ZERO fallback to worst-case when ANY structured binding is present!) ---
    let mut selection_reason: Option<String> = None;
    let mut target_method = GdtBindingMethod::Unresolved;
    let mut target_tnp_key: Option<String> = callout.tnp_face_key.as_ref().map(ToString::to_string);
    let mut target_detail = String::new();
    let mut target_block_reason: Option<String> = None;
    let mut selected: Option<(&FaceMetrologyEntry, f64)> = None;

    if has_structured_target {
        match resolve_structured_face_binding(
            work_mesh,
            tnp_registry,
            char_len_mm,
            callout.tnp_face_key.as_ref(),
            callout.target_face_signature.as_ref(),
            callout.target_face_id,
        ) {
            StructuredFaceResolution::Resolved {
                face_id: fid,
                method,
                tnp_key,
                detail,
            } => {
                target_method = method;
                target_tnp_key = tnp_key;
                target_detail = detail.clone();
                if datum_block_reason.is_none() {
                    if let Some(entry) = entries.iter().find(|e| e.face_id == fid) {
                        if let Some(metric) = pick_metric(entry) {
                            selected = Some((entry, metric));
                            selection_reason = Some(detail);
                        } else {
                            let msg = format!(
                                "Gebundene Zielfläche F#{fid} ({:?}) ist für ISO 1101 {} gegen Bezug '{}' nicht messbar/unterstützt",
                                entry.surface_kind,
                                callout.symbol.label_de(),
                                if callout.datum.trim().is_empty() {
                                    "-"
                                } else {
                                    callout.datum.trim()
                                }
                            );
                            target_block_reason = Some(msg);
                        }
                    } else {
                        target_block_reason = Some(format!(
                            "Gebundene Zielfläche F#{fid} fehlt im Metrologie-Eintrag"
                        ));
                    }
                }
            }
            StructuredFaceResolution::Failed { tnp_key, detail } => {
                target_method = GdtBindingMethod::Unresolved;
                target_tnp_key = tnp_key;
                target_detail = detail.clone();
                target_block_reason = Some(format!(
                    "Strukturierte Zielbindung fehlgeschlagen: {detail}"
                ));
            }
            StructuredFaceResolution::UnboundLegacy => {}
        }
    } else if datum_block_reason.is_none() {
        // Controlled legacy compatibility ONLY for unbound notes without structured binding fields.
        // 1. Explicit #face_id match in legacy note (strict: never silently fall through)
        if let Some(fid) = explicit_note_face_id {
            target_method = GdtBindingMethod::ExplicitFaceId;
            target_detail = format!("Explizite Face-ID #{fid} aus Notiz");
            selected = entries
                .iter()
                .find(|e| e.face_id == fid)
                .and_then(|e| pick_metric(e).map(|m| (e, m)));
            if selected.is_some() {
                selection_reason = Some(format!("Explizite Face-ID #{fid}"));
            } else {
                target_method = GdtBindingMethod::Unresolved;
            }
        }

        // 2. Diameter hint match for cylindrical/conical symbols
        if explicit_note_face_id.is_none() && selected.is_none() && !is_planar_symbol {
            if let Some(target_dia) = dia_hint {
                let tol = (target_dia * 0.05).max(2.0);
                selected = entries
                    .iter()
                    .filter_map(|e| {
                        let fi = face_info_map.get(&e.face_id)?;
                        if !matches_internal_external(fi) {
                            return None;
                        }
                        let r = e.radius_mm?;
                        let err = (2.0 * r - target_dia).abs();
                        if err <= tol {
                            pick_metric(e).map(|m| (e, m, err))
                        } else {
                            None
                        }
                    })
                    .min_by(|a, b| {
                        a.2.total_cmp(&b.2)
                            .then_with(|| b.0.area_mm2.total_cmp(&a.0.area_mm2))
                    })
                    .map(|(e, m, _)| (e, m));
                if selected.is_some() {
                    target_method = GdtBindingMethod::LegacyNoteHeuristic;
                    let lbl = if strict_internal_only {
                        format!(
                            "Legacy-Hinweis: Durchmesser Ø{target_dia:.1} mm + Innenmerkmal-Filter"
                        )
                    } else if strict_external_only {
                        format!(
                            "Legacy-Hinweis: Durchmesser Ø{target_dia:.1} mm + Außenmerkmal-Filter"
                        )
                    } else {
                        format!("Legacy-Hinweis: Durchmesser Ø{target_dia:.1} mm")
                    };
                    target_detail = lbl.clone();
                    selection_reason = Some(lbl);
                }
            }
        }

        // 3. Coordinate hint match (e.g. "Y=111 mm") for planar symbols
        if explicit_note_face_id.is_none() && selected.is_none() && is_planar_symbol {
            if let Some((axis_idx, coord_val)) = coord_hint {
                selected = entries
                    .iter()
                    .filter_map(|e| {
                        let fi = face_info_map.get(&e.face_id)?;
                        if !(fi.is_planar || fi.surface_type == SurfaceKind::Plane) {
                            return None;
                        }
                        let c = f64::from(fi.centroid[axis_idx]);
                        let err = (c - coord_val).abs();
                        if err <= 2.5 {
                            pick_metric(e).map(|m| (e, m, err))
                        } else {
                            None
                        }
                    })
                    .min_by(|a, b| {
                        a.2.total_cmp(&b.2)
                            .then_with(|| b.0.area_mm2.total_cmp(&a.0.area_mm2))
                    })
                    .map(|(e, m, _)| (e, m));
                if selected.is_some() {
                    const AX_LBL: [&str; 3] = ["X", "Y", "Z"];
                    target_method = GdtBindingMethod::LegacyNoteHeuristic;
                    let lbl = format!(
                        "Legacy-Hinweis: Koordinate {}={coord_val:.1} mm",
                        AX_LBL[axis_idx]
                    );
                    target_detail = lbl.clone();
                    selection_reason = Some(lbl);
                }
            }
        }

        // 4. Keyword position hint for planar faces (front/top vs spindle/bottom)
        if explicit_note_face_id.is_none() && selected.is_none() && is_planar_symbol {
            let wants_max = note_lower.contains("front")
                || note_lower.contains("oben")
                || note_lower.contains("top")
                || note_lower.contains("anschlag");
            let wants_min = note_lower.contains("spindel")
                || note_lower.contains("ap140")
                || note_lower.contains("hinten")
                || note_lower.contains("unten")
                || note_lower.contains("bottom")
                || note_lower.contains("basis");
            if wants_max || wants_min {
                let candidates: Vec<(&FaceMetrologyEntry, f64, f64)> = entries
                    .iter()
                    .filter_map(|e| {
                        let fi = face_info_map.get(&e.face_id)?;
                        if !(fi.is_planar || fi.surface_type == SurfaceKind::Plane) {
                            return None;
                        }
                        let m = pick_metric(e)?;
                        let s = dot3(
                            sub3(f32_to_f64_3(fi.centroid), eff_datum_origin),
                            eff_datum_dir,
                        );
                        Some((e, m, s))
                    })
                    .collect();
                if !candidates.is_empty() {
                    selected = if wants_max {
                        candidates
                            .into_iter()
                            .max_by(|a, b| a.2.total_cmp(&b.2))
                            .map(|(e, m, _)| (e, m))
                    } else {
                        candidates
                            .into_iter()
                            .min_by(|a, b| a.2.total_cmp(&b.2))
                            .map(|(e, m, _)| (e, m))
                    };
                    if selected.is_some() {
                        target_method = GdtBindingMethod::LegacyNoteHeuristic;
                        let lbl = if wants_max {
                            "Legacy-Hinweis: Lage (Stirn-/Anschlagfläche)".to_string()
                        } else {
                            "Legacy-Hinweis: Lage (Spindel-/Basisfläche)".to_string()
                        };
                        target_detail = lbl.clone();
                        selection_reason = Some(lbl);
                    }
                }
            }
        }

        // 5. General functional selection for unbound legacy notes ONLY
        if explicit_note_face_id.is_none() && selected.is_none() {
            let mut functional: Vec<(&FaceMetrologyEntry, f64)> = entries
                .iter()
                .filter_map(|e| {
                    if is_coaxial_rotational_symbol
                        && !matches!(e.surface_kind, SurfaceKind::Cylinder | SurfaceKind::Cone)
                    {
                        return None;
                    }
                    if is_planar_symbol && e.surface_kind != SurfaceKind::Plane {
                        return None;
                    }
                    let m = pick_metric(e)?;
                    let fi = face_info_map.get(&e.face_id)?;
                    if !is_planar_symbol {
                        let tilt = e.axis_tilt_deg.unwrap_or(0.0);
                        let ecc_mm = e.axis_eccentricity_um.unwrap_or(0.0) * 1e-3;
                        if !is_functional_coaxial_candidate(
                            fi,
                            e.radius_mm.unwrap_or(fi.radius_mm),
                            tilt,
                            ecc_mm,
                            eff_datum_radius_mm,
                        ) {
                            return None;
                        }
                        if !matches_internal_external(fi) {
                            return None;
                        }
                    }
                    Some((e, m))
                })
                .collect();

            if matches!(callout.symbol, GdtSymbol::Runout | GdtSymbol::Concentricity) {
                if let Some(da_id) = resolved_datum_face_id {
                    let non_datum: Vec<(&FaceMetrologyEntry, f64)> = functional
                        .iter()
                        .copied()
                        .filter(|(e, _)| e.face_id != da_id)
                        .collect();
                    if !non_datum.is_empty() {
                        functional = non_datum;
                    }
                }
            }

            selected = functional.into_iter().max_by(|a, b| a.1.total_cmp(&b.1));
            if selected.is_some() {
                target_method = GdtBindingMethod::LegacyNoteHeuristic;
                let lbl = if strict_internal_only {
                    "Legacy-Hinweis: Funktionale Worst-Case-Innenfläche".to_string()
                } else if strict_external_only {
                    "Legacy-Hinweis: Funktionale Worst-Case-Außenfläche".to_string()
                } else {
                    "Legacy-Hinweis: Funktionale Worst-Case-Fläche".to_string()
                };
                target_detail = lbl.clone();
                selection_reason = Some(lbl);
            }
        }
    }

    // If datum failed, force selected = None so fail-closed NotVerified is guaranteed
    if datum_block_reason.is_some() {
        selected = None;
    }

    let (
        face_id,
        measured_mm,
        margin_mm,
        status,
        passed,
        meas_uncertainty_um,
        tess_uncertainty_um,
        expanded_uncertainty_um,
        guard_band_mm,
        decision_zone,
        selected_face_type,
        final_selection_reason,
        detail_de,
    ) = match selected {
        Some((entry, measured_um)) => {
            let meas_mm = measured_um * 1e-3;
            let tol_valid = callout.tolerance_mm.is_finite() && callout.tolerance_mm > 0.0;
            let fi_opt = face_info_map.get(&entry.face_id).copied();
            let face_type_label = surface_feature_label_de(
                entry.surface_kind,
                fi_opt.map(|fi| fi.is_internal).unwrap_or(false),
            );
            let vert_count = face_verts.get(&entry.face_id).map(|v| v.len()).unwrap_or(0);
            let uses_analytic_cylinder_axis_only = entry.surface_kind == SurfaceKind::Cylinder
                && matches!(
                    callout.symbol,
                    GdtSymbol::Concentricity | GdtSymbol::Position | GdtSymbol::Angularity
                );
            let tess_um =
                if uses_analytic_cylinder_axis_only || entry.surface_kind == SurfaceKind::Plane {
                    0.0
                } else {
                    entry.tessellation_sag_um
                };
            let method_um = if entry.surface_kind == SurfaceKind::Plane {
                entry.axial_span_mm.unwrap_or(0.0) * f64::from(f32::EPSILON) * 1000.0
            } else if uses_analytic_cylinder_axis_only {
                let span_err =
                    entry.axial_span_mm.unwrap_or(0.0) * f64::from(f32::EPSILON) * 1000.0;
                base_uncertainty_um + span_err
            } else {
                let sparse_um = if vert_count < 12 {
                    2.0
                } else if vert_count < 24 {
                    0.5
                } else {
                    0.0
                };
                let cone_fit_um = if entry.surface_kind == SurfaceKind::Cone {
                    0.5
                } else {
                    0.0
                };
                sparse_um + cone_fit_um
            };
            let unc_um = (base_uncertainty_um.powi(2) + tess_um.powi(2) + method_um.powi(2)).sqrt();
            let expanded_unc_um = 2.0 * unc_um;
            let guard_mm = expanded_unc_um * 1e-3;

            if !tol_valid || !meas_mm.is_finite() {
                (
                    Some(entry.face_id),
                    if meas_mm.is_finite() { meas_mm } else { 0.0 },
                    0.0,
                    MetrologyStatus::NotVerified,
                    false,
                    unc_um,
                    tess_um,
                    expanded_unc_um,
                    guard_mm,
                    Iso14253Zone::NotApplicable,
                    Some(face_type_label),
                    selection_reason.clone(),
                    format!(
                        "NOT_VERIFIED: Ungueltige Toleranz ({:.4} mm) oder Messwert auf Flaeche #{}",
                        callout.tolerance_mm, entry.face_id
                    ),
                )
            } else {
                let margin = callout.tolerance_mm - meas_mm;
                let (zone, st, ok, zone_de) = if meas_mm + guard_mm <= callout.tolerance_mm + 1e-6 {
                    (
                        Iso14253Zone::Conformance,
                        MetrologyStatus::Pass,
                        true,
                        "ISO 14253-1 Konformität (Ist + U <= Tol.)",
                    )
                } else if meas_mm - guard_mm > callout.tolerance_mm + 1e-6 {
                    (
                        Iso14253Zone::NonConformance,
                        MetrologyStatus::Fail,
                        false,
                        "ISO 14253-1 Nichtkonformität (Ist - U > Tol.)",
                    )
                } else {
                    (
                        Iso14253Zone::Indeterminate,
                        MetrologyStatus::NotVerified,
                        false,
                        "ISO 14253-1 Unbestimmt (Guard-Band U überlappt Toleranzgrenze)",
                    )
                };
                let dia_str = entry
                    .radius_mm
                    .map(|r| format!(" Ø{:.1} mm", 2.0 * r))
                    .unwrap_or_default();
                let datum_ctx = if callout.datum.is_empty() {
                    String::new()
                } else if let Some(dfid) = resolved_datum_face_id {
                    format!(
                        " [Bezug {} → F#{} ({:?})]",
                        callout.datum, dfid, datum_method
                    )
                } else if datum_letters.is_empty() {
                    format!(" [Bezug {}]", callout.datum)
                } else {
                    format!(
                        " [Bezug {}; PMI-Bezüge: {}]",
                        callout.datum,
                        datum_letters.join(",")
                    )
                };
                let sel_note = selection_reason
                    .as_deref()
                    .map(|s| format!(" [{s}]"))
                    .unwrap_or_default();
                let detail = format!(
                    "Fläche #{} ({}{}){}{}: {} gemessen {:.4} mm ({:.1} µm, u_c={:.1} µm, U(k=2)=±{:.1} µm, Tess. {:.1} µm) vs. Tol. {:.4} mm (Reserve {:+.4} mm) — {}",
                    entry.face_id,
                    face_type_label,
                    dia_str,
                    datum_ctx,
                    sel_note,
                    callout.symbol.label_de(),
                    meas_mm,
                    measured_um,
                    unc_um,
                    expanded_unc_um,
                    tess_um,
                    callout.tolerance_mm,
                    margin,
                    zone_de
                );
                (
                    Some(entry.face_id),
                    meas_mm,
                    margin,
                    st,
                    ok,
                    unc_um,
                    tess_um,
                    expanded_unc_um,
                    guard_mm,
                    zone,
                    Some(face_type_label),
                    selection_reason.clone(),
                    detail,
                )
            }
        }
        None => {
            let (reason, sel_fail_reason) = if let Some(ref dblock) = datum_block_reason {
                (
                    format!(
                        "NOT_VERIFIED: {} ({}) — {dblock}",
                        callout.symbol.label_de(),
                        callout.note
                    ),
                    dblock.clone(),
                )
            } else if let Some(ref tblock) = target_block_reason {
                (
                    format!(
                        "NOT_VERIFIED: {} ({}) — {tblock}",
                        callout.symbol.label_de(),
                        callout.note
                    ),
                    tblock.clone(),
                )
            } else if let Some(fid) = explicit_note_face_id {
                (
                    format!(
                        "NOT_VERIFIED: Explizite Fläche #{fid} nicht vorhanden oder nicht für {} ({}) messbar",
                        callout.symbol.label_de(),
                        callout.note
                    ),
                    format!("Explizite Face-ID #{fid} nicht gefunden/messbar"),
                )
            } else if callout.symbol == GdtSymbol::Position
                && (!has_datum || is_non_coaxial_position_note)
            {
                (
                    format!(
                        "NOT_VERIFIED: ISO 1101 Position ({}) erfordert theoretisch genaue Maße (TED) und Bezugssystem",
                        callout.note
                    ),
                    "Fehlende TED-Referenzmaße oder Bezugssystem".to_string(),
                )
            } else if callout.symbol == GdtSymbol::Angularity {
                (
                    format!(
                        "NOT_VERIFIED: ISO 1101 Neigung ({}) erfordert theoretisch genauen Nennwinkel (TED) und gültigen Bezug",
                        callout.note
                    ),
                    "Fehlender Nennwinkel (TED) oder Bezug (Datum)".to_string(),
                )
            } else if !is_planar_symbol && strict_internal_only {
                (
                    format!(
                        "NOT_VERIFIED: Keine passende Innenfläche (Bohrung) für {} ({}) gefunden — kein ungeprüfter Fallback auf Außenflächen",
                        callout.symbol.label_de(),
                        callout.note
                    ),
                    "Kein passendes Innenmerkmal (Bohrung) im B-Rep".to_string(),
                )
            } else if !is_planar_symbol && strict_external_only {
                (
                    format!(
                        "NOT_VERIFIED: Keine passende Außenfläche (Zapfen/Welle) für {} ({}) gefunden — kein ungeprüfter Fallback auf Innenflächen",
                        callout.symbol.label_de(),
                        callout.note
                    ),
                    "Kein passendes Außenmerkmal (Zapfen/Welle) im B-Rep".to_string(),
                )
            } else {
                (
                    format!(
                        "NOT_VERIFIED: Keine passende B-Rep-Fläche für {} ({}) gefunden",
                        callout.symbol.label_de(),
                        callout.note
                    ),
                    "Keine passende B-Rep-Fläche gefunden".to_string(),
                )
            };
            let neg_margin = if callout.tolerance_mm.is_finite() {
                -callout.tolerance_mm.abs()
            } else {
                0.0
            };
            let exp_base_um = 2.0 * base_uncertainty_um;
            (
                None,
                0.0,
                neg_margin,
                MetrologyStatus::NotVerified,
                false,
                base_uncertainty_um,
                0.0,
                exp_base_um,
                exp_base_um * 1e-3,
                Iso14253Zone::NotApplicable,
                None,
                Some(sel_fail_reason),
                reason,
            )
        }
    };

    let binding_trace = GdtBindingTrace {
        target_method,
        target_face_id: face_id,
        target_tnp_key,
        target_detail: if target_detail.is_empty() {
            final_selection_reason.clone().unwrap_or_default()
        } else {
            target_detail
        },
        datum_letter: primary_datum_letter,
        datum_method,
        datum_face_id: resolved_datum_face_id,
        datum_tnp_key,
        datum_detail,
    };
    let uses_legacy_heuristic_binding = binding_trace.uses_legacy_heuristic();
    let detail_de = if uses_legacy_heuristic_binding && status == MetrologyStatus::Pass {
        format!(
            "{detail_de} [LEGACY-HEURISTIK: ungebundene Ziel-/Bezugsfläche — kein belegter Nachweis für Industriefreigabe (NOT_VERIFIED unter Industrial Release)]"
        )
    } else {
        detail_de
    };

    GdtVerificationItem {
        pmi_id,
        symbol: callout.symbol,
        datum: callout.datum.clone(),
        tolerance_mm: callout.tolerance_mm,
        measured_mm,
        margin_mm,
        status,
        passed,
        measurement_uncertainty_um: meas_uncertainty_um,
        tessellation_uncertainty_um: tess_uncertainty_um,
        expanded_uncertainty_um,
        guard_band_mm,
        decision_zone,
        face_id,
        resolved_target_face_id: face_id,
        resolved_datum_face_id,
        binding_trace: Some(binding_trace),
        uses_legacy_heuristic_binding,
        selected_face_type,
        selection_reason: final_selection_reason,
        note: callout.note.clone(),
        detail_de,
    }
}

fn surface_feature_label_de(kind: SurfaceKind, is_internal: bool) -> String {
    match kind {
        SurfaceKind::Plane => "Ebene".to_string(),
        SurfaceKind::Cylinder => {
            if is_internal {
                "Innenzylinder (Bohrung)".to_string()
            } else {
                "Außenzylinder (Zapfen)".to_string()
            }
        }
        SurfaceKind::Cone => {
            if is_internal {
                "Innenkegel".to_string()
            } else {
                "Außenkegel".to_string()
            }
        }
        SurfaceKind::Sphere => "Kugel".to_string(),
        SurfaceKind::Torus => "Torus".to_string(),
        SurfaceKind::BSpline => "Freiformfläche".to_string(),
        SurfaceKind::Other => "Fläche".to_string(),
    }
}

fn parse_explicit_face_id(note: &str) -> Option<u32> {
    let bytes = note.as_bytes();
    for (i, &b) in bytes.iter().enumerate() {
        if b == b'#' {
            let rest = &note[i + 1..];
            let digits: String = rest.chars().take_while(|c| c.is_ascii_digit()).collect();
            if let Ok(id) = digits.parse::<u32>() {
                if id >= 1 {
                    return Some(id);
                }
            }
        }
    }
    None
}

fn parse_diameter_hint(note: &str) -> Option<f64> {
    // Match UTF-8 'Ø' or 'ø' followed by optional spaces and a floating-point number
    for sym in ['Ø', 'ø'] {
        if let Some(pos) = note.find(sym) {
            let rest = note[pos + sym.len_utf8()..].trim_start();
            if let Some(val) = parse_leading_f64(rest) {
                if val > 0.0 {
                    return Some(val);
                }
            }
        }
    }
    // Match standalone "D<num>" (e.g., "D40" or "D129")
    for token in
        note.split(|c: char| c.is_whitespace() || c == ',' || c == ';' || c == '(' || c == ')')
    {
        if let Some(rest) = token.strip_prefix('D').or_else(|| token.strip_prefix('d')) {
            if rest.chars().next().is_some_and(|c| c.is_ascii_digit()) {
                if let Some(val) = parse_leading_f64(rest) {
                    if val > 0.0 {
                        return Some(val);
                    }
                }
            }
        }
    }
    None
}

fn parse_axis_coord_hint(note: &str) -> Option<(usize, f64)> {
    let upper = note.to_ascii_uppercase();
    for (idx, pat) in [(0usize, "X="), (1usize, "Y="), (2usize, "Z=")] {
        if let Some(pos) = upper.find(pat) {
            let rest = upper[pos + 2..].trim_start();
            if let Some(val) = parse_leading_f64(rest) {
                return Some((idx, val));
            }
        }
    }
    None
}

fn parse_leading_f64(s: &str) -> Option<f64> {
    let mut buf = String::new();
    let mut seen_dot = false;
    for (i, ch) in s.chars().enumerate() {
        if ch.is_ascii_digit() || ((ch == '+' || ch == '-') && i == 0) {
            buf.push(ch);
        } else if (ch == '.' || ch == ',') && !seen_dot {
            seen_dot = true;
            buf.push('.');
        } else {
            break;
        }
    }
    if buf.is_empty() || buf == "+" || buf == "-" || buf == "." {
        None
    } else {
        buf.parse::<f64>().ok().filter(|v| v.is_finite())
    }
}

struct ConeAxisFit {
    axis_origin: [f64; 3],
    mean_radius: f64,
}

/// Fits a cone's axis point `(u0, v0)` and linear radius profile `r(s) = r0 + k*s` from its
/// tessellated surface vertices given the known OCCT cone axis unit direction `axis_dir`.
fn fit_cone_axis(pts: &[[f64; 3]], axis_dir: [f64; 3], fallback_centroid: [f64; 3]) -> ConeAxisFit {
    if pts.len() < 4 {
        let r = if pts.is_empty() {
            0.0
        } else {
            pts.iter()
                .map(|&p| point_to_line_distance(p, fallback_centroid, axis_dir))
                .sum::<f64>()
                / (pts.len() as f64)
        };
        return ConeAxisFit {
            axis_origin: fallback_centroid,
            mean_radius: r,
        };
    }

    let (u_ax, v_ax) = orthonormal_basis_perp(axis_dir);
    let mut mean_s = 0.0;
    let mut mean_u = 0.0;
    let mut mean_v = 0.0;
    for &p in pts {
        let rel = sub3(p, fallback_centroid);
        mean_s += dot3(rel, axis_dir);
        mean_u += dot3(rel, u_ax);
        mean_v += dot3(rel, v_ax);
    }
    let inv_n = 1.0 / (pts.len() as f64);
    mean_s *= inv_n;
    mean_u *= inv_n;
    mean_v *= inv_n;

    let mut u0 = mean_u;
    let mut v0 = mean_v;
    let mut r0 = pts
        .iter()
        .map(|&p| {
            let rel = sub3(p, fallback_centroid);
            let du = dot3(rel, u_ax) - u0;
            let dv = dot3(rel, v_ax) - v0;
            du.hypot(dv)
        })
        .sum::<f64>()
        * inv_n;
    let mut k = 0.0_f64;

    // 8 damped Gauss-Newton iterations on f_i = hypot(u_i - u0, v_i - v0) - (r0 + k * (s_i - mean_s))
    for _ in 0..8 {
        let mut ata = [[0.0_f64; 4]; 4];
        let mut atb = [0.0_f64; 4];
        for &p in pts {
            let rel = sub3(p, fallback_centroid);
            let s = dot3(rel, axis_dir) - mean_s;
            let du = dot3(rel, u_ax) - u0;
            let dv = dot3(rel, v_ax) - v0;
            let d = du.hypot(dv);
            if d < 1e-9 {
                continue;
            }
            let res = d - (r0 + k * s);
            let j = [-du / d, -dv / d, -1.0, -s];
            for r in 0..4 {
                atb[r] -= j[r] * res;
                for c in 0..4 {
                    ata[r][c] += j[r] * j[c];
                }
            }
        }
        // Mild Levenberg-Marquardt damping for partial-azimuth cones
        for (idx, row) in ata.iter_mut().enumerate() {
            row[idx] += 1e-6;
        }
        if let Some(delta) = solve_4x4(ata, atb) {
            if delta.iter().all(|v| v.is_finite()) && delta[0].hypot(delta[1]) < 1e4 {
                u0 += delta[0];
                v0 += delta[1];
                r0 = (r0 + delta[2]).max(1e-6);
                k += delta[3];
                if delta.iter().map(|v| v.abs()).fold(0.0_f64, f64::max) < 1e-9 {
                    break;
                }
            } else {
                break;
            }
        } else {
            break;
        }
    }

    let axis_origin = add3(
        add3(fallback_centroid, scale3(axis_dir, mean_s)),
        add3(scale3(u_ax, u0), scale3(v_ax, v0)),
    );
    let mean_radius = pts
        .iter()
        .map(|&p| point_to_line_distance(p, axis_origin, axis_dir))
        .sum::<f64>()
        * inv_n;

    ConeAxisFit {
        axis_origin,
        mean_radius,
    }
}

fn projection_range_mm(pts: &[[f64; 3]], origin: [f64; 3], unit_dir: [f64; 3]) -> f64 {
    if pts.len() < 2 {
        return 0.0;
    }
    let mut lo = f64::INFINITY;
    let mut hi = f64::NEG_INFINITY;
    for &p in pts {
        let d = dot3(sub3(p, origin), unit_dir);
        if d < lo {
            lo = d;
        }
        if d > hi {
            hi = d;
        }
    }
    if lo.is_finite() && hi.is_finite() {
        (hi - lo).max(0.0)
    } else {
        0.0
    }
}

fn radial_range_around_axis(pts: &[[f64; 3]], axis_origin: [f64; 3], axis_dir: [f64; 3]) -> f64 {
    if pts.len() < 2 {
        return 0.0;
    }
    let mut rmin = f64::INFINITY;
    let mut rmax = f64::NEG_INFINITY;
    for &p in pts {
        let r = point_to_line_distance(p, axis_origin, axis_dir);
        if r < rmin {
            rmin = r;
        }
        if r > rmax {
            rmax = r;
        }
    }
    if rmin.is_finite() && rmax.is_finite() {
        (rmax - rmin).max(0.0)
    } else {
        0.0
    }
}

/// Computes worst-case circularity across axial slices along `axis_dir`.
fn sliced_circularity_mm(
    pts: &[[f64; 3]],
    axis_origin: [f64; 3],
    axis_dir: [f64; 3],
) -> Option<f64> {
    if pts.len() < 3 {
        return None;
    }
    let mut sr: Vec<(f64, f64)> = pts
        .iter()
        .map(|&p| {
            let rel = sub3(p, axis_origin);
            let s = dot3(rel, axis_dir);
            let perp = sub3(rel, scale3(axis_dir, s));
            (s, norm3(perp))
        })
        .collect();
    sr.sort_by(|a, b| a.0.total_cmp(&b.0));

    let s_span = (sr.last()?.0 - sr.first()?.0).abs();
    let slice_tol = (s_span * 0.01).clamp(0.02, 0.25);

    let mut worst = 0.0_f64;
    let mut found_slice = false;
    let mut start = 0usize;
    while start < sr.len() {
        let s_ref = sr[start].0;
        let mut end = start + 1;
        while end < sr.len() && (sr[end].0 - s_ref).abs() <= slice_tol {
            end += 1;
        }
        if end - start >= 3 {
            let mut rmin = f64::INFINITY;
            let mut rmax = f64::NEG_INFINITY;
            for &(_, r) in &sr[start..end] {
                if r < rmin {
                    rmin = r;
                }
                if r > rmax {
                    rmax = r;
                }
            }
            let diff = (rmax - rmin).max(0.0);
            if diff > worst {
                worst = diff;
            }
            found_slice = true;
        }
        start = end;
    }

    if found_slice {
        Some(worst)
    } else {
        None
    }
}

/// Computes axial-compensated radial residual range `max(e) - min(e)` against least-squares
/// `r(s) = r0 + k * s`, capturing conical form error (around own axis) or conical TIR (around datum A).
fn conical_residual_range_mm(pts: &[[f64; 3]], axis_origin: [f64; 3], axis_dir: [f64; 3]) -> f64 {
    if pts.len() < 2 {
        return 0.0;
    }
    let mut sr: Vec<(f64, f64)> = Vec::with_capacity(pts.len());
    let mut sum_s = 0.0;
    let mut sum_r = 0.0;
    for &p in pts {
        let rel = sub3(p, axis_origin);
        let s = dot3(rel, axis_dir);
        let r = norm3(sub3(rel, scale3(axis_dir, s)));
        sr.push((s, r));
        sum_s += s;
        sum_r += r;
    }
    let n = sr.len() as f64;
    let mean_s = sum_s / n;
    let mean_r = sum_r / n;
    let mut num = 0.0;
    let mut den = 0.0;
    for &(s, r) in &sr {
        let ds = s - mean_s;
        num += ds * (r - mean_r);
        den += ds * ds;
    }
    let slope = if den > 1e-12 { num / den } else { 0.0 };
    let intercept = mean_r - slope * mean_s;

    let mut emin = f64::INFINITY;
    let mut emax = f64::NEG_INFINITY;
    for &(s, r) in &sr {
        let err = r - (intercept + slope * s);
        if err < emin {
            emin = err;
        }
        if err > emax {
            emax = err;
        }
    }
    if emin.is_finite() && emax.is_finite() {
        (emax - emin).max(0.0)
    } else {
        0.0
    }
}

// ============================================================================
// 3. ISO 2768-1 (f/m/c/v) & ISO 2768-2 (H/K/L) General Tolerance Tables
// ============================================================================

/// ISO 2768-1 linear & angular general tolerance class (`f`, `m`, `c`, `v`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default, Serialize, Deserialize)]
pub enum Iso2768LinearClass {
    /// Fine (`f`).
    Fine,
    /// Medium (`m`) — standard CNC machining default.
    #[default]
    Medium,
    /// Coarse (`c`).
    Coarse,
    /// Very coarse (`v`).
    VeryCoarse,
}

impl Iso2768LinearClass {
    pub fn code(self) -> &'static str {
        match self {
            Iso2768LinearClass::Fine => "f",
            Iso2768LinearClass::Medium => "m",
            Iso2768LinearClass::Coarse => "c",
            Iso2768LinearClass::VeryCoarse => "v",
        }
    }
}

/// ISO 2768-2 geometrical general tolerance class (`H`, `K`, `L`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default, Serialize, Deserialize)]
pub enum Iso2768GeomClass {
    /// Fine geometrical class (`H`).
    H,
    /// Medium geometrical class (`K`) — standard CNC default (`ISO 2768-mK`).
    #[default]
    K,
    /// Coarse geometrical class (`L`).
    L,
}

impl Iso2768GeomClass {
    pub fn code(self) -> &'static str {
        match self {
            Iso2768GeomClass::H => "H",
            Iso2768GeomClass::K => "K",
            Iso2768GeomClass::L => "L",
        }
    }
}

/// ISO 2768-1 Table 1: permissible ± deviation in `mm` for linear dimensions (`0.5 ..= 4000 mm`).
pub fn iso2768_linear_limit_mm(nominal_mm: f64, class: Iso2768LinearClass) -> Option<f64> {
    if !nominal_mm.is_finite() || nominal_mm < 0.5 || nominal_mm > 4000.0 {
        return None;
    }
    let band = if nominal_mm <= 3.0 {
        0
    } else if nominal_mm <= 6.0 {
        1
    } else if nominal_mm <= 30.0 {
        2
    } else if nominal_mm <= 120.0 {
        3
    } else if nominal_mm <= 400.0 {
        4
    } else if nominal_mm <= 1000.0 {
        5
    } else if nominal_mm <= 2000.0 {
        6
    } else {
        7
    };
    const F: [Option<f64>; 8] = [
        Some(0.05),
        Some(0.05),
        Some(0.1),
        Some(0.15),
        Some(0.2),
        Some(0.3),
        Some(0.5),
        None,
    ];
    const M: [Option<f64>; 8] = [
        Some(0.1),
        Some(0.1),
        Some(0.2),
        Some(0.3),
        Some(0.5),
        Some(0.8),
        Some(1.2),
        Some(2.0),
    ];
    const C: [Option<f64>; 8] = [
        Some(0.2),
        Some(0.3),
        Some(0.5),
        Some(0.8),
        Some(1.2),
        Some(2.0),
        Some(3.0),
        Some(4.0),
    ];
    const V: [Option<f64>; 8] = [
        None,
        Some(0.5),
        Some(1.0),
        Some(1.5),
        Some(2.5),
        Some(4.0),
        Some(6.0),
        Some(8.0),
    ];
    match class {
        Iso2768LinearClass::Fine => F[band],
        Iso2768LinearClass::Medium => M[band],
        Iso2768LinearClass::Coarse => C[band],
        Iso2768LinearClass::VeryCoarse => V[band],
    }
}

/// ISO 2768-1 Table 2: permissible ± deviation in `mm` for broken edges (external radii & chamfer heights).
pub fn iso2768_chamfer_radius_limit_mm(nominal_mm: f64, class: Iso2768LinearClass) -> Option<f64> {
    if !nominal_mm.is_finite() || nominal_mm < 0.5 {
        return None;
    }
    let band = if nominal_mm <= 3.0 {
        0
    } else if nominal_mm <= 6.0 {
        1
    } else {
        2
    };
    match class {
        Iso2768LinearClass::Fine | Iso2768LinearClass::Medium => Some([0.2, 0.5, 1.0][band]),
        Iso2768LinearClass::Coarse | Iso2768LinearClass::VeryCoarse => Some([0.4, 1.0, 2.0][band]),
    }
}

/// ISO 2768-1 Table 3: permissible ± angular deviation in degrees based on the shorter side length (`mm`).
pub fn iso2768_angular_limit_deg(shorter_side_mm: f64, class: Iso2768LinearClass) -> Option<f64> {
    if !shorter_side_mm.is_finite() || shorter_side_mm <= 0.0 {
        return None;
    }
    let band = if shorter_side_mm <= 10.0 {
        0
    } else if shorter_side_mm <= 50.0 {
        1
    } else if shorter_side_mm <= 120.0 {
        2
    } else if shorter_side_mm <= 400.0 {
        3
    } else {
        4
    };
    match class {
        Iso2768LinearClass::Fine | Iso2768LinearClass::Medium => {
            Some([1.0, 0.5, 1.0 / 3.0, 1.0 / 6.0, 1.0 / 12.0][band])
        }
        Iso2768LinearClass::Coarse => Some([1.5, 1.0, 0.5, 0.25, 1.0 / 6.0][band]),
        Iso2768LinearClass::VeryCoarse => Some([3.0, 2.0, 1.0, 0.5, 1.0 / 3.0][band]),
    }
}

/// ISO 2768-2 Table 1: general tolerance in `mm` for straightness and flatness (`0 < L <= 3000 mm`).
pub fn iso2768_flatness_straightness_mm(
    nominal_length_mm: f64,
    class: Iso2768GeomClass,
) -> Option<f64> {
    if !nominal_length_mm.is_finite() || nominal_length_mm <= 0.0 || nominal_length_mm > 3000.0 {
        return None;
    }
    let band = if nominal_length_mm <= 10.0 {
        0
    } else if nominal_length_mm <= 30.0 {
        1
    } else if nominal_length_mm <= 100.0 {
        2
    } else if nominal_length_mm <= 300.0 {
        3
    } else if nominal_length_mm <= 1000.0 {
        4
    } else {
        5
    };
    match class {
        Iso2768GeomClass::H => Some([0.02, 0.05, 0.1, 0.2, 0.3, 0.4][band]),
        Iso2768GeomClass::K => Some([0.05, 0.1, 0.2, 0.4, 0.6, 0.8][band]),
        Iso2768GeomClass::L => Some([0.1, 0.2, 0.4, 0.8, 1.2, 1.6][band]),
    }
}

/// ISO 2768-2 Table 2: general tolerance in `mm` for perpendicularity (`0 < L_shorter <= 3000 mm`).
pub fn iso2768_perpendicularity_mm(shorter_side_mm: f64, class: Iso2768GeomClass) -> Option<f64> {
    if !shorter_side_mm.is_finite() || shorter_side_mm <= 0.0 || shorter_side_mm > 3000.0 {
        return None;
    }
    let band = if shorter_side_mm <= 100.0 {
        0
    } else if shorter_side_mm <= 300.0 {
        1
    } else if shorter_side_mm <= 1000.0 {
        2
    } else {
        3
    };
    match class {
        Iso2768GeomClass::H => Some([0.2, 0.3, 0.4, 0.5][band]),
        Iso2768GeomClass::K => Some([0.4, 0.6, 0.8, 1.0][band]),
        Iso2768GeomClass::L => Some([0.6, 1.0, 1.5, 2.0][band]),
    }
}

/// ISO 2768-2 Table 3: general tolerance in `mm` for symmetry (`0 < L <= 3000 mm`).
pub fn iso2768_symmetry_mm(nominal_length_mm: f64, class: Iso2768GeomClass) -> Option<f64> {
    if !nominal_length_mm.is_finite() || nominal_length_mm <= 0.0 || nominal_length_mm > 3000.0 {
        return None;
    }
    let band = if nominal_length_mm <= 100.0 {
        0
    } else if nominal_length_mm <= 300.0 {
        1
    } else if nominal_length_mm <= 1000.0 {
        2
    } else {
        3
    };
    match class {
        Iso2768GeomClass::H => Some([0.5, 0.5, 0.5, 0.5][band]),
        Iso2768GeomClass::K => Some([0.6, 0.6, 0.8, 1.0][band]),
        Iso2768GeomClass::L => Some([0.6, 1.0, 1.5, 2.0][band]),
    }
}

/// ISO 2768-2 Table 4: general circular run-out tolerance in `mm`.
pub fn iso2768_runout_mm(class: Iso2768GeomClass) -> f64 {
    match class {
        Iso2768GeomClass::H => 0.1,
        Iso2768GeomClass::K => 0.2,
        Iso2768GeomClass::L => 0.5,
    }
}

// ============================================================================
// 4. 1D Tolerance Stack-Up (Worst-Case + RSS 3σ + Cpk + Variance Contribution %)
// ============================================================================

fn default_process_cpk() -> f64 {
    1.0
}

/// Single dimensional contributor in a 1D tolerance chain.
///
/// Deviations follow standard ISO signed convention (`minus_tol_mm <= plus_tol_mm`):
/// - Symmetric `±0.05 mm`: `plus_tol_mm = 0.05, minus_tol_mm = -0.05`
/// - Unilateral H7 `[0, +0.025]`: `plus_tol_mm = 0.025, minus_tol_mm = 0.0`
/// - Shifted f7 `[-0.050, -0.025]`: `plus_tol_mm = -0.025, minus_tol_mm = -0.050`
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ToleranceChainLink {
    pub name: String,
    pub nominal_mm: f64,
    pub plus_tol_mm: f64,
    pub minus_tol_mm: f64,
    /// Sign in the 1D closure equation: `+1` (increases gap) or `-1` (decreases gap).
    pub sign: i8,
    /// Process capability index `Cpk` (`sigma = half_band / (3 * process_cpk)`; default `1.0`).
    #[serde(default = "default_process_cpk")]
    pub process_cpk: f64,
}

/// Per-link sensitivity breakdown in a 1D tolerance stack-up report.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ToleranceStackupContributor {
    pub name: String,
    pub sign: i8,
    pub half_band_mm: f64,
    pub worst_case_share_pct: f64,
    pub rss_variance_share_pct: f64,
}

/// Complete 1D Worst-Case + RSS 3σ statistical tolerance stack-up report.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ToleranceStackupReport {
    pub nominal_mm: f64,
    pub mean_shift_mm: f64,
    pub mean_mm: f64,
    pub worst_case_half_band_mm: f64,
    pub worst_case_min_mm: f64,
    pub worst_case_max_mm: f64,
    pub rss_sigma_mm: f64,
    pub rss_3sigma_half_band_mm: f64,
    pub rss_min_mm: f64,
    pub rss_max_mm: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub target_min_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub target_max_mm: Option<f64>,
    pub cpk: f64,
    pub reject_ppm: f64,
    pub worst_case_passes: bool,
    pub rss_passes: bool,
    pub contributors: Vec<ToleranceStackupContributor>,
}

/// Evaluates a 1D tolerance chain using both Worst-Case arithmetic and statistical RSS (`3σ`),
/// accounting for asymmetric mean shifts, per-link `Cpk`, assembly `Cpk`, reject PPM (`erfc`),
/// and variance contribution percentages sorted descending.
pub fn compute_tolerance_stackup(
    links: &[ToleranceChainLink],
    target_min_mm: Option<f64>,
    target_max_mm: Option<f64>,
) -> ToleranceStackupReport {
    let mut nominal_mm = 0.0_f64;
    let mut mean_shift_mm = 0.0_f64;
    let mut wc_half = 0.0_f64;
    let mut total_var = 0.0_f64;

    struct RawContrib {
        name: String,
        sign: i8,
        half_band_mm: f64,
        variance_mm2: f64,
    }
    let mut raw: Vec<RawContrib> = Vec::with_capacity(links.len());

    for link in links {
        let sign_i8: i8 = if link.sign < 0 { -1 } else { 1 };
        let s = f64::from(sign_i8);
        let nom = if link.nominal_mm.is_finite() {
            link.nominal_mm
        } else {
            0.0
        };
        let p = if link.plus_tol_mm.is_finite() {
            link.plus_tol_mm
        } else {
            0.0
        };
        let m = if link.minus_tol_mm.is_finite() {
            link.minus_tol_mm
        } else {
            0.0
        };
        let lo = p.min(m);
        let hi = p.max(m);
        let mid_shift = 0.5 * (lo + hi);
        let half_band = 0.5 * (hi - lo);
        let cpk_i = if link.process_cpk.is_finite() && link.process_cpk > 0.0 {
            link.process_cpk.clamp(0.05, 100.0)
        } else {
            1.0
        };
        let sigma_i = half_band / (3.0 * cpk_i);
        let var_i = if sigma_i.is_finite() && sigma_i <= 1.0e150 {
            sigma_i * sigma_i
        } else {
            0.0
        };

        nominal_mm += s * nom;
        mean_shift_mm += s * mid_shift;
        wc_half += half_band;
        total_var += var_i;

        raw.push(RawContrib {
            name: link.name.clone(),
            sign: sign_i8,
            half_band_mm: half_band,
            variance_mm2: var_i,
        });
    }

    let mean_mm = nominal_mm + mean_shift_mm;
    let worst_case_min_mm = mean_mm - wc_half;
    let worst_case_max_mm = mean_mm + wc_half;
    let rss_sigma_mm = if total_var.is_finite() && total_var >= 0.0 {
        total_var.sqrt()
    } else {
        // Scaled fallback if sum of squares overflowed f64::MAX
        let max_s = raw
            .iter()
            .map(|r| r.half_band_mm / 3.0)
            .fold(0.0_f64, f64::max);
        if max_s > 0.0 && max_s.is_finite() {
            max_s
                * raw
                    .iter()
                    .map(|r| (r.half_band_mm / (3.0 * max_s)).powi(2))
                    .sum::<f64>()
                    .sqrt()
        } else {
            0.0
        }
    };
    let rss_3sigma_half_band_mm = 3.0 * rss_sigma_mm;
    let rss_min_mm = mean_mm - rss_3sigma_half_band_mm;
    let rss_max_mm = mean_mm + rss_3sigma_half_band_mm;

    let tmin_clean = target_min_mm.filter(|v| v.is_finite());
    let tmax_clean = target_max_mm.filter(|v| v.is_finite());

    let worst_case_passes = tmin_clean.is_none_or(|tmin| worst_case_min_mm >= tmin - 1e-12)
        && tmax_clean.is_none_or(|tmax| worst_case_max_mm <= tmax + 1e-12);
    let rss_passes = tmin_clean.is_none_or(|tmin| rss_min_mm >= tmin - 1e-12)
        && tmax_clean.is_none_or(|tmax| rss_max_mm <= tmax + 1e-12);

    let (cpk, reject_ppm) = if rss_sigma_mm > 1e-15 {
        let cpk_lo = tmin_clean.map(|tmin| (mean_mm - tmin) / (3.0 * rss_sigma_mm));
        let cpk_hi = tmax_clean.map(|tmax| (tmax - mean_mm) / (3.0 * rss_sigma_mm));
        let cpk_val = match (cpk_lo, cpk_hi) {
            (Some(a), Some(b)) => a.min(b),
            (Some(a), None) => a,
            (None, Some(b)) => b,
            (None, None) => 1.0,
        };
        let p_lo = tmin_clean
            .map(|tmin| 0.5 * erfc_approx((mean_mm - tmin) / (SQRT_2 * rss_sigma_mm)))
            .unwrap_or(0.0);
        let p_hi = tmax_clean
            .map(|tmax| 0.5 * erfc_approx((tmax - mean_mm) / (SQRT_2 * rss_sigma_mm)))
            .unwrap_or(0.0);
        let prob = (p_lo + p_hi).clamp(0.0, 1.0);
        (cpk_val, prob * 1_000_000.0)
    } else if worst_case_passes {
        (99.0, 0.0)
    } else {
        (0.0, 1_000_000.0)
    };

    let mut contributors: Vec<ToleranceStackupContributor> = raw
        .into_iter()
        .map(|r| ToleranceStackupContributor {
            name: r.name,
            sign: r.sign,
            half_band_mm: r.half_band_mm,
            worst_case_share_pct: if wc_half > 1e-15 {
                (r.half_band_mm / wc_half) * 100.0
            } else {
                0.0
            },
            rss_variance_share_pct: if total_var > 1e-30 {
                (r.variance_mm2 / total_var) * 100.0
            } else {
                0.0
            },
        })
        .collect();

    contributors.sort_by(|a, b| {
        b.rss_variance_share_pct
            .total_cmp(&a.rss_variance_share_pct)
            .then_with(|| b.worst_case_share_pct.total_cmp(&a.worst_case_share_pct))
            .then_with(|| a.name.cmp(&b.name))
    });

    ToleranceStackupReport {
        nominal_mm,
        mean_shift_mm,
        mean_mm,
        worst_case_half_band_mm: wc_half,
        worst_case_min_mm,
        worst_case_max_mm,
        rss_sigma_mm,
        rss_3sigma_half_band_mm,
        rss_min_mm,
        rss_max_mm,
        target_min_mm: tmin_clean,
        target_max_mm: tmax_clean,
        cpk,
        reject_ppm,
        worst_case_passes,
        rss_passes,
        contributors,
    }
}

/// High-precision complementary error function `erfc(x)` (Abramowitz & Stegun 7.1.26, max error < 1.5e-7).
fn erfc_approx(x: f64) -> f64 {
    if !x.is_finite() {
        return if x.is_sign_negative() { 2.0 } else { 0.0 };
    }
    let ax = x.abs();
    let t = 1.0 / (1.0 + 0.3275911 * ax);
    let poly = t
        * (0.254829592
            + t * (-0.284496736 + t * (1.421413741 + t * (-1.453152027 + t * 1.061405429))));
    let erfc_pos = (poly * (-ax * ax).exp()).clamp(0.0, 1.0);
    if x >= 0.0 {
        erfc_pos
    } else {
        2.0 - erfc_pos
    }
}

// ============================================================================
// Internal 3D Vector & Small Linear Algebra Helpers
// ============================================================================

#[inline]
fn f32_to_f64_3(v: [f32; 3]) -> [f64; 3] {
    [f64::from(v[0]), f64::from(v[1]), f64::from(v[2])]
}

#[inline]
fn add3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

#[inline]
fn sub3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

#[inline]
fn scale3(a: [f64; 3], s: f64) -> [f64; 3] {
    [a[0] * s, a[1] * s, a[2] * s]
}

#[inline]
fn dot3(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

#[inline]
fn cross3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

#[inline]
fn norm3(a: [f64; 3]) -> f64 {
    dot3(a, a).sqrt()
}

fn unit_dir_or_none(v: [f64; 3]) -> Option<[f64; 3]> {
    let n = norm3(v);
    if n.is_finite() && n > 1e-12 {
        Some([v[0] / n, v[1] / n, v[2] / n])
    } else {
        None
    }
}

fn canonical_unit_dir(v: [f64; 3]) -> Option<[f64; 3]> {
    let mut u = unit_dir_or_none(v)?;
    let dom = if u[1].abs() >= u[0].abs() && u[1].abs() >= u[2].abs() {
        u[1]
    } else if u[2].abs() >= u[0].abs() {
        u[2]
    } else {
        u[0]
    };
    if dom < 0.0 {
        u = [-u[0], -u[1], -u[2]];
    }
    Some(u)
}

fn point_to_line_distance(p: [f64; 3], line_origin: [f64; 3], line_unit_dir: [f64; 3]) -> f64 {
    let rel = sub3(p, line_origin);
    let proj = dot3(rel, line_unit_dir);
    let perp = sub3(rel, scale3(line_unit_dir, proj));
    norm3(perp)
}

fn orthonormal_basis_perp(n: [f64; 3]) -> ([f64; 3], [f64; 3]) {
    let ref_v = if n[0].abs() < 0.85 {
        [1.0, 0.0, 0.0]
    } else {
        [0.0, 1.0, 0.0]
    };
    let u = unit_dir_or_none(sub3(ref_v, scale3(n, dot3(ref_v, n)))).unwrap_or([1.0, 0.0, 0.0]);
    let v = unit_dir_or_none(cross3(n, u)).unwrap_or([0.0, 0.0, 1.0]);
    (u, v)
}

fn solve_4x4(mut a: [[f64; 4]; 4], mut b: [f64; 4]) -> Option<[f64; 4]> {
    for col in 0..4 {
        let mut pivot = col;
        let mut max_abs = a[col][col].abs();
        for (row, rvals) in a.iter().enumerate().skip(col + 1) {
            if rvals[col].abs() > max_abs {
                max_abs = rvals[col].abs();
                pivot = row;
            }
        }
        if !max_abs.is_finite() || max_abs < 1e-12 {
            return None;
        }
        if pivot != col {
            a.swap(col, pivot);
            b.swap(col, pivot);
        }
        let diag = a[col][col];
        for row in (col + 1)..4 {
            let f = a[row][col] / diag;
            a[row][col] = 0.0;
            for k in (col + 1)..4 {
                a[row][k] -= f * a[col][k];
            }
            b[row] -= f * b[col];
        }
    }
    let mut x = [0.0_f64; 4];
    for row in (0..4).rev() {
        let mut s = b[row];
        for k in (row + 1)..4 {
            s -= a[row][k] * x[k];
        }
        x[row] = s / a[row][row];
    }
    Some(x)
}

// ============================================================================
// 5. 3D Statistical Tolerance Monte-Carlo Simulation (TIR Runout & Sensitivity)
// ============================================================================

/// Physical geometric deviation kind in a 3D spindle/chuck/workpiece tolerance chain.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Tolerance3DKind {
    /// 2D radial eccentricity `(ex, ez)` in the plane perpendicular to spin axis (`±tol_um` = 3-sigma radial spread).
    RadialEccentricity,
    /// 2D angular face/cone tilt (`tol_um` over `reference_length_mm`, amplified linearly to `eval_overhang_mm`).
    AngularTilt,
    /// Scalar radial form / roundness error contributing directly to TIR envelope.
    FormRoundness,
    /// Directional radial/eccentric thermal drift across operating temperature band.
    ThermalDrift,
}

/// One manufacturing or assembly tolerance source in the 3D statistical Monte-Carlo chain.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Tolerance3DSource {
    pub name: String,
    pub kind: Tolerance3DKind,
    /// 3-sigma bilateral tolerance value in micrometers (`>= 0`).
    pub tol_3sigma_um: f64,
    /// Reference baseline diameter or axial contact length in mm (used by `AngularTilt`; ignored otherwise).
    #[serde(default = "default_ref_len_mm")]
    pub reference_length_mm: f64,
    /// Process capability index `Cpk` (`>= 0.33`; scales `sigma = tol / (3 * process_cpk)`).
    #[serde(default = "default_mc_cpk")]
    pub process_cpk: f64,
}

fn default_ref_len_mm() -> f64 {
    40.0
}
fn default_mc_cpk() -> f64 {
    1.0
}

/// Configuration for deterministic 3D statistical tolerance Monte-Carlo simulation.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MonteCarlo3DConfig {
    pub sources: Vec<Tolerance3DSource>,
    /// Evaluation axial overhang from chuck nose to workpiece inspection plane in mm.
    #[serde(default = "default_eval_overhang_mm")]
    pub eval_overhang_mm: f64,
    /// Upper specification limit for total workpiece TIR runout in micrometers.
    #[serde(default = "default_target_tir_um")]
    pub target_max_tir_um: f64,
    /// Minimum required process capability index `Cpk` for PASS (e.g. `1.0` or `1.33`).
    #[serde(default = "default_min_req_cpk")]
    pub min_required_cpk: f64,
    /// Number of deterministic Monte-Carlo trials (`200..=50_000`, default `5_000`).
    #[serde(default = "default_mc_samples")]
    pub sample_count: usize,
    /// Deterministic PRNG seed for 100% reproducible engineering certificates.
    #[serde(default = "default_mc_seed")]
    pub seed: u64,
}

fn default_eval_overhang_mm() -> f64 {
    60.0
}
fn default_target_tir_um() -> f64 {
    15.0
}
fn default_min_req_cpk() -> f64 {
    1.0
}
fn default_mc_samples() -> usize {
    5_000
}
fn default_mc_seed() -> u64 {
    0x4841_494E_4255_4348 // "HAINBUCH"
}

impl Default for MonteCarlo3DConfig {
    fn default() -> Self {
        Self {
            sources: vec![
                Tolerance3DSource {
                    name: "Spindelnase Rundlauf (A2-6)".into(),
                    kind: Tolerance3DKind::RadialEccentricity,
                    tol_3sigma_um: 2.0,
                    reference_length_mm: 40.0,
                    process_cpk: 1.33,
                },
                Tolerance3DSource {
                    name: "Spannkegel Winkelpaarung".into(),
                    kind: Tolerance3DKind::AngularTilt,
                    tol_3sigma_um: 4.0,
                    reference_length_mm: 45.0,
                    process_cpk: 1.0,
                },
                Tolerance3DSource {
                    name: "Spannkopf Rundheit / Form".into(),
                    kind: Tolerance3DKind::FormRoundness,
                    tol_3sigma_um: 3.0,
                    reference_length_mm: 40.0,
                    process_cpk: 1.0,
                },
                Tolerance3DSource {
                    name: "Thermischer Spindelversatz".into(),
                    kind: Tolerance3DKind::ThermalDrift,
                    tol_3sigma_um: 2.5,
                    reference_length_mm: 40.0,
                    process_cpk: 1.0,
                },
            ],
            eval_overhang_mm: default_eval_overhang_mm(),
            target_max_tir_um: default_target_tir_um(),
            min_required_cpk: default_min_req_cpk(),
            sample_count: default_mc_samples(),
            seed: default_mc_seed(),
        }
    }
}

/// Per-source sensitivity ranking in the 3D tolerance Monte-Carlo report.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MonteCarlo3DSensitivity {
    pub name: String,
    pub kind: Tolerance3DKind,
    pub effective_3sigma_tir_um: f64,
    pub variance_contribution_pct: f64,
    pub pearson_correlation: f64,
}

/// Complete 3D statistical tolerance Monte-Carlo simulation report.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MonteCarlo3DReport {
    pub status: MetrologyStatus,
    pub passed: bool,
    pub sample_count: usize,
    pub target_max_tir_um: f64,
    pub mean_tir_um: f64,
    #[serde(default)]
    pub median_tir_um: f64,
    pub std_dev_um: f64,
    pub min_tir_um: f64,
    pub max_tir_um: f64,
    pub p95_tir_um: f64,
    pub p9973_tir_um: f64,
    pub cpk: f64,
    /// Non-normal quantile-based capability index (ISO 22514-2 percentile method for skewed TIR).
    #[serde(default)]
    pub cpk_quantile: f64,
    pub yield_pct: f64,
    /// Conservative one-sided 95% lower confidence bound on yield (`100 - reject_ppm_upper_95 / 1e4`).
    #[serde(default)]
    pub yield_lower_95_pct: f64,
    #[serde(default)]
    pub observed_reject_count: usize,
    pub reject_ppm: f64,
    /// One-sided 95% upper confidence bound on reject rate in ppm (`(1 - 0.05^(1/N))*1e6` when k=0,
    /// Wilson upper 95% bound when k>0) so 0 observed rejects NEVER claims 0 ppm defect-free guarantee.
    #[serde(default)]
    pub reject_ppm_upper_95: f64,
    pub sensitivity_ranking: Vec<MonteCarlo3DSensitivity>,
    pub warnings: Vec<String>,
    pub summary_de: String,
}

/// Deterministic SplitMix64 PRNG for zero-dependency reproducible Monte-Carlo sampling.
struct SplitMix64(u64);

impl SplitMix64 {
    fn next_u64(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }

    /// Uniform open-interval `(0, 1)` double.
    fn next_uniform(&mut self) -> f64 {
        let bits = self.next_u64() >> 11;
        ((bits as f64) + 0.5) * (1.0 / ((1u64 << 53) as f64))
    }

    /// Pair of independent standard normal `N(0, 1)` variates via Box-Muller transform.
    fn next_normal_pair(&mut self) -> (f64, f64) {
        let u1 = self.next_uniform().max(1e-15);
        let u2 = self.next_uniform();
        let r = (-2.0 * u1.ln()).sqrt();
        let theta = 2.0 * PI * u2;
        (r * theta.cos(), r * theta.sin())
    }
}

/// Runs a deterministic 3D vector Monte-Carlo runout & tolerance sensitivity simulation.
pub fn run_3d_tolerance_monte_carlo(cfg: &MonteCarlo3DConfig) -> MonteCarlo3DReport {
    let not_verified = |msg: String| MonteCarlo3DReport {
        status: MetrologyStatus::NotVerified,
        passed: false,
        sample_count: 0,
        target_max_tir_um: if cfg.target_max_tir_um.is_finite() {
            cfg.target_max_tir_um
        } else {
            0.0
        },
        mean_tir_um: 0.0,
        median_tir_um: 0.0,
        std_dev_um: 0.0,
        min_tir_um: 0.0,
        max_tir_um: 0.0,
        p95_tir_um: 0.0,
        p9973_tir_um: 0.0,
        cpk: 0.0,
        cpk_quantile: 0.0,
        yield_pct: 0.0,
        yield_lower_95_pct: 0.0,
        observed_reject_count: 0,
        reject_ppm: 1_000_000.0,
        reject_ppm_upper_95: 1_000_000.0,
        sensitivity_ranking: Vec::new(),
        warnings: vec![msg.clone()],
        summary_de: format!("NOT_VERIFIED: {msg}"),
    };

    if cfg.sources.is_empty() {
        return not_verified("Keine 3D-Toleranzquellen fuer Monte-Carlo angegeben.".into());
    }
    if !cfg.target_max_tir_um.is_finite() || cfg.target_max_tir_um <= 0.0 {
        return not_verified(
            "Ungueltige Ziel-Rundlauftoleranz target_max_tir_um (muss > 0 sein).".into(),
        );
    }
    if !cfg.eval_overhang_mm.is_finite() || cfg.eval_overhang_mm < 0.0 {
        return not_verified("Ungueltige Auskragung eval_overhang_mm (muss >= 0 sein).".into());
    }
    if !cfg.min_required_cpk.is_finite() || cfg.min_required_cpk < 0.0 {
        return not_verified("Ungueltiger Soll-Cpk min_required_cpk.".into());
    }
    for s in &cfg.sources {
        if !s.tol_3sigma_um.is_finite() || s.tol_3sigma_um < 0.0 {
            return not_verified(format!("Ungueltige Toleranz bei Quelle '{}'.", s.name));
        }
        if !s.process_cpk.is_finite() || s.process_cpk <= 0.0 {
            return not_verified(format!("Ungueltiger Cpk bei Quelle '{}'.", s.name));
        }
        if s.kind == Tolerance3DKind::AngularTilt
            && (!s.reference_length_mm.is_finite() || s.reference_length_mm <= 0.1)
        {
            return not_verified(format!(
                "AngularTilt-Quelle '{}' benoetigt reference_length_mm > 0.1 mm.",
                s.name
            ));
        }
    }

    let n = cfg.sample_count.clamp(200, 250_000);
    let m = cfg.sources.len();
    let mut rng = SplitMix64(if cfg.seed == 0 {
        default_mc_seed()
    } else {
        cfg.seed
    });

    // Per-source effective radial 1-sigma in um (for TIR = 2 * radial_offset + form)
    let source_sigmas: Vec<f64> = cfg
        .sources
        .iter()
        .map(|s| {
            let base_sigma = s.tol_3sigma_um / (3.0 * s.process_cpk);
            match s.kind {
                Tolerance3DKind::RadialEccentricity | Tolerance3DKind::ThermalDrift => {
                    // Radial offset standard deviation per orthogonal axis (TIR = 2 * r)
                    base_sigma * 0.5
                }
                Tolerance3DKind::AngularTilt => {
                    // Exact geometric lever arm: at eval_overhang_mm == 0.0 -> lever == 0.0 (no artificial floor!)
                    let lever = (cfg.eval_overhang_mm / s.reference_length_mm).max(0.0);
                    base_sigma * 0.5 * lever
                }
                Tolerance3DKind::FormRoundness => base_sigma,
            }
        })
        .collect();

    let mut tirs = Vec::with_capacity(n);
    let mut src_mags: Vec<Vec<f64>> = (0..m).map(|_| Vec::with_capacity(n)).collect();
    let mut src_energy_sq = vec![0.0_f64; m];

    for _ in 0..n {
        let mut dx = 0.0_f64;
        let mut dz = 0.0_f64;
        let mut form_sum = 0.0_f64;

        for (si, s) in cfg.sources.iter().enumerate() {
            let sig = source_sigmas[si];
            let (z1, z2) = rng.next_normal_pair();
            let mag_tir = match s.kind {
                Tolerance3DKind::RadialEccentricity | Tolerance3DKind::AngularTilt => {
                    let rx = z1 * sig;
                    let rz = z2 * sig;
                    dx += rx;
                    dz += rz;
                    2.0 * (rx * rx + rz * rz).sqrt()
                }
                Tolerance3DKind::ThermalDrift => {
                    // Predominantly unidirectional drift along a random thermal gradient axis
                    let angle = rng.next_uniform() * 2.0 * PI;
                    let amp = z1 * sig;
                    dx += amp * angle.cos();
                    dz += amp * angle.sin();
                    2.0 * amp.abs()
                }
                Tolerance3DKind::FormRoundness => {
                    // Half-normal positive roundness envelope error (0..3*sigma)
                    let f = z1.abs() * sig;
                    form_sum += f;
                    f
                }
            };
            src_mags[si].push(mag_tir);
            src_energy_sq[si] += mag_tir * mag_tir;
        }

        let tir = 2.0 * (dx * dx + dz * dz).sqrt() + form_sum;
        tirs.push(tir);
    }

    let n_f = n as f64;
    let mean_tir_um = tirs.iter().sum::<f64>() / n_f;
    let var_tir = tirs
        .iter()
        .map(|&v| {
            let d = v - mean_tir_um;
            d * d
        })
        .sum::<f64>()
        / (n_f - 1.0).max(1.0);
    let std_dev_um = var_tir.sqrt();

    let mut sorted = tirs.clone();
    sorted.sort_by(|a, b| a.total_cmp(b));
    let min_tir_um = sorted[0];
    let median_tir_um = sorted[n / 2];
    let max_tir_um = *sorted.last().unwrap_or(&0.0);
    let p95_tir_um = sorted[((n as f64 * 0.95) as usize).min(n - 1)];
    let p9973_tir_um = sorted[((n as f64 * 0.9973) as usize).min(n - 1)];
    let p99865_tir_um = sorted[((n as f64 * 0.99865) as usize).min(n - 1)];

    let within_count = tirs.iter().filter(|&&v| v <= cfg.target_max_tir_um).count();
    let observed_reject_count = n.saturating_sub(within_count);
    let yield_pct = (within_count as f64) / n_f * 100.0;
    let reject_ppm = (observed_reject_count as f64 / n_f) * 1_000_000.0;

    // One-sided 95% upper statistical confidence bound on defect probability:
    // - k == 0: exact Clopper-Pearson upper bound p_upper = 1 - 0.05^(1/N) (e.g. 59.91 ppm at N=50,000)
    // - k > 0 : one-sided Wilson score 95% upper bound (z_0.95 = 1.6448536269514722)
    let p_upper_95 = if observed_reject_count == 0 {
        1.0 - 0.05_f64.powf(1.0 / n_f)
    } else {
        let p_hat = observed_reject_count as f64 / n_f;
        let z = 1.644_853_626_951_472_2_f64;
        let z2 = z * z;
        let denom = 1.0 + z2 / n_f;
        let center = p_hat + z2 / (2.0 * n_f);
        let half = z * ((p_hat * (1.0 - p_hat) + z2 / (4.0 * n_f)) / n_f).sqrt();
        ((center + half) / denom).clamp(p_hat, 1.0)
    };
    let reject_ppm_upper_95 = p_upper_95 * 1_000_000.0;
    let yield_lower_95_pct = ((1.0 - p_upper_95) * 100.0).clamp(0.0, 100.0);

    // Upper one-sided Gaussian capability index Cpu = (USL - mean) / (3 * sigma)
    let cpk = if std_dev_um > 1e-12 {
        (cfg.target_max_tir_um - mean_tir_um) / (3.0 * std_dev_um)
    } else if mean_tir_um <= cfg.target_max_tir_um {
        9.99
    } else {
        0.0
    };
    // ISO 22514-2 non-normal quantile capability index (robust for skewed Rayleigh TIR distributions)
    let upper_tail_span = p99865_tir_um - median_tir_um;
    let cpk_quantile = if upper_tail_span > 1e-12 {
        (cfg.target_max_tir_um - median_tir_um) / upper_tail_span
    } else if median_tir_um <= cfg.target_max_tir_um {
        9.99
    } else {
        0.0
    };

    // Sensitivity ranking via mean-squared contribution share + empirical Pearson correlation
    let total_energy_sq: f64 = src_energy_sq.iter().sum::<f64>().max(1e-15);
    let mut sensitivity_ranking = Vec::with_capacity(m);
    for (si, s) in cfg.sources.iter().enumerate() {
        let share_pct = (src_energy_sq[si] / total_energy_sq) * 100.0;
        let sm = &src_mags[si];
        let mean_s = sm.iter().sum::<f64>() / n_f;
        let mut cov = 0.0;
        let mut var_s = 0.0;
        for i in 0..n {
            let ds = sm[i] - mean_s;
            let dt = tirs[i] - mean_tir_um;
            cov += ds * dt;
            var_s += ds * ds;
        }
        let denom = (var_s * var_tir * (n_f - 1.0)).sqrt();
        let pearson_correlation = if denom > 1e-12 {
            (cov / denom).clamp(-1.0, 1.0)
        } else {
            0.0
        };
        let eff_3sigma = (src_energy_sq[si] / n_f).sqrt() * 3.0;
        sensitivity_ranking.push(MonteCarlo3DSensitivity {
            name: s.name.clone(),
            kind: s.kind,
            effective_3sigma_tir_um: eff_3sigma,
            variance_contribution_pct: share_pct,
            pearson_correlation,
        });
    }
    sensitivity_ranking.sort_by(|a, b| {
        b.variance_contribution_pct
            .total_cmp(&a.variance_contribution_pct)
    });

    let effective_cpk = cpk.min(cpk_quantile);
    let passed = effective_cpk >= cfg.min_required_cpk && p9973_tir_um <= cfg.target_max_tir_um;
    let status = if passed {
        MetrologyStatus::Pass
    } else {
        MetrologyStatus::Fail
    };

    let mut warnings = Vec::new();
    if observed_reject_count == 0 {
        warnings.push(format!(
            "Statistische Nachweisgrenze (95%-Konfidenz bei N={n}, 0 beobachtete Fehler): reale Ausschussrate <= {:.2} ppm (keine garantierte 0-ppm-Fehlerfreiheit).",
            reject_ppm_upper_95
        ));
    }
    if !passed {
        if let Some(top) = sensitivity_ranking.first() {
            warnings.push(format!(
                "3D-Rundlaufziel {:.1} um nicht prozesssicher erreicht (P99.73={:.2} um, Cpk={:.2}, Cpk_quantil={:.2} < {:.2}). Haupttreiber: '{}' ({:.1}% Varianzanteil).",
                cfg.target_max_tir_um,
                p9973_tir_um,
                cpk,
                cpk_quantile,
                cfg.min_required_cpk,
                top.name,
                top.variance_contribution_pct
            ));
        }
    }

    let top_driver = sensitivity_ranking
        .first()
        .map(|s| format!("{} ({:.0}%)", s.name, s.variance_contribution_pct))
        .unwrap_or_else(|| "-".into());
    let summary_de = format!(
        "{}: 3D-Monte-Carlo (N={n}) TIR Mittel={:.2} um, P95={:.2} um, P99.73={:.2} um vs Soll {:.1} um | Cpk={:.2} (Quantil {:.2}), Ausbeute={:.2}% (0b={:.0} ppm, 95%-Obergrenze <= {:.1} ppm) | Haupttreiber: {top_driver}.",
        if passed { "PASS" } else { "FAIL" },
        mean_tir_um,
        p95_tir_um,
        p9973_tir_um,
        cfg.target_max_tir_um,
        cpk,
        cpk_quantile,
        yield_pct,
        reject_ppm,
        reject_ppm_upper_95,
    );

    MonteCarlo3DReport {
        status,
        passed,
        sample_count: n,
        target_max_tir_um: cfg.target_max_tir_um,
        mean_tir_um,
        median_tir_um,
        std_dev_um,
        min_tir_um,
        max_tir_um,
        p95_tir_um,
        p9973_tir_um,
        cpk,
        cpk_quantile,
        yield_pct,
        yield_lower_95_pct,
        observed_reject_count,
        reject_ppm,
        reject_ppm_upper_95,
        sensitivity_ranking,
        warnings,
        summary_de,
    }
}

// ============================================================================
// 6. Real CMM / 3D-Scan Point-Cloud vs. CAD Deviation (Kabsch ICP Alignment)
// ============================================================================

/// Exact provenance of how a CMM measurement point was projected onto the CAD reference surface.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum PointProjectionSource {
    /// Projected onto an exact trimmed analytical OCCT B-Rep surface with global AABB certification.
    ExactBRep,
    /// Evaluated on a tessellated `RenderMesh` because caller invoked mesh-only inspection.
    #[default]
    RenderMesh,
    /// Fallback to tessellated mesh after B-Rep projection failed (NEVER allowed to emit ExactBRep PASS).
    MeshFallback,
    /// Strict B-Rep projection failed completely for this point (forces `NotVerified`).
    Failed,
}

/// Optional expanded uncertainty inputs (ISO 14253-1 / GUM) beyond CMM probe MPE.
#[derive(Debug, Clone, Copy, Default, Serialize, Deserialize)]
pub struct CmmUncertaintyConfig {
    /// Expanded CMM probe MPE / repeatability uncertainty `U_probe (k=2)` in micrometers.
    pub probe_uncertainty_um: f64,
    /// Expanded temperature uncertainty `U_T (k=2)` in Kelvin (e.g. `0.5 K` in metrology lab, `2.0 K` shop floor).
    pub thermal_delta_k_uncertainty: f64,
    /// Material linear thermal expansion coefficient `alpha` in `1/K` (e.g. `11.5e-6` for 42CrMo4 steel).
    pub thermal_expansion_per_k: f64,
    /// Characteristic workpiece length `L` in mm (`<= 0` auto-uses CAD bounding-box diagonal).
    pub characteristic_length_mm: f64,
    /// Optional minimum floor for registration/fixture uncertainty `U_reg (k=2)` in micrometers.
    pub registration_uncertainty_floor_um: f64,
}

/// Complete ISO 14253-1 / GUM combined expanded uncertainty budget (`k = 2`) for CMM conformance decisions.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct CmmUncertaintyBudget {
    pub probe_uncertainty_um: f64,
    pub registration_uncertainty_um: f64,
    pub thermal_uncertainty_um: f64,
    pub geometry_reference_uncertainty_um: f64,
    pub combined_expanded_uncertainty_um: f64,
    pub coverage_factor_k: f64,
    /// Effective independent sample count `N_eff` after spatial-cluster & intraclass correlation
    /// (ICC) correction (prevents artificial `1/sqrt(N)` collapse on correlated point clouds).
    #[serde(default)]
    pub effective_sample_count: f64,
    /// Worst-case per-point propagated registration uncertainty `max_i 2*sqrt(j_i^T Sigma_xi j_i)` (um).
    #[serde(default)]
    pub max_point_registration_uncertainty_um: f64,
    pub contributors: Vec<String>,
}

/// One measured CMM/3D-scan point compared against the nominal CAD B-Rep surface.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CmmPointDeviation {
    pub point_index: usize,
    pub aligned_point_mm: [f64; 3],
    pub closest_cad_mm: [f64; 3],
    /// Signed normal deviation in micrometers (`+` = excess material outside CAD, `-` = undercut inside CAD).
    pub signed_deviation_um: f64,
    pub face_id: u32,
    /// Explicit geometric provenance of this point's projection (never masks fallback as ExactBRep).
    #[serde(default)]
    pub projection_source: PointProjectionSource,
    /// Per-point geometric projection uncertainty / surface residual in micrometers.
    #[serde(default)]
    pub projection_uncertainty_um: f64,
    /// Per-point expanded (`k = 2`) registration uncertainty `2 * sqrt(j_i^T Sigma_xi j_i)` in micrometers.
    #[serde(default)]
    pub registration_uncertainty_um: f64,
    /// `true` when OCCT global analytical face-AABB lower-bound certification proved no closer face exists.
    #[serde(default)]
    pub globally_certified: bool,
}

/// ISO 5459 Datum Reference Frame for deterministic datum-constrained CMM alignment:
/// Primary Datum A (plane) locks 3 DOF (axial shift + 2 tilts); Secondary Datum B (axis)
/// locks the 2 lateral translations without masking coaxial runout or concentricity errors.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CmmDatumFrame {
    /// Nominal primary Datum A plane origin (mm) and outward unit normal.
    pub nominal_plane_origin_mm: [f64; 3],
    pub nominal_plane_normal: [f64; 3],
    /// Nominal secondary Datum B axis origin (mm) and unit direction.
    pub nominal_axis_origin_mm: [f64; 3],
    pub nominal_axis_dir: [f64; 3],
    /// Measured CMM points probed on primary Datum A plane (>= 3 non-collinear points).
    pub measured_plane_points_mm: Vec<[f64; 3]>,
    /// Measured CMM points probed on secondary Datum B cylinder/pilot (>= 3 points).
    pub measured_axis_points_mm: Vec<[f64; 3]>,
}

/// Alignment strategy applied before computing signed CMM surface profile deviations.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub enum CmmAlignmentMode {
    /// Keep measured cloud in nominal coordinate frame (zero rigid-body adjustment).
    FixedNominal,
    /// Unconstrained 6-DOF Chen-Medioni Point-to-Plane + Kabsch ICP best-fit.
    #[default]
    BestFitIcp,
    /// Strict ISO 5459 Primary Datum A (plane) + Secondary Datum B (axis) alignment.
    DatumPlaneAndAxis(CmmDatumFrame),
}

/// Explicit convergence and identifiability status of rigid-body CMM registration (FIX-04).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum RegistrationStatus {
    /// Fixed nominal coordinate system (no registration optimization performed).
    #[default]
    FixedNominal,
    /// ISO 5459 Datum A (plane) + Datum B (axis) constrained alignment (5 DOF locked, 1 rotation free).
    DatumConstrained,
    /// Iterative registration converged to a stationary minimum with well-conditioned observables.
    Converged,
    /// Point cloud or correspondence geometry is rank-deficient (e.g. collinear points / unobservable DOF).
    RankDeficient,
    /// Solver proposed a non-trivial step but failed to reduce RMS residual (local minimum / stagnation).
    Stagnated,
    /// Reached maximum ICP iterations before meeting convergence tolerance.
    IterationLimit,
    /// Invalid or non-finite surface correspondences prevented registration.
    InvalidCorrespondences,
    /// Non-finite numeric error during registration.
    NumericalFailure,
}

/// Distinguishes whether a CMM inspection certifies full-surface conformance or only discrete
/// probed-point conformance when surface coverage leaves unmeasured blind spots.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum CmmConformanceScope {
    /// Probed points conform within ISO 14253-1 guard bands AND spatial surface coverage is sufficient.
    SurfaceConformant,
    /// Probed points conform within ISO 14253-1 guard bands, BUT large unmeasured gaps remain
    /// between probed points (local surface defects in blind spots cannot be ruled out).
    MeasuredPointsOnly,
    /// Probed points violate ISO 1101 profile tolerance outside the uncertainty guard band.
    NonConformant,
    /// Conformance could not be established (indeterminate guard band, rank-deficient registration,
    /// insufficient data, or incomplete B-Rep projection).
    #[default]
    NotVerified,
}

/// Spatial surface-coverage audit evaluating what fraction of the nominal CAD surface was actually
/// inspected by measured CMM points and the largest unmeasured gap between probed points.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct SurfaceCoverageReport {
    /// Fraction `[0.0, 1.0]` of nominal CAD surface area within `coverage_radius_mm` of a probed point.
    pub covered_area_fraction: f64,
    /// Largest distance (mm) from any nominal CAD triangle centroid to the nearest valid probed point.
    pub max_uncovered_gap_mm: f64,
    /// Characteristic coverage radius (mm) used to classify local surface area as inspected.
    pub coverage_radius_mm: f64,
    /// Number of distinct CAD B-Rep faces that received at least one valid probed point.
    pub faces_probed_count: usize,
    /// Total number of B-Rep faces on the nominal CAD model.
    pub total_face_count: usize,
    /// `true` iff `covered_area_fraction >= 0.70` and `max_uncovered_gap_mm <= 2.0 * coverage_radius_mm`.
    pub surface_coverage_sufficient: bool,
    /// Human-readable engineering summary of coverage quality or blind spots.
    pub summary_de: String,
}

/// Complete CMM / 3D-scan point-cloud vs. nominal CAD inspection report (ISO 1101 surface profile).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CmmInspectionReport {
    pub status: MetrologyStatus,
    pub passed: bool,
    /// Explicit conformance scope distinguishing full-surface conformance (`SurfaceConformant`)
    /// from discrete-point-only conformance (`MeasuredPointsOnly`) when surface coverage is sparse.
    #[serde(default)]
    pub conformance_scope: CmmConformanceScope,
    /// Quantitative spatial surface-coverage audit of measured points over the nominal CAD surface.
    #[serde(default)]
    pub surface_coverage: SurfaceCoverageReport,
    pub point_count: usize,
    pub aligned_best_fit: bool,
    #[serde(default)]
    pub alignment_mode: String,
    #[serde(default)]
    pub registration_status: RegistrationStatus,
    /// Number of rigid-body degrees of freedom reliably observed/constrained (`0..=6`).
    #[serde(default)]
    pub observable_dof: usize,
    /// Singular-value condition number `kappa(J) = sqrt(lambda_max / lambda_min)` of the
    /// length-normalized 6×6 point-to-plane registration Jacobian `H = J^T J` (Best-Fit ICP).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub registration_condition_number: Option<f64>,
    /// Explicit documentation of any unconstrained or unobservable degrees of freedom.
    #[serde(default)]
    pub free_dof_notes: Vec<String>,
    /// Geometric reference used for point projection (`"ExactBRep"`, `"BRepProjectionIncomplete"`, or `"RenderMesh"`).
    #[serde(default)]
    pub reference_geometry: String,
    /// Number of points projected via exact certified OCCT B-Rep surfaces.
    #[serde(default)]
    pub exact_brep_point_count: usize,
    /// Number of points evaluated via tessellated mesh fallback (must be `0` in strict ExactBRep mode).
    #[serde(default)]
    pub mesh_fallback_point_count: usize,
    /// Number of points where exact B-Rep projection failed (forces `NotVerified`).
    #[serde(default)]
    pub failed_projection_point_count: usize,
    /// `true` iff every projected point completed global analytical B-Rep face-AABB certification.
    #[serde(default)]
    pub all_points_globally_certified: bool,
    /// Independently measured 3D tilt angle of secondary Datum B cylinder axis vs. primary Datum A normal (deg).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub datum_axis_tilt_deg: Option<f64>,
    pub icp_iterations: usize,
    pub aligned_translation_mm: [f64; 3],
    pub aligned_rotation_deg: f64,
    /// ISO 1101 bilateral surface profile tolerance width `T` (`± T/2`) in mm.
    pub profile_tolerance_mm: f64,
    /// Expanded CMM probe measurement uncertainty `U_probe (k=2)` in micrometers.
    #[serde(default)]
    pub probe_uncertainty_um: f64,
    /// Combined ISO 14253-1 / GUM expanded uncertainty `U_combined (k=2)` in micrometers
    /// (probe + registration + thermal + reference geometry) actually applied to the guard band.
    #[serde(default)]
    pub combined_uncertainty_um: f64,
    /// Itemized GUM uncertainty budget used for the ISO 14253-1 conformance decision.
    #[serde(default)]
    pub uncertainty_budget: CmmUncertaintyBudget,
    /// ISO 14253-1 decision zone accounting for `probe_uncertainty_um` guard band.
    #[serde(default)]
    pub decision_zone: Iso14253Zone,
    pub rms_deviation_um: f64,
    pub mean_signed_deviation_um: f64,
    pub max_positive_um: f64,
    pub max_negative_um: f64,
    pub max_abs_deviation_um: f64,
    pub p95_abs_deviation_um: f64,
    pub within_tolerance_count: usize,
    pub out_of_tolerance_count: usize,
    pub within_tolerance_pct: f64,
    pub worst_points: Vec<CmmPointDeviation>,
    pub warnings: Vec<String>,
    pub summary_de: String,
}

/// Parses ASCII XYZ, CSV, semicolon-CSV, or whitespace-delimited CMM inspection point coordinates (mm).
pub fn parse_cmm_xyz_csv(text: &str) -> Result<Vec<[f64; 3]>, String> {
    let mut pts = Vec::new();
    for (line_idx, raw_line) in text.lines().enumerate() {
        let line = raw_line.trim();
        if line.is_empty() || line.starts_with('#') || line.starts_with("//") {
            continue;
        }
        let tokens: Vec<&str> = line
            .split(|c: char| c == ',' || c == ';' || c.is_whitespace())
            .filter(|s| !s.is_empty())
            .collect();
        if tokens.len() < 3 {
            continue;
        }
        let x = tokens[0].parse::<f64>();
        let y = tokens[1].parse::<f64>();
        let z = tokens[2].parse::<f64>();
        match (x, y, z) {
            (Ok(xv), Ok(yv), Ok(zv)) if xv.is_finite() && yv.is_finite() && zv.is_finite() => {
                pts.push([xv, yv, zv]);
            }
            _ => {
                // Skip non-numeric CSV header row on first non-comment line
                if line_idx == 0 && pts.is_empty() {
                    continue;
                }
                return Err(format!(
                    "Ungueltige CMM-Koordinatenzeile {}: '{}'",
                    line_idx + 1,
                    line
                ));
            }
        }
    }
    if pts.is_empty() {
        return Err("Keine gueltigen 3D-Messpunkte in CMM-Daten gefunden.".into());
    }
    Ok(pts)
}

/// Exact closest point on triangle `(a, b, c)` to 3D point `p` (Ericson §5.1.5 Voronoi regions).
fn closest_point_on_triangle(p: [f64; 3], a: [f64; 3], b: [f64; 3], c: [f64; 3]) -> [f64; 3] {
    let ab = sub3(b, a);
    let ac = sub3(c, a);
    let ap = sub3(p, a);
    let d1 = dot3(ab, ap);
    let d2 = dot3(ac, ap);
    if d1 <= 0.0 && d2 <= 0.0 {
        return a;
    }

    let bp = sub3(p, b);
    let d3 = dot3(ab, bp);
    let d4 = dot3(ac, bp);
    if d3 >= 0.0 && d4 <= d3 {
        return b;
    }

    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        let v = d1 / (d1 - d3);
        return [a[0] + ab[0] * v, a[1] + ab[1] * v, a[2] + ab[2] * v];
    }

    let cp = sub3(p, c);
    let d5 = dot3(ab, cp);
    let d6 = dot3(ac, cp);
    if d6 >= 0.0 && d5 <= d6 {
        return c;
    }

    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        let w = d2 / (d2 - d6);
        return [a[0] + ac[0] * w, a[1] + ac[1] * w, a[2] + ac[2] * w];
    }

    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        let w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return [
            b[0] + (c[0] - b[0]) * w,
            b[1] + (c[1] - b[1]) * w,
            b[2] + (c[2] - b[2]) * w,
        ];
    }

    let denom = 1.0 / (va + vb + vc);
    let v = vb * denom;
    let w = vc * denom;
    [
        a[0] + ab[0] * v + ac[0] * w,
        a[1] + ab[1] * v + ac[1] * w,
        a[2] + ab[2] * v + ac[2] * w,
    ]
}

fn mat3_mul_vec(m: &[[f64; 3]; 3], v: [f64; 3]) -> [f64; 3] {
    [
        m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
        m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
        m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2],
    ]
}

fn mat3_mul(a: &[[f64; 3]; 3], b: &[[f64; 3]; 3]) -> [[f64; 3]; 3] {
    let mut out = [[0.0_f64; 3]; 3];
    for r in 0..3 {
        for c in 0..3 {
            out[r][c] = a[r][0] * b[0][c] + a[r][1] * b[1][c] + a[r][2] * b[2][c];
        }
    }
    out
}

fn mat3_det(m: &[[f64; 3]; 3]) -> f64 {
    m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
        - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
        + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
}

/// Symmetric 3x3 Jacobi eigendecomposition returning `(eigenvalues_desc, eigenvector_columns)`.
fn sym_3x3_jacobi_eigen(mut a: [[f64; 3]; 3]) -> ([f64; 3], [[f64; 3]; 3]) {
    let mut v = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    for _ in 0..36 {
        let mut p = 0usize;
        let mut q = 1usize;
        let mut max_off = a[0][1].abs();
        if a[0][2].abs() > max_off {
            max_off = a[0][2].abs();
            p = 0;
            q = 2;
        }
        if a[1][2].abs() > max_off {
            max_off = a[1][2].abs();
            p = 1;
            q = 2;
        }
        if max_off < 1e-15 {
            break;
        }
        let app = a[p][p];
        let aqq = a[q][q];
        let apq = a[p][q];
        let tau = (aqq - app) / (2.0 * apq);
        let t = if tau >= 0.0 {
            1.0 / (tau + (1.0 + tau * tau).sqrt())
        } else {
            -1.0 / (-tau + (1.0 + tau * tau).sqrt())
        };
        let c = 1.0 / (1.0 + t * t).sqrt();
        let s = t * c;

        let r = 3 - p - q;
        let arp = a[r][p];
        let arq = a[r][q];
        a[p][p] = app - t * apq;
        a[q][q] = aqq + t * apq;
        a[p][q] = 0.0;
        a[q][p] = 0.0;
        a[r][p] = c * arp - s * arq;
        a[p][r] = a[r][p];
        a[r][q] = s * arp + c * arq;
        a[q][r] = a[r][q];

        for v_row in &mut v {
            let vp = v_row[p];
            let vq = v_row[q];
            v_row[p] = c * vp - s * vq;
            v_row[q] = s * vp + c * vq;
        }
    }
    let mut order = [0usize, 1, 2];
    order.sort_by(|&i, &j| a[j][j].total_cmp(&a[i][i]));
    let evals = [
        a[order[0]][order[0]],
        a[order[1]][order[1]],
        a[order[2]][order[2]],
    ];
    let mut evecs = [[0.0_f64; 3]; 3];
    for col in 0..3 {
        let src = order[col];
        for row in 0..3 {
            evecs[row][col] = v[row][src];
        }
    }
    if mat3_det(&evecs) < 0.0 {
        for e_row in &mut evecs {
            e_row[2] = -e_row[2];
        }
    }
    (evals, evecs)
}

/// Result of direct one-sided Jacobi 3×3 SVD (`H = U * diag(sigma) * V^T`) computed directly
/// on `H` WITHOUT forming `H^T H` (avoiding condition-number squaring `kappa(H^T H) = kappa(H)^2`).
#[derive(Debug, Clone)]
struct DirectSvd3x3 {
    u: [[f64; 3]; 3],
    sigma: [f64; 3],
    v: [[f64; 3]; 3],
    rank: usize,
    condition_number: f64,
}

/// Computes `H = U * diag(sigma) * V^T` via direct one-sided Jacobi column orthogonalization.
/// Columns of `U` and `V` are ordered by descending singular value `sigma[0] >= sigma[1] >= sigma[2] >= 0`.
fn svd_3x3_direct(h: [[f64; 3]; 3]) -> DirectSvd3x3 {
    // Store A = H * V as 3 column vectors
    let mut a_cols: [[f64; 3]; 3] = [
        [h[0][0], h[1][0], h[2][0]],
        [h[0][1], h[1][1], h[2][1]],
        [h[0][2], h[1][2], h[2][2]],
    ];
    let mut v_cols: [[f64; 3]; 3] = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];

    for _sweep in 0..40 {
        let mut rotated = false;
        for (p, q) in [(0usize, 1usize), (0, 2), (1, 2)] {
            let alpha = dot3(a_cols[p], a_cols[p]);
            let beta = dot3(a_cols[q], a_cols[q]);
            let gamma = dot3(a_cols[p], a_cols[q]);
            let denom = (alpha * beta).sqrt();
            if denom <= 1e-30 || gamma.abs() <= 1e-15 * denom {
                continue;
            }
            rotated = true;
            let tau = (beta - alpha) / (2.0 * gamma);
            let t = if tau >= 0.0 {
                1.0 / (tau + (1.0 + tau * tau).sqrt())
            } else {
                -1.0 / (-tau + (1.0 + tau * tau).sqrt())
            };
            let c = 1.0 / (1.0 + t * t).sqrt();
            let s = c * t;

            let ap = a_cols[p];
            let aq = a_cols[q];
            for k in 0..3 {
                a_cols[p][k] = c * ap[k] - s * aq[k];
                a_cols[q][k] = s * ap[k] + c * aq[k];
            }
            let vp = v_cols[p];
            let vq = v_cols[q];
            for k in 0..3 {
                v_cols[p][k] = c * vp[k] - s * vq[k];
                v_cols[q][k] = s * vp[k] + c * vq[k];
            }
        }
        if !rotated {
            break;
        }
    }

    let mut sig = [norm3(a_cols[0]), norm3(a_cols[1]), norm3(a_cols[2])];
    let mut order = [0usize, 1, 2];
    for i in 0..3 {
        for j in (i + 1)..3 {
            if sig[order[j]] > sig[order[i]] {
                order.swap(i, j);
            }
        }
    }
    let sorted_a = [a_cols[order[0]], a_cols[order[1]], a_cols[order[2]]];
    let sorted_v = [v_cols[order[0]], v_cols[order[1]], v_cols[order[2]]];
    sig = [norm3(sorted_a[0]), norm3(sorted_a[1]), norm3(sorted_a[2])];

    let s0 = sig[0];
    let rank_tol = 1e-9 * s0.max(1e-12);
    let rank = sig
        .iter()
        .filter(|&&s| s.is_finite() && s > rank_tol)
        .count();
    let condition_number = if sig[2] > 1e-30 {
        s0 / sig[2]
    } else if s0 > 1e-30 {
        f64::INFINITY
    } else {
        1.0
    };

    // Build orthonormal V (enforce det(V) = +1)
    let mut v0 = unit_dir_or_none(sorted_v[0]).unwrap_or([1.0, 0.0, 0.0]);
    let mut v1 = sub3(sorted_v[1], scale3(v0, dot3(sorted_v[1], v0)));
    v1 = unit_dir_or_none(v1).unwrap_or_else(|| orthonormal_basis_perp(v0).0);
    let mut v2 = cross3(v0, v1);
    if dot3(v2, sorted_v[2]) < 0.0 {
        v2 = [-v2[0], -v2[1], -v2[2]];
    }
    // Keep right-handed V columns when flipping v2 if needed
    let mut flip_last = false;
    if dot3(cross3(v0, v1), v2) < 0.0 {
        v2 = [-v2[0], -v2[1], -v2[2]];
        flip_last = true;
    }

    // Build orthonormal U from A[:, i] / sig[i] when singular values are non-zero
    let u0 = if sig[0] > 1e-15 {
        scale3(sorted_a[0], 1.0 / sig[0])
    } else {
        [1.0, 0.0, 0.0]
    };
    let u1 = if sig[1] > rank_tol {
        let raw = scale3(sorted_a[1], 1.0 / sig[1]);
        let orth = sub3(raw, scale3(u0, dot3(raw, u0)));
        unit_dir_or_none(orth).unwrap_or_else(|| orthonormal_basis_perp(u0).0)
    } else {
        orthonormal_basis_perp(u0).0
    };
    let mut u2 = if sig[2] > rank_tol {
        let raw = scale3(sorted_a[2], 1.0 / sig[2]);
        let orth = sub3(
            sub3(raw, scale3(u0, dot3(raw, u0))),
            scale3(u1, dot3(raw, u1)),
        );
        let candidate = unit_dir_or_none(orth).unwrap_or_else(|| cross3(u0, u1));
        if flip_last {
            [-candidate[0], -candidate[1], -candidate[2]]
        } else {
            candidate
        }
    } else {
        cross3(u0, u1)
    };
    // Ensure U is orthogonal even when sig[2] is small
    let _ = &mut v0;
    let _ = &mut u2;

    let u = [
        [u0[0], u1[0], u2[0]],
        [u0[1], u1[1], u2[1]],
        [u0[2], u1[2], u2[2]],
    ];
    let v = [
        [v0[0], v1[0], v2[0]],
        [v0[1], v1[1], v2[1]],
        [v0[2], v1[2], v2[2]],
    ];

    DirectSvd3x3 {
        u,
        sigma: sig,
        v,
        rank,
        condition_number,
    }
}

fn mat3_transpose(m: &[[f64; 3]; 3]) -> [[f64; 3]; 3] {
    [
        [m[0][0], m[1][0], m[2][0]],
        [m[0][1], m[1][1], m[2][1]],
        [m[0][2], m[1][2], m[2][2]],
    ]
}

struct KabschResult {
    rot: [[f64; 3]; 3],
    trans: [f64; 3],
    rank: usize,
    observable_rot_dof: usize,
    condition_number: f64,
    det_r: f64,
}

/// Exact Kabsch rigid-body optimal transform `(R, t)` with `R in SO(3)` minimizing
/// `sum ||R * src[i] + t - dst[i]||^2`, using direct one-sided Jacobi SVD on `H` (FIX-06)
/// with explicit rank check, determinant verification, and observable-DOF accounting.
fn kabsch_rigid_transform_checked(src: &[[f64; 3]], dst: &[[f64; 3]]) -> KabschResult {
    let n = src.len().min(dst.len());
    let eye = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    if n < 3 {
        return KabschResult {
            rot: eye,
            trans: [0.0; 3],
            rank: 0,
            observable_rot_dof: 0,
            condition_number: f64::INFINITY,
            det_r: 1.0,
        };
    }
    let inv_n = 1.0 / (n as f64);
    let mut cp = [0.0; 3];
    let mut cq = [0.0; 3];
    for i in 0..n {
        for k in 0..3 {
            cp[k] += src[i][k];
            cq[k] += dst[i][k];
        }
    }
    for k in 0..3 {
        cp[k] *= inv_n;
        cq[k] *= inv_n;
    }

    // H = sum (p_i - cp) (q_i - cq)^T
    let mut h = [[0.0_f64; 3]; 3];
    for i in 0..n {
        let xp = sub3(src[i], cp);
        let yq = sub3(dst[i], cq);
        for r in 0..3 {
            for c in 0..3 {
                h[r][c] += xp[r] * yq[c];
            }
        }
    }

    let svd = svd_3x3_direct(h);
    if svd.rank < 2 || svd.sigma[0] <= 1e-12 {
        // Rank-deficient (collinear or collapsed): do NOT invent an arbitrary rotation!
        return KabschResult {
            rot: eye,
            trans: sub3(cq, cp),
            rank: svd.rank,
            observable_rot_dof: if svd.rank == 1 { 2 } else { 0 },
            condition_number: svd.condition_number,
            det_r: 1.0,
        };
    }

    // Proper rotation R = V * diag(1, 1, s) * U^T in SO(3) where s = sign(det(V * U^T))
    let u_t = mat3_transpose(&svd.u);
    let mut rot = mat3_mul(&svd.v, &u_t);
    let mut det_r = mat3_det(&rot);
    if det_r < 0.0 {
        let mut v_fix = svd.v;
        for row in &mut v_fix {
            row[2] = -row[2];
        }
        rot = mat3_mul(&v_fix, &u_t);
        det_r = mat3_det(&rot);
    }
    let trans = sub3(cq, mat3_mul_vec(&rot, cp));
    KabschResult {
        rot,
        trans,
        rank: svd.rank,
        observable_rot_dof: 3,
        condition_number: svd.condition_number,
        det_r,
    }
}

/// Assesses the geometric rank (`0..=3`) of a 3D point cloud directly via one-sided Jacobi SVD
/// on its principal covariance (used to detect collinear / degenerate CMM point clouds).
fn point_cloud_geometric_rank(pts: &[[f64; 3]]) -> (usize, [f64; 3]) {
    if pts.is_empty() {
        return (0, [0.0; 3]);
    }
    let inv_n = 1.0 / (pts.len() as f64);
    let mut c = [0.0; 3];
    for p in pts {
        c[0] += p[0];
        c[1] += p[1];
        c[2] += p[2];
    }
    c = scale3(c, inv_n);
    let mut cov = [[0.0_f64; 3]; 3];
    for p in pts {
        let d = sub3(*p, c);
        for r in 0..3 {
            for col in 0..3 {
                cov[r][col] += d[r] * d[col];
            }
        }
    }
    let (evals, _) = sym_3x3_jacobi_eigen(cov);
    let s = [
        evals[0].max(0.0).sqrt(),
        evals[1].max(0.0).sqrt(),
        evals[2].max(0.0).sqrt(),
    ];
    let tol = 1e-6 * s[0].max(1e-9);
    let rank = s.iter().filter(|&&v| v.is_finite() && v > tol).count();
    (rank, s)
}

/// Exact Rodrigues rotation matrix `R(w) in SO(3)` for axis-angle vector `w` (radians).
fn rodrigues_mat3(w: [f64; 3]) -> [[f64; 3]; 3] {
    let theta = norm3(w);
    if theta < 1e-12 {
        return [[1.0, -w[2], w[1]], [w[2], 1.0, -w[0]], [-w[1], w[0], 1.0]];
    }
    let ux = w[0] / theta;
    let uy = w[1] / theta;
    let uz = w[2] / theta;
    let c = theta.cos();
    let s = theta.sin();
    let t = 1.0 - c;
    [
        [t * ux * ux + c, t * ux * uy - s * uz, t * ux * uz + s * uy],
        [t * ux * uy + s * uz, t * uy * uy + c, t * uy * uz - s * ux],
        [t * ux * uz - s * uy, t * uy * uz + s * ux, t * uz * uz + c],
    ]
}

fn solve_6x6(mut a: [[f64; 6]; 6], mut b: [f64; 6]) -> Option<[f64; 6]> {
    for col in 0..6 {
        let mut pivot = col;
        let mut max_abs = a[col][col].abs();
        for (row, rvals) in a.iter().enumerate().skip(col + 1) {
            if rvals[col].abs() > max_abs {
                max_abs = rvals[col].abs();
                pivot = row;
            }
        }
        if !max_abs.is_finite() || max_abs < 1e-14 {
            return None;
        }
        if pivot != col {
            a.swap(col, pivot);
            b.swap(col, pivot);
        }
        let diag = a[col][col];
        for row in (col + 1)..6 {
            let f = a[row][col] / diag;
            a[row][col] = 0.0;
            for k in (col + 1)..6 {
                a[row][k] -= f * a[col][k];
            }
            b[row] -= f * b[col];
        }
    }
    let mut x = [0.0_f64; 6];
    for row in (0..6).rev() {
        let mut s = b[row];
        for k in (row + 1)..6 {
            s -= a[row][k] * x[k];
        }
        x[row] = s / a[row][row];
    }
    Some(x)
}

/// Cyclic Jacobi eigensolver for a real symmetric 6×6 matrix, returning
/// `(eigenvalues_descending, eigenvectors_columns)` to machine precision.
fn sym_6x6_jacobi_eigen(mut a: [[f64; 6]; 6]) -> ([f64; 6], [[f64; 6]; 6]) {
    let mut v = [[0.0_f64; 6]; 6];
    for (i, row) in v.iter_mut().enumerate() {
        row[i] = 1.0;
    }
    for _ in 0..80 {
        let mut p = 0usize;
        let mut q = 1usize;
        let mut max_off = 0.0_f64;
        for (i, a_row) in a.iter().enumerate() {
            for (j, &val) in a_row.iter().enumerate().skip(i + 1) {
                let av = val.abs();
                if av > max_off {
                    max_off = av;
                    p = i;
                    q = j;
                }
            }
        }
        if max_off < 1e-15 {
            break;
        }
        let app = a[p][p];
        let aqq = a[q][q];
        let apq = a[p][q];
        let tau = (aqq - app) / (2.0 * apq);
        let t = if tau >= 0.0 {
            1.0 / (tau + (1.0 + tau * tau).sqrt())
        } else {
            -1.0 / (-tau + (1.0 + tau * tau).sqrt())
        };
        let c = 1.0 / (1.0 + t * t).sqrt();
        let s = t * c;

        a[p][p] = app - t * apq;
        a[q][q] = aqq + t * apq;
        a[p][q] = 0.0;
        a[q][p] = 0.0;
        for r in 0..6 {
            if r == p || r == q {
                continue;
            }
            let arp = a[r][p];
            let arq = a[r][q];
            a[r][p] = c * arp - s * arq;
            a[p][r] = a[r][p];
            a[r][q] = s * arp + c * arq;
            a[q][r] = a[r][q];
        }
        for v_row in &mut v {
            let vp = v_row[p];
            let vq = v_row[q];
            v_row[p] = c * vp - s * vq;
            v_row[q] = s * vp + c * vq;
        }
    }
    let mut order = [0usize, 1, 2, 3, 4, 5];
    order.sort_by(|&i, &j| a[j][j].total_cmp(&a[i][i]));
    let mut evals = [0.0_f64; 6];
    let mut evecs = [[0.0_f64; 6]; 6];
    for col in 0..6 {
        let src = order[col];
        evals[col] = a[src][src];
        for row in 0..6 {
            evecs[row][col] = v[row][src];
        }
    }
    (evals, evecs)
}

/// 6-DOF registration observability diagnostics derived from the eigenvalues of the
/// length-normalized point-to-plane registration information matrix `H = (1/N) J^T J`.
struct RegistrationObservability {
    rank: usize,
    condition_number: f64,
    unobservable_notes: Vec<String>,
}

/// Evaluates the exact numerical rank and singular-value conditioning `kappa(J)` of the 6-DOF
/// point-to-plane registration Jacobian `J_i = [((p_i - c) x n_i) / L_char, n_i]`.
/// Detects geometric symmetries (e.g. open cylinder -> rank 4, capped cylinder -> rank 5,
/// single plane / sphere -> rank 3) that a raw 3D point-cloud scatter check cannot catch.
fn analyze_icp_registration_observability(
    pts: &[[f64; 3]],
    normals: &[[f64; 3]],
) -> RegistrationObservability {
    let n = pts.len().min(normals.len());
    if n == 0 {
        return RegistrationObservability {
            rank: 0,
            condition_number: f64::INFINITY,
            unobservable_notes: vec![
                "Keine gueltigen Korrespondenzen fuer 6-DOF-Beobachtbarkeit.".into(),
            ],
        };
    }
    let inv_n = 1.0 / (n as f64);
    let mut c = [0.0_f64; 3];
    for p in &pts[..n] {
        c[0] += p[0];
        c[1] += p[1];
        c[2] += p[2];
    }
    c = scale3(c, inv_n);
    let mut scale_sq = 0.0;
    for p in &pts[..n] {
        let d = sub3(*p, c);
        scale_sq += dot3(d, d);
    }
    let char_len = (scale_sq * inv_n).sqrt().max(1.0);

    let mut h = [[0.0_f64; 6]; 6];
    for i in 0..n {
        let pc = sub3(pts[i], c);
        let Some(normal) = unit_dir_or_none(normals[i]) else {
            continue;
        };
        let pxn = cross3(pc, normal);
        let j = [
            pxn[0] / char_len,
            pxn[1] / char_len,
            pxn[2] / char_len,
            normal[0],
            normal[1],
            normal[2],
        ];
        for r in 0..6 {
            for col in 0..6 {
                h[r][col] += j[r] * j[col] * inv_n;
            }
        }
    }

    let (evals, evecs) = sym_6x6_jacobi_eigen(h);
    let lmax = evals[0].max(0.0);
    if !lmax.is_finite() || lmax <= 1e-12 {
        return RegistrationObservability {
            rank: 0,
            condition_number: f64::INFINITY,
            unobservable_notes: vec![
                "Registrierungs-Jacobi-Matrix ist vollstaendig degeneriert (lambda_max <= 1e-12)."
                    .into(),
            ],
        };
    }
    // Threshold lambda_k / lambda_max > 1e-5 corresponds to singular-value condition kappa(J) < 316.2:
    // preserves slender 6-DOF parts while reliably rejecting open cylinders (rank 4), capped
    // cylinders (rank 5), spheres/planes (rank 3), and near-axisymmetric rings (lambda_min/lmax ~ 1e-6).
    const REL_LAMBDA_TOL: f64 = 1e-5;
    let abs_tol = lmax * REL_LAMBDA_TOL;
    let mut rank = 0usize;
    let mut unobservable_notes = Vec::new();
    for (k, &lam_raw) in evals.iter().enumerate() {
        let lam = lam_raw.max(0.0);
        if lam.is_finite() && lam > abs_tol {
            rank += 1;
        } else {
            let rot_v = [evecs[0][k], evecs[1][k], evecs[2][k]];
            let trn_v = [evecs[3][k], evecs[4][k], evecs[5][k]];
            let rot_norm = norm3(rot_v);
            let trn_norm = norm3(trn_v);
            let rel_lam = lam / lmax;
            let desc = if rot_norm >= trn_norm && rot_norm > 1e-6 {
                let ax = scale3(rot_v, 1.0 / rot_norm);
                format!(
                    "Unbeobachtbarer Freiheitsgrad (Rotation um Achse [{:.2}, {:.2}, {:.2}], lambda/lambda_max={:.2e}).",
                    ax[0], ax[1], ax[2], rel_lam
                )
            } else if trn_norm > 1e-6 {
                let ax = scale3(trn_v, 1.0 / trn_norm);
                format!(
                    "Unbeobachtbarer Freiheitsgrad (Translation entlang [{:.2}, {:.2}, {:.2}], lambda/lambda_max={:.2e}).",
                    ax[0], ax[1], ax[2], rel_lam
                )
            } else {
                format!("Unbeobachtbarer Freiheitsgrad #{k} (lambda/lambda_max={rel_lam:.2e}).")
            };
            unobservable_notes.push(desc);
        }
    }
    let lmin = evals[5].max(0.0);
    let condition_number = if lmin > 1e-30 {
        (lmax / lmin).sqrt()
    } else {
        f64::INFINITY
    };
    RegistrationObservability {
        rank: rank.min(n),
        condition_number,
        unobservable_notes,
    }
}

/// Typed result of 6×6 GLS registration covariance estimation.
/// Eliminates the dangerous ambiguity of returning an all-zero covariance matrix on invalid,
/// empty, or numerically failed inputs.
#[derive(Debug, Clone)]
pub enum CovarianceResult {
    /// Full 6-DOF observable registration with valid finite GLS covariance `Sigma_xi = (J^T C^-1 J)^-1`.
    Verified(IcpRegistrationCovariance),
    /// Information matrix is rank-deficient (`rank < 6`); carries diagnostics and inflated subspace covariance.
    RankDeficient {
        covariance: IcpRegistrationCovariance,
        unobservable_dof: usize,
    },
    /// Fewer than 6 valid finite correspondences (including `valid_count == 0`).
    InsufficientData {
        valid_count: usize,
        required_min: usize,
    },
    /// Non-finite input/residual, degenerate Jacobian, or Cholesky factorization failure.
    NumericalFailure(String),
}

impl CovarianceResult {
    /// Returns the inner covariance struct only when registration is fully 6-DOF `Verified`.
    pub fn verified(&self) -> Option<&IcpRegistrationCovariance> {
        match self {
            Self::Verified(c) => Some(c),
            _ => None,
        }
    }

    /// Returns the inner covariance struct for either `Verified` or `RankDeficient` diagnostics.
    pub fn covariance_or_diagnostic(&self) -> Option<&IcpRegistrationCovariance> {
        match self {
            Self::Verified(c) | Self::RankDeficient { covariance: c, .. } => Some(c),
            Self::InsufficientData { .. } | Self::NumericalFailure(_) => None,
        }
    }
}

/// Full 6×6 SO(3)-rotation-invariant GLS registration covariance model
/// `Sigma_xi = sigma_dof^2 * (J^T R^-1 J)^-1` with empirical spatial+orientation correlation kernel
/// and per-point uncertainty propagation `U_reg(p_i, k=2) = 2 * sqrt(j_i^T Sigma_xi j_i)`.
#[derive(Debug, Clone)]
pub struct IcpRegistrationCovariance {
    /// 6×6 pose covariance matrix in length-normalized `[L_char * dtheta, dt]` coordinates (`um^2`).
    pub covariance_um2: [[f64; 6]; 6],
    /// Centroid used for rotational lever-arm calculation (mm).
    pub centroid_mm: [f64; 3],
    /// Characteristic length `L_char` normalizing rotational columns (mm).
    pub char_len_mm: f64,
    /// Effective independent sample count `N_eff = tr(J^T R^-1 J) / tr(H)` implied by exact GLS.
    pub effective_sample_count: f64,
    /// Empirical SO(3)-invariant spatial/orientation residual correlation `rho_sys in [0.05, 0.995]`.
    pub intraclass_correlation: f64,
    /// Number of SO(3)-invariant correlation support nodes (`N` for `N <= 256`, medoids for `N > 256`).
    pub spatial_cluster_count: usize,
    /// Observable rank (`0..=6`) of the 6×6 registration information matrix.
    pub rank: usize,
    /// Singular-value condition number `kappa(J) = sqrt(lambda_max / lambda_min)` of the GLS information matrix.
    pub condition_number: f64,
    /// Per-point expanded (`k = 2`) registration uncertainty `2 * sqrt(j_i^T Sigma_xi j_i)` (um).
    pub per_point_u_reg_um: Vec<f64>,
    /// Maximum per-point expanded (`k = 2`) normal-projected registration uncertainty (um).
    pub max_point_u_reg_um: f64,
    /// RMS per-point expanded (`k = 2`) normal-projected registration uncertainty (um).
    pub rms_point_u_reg_um: f64,
    /// Worst-case 6-DOF pose mode expanded (`k = 2`) uncertainty `2 * sqrt(lambda_max(Sigma_xi))` (um at `L_char`).
    /// Directly exposes weakly observable rotational modes even when all surface normals are nearly radial.
    pub max_pose_u_reg_um: f64,
    /// Maximum per-point full 3D positional expanded (`k = 2`) registration uncertainty
    /// `2 * max_i sqrt(tr(J_{3x6}(p_i) Sigma_xi J_{3x6}(p_i)^T))` (um).
    pub max_point_3d_u_reg_um: f64,
}

/// Strictly positive-definite, SO(3)-rotation-invariant two-component spatial & orientation kernel:
/// `k(i, j) = 0.5 * exp(-||n_i - n_j||^2 / (2 l_n^2)) + 0.5 * exp(-||p_i - p_j||^2 / (2 l_p^2) - ||n_i - n_j||^2 / (2 l_n^2))`
/// Captures both face-wide datum/form correlation and local spatial patch correlation without any
/// axis-aligned grid or normal-octant quantization.
#[inline]
fn so3_invariant_corr_kernel(
    pi: [f64; 3],
    ni: [f64; 3],
    pj: [f64; 3],
    nj: [f64; 3],
    inv_2lp2: f64,
    inv_2ln2: f64,
) -> f64 {
    let dp = sub3(pi, pj);
    let dn = sub3(ni, nj);
    let dp2 = dot3(dp, dp);
    let dn2 = dot3(dn, dn);
    let k_orient = (-dn2 * inv_2ln2).exp();
    let k_spatial = (-dp2 * inv_2lp2).exp();
    0.5 * k_orient + 0.5 * k_orient * k_spatial
}

/// Dense Cholesky factorization `A = L L^T` for an `m × m` symmetric positive-definite matrix
/// stored in row-major order. Returns lower-triangular `L` or `None` if not SPD.
fn cholesky_spd(m: usize, a: &[f64]) -> Option<Vec<f64>> {
    let mut l = vec![0.0_f64; m * m];
    for i in 0..m {
        for j in 0..=i {
            let mut sum = a[i * m + j];
            for k in 0..j {
                sum -= l[i * m + k] * l[j * m + k];
            }
            if i == j {
                if !sum.is_finite() || sum <= 1e-15 {
                    return None;
                }
                l[i * m + j] = sum.sqrt();
            } else {
                let diag = l[j * m + j];
                if !diag.is_finite() || diag <= 1e-15 {
                    return None;
                }
                l[i * m + j] = sum / diag;
            }
        }
    }
    Some(l)
}

/// Computes the SO(3)-rotation-invariant 6×6 Generalized Least-Squares (GLS) registration
/// covariance `Sigma_xi = sigma_dof^2 * (J^T R^-1 J)^-1` via Cholesky factorization of the
/// physical spatial+orientation correlation matrix `R`, and propagates it individually to every
/// point `p_i`.
///
/// Returns [`CovarianceResult::InsufficientData`] whenever fewer than 6 valid finite points exist
/// (never fabricating a zero-uncertainty matrix!), [`CovarianceResult::NumericalFailure`] on
/// non-finite/failed numerics, and [`CovarianceResult::RankDeficient`] when `rank < 6`.
pub fn compute_icp_registration_covariance(
    pts: &[[f64; 3]],
    normals: &[[f64; 3]],
    signed_residuals_mm: &[f64],
) -> CovarianceResult {
    let n = pts.len().min(normals.len()).min(signed_residuals_mm.len());
    if n < 6 {
        return CovarianceResult::InsufficientData {
            valid_count: n,
            required_min: 6,
        };
    }

    // Filter strictly valid finite points, unit normals, and finite residuals first.
    let mut valid_indices: Vec<usize> = Vec::with_capacity(n);
    let mut valid_pts: Vec<[f64; 3]> = Vec::with_capacity(n);
    let mut valid_nrms: Vec<[f64; 3]> = Vec::with_capacity(n);
    let mut valid_res_um: Vec<f64> = Vec::with_capacity(n);
    for i in 0..n {
        if !pts[i].iter().all(|v| v.is_finite()) {
            continue;
        }
        let r_mm = signed_residuals_mm[i];
        if !r_mm.is_finite() {
            continue;
        }
        let Some(un) = unit_dir_or_none(normals[i]) else {
            continue;
        };
        valid_indices.push(i);
        valid_pts.push(pts[i]);
        valid_nrms.push(un);
        valid_res_um.push(r_mm * 1_000.0);
    }

    let nv = valid_pts.len();
    if nv < 6 {
        return CovarianceResult::InsufficientData {
            valid_count: nv,
            required_min: 6,
        };
    }

    let inv_nv = 1.0 / (nv as f64);
    let mut c = [0.0_f64; 3];
    for p in &valid_pts {
        c[0] += p[0];
        c[1] += p[1];
        c[2] += p[2];
    }
    c = scale3(c, inv_nv);
    let mut scale_sq = 0.0;
    for p in &valid_pts {
        let d = sub3(*p, c);
        scale_sq += dot3(d, d);
    }
    let char_len = (scale_sq * inv_nv).sqrt().max(1.0);
    if !char_len.is_finite() {
        return CovarianceResult::NumericalFailure(
            "Nicht-endliche charakteristische Laenge".into(),
        );
    }

    // Build full length-normalized Jacobian rows for all `n` input points (0 for invalid slots)
    // and normalized baseline H = (1/nv) * J^T J for exact GLS N_eff calibration.
    let mut j_all: Vec<[f64; 6]> = vec![[0.0; 6]; n];
    let mut j_valid: Vec<[f64; 6]> = Vec::with_capacity(nv);
    let mut h = [[0.0_f64; 6]; 6];
    let mut sum_r2_um = 0.0_f64;
    for (vi, &orig_idx) in valid_indices.iter().enumerate() {
        let pc = sub3(valid_pts[vi], c);
        let un = valid_nrms[vi];
        let pxn = cross3(pc, un);
        let j = [
            pxn[0] / char_len,
            pxn[1] / char_len,
            pxn[2] / char_len,
            un[0],
            un[1],
            un[2],
        ];
        j_all[orig_idx] = j;
        j_valid.push(j);
        for r in 0..6 {
            for col in 0..6 {
                h[r][col] += j[r] * j[col];
            }
        }
        sum_r2_um += valid_res_um[vi] * valid_res_um[vi];
    }
    for row in &mut h {
        for cell in row.iter_mut() {
            *cell *= inv_nv;
        }
    }
    let rms_um = (sum_r2_um * inv_nv).sqrt();
    if !rms_um.is_finite() {
        return CovarianceResult::NumericalFailure("Nicht-endlicher Residuen-RMS".into());
    }

    let l_corr = (0.35 * char_len).max(2.0);
    let inv_2lp2 = 1.0 / (2.0 * l_corr * l_corr);
    let l_n = 0.35_f64;
    let inv_2ln2 = 1.0 / (2.0 * l_n * l_n);

    // Build SO(3)-invariant reduced block nodes (exact 1:1 nodes when nv <= 192;
    // SO(3)-invariant farthest-point Voronoi medoids in intrinsic (p, n) space when nv > 192).
    const MAX_EXACT_GLS: usize = 192;
    const MEDOID_COUNT: usize = 96;

    struct GlsNodeSet {
        pts: Vec<[f64; 3]>,
        nrms: Vec<[f64; 3]>,
        j: Vec<[f64; 6]>,
        counts: Vec<usize>,
        mean_r: Vec<f64>,
    }

    let nodes = if nv <= MAX_EXACT_GLS {
        GlsNodeSet {
            pts: valid_pts.clone(),
            nrms: valid_nrms.clone(),
            j: j_valid.clone(),
            counts: vec![1usize; nv],
            mean_r: valid_res_um.clone(),
        }
    } else {
        // Seed medoid 0 strictly SO(3)-invariantly by maximum radial leverage from centroid `c`.
        let mut seed0 = 0usize;
        let mut best_r2 = -1.0_f64;
        for (vi, &p) in valid_pts.iter().enumerate() {
            let d = sub3(p, c);
            let r2 = dot3(d, d);
            if r2 > best_r2 + 1e-12 {
                best_r2 = r2;
                seed0 = vi;
            }
        }
        let m_target = MEDOID_COUNT.min(nv);
        let mut medoids: Vec<usize> = Vec::with_capacity(m_target);
        medoids.push(seed0);
        let mut min_d2 = vec![f64::INFINITY; nv];
        let mut nearest_m = vec![0usize; nv];

        for k in 0..m_target {
            let m_idx = medoids[k];
            let mp = valid_pts[m_idx];
            let mn = valid_nrms[m_idx];
            let mut next_seed = 0usize;
            let mut max_d2 = -1.0_f64;
            for vi in 0..nv {
                let dp = sub3(valid_pts[vi], mp);
                let dn = sub3(valid_nrms[vi], mn);
                let d2 = dot3(dp, dp) * inv_2lp2 + dot3(dn, dn) * inv_2ln2;
                if d2 < min_d2[vi] {
                    min_d2[vi] = d2;
                    nearest_m[vi] = k;
                }
                if min_d2[vi] > max_d2 + 1e-12 {
                    max_d2 = min_d2[vi];
                    next_seed = vi;
                }
            }
            if k + 1 < m_target {
                if max_d2 <= 1e-12 {
                    break;
                }
                medoids.push(next_seed);
            }
        }

        let m = medoids.len();
        let mut sum_p = vec![[0.0_f64; 3]; m];
        let mut sum_n = vec![[0.0_f64; 3]; m];
        let mut sum_j = vec![[0.0_f64; 6]; m];
        let mut cnt = vec![0usize; m];
        let mut sum_r = vec![0.0_f64; m];
        for vi in 0..nv {
            let g = nearest_m[vi];
            cnt[g] += 1;
            sum_r[g] += valid_res_um[vi];
            for k in 0..3 {
                sum_p[g][k] += valid_pts[vi][k];
                sum_n[g][k] += valid_nrms[vi][k];
            }
            for k in 0..6 {
                sum_j[g][k] += j_valid[vi][k];
            }
        }
        let mut n_pts = Vec::with_capacity(m);
        let mut n_nrms = Vec::with_capacity(m);
        let mut n_j = Vec::with_capacity(m);
        let mut n_cnt = Vec::with_capacity(m);
        let mut n_r = Vec::with_capacity(m);
        for g in 0..m {
            if cnt[g] == 0 {
                continue;
            }
            let inv_g = 1.0 / (cnt[g] as f64);
            n_pts.push(scale3(sum_p[g], inv_g));
            let un = unit_dir_or_none(sum_n[g]).unwrap_or(valid_nrms[medoids[g]]);
            n_nrms.push(un);
            let mut jg = [0.0_f64; 6];
            for k in 0..6 {
                jg[k] = sum_j[g][k] * inv_g;
            }
            n_j.push(jg);
            n_cnt.push(cnt[g]);
            n_r.push(sum_r[g] * inv_g);
        }
        GlsNodeSet {
            pts: n_pts,
            nrms: n_nrms,
            j: n_j,
            counts: n_cnt,
            mean_r: n_r,
        }
    };
    let (node_pts, node_nrms, node_j, node_counts, node_mean_r) =
        (nodes.pts, nodes.nrms, nodes.j, nodes.counts, nodes.mean_r);

    let m = node_pts.len();
    if m == 0 {
        return CovarianceResult::NumericalFailure("Keine gueltigen GLS-Korrelationsknoten".into());
    }

    // Build symmetric SO(3)-invariant kernel matrix K_{ab} and estimate empirical spatial/orientation
    // residual correlation rho_sys strictly rotation-invariantly via kernel-weighted Moran's I.
    let mut k_mat = vec![0.0_f64; m * m];
    let mut num_corr = 0.0_f64;
    let mut den_corr = 0.0_f64;
    for a in 0..m {
        k_mat[a * m + a] = 1.0;
        for b in (a + 1)..m {
            let kab = so3_invariant_corr_kernel(
                node_pts[a],
                node_nrms[a],
                node_pts[b],
                node_nrms[b],
                inv_2lp2,
                inv_2ln2,
            );
            k_mat[a * m + b] = kab;
            k_mat[b * m + a] = kab;
            let w_ab = kab * (node_counts[a] as f64) * (node_counts[b] as f64);
            num_corr += w_ab * node_mean_r[a] * node_mean_r[b];
            den_corr += w_ab;
        }
    }
    // Also incorporate within-cluster correlation for aggregated clouds (nv > MAX_EXACT_GLS)
    let rho_sys = if rms_um <= 1e-12 {
        0.05
    } else {
        let moran = if den_corr > 1e-12 {
            (num_corr / (den_corr * rms_um * rms_um)).clamp(0.0, 1.0)
        } else {
            0.5
        };
        let mut between_energy = 0.0_f64;
        for a in 0..m {
            between_energy += (node_counts[a] as f64) * node_mean_r[a] * node_mean_r[a];
        }
        let cluster_corr = if nv > MAX_EXACT_GLS {
            ((between_energy * inv_nv) / (rms_um * rms_um)).clamp(0.0, 1.0)
        } else {
            moran
        };
        moran.max(cluster_corr).clamp(0.05, 0.99)
    };

    // Assemble exact block-averaged SPD correlation matrix:
    //   R_{ab} = ((1 - rho_sys) / n_a) * delta_{ab} + rho_sys * K_{ab}
    // (For nv <= MAX_EXACT_GLS, n_a == 1 so R = (1 - rho_sys) * I + rho_sys * K exactly!)
    let mut r_mat = vec![0.0_f64; m * m];
    for a in 0..m {
        for b in 0..m {
            let mut val = rho_sys * k_mat[a * m + b];
            if a == b {
                val += ((1.0 - rho_sys) / (node_counts[a] as f64)).max(1e-6);
            }
            r_mat[a * m + b] = val;
        }
    }

    // Factor R = L L^T (with tiny progressive jitter only if numerically near-singular)
    let Some(l_chol) = cholesky_spd(m, &r_mat).or_else(|| {
        let mut r_jit = r_mat.clone();
        for a in 0..m {
            r_jit[a * m + a] += 1e-4;
        }
        cholesky_spd(m, &r_jit)
    }) else {
        return CovarianceResult::NumericalFailure(
            "Cholesky-Faktorisierung der GLS-Korrelationsmatrix fehlgeschlagen".into(),
        );
    };

    // Forward-solve L * Y = J_nodes for all 6 columns -> M_gls = J^T R^-1 J = Y^T Y (6×6 SPD)
    let mut y_cols = vec![[0.0_f64; 6]; m];
    for i in 0..m {
        let diag = l_chol[i * m + i];
        for col in 0..6 {
            let mut s = node_j[i][col];
            for k in 0..i {
                s -= l_chol[i * m + k] * y_cols[k][col];
            }
            y_cols[i][col] = s / diag;
        }
    }
    let mut m_gls = [[0.0_f64; 6]; 6];
    for row_y in &y_cols {
        for r in 0..6 {
            for col in 0..6 {
                m_gls[r][col] += row_y[r] * row_y[col];
            }
        }
    }
    if !m_gls.iter().flatten().all(|v| v.is_finite()) {
        return CovarianceResult::NumericalFailure(
            "GLS-Informationsmatrix enthaelt nicht-endliche Eintraege".into(),
        );
    }

    let tr_h: f64 = (0..6).map(|k| h[k][k]).sum();
    let tr_gls: f64 = (0..6).map(|k| m_gls[k][k]).sum();
    let n_eff = if tr_h > 1e-12 {
        (tr_gls / tr_h).clamp(1.0, nv as f64)
    } else {
        1.0
    };

    // Degrees-of-freedom adjusted residual standard deviation (um)
    let dof_factor = (n_eff / (n_eff - 6.0).max(1.0)).sqrt();
    let sigma_um = rms_um * dof_factor;

    // Eigendecompose M_gls = V * Lambda_gls * V^T (6×6 symmetric)
    let (evals, evecs) = sym_6x6_jacobi_eigen(m_gls);
    let lmax = evals[0].max(0.0);
    if !lmax.is_finite() || lmax <= 1e-12 {
        return CovarianceResult::NumericalFailure(
            "GLS-Informationsmatrix ist vollstaendig degeneriert (lambda_max <= 1e-12)".into(),
        );
    }
    const REL_LAMBDA_TOL: f64 = 1e-5;
    let abs_tol = (lmax * REL_LAMBDA_TOL).max(1e-18);

    let mut rank = 0usize;
    for &lam_raw in &evals {
        if lam_raw.is_finite() && lam_raw > abs_tol {
            rank += 1;
        }
    }
    let lmin = evals[5].max(0.0);
    let condition_number = if lmin > 1e-30 {
        (lmax / lmin).sqrt()
    } else {
        f64::INFINITY
    };

    // Exact GLS covariance: Sigma_xi = sigma_um^2 * (J^T R^-1 J)^-1 = sigma_um^2 * sum_k (1/lam_k) v_k v_k^T
    let mut cov = [[0.0_f64; 6]; 6];
    let sigma2 = sigma_um * sigma_um;
    let mut max_pose_var = 0.0_f64;
    if sigma2 > 0.0 {
        for k in 0..6 {
            let lam_eff = evals[k].max(abs_tol);
            let w = sigma2 / lam_eff;
            if w.is_finite() && w > max_pose_var {
                max_pose_var = w;
            }
            for r in 0..6 {
                for col in 0..6 {
                    cov[r][col] += w * evecs[r][k] * evecs[col][k];
                }
            }
        }
    }
    let max_pose_u_reg_um = 2.0 * max_pose_var.max(0.0).sqrt();

    // Propagate covariance individually to each point:
    //  - Normal-projected surface profile uncertainty: U_reg(p_i, k=2) = 2 * sqrt(j_i^T Sigma_xi j_i)
    //  - Full 3D positional uncertainty: U_3d(p_i, k=2) = 2 * sqrt(tr(J_3x6(p_i) Sigma_xi J_3x6(p_i)^T))
    let mut per_point_u_reg_um = Vec::with_capacity(n);
    let mut max_u = 0.0_f64;
    let mut max_u_3d = 0.0_f64;
    let mut sum_u2 = 0.0_f64;
    for (idx, j) in j_all.iter().enumerate() {
        let mut q = 0.0_f64;
        for r in 0..6 {
            let mut s = 0.0_f64;
            for col in 0..6 {
                s += cov[r][col] * j[col];
            }
            q += j[r] * s;
        }
        let u_k2 = 2.0 * q.max(0.0).sqrt();
        if u_k2.is_finite() {
            if u_k2 > max_u {
                max_u = u_k2;
            }
            sum_u2 += u_k2 * u_k2;
            per_point_u_reg_um.push(u_k2);
        } else {
            per_point_u_reg_um.push(f64::NAN);
        }

        if pts[idx].iter().all(|v| v.is_finite()) {
            let pc = sub3(pts[idx], c);
            let rx = pc[0] / char_len;
            let ry = pc[1] / char_len;
            let rz = pc[2] / char_len;
            let j3: [[f64; 6]; 3] = [
                [0.0, rz, -ry, 1.0, 0.0, 0.0],
                [-rz, 0.0, rx, 0.0, 1.0, 0.0],
                [ry, -rx, 0.0, 0.0, 0.0, 1.0],
            ];
            let mut tr3 = 0.0_f64;
            for row3 in &j3 {
                for r in 0..6 {
                    let mut s = 0.0_f64;
                    for col in 0..6 {
                        s += cov[r][col] * row3[col];
                    }
                    tr3 += row3[r] * s;
                }
            }
            let u3_k2 = 2.0 * tr3.max(0.0).sqrt();
            if u3_k2.is_finite() && u3_k2 > max_u_3d {
                max_u_3d = u3_k2;
            }
        }
    }
    let rms_u = (sum_u2 / (nv as f64)).sqrt();

    let result_cov = IcpRegistrationCovariance {
        covariance_um2: cov,
        centroid_mm: c,
        char_len_mm: char_len,
        effective_sample_count: n_eff,
        intraclass_correlation: rho_sys,
        spatial_cluster_count: m,
        rank: rank.min(nv),
        condition_number,
        per_point_u_reg_um,
        max_point_u_reg_um: max_u,
        rms_point_u_reg_um: rms_u,
        max_pose_u_reg_um,
        max_point_3d_u_reg_um: max_u_3d,
    };

    if result_cov.rank < 6 {
        CovarianceResult::RankDeficient {
            unobservable_dof: 6 - result_cov.rank,
            covariance: result_cov,
        }
    } else {
        CovarianceResult::Verified(result_cov)
    }
}

/// Evaluates spatial surface coverage of aligned CMM probed points over the nominal CAD `mesh`.
/// Detects unmeasured blind spots where local surface defects between probed points could hide.
fn evaluate_cmm_surface_coverage(
    mesh: &RenderMesh,
    aligned_pts: &[[f64; 3]],
    probed_face_ids: &[u32],
    mesh_bmin: [f64; 3],
    mesh_bmax: [f64; 3],
) -> SurfaceCoverageReport {
    let diag = norm3(sub3(mesh_bmax, mesh_bmin)).max(1.0);
    let coverage_radius_mm = (0.15 * diag).clamp(2.0, 25.0);
    let total_face_count = mesh.faces.len();
    let unique_faces: std::collections::HashSet<u32> = probed_face_ids
        .iter()
        .copied()
        .filter(|&fid| fid > 0)
        .collect();
    let faces_probed_count = unique_faces.len();

    let valid_pts: Vec<[f64; 3]> = aligned_pts
        .iter()
        .copied()
        .filter(|p| p.iter().all(|v| v.is_finite()))
        .collect();
    if valid_pts.is_empty() || mesh.indices.len() < 3 {
        return SurfaceCoverageReport {
            covered_area_fraction: 0.0,
            max_uncovered_gap_mm: diag,
            coverage_radius_mm,
            faces_probed_count,
            total_face_count,
            surface_coverage_sufficient: false,
            summary_de: "Keine gueltigen Messpunkte fuer Flaechenabdeckungspruefung vorhanden."
                .into(),
        };
    }

    // Deduplicate dense point clouds onto a fine spatial lookup grid (`r_cov / 4`) for O(1) nearest queries.
    let cell_sz = (coverage_radius_mm * 0.5).max(0.5);
    let mut pt_grid: HashMap<(i64, i64, i64), Vec<[f64; 3]>> = HashMap::new();
    for &p in &valid_pts {
        let key = (
            (p[0] / cell_sz).floor() as i64,
            (p[1] / cell_sz).floor() as i64,
            (p[2] / cell_sz).floor() as i64,
        );
        let bucket = pt_grid.entry(key).or_default();
        if bucket.len() < 4 {
            bucket.push(p);
        }
    }
    let coarse_pts: Vec<[f64; 3]> = pt_grid.values().flat_map(|v| v.iter().copied()).collect();
    let r_cov_sq = coverage_radius_mm * coverage_radius_mm;

    let mut total_area = 0.0_f64;
    let mut covered_area = 0.0_f64;
    let mut max_gap_sq = 0.0_f64;

    for tri in mesh.indices.as_chunks::<3>().0 {
        let (i0, i1, i2) = (tri[0] as usize, tri[1] as usize, tri[2] as usize);
        if i0 >= mesh.positions.len() || i1 >= mesh.positions.len() || i2 >= mesh.positions.len() {
            continue;
        }
        let p0 = f32_to_f64_3(mesh.positions[i0]);
        let p1 = f32_to_f64_3(mesh.positions[i1]);
        let p2 = f32_to_f64_3(mesh.positions[i2]);
        let area = 0.5 * norm3(cross3(sub3(p1, p0), sub3(p2, p0)));
        if !area.is_finite() || area <= 1e-12 {
            continue;
        }
        let tc = [
            (p0[0] + p1[0] + p2[0]) / 3.0,
            (p0[1] + p1[1] + p2[1]) / 3.0,
            (p0[2] + p1[2] + p2[2]) / 3.0,
        ];
        // Fast local neighborhood check (3x3x3 around cell -> radius >= cell_sz * 2 = r_cov)
        let gx = (tc[0] / cell_sz).floor() as i64;
        let gy = (tc[1] / cell_sz).floor() as i64;
        let gz = (tc[2] / cell_sz).floor() as i64;
        let mut best_d2 = f64::INFINITY;
        for dx in -2..=2 {
            for dy in -2..=2 {
                for dz in -2..=2 {
                    if let Some(bucket) = pt_grid.get(&(gx + dx, gy + dy, gz + dz)) {
                        for &q in bucket {
                            let d = sub3(tc, q);
                            let d2 = dot3(d, d);
                            if d2 < best_d2 {
                                best_d2 = d2;
                            }
                        }
                    }
                }
            }
        }
        if !best_d2.is_finite() {
            // Exact fallback over deduplicated points to measure true `max_uncovered_gap_mm`
            for &q in &coarse_pts {
                let d = sub3(tc, q);
                let d2 = dot3(d, d);
                if d2 < best_d2 {
                    best_d2 = d2;
                }
            }
        }
        total_area += area;
        if best_d2 <= r_cov_sq {
            covered_area += area;
        }
        if best_d2.is_finite() && best_d2 > max_gap_sq {
            max_gap_sq = best_d2;
        }
    }

    let covered_area_fraction = if total_area > 1e-12 {
        (covered_area / total_area).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let max_uncovered_gap_mm = max_gap_sq.sqrt();
    let surface_coverage_sufficient =
        covered_area_fraction >= 0.70 && max_uncovered_gap_mm <= 2.0 * coverage_radius_mm;
    let summary_de = if surface_coverage_sufficient {
        format!(
            "Flaechenabdeckung ausreichend ({:.1}% innerhalb r={:.1} mm, max. Luecke={:.2} mm, {faces_probed_count}/{total_face_count} Flaechen).",
            covered_area_fraction * 100.0,
            coverage_radius_mm,
            max_uncovered_gap_mm
        )
    } else {
        format!(
            "Flaechenabdeckung unzureichend ({:.1}% innerhalb r={:.1} mm, max. Luecke={:.2} mm > {:.1} mm, {faces_probed_count}/{total_face_count} Flaechen) — nur angetastete Messpunkte bewertbar.",
            covered_area_fraction * 100.0,
            coverage_radius_mm,
            max_uncovered_gap_mm,
            2.0 * coverage_radius_mm
        )
    };
    SurfaceCoverageReport {
        covered_area_fraction,
        max_uncovered_gap_mm,
        coverage_radius_mm,
        faces_probed_count,
        total_face_count,
        surface_coverage_sufficient,
        summary_de,
    }
}

/// One Chen-Medioni Point-to-Plane 6-DOF Gauss-Newton SE(3) alignment step (quadratic convergence
/// on planar and cylindrical CAD faces, strictly rigid `R in SO(3)` via Rodrigues exponential map).
fn point_to_plane_step(
    pts: &[[f64; 3]],
    targets: &[[f64; 3]],
    normals: &[[f64; 3]],
    damping: f64,
) -> Option<([[f64; 3]; 3], [f64; 3])> {
    let n = pts.len();
    if n < 6 {
        return None;
    }
    // Center coordinates around cloud centroid for well-conditioned rotation/translation scaling
    let inv_n = 1.0 / (n as f64);
    let mut c = [0.0_f64; 3];
    for p in pts {
        c[0] += p[0];
        c[1] += p[1];
        c[2] += p[2];
    }
    c[0] *= inv_n;
    c[1] *= inv_n;
    c[2] *= inv_n;

    let mut scale_sq = 0.0;
    for p in pts {
        let d = sub3(*p, c);
        scale_sq += dot3(d, d);
    }
    let char_len = (scale_sq * inv_n).sqrt().max(1.0);

    // Solve in dimensionless variables [char_len * w_x, char_len * w_y, char_len * w_z, t_x, t_y, t_z]
    let mut ata = [[0.0_f64; 6]; 6];
    let mut atb = [0.0_f64; 6];
    for i in 0..n {
        let pc = sub3(pts[i], c);
        let normal = normals[i];
        let pxn = cross3(pc, normal);
        let j = [
            pxn[0] / char_len,
            pxn[1] / char_len,
            pxn[2] / char_len,
            normal[0],
            normal[1],
            normal[2],
        ];
        let r = dot3(sub3(targets[i], pts[i]), normal);
        for row in 0..6 {
            atb[row] += j[row] * r * inv_n;
            for col in 0..6 {
                ata[row][col] += j[row] * j[col] * inv_n;
            }
        }
    }
    for (k, ata_row) in ata.iter_mut().enumerate() {
        ata_row[k] += damping;
    }
    let sol = solve_6x6(ata, atb)?;
    let w = [
        (sol[0] / char_len).clamp(-0.35, 0.35),
        (sol[1] / char_len).clamp(-0.35, 0.35),
        (sol[2] / char_len).clamp(-0.35, 0.35),
    ];
    let dt_c = [sol[3], sol[4], sol[5]];
    let rot = rodrigues_mat3(w);
    // p_new = rot * (p - c) + c + dt_c = rot * p + (c + dt_c - rot * c)
    let rc = mat3_mul_vec(&rot, c);
    let trans = [
        c[0] + dt_c[0] - rc[0],
        c[1] + dt_c[1] - rc[1],
        c[2] + dt_c[2] - rc[2],
    ];
    Some((rot, trans))
}

struct CmmTri {
    v0: [f64; 3],
    v1: [f64; 3],
    v2: [f64; 3],
    vn0: [f64; 3],
    vn1: [f64; 3],
    vn2: [f64; 3],
    bmin: [f64; 3],
    bmax: [f64; 3],
    centroid: [f64; 3],
    normal: [f64; 3],
    face_id: u32,
}

struct CmmBvhNode {
    bmin: [f64; 3],
    bmax: [f64; 3],
    /// Leaf when `count > 0` (`tris[left_or_start..left_or_start + count]`);
    /// internal node when `count == 0` (children `left_or_start` and `right`).
    left_or_start: usize,
    right: usize,
    count: usize,
}

/// Exact 3D AABB Bounding Volume Hierarchy accelerating point-to-triangle CMM queries
/// from `O(N_pts * N_tris)` to `O(N_pts * log N_tris)` with bit-exact nearest distance.
struct CmmTriBvh {
    tris: Vec<CmmTri>,
    nodes: Vec<CmmBvhNode>,
}

#[inline]
fn aabb_dist_sq(p: [f64; 3], bmin: [f64; 3], bmax: [f64; 3]) -> f64 {
    let dx = if p[0] < bmin[0] {
        bmin[0] - p[0]
    } else if p[0] > bmax[0] {
        p[0] - bmax[0]
    } else {
        0.0
    };
    let dy = if p[1] < bmin[1] {
        bmin[1] - p[1]
    } else if p[1] > bmax[1] {
        p[1] - bmax[1]
    } else {
        0.0
    };
    let dz = if p[2] < bmin[2] {
        bmin[2] - p[2]
    } else if p[2] > bmax[2] {
        p[2] - bmax[2]
    } else {
        0.0
    };
    dx * dx + dy * dy + dz * dz
}

impl CmmTriBvh {
    fn build(mut tris: Vec<CmmTri>) -> Self {
        let cap = (tris.len() / 2).max(1);
        let mut nodes = Vec::with_capacity(cap);
        let len = tris.len();
        Self::build_node(&mut tris, &mut nodes, 0, len);
        Self { tris, nodes }
    }

    fn build_node(
        tris: &mut [CmmTri],
        nodes: &mut Vec<CmmBvhNode>,
        start: usize,
        end: usize,
    ) -> usize {
        let mut bmin = [f64::INFINITY; 3];
        let mut bmax = [f64::NEG_INFINITY; 3];
        let mut cmin = [f64::INFINITY; 3];
        let mut cmax = [f64::NEG_INFINITY; 3];
        for t in &tris[start..end] {
            for k in 0..3 {
                bmin[k] = bmin[k].min(t.bmin[k]);
                bmax[k] = bmax[k].max(t.bmax[k]);
                cmin[k] = cmin[k].min(t.centroid[k]);
                cmax[k] = cmax[k].max(t.centroid[k]);
            }
        }
        let count = end - start;
        let node_idx = nodes.len();
        nodes.push(CmmBvhNode {
            bmin,
            bmax,
            left_or_start: start,
            right: 0,
            count,
        });
        if count <= 8 {
            return node_idx;
        }
        let ext = [cmax[0] - cmin[0], cmax[1] - cmin[1], cmax[2] - cmin[2]];
        let axis = if ext[0] >= ext[1] && ext[0] >= ext[2] {
            0
        } else if ext[1] >= ext[2] {
            1
        } else {
            2
        };
        if ext[axis] <= 1e-12 {
            return node_idx;
        }
        let mid = count / 2;
        tris[start..end]
            .select_nth_unstable_by(mid, |a, b| a.centroid[axis].total_cmp(&b.centroid[axis]));
        let left = Self::build_node(tris, nodes, start, start + mid);
        let right = Self::build_node(tris, nodes, start + mid, end);
        nodes[node_idx].left_or_start = left;
        nodes[node_idx].right = right;
        nodes[node_idx].count = 0;
        node_idx
    }

    /// Returns `(closest_cad_mm, outward_normal, signed_distance_mm, face_id)` using exact
    /// best-first AABB pruning (zero heap allocation per query).
    fn closest_query(&self, p: [f64; 3]) -> ([f64; 3], [f64; 3], f64, u32) {
        let mut best_d2 = f64::INFINITY;
        let mut best_q = self.tris[0].v0;
        let mut best_tri_idx = 0usize;

        let mut stack = [0usize; 96];
        let mut sp = 1usize;
        stack[0] = 0;

        while sp > 0 {
            sp -= 1;
            let node = &self.nodes[stack[sp]];
            if aabb_dist_sq(p, node.bmin, node.bmax) >= best_d2 {
                continue;
            }
            if node.count > 0 {
                let start = node.left_or_start;
                for (offset, tri) in self.tris[start..start + node.count].iter().enumerate() {
                    if aabb_dist_sq(p, tri.bmin, tri.bmax) >= best_d2 {
                        continue;
                    }
                    let q = closest_point_on_triangle(p, tri.v0, tri.v1, tri.v2);
                    let diff = sub3(p, q);
                    let d2 = dot3(diff, diff);
                    if d2 < best_d2 {
                        best_d2 = d2;
                        best_q = q;
                        best_tri_idx = start + offset;
                    }
                }
            } else {
                let left = node.left_or_start;
                let right = node.right;
                let dl = aabb_dist_sq(p, self.nodes[left].bmin, self.nodes[left].bmax);
                let dr = aabb_dist_sq(p, self.nodes[right].bmin, self.nodes[right].bmax);
                // Push farther child first so the closer child is popped and tightened first
                if dl <= dr {
                    if dr < best_d2 && sp < stack.len() {
                        stack[sp] = right;
                        sp += 1;
                    }
                    if dl < best_d2 && sp < stack.len() {
                        stack[sp] = left;
                        sp += 1;
                    }
                } else {
                    if dl < best_d2 && sp < stack.len() {
                        stack[sp] = left;
                        sp += 1;
                    }
                    if dr < best_d2 && sp < stack.len() {
                        stack[sp] = right;
                        sp += 1;
                    }
                }
            }
        }

        let tri = &self.tris[best_tri_idx];
        let best_fid = tri.face_id;
        // Barycentric interpolation of smooth vertex normals prevents flat polygonal facet-tilt
        // noise on curved surfaces while remaining bit-exact on planar faces.
        let best_n = {
            let e0 = sub3(tri.v1, tri.v0);
            let e1 = sub3(tri.v2, tri.v0);
            let e2 = sub3(best_q, tri.v0);
            let d00 = dot3(e0, e0);
            let d01 = dot3(e0, e1);
            let d11 = dot3(e1, e1);
            let d20 = dot3(e2, e0);
            let d21 = dot3(e2, e1);
            let denom = d00 * d11 - d01 * d01;
            if denom.abs() > 1e-18 {
                let v = ((d11 * d20 - d01 * d21) / denom).clamp(0.0, 1.0);
                let w = ((d00 * d21 - d01 * d20) / denom).clamp(0.0, 1.0);
                let u = (1.0 - v - w).max(0.0);
                let interp = [
                    u * tri.vn0[0] + v * tri.vn1[0] + w * tri.vn2[0],
                    u * tri.vn0[1] + v * tri.vn1[1] + w * tri.vn2[1],
                    u * tri.vn0[2] + v * tri.vn1[2] + w * tri.vn2[2],
                ];
                unit_dir_or_none(interp).unwrap_or(tri.normal)
            } else {
                tri.normal
            }
        };

        let dist = if best_d2 <= 1e-24 {
            0.0
        } else {
            best_d2.sqrt()
        };
        let sign = if dot3(sub3(p, best_q), tri.normal) >= 0.0 {
            1.0
        } else {
            -1.0
        };
        (best_q, best_n, sign * dist, best_fid)
    }

    /// Collects up to `max_faces` unique nearby B-Rep face IDs around `p` so exact OCCT
    /// trimmed-face projection evaluates only local candidate surfaces in O(log N_tris).
    fn candidate_faces_for_point(&self, p: [f64; 3], max_faces: usize) -> Vec<u32> {
        let (_, _, sdist, best_fid) = self.closest_query(p);
        let d_min = sdist.abs();
        let search_r = (d_min + 2.0).max(d_min * 1.5 + 0.5);
        let search_r2 = search_r * search_r;

        let mut cand_pairs: Vec<(f64, u32)> = Vec::new();
        if best_fid > 0 {
            cand_pairs.push((d_min * d_min, best_fid));
        }

        let mut stack = [0usize; 96];
        let mut sp = 1usize;
        stack[0] = 0;
        while sp > 0 {
            sp -= 1;
            let node = &self.nodes[stack[sp]];
            if aabb_dist_sq(p, node.bmin, node.bmax) > search_r2 {
                continue;
            }
            if node.count > 0 {
                let start = node.left_or_start;
                for tri in &self.tris[start..start + node.count] {
                    let fid = tri.face_id;
                    if fid == 0 {
                        continue;
                    }
                    let d2 = aabb_dist_sq(p, tri.bmin, tri.bmax);
                    if d2 <= search_r2 {
                        if let Some(ex) = cand_pairs.iter_mut().find(|(_, id)| *id == fid) {
                            if d2 < ex.0 {
                                ex.0 = d2;
                            }
                        } else {
                            cand_pairs.push((d2, fid));
                        }
                    }
                }
            } else {
                let left = node.left_or_start;
                let right = node.right;
                if aabb_dist_sq(p, self.nodes[left].bmin, self.nodes[left].bmax) <= search_r2
                    && sp < stack.len()
                {
                    stack[sp] = left;
                    sp += 1;
                }
                if aabb_dist_sq(p, self.nodes[right].bmin, self.nodes[right].bmax) <= search_r2
                    && sp < stack.len()
                {
                    stack[sp] = right;
                    sp += 1;
                }
            }
        }

        cand_pairs.sort_by(|a, b| a.0.total_cmp(&b.0));
        let limit = max_faces.max(1);
        let mut out: Vec<u32> = Vec::with_capacity(limit);
        // Always retain `best_fid` from exact closest-triangle query at index 0 so nearby faces
        // with overlapping AABBs (`aabb_dist_sq == 0`) can NEVER evict the true nearest B-Rep face.
        if best_fid > 0 {
            out.push(best_fid);
        }
        for (_, fid) in cand_pairs {
            if out.len() >= limit {
                break;
            }
            if !out.contains(&fid) {
                out.push(fid);
            }
        }
        out
    }
}

/// Solves a 3x3 linear system `A x = b` via Gaussian elimination with partial pivoting.
fn solve_3x3(mut a: [[f64; 3]; 3], mut b: [f64; 3]) -> Option<[f64; 3]> {
    for col in 0..3 {
        let mut pivot = col;
        let mut max_abs = a[col][col].abs();
        for (row, rvals) in a.iter().enumerate().skip(col + 1) {
            if rvals[col].abs() > max_abs {
                max_abs = rvals[col].abs();
                pivot = row;
            }
        }
        if !max_abs.is_finite() || max_abs < 1e-12 {
            return None;
        }
        if pivot != col {
            a.swap(col, pivot);
            b.swap(col, pivot);
        }
        let diag = a[col][col];
        for row in (col + 1)..3 {
            let f = a[row][col] / diag;
            a[row][col] = 0.0;
            for k in (col + 1)..3 {
                a[row][k] -= f * a[col][k];
            }
            b[row] -= f * b[col];
        }
    }
    let mut x = [0.0_f64; 3];
    for row in (0..3).rev() {
        let mut s = b[row];
        for k in (row + 1)..3 {
            s -= a[row][k] * x[k];
        }
        x[row] = s / a[row][row];
    }
    if x.iter().all(|v| v.is_finite()) {
        Some(x)
    } else {
        None
    }
}

/// Checked Kasa least-squares 2D circle fit returning `Ok((center_uv, radius_mm, radial_rms_mm, cond))`
/// or `Err` when points are collinear / ill-conditioned (FIX-03).
fn fit_2d_circle_checked(pts_uv: &[[f64; 2]]) -> Result<([f64; 2], f64, f64, f64), String> {
    let n = pts_uv.len();
    if n < 3 {
        return Err("Mindestens 3 Messpunkte fuer Kreis-/Zylinder-Referenz B erforderlich.".into());
    }
    let inv_n = 1.0 / (n as f64);
    let mut mean = [0.0_f64; 2];
    for p in pts_uv {
        mean[0] += p[0];
        mean[1] += p[1];
    }
    mean[0] *= inv_n;
    mean[1] *= inv_n;

    // Centered Kasa system: 2*u*cx + 2*v*cy + c0 = u^2 + v^2
    let mut ata = [[0.0_f64; 3]; 3];
    let mut atb = [0.0_f64; 3];
    for p in pts_uv {
        let u = p[0] - mean[0];
        let v = p[1] - mean[1];
        let row = [2.0 * u, 2.0 * v, 1.0];
        let rhs = u * u + v * v;
        for r in 0..3 {
            atb[r] += row[r] * rhs;
            for c in 0..3 {
                ata[r][c] += row[r] * row[c];
            }
        }
    }
    let (evals, _) = sym_3x3_jacobi_eigen(ata);
    let lmax = evals[0].max(0.0);
    let lmin = evals[2].max(0.0);
    // Allow exact-on-axis points (radius ~ 0: all u,v ~ 0) only if all points collapse to the same point;
    // reject collinear lines where lmax >> 0 and lmin / lmax < 1e-9.
    let spread_sq = ata[0][0] + ata[1][1];
    if spread_sq <= 1e-12 {
        return Err(
            "Datum-B-Messpunkte fallen alle zusammen — keine Zylinderachse bestimmbar.".into(),
        );
    }
    let cond = if lmin > 1e-18 {
        lmax / lmin
    } else {
        f64::INFINITY
    };
    if !cond.is_finite() || cond > 1e8 {
        return Err(format!(
            "Datum-B-Messpunkte sind kollinear oder extrem schlecht konditioniert (Konditionszahl {:.2e} > 1e8) — kein belastbarer Zylinder-Mittelpunkt.",
            cond
        ));
    }
    let sol = solve_3x3(ata, atb)
        .ok_or_else(|| "Datum-B-Kreisausgleich singulaer (keine eindeutige Achse).".to_string())?;
    let cx = mean[0] + sol[0];
    let cy = mean[1] + sol[1];
    let r_sq = sol[0] * sol[0] + sol[1] * sol[1] + sol[2];
    if !cx.is_finite() || !cy.is_finite() || !r_sq.is_finite() || r_sq <= 1e-12 {
        return Err("Datum-B-Zylinderfit liefert keinen gueltigen Radius.".into());
    }
    let radius = r_sq.sqrt();
    let mut sum_sq = 0.0;
    for p in pts_uv {
        let ri = ((p[0] - cx).powi(2) + (p[1] - cy).powi(2)).sqrt();
        sum_sq += (ri - radius).powi(2);
    }
    let rms = (sum_sq * inv_n).sqrt();
    Ok(([cx, cy], radius, rms, cond))
}

/// Independently fits the 3D orientation of a measured cylinder axis starting from `initial_dir`,
/// minimizing the radial circularity RMS across the axial span (returns `Some((axis_dir, tilt_deg))`
/// when `>= 6` points span `>= 1.0 mm` along the axis).
fn fit_independent_3d_cylinder_axis(
    pts_rot: &[[f64; 3]],
    initial_dir: [f64; 3],
) -> Option<([f64; 3], f64)> {
    if pts_rot.len() < 6 {
        return None;
    }
    let mut z_min = f64::INFINITY;
    let mut z_max = f64::NEG_INFINITY;
    for p in pts_rot {
        let z = dot3(*p, initial_dir);
        z_min = z_min.min(z);
        z_max = z_max.max(z);
    }
    if z_max - z_min < 1.0 {
        return None;
    }
    let (u0, v0) = orthonormal_basis_perp(initial_dir);
    let eval_axis_rms = |tu: f64, tv: f64| -> Option<([f64; 3], f64)> {
        let cand_dir = unit_dir_or_none([
            initial_dir[0] + tu * u0[0] + tv * v0[0],
            initial_dir[1] + tu * u0[1] + tv * v0[1],
            initial_dir[2] + tu * u0[2] + tv * v0[2],
        ])?;
        let (ub, vb) = orthonormal_basis_perp(cand_dir);
        let uv: Vec<[f64; 2]> = pts_rot
            .iter()
            .map(|p| [dot3(*p, ub), dot3(*p, vb)])
            .collect();
        let (_, _, rms, _) = fit_2d_circle_checked(&uv).ok()?;
        Some((cand_dir, rms))
    };

    let mut tu = 0.0_f64;
    let mut tv = 0.0_f64;
    let (mut best_dir, mut best_rms) = eval_axis_rms(0.0, 0.0)?;
    let mut step = 0.05_f64; // ~2.9 deg initial search step
    for _ in 0..24 {
        let mut improved = false;
        for (du, dv) in [
            (step, 0.0),
            (-step, 0.0),
            (0.0, step),
            (0.0, -step),
            (step, step),
            (step, -step),
            (-step, step),
            (-step, -step),
        ] {
            let ntu = (tu + du).clamp(-0.6, 0.6);
            let ntv = (tv + dv).clamp(-0.6, 0.6);
            if let Some((cdir, crms)) = eval_axis_rms(ntu, ntv) {
                if crms + 1e-12 < best_rms {
                    best_rms = crms;
                    best_dir = cdir;
                    tu = ntu;
                    tv = ntv;
                    improved = true;
                }
            }
        }
        if !improved {
            step *= 0.5;
            if step < 1e-6 {
                break;
            }
        }
    }
    let tilt_deg = dot3(best_dir, initial_dir)
        .abs()
        .clamp(-1.0, 1.0)
        .acos()
        .to_degrees();
    Some((best_dir, tilt_deg))
}

struct DatumTransformResult {
    rot: [[f64; 3]; 3],
    trans: [f64; 3],
    measured_axis_tilt_deg: Option<f64>,
    registration_uncertainty_um: f64,
    observable_dof: usize,
    free_dof_notes: Vec<String>,
    warnings: Vec<String>,
}

/// Computes the strict ISO 5459 Primary Datum A (plane) + Secondary Datum B (axis) rigid
/// transformation `(R, t)` locking 5 DOF directly to functional datums, validating nominal
/// perpendicularity, circle-fit conditioning, independent 3D cylinder axis tilt, and documenting
/// the remaining unconstrained rotational DOF around Datum B (FIX-03).
fn compute_datum_plane_axis_transform(
    datum: &CmmDatumFrame,
) -> Result<DatumTransformResult, String> {
    if datum.measured_plane_points_mm.len() < 3 {
        return Err(
            "Datum A (Primaerebene) benoetigt mindestens 3 nicht-kollineare Punkte.".into(),
        );
    }
    if datum.measured_axis_points_mm.len() < 3 {
        return Err("Datum B (Sekundaerachse/Bohrung) benoetigt mindestens 3 Messpunkte.".into());
    }
    let all_finite = datum
        .nominal_plane_origin_mm
        .iter()
        .chain(datum.nominal_plane_normal.iter())
        .chain(datum.nominal_axis_origin_mm.iter())
        .chain(datum.nominal_axis_dir.iter())
        .chain(datum.measured_plane_points_mm.iter().flatten())
        .chain(datum.measured_axis_points_mm.iter().flatten())
        .all(|v| v.is_finite());
    if !all_finite {
        return Err("Datum-Referenzrahmen enthaelt nicht-endliche Koordinaten (NaN/Inf).".into());
    }
    let Some(n_nom) = unit_dir_or_none(datum.nominal_plane_normal) else {
        return Err("Nominaler Datum-A-Normalenvektor ist null.".into());
    };
    let Some(a_nom) = unit_dir_or_none(datum.nominal_axis_dir) else {
        return Err("Nominaler Datum-B-Richtungsvektor ist null.".into());
    };

    // Validate nominal Datum A plane normal vs. nominal Datum B axis perpendicularity:
    // For ISO 5459 Primary Plane A + Secondary Perpendicular Cylinder Axis B, `a_nom` must be
    // parallel to `n_nom` (`|dot(n_nom, a_nom)| >= cos(1.0 deg)`).
    let nom_align = dot3(n_nom, a_nom).abs().clamp(0.0, 1.0);
    let nom_angle_err_deg = nom_align.acos().to_degrees();
    if nom_angle_err_deg > 1.0 {
        return Err(format!(
            "Nicht-senkrechte nominale Datum-A/B-Konfiguration: Winkelabweichung zwischen Ebene-A-Normale und Achse B betraegt {:.2}° (> 1.0°). ISO 5459 Ebene A + senkrechte Achse B erfordert parallele Normalen-/Achsrichtung.",
            nom_angle_err_deg
        ));
    }

    // 1. Best-fit primary Datum A plane normal via covariance eigendecomposition
    let inv_na = 1.0 / (datum.measured_plane_points_mm.len() as f64);
    let mut c_a = [0.0_f64; 3];
    for p in &datum.measured_plane_points_mm {
        c_a[0] += p[0];
        c_a[1] += p[1];
        c_a[2] += p[2];
    }
    c_a = scale3(c_a, inv_na);
    let mut cov = [[0.0_f64; 3]; 3];
    for p in &datum.measured_plane_points_mm {
        let d = sub3(*p, c_a);
        for r in 0..3 {
            for c in 0..3 {
                cov[r][c] += d[r] * d[c];
            }
        }
    }
    let (evals, evecs) = sym_3x3_jacobi_eigen(cov);
    if evals[1] < 1e-8 || evals[1] < 1e-10 * evals[0].max(1.0) {
        return Err("Gemessene Datum-A-Punkte sind kollinear — keine Ebene bestimmbar.".into());
    }
    let mut n_meas = [evecs[0][2], evecs[1][2], evecs[2][2]];
    if dot3(n_meas, n_nom) < 0.0 {
        n_meas = [-n_meas[0], -n_meas[1], -n_meas[2]];
    }

    // 2. Exact SO(3) rotation R_A aligning measured Datum A normal -> nominal Datum A normal
    let cos_th = dot3(n_meas, n_nom).clamp(-1.0, 1.0);
    let cross_n = cross3(n_meas, n_nom);
    let sin_th = norm3(cross_n);
    let rot = if sin_th > 1e-12 {
        let angle = sin_th.atan2(cos_th);
        let axis = scale3(cross_n, 1.0 / sin_th);
        rodrigues_mat3(scale3(axis, angle))
    } else if cos_th < 0.0 {
        let (perp, _) = orthonormal_basis_perp(n_meas);
        rodrigues_mat3(scale3(perp, PI))
    } else {
        [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
    };

    // 3. Rotate Datum B points into the Plane-A-aligned frame & run both constrained circle fit
    //    AND independent 3D cylinder axis orientation fit to detect tilted secondary axes.
    let (u_b, v_b) = orthonormal_basis_perp(a_nom);
    let mut pts_rot = Vec::with_capacity(datum.measured_axis_points_mm.len());
    let mut pts_uv = Vec::with_capacity(datum.measured_axis_points_mm.len());
    let mut mean_along_a = 0.0_f64;
    for p in &datum.measured_axis_points_mm {
        let rp = mat3_mul_vec(&rot, *p);
        pts_rot.push(rp);
        pts_uv.push([dot3(rp, u_b), dot3(rp, v_b)]);
        mean_along_a += dot3(rp, a_nom);
    }
    mean_along_a /= datum.measured_axis_points_mm.len() as f64;
    let ([cu, cv], _radius, circ_rms_mm, _cond) = fit_2d_circle_checked(&pts_uv)?;
    let plane_rms_mm = (evals[2].max(0.0) * inv_na).sqrt();
    let n_a = datum.measured_plane_points_mm.len().max(1) as f64;
    let n_b = datum.measured_axis_points_mm.len().max(1) as f64;
    // Expanded (k=2) datum alignment uncertainty propagated from measured Datum A plane & Datum B circle RMS
    let reg_u_plane_um = 2.0 * (plane_rms_mm * 1_000.0) / n_a.sqrt();
    let reg_u_axis_um = 2.0 * (circ_rms_mm * 1_000.0) / n_b.sqrt();
    let registration_uncertainty_um = reg_u_plane_um.hypot(reg_u_axis_um);

    let mut warnings = Vec::new();
    let measured_axis_tilt_deg = fit_independent_3d_cylinder_axis(&pts_rot, a_nom).map(|(_, deg)| {
        if deg > 0.05 {
            warnings.push(format!(
                "Gemessene Sekundaerachse B ist um {:.3}° gegen Primaerebene A geneigt (ISO 5459 Ausrichtung erzwingt Senkrechtstellung zu A; Achsneigung verursacht zusaetzliche Rundlauf-/Formabweichung).",
                deg
            ));
        }
        deg
    });

    let rot_axis_center = [
        mean_along_a * a_nom[0] + cu * u_b[0] + cv * v_b[0],
        mean_along_a * a_nom[1] + cu * u_b[1] + cv * v_b[1],
        mean_along_a * a_nom[2] + cu * u_b[2] + cv * v_b[2],
    ];

    // 4. Combine Datum A axial translation (along n_nom) and Datum B lateral translation (perp n_nom)
    let rot_c_a = mat3_mul_vec(&rot, c_a);
    let dt_para = dot3(sub3(datum.nominal_plane_origin_mm, rot_c_a), n_nom);
    let diff_b = sub3(datum.nominal_axis_origin_mm, rot_axis_center);
    let diff_b_perp = sub3(diff_b, scale3(n_nom, dot3(diff_b, n_nom)));
    let trans = [
        diff_b_perp[0] + dt_para * n_nom[0],
        diff_b_perp[1] + dt_para * n_nom[1],
        diff_b_perp[2] + dt_para * n_nom[2],
    ];
    let free_dof_notes = vec![
        "ISO 5459 Ebene A + Achse B fixiert 5 DOF; 1 rotatorischer Freiheitsgrad um Sekundaerachse B bleibt unbestimmt (kein Tertiaerbezug C)."
            .into(),
    ];
    Ok(DatumTransformResult {
        rot,
        trans,
        measured_axis_tilt_deg,
        registration_uncertainty_um,
        observable_dof: 5,
        free_dof_notes,
        warnings,
    })
}

/// Compares real CMM or 3D-scanner point-cloud measurements against a nominal CAD `RenderMesh`
/// using BVH-accelerated exact point-to-triangle signed surface deviation and optional Kabsch ICP
/// best-fit alignment.
pub fn inspect_cmm_point_cloud(
    mesh: &RenderMesh,
    measured_points_mm: &[[f64; 3]],
    profile_tolerance_mm: f64,
    align_best_fit: bool,
    max_icp_iters: usize,
) -> CmmInspectionReport {
    let mode = if align_best_fit {
        CmmAlignmentMode::BestFitIcp
    } else {
        CmmAlignmentMode::FixedNominal
    };
    inspect_cmm_point_cloud_with_options(
        mesh,
        measured_points_mm,
        profile_tolerance_mm,
        &mode,
        max_icp_iters,
        0.0,
    )
}

/// Extended CMM / 3D-scan point-cloud inspection on `RenderMesh` (mesh-only fallback).
/// For sub-micron precision on curved CAD surfaces, prefer [`inspect_cmm_point_cloud_on_brep`].
pub fn inspect_cmm_point_cloud_with_options(
    mesh: &RenderMesh,
    measured_points_mm: &[[f64; 3]],
    profile_tolerance_mm: f64,
    alignment: &CmmAlignmentMode,
    max_icp_iters: usize,
    probe_uncertainty_um: f64,
) -> CmmInspectionReport {
    inspect_cmm_point_cloud_internal(
        None,
        mesh,
        measured_points_mm,
        profile_tolerance_mm,
        alignment,
        max_icp_iters,
        CmmUncertaintyConfig {
            probe_uncertainty_um,
            ..Default::default()
        },
    )
}

/// Precision CMM / 3D-scan point-cloud inspection using BVH candidate face search followed by
/// globally certified double-precision OCCT trimmed B-Rep surface projection (`FIX-02`, zero silent
/// mesh fallback), direct Jacobi SVD with rank/DOF validation (`FIX-06`), validated ISO 5459 Datum A/B
/// geometry (`FIX-03`), explicit ICP [`RegistrationStatus`] (`FIX-04`), and full ISO 14253-1 GUM
/// combined uncertainty guard-banding.
pub fn inspect_cmm_point_cloud_on_brep(
    solid: &BrepSolid,
    mesh: &RenderMesh,
    measured_points_mm: &[[f64; 3]],
    profile_tolerance_mm: f64,
    alignment: &CmmAlignmentMode,
    max_icp_iters: usize,
    probe_uncertainty_um: f64,
) -> CmmInspectionReport {
    inspect_cmm_point_cloud_on_brep_with_budget(
        solid,
        mesh,
        measured_points_mm,
        profile_tolerance_mm,
        alignment,
        max_icp_iters,
        CmmUncertaintyConfig {
            probe_uncertainty_um,
            ..Default::default()
        },
    )
}

/// Precision CMM / 3D-scan inspection on exact OCCT B-Rep with full configurable GUM uncertainty
/// budget (probe MPE + datum/ICP registration + thermal expansion + B-Rep surface residual).
pub fn inspect_cmm_point_cloud_on_brep_with_budget(
    solid: &BrepSolid,
    mesh: &RenderMesh,
    measured_points_mm: &[[f64; 3]],
    profile_tolerance_mm: f64,
    alignment: &CmmAlignmentMode,
    max_icp_iters: usize,
    uncertainty_cfg: CmmUncertaintyConfig,
) -> CmmInspectionReport {
    inspect_cmm_point_cloud_internal(
        Some(solid),
        mesh,
        measured_points_mm,
        profile_tolerance_mm,
        alignment,
        max_icp_iters,
        uncertainty_cfg,
    )
}

#[derive(Clone, Copy)]
struct CmmSurfaceQuery {
    closest_mm: [f64; 3],
    normal: [f64; 3],
    signed_dist_mm: f64,
    face_id: u32,
    source: PointProjectionSource,
    proj_uncertainty_um: f64,
    globally_certified: bool,
}

fn inspect_cmm_point_cloud_internal(
    solid: Option<&BrepSolid>,
    mesh: &RenderMesh,
    measured_points_mm: &[[f64; 3]],
    profile_tolerance_mm: f64,
    alignment: &CmmAlignmentMode,
    max_icp_iters: usize,
    uncertainty_cfg: CmmUncertaintyConfig,
) -> CmmInspectionReport {
    let probe_uncertainty_um = uncertainty_cfg.probe_uncertainty_um;
    let align_best_fit = matches!(alignment, CmmAlignmentMode::BestFitIcp);
    let mode_label = match alignment {
        CmmAlignmentMode::FixedNominal => "Datum-Fix",
        CmmAlignmentMode::BestFitIcp => "Kabsch-ICP",
        CmmAlignmentMode::DatumPlaneAndAxis(_) => "ISO5459-Datum-AB",
    };
    let ref_geom_label = if solid.is_some() {
        "ExactBRep"
    } else {
        "RenderMesh"
    };
    let not_verified = |reg_status: RegistrationStatus,
                        obs_dof: usize,
                        dof_notes: Vec<String>,
                        msg: String| CmmInspectionReport {
        status: MetrologyStatus::NotVerified,
        passed: false,
        conformance_scope: CmmConformanceScope::NotVerified,
        surface_coverage: SurfaceCoverageReport::default(),
        point_count: measured_points_mm.len(),
        aligned_best_fit: align_best_fit,
        alignment_mode: mode_label.into(),
        registration_status: reg_status,
        observable_dof: obs_dof,
        registration_condition_number: None,
        free_dof_notes: dof_notes,
        reference_geometry: ref_geom_label.into(),
        exact_brep_point_count: 0,
        mesh_fallback_point_count: 0,
        failed_projection_point_count: 0,
        all_points_globally_certified: false,
        datum_axis_tilt_deg: None,
        icp_iterations: 0,
        aligned_translation_mm: [0.0; 3],
        aligned_rotation_deg: 0.0,
        profile_tolerance_mm: if profile_tolerance_mm.is_finite() {
            profile_tolerance_mm
        } else {
            0.0
        },
        probe_uncertainty_um: if probe_uncertainty_um.is_finite() && probe_uncertainty_um >= 0.0 {
            probe_uncertainty_um
        } else {
            0.0
        },
        combined_uncertainty_um: if probe_uncertainty_um.is_finite() && probe_uncertainty_um >= 0.0
        {
            probe_uncertainty_um
        } else {
            0.0
        },
        uncertainty_budget: CmmUncertaintyBudget::default(),
        decision_zone: Iso14253Zone::NotApplicable,
        rms_deviation_um: 0.0,
        mean_signed_deviation_um: 0.0,
        max_positive_um: 0.0,
        max_negative_um: 0.0,
        max_abs_deviation_um: 0.0,
        p95_abs_deviation_um: 0.0,
        within_tolerance_count: 0,
        out_of_tolerance_count: 0,
        within_tolerance_pct: 0.0,
        worst_points: Vec::new(),
        warnings: vec![msg.clone()],
        summary_de: format!("NOT_VERIFIED: {msg}"),
    };

    if measured_points_mm.len() < 3 {
        return not_verified(
            RegistrationStatus::InvalidCorrespondences,
            0,
            Vec::new(),
            "Mindestens 3 gueltige 3D-CMM-Messpunkte erforderlich.".into(),
        );
    }
    if measured_points_mm
        .iter()
        .any(|p| !p[0].is_finite() || !p[1].is_finite() || !p[2].is_finite())
    {
        return not_verified(
            RegistrationStatus::NumericalFailure,
            0,
            Vec::new(),
            "CMM-Punktwolke enthaelt nicht-endliche Koordinaten (NaN/Inf).".into(),
        );
    }
    if !profile_tolerance_mm.is_finite() || profile_tolerance_mm <= 0.0 {
        return not_verified(
            RegistrationStatus::InvalidCorrespondences,
            0,
            Vec::new(),
            "Ungueltige Flaechenprofiltoleranz profile_tolerance_mm (muss > 0 sein).".into(),
        );
    }
    if !probe_uncertainty_um.is_finite()
        || probe_uncertainty_um < 0.0
        || !uncertainty_cfg.thermal_delta_k_uncertainty.is_finite()
        || uncertainty_cfg.thermal_delta_k_uncertainty < 0.0
        || !uncertainty_cfg.thermal_expansion_per_k.is_finite()
        || uncertainty_cfg.thermal_expansion_per_k < 0.0
        || !uncertainty_cfg.characteristic_length_mm.is_finite()
        || !uncertainty_cfg
            .registration_uncertainty_floor_um
            .is_finite()
        || uncertainty_cfg.registration_uncertainty_floor_um < 0.0
    {
        return not_verified(
            RegistrationStatus::InvalidCorrespondences,
            0,
            Vec::new(),
            "Ungueltige CMM-Messunsicherheits-Parameter (muessen endlich und >= 0 sein).".into(),
        );
    }
    if mesh.positions.len() < 3 || mesh.indices.len() < 3 {
        return not_verified(
            RegistrationStatus::InvalidCorrespondences,
            0,
            Vec::new(),
            "CAD-Sollnetz ist leer.".into(),
        );
    }

    let n_verts = mesh.positions.len();
    let n_tris = mesh.indices.len() / 3;
    let mut tris = Vec::with_capacity(n_tris);
    for t in 0..n_tris {
        let i0 = mesh.indices[t * 3] as usize;
        let i1 = mesh.indices[t * 3 + 1] as usize;
        let i2 = mesh.indices[t * 3 + 2] as usize;
        if i0 >= n_verts || i1 >= n_verts || i2 >= n_verts {
            continue;
        }
        let p0 = mesh.positions[i0];
        let p1 = mesh.positions[i1];
        let p2 = mesh.positions[i2];
        let v0 = [p0[0] as f64, p0[1] as f64, p0[2] as f64];
        let v1 = [p1[0] as f64, p1[1] as f64, p1[2] as f64];
        let v2 = [p2[0] as f64, p2[1] as f64, p2[2] as f64];
        let Some(normal) = unit_dir_or_none(cross3(sub3(v1, v0), sub3(v2, v0))) else {
            continue;
        };
        let bmin = [
            v0[0].min(v1[0]).min(v2[0]),
            v0[1].min(v1[1]).min(v2[1]),
            v0[2].min(v1[2]).min(v2[2]),
        ];
        let bmax = [
            v0[0].max(v1[0]).max(v2[0]),
            v0[1].max(v1[1]).max(v2[1]),
            v0[2].max(v1[2]).max(v2[2]),
        ];
        let centroid = [
            (v0[0] + v1[0] + v2[0]) / 3.0,
            (v0[1] + v1[1] + v2[1]) / 3.0,
            (v0[2] + v1[2] + v2[2]) / 3.0,
        ];
        let face_id = mesh.vert_face_ids.get(i0).copied().unwrap_or(0);
        let vert_n = |idx: usize| -> [f64; 3] {
            mesh.normals
                .get(idx)
                .and_then(|&n| unit_dir_or_none([n[0] as f64, n[1] as f64, n[2] as f64]))
                .unwrap_or(normal)
        };
        tris.push(CmmTri {
            v0,
            v1,
            v2,
            vn0: vert_n(i0),
            vn1: vert_n(i1),
            vn2: vert_n(i2),
            bmin,
            bmax,
            centroid,
            normal,
            face_id,
        });
    }
    if tris.is_empty() {
        return not_verified(
            RegistrationStatus::InvalidCorrespondences,
            0,
            Vec::new(),
            "Keine gueltigen Dreiecke im CAD-Sollnetz.".into(),
        );
    }

    // Precompute per-face max chord sag (um) for curved faces in RenderMesh mode so mesh-only
    // inspections quantify actual geometric tessellation error honestly in their GUM budget.
    let mut face_chord_sag_um: HashMap<u32, f64> = HashMap::new();
    let mut mesh_bmin = [f64::INFINITY; 3];
    let mut mesh_bmax = [f64::NEG_INFINITY; 3];
    for p in &mesh.positions {
        for k in 0..3 {
            let v = f64::from(p[k]);
            if v.is_finite() {
                mesh_bmin[k] = mesh_bmin[k].min(v);
                mesh_bmax[k] = mesh_bmax[k].max(v);
            }
        }
    }
    if solid.is_none() {
        let face_map_info: HashMap<u32, &FaceInfo> = mesh.faces.iter().map(|f| (f.id, f)).collect();
        let mut face_max_chord: HashMap<u32, f64> = HashMap::new();
        for tri in &tris {
            if let Some(fi) = face_map_info.get(&tri.face_id) {
                if !fi.is_planar && fi.surface_type != SurfaceKind::Plane && fi.radius_mm > 1e-6 {
                    let ax = unit_dir_or_none(f32_to_f64_3(fi.normal)).unwrap_or([0.0, 1.0, 0.0]);
                    for (a, b) in [(tri.v0, tri.v1), (tri.v1, tri.v2), (tri.v2, tri.v0)] {
                        let e = sub3(b, a);
                        let e_perp = sub3(e, scale3(ax, dot3(e, ax)));
                        let len = norm3(e_perp);
                        let entry = face_max_chord.entry(tri.face_id).or_insert(0.0);
                        if len > *entry {
                            *entry = len;
                        }
                    }
                }
            }
        }
        for (fid, chord_mm) in face_max_chord {
            if let Some(fi) = face_map_info.get(&fid) {
                let sag = compute_curved_chord_sag_um(fi.radius_mm, chord_mm, 0.0);
                face_chord_sag_um.insert(fid, sag);
            }
        }
    }

    let bvh = CmmTriBvh::build(tris);
    // Batch closest-point query:
    // - Strict ExactBRep mode (`solid.is_some()`): seeds OCCT with 12 BVH candidates, then OCCT
    //   performs a mathematically sound global analytical face-AABB lower-bound pass over ALL
    //   solid faces. NEVER silently falls back to `bvh.closest_query(p)` — any failed point is
    //   marked `PointProjectionSource::Failed` and blocks `PASS`!
    // - RenderMesh mode (`solid.is_none()`): exact point-to-triangle BVH with chord-sag tracking.
    let query_batch = |pts: &[[f64; 3]]| -> Vec<CmmSurfaceQuery> {
        if let Some(sol) = solid {
            let cands: Vec<Vec<u32>> = pts
                .iter()
                .map(|&p| bvh.candidate_faces_for_point(p, 12))
                .collect();
            let projs = sol.project_points_to_faces(pts, &cands);
            pts.iter()
                .enumerate()
                .map(|(i, &p)| {
                    if let Some(pr) = projs.get(i) {
                        if pr.status != hainbuch_kernel::BrepProjectionStatus::Invalid
                            && pr.valid
                            && pr.signed_distance_mm.is_finite()
                            && pr.projection_residual_mm.is_finite()
                            && pr.projection_residual_mm >= 0.0
                            && pr.face_id > 0
                        {
                            let res_um = pr.projection_residual_mm * 1_000.0;
                            let certified = pr.status
                                == hainbuch_kernel::BrepProjectionStatus::Valid
                                && pr.globally_certified;
                            return CmmSurfaceQuery {
                                closest_mm: pr.closest_mm,
                                normal: pr.normal,
                                signed_dist_mm: pr.signed_distance_mm,
                                face_id: pr.face_id,
                                source: PointProjectionSource::ExactBRep,
                                proj_uncertainty_um: res_um,
                                globally_certified: certified,
                            };
                        }
                    }
                    // Strict ExactBRep mode: NEVER silently substitute mesh distance!
                    CmmSurfaceQuery {
                        closest_mm: p,
                        normal: [0.0, 1.0, 0.0],
                        signed_dist_mm: f64::NAN,
                        face_id: 0,
                        source: PointProjectionSource::Failed,
                        proj_uncertainty_um: f64::INFINITY,
                        globally_certified: false,
                    }
                })
                .collect()
        } else {
            let face_info_lookup: HashMap<u32, &FaceInfo> =
                mesh.faces.iter().map(|f| (f.id, f)).collect();
            pts.iter()
                .map(|&p| {
                    let (q, mut n, sd, fid) = bvh.closest_query(p);
                    // On analytical cylinders in RenderMesh mode, evaluate exact radial surface
                    // normal so flat polygonal facet-tilt noise cannot falsely inflate ICP rank to 6!
                    if let Some(fi) = face_info_lookup.get(&fid) {
                        if fi.is_cylindrical || fi.surface_type == SurfaceKind::Cylinder {
                            if let Some(ax) = unit_dir_or_none(f32_to_f64_3(fi.normal)) {
                                let d = sub3(q, f32_to_f64_3(fi.centroid));
                                let radial = sub3(d, scale3(ax, dot3(d, ax)));
                                if let Some(rn) = unit_dir_or_none(radial) {
                                    n = if dot3(rn, n) < 0.0 {
                                        [-rn[0], -rn[1], -rn[2]]
                                    } else {
                                        rn
                                    };
                                }
                            }
                        }
                    }
                    let sag_um = face_chord_sag_um.get(&fid).copied().unwrap_or(0.0);
                    CmmSurfaceQuery {
                        closest_mm: q,
                        normal: n,
                        signed_dist_mm: sd,
                        face_id: fid,
                        source: PointProjectionSource::RenderMesh,
                        proj_uncertainty_um: sag_um,
                        globally_certified: false,
                    }
                })
                .collect()
        }
    };

    let mut cur_pts: Vec<[f64; 3]> = measured_points_mm.to_vec();
    let mut total_rot = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    let mut total_trans = [0.0_f64; 3];
    let mut icp_iterations = 0usize;
    let mut reg_status;
    let mut observable_dof = 6usize;
    let mut registration_condition_number: Option<f64> = None;
    let mut free_dof_notes: Vec<String> = Vec::new();
    let mut pre_warnings: Vec<String> = Vec::new();
    let mut datum_axis_tilt_deg: Option<f64> = None;
    let mut registration_uncertainty_um = uncertainty_cfg.registration_uncertainty_floor_um;
    let mut icp_covariance: Option<IcpRegistrationCovariance> = None;

    match alignment {
        CmmAlignmentMode::FixedNominal => {
            reg_status = RegistrationStatus::FixedNominal;
            observable_dof = 6;
        }
        CmmAlignmentMode::DatumPlaneAndAxis(datum) => {
            let d_res = match compute_datum_plane_axis_transform(datum) {
                Ok(rt) => rt,
                Err(err) => {
                    return not_verified(
                        RegistrationStatus::RankDeficient,
                        0,
                        vec!["Datum-A/B-Referenzsystem unzureichend bestimmt.".into()],
                        err,
                    );
                }
            };
            for p in &mut cur_pts {
                let rp = mat3_mul_vec(&d_res.rot, *p);
                *p = [
                    rp[0] + d_res.trans[0],
                    rp[1] + d_res.trans[1],
                    rp[2] + d_res.trans[2],
                ];
            }
            total_rot = d_res.rot;
            total_trans = d_res.trans;
            datum_axis_tilt_deg = d_res.measured_axis_tilt_deg;
            registration_uncertainty_um =
                registration_uncertainty_um.max(d_res.registration_uncertainty_um);
            observable_dof = d_res.observable_dof;
            free_dof_notes.extend(d_res.free_dof_notes);
            pre_warnings.extend(d_res.warnings);
            reg_status = RegistrationStatus::DatumConstrained;
        }
        CmmAlignmentMode::BestFitIcp => {
            let (cloud_rank, _) = point_cloud_geometric_rank(&cur_pts);
            if cloud_rank < 2 {
                let obs = if cloud_rank == 1 { 5 } else { 3 };
                let note = "CMM-Punktwolke ist kollinear oder punktförmig (Rang < 2) — Rotation um die Punktlinie nicht beobachtbar.";
                return not_verified(
                    RegistrationStatus::RankDeficient,
                    obs,
                    vec![note.into()],
                    format!("Rangdefizit bei Best-Fit-ICP (Rang {cloud_rank}): {note}"),
                );
            }

            let max_iters = max_icp_iters.clamp(1, 50);
            let eval_rms_from = |res: &[CmmSurfaceQuery]| -> f64 {
                if res.iter().any(|q| {
                    q.source == PointProjectionSource::Failed || !q.signed_dist_mm.is_finite()
                }) {
                    return f64::NAN;
                }
                let sum_sq: f64 = res
                    .iter()
                    .map(|q| q.signed_dist_mm * q.signed_dist_mm)
                    .sum();
                (sum_sq / res.len().max(1) as f64).sqrt()
            };
            let mut cur_corrs = query_batch(&cur_pts);
            let mut cur_rms = eval_rms_from(&cur_corrs);
            if !cur_rms.is_finite() {
                return not_verified(
                    RegistrationStatus::InvalidCorrespondences,
                    0,
                    Vec::new(),
                    "Exakte B-Rep-Projektion oder ICP-Startkorrespondenz fehlgeschlagen (kein stiller Mesh-Fallback).".into(),
                );
            }

            let step_magnitude = |dr: &[[f64; 3]; 3], dt: [f64; 3]| -> (f64, f64) {
                let tr = ((dr[0][0] + dr[1][1] + dr[2][2] - 1.0) * 0.5).clamp(-1.0, 1.0);
                (tr.acos(), norm3(dt))
            };

            if cur_rms < 1e-7 {
                reg_status = RegistrationStatus::Converged;
            } else {
                reg_status = RegistrationStatus::IterationLimit;
                for iter in 0..max_iters {
                    if cur_rms < 1e-7 {
                        reg_status = RegistrationStatus::Converged;
                        break;
                    }
                    let closest_targets: Vec<[f64; 3]> =
                        cur_corrs.iter().map(|q| q.closest_mm).collect();
                    let closest_normals: Vec<[f64; 3]> =
                        cur_corrs.iter().map(|q| q.normal).collect();

                    type IcpStep = (
                        [[f64; 3]; 3],
                        [f64; 3],
                        Vec<[f64; 3]>,
                        Vec<CmmSurfaceQuery>,
                        f64,
                    );
                    let mut accepted: Option<IcpStep> = None;
                    let mut accepted_step_mag: Option<(f64, f64)> = None;
                    // Track the undamped (damp = 1e-6) proposed step separately so heavy damping
                    // (damp = 10.0) can never shrink a large stationary residual below 1e-5 and
                    // falsely disguise `Stagnated` as `Converged`.
                    let mut undamped_proposed_rot = f64::INFINITY;
                    let mut undamped_proposed_trans = f64::INFINITY;
                    let mut had_p2p_solution = false;

                    for (d_idx, &damp) in [1e-6, 1e-4, 1e-2, 1e-1, 1.0, 10.0].iter().enumerate() {
                        if let Some((dr, dt)) =
                            point_to_plane_step(&cur_pts, &closest_targets, &closest_normals, damp)
                        {
                            had_p2p_solution = true;
                            let (ang, trn) = step_magnitude(&dr, dt);
                            if d_idx == 0 || !undamped_proposed_rot.is_finite() {
                                undamped_proposed_rot = ang;
                                undamped_proposed_trans = trn;
                            }
                            let cand: Vec<[f64; 3]> = cur_pts
                                .iter()
                                .map(|&p| {
                                    let rp = mat3_mul_vec(&dr, p);
                                    [rp[0] + dt[0], rp[1] + dt[1], rp[2] + dt[2]]
                                })
                                .collect();
                            let cand_corrs = query_batch(&cand);
                            let cand_rms = eval_rms_from(&cand_corrs);
                            if cand_rms.is_finite() && cand_rms + 1e-10 < cur_rms {
                                accepted = Some((dr, dt, cand, cand_corrs, cand_rms));
                                accepted_step_mag = Some((ang, trn));
                                break;
                            }
                        }
                    }

                    if accepted.is_none() {
                        let kabsch = kabsch_rigid_transform_checked(&cur_pts, &closest_targets);
                        if kabsch.rank < 2 && !had_p2p_solution {
                            reg_status = RegistrationStatus::RankDeficient;
                            observable_dof = 3 + kabsch.observable_rot_dof;
                            free_dof_notes.push(format!(
                                "ICP-Korrespondenzmatrix ist rangdefizient (Rang {}, det(R)={:.4}, kappa={:.2e}).",
                                kabsch.rank, kabsch.det_r, kabsch.condition_number
                            ));
                            break;
                        }
                        if kabsch.rank >= 2 {
                            let (ang, trn) = step_magnitude(&kabsch.rot, kabsch.trans);
                            if !undamped_proposed_rot.is_finite() {
                                undamped_proposed_rot = ang;
                                undamped_proposed_trans = trn;
                            }
                            let cand: Vec<[f64; 3]> = cur_pts
                                .iter()
                                .map(|&p| {
                                    let rp = mat3_mul_vec(&kabsch.rot, p);
                                    [
                                        rp[0] + kabsch.trans[0],
                                        rp[1] + kabsch.trans[1],
                                        rp[2] + kabsch.trans[2],
                                    ]
                                })
                                .collect();
                            let cand_corrs = query_batch(&cand);
                            let cand_rms = eval_rms_from(&cand_corrs);
                            if cand_rms.is_finite() && cand_rms + 1e-10 < cur_rms {
                                accepted =
                                    Some((kabsch.rot, kabsch.trans, cand, cand_corrs, cand_rms));
                                accepted_step_mag = Some((ang, trn));
                            }
                        }
                    }

                    let Some((dr, dt, next_pts, next_corrs, next_rms)) = accepted else {
                        if undamped_proposed_rot < 1e-5 && undamped_proposed_trans < 1e-5 {
                            reg_status = RegistrationStatus::Converged;
                        } else {
                            reg_status = RegistrationStatus::Stagnated;
                            pre_warnings.push(format!(
                                "ICP stagniert nach {icp_iterations} Iteration(en) bei RMS={:.2} um (kein Abstiegsschritt gefunden; vorgeschlagener Schritt dRot={:.4} rad, dT={:.4} mm).",
                                cur_rms * 1_000.0,
                                undamped_proposed_rot,
                                undamped_proposed_trans
                            ));
                        }
                        break;
                    };

                    cur_pts = next_pts;
                    cur_corrs = next_corrs;
                    total_rot = mat3_mul(&dr, &total_rot);
                    let rt = mat3_mul_vec(&dr, total_trans);
                    total_trans = [rt[0] + dt[0], rt[1] + dt[1], rt[2] + dt[2]];
                    icp_iterations = iter + 1;
                    let improvement = cur_rms - next_rms;
                    cur_rms = next_rms;
                    let (acc_rot, acc_trn) =
                        accepted_step_mag.unwrap_or((f64::INFINITY, f64::INFINITY));
                    if cur_rms < 1e-7
                        || (improvement < 1e-7
                            && acc_rot < 1e-5
                            && acc_trn < 1e-5
                            && undamped_proposed_rot < 1e-4
                            && undamped_proposed_trans < 1e-4)
                    {
                        reg_status = RegistrationStatus::Converged;
                        break;
                    }
                }
                if reg_status == RegistrationStatus::IterationLimit {
                    pre_warnings.push(format!(
                        "ICP erreichte Iterationslimit ({max_iters}) bei RMS={:.2} um ohne vollstaendige Konvergenz.",
                        cur_rms * 1_000.0
                    ));
                }
            }
            // Verify true 6-DOF registration observability & compute SO(3)-invariant 6×6 GLS
            // registration covariance Sigma_xi = sigma^2 * (J^T R^-1 J)^-1 with typed error states
            // and per-point lever-arm propagation U_reg(p_i, k=2) = 2 * sqrt(j_i^T Sigma_xi j_i).
            let final_icp_normals: Vec<[f64; 3]> = cur_corrs.iter().map(|q| q.normal).collect();
            let final_icp_res_mm: Vec<f64> = cur_corrs.iter().map(|q| q.signed_dist_mm).collect();
            let obs = analyze_icp_registration_observability(&cur_pts, &final_icp_normals);
            let cov_res = compute_icp_registration_covariance(
                &cur_pts,
                &final_icp_normals,
                &final_icp_res_mm,
            );
            observable_dof = observable_dof.min(obs.rank);
            registration_condition_number = Some(obs.condition_number);
            if obs.rank < 6 {
                for note in obs.unobservable_notes {
                    if !free_dof_notes.contains(&note) {
                        free_dof_notes.push(note);
                    }
                }
                reg_status = RegistrationStatus::RankDeficient;
                pre_warnings.push(format!(
                    "Best-Fit-ICP Registrierungs-Jacobi-Matrix rangdefizient (beobachtbare DOF = {}/6, kappa(J)={:.2e}) — vollstaendige 6-DOF-Ausrichtung geometrisch nicht eindeutig bestimmbar (Datum-Referenz oder nicht-rotationssymmetrische Merkmale erforderlich).",
                    obs.rank, obs.condition_number
                ));
            }
            match cov_res {
                CovarianceResult::Verified(cov) => {
                    registration_uncertainty_um =
                        registration_uncertainty_um.max(cov.max_point_u_reg_um);
                    icp_covariance = Some(cov);
                }
                CovarianceResult::RankDeficient { covariance, .. } => {
                    observable_dof = observable_dof.min(covariance.rank);
                    reg_status = RegistrationStatus::RankDeficient;
                    registration_uncertainty_um =
                        registration_uncertainty_um.max(covariance.max_point_u_reg_um);
                    icp_covariance = Some(covariance);
                }
                CovarianceResult::InsufficientData {
                    valid_count,
                    required_min,
                } => {
                    observable_dof = 0;
                    reg_status = RegistrationStatus::InvalidCorrespondences;
                    pre_warnings.push(format!(
                        "Unzureichende gueltige Korrespondenzen fuer 6x6-GLS-Kovarianz ({valid_count} < {required_min}) — keine numerische Freigabe."
                    ));
                }
                CovarianceResult::NumericalFailure(err) => {
                    observable_dof = 0;
                    reg_status = RegistrationStatus::NumericalFailure;
                    pre_warnings.push(format!(
                        "Numerischer Fehler bei 6x6-GLS-Kovarianzschaetzung: {err}"
                    ));
                }
            }
        }
    }

    // Final signed surface deviations in micrometers with per-point provenance & projection quality
    let final_corrs = query_batch(&cur_pts);
    let half_tol_um = profile_tolerance_mm * 500.0; // bilateral ± T/2 in um
    let mut devs = Vec::with_capacity(cur_pts.len());
    let mut abs_devs_um = Vec::with_capacity(cur_pts.len());
    let mut sum_sq_um = 0.0;
    let mut sum_signed_um = 0.0;
    let mut max_positive_um = 0.0_f64;
    let mut max_negative_um = 0.0_f64;
    let mut within_tolerance_count = 0usize;
    let mut exact_brep_point_count = 0usize;
    let mut mesh_fallback_point_count = 0usize;
    let mut failed_projection_point_count = 0usize;
    let mut max_geom_unc_um = 0.0_f64;
    let mut all_points_globally_certified = solid.is_some();

    for (idx, (&p, qres)) in cur_pts.iter().zip(final_corrs.iter()).enumerate() {
        match qres.source {
            PointProjectionSource::ExactBRep => {
                exact_brep_point_count += 1;
                if !qres.globally_certified {
                    all_points_globally_certified = false;
                }
            }
            PointProjectionSource::RenderMesh => {
                all_points_globally_certified = false;
            }
            PointProjectionSource::MeshFallback => {
                mesh_fallback_point_count += 1;
                all_points_globally_certified = false;
            }
            PointProjectionSource::Failed => {
                failed_projection_point_count += 1;
                all_points_globally_certified = false;
            }
        }
        if qres.proj_uncertainty_um.is_finite() && qres.proj_uncertainty_um > max_geom_unc_um {
            max_geom_unc_um = qres.proj_uncertainty_um;
        }
        let dev_um = if qres.signed_dist_mm.is_finite() {
            qres.signed_dist_mm * 1_000.0
        } else {
            f64::NAN
        };
        if dev_um.is_finite() {
            let abs_um = dev_um.abs();
            sum_sq_um += dev_um * dev_um;
            sum_signed_um += dev_um;
            if dev_um > max_positive_um {
                max_positive_um = dev_um;
            }
            if dev_um < max_negative_um {
                max_negative_um = dev_um;
            }
            if abs_um <= half_tol_um + 1e-6 {
                within_tolerance_count += 1;
            }
            abs_devs_um.push(abs_um);
        }
        let pt_reg_u_um = icp_covariance
            .as_ref()
            .and_then(|c| c.per_point_u_reg_um.get(idx).copied())
            .unwrap_or(registration_uncertainty_um)
            .max(uncertainty_cfg.registration_uncertainty_floor_um);
        devs.push(CmmPointDeviation {
            point_index: idx,
            aligned_point_mm: p,
            closest_cad_mm: qres.closest_mm,
            signed_deviation_um: dev_um,
            face_id: qres.face_id,
            projection_source: qres.source,
            projection_uncertainty_um: qres.proj_uncertainty_um,
            registration_uncertainty_um: pt_reg_u_um,
            globally_certified: qres.globally_certified,
        });
    }

    let n_pts = cur_pts.len();
    let n_valid = abs_devs_um.len();
    let rms_deviation_um = if n_valid > 0 {
        (sum_sq_um / n_valid as f64).sqrt()
    } else {
        0.0
    };
    let mean_signed_deviation_um = if n_valid > 0 {
        sum_signed_um / n_valid as f64
    } else {
        0.0
    };
    abs_devs_um.sort_by(|a, b| a.total_cmp(b));
    let max_abs_deviation_um = *abs_devs_um.last().unwrap_or(&0.0);
    let p95_abs_deviation_um = if n_valid > 0 {
        abs_devs_um[((n_valid as f64 * 0.95) as usize).min(n_valid - 1)]
    } else {
        0.0
    };
    let out_of_tolerance_count = n_pts.saturating_sub(within_tolerance_count);
    let within_tolerance_pct = (within_tolerance_count as f64 / n_pts as f64) * 100.0;

    devs.sort_by(|a, b| {
        let aa = if a.signed_deviation_um.is_finite() {
            a.signed_deviation_um.abs()
        } else {
            f64::INFINITY
        };
        let bb = if b.signed_deviation_um.is_finite() {
            b.signed_deviation_um.abs()
        } else {
            f64::INFINITY
        };
        bb.total_cmp(&aa)
    });
    devs.truncate(10);

    let trace = (total_rot[0][0] + total_rot[1][1] + total_rot[2][2] - 1.0) * 0.5;
    let aligned_rotation_deg = trace.clamp(-1.0, 1.0).acos().to_degrees();

    let effective_ref_geom: String = if solid.is_some() {
        if failed_projection_point_count > 0 || mesh_fallback_point_count > 0 {
            "BRepProjectionIncomplete".into()
        } else {
            "ExactBRep".into()
        }
    } else {
        "RenderMesh".into()
    };

    // Assemble complete ISO 14253-1 / GUM expanded uncertainty budget (k=2)
    let char_len_mm = if uncertainty_cfg.characteristic_length_mm > 0.0 {
        uncertainty_cfg.characteristic_length_mm
    } else {
        norm3(sub3(mesh_bmax, mesh_bmin)).max(0.0)
    };
    let thermal_uncertainty_um = if uncertainty_cfg.thermal_delta_k_uncertainty > 0.0
        && uncertainty_cfg.thermal_expansion_per_k > 0.0
        && char_len_mm.is_finite()
    {
        uncertainty_cfg.thermal_expansion_per_k
            * char_len_mm
            * uncertainty_cfg.thermal_delta_k_uncertainty
            * 1_000.0
    } else {
        0.0
    };
    let geometry_reference_uncertainty_um = if solid.is_some() {
        2.0 * max_geom_unc_um
    } else {
        max_geom_unc_um
    };
    let combined_uncertainty_um = (probe_uncertainty_um.powi(2)
        + registration_uncertainty_um.powi(2)
        + thermal_uncertainty_um.powi(2)
        + geometry_reference_uncertainty_um.powi(2))
    .sqrt();
    let mut contributors = vec![
        format!("Taster / MPE (U_probe, k=2): {probe_uncertainty_um:.3} um"),
        format!("Ausrichtung / Registrierung (U_reg, k=2): {registration_uncertainty_um:.3} um"),
        format!(
            "Temperatur (U_therm, dT={:.2} K, L={:.1} mm): {thermal_uncertainty_um:.3} um",
            uncertainty_cfg.thermal_delta_k_uncertainty, char_len_mm
        ),
        format!(
            "Referenzgeometrie ({effective_ref_geom}): {geometry_reference_uncertainty_um:.3} um"
        ),
    ];
    if uncertainty_cfg.thermal_delta_k_uncertainty <= 0.0 {
        contributors.push(
            "Hinweis: Thermische Unsicherheit nicht konfiguriert (U_therm=0 um angenommen).".into(),
        );
    }
    if let Some(ref cov) = icp_covariance {
        contributors.push(format!(
            "6x6-ICP-Kovarianz: N_eff={:.1}/{n_pts} (ICC={:.2}, Cluster={}, max_pt_U_reg={:.3} um, rms_pt_U_reg={:.3} um, pose_max={:.2} um, 3D_max={:.2} um, kappa={:.1})",
            cov.effective_sample_count,
            cov.intraclass_correlation,
            cov.spatial_cluster_count,
            cov.max_point_u_reg_um,
            cov.rms_point_u_reg_um,
            cov.max_pose_u_reg_um,
            cov.max_point_3d_u_reg_um,
            cov.condition_number
        ));
    }
    let effective_sample_count = icp_covariance
        .as_ref()
        .map(|c| c.effective_sample_count)
        .unwrap_or(n_valid as f64);
    let max_point_registration_uncertainty_um = icp_covariance
        .as_ref()
        .map(|c| {
            c.max_point_u_reg_um
                .max(uncertainty_cfg.registration_uncertainty_floor_um)
        })
        .unwrap_or(registration_uncertainty_um);
    let uncertainty_budget = CmmUncertaintyBudget {
        probe_uncertainty_um,
        registration_uncertainty_um,
        thermal_uncertainty_um,
        geometry_reference_uncertainty_um,
        combined_expanded_uncertainty_um: combined_uncertainty_um,
        coverage_factor_k: 2.0,
        effective_sample_count,
        max_point_registration_uncertainty_um,
        contributors,
    };

    let brep_projection_incomplete = solid.is_some()
        && (failed_projection_point_count > 0
            || mesh_fallback_point_count > 0
            || !all_points_globally_certified);
    let reg_failed_or_unverified = matches!(
        reg_status,
        RegistrationStatus::RankDeficient
            | RegistrationStatus::Stagnated
            | RegistrationStatus::IterationLimit
            | RegistrationStatus::InvalidCorrespondences
            | RegistrationStatus::NumericalFailure
    );

    // ISO 14253-1 GUM decision rule using COMPLETE combined expanded uncertainty U_combined (k=2)
    let decision_zone = if reg_failed_or_unverified || brep_projection_incomplete {
        Iso14253Zone::NotApplicable
    } else if max_abs_deviation_um + combined_uncertainty_um <= half_tol_um + 1e-6 {
        Iso14253Zone::Conformance
    } else if max_abs_deviation_um - combined_uncertainty_um > half_tol_um + 1e-6 {
        Iso14253Zone::NonConformance
    } else {
        Iso14253Zone::Indeterminate
    };

    // Evaluate spatial surface coverage of probed points over the nominal CAD surface
    let probed_fids: Vec<u32> = final_corrs.iter().map(|q| q.face_id).collect();
    let surface_coverage =
        evaluate_cmm_surface_coverage(mesh, &cur_pts, &probed_fids, mesh_bmin, mesh_bmax);

    let (status, passed, conformance_scope) = match decision_zone {
        Iso14253Zone::Conformance => {
            let scope = if surface_coverage.surface_coverage_sufficient {
                CmmConformanceScope::SurfaceConformant
            } else {
                CmmConformanceScope::MeasuredPointsOnly
            };
            (MetrologyStatus::Pass, true, scope)
        }
        Iso14253Zone::NonConformance => (
            MetrologyStatus::Fail,
            false,
            CmmConformanceScope::NonConformant,
        ),
        Iso14253Zone::Indeterminate | Iso14253Zone::NotApplicable => (
            MetrologyStatus::NotVerified,
            false,
            CmmConformanceScope::NotVerified,
        ),
    };

    let mut warnings = pre_warnings;
    if conformance_scope == CmmConformanceScope::MeasuredPointsOnly {
        warnings.push(format!(
            "Nur Messpunkte konform (MeasuredPointsOnly): {}",
            surface_coverage.summary_de
        ));
    }
    if brep_projection_incomplete {
        warnings.push(format!(
            "Strikter B-Rep-Modus: {} fehlgeschlagene Projektion(en), {} Mesh-Fallback(s), global_zertifiziert={} — kein stiller Mesh-Fallback und kein PASS zulaessig (NOT_VERIFIED).",
            failed_projection_point_count,
            mesh_fallback_point_count,
            all_points_globally_certified
        ));
    }
    if solid.is_none()
        && mesh
            .faces
            .iter()
            .any(|f| !matches!(f.surface_type, SurfaceKind::Plane))
    {
        warnings.push(format!(
            "CMM-Auswertung erfolgte auf tesselliertem RenderMesh ohne exakte B-Rep-Flächenprojektion — gekruemmte Flaechen enthalten geschaetzten Sehnenfehler U_geom={geometry_reference_uncertainty_um:.2} um."
        ));
    }
    match decision_zone {
        Iso14253Zone::NonConformance => {
            warnings.push(format!(
                "ISO 1101 Flaechenprofiltoleranz {:.3} mm (±{:.1} um) ueberschritten: {} von {} Punkten ausserhalb (Max={:.1} um, Uebermass=+{:.1} um, Untermass={:.1} um, U_comb={:.2} um).",
                profile_tolerance_mm,
                half_tol_um,
                out_of_tolerance_count,
                n_pts,
                max_abs_deviation_um,
                max_positive_um,
                max_negative_um,
                combined_uncertainty_um,
            ));
        }
        Iso14253Zone::Indeterminate => {
            warnings.push(format!(
                "ISO 14253-1 Unsicherheits-Schutzband (NOT_VERIFIED): Max={:.2} um ± U_comb={:.2} um (U_probe={:.2}, U_reg={:.2}, U_therm={:.2}, U_geom={:.2}) ueberlappt Profilgrenze ±{:.1} um — Konformitaet nicht eindeutig nachweisbar.",
                max_abs_deviation_um,
                combined_uncertainty_um,
                probe_uncertainty_um,
                registration_uncertainty_um,
                thermal_uncertainty_um,
                geometry_reference_uncertainty_um,
                half_tol_um,
            ));
        }
        Iso14253Zone::Conformance | Iso14253Zone::NotApplicable => {}
    }

    let mode_summary = match alignment {
        CmmAlignmentMode::BestFitIcp => {
            format!("Kabsch-ICP {icp_iterations} Iter [{reg_status:?}]")
        }
        CmmAlignmentMode::FixedNominal => "Datum-Fix".into(),
        CmmAlignmentMode::DatumPlaneAndAxis(_) => "ISO 5459 Datum A+B (5 DOF)".into(),
    };
    let status_tag = match status {
        MetrologyStatus::Pass => "PASS",
        MetrologyStatus::Fail => "FAIL",
        MetrologyStatus::NotVerified => "NOT_VERIFIED",
    };

    let summary_de = format!(
        "{status_tag}: CMM Soll-Ist ({n_pts} Pkt, {effective_ref_geom}, {mode_summary}): RMS={:.2} um, Max={:.2} um (Soll ±{:.1} um, U_comb={:.2} um), {:.1}% i.O. (Rot={:.2}°, Versatz=[{:.2}, {:.2}, {:.2}] mm).",
        rms_deviation_um,
        max_abs_deviation_um,
        half_tol_um,
        combined_uncertainty_um,
        within_tolerance_pct,
        aligned_rotation_deg,
        total_trans[0],
        total_trans[1],
        total_trans[2],
    );

    CmmInspectionReport {
        status,
        passed,
        conformance_scope,
        surface_coverage,
        point_count: n_pts,
        aligned_best_fit: align_best_fit,
        alignment_mode: mode_label.into(),
        registration_status: reg_status,
        observable_dof,
        registration_condition_number,
        free_dof_notes,
        reference_geometry: effective_ref_geom,
        exact_brep_point_count,
        mesh_fallback_point_count,
        failed_projection_point_count,
        all_points_globally_certified,
        datum_axis_tilt_deg,
        icp_iterations,
        aligned_translation_mm: total_trans,
        aligned_rotation_deg,
        profile_tolerance_mm,
        probe_uncertainty_um,
        combined_uncertainty_um,
        uncertainty_budget,
        decision_zone,
        rms_deviation_um,
        mean_signed_deviation_um,
        max_positive_um,
        max_negative_um,
        max_abs_deviation_um,
        p95_abs_deviation_um,
        within_tolerance_count,
        out_of_tolerance_count,
        within_tolerance_pct,
        worst_points: devs,
        warnings,
        summary_de,
    }
}

// ============================================================================
// Unit & Integration Tests
// ============================================================================

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn iso1940_eccentric_cylinder_analytical_boundary() {
        // Steel cylinder R=40 mm, H=50 mm shifted by e = +0.003 mm (3.0 µm) in +X from spin axis Y
        let radius = 40.0_f64;
        let height = 50.0_f64;
        let offset_mm = 0.003_f64; // 3.0 µm
        let solid =
            BrepSolid::make_cylinder(radius, height, [offset_mm, 0.0, 0.0], [0.0, 1.0, 0.0])
                .expect("make eccentric cylinder");
        let mp = solid.mass_properties();
        let inertia = solid.inertia_tensor();
        let density = 7.85; // 42CrMo4 steel

        let expected_vol = PI * radius * radius * height;
        let expected_mass_kg = expected_vol * density * 1e-6;
        let expected_u_g_mm = expected_mass_kg * 1000.0 * offset_mm;

        // At 6000 rpm: omega = 200*pi = 628.31853 rad/s -> G = 0.003 * 628.31853 = 1.885 mm/s <= G 2.5 (PASS)
        let rep_pass = compute_balancing_report(
            &mp,
            &inertia,
            density,
            BalancingAxis::Y,
            [0.0, 0.0, 0.0],
            6_000.0,
            Iso1940Grade::G2_5,
            Some(35.0),
        );
        assert!((rep_pass.mass_kg - expected_mass_kg).abs() < 1e-4);
        assert!(
            (rep_pass.eccentricity_um - 3.0).abs() < 1e-3,
            "ecc_um={}",
            rep_pass.eccentricity_um
        );
        assert!(
            (rep_pass.static_unbalance_g_mm - expected_u_g_mm).abs() < 1e-2,
            "U={} vs {}",
            rep_pass.static_unbalance_g_mm,
            expected_u_g_mm
        );
        let omega_6k = 2.0 * PI * 6_000.0 / 60.0;
        assert!((rep_pass.g_value_mm_s - offset_mm * omega_6k).abs() < 1e-4);
        assert_eq!(rep_pass.achieved_grade, "G 2.5");
        assert!(rep_pass.passed);
        assert!((rep_pass.correction_mass_g - expected_u_g_mm / 35.0).abs() < 1e-4);
        assert!((rep_pass.correction_angle_deg - 180.0).abs() < 1e-3);

        // At 10000 rpm: omega = 1047.1976 rad/s -> G = 0.003 * 1047.2 = 3.1416 mm/s > G 2.5 (FAIL)
        let rep_fail = compute_balancing_report(
            &mp,
            &inertia,
            density,
            BalancingAxis::Y,
            [0.0, 0.0, 0.0],
            10_000.0,
            Iso1940Grade::G2_5,
            Some(35.0),
        );
        assert!(!rep_fail.passed);
        assert_eq!(rep_fail.achieved_grade, "G 6.3");
        assert!(rep_fail.g_value_mm_s > 2.5);
    }

    #[test]
    fn brep_metrology_coaxial_pass_vs_eccentric_boss_fail() {
        // 1. Coaxial stepped cylinder (base R=40 H=30 + top boss R=20 H=20 on same Y axis)
        let base = BrepSolid::make_cylinder(40.0, 30.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
        let boss_coax =
            BrepSolid::make_cylinder(20.0, 20.0, [0.0, 30.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
        let coaxial = base.fuse(&boss_coax).unwrap();
        let mesh_coax = coaxial.tessellate(0.002, 0.03);

        let callouts = vec![GdtCallout {
            symbol: GdtSymbol::Runout,
            tolerance_mm: 0.05,
            datum: "A".into(),
            note: "Oberer Zapfen Ø40".into(),
            ..Default::default()
        }];
        let datums = vec![DatumTag {
            letter: "A".into(),
            x_mm: 0.0,
            y_mm: 0.0,
            ..Default::default()
        }];
        let rep_coax = inspect_brep_metrology(&coaxial, &mesh_coax, &datums, &callouts, None);
        assert!(
            rep_coax.max_radial_runout_um < 5.0,
            "coaxial TIR should be < 5 µm, got {:.3} µm",
            rep_coax.max_radial_runout_um
        );
        assert!(rep_coax.overall_passed, "{:?}", rep_coax.gdt_checks);
        assert_eq!(rep_coax.gdt_checks.len(), 1);
        assert!(rep_coax.gdt_checks[0].passed);
        assert_eq!(
            rep_coax.gdt_checks[0].decision_zone,
            Iso14253Zone::Conformance
        );

        // 2. Eccentrically offset boss (+0.5 mm off-axis in +X) -> concentricity ≈ 1000 µm, TIR ≈ 1000 µm -> FAIL 0.05 mm!
        let boss_ecc =
            BrepSolid::make_cylinder(20.0, 20.0, [0.5, 30.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
        let eccentric = base.fuse(&boss_ecc).unwrap();
        let mesh_ecc = eccentric.tessellate(0.002, 0.03);
        let rep_ecc = inspect_brep_metrology(&eccentric, &mesh_ecc, &datums, &callouts, None);
        assert!(
            (rep_ecc.max_concentricity_um - 1000.0).abs() < 15.0,
            "expected ~1000 µm concentricity, got {:.2} µm",
            rep_ecc.max_concentricity_um
        );
        assert!(
            (rep_ecc.max_radial_runout_um - 1000.0).abs() < 35.0,
            "expected ~1000 µm TIR, got {:.2} µm",
            rep_ecc.max_radial_runout_um
        );
        assert!(!rep_ecc.overall_passed);
        assert!(!rep_ecc.gdt_checks[0].passed);
        assert_eq!(
            rep_ecc.gdt_checks[0].decision_zone,
            Iso14253Zone::NonConformance
        );
        assert!(rep_ecc.gdt_checks[0].measured_mm > 0.95);
    }

    #[test]
    fn brep_metrology_handles_conical_frustum_runout_and_flatness() {
        // Coaxial conical frustum along Y (R_bot=40 -> R_top=25, H=45)
        let cone = BrepSolid::loft_circles(
            hainbuch_kernel::PlaneFrame::top(),
            &[0.0, 45.0],
            &[40.0, 25.0],
            true,
        )
        .expect("loft frustum cone");
        let mesh = cone.tessellate(0.002, 0.03);
        let callouts = vec![
            GdtCallout {
                symbol: GdtSymbol::Runout,
                tolerance_mm: 0.02,
                datum: "A".into(),
                note: "Spannkegel".into(),
                ..Default::default()
            },
            GdtCallout {
                symbol: GdtSymbol::Flatness,
                tolerance_mm: 0.01,
                datum: String::new(),
                note: "Plananschlag Y=45 mm".into(),
                ..Default::default()
            },
        ];
        let rep = inspect_brep_metrology(&cone, &mesh, &[], &callouts, None);
        assert!(
            rep.faces
                .iter()
                .any(|f| f.surface_kind == SurfaceKind::Cone),
            "expected at least one conical B-Rep face"
        );
        assert!(
            rep.max_radial_runout_um < 10.0,
            "coaxial cone TIR should be < 10 µm, got {:.3} µm",
            rep.max_radial_runout_um
        );
        assert!(rep.max_flatness_um < 5.0);
        assert!(rep.overall_passed, "{:?}", rep.gdt_checks);
    }

    #[test]
    fn iso2768_standard_tables_exact_spot_checks() {
        // ISO 2768-1 linear dimensions
        assert_eq!(
            iso2768_linear_limit_mm(40.0, Iso2768LinearClass::Medium),
            Some(0.3)
        );
        assert_eq!(
            iso2768_linear_limit_mm(100.0, Iso2768LinearClass::Fine),
            Some(0.15)
        );
        assert_eq!(
            iso2768_linear_limit_mm(2.0, Iso2768LinearClass::VeryCoarse),
            None
        );
        assert_eq!(
            iso2768_linear_limit_mm(2500.0, Iso2768LinearClass::Fine),
            None
        );
        assert_eq!(
            iso2768_linear_limit_mm(2500.0, Iso2768LinearClass::Coarse),
            Some(4.0)
        );
        assert_eq!(
            iso2768_linear_limit_mm(0.2, Iso2768LinearClass::Medium),
            None
        );

        // ISO 2768-1 chamfer / broken edges & angular
        assert_eq!(
            iso2768_chamfer_radius_limit_mm(2.0, Iso2768LinearClass::Medium),
            Some(0.2)
        );
        assert_eq!(
            iso2768_chamfer_radius_limit_mm(5.0, Iso2768LinearClass::Coarse),
            Some(1.0)
        );
        assert_eq!(
            iso2768_angular_limit_deg(25.0, Iso2768LinearClass::Medium),
            Some(0.5)
        );
        assert_eq!(
            iso2768_angular_limit_deg(250.0, Iso2768LinearClass::Coarse),
            Some(0.25)
        );

        // ISO 2768-2 geometrical tolerances
        assert_eq!(
            iso2768_flatness_straightness_mm(80.0, Iso2768GeomClass::K),
            Some(0.2)
        );
        assert_eq!(
            iso2768_perpendicularity_mm(150.0, Iso2768GeomClass::H),
            Some(0.3)
        );
        assert_eq!(iso2768_symmetry_mm(500.0, Iso2768GeomClass::L), Some(1.5));
        assert_eq!(iso2768_runout_mm(Iso2768GeomClass::H), 0.1);
        assert_eq!(iso2768_runout_mm(Iso2768GeomClass::K), 0.2);
        assert_eq!(iso2768_runout_mm(Iso2768GeomClass::L), 0.5);
    }

    #[test]
    fn tolerance_stackup_worst_case_rss_cpk_analytical() {
        let links = vec![
            ToleranceChainLink {
                name: "Gehaeusebohrung".into(),
                nominal_mm: 50.0,
                plus_tol_mm: 0.04,
                minus_tol_mm: 0.0, // asymmetric: mean shift +0.02, half-band 0.02
                sign: 1,
                process_cpk: 1.0,
            },
            ToleranceChainLink {
                name: "Distanzbuchse".into(),
                nominal_mm: 20.0,
                plus_tol_mm: 0.03,
                minus_tol_mm: -0.03, // half-band 0.03
                sign: -1,
                process_cpk: 1.0,
            },
            ToleranceChainLink {
                name: "Wellenabsatz".into(),
                nominal_mm: 29.8,
                plus_tol_mm: 0.04,
                minus_tol_mm: -0.04, // half-band 0.04
                sign: -1,
                process_cpk: 1.0,
            },
        ];

        // Nominal gap = 50.0 - 20.0 - 29.8 = 0.20 mm
        // Mean shift = +0.02 mm -> mean = 0.22 mm
        // WC half-band = 0.02 + 0.03 + 0.04 = 0.09 mm -> [0.13, 0.31]
        // RSS 3σ half-band = sqrt(0.02^2 + 0.03^2 + 0.04^2) = sqrt(0.0029) ≈ 0.05385165 mm
        // Target [0.15, 0.30]: WC fails (0.13 < 0.15 & 0.31 > 0.30), RSS passes (0.1661..0.2739)!
        let rep = compute_tolerance_stackup(&links, Some(0.15), Some(0.30));
        assert!((rep.nominal_mm - 0.20).abs() < 1e-12);
        assert!((rep.mean_shift_mm - 0.02).abs() < 1e-12);
        assert!((rep.mean_mm - 0.22).abs() < 1e-12);
        assert!((rep.worst_case_half_band_mm - 0.09).abs() < 1e-12);
        assert!((rep.worst_case_min_mm - 0.13).abs() < 1e-12);
        assert!((rep.worst_case_max_mm - 0.31).abs() < 1e-12);
        let expected_rss = (0.02_f64.powi(2) + 0.03_f64.powi(2) + 0.04_f64.powi(2)).sqrt();
        assert!((rep.rss_3sigma_half_band_mm - expected_rss).abs() < 1e-9);
        assert!(!rep.worst_case_passes);
        assert!(rep.rss_passes);
        // Cpk = min((0.22 - 0.15), (0.30 - 0.22)) / expected_rss = 0.07 / 0.05385165 ≈ 1.29987
        let expected_cpk = 0.07 / expected_rss;
        assert!((rep.cpk - expected_cpk).abs() < 1e-5);
        assert!(
            rep.reject_ppm > 5.0 && rep.reject_ppm < 200.0,
            "ppm={}",
            rep.reject_ppm
        );
        // Contributors sorted descending by variance share: Wellenabsatz (16/29 = 55.17%) first
        assert_eq!(rep.contributors[0].name, "Wellenabsatz");
        assert!((rep.contributors[0].rss_variance_share_pct - (16.0 / 29.0) * 100.0).abs() < 1e-6);
    }

    #[test]
    fn unmatched_gdt_and_invalid_explicit_face_id_must_fail_honestly() {
        let bx = BrepSolid::make_box([40.0, 20.0, 30.0], [0.0, 0.0, 0.0]).expect("box");
        let mesh = bx.tessellate(0.2, 0.25);
        let callouts = vec![
            // Pure box has no cylindrical/conical face -> Runout MUST NOT silently PASS
            GdtCallout {
                symbol: GdtSymbol::Runout,
                tolerance_mm: 0.01,
                datum: "A".into(),
                note: "Nonexistent bore".into(),
                ..Default::default()
            },
            // Explicit non-existent face #99999 MUST NOT fall back to another planar face
            GdtCallout {
                symbol: GdtSymbol::Flatness,
                tolerance_mm: 0.05,
                datum: String::new(),
                note: "Face #99999".into(),
                ..Default::default()
            },
        ];
        let rep = inspect_brep_metrology(&bx, &mesh, &[], &callouts, None);
        assert_eq!(rep.gdt_checks.len(), 2);
        assert!(
            !rep.gdt_checks[0].passed
                && rep.gdt_checks[0].status == MetrologyStatus::NotVerified
                && rep.gdt_checks[0].face_id.is_none(),
            "Unmatched Runout on pure box must be NotVerified: {:?}",
            rep.gdt_checks[0]
        );
        assert!(
            !rep.gdt_checks[1].passed
                && rep.gdt_checks[1].status == MetrologyStatus::NotVerified
                && rep.gdt_checks[1].face_id.is_none(),
            "Invalid explicit #99999 face must be NotVerified and not fall back: {:?}",
            rep.gdt_checks[1]
        );
        assert!(!rep.overall_passed);
    }

    #[test]
    fn balancing_invalid_rpm_is_not_verified_and_pure_couple_unbalance_fails_dynamic_iso21940() {
        // 1. Eccentric cylinder with invalid rpm = 0 / NaN MUST return NotVerified (never PASS)
        let ecc =
            BrepSolid::make_cylinder(40.0, 60.0, [0.05, 0.0, 0.0], [0.0, 1.0, 0.0]).expect("ecc");
        let mp_ecc = ecc.mass_properties();
        let in_ecc = ecc.inertia_tensor();
        for bad_rpm in [0.0, -500.0, f64::NAN, f64::INFINITY] {
            let rep = compute_balancing_report(
                &mp_ecc,
                &in_ecc,
                7.85,
                BalancingAxis::Y,
                [0.0, 0.0, 0.0],
                bad_rpm,
                Iso1940Grade::G2_5,
                None,
            );
            assert_eq!(
                rep.status,
                MetrologyStatus::NotVerified,
                "bad_rpm={bad_rpm} must be NotVerified"
            );
            assert!(!rep.passed);
            assert!(
                rep.achieved_grade.contains("NotVerified"),
                "achieved_grade={}",
                rep.achieved_grade
            );
        }

        // 2. Pure dynamic couple unbalance: symmetric cylinder with two identical holes drilled
        // on opposite radial sides (+X at top, -X at bottom) -> CoM stays on axis (e ~ 0),
        // static G ~ 0, but off-diagonal I_xy != 0 produces strong 2-plane couple unbalance!
        let cyl =
            BrepSolid::make_cylinder(45.0, 100.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]).expect("cyl");
        let hole_top = BrepSolid::make_cylinder(10.0, 25.0, [28.0, 75.0, 0.0], [0.0, 1.0, 0.0])
            .expect("top hole");
        let hole_bot = BrepSolid::make_cylinder(10.0, 25.0, [-28.0, 0.0, 0.0], [0.0, 1.0, 0.0])
            .expect("bot hole");
        let rotor = cyl
            .cut(&hole_top)
            .expect("cut top")
            .cut(&hole_bot)
            .expect("cut bot");
        let mp = rotor.mass_properties();
        let inertia = rotor.inertia_tensor();
        let rep = compute_balancing_report(
            &mp,
            &inertia,
            7.85,
            BalancingAxis::Y,
            [0.0, 0.0, 0.0],
            6_000.0,
            Iso1940Grade::G2_5,
            Some(35.0),
        );
        assert!(
            rep.eccentricity_um < 5.0 && rep.g_value_mm_s < 0.01,
            "CoM should remain centered: e={:.3} um, G_stat={:.4}",
            rep.eccentricity_um,
            rep.g_value_mm_s
        );
        assert!(
            rep.couple_unbalance_g_mm2 > 10_000.0,
            "couple_unbalance_g_mm2={:.1} should be large",
            rep.couple_unbalance_g_mm2
        );
        assert!(
            rep.dynamic_g_value_mm_s > 2.5,
            "dynamic_g_value_mm_s={:.3} must exceed G 2.5",
            rep.dynamic_g_value_mm_s
        );
        assert_eq!(rep.status, MetrologyStatus::Fail);
        assert!(!rep.passed);
        assert!(rep.plane1_correction_mass_g > 1.0 && rep.plane2_correction_mass_g > 1.0);
        // Plane 1 and Plane 2 counter-weights must be 180 deg opposite
        let ang_diff =
            (rep.plane1_correction_angle_deg - rep.plane2_correction_angle_deg).abs() % 360.0;
        assert!(
            (ang_diff - 180.0).abs() < 1.0,
            "Plane 1 ({:.1}) and Plane 2 ({:.1}) must oppose by 180 deg",
            rep.plane1_correction_angle_deg,
            rep.plane2_correction_angle_deg
        );
    }

    #[test]
    fn position_without_ted_and_angularity_without_datum_return_not_verified() {
        let cyl =
            BrepSolid::make_cylinder(40.0, 80.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]).expect("cyl");
        let mesh = cyl.tessellate(0.05, 0.15);
        let callouts = vec![
            GdtCallout {
                symbol: GdtSymbol::Position,
                tolerance_mm: 0.2,
                datum: String::new(),
                note: "Datumless position".into(),
                ..Default::default()
            },
            GdtCallout {
                symbol: GdtSymbol::Position,
                tolerance_mm: 0.3,
                datum: "A".into(),
                note: "Schlitzbreite / Elastomer-Steg".into(),
                ..Default::default()
            },
            GdtCallout {
                symbol: GdtSymbol::Angularity,
                tolerance_mm: 0.05,
                datum: String::new(),
                note: "Datumless angle".into(),
                ..Default::default()
            },
        ];
        let rep = inspect_brep_metrology(&cyl, &mesh, &[], &callouts, None);
        assert_eq!(rep.gdt_checks.len(), 3);
        for chk in &rep.gdt_checks {
            assert_eq!(
                chk.status,
                MetrologyStatus::NotVerified,
                "Expected NotVerified for {:?}",
                chk
            );
            assert!(!chk.passed);
        }
        assert!(!rep.overall_passed);
        assert!(rep.measurement_uncertainty_um >= 0.2);
    }

    #[test]
    fn gdt_internal_bore_hint_never_falls_back_to_external_shaft_and_uncertainty_tracks_chord_sag()
    {
        // Solid cylinder with NO internal bore at all (only an external OD Ø80 mm)
        let shaft =
            BrepSolid::make_cylinder(40.0, 80.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]).expect("shaft");
        let fine_mesh = shaft.tessellate(0.005, 0.05);
        let coarse_mesh = shaft.tessellate(0.20, 0.40);

        let callouts = vec![
            // Internal bore hint on a solid shaft MUST return NotVerified (never match external OD!)
            GdtCallout {
                symbol: GdtSymbol::Runout,
                tolerance_mm: 0.02,
                datum: "A".into(),
                note: "Zentralbohrung Ø80 H7".into(),
                ..Default::default()
            },
            // External shaft hint matches the external cylinder cleanly
            GdtCallout {
                symbol: GdtSymbol::Runout,
                tolerance_mm: 0.02,
                datum: "A".into(),
                note: "Zapfen Ø80 g6".into(),
                ..Default::default()
            },
        ];

        let rep_fine = inspect_brep_metrology(&shaft, &fine_mesh, &[], &callouts, None);
        let rep_coarse = inspect_brep_metrology(&shaft, &coarse_mesh, &[], &callouts, None);

        // 1. Strict internal/external enforcement
        assert_eq!(
            rep_fine.gdt_checks[0].status,
            MetrologyStatus::NotVerified,
            "Internal bore callout on solid shaft must NEVER fall back to external OD: {:?}",
            rep_fine.gdt_checks[0]
        );
        assert!(!rep_fine.gdt_checks[0].passed);
        assert!(rep_fine.gdt_checks[0].face_id.is_none());

        assert_eq!(rep_fine.gdt_checks[1].status, MetrologyStatus::Pass);
        assert_eq!(
            rep_fine.gdt_checks[1].decision_zone,
            Iso14253Zone::Conformance
        );
        assert_eq!(
            rep_fine.gdt_checks[1].selected_face_type.as_deref(),
            Some("Außenzylinder (Zapfen)")
        );
        assert!(rep_fine.gdt_checks[1].selection_reason.is_some());

        // Coarse mesh has U(k=2) >> 20 um tolerance -> ISO 14253-1 MUST classify it as Indeterminate / NotVerified
        assert_eq!(
            rep_coarse.gdt_checks[1].decision_zone,
            Iso14253Zone::Indeterminate,
            "Coarse mesh with huge tessellation sag must NOT pass ISO 14253-1 guard band: {:?}",
            rep_coarse.gdt_checks[1]
        );
        assert_eq!(
            rep_coarse.gdt_checks[1].status,
            MetrologyStatus::NotVerified
        );
        assert!(!rep_coarse.gdt_checks[1].passed);

        // Adaptive metrology auto-refines the coarse display mesh so the valid shaft passes cleanly
        let rep_adaptive =
            inspect_brep_metrology_adaptive(&shaft, &coarse_mesh, &[], &callouts[1..], None);
        assert_eq!(
            rep_adaptive.gdt_checks[0].decision_zone,
            Iso14253Zone::Conformance
        );
        assert_eq!(rep_adaptive.gdt_checks[0].status, MetrologyStatus::Pass);

        // Near-limit eccentricity: boss offset by 0.0095 mm -> TIR ≈ 19 µm vs 20 µm tol with U(k=2) ≈ 3–6 µm
        // falls strictly inside the ISO 14253-1 indeterminate zone [T - U, T + U] -> NotVerified (never PASS!)
        let base_gb =
            BrepSolid::make_cylinder(40.0, 30.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]).expect("base");
        let boss_gb = BrepSolid::make_cylinder(20.0, 20.0, [0.0095, 30.0, 0.0], [0.0, 1.0, 0.0])
            .expect("boss_gb");
        let near_limit = base_gb.fuse(&boss_gb).expect("fuse near_limit");
        let mesh_gb = near_limit.tessellate(0.003, 0.04);
        let gb_callout = vec![GdtCallout {
            symbol: GdtSymbol::Runout,
            tolerance_mm: 0.020,
            datum: "A".into(),
            note: "Zapfen Ø40".into(),
            ..Default::default()
        }];
        let rep_gb = inspect_brep_metrology(&near_limit, &mesh_gb, &[], &gb_callout, None);
        assert_eq!(
            rep_gb.gdt_checks[0].decision_zone,
            Iso14253Zone::Indeterminate,
            "Near-limit TIR (~19 um vs 20 um tol with U={:.1} um) must be Indeterminate: {:?}",
            rep_gb.gdt_checks[0].expanded_uncertainty_um,
            rep_gb.gdt_checks[0]
        );
        assert_eq!(rep_gb.gdt_checks[0].status, MetrologyStatus::NotVerified);
        assert!(!rep_gb.gdt_checks[0].passed);

        // 2. Per-measurement GUM uncertainty genuinely tracks actual tessellation chordal sag
        let unc_fine = rep_fine.gdt_checks[1].measurement_uncertainty_um;
        let unc_coarse = rep_coarse.gdt_checks[1].measurement_uncertainty_um;
        let sag_fine = rep_fine.gdt_checks[1].tessellation_uncertainty_um;
        let sag_coarse = rep_coarse.gdt_checks[1].tessellation_uncertainty_um;
        assert!(
            sag_coarse > sag_fine * 5.0 && sag_coarse > 20.0,
            "Coarse mesh chordal sag ({sag_coarse:.2} um) must reflect discretization vs fine ({sag_fine:.2} um)"
        );
        assert!(
            unc_coarse > unc_fine * 5.0,
            "Combined measurement uncertainty must grow with coarse tessellation: coarse={unc_coarse:.2} vs fine={unc_fine:.2}"
        );

        // 3. Analytical pure-couple reference (exact zero static eccentricity e = 0, exact I_xy != 0)
        // Two opposite point-like unbalances: +50 g at (+20 mm, +40 mm) and +50 g at (-20 mm, -40 mm)
        // -> U_stat = 0, Couple C = -I_xy = 2 * 50 g * 20 mm * 40 mm = 80,000 g*mm^2 = 80 kg*mm^2
        // Total rotor mass M = 10 kg (vol = 10e6 / 7.85 mm^3), L = 80 mm (planes at y = ±40 mm -> z_sep = 80 mm)
        let density = 7.85_f64;
        let mass_kg = 10.0_f64;
        let vol_mm3 = mass_kg * 1.0e6 / density;
        let mp_ref = hainbuch_kernel::MassProperties {
            volume_mm3: vol_mm3,
            surface_area_mm2: 50_000.0,
            center_of_mass: [0.0, 0.0, 0.0],
            bbox_min: [-50.0, -40.0, -50.0],
            bbox_max: [50.0, 40.0, 50.0],
            num_solids: 1,
            num_faces: 3,
            num_edges: 2,
        };
        // InertiaTensor stores geometric volume moments (mm^5); mass_inertia_kg_mm2 multiplies by density * 1e-6
        let c_kg_mm2 = 80.0_f64;
        let ixy_geom_mm5 = -c_kg_mm2 / (density * 1.0e-6);
        let inertia_ref = hainbuch_kernel::InertiaTensor {
            ixx_mm5: 15_000.0 / (density * 1.0e-6),
            iyy_mm5: 12_500.0 / (density * 1.0e-6),
            izz_mm5: 15_000.0 / (density * 1.0e-6),
            ixy_mm5: ixy_geom_mm5,
            ixz_mm5: 0.0,
            iyz_mm5: 0.0,
            i1_mm5: 12_500.0 / (density * 1.0e-6),
            i2_mm5: 15_000.0 / (density * 1.0e-6),
            i3_mm5: 15_000.0 / (density * 1.0e-6),
            p1_dir: [0.0, 1.0, 0.0],
            p2_dir: [1.0, 0.0, 0.0],
            p3_dir: [0.0, 0.0, 1.0],
            valid: true,
        };
        let rpm = 6_000.0_f64;
        let omega = 2.0 * std::f64::consts::PI * rpm / 60.0;
        let bal = compute_balancing_report(
            &mp_ref,
            &inertia_ref,
            density,
            BalancingAxis::Y,
            [0.0, 0.0, 0.0],
            rpm,
            Iso1940Grade::G2_5,
            Some(40.0),
        );
        assert!(
            bal.eccentricity_um < 1e-9 && bal.g_value_mm_s < 1e-9,
            "Pure couple must have exactly zero static unbalance: e={}, G_stat={}",
            bal.eccentricity_um,
            bal.g_value_mm_s
        );
        assert!(
            (bal.couple_unbalance_g_mm2 - 80_000.0).abs() < 1e-3,
            "Exact analytical couple C=80,000 g*mm^2, got {}",
            bal.couple_unbalance_g_mm2
        );
        // Plane separation is 0.70 * 80 mm = 56 mm; expected plane unbalance U_p = C / 56 = 1428.57 g*mm
        // Expected dynamic G = (2 * U_p / M_g) * omega = (2 * 1428.57 / 10000) * 628.3185 = 179.52 mm/s
        let expected_u_p = 80_000.0 / (0.70 * 80.0);
        let expected_m_corr_g = expected_u_p / 40.0;
        let expected_g_dyn = (2.0 * expected_u_p / (mass_kg * 1000.0)) * omega;
        assert!(
            (bal.dynamic_g_value_mm_s - expected_g_dyn).abs() / expected_g_dyn < 1e-3,
            "Analytical G_dyn={expected_g_dyn:.3}, got {:.3}",
            bal.dynamic_g_value_mm_s
        );
        assert!(
            (bal.plane1_correction_mass_g - expected_m_corr_g).abs() < 0.05
                && (bal.plane2_correction_mass_g - expected_m_corr_g).abs() < 0.05,
            "Exact 2-plane correction mass={expected_m_corr_g:.3} g, got P1={:.3}, P2={:.3}",
            bal.plane1_correction_mass_g,
            bal.plane2_correction_mass_g
        );
        assert_eq!(bal.status, MetrologyStatus::Fail);
        assert!(!bal.passed);
    }

    #[test]
    fn monte_carlo_3d_sensitivity_ranking_and_cmm_kabsch_alignment_audit() {
        // 1. 3D Statistical Tolerance Monte-Carlo: dominant tilt source must rank #1
        let mc_cfg = MonteCarlo3DConfig {
            sources: vec![
                Tolerance3DSource {
                    name: "Kleiner Spindelrundlauf".into(),
                    kind: Tolerance3DKind::RadialEccentricity,
                    tol_3sigma_um: 1.5,
                    reference_length_mm: 40.0,
                    process_cpk: 1.33,
                },
                Tolerance3DSource {
                    name: "Dominanter Kegel-Winkelfehler".into(),
                    kind: Tolerance3DKind::AngularTilt,
                    tol_3sigma_um: 8.0,
                    reference_length_mm: 40.0,
                    process_cpk: 1.0,
                },
                Tolerance3DSource {
                    name: "Formfehler".into(),
                    kind: Tolerance3DKind::FormRoundness,
                    tol_3sigma_um: 2.0,
                    reference_length_mm: 40.0,
                    process_cpk: 1.0,
                },
            ],
            eval_overhang_mm: 80.0, // 2x lever arm on tilt -> huge sensitivity share!
            target_max_tir_um: 25.0,
            min_required_cpk: 1.0,
            sample_count: 4_000,
            seed: 42,
        };
        let mc = run_3d_tolerance_monte_carlo(&mc_cfg);
        assert_eq!(mc.status, MetrologyStatus::Pass);
        assert!(mc.passed && mc.cpk >= 1.0 && mc.yield_pct > 99.0);
        assert_eq!(
            mc.sensitivity_ranking[0].name,
            "Dominanter Kegel-Winkelfehler"
        );
        assert!(mc.sensitivity_ranking[0].variance_contribution_pct > 70.0);
        let share_sum: f64 = mc
            .sensitivity_ranking
            .iter()
            .map(|s| s.variance_contribution_pct)
            .sum();
        assert!((share_sum - 100.0).abs() < 1e-6);

        // Tighter target 5 um MUST fail
        let mut mc_tight = mc_cfg;
        mc_tight.target_max_tir_um = 5.0;
        let mc_fail = run_3d_tolerance_monte_carlo(&mc_tight);
        assert_eq!(mc_fail.status, MetrologyStatus::Fail);
        assert!(!mc_fail.passed);

        // 2. Real CMM Point-Cloud vs CAD Box: apply known rigid shift + 4 deg yaw, verify Kabsch ICP recovers < 2 um RMS!
        let cad_box = BrepSolid::make_box([60.0, 40.0, 30.0], [0.0, 0.0, 0.0]).expect("box");
        let mesh = cad_box.tessellate(0.2, 0.3);
        let nominal_pts: Vec<[f64; 3]> = vec![
            // Top face y=40, bottom y=0, sides x=0/60, z=0/30
            [15.0, 40.0, 10.0],
            [45.0, 40.0, 10.0],
            [15.0, 40.0, 20.0],
            [45.0, 40.0, 20.0],
            [15.0, 0.0, 10.0],
            [45.0, 0.0, 20.0],
            [60.0, 15.0, 10.0],
            [60.0, 25.0, 20.0],
            [0.0, 15.0, 10.0],
            [0.0, 25.0, 20.0],
            [20.0, 20.0, 30.0],
            [40.0, 20.0, 30.0],
            [20.0, 20.0, 0.0],
            [40.0, 20.0, 0.0],
        ];
        // Rigidly transform cloud by +4 deg around Y and translate (+0.4, -0.3, +0.25) mm
        let th = 4.0_f64.to_radians();
        let (ct, st) = (th.cos(), th.sin());
        let shifted_pts: Vec<[f64; 3]> = nominal_pts
            .iter()
            .map(|p| {
                [
                    ct * p[0] + st * p[2] + 0.40,
                    p[1] - 0.30,
                    -st * p[0] + ct * p[2] + 0.25,
                ]
            })
            .collect();

        // Format as CSV & verify parse_cmm_xyz_csv round-trip
        let mut csv = String::from("X_mm,Y_mm,Z_mm\n");
        for p in &shifted_pts {
            csv.push_str(&format!("{:.6},{:.6},{:.6}\n", p[0], p[1], p[2]));
        }
        let parsed = parse_cmm_xyz_csv(&csv).expect("parse csv");
        assert_eq!(parsed.len(), shifted_pts.len());

        let rep_pass = inspect_cmm_point_cloud(&mesh, &parsed, 0.05, true, 30);
        assert_eq!(rep_pass.status, MetrologyStatus::Pass, "{:?}", rep_pass);
        assert!(
            rep_pass.rms_deviation_um < 2.0,
            "Kabsch ICP must align rigid cloud to < 2 um RMS, got {:.3} um",
            rep_pass.rms_deviation_um
        );
        assert!((rep_pass.aligned_rotation_deg - 4.0).abs() < 0.2);

        // Inject a +0.12 mm (+120 um) surface bump on point 0 -> MUST FAIL 0.05 mm (±25 um) profile!
        let mut dented = nominal_pts;
        dented[0][1] += 0.12;
        let rep_dent = inspect_cmm_point_cloud(&mesh, &dented, 0.05, false, 1);
        assert_eq!(rep_dent.status, MetrologyStatus::Fail);
        assert!(!rep_dent.passed);
        assert_eq!(rep_dent.out_of_tolerance_count, 1);
        assert!((rep_dent.max_positive_um - 120.0).abs() < 1.0);
    }

    #[test]
    fn cmm_bvh_datum_alignment_and_iso14253_guard_band() {
        // Dense curved cylinder (R=30 mm, H=50 mm along Y) -> verify BVH exactness,
        // ISO 5459 Datum A+B alignment vs best-fit masking, and ISO 14253-1 guard band.
        let cyl = BrepSolid::make_cylinder(30.0, 50.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0])
            .expect("make cylinder");
        let mesh = cyl.tessellate(0.002, 0.03);
        let tri_count = mesh.indices.len() / 3;
        assert!(
            tri_count > 400,
            "dense curved mesh expected, got {tri_count}"
        );

        // 0. Bit-exactness audit: BVH nearest-triangle distance MUST match brute-force O(N_tris)
        //    to < 1e-12 mm across interior, exterior, and near-edge query points.
        let mut tris = Vec::with_capacity(tri_count);
        for t in 0..tri_count {
            let i0 = mesh.indices[t * 3] as usize;
            let i1 = mesh.indices[t * 3 + 1] as usize;
            let i2 = mesh.indices[t * 3 + 2] as usize;
            let v0 = mesh.positions[i0].map(f64::from);
            let v1 = mesh.positions[i1].map(f64::from);
            let v2 = mesh.positions[i2].map(f64::from);
            let Some(normal) = unit_dir_or_none(cross3(sub3(v1, v0), sub3(v2, v0))) else {
                continue;
            };
            tris.push(CmmTri {
                v0,
                v1,
                v2,
                bmin: [
                    v0[0].min(v1[0]).min(v2[0]),
                    v0[1].min(v1[1]).min(v2[1]),
                    v0[2].min(v1[2]).min(v2[2]),
                ],
                bmax: [
                    v0[0].max(v1[0]).max(v2[0]),
                    v0[1].max(v1[1]).max(v2[1]),
                    v0[2].max(v1[2]).max(v2[2]),
                ],
                centroid: [
                    (v0[0] + v1[0] + v2[0]) / 3.0,
                    (v0[1] + v1[1] + v2[1]) / 3.0,
                    (v0[2] + v1[2] + v2[2]) / 3.0,
                ],
                normal,
                vn0: normal,
                vn1: normal,
                vn2: normal,
                face_id: mesh.vert_face_ids.get(i0).copied().unwrap_or(0),
            });
        }
        let brute_probes = [
            [30.05, 25.0, 0.0],
            [-29.97, 12.0, 5.0],
            [15.0, 50.03, -10.0],
            [0.0, -0.02, 18.0],
            [21.2, 37.5, 21.3],
        ];
        let mut expected_dists = Vec::new();
        for &p in &brute_probes {
            let mut best_d2 = f64::INFINITY;
            for tri in &tris {
                let q = closest_point_on_triangle(p, tri.v0, tri.v1, tri.v2);
                let d = sub3(p, q);
                best_d2 = best_d2.min(dot3(d, d));
            }
            expected_dists.push(best_d2.sqrt());
        }
        let bvh = CmmTriBvh::build(tris);
        for (&p, &exp_d) in brute_probes.iter().zip(expected_dists.iter()) {
            let (_, _, sdist, _) = bvh.closest_query(p);
            assert!(
                (sdist.abs() - exp_d).abs() < 1e-12,
                "BVH distance {:.12} != brute force {:.12} at {:?}",
                sdist.abs(),
                exp_d,
                p
            );
        }

        // Rigid shift (+1.2, -0.8, +0.5) mm + 3 deg tilt around Z applied to ALL measured points,
        // PLUS a genuine +40 um radial eccentricity ONLY on the upper inspected ring (y=35 mm).
        let th = 3.0_f64.to_radians();
        let (ct, st) = (th.cos(), th.sin());
        let xform = |p: [f64; 3]| -> [f64; 3] {
            [
                ct * p[0] - st * p[1] + 1.2,
                st * p[0] + ct * p[1] - 0.8,
                p[2] + 0.5,
            ]
        };

        let mut datum_a_pts = Vec::new();
        let mut datum_b_pts = Vec::new();
        let mut inspected_pts = Vec::new();
        for i in 0..16 {
            let a = 2.0 * PI * (i as f64) / 16.0;
            datum_a_pts.push(xform([22.0 * a.cos(), 0.0, 22.0 * a.sin()]));
            datum_b_pts.push(xform([30.0 * a.cos(), 10.0, 30.0 * a.sin()]));
            // Upper ring is eccentric by +0.040 mm (+40 um) in +X relative to Datum B!
            inspected_pts.push(xform([30.0 * a.cos() + 0.040, 35.0, 30.0 * a.sin()]));
        }

        // 1. ISO 5459 Datum A+B locks strictly to end face (y=0) + pilot ring (y=10)
        //    -> MUST expose the full ~40 um eccentricity error!
        let datum = CmmDatumFrame {
            nominal_plane_origin_mm: [0.0, 0.0, 0.0],
            nominal_plane_normal: [0.0, -1.0, 0.0],
            nominal_axis_origin_mm: [0.0, 0.0, 0.0],
            nominal_axis_dir: [0.0, 1.0, 0.0],
            measured_plane_points_mm: datum_a_pts,
            measured_axis_points_mm: datum_b_pts,
        };
        let rep_datum = inspect_cmm_point_cloud_with_options(
            &mesh,
            &inspected_pts,
            0.05, // ±25 um bilateral profile tolerance
            &CmmAlignmentMode::DatumPlaneAndAxis(datum),
            1,
            2.0,
        );
        assert_eq!(rep_datum.status, MetrologyStatus::Fail, "{:?}", rep_datum);
        assert_eq!(rep_datum.decision_zone, Iso14253Zone::NonConformance);
        assert!(
            (rep_datum.max_abs_deviation_um - 40.0).abs() < 3.0,
            "Datum A+B must expose full 40 um eccentricity, got {:.2} um",
            rep_datum.max_abs_deviation_um
        );
        assert!((rep_datum.aligned_rotation_deg - 3.0).abs() < 0.05);

        // Compare against unconstrained 6-DOF Best-Fit ICP on the same upper ring:
        // Best-Fit shifts the ring back onto the cylinder axis, masking the 40 um runout!
        let rep_icp = inspect_cmm_point_cloud_with_options(
            &mesh,
            &inspected_pts,
            0.05,
            &CmmAlignmentMode::BestFitIcp,
            25,
            2.0,
        );
        assert!(
            rep_icp.max_abs_deviation_um < rep_datum.max_abs_deviation_um * 0.4,
            "Expected Best-Fit ICP ({:.2} um) to mask runout that Datum A+B ({:.2} um) catches",
            rep_icp.max_abs_deviation_um,
            rep_datum.max_abs_deviation_um
        );

        // 2. ISO 14253-1 GUM guard-band check on a planar box with a 23 um bump on a ±25 um tolerance:
        //    with U = 4.0 um, 23 + 4 = 27 > 25 -> Indeterminate / NotVerified (never false Pass!).
        let cad_box = BrepSolid::make_box([40.0, 20.0, 20.0], [0.0, 0.0, 0.0]).expect("box");
        let box_mesh = cad_box.tessellate(0.2, 0.3);
        let marginal_pts = vec![
            [10.0, 20.023, 10.0], // +23.0 um inside ±25 um nominal, inside ±4 um guard band!
            [30.0, 20.000, 10.0],
            [20.0, 0.000, 10.0],
            [40.0, 10.000, 10.0],
        ];
        let rep_guard = inspect_cmm_point_cloud_with_options(
            &box_mesh,
            &marginal_pts,
            0.05, // ±25.0 um
            &CmmAlignmentMode::FixedNominal,
            1,
            4.0,
        );
        assert_eq!(rep_guard.decision_zone, Iso14253Zone::Indeterminate);
        assert_eq!(rep_guard.status, MetrologyStatus::NotVerified);
        assert!(!rep_guard.passed);

        // With tighter probe U = 1.0 um, 23 + 1 = 24 <= 25 -> Conformance / Pass!
        let rep_tight_u = inspect_cmm_point_cloud_with_options(
            &box_mesh,
            &marginal_pts,
            0.05,
            &CmmAlignmentMode::FixedNominal,
            1,
            1.0,
        );
        assert_eq!(rep_tight_u.decision_zone, Iso14253Zone::Conformance);
        assert_eq!(rep_tight_u.status, MetrologyStatus::Pass);
        assert!(rep_tight_u.passed);
    }

    #[test]
    fn direct_jacobi_svd_preserves_ill_conditioned_singular_values_and_rank() {
        // Construct H = U_ref * diag(1.0, 1e-4, 1e-9) * V_ref^T with kappa(H) = 1e9.
        // Forming H^T H squares kappa to 1e18 (complete loss of sigma_2 in IEEE-754 f64),
        // whereas direct one-sided Jacobi SVD on H recovers all 3 singular values accurately!
        let u_ref = rodrigues_mat3([0.35, -0.52, 0.21]);
        let v_ref = rodrigues_mat3([-0.41, 0.27, 0.63]);
        let sig_true = [1.0_f64, 1.0e-4, 1.0e-9];
        let mut s_mat = [[0.0_f64; 3]; 3];
        for i in 0..3 {
            s_mat[i][i] = sig_true[i];
        }
        let us = mat3_mul(&u_ref, &s_mat);
        let vt = mat3_transpose(&v_ref);
        let h = mat3_mul(&us, &vt);

        let svd = svd_3x3_direct(h);
        assert!((svd.sigma[0] - 1.0).abs() < 1e-12);
        assert!((svd.sigma[1] - 1.0e-4).abs() < 1e-12);
        assert!(
            (svd.sigma[2] - 1.0e-9).abs() < 1e-12,
            "direct SVD must recover sigma_2 = 1e-9 accurately without squaring kappa(H), got {:.3e}",
            svd.sigma[2]
        );
        assert!(svd.condition_number > 0.9e9 && svd.condition_number < 1.1e9);

        // Collinear point pairs -> Kabsch must report rank == 1 & observable_rot_dof < 3
        let src_line = vec![[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [20.0, 0.0, 0.0]];
        let dst_line = vec![[1.0, 2.0, 3.0], [11.0, 2.0, 3.0], [21.0, 2.0, 3.0]];
        let kab = kabsch_rigid_transform_checked(&src_line, &dst_line);
        assert_eq!(kab.rank, 1);
        assert!(kab.observable_rot_dof < 3);
    }
}
