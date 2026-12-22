//! Dedicated OpenFOAM CFD case generator, KSS coolant jet / annular gap leakage /
//! aerodynamic windage physics analyzer, and live solver runner.
//!
//! Designed for high-speed rotating clamping systems (e.g. Hainbuch TOPlus / Spanntop chucks
//! operating at 40–80 bar KSS coolant pressure and 4 000–12 000 rpm):
//! - Internal KSS flushing bores: incompressible pipe flow with fixed-point Haaland/laminar
//!   Darcy friction factor `f` + minor entrance/exit loss `K = 1.5`.
//! - Bolted-flange / clamping-joint gap leakage: exact annular Poiseuille cubic law (`Q ∝ h³`).
//! - External chuck aerodynamic windage: Bilgen-Boulos / Theodorsen-Regier rotating cylinder
//!   drag torque & power loss in air/mist.
//! - Complete OpenFOAM (`v2312` / `OpenFOAM-11`) steady-state `simpleFoam` + `MRFProperties` +
//!   `snappyHexMesh` case export with real binary STL geometry from OpenCASCADE.

use crate::eval::RebuildOutput;
use crate::tolerance_scan::{defeature_for_simulation, DefeatureConfig};
use crate::{CoreError, PartDocument};
use serde::{Deserialize, Serialize};
use std::f64::consts::PI;
use std::io::Read;
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::time::{Duration, Instant};

// ============================================================================
// 1. Coolant Fluid & OpenFOAM Configuration
// ============================================================================

/// Working fluid properties for internal coolant flushing and sealing gap leakage.
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
pub enum CoolantFluid {
    /// Standard 5% water-miscible CNC cooling emulsion (`995 kg/m³`, `1.2e-6 m²/s`).
    #[default]
    Emulsion5Pct,
    /// Neat mineral/ester cutting oil (`860 kg/m³`, `1.8e-5 m²/s`).
    NeatCuttingOil,
    /// Dry shop compressed air / air-curtain purge (`1.2 kg/m³`, `1.5e-5 m²/s`).
    CompressedAir,
    /// User-defined fluid properties.
    Custom {
        name: String,
        density_kg_m3: f64,
        kinematic_viscosity_m2_s: f64,
    },
}

impl CoolantFluid {
    /// Fluid mass density `ρ` in `kg/m³`.
    pub fn density_kg_m3(&self) -> f64 {
        match self {
            CoolantFluid::Emulsion5Pct => 995.0,
            CoolantFluid::NeatCuttingOil => 860.0,
            CoolantFluid::CompressedAir => 1.2,
            CoolantFluid::Custom { density_kg_m3, .. } => {
                if density_kg_m3.is_finite() && *density_kg_m3 > 0.0 {
                    *density_kg_m3
                } else {
                    995.0
                }
            }
        }
    }

    /// Fluid kinematic viscosity `ν` in `m²/s`.
    pub fn kinematic_viscosity_m2_s(&self) -> f64 {
        match self {
            CoolantFluid::Emulsion5Pct => 1.2e-6,
            CoolantFluid::NeatCuttingOil => 1.8e-5,
            CoolantFluid::CompressedAir => 1.5e-5,
            CoolantFluid::Custom {
                kinematic_viscosity_m2_s,
                ..
            } => {
                if kinematic_viscosity_m2_s.is_finite() && *kinematic_viscosity_m2_s > 0.0 {
                    *kinematic_viscosity_m2_s
                } else {
                    1.2e-6
                }
            }
        }
    }

    /// Fluid dynamic viscosity `μ = ρ · ν` in `Pa·s`.
    pub fn dynamic_viscosity_pa_s(&self) -> f64 {
        self.density_kg_m3() * self.kinematic_viscosity_m2_s()
    }

    /// German display label for engineering reports and UI.
    pub fn label_de(&self) -> String {
        match self {
            CoolantFluid::Emulsion5Pct => "KSS-Emulsion 5 % (995 kg/m³)".to_string(),
            CoolantFluid::NeatCuttingOil => "Schneidöl pur (860 kg/m³)".to_string(),
            CoolantFluid::CompressedAir => "Druckluft / Sperrluft (1,2 kg/m³)".to_string(),
            CoolantFluid::Custom { name, .. } => {
                let trimmed = name.trim();
                let rho = self.density_kg_m3();
                if trimmed.is_empty() {
                    format!("Benutzerdefiniertes Fluid ({rho:.1} kg/m³)")
                } else {
                    format!("{trimmed} ({rho:.1} kg/m³)")
                }
            }
        }
    }
}

fn default_bore_roughness_um() -> f64 {
    3.2
}

/// Complete physical and meshing configuration for OpenFOAM CFD & quick KSS/windage analysis.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct OpenFoamConfig {
    pub case_name: String,
    pub fluid: CoolantFluid,
    pub supply_pressure_bar: f64,
    pub spindle_rpm: f64,
    pub flush_bore_count: u32,
    pub flush_bore_dia_mm: f64,
    pub flush_bore_length_mm: f64,
    /// Absolute internal bore surface roughness `ε` in `µm` (default `3.2 µm` machined steel).
    #[serde(default = "default_bore_roughness_um")]
    pub bore_roughness_um: f64,
    pub outer_diameter_mm: f64,
    pub body_length_mm: f64,
    pub joint_gap_um: f64,
    pub gap_seal_length_mm: f64,
    pub domain_padding_factor: f64,
    pub mesh_base_cells: [u32; 3],
    pub end_time_iters: u32,
    pub auto_defeature: bool,
}

impl Default for OpenFoamConfig {
    fn default() -> Self {
        Self {
            case_name: "hainbuch_kss_cfd".to_string(),
            fluid: CoolantFluid::Emulsion5Pct,
            supply_pressure_bar: 40.0,
            spindle_rpm: 6000.0,
            flush_bore_count: 6,
            flush_bore_dia_mm: 5.0,
            flush_bore_length_mm: 85.0,
            bore_roughness_um: default_bore_roughness_um(),
            outer_diameter_mm: 165.0,
            body_length_mm: 111.0,
            joint_gap_um: 5.0,
            gap_seal_length_mm: 18.0,
            domain_padding_factor: 1.6,
            mesh_base_cells: [28, 28, 28],
            end_time_iters: 300,
            auto_defeature: true,
        }
    }
}

/// Strictly validated OpenFOAM/KSS physical input parameters (guaranteed finite and physically
/// bounded — never silently substituted with hidden fallback constants).
#[derive(Debug, Clone)]
pub struct ValidatedOpenFoamConfig {
    pub fluid_name: String,
    pub rho_kg_m3: f64,
    pub nu_m2_s: f64,
    pub supply_pressure_bar: f64,
    pub spindle_rpm: f64,
    pub flush_bore_count: u32,
    pub flush_bore_dia_mm: f64,
    pub flush_bore_length_mm: f64,
    pub bore_roughness_um: f64,
    pub outer_diameter_mm: f64,
    pub body_length_mm: f64,
    pub joint_gap_um: f64,
    pub gap_seal_length_mm: f64,
}

/// Validates every physical parameter in [`OpenFoamConfig`] without silent fallback substitution.
/// Rejects `NaN`, `Inf`, negative values, or unphysical bore/seal dimensions.
pub fn validate_openfoam_config(cfg: &OpenFoamConfig) -> Result<ValidatedOpenFoamConfig, String> {
    let mut errs: Vec<String> = Vec::new();
    let (rho_kg_m3, nu_m2_s) = match &cfg.fluid {
        CoolantFluid::Custom {
            density_kg_m3,
            kinematic_viscosity_m2_s,
            ..
        } => {
            if !density_kg_m3.is_finite() || *density_kg_m3 <= 0.0 {
                errs.push(format!(
                    "Custom-Fluid Dichte ({density_kg_m3}) muss endlich und > 0 kg/m³ sein"
                ));
            }
            if !kinematic_viscosity_m2_s.is_finite() || *kinematic_viscosity_m2_s <= 0.0 {
                errs.push(format!(
                    "Custom-Fluid Viskosität ({kinematic_viscosity_m2_s}) muss endlich und > 0 m²/s sein"
                ));
            }
            (*density_kg_m3, *kinematic_viscosity_m2_s)
        }
        other => (other.density_kg_m3(), other.kinematic_viscosity_m2_s()),
    };

    if !cfg.supply_pressure_bar.is_finite() || cfg.supply_pressure_bar < 0.0 {
        errs.push(format!(
            "supply_pressure_bar ({}) muss endlich und >= 0 bar sein",
            cfg.supply_pressure_bar
        ));
    }
    if !cfg.spindle_rpm.is_finite() || cfg.spindle_rpm < 0.0 {
        errs.push(format!(
            "spindle_rpm ({}) muss endlich und >= 0 U/min sein",
            cfg.spindle_rpm
        ));
    }
    if cfg.flush_bore_count > 0 {
        if !cfg.flush_bore_dia_mm.is_finite() || cfg.flush_bore_dia_mm <= 0.1 {
            errs.push(format!(
                "flush_bore_dia_mm ({}) muss bei {} Bohrungen endlich und > 0.1 mm sein",
                cfg.flush_bore_dia_mm, cfg.flush_bore_count
            ));
        }
        if !cfg.flush_bore_length_mm.is_finite() || cfg.flush_bore_length_mm <= 0.1 {
            errs.push(format!(
                "flush_bore_length_mm ({}) muss bei {} Bohrungen endlich und > 0.1 mm sein",
                cfg.flush_bore_length_mm, cfg.flush_bore_count
            ));
        }
    }
    if !cfg.bore_roughness_um.is_finite() || cfg.bore_roughness_um < 0.0 {
        errs.push(format!(
            "bore_roughness_um ({}) muss endlich und >= 0 µm sein",
            cfg.bore_roughness_um
        ));
    }
    if !cfg.outer_diameter_mm.is_finite() || cfg.outer_diameter_mm <= 1.0 {
        errs.push(format!(
            "outer_diameter_mm ({}) muss endlich und > 1.0 mm sein",
            cfg.outer_diameter_mm
        ));
    }
    if !cfg.body_length_mm.is_finite() || cfg.body_length_mm <= 1.0 {
        errs.push(format!(
            "body_length_mm ({}) muss endlich und > 1.0 mm sein",
            cfg.body_length_mm
        ));
    }
    if !cfg.joint_gap_um.is_finite() || cfg.joint_gap_um < 0.0 {
        errs.push(format!(
            "joint_gap_um ({}) muss endlich und >= 0 µm sein",
            cfg.joint_gap_um
        ));
    }
    if cfg.joint_gap_um > 0.0
        && (!cfg.gap_seal_length_mm.is_finite() || cfg.gap_seal_length_mm <= 0.1)
    {
        errs.push(format!(
            "gap_seal_length_mm ({}) muss bei Spalt > 0 endlich und > 0.1 mm sein",
            cfg.gap_seal_length_mm
        ));
    }

    if !errs.is_empty() {
        return Err(format!(
            "Ungültige CFD-/KSS-Eingabeparameter: {}",
            errs.join("; ")
        ));
    }

    Ok(ValidatedOpenFoamConfig {
        fluid_name: cfg.fluid.label_de(),
        rho_kg_m3,
        nu_m2_s,
        supply_pressure_bar: cfg.supply_pressure_bar,
        spindle_rpm: cfg.spindle_rpm,
        flush_bore_count: cfg.flush_bore_count,
        flush_bore_dia_mm: if cfg.flush_bore_count > 0 {
            cfg.flush_bore_dia_mm
        } else {
            cfg.flush_bore_dia_mm.max(0.1)
        },
        flush_bore_length_mm: if cfg.flush_bore_count > 0 {
            cfg.flush_bore_length_mm
        } else {
            cfg.flush_bore_length_mm.max(0.1)
        },
        bore_roughness_um: cfg.bore_roughness_um,
        outer_diameter_mm: cfg.outer_diameter_mm,
        body_length_mm: cfg.body_length_mm,
        joint_gap_um: cfg.joint_gap_um,
        gap_seal_length_mm: if cfg.joint_gap_um > 0.0 {
            cfg.gap_seal_length_mm
        } else {
            cfg.gap_seal_length_mm.max(0.1)
        },
    })
}

// ============================================================================
// 2. Geometry-Driven Config Inference from PartDocument
// ============================================================================

#[derive(Debug, Clone)]
struct DetectedBoreGroup {
    axis_origin: [f64; 3],
    axis_dir: [f64; 3],
    radius_mm: f64,
    min_proj: f64,
    max_proj: f64,
    total_area_mm2: f64,
}

/// Infers realistic OpenFOAM CFD dimensions and coolant/flushing bore counts directly from a
/// rebuilt `PartDocument` B-Rep (`mass_props` bounding box + internal cylindrical faces with
/// `radius_mm` in `1.0..=8.0 mm`).
pub fn infer_openfoam_config_from_part(
    doc: &PartDocument,
    build: Option<&RebuildOutput>,
) -> OpenFoamConfig {
    let mut cfg = OpenFoamConfig::default();
    let safe = sanitize_case_identifier(&doc.name);
    if !safe.is_empty() {
        cfg.case_name = format!("{safe}_cfd");
    }

    let owned_build;
    let out = match build {
        Some(b) => b,
        None => {
            owned_build = doc.rebuild(0.3);
            &owned_build
        }
    };

    let mp = &out.mass_props;
    let dx = (mp.bbox_max[0] - mp.bbox_min[0]).abs();
    let dy = (mp.bbox_max[1] - mp.bbox_min[1]).abs();
    let dz = (mp.bbox_max[2] - mp.bbox_min[2]).abs();
    let outer_d = dx.max(dz);
    if outer_d.is_finite() && outer_d > 1.0 {
        cfg.outer_diameter_mm = outer_d;
    }
    if dy.is_finite() && dy > 1.0 {
        cfg.body_length_mm = dy;
        cfg.flush_bore_length_mm = (dy * 0.75).clamp(dy.min(12.0), dy);
    }

    // Group coaxial internal cylindrical faces (r in 1.0..=8.0 mm -> Ø2..16 mm flush/coolant bores)
    // so split half-cylinders on the same axis count as a single physical bore.
    let mut bores: Vec<DetectedBoreGroup> = Vec::new();
    for face in &out.mesh.faces {
        if !face.is_cylindrical || !face.is_internal {
            continue;
        }
        if !face.radius_mm.is_finite() || !(1.0..=8.0).contains(&face.radius_mm) {
            continue;
        }
        if !face.area_mm2.is_finite() || face.area_mm2 < 5.0 {
            continue;
        }
        let Some(dir) = normalize3([
            f64::from(face.normal[0]),
            f64::from(face.normal[1]),
            f64::from(face.normal[2]),
        ]) else {
            continue;
        };
        let orig = [
            f64::from(face.axis_origin[0]),
            f64::from(face.axis_origin[1]),
            f64::from(face.axis_origin[2]),
        ];
        if !orig.iter().all(|v| v.is_finite()) {
            continue;
        }

        let (p_min, p_max) = project_bbox_onto_dir(
            [
                f64::from(face.bbox_min[0]),
                f64::from(face.bbox_min[1]),
                f64::from(face.bbox_min[2]),
            ],
            [
                f64::from(face.bbox_max[0]),
                f64::from(face.bbox_max[1]),
                f64::from(face.bbox_max[2]),
            ],
            dir,
        );

        let mut merged = false;
        for grp in &mut bores {
            let align = dot3(grp.axis_dir, dir).abs();
            let rad_close = (grp.radius_mm - face.radius_mm).abs() <= 0.2;
            let axis_dist = point_to_line_dist(orig, grp.axis_origin, grp.axis_dir);
            if align > 0.985 && rad_close && axis_dist <= 0.5 {
                let (gp_min, gp_max) = project_bbox_onto_dir(
                    [
                        f64::from(face.bbox_min[0]),
                        f64::from(face.bbox_min[1]),
                        f64::from(face.bbox_min[2]),
                    ],
                    [
                        f64::from(face.bbox_max[0]),
                        f64::from(face.bbox_max[1]),
                        f64::from(face.bbox_max[2]),
                    ],
                    grp.axis_dir,
                );
                grp.min_proj = grp.min_proj.min(gp_min);
                grp.max_proj = grp.max_proj.max(gp_max);
                grp.total_area_mm2 += face.area_mm2;
                merged = true;
                break;
            }
        }
        if !merged {
            bores.push(DetectedBoreGroup {
                axis_origin: orig,
                axis_dir: dir,
                radius_mm: face.radius_mm,
                min_proj: p_min,
                max_proj: p_max,
                total_area_mm2: face.area_mm2,
            });
        }
    }

    if !bores.is_empty() {
        // Cluster detected bores by diameter (±0.25 mm) and prefer the largest symmetric group
        // (e.g. 6x Ø5 mm KSS channels over isolated radial set-screws).
        let mut best_cluster: Vec<&DetectedBoreGroup> = Vec::new();
        for seed in &bores {
            let cluster: Vec<&DetectedBoreGroup> = bores
                .iter()
                .filter(|b| (b.radius_mm - seed.radius_mm).abs() <= 0.15)
                .collect();
            let better = cluster.len() > best_cluster.len()
                || (cluster.len() == best_cluster.len()
                    && cluster.first().map(|b| b.radius_mm).unwrap_or(f64::MAX)
                        < best_cluster
                            .first()
                            .map(|b| b.radius_mm)
                            .unwrap_or(f64::MAX));
            if better {
                best_cluster = cluster;
            }
        }

        let selected: Vec<&DetectedBoreGroup> = if best_cluster.len() >= 2 {
            best_cluster
        } else {
            bores.iter().collect()
        };

        let count = selected.len() as u32;
        let mean_dia = selected.iter().map(|b| 2.0 * b.radius_mm).sum::<f64>() / (count as f64);
        let mean_len = selected
            .iter()
            .map(|b| {
                let span = (b.max_proj - b.min_proj).abs();
                let area_len = b.total_area_mm2 / (2.0 * PI * b.radius_mm.max(0.5));
                if span > 1.0 {
                    span
                } else {
                    area_len
                }
            })
            .sum::<f64>()
            / (count as f64);

        cfg.flush_bore_count = count.max(1);
        cfg.flush_bore_dia_mm = mean_dia.clamp(2.0, 16.0);
        cfg.flush_bore_length_mm = mean_len.clamp(5.0, cfg.body_length_mm.max(10.0));
    }

    cfg
}

// ============================================================================
// 3. Analytical KSS Pipe Flow, Poiseuille Gap Leakage & Rotating Windage
// ============================================================================

/// Instant analytical CFD assessment of KSS flushing jets, gap leakage, and chuck windage.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct OpenFoamQuickResult {
    pub fluid_name: String,
    pub supply_pressure_bar: f64,
    pub spindle_rpm: f64,
    pub reynolds_bore: f64,
    pub flow_regime: String,
    pub jet_velocity_m_s: f64,
    pub total_flow_l_min: f64,
    pub pressure_drop_bar: f64,
    pub outlet_pressure_bar: f64,
    /// Pipe wall Darcy-Weisbach friction pressure loss (`f * L/D * 0.5 * rho * v^2`) in `bar`.
    #[serde(default)]
    pub friction_loss_bar: f64,
    /// Bore entrance minor loss (`K_entrance * 0.5 * rho * v^2`) in `bar`.
    #[serde(default)]
    pub entrance_loss_bar: f64,
    /// Exit jet kinetic/dynamic pressure (`K_exit * 0.5 * rho * v^2`) in `bar`.
    #[serde(default)]
    pub exit_jet_dynamic_pressure_bar: f64,
    /// Total consistent hydraulic balance `friction + entrance + exit_jet_dynamic == supply_pressure_bar`.
    #[serde(default)]
    pub total_loss_balance_bar: f64,
    /// Relative energy-balance closure error `|total_loss_balance_bar - supply_pressure_bar| / supply_pressure_bar`.
    #[serde(default)]
    pub energy_balance_error_rel: f64,
    /// `true` iff hydraulic energy balance closes within `1e-4` relative tolerance and all physical rates are finite.
    #[serde(default)]
    pub conservation_passed: bool,
    pub gap_leakage_ml_min: f64,
    pub chip_ingress_risk: bool,
    pub windage_power_loss_w: f64,
    pub windage_torque_nm: f64,
    pub chip_evacuation_score: f64,
    /// `true` if any invalid input parameter had to be substituted with a fallback default
    /// (always `false` for [`compute_kss_windage_analysis_strict`]).
    #[serde(default)]
    pub used_fallback_defaults: bool,
    /// Explicit input-validation warnings (empty when all inputs passed strict validation).
    #[serde(default)]
    pub input_warnings: Vec<String>,
    pub verdict_de: String,
    pub recommendations_de: Vec<String>,
}

/// Strictly validates [`OpenFoamConfig`] and computes incompressible KSS pipe flow, annular
/// Poiseuille gap leakage, and rotating windage WITHOUT silent fallback parameter substitution.
/// Use this for MCP, optimization, case export, and engineering verification.
pub fn compute_kss_windage_analysis_strict(
    cfg: &OpenFoamConfig,
) -> Result<OpenFoamQuickResult, String> {
    let valid = validate_openfoam_config(cfg)?;
    Ok(compute_kss_windage_from_validated(
        &valid,
        false,
        Vec::new(),
    ))
}

/// Lenient preview wrapper for interactive UI sliders: validates inputs first and, only if an
/// input is invalid/out-of-range, explicitly records `used_fallback_defaults = true` and populates
/// `input_warnings` so substituted assumptions are NEVER hidden from the engineer.
pub fn compute_kss_windage_analysis(cfg: &OpenFoamConfig) -> OpenFoamQuickResult {
    if let Ok(valid) = validate_openfoam_config(cfg) {
        return compute_kss_windage_from_validated(&valid, false, Vec::new());
    }

    let mut input_warnings = Vec::new();
    let supply_pressure_bar =
        if cfg.supply_pressure_bar.is_finite() && cfg.supply_pressure_bar >= 0.0 {
            cfg.supply_pressure_bar
        } else {
            input_warnings.push(format!(
                "Ersatzwert verwendet: supply_pressure_bar ({}) -> 0.0 bar",
                cfg.supply_pressure_bar
            ));
            0.0
        };
    let spindle_rpm = if cfg.spindle_rpm.is_finite() && cfg.spindle_rpm >= 0.0 {
        cfg.spindle_rpm
    } else {
        input_warnings.push(format!(
            "Ersatzwert verwendet: spindle_rpm ({}) -> 0.0 U/min",
            cfg.spindle_rpm
        ));
        0.0
    };
    let flush_bore_dia_mm = if cfg.flush_bore_dia_mm.is_finite() && cfg.flush_bore_dia_mm > 0.1 {
        cfg.flush_bore_dia_mm
    } else {
        if cfg.flush_bore_count > 0 {
            input_warnings.push(format!(
                "Ersatzwert verwendet: flush_bore_dia_mm ({}) -> 5.0 mm (starker d⁴-Einfluss!)",
                cfg.flush_bore_dia_mm
            ));
        }
        5.0
    };
    let flush_bore_length_mm =
        if cfg.flush_bore_length_mm.is_finite() && cfg.flush_bore_length_mm > 0.1 {
            cfg.flush_bore_length_mm
        } else {
            if cfg.flush_bore_count > 0 {
                input_warnings.push(format!(
                    "Ersatzwert verwendet: flush_bore_length_mm ({}) -> 85.0 mm",
                    cfg.flush_bore_length_mm
                ));
            }
            85.0
        };
    let bore_roughness_um = if cfg.bore_roughness_um.is_finite() && cfg.bore_roughness_um >= 0.0 {
        cfg.bore_roughness_um
    } else {
        input_warnings.push(format!(
            "Ersatzwert verwendet: bore_roughness_um ({}) -> 3.2 µm",
            cfg.bore_roughness_um
        ));
        3.2
    };
    let outer_diameter_mm = if cfg.outer_diameter_mm.is_finite() && cfg.outer_diameter_mm > 1.0 {
        cfg.outer_diameter_mm
    } else {
        input_warnings.push(format!(
            "Ersatzwert verwendet: outer_diameter_mm ({}) -> 165.0 mm",
            cfg.outer_diameter_mm
        ));
        165.0
    };
    let body_length_mm = if cfg.body_length_mm.is_finite() && cfg.body_length_mm > 1.0 {
        cfg.body_length_mm
    } else {
        input_warnings.push(format!(
            "Ersatzwert verwendet: body_length_mm ({}) -> 111.0 mm",
            cfg.body_length_mm
        ));
        111.0
    };
    let joint_gap_um = if cfg.joint_gap_um.is_finite() && cfg.joint_gap_um >= 0.0 {
        cfg.joint_gap_um
    } else {
        input_warnings.push(format!(
            "Ersatzwert verwendet: joint_gap_um ({}) -> 0.0 µm",
            cfg.joint_gap_um
        ));
        0.0
    };
    let gap_seal_length_mm = if cfg.gap_seal_length_mm.is_finite() && cfg.gap_seal_length_mm > 0.1 {
        cfg.gap_seal_length_mm
    } else {
        if joint_gap_um > 0.0 {
            input_warnings.push(format!(
                "Ersatzwert verwendet: gap_seal_length_mm ({}) -> 18.0 mm",
                cfg.gap_seal_length_mm
            ));
        }
        18.0
    };

    if let CoolantFluid::Custom {
        density_kg_m3,
        kinematic_viscosity_m2_s,
        ..
    } = &cfg.fluid
    {
        if !density_kg_m3.is_finite() || *density_kg_m3 <= 0.0 {
            input_warnings.push(format!(
                "Ersatzwert verwendet: custom fluid density_kg_m3 ({density_kg_m3}) -> 995.0 kg/m³"
            ));
        }
        if !kinematic_viscosity_m2_s.is_finite() || *kinematic_viscosity_m2_s <= 0.0 {
            input_warnings.push(format!(
                "Ersatzwert verwendet: custom fluid kinematic_viscosity_m2_s ({kinematic_viscosity_m2_s}) -> 1.2e-6 m²/s"
            ));
        }
    }

    let valid = ValidatedOpenFoamConfig {
        fluid_name: cfg.fluid.label_de(),
        rho_kg_m3: cfg.fluid.density_kg_m3().max(1e-3),
        nu_m2_s: cfg.fluid.kinematic_viscosity_m2_s().max(1e-12),
        supply_pressure_bar,
        spindle_rpm,
        flush_bore_count: cfg.flush_bore_count,
        flush_bore_dia_mm,
        flush_bore_length_mm,
        bore_roughness_um,
        outer_diameter_mm,
        body_length_mm,
        joint_gap_um,
        gap_seal_length_mm,
    };
    compute_kss_windage_from_validated(&valid, !input_warnings.is_empty(), input_warnings)
}

fn compute_kss_windage_from_validated(
    vcfg: &ValidatedOpenFoamConfig,
    used_fallback_defaults: bool,
    input_warnings: Vec<String>,
) -> OpenFoamQuickResult {
    let rho = vcfg.rho_kg_m3;
    let nu = vcfg.nu_m2_s;
    let mu = rho * nu;

    let supply_pressure_bar = vcfg.supply_pressure_bar;
    let dp_pa = supply_pressure_bar * 1.0e5;

    let spindle_rpm = vcfg.spindle_rpm;
    let omega = 2.0 * PI * spindle_rpm / 60.0;

    let bore_count = vcfg.flush_bore_count;
    let d_m = vcfg.flush_bore_dia_mm * 1.0e-3;
    let l_m = vcfg.flush_bore_length_mm * 1.0e-3;
    let l_over_d = l_m / d_m;

    let rel_roughness = ((vcfg.bore_roughness_um * 1.0e-6) / d_m).clamp(1.0e-6, 0.05);
    // K_total = K_entrance (0.5) + K_exit_jet (1.0) = 1.5
    const K_ENTRANCE: f64 = 0.5;
    const K_TOTAL: f64 = 1.5;

    // 1. Fixed-point solution of Δp = (f(Re) * L/D + K_TOTAL) * 0.5 * ρ * v²
    let (jet_velocity_m_s, reynolds_bore, f_darcy) = if dp_pa <= 0.0 || bore_count == 0 {
        (0.0, 0.0, 0.0)
    } else {
        let mut v = (2.0 * dp_pa / (rho * (0.025 * l_over_d + K_TOTAL))).sqrt();
        let mut re = v * d_m / nu;
        let mut f = darcy_friction_factor(re, rel_roughness);
        for _ in 0..80 {
            re = (v * d_m / nu).max(1.0e-9);
            f = darcy_friction_factor(re, rel_roughness);
            let denom = rho * (f * l_over_d + K_TOTAL);
            let v_new = (2.0 * dp_pa / denom).sqrt();
            let err = (v_new - v).abs();
            v = 0.5 * v + 0.5 * v_new;
            if err <= 1.0e-10 * v.max(1.0) {
                re = v * d_m / nu;
                f = darcy_friction_factor(re, rel_roughness);
                break;
            }
        }
        (v, re, f)
    };

    let flow_regime = if reynolds_bore <= 1.0e-6 {
        "Kein Durchfluss".to_string()
    } else if reynolds_bore < 2300.0 {
        "Laminar (Re < 2300)".to_string()
    } else if reynolds_bore < 4000.0 {
        "Übergangsbereich (2300 ≤ Re < 4000)".to_string()
    } else {
        "Turbulent (Re ≥ 4000)".to_string()
    };

    let bore_area_m2 = 0.25 * PI * d_m * d_m;
    let total_flow_m3_s = if bore_count == 0 || jet_velocity_m_s == 0.0 {
        0.0
    } else {
        (bore_count as f64) * bore_area_m2 * jet_velocity_m_s
    };
    let total_flow_l_min = total_flow_m3_s * 60_000.0;

    // Consistent hydraulic energy balance from UNCLAMPED physical loss terms so conservation
    // violations are NEVER masked by cascading `.min(supply_pressure_bar)` clamps!
    // supply_pressure_bar == friction_loss_bar + entrance_loss_bar + exit_jet_dynamic_pressure_bar
    // where K_TOTAL = K_ENTRANCE (0.5) + K_EXIT (1.0) = 1.5.
    const K_EXIT: f64 = 1.0;
    let q_dyn_pa = 0.5 * rho * jet_velocity_m_s * jet_velocity_m_s;
    let raw_friction_loss_bar = f_darcy * l_over_d * q_dyn_pa * 1.0e-5;
    let raw_entrance_loss_bar = K_ENTRANCE * q_dyn_pa * 1.0e-5;
    let raw_exit_jet_bar = K_EXIT * q_dyn_pa * 1.0e-5;
    let total_loss_balance_bar = raw_friction_loss_bar + raw_entrance_loss_bar + raw_exit_jet_bar;
    let friction_loss_bar = raw_friction_loss_bar.max(0.0);
    let entrance_loss_bar = raw_entrance_loss_bar.max(0.0);
    let pressure_drop_bar = friction_loss_bar + entrance_loss_bar;
    let exit_jet_dynamic_pressure_bar = raw_exit_jet_bar.max(0.0);
    let outlet_pressure_bar = (supply_pressure_bar - pressure_drop_bar).max(0.0);
    let energy_balance_error_rel = if supply_pressure_bar > 1e-9 && bore_count > 0 {
        (total_loss_balance_bar - supply_pressure_bar).abs() / supply_pressure_bar
    } else {
        0.0
    };
    let conservation_passed = energy_balance_error_rel.is_finite()
        && energy_balance_error_rel <= 1.0e-4
        && total_flow_l_min.is_finite()
        && jet_velocity_m_s.is_finite();

    // 2. Exact annular Poiseuille gap leakage: Q_leak = (π * D_seal * h³ * Δp) / (12 * μ * L_seal)
    // Strictly obeys the cubic h³ law (3x gap -> exactly 27x leakage).
    let outer_d_m = vcfg.outer_diameter_mm * 1.0e-3;
    let body_l_m = vcfg.body_length_mm * 1.0e-3;
    let d_seal_m = 0.72 * outer_d_m;
    let joint_gap_um = vcfg.joint_gap_um;
    let h_m = joint_gap_um * 1.0e-6;
    let l_seal_m = vcfg.gap_seal_length_mm * 1.0e-3;
    let q_leak_m3_s = (PI * d_seal_m * h_m * h_m * h_m * dp_pa) / (12.0 * mu * l_seal_m);
    let gap_leakage_ml_min = q_leak_m3_s * 6.0e7;
    let chip_ingress_risk = joint_gap_um > 10.0 || gap_leakage_ml_min > 50.0;

    // 3. Rotating cylinder aerodynamic windage in air/mist environment (ρ_air = 1.2, ν_air = 1.5e-5)
    const RHO_AIR: f64 = 1.2;
    const NU_AIR: f64 = 1.5e-5;
    let r_outer = 0.5 * outer_d_m;
    let re_theta = omega * r_outer * r_outer / NU_AIR;
    let c_m = if re_theta <= 1.0e-9 {
        0.0
    } else {
        // Continuous laminar-to-turbulent Bilgen-Boulos / Theodorsen-Regier torque coefficient
        let c_m_lam = 1.935 * re_theta.powf(-0.5);
        let c_m_turb = 0.073 * re_theta.powf(-0.2);
        c_m_lam.max(c_m_turb)
    };
    // T = 0.5 * C_m * rho * omega^2 * r^5 * (2*pi*L/r + 1) [N*m]
    // (cylinder wall shear torque: 0.5*C_m*rho*(omega*r)^2 * (2*pi*r*L) * r + end-face disk torque)
    let windage_torque_nm = 0.5
        * c_m
        * RHO_AIR
        * omega
        * omega
        * r_outer.powi(5)
        * (2.0 * PI * body_l_m / r_outer + 1.0);
    let windage_power_loss_w = windage_torque_nm * omega;

    // 4. Chip evacuation score (0..100) & actionable German engineering recommendations
    let vel_pts = if jet_velocity_m_s >= 30.0 {
        55.0
    } else if jet_velocity_m_s >= 15.0 {
        35.0 + 20.0 * (jet_velocity_m_s - 15.0) / 15.0
    } else {
        35.0 * (jet_velocity_m_s / 15.0).clamp(0.0, 1.0)
    };
    let flow_pts = 25.0 * (total_flow_l_min / 20.0).clamp(0.0, 1.0);
    let seal_pts = if !chip_ingress_risk {
        20.0
    } else if joint_gap_um <= 15.0 && gap_leakage_ml_min <= 200.0 {
        8.0
    } else {
        0.0
    };
    let windage_penalty = if windage_power_loss_w > 1500.0 {
        ((windage_power_loss_w - 1500.0) / 150.0).min(10.0)
    } else {
        0.0
    };
    let chip_evacuation_score = (vel_pts + flow_pts + seal_pts - windage_penalty).clamp(0.0, 100.0);

    let mut recommendations_de: Vec<String> = Vec::new();
    if chip_ingress_risk {
        recommendations_de.push(format!(
            "Spaltklaffen ({:.1} µm → {:.1} ml/min Leckage, kubisches h³-Gesetz): Flansch-Schraubenvorspannung erhöhen oder Dichtlippe/O-Ring vorsehen, um Späne- und KSS-Eintritt zu verhindern.",
            joint_gap_um, gap_leakage_ml_min
        ));
    }
    if jet_velocity_m_s < 15.0 {
        recommendations_de.push(format!(
            "Strahlgeschwindigkeit ({jet_velocity_m_s:.1} m/s) unter Zielwert ≥ 15 m/s: KSS-Versorgungsdruck erhöhen oder Düsen-/Spülbohrungsdurchmesser reduzieren."
        ));
    } else if jet_velocity_m_s < 30.0 {
        recommendations_de.push(format!(
            "Strahlgeschwindigkeit ({jet_velocity_m_s:.1} m/s) gut; für schwere Langspan-Abfuhr (≥ 30 m/s) KSS-Druck auf ≥ 40 bar anheben."
        ));
    }
    if total_flow_l_min < 15.0 {
        recommendations_de.push(format!(
            "Gesamtvolumenstrom ({total_flow_l_min:.1} l/min) gering: zusätzliche Spülkanäle (z. B. 6× Ø5 mm) am Umfang anordnen."
        ));
    }
    if windage_power_loss_w > 500.0 {
        recommendations_de.push(format!(
            "Hohe aerodynamische Ventilationsverluste ({windage_power_loss_w:.0} W / {windage_torque_nm:.2} Nm bei {spindle_rpm:.0} rpm): Außenkontur glätten und Schraubenköpfe bündig versenken."
        ));
    }
    if recommendations_de.is_empty() {
        recommendations_de.push(format!(
            "KSS-Auslegung optimal: {jet_velocity_m_s:.1} m/s Strahlgeschwindigkeit, {total_flow_l_min:.1} l/min Durchfluss und dichter Fügespalt ({gap_leakage_ml_min:.1} ml/min)."
        ));
    }

    let verdict_de = if chip_ingress_risk {
        format!(
            "KRITISCH (Score {chip_evacuation_score:.0}/100): Späne-/KSS-Eintrittsrisiko am Fügespalt ({:.1} µm, {gap_leakage_ml_min:.1} ml/min).",
            joint_gap_um
        )
    } else if chip_evacuation_score >= 80.0 {
        format!(
            "EXZELLENT (Score {chip_evacuation_score:.0}/100): Sichere Spanabfuhr ({jet_velocity_m_s:.1} m/s) bei dichtem Flansch ({gap_leakage_ml_min:.1} ml/min) und {windage_power_loss_w:.0} W Windage."
        )
    } else if chip_evacuation_score >= 55.0 {
        format!(
            "GUT (Score {chip_evacuation_score:.0}/100): Ausreichende Spülwirkung ({jet_velocity_m_s:.1} m/s), Optimierungspotenzial vorhanden."
        )
    } else {
        format!(
            "UNZUREICHEND (Score {chip_evacuation_score:.0}/100): Spülleistung zu niedrig ({jet_velocity_m_s:.1} m/s, {total_flow_l_min:.1} l/min)."
        )
    };

    OpenFoamQuickResult {
        fluid_name: vcfg.fluid_name.clone(),
        supply_pressure_bar,
        spindle_rpm,
        reynolds_bore,
        flow_regime,
        jet_velocity_m_s,
        total_flow_l_min,
        pressure_drop_bar,
        outlet_pressure_bar,
        friction_loss_bar,
        entrance_loss_bar,
        exit_jet_dynamic_pressure_bar,
        total_loss_balance_bar,
        energy_balance_error_rel,
        conservation_passed,
        gap_leakage_ml_min,
        chip_ingress_risk,
        windage_power_loss_w,
        windage_torque_nm,
        chip_evacuation_score,
        used_fallback_defaults,
        input_warnings,
        verdict_de,
        recommendations_de,
    }
}

/// Computes the Darcy-Weisbach friction factor `f` using exact Hagen-Poiseuille (`64/Re`) in the
/// laminar regime (`Re < 2300`), Haaland's explicit Colebrook-White approximation for turbulent
/// flow (`Re >= 4000`), and linear blending in the transition band `2300..4000`.
fn darcy_friction_factor(re: f64, rel_roughness: f64) -> f64 {
    if re <= 1.0e-6 {
        return 64.0 / 1.0e-6;
    }
    if re < 2300.0 {
        return 64.0 / re;
    }
    let haaland = |r: f64| -> f64 {
        let term = (rel_roughness / 3.7).powf(1.11) + 6.9 / r;
        let inv_sqrt_f = -1.8 * term.max(1.0e-18).log10();
        1.0 / (inv_sqrt_f * inv_sqrt_f)
    };
    if re >= 4000.0 {
        haaland(re)
    } else {
        let t = (re - 2300.0) / 1700.0;
        let f_lam = 64.0 / 2300.0;
        let f_turb = haaland(4000.0);
        f_lam * (1.0 - t) + f_turb * t
    }
}

// ============================================================================
// 4. Complete OpenFOAM (v2312 / OpenFOAM-11) Case Tree Exporter
// ============================================================================

/// Summary report returned after exporting a complete OpenFOAM case tree + binary STL.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct OpenFoamExportReport {
    pub case_dir: String,
    pub stl_path: String,
    pub files_written: Vec<String>,
    pub stl_triangle_count: usize,
    pub omega_rad_s: f64,
    /// Explicit physical modeling scope of the exported OpenFOAM mesh vs. analytical KSS model.
    #[serde(default)]
    pub domain_scope: String,
    /// Whether an active MRF cellZone (`rotorZone`) is enabled in `constant/MRFProperties`.
    #[serde(default)]
    pub mrf_zone_generated: bool,
    pub quick_analysis: OpenFoamQuickResult,
}

/// Exports a syntactically valid, solver-ready OpenFOAM (`v2312` / `OpenFOAM-11`) steady-state
/// rotating-chuck CFD case tree with binary STL surface geometry extracted from `doc`.
pub fn export_openfoam_case(
    doc: &PartDocument,
    cfg: &OpenFoamConfig,
    case_dir: &Path,
) -> Result<OpenFoamExportReport, CoreError> {
    let working_doc = if cfg.auto_defeature {
        let (def, _rep) = defeature_for_simulation(doc, &DefeatureConfig::default(), false);
        def
    } else {
        doc.clone()
    };

    let rebuild = working_doc.rebuild(0.3);
    let solid = rebuild.solid.as_ref().ok_or_else(|| {
        CoreError::InvalidDocument(
            "OpenFOAM-Export fehlgeschlagen: Bauteil erzeugt keinen gültigen B-Rep-Festkörper."
                .into(),
        )
    })?;

    let safe_name = {
        let s = sanitize_case_identifier(&cfg.case_name);
        if s.is_empty() {
            let d = sanitize_case_identifier(&doc.name);
            if d.is_empty() {
                "hainbuch_part".to_string()
            } else {
                d
            }
        } else {
            s
        }
    };

    // Validate config strictly BEFORE creating directories or exporting STL files so invalid
    // configs never leave partial case artifacts on disk.
    let quick_analysis =
        compute_kss_windage_analysis_strict(cfg).map_err(CoreError::InvalidDocument)?;

    let dir_0 = case_dir.join("0");
    let dir_const = case_dir.join("constant");
    let dir_tri = dir_const.join("triSurface");
    let dir_sys = case_dir.join("system");
    std::fs::create_dir_all(&dir_0)?;
    std::fs::create_dir_all(&dir_tri)?;
    std::fs::create_dir_all(&dir_sys)?;

    let stl_filename = format!("{safe_name}.stl");
    let stl_path = dir_tri.join(&stl_filename);
    solid.export_stl(&stl_path, 0.12)?;
    // OpenCASCADE exports STL vertices in mm, whereas OpenFOAM blockMesh (`convertToMeters 0.001`),
    // snappyHexMesh (`locationInMesh`), and 0/U (`origin`) operate in SI meters. Scale STL in place
    // by 1e-3 so snappyHexMesh intersects the exact chuck surface.
    let stl_triangle_count = scale_stl_mm_to_meters(&stl_path)?;
    let mp = solid.mass_properties();
    let pad = if cfg.domain_padding_factor.is_finite() {
        cfg.domain_padding_factor.clamp(1.15, 5.0)
    } else {
        1.6
    };

    let mut dom_min = [0.0_f64; 3];
    let mut dom_max = [0.0_f64; 3];
    let mut center_mm = [0.0_f64; 3];
    for i in 0..3 {
        let lo = mp.bbox_min[i];
        let hi = mp.bbox_max[i];
        let mid = 0.5 * (lo + hi);
        let half = (0.5 * (hi - lo)).max(5.0);
        center_mm[i] = mid;
        dom_min[i] = mid - half * pad;
        dom_max[i] = mid + half * pad;
    }

    let center_m = [
        center_mm[0] * 1.0e-3,
        center_mm[1] * 1.0e-3,
        center_mm[2] * 1.0e-3,
    ];
    let loc_in_mesh_m = [
        (dom_min[0] + 0.05 * (dom_max[0] - dom_min[0])) * 1.0e-3,
        (dom_min[1] + 0.05 * (dom_max[1] - dom_min[1])) * 1.0e-3,
        (dom_min[2] + 0.05 * (dom_max[2] - dom_min[2])) * 1.0e-3,
    ];

    let rpm_clean = if cfg.spindle_rpm.is_finite() {
        cfg.spindle_rpm.max(0.0)
    } else {
        0.0
    };
    let omega_rad_s = 2.0 * PI * rpm_clean / 60.0;
    let rho = cfg.fluid.density_kg_m3().max(1e-3);
    let nu = cfg.fluid.kinematic_viscosity_m2_s().max(1e-12);

    let u_in = quick_analysis.jet_velocity_m_s.max(0.1);
    // Standard 5% inlet turbulence intensity & hydraulic diameter length scale
    let turb_i = 0.05;
    let k_in = (1.5 * (turb_i * u_in).powi(2)).max(1.0e-4);
    let d_hyd_m = (cfg.flush_bore_dia_mm.max(1.0)) * 1.0e-3;
    let l_turb = (0.07 * d_hyd_m).max(1.0e-4);
    let omega_turb_in = (k_in.sqrt() / (0.09_f64.powf(0.25) * l_turb)).max(1.0);

    let nx = cfg.mesh_base_cells[0].clamp(8, 256);
    let ny = cfg.mesh_base_cells[1].clamp(8, 256);
    let nz = cfg.mesh_base_cells[2].clamp(8, 256);
    let end_iters = cfg.end_time_iters.clamp(10, 50_000);

    let mut files_written: Vec<String> = vec![stl_path.to_string_lossy().to_string()];

    let mut write_case_file = |rel: &str, content: String| -> Result<PathBuf, CoreError> {
        let p = case_dir.join(rel);
        std::fs::write(&p, content)?;
        files_written.push(p.to_string_lossy().to_string());
        Ok(p)
    };

    // --- 0/ field files ---
    write_case_file(
        "0/U",
        format!(
            r#"FoamFile
{{
    version     2.0;
    format      ascii;
    class       volVectorField;
    location    "0";
    object      U;
}}

dimensions      [0 1 -1 0 0 0 0];

internalField   uniform (0 {u_in:.6} 0);

boundaryField
{{
    inlet
    {{
        type            fixedValue;
        value           uniform (0 {u_in:.6} 0);
    }}
    outlet
    {{
        type            inletOutlet;
        inletValue      uniform (0 0 0);
        value           uniform (0 {u_in:.6} 0);
    }}
    outerWalls
    {{
        type            slip;
    }}
    chuckWall
    {{
        type            rotatingWallVelocity;
        origin          ({:.6} {:.6} {:.6});
        axis            (0 1 0);
        omega           constant {omega_rad_s:.6};
    }}
}}
"#,
            center_m[0], center_m[1], center_m[2]
        ),
    )?;

    write_case_file(
        "0/p",
        r#"FoamFile
{
    version     2.0;
    format      ascii;
    class       volScalarField;
    location    "0";
    object      p;
}

dimensions      [0 2 -2 0 0 0 0];

internalField   uniform 0;

boundaryField
{
    inlet
    {
        type            zeroGradient;
    }
    outlet
    {
        type            fixedValue;
        value           uniform 0;
    }
    outerWalls
    {
        type            zeroGradient;
    }
    chuckWall
    {
        type            zeroGradient;
    }
}
"#
        .to_string(),
    )?;

    write_case_file(
        "0/k",
        format!(
            r#"FoamFile
{{
    version     2.0;
    format      ascii;
    class       volScalarField;
    location    "0";
    object      k;
}}

dimensions      [0 2 -2 0 0 0 0];

internalField   uniform {k_in:.6e};

boundaryField
{{
    inlet
    {{
        type            fixedValue;
        value           uniform {k_in:.6e};
    }}
    outlet
    {{
        type            zeroGradient;
    }}
    outerWalls
    {{
        type            kqRWallFunction;
        value           uniform {k_in:.6e};
    }}
    chuckWall
    {{
        type            kqRWallFunction;
        value           uniform {k_in:.6e};
    }}
}}
"#
        ),
    )?;

    write_case_file(
        "0/omega",
        format!(
            r#"FoamFile
{{
    version     2.0;
    format      ascii;
    class       volScalarField;
    location    "0";
    object      omega;
}}

dimensions      [0 0 -1 0 0 0 0];

internalField   uniform {omega_turb_in:.6e};

boundaryField
{{
    inlet
    {{
        type            fixedValue;
        value           uniform {omega_turb_in:.6e};
    }}
    outlet
    {{
        type            zeroGradient;
    }}
    outerWalls
    {{
        type            omegaWallFunction;
        value           uniform {omega_turb_in:.6e};
    }}
    chuckWall
    {{
        type            omegaWallFunction;
        value           uniform {omega_turb_in:.6e};
    }}
}}
"#
        ),
    )?;

    write_case_file(
        "0/nut",
        r#"FoamFile
{
    version     2.0;
    format      ascii;
    class       volScalarField;
    location    "0";
    object      nut;
}

dimensions      [0 2 -1 0 0 0 0];

internalField   uniform 0;

boundaryField
{
    inlet
    {
        type            calculated;
        value           uniform 0;
    }
    outlet
    {
        type            calculated;
        value           uniform 0;
    }
    outerWalls
    {
        type            nutkWallFunction;
        value           uniform 0;
    }
    chuckWall
    {
        type            nutkWallFunction;
        value           uniform 0;
    }
}
"#
        .to_string(),
    )?;

    // --- constant/ dictionaries ---
    write_case_file(
        "constant/transportProperties",
        format!(
            r#"FoamFile
{{
    version     2.0;
    format      ascii;
    class       dictionary;
    location    "constant";
    object      transportProperties;
}}

transportModel  Newtonian;

nu              [0 2 -1 0 0 0 0] {nu:.6e};
"#
        ),
    )?;

    write_case_file(
        "constant/turbulenceProperties",
        r#"FoamFile
{
    version     2.0;
    format      ascii;
    class       dictionary;
    location    "constant";
    object      turbulenceProperties;
}

simulationType  RAS;

RAS
{
    RASModel        kOmegaSST;
    turbulence      on;
    printCoeffs     on;
}
"#
        .to_string(),
    )?;

    write_case_file(
        "constant/MRFProperties",
        format!(
            r#"FoamFile
{{
    version     2.0;
    format      ascii;
    class       dictionary;
    location    "constant";
    object      MRFProperties;
}}

chuckMRF
{{
    // Disabled by default because chuckWall already prescribes rotatingWallVelocity in 0/U
    // and no cellZone 'rotorZone' is created until topoSet/cellZone meshing is configured.
    cellZone        rotorZone;
    active          no;

    // Non-rotating external patches excluded from MRF frame
    nonRotatingPatches (inlet outlet outerWalls);

    origin          ({:.6} {:.6} {:.6});
    axis            (0 1 0);
    omega           constant {omega_rad_s:.6};
}}
"#,
            center_m[0], center_m[1], center_m[2]
        ),
    )?;

    // --- system/ dictionaries ---
    write_case_file(
        "system/blockMeshDict",
        format!(
            r#"FoamFile
{{
    version     2.0;
    format      ascii;
    class       dictionary;
    location    "system";
    object      blockMeshDict;
}}

convertToMeters 0.001;

vertices
(
    ({x0:.4} {y0:.4} {z0:.4})
    ({x1:.4} {y0:.4} {z0:.4})
    ({x1:.4} {y1:.4} {z0:.4})
    ({x0:.4} {y1:.4} {z0:.4})
    ({x0:.4} {y0:.4} {z1:.4})
    ({x1:.4} {y0:.4} {z1:.4})
    ({x1:.4} {y1:.4} {z1:.4})
    ({x0:.4} {y1:.4} {z1:.4})
);

blocks
(
    hex (0 1 2 3 4 5 6 7) ({nx} {ny} {nz}) simpleGrading (1 1 1)
);

edges
(
);

boundary
(
    inlet
    {{
        type patch;
        faces
        (
            (0 1 5 4)
        );
    }}
    outlet
    {{
        type patch;
        faces
        (
            (3 7 6 2)
        );
    }}
    outerWalls
    {{
        type wall;
        faces
        (
            (0 3 2 1)
            (4 5 6 7)
            (0 4 7 3)
            (1 2 6 5)
        );
    }}
);

mergePatchPairs
(
);
"#,
            x0 = dom_min[0],
            y0 = dom_min[1],
            z0 = dom_min[2],
            x1 = dom_max[0],
            y1 = dom_max[1],
            z1 = dom_max[2],
        ),
    )?;

    write_case_file(
        "system/surfaceFeatureExtractDict",
        format!(
            r#"FoamFile
{{
    version     2.0;
    format      ascii;
    class       dictionary;
    location    "system";
    object      surfaceFeatureExtractDict;
}}

"{stl_filename}"
{{
    extractionMethod    extractFromSurface;
    extractFromSurfaceCoeffs
    {{
        includedAngle   150;
    }}
    writeObj            no;
}}
"#
        ),
    )?;

    let e_mesh_name = format!("{safe_name}.eMesh");
    write_case_file(
        "system/snappyHexMeshDict",
        format!(
            r#"FoamFile
{{
    version     2.0;
    format      ascii;
    class       dictionary;
    location    "system";
    object      snappyHexMeshDict;
}}

castellatedMesh true;
snap            true;
addLayers       true;

geometry
{{
    "{stl_filename}"
    {{
        type triSurfaceMesh;
        name chuckWall;
    }}
}}

castellatedMeshControls
{{
    maxLocalCells 1000000;
    maxGlobalCells 2000000;
    minRefinementCells 10;
    maxLoadUnbalance 0.10;
    nCellsBetweenLevels 2;

    features
    (
        {{
            file "{e_mesh_name}";
            level 2;
        }}
    );

    refinementSurfaces
    {{
        chuckWall
        {{
            level (2 3);
            patchInfo
            {{
                type wall;
            }}
        }}
    }}

    resolveFeatureAngle 30;

    refinementRegions
    {{
    }}

    locationInMesh ({:.6} {:.6} {:.6});
    allowFreeStandingZoneFaces true;
}}

snapControls
{{
    nSmoothPatch 3;
    tolerance 2.0;
    nSolveIter 30;
    nRelaxIter 5;
    nFeatureSnapIter 10;
    implicitFeatureSnap false;
    explicitFeatureSnap true;
    multiRegionFeatureSnap false;
}}

addLayersControls
{{
    relativeSizes true;
    layers
    {{
        "chuckWall.*"
        {{
            nSurfaceLayers 3;
        }}
    }}
    expansionRatio 1.2;
    finalLayerThickness 0.35;
    minThickness 0.05;
    nGrow 0;
    featureAngle 60;
    nRelaxIter 3;
    nSmoothSurfaceNormals 1;
    nSmoothNormals 3;
    nSmoothThickness 10;
    maxFaceThicknessRatio 0.5;
    maxThicknessToMedialRatio 0.3;
    minMedianAxisAngle 90;
    nBufferCellsNoExtrude 0;
    nLayerIter 50;
}}

meshQualityControls
{{
    maxNonOrtho 65;
    maxBoundarySkewness 20;
    maxInternalSkewness 4;
    maxConcave 80;
    minVol 1e-13;
    minTetQuality 1e-15;
    minArea -1;
    minTwist 0.02;
    minDeterminant 0.001;
    minFaceWeight 0.05;
    minVolRatio 0.01;
    minTriangleTwist -1;
    nSmoothScale 4;
    errorReduction 0.75;
}}

writeFlags
(
    scalarLevels
    layerSets
    layerFields
);

mergeTolerance 1e-6;
"#,
            loc_in_mesh_m[0], loc_in_mesh_m[1], loc_in_mesh_m[2]
        ),
    )?;

    let write_interval = (end_iters / 5).max(10);
    write_case_file(
        "system/controlDict",
        format!(
            r#"FoamFile
{{
    version     2.0;
    format      ascii;
    class       dictionary;
    location    "system";
    object      controlDict;
}}

application     simpleFoam;

startFrom       startTime;

startTime       0;

stopAt          endTime;

endTime         {end_iters};

deltaT          1;

writeControl    timeStep;

writeInterval   {write_interval};

purgeWrite      2;

writeFormat     ascii;

writePrecision  7;

writeCompression off;

timeFormat      general;

timePrecision   6;

runTimeModifiable true;

functions
{{
    forces
    {{
        type            forces;
        libs            (forces);
        writeControl    timeStep;
        writeInterval   10;
        patches         (chuckWall);
        rho             rhoInf;
        rhoInf          {rho:.4};
        CofR            ({:.6} {:.6} {:.6});
    }}

    inletPressure
    {{
        type            surfaceFieldValue;
        libs            (fieldFunctionObjects);
        writeControl    timeStep;
        writeInterval   10;
        writeFields     false;
        regionType      patch;
        name            inlet;
        operation       areaAverage;
        fields          (p);
    }}

    outletPressure
    {{
        type            surfaceFieldValue;
        libs            (fieldFunctionObjects);
        writeControl    timeStep;
        writeInterval   10;
        writeFields     false;
        regionType      patch;
        name            outlet;
        operation       areaAverage;
        fields          (p);
    }}
}}
"#,
            center_m[0], center_m[1], center_m[2]
        ),
    )?;

    write_case_file(
        "system/fvSchemes",
        r#"FoamFile
{
    version     2.0;
    format      ascii;
    class       dictionary;
    location    "system";
    object      fvSchemes;
}

ddtSchemes
{
    default         steadyState;
}

gradSchemes
{
    default         Gauss linear;
    grad(U)         cellLimited Gauss linear 1;
}

divSchemes
{
    default         none;
    div(phi,U)      bounded Gauss linearUpwind grad(U);
    div(phi,k)      bounded Gauss upwind;
    div(phi,omega)  bounded Gauss upwind;
    div((nuEff*dev2(T(grad(U))))) Gauss linear;
}

laplacianSchemes
{
    default         Gauss linear limited corrected 0.5;
}

interpolationSchemes
{
    default         linear;
}

snGradSchemes
{
    default         limited corrected 0.5;
}

wallDist
{
    method meshWave;
}
"#
        .to_string(),
    )?;

    write_case_file(
        "system/fvSolution",
        r#"FoamFile
{
    version     2.0;
    format      ascii;
    class       dictionary;
    location    "system";
    object      fvSolution;
}

solvers
{
    p
    {
        solver          GAMG;
        smoother        GaussSeidel;
        tolerance       1e-06;
        relTol          0.05;
    }

    "(U|k|omega)"
    {
        solver          smoothSolver;
        smoother        symGaussSeidel;
        tolerance       1e-06;
        relTol          0.1;
    }
}

SIMPLE
{
    nNonOrthogonalCorrectors 1;
    consistent      yes;

    residualControl
    {
        p               1e-4;
        U               1e-4;
        "(k|omega)"     1e-4;
    }
}

relaxationFactors
{
    fields
    {
        p               0.3;
    }
    equations
    {
        U               0.7;
        k               0.7;
        omega           0.7;
    }
}
"#
        .to_string(),
    )?;

    let allrun_path = write_case_file(
        "Allrun",
        r#"#!/usr/bin/env bash
set -euo pipefail

cd "${0%/*}" || exit 1

blockMesh
surfaceFeatureExtract
snappyHexMesh -overwrite
checkMesh

if command -v simpleFoam >/dev/null 2>&1; then
    simpleFoam
elif command -v foamRun >/dev/null 2>&1; then
    foamRun -solver incompressibleFluid
else
    echo "ERROR: Neither simpleFoam nor foamRun found in PATH" >&2
    exit 127
fi
"#
        .to_string(),
    )?;

    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        let perms = std::fs::Permissions::from_mode(0o755);
        std::fs::set_permissions(&allrun_path, perms)?;
    }
    #[cfg(not(unix))]
    let _ = allrun_path;

    Ok(OpenFoamExportReport {
        case_dir: case_dir.to_string_lossy().to_string(),
        stl_path: stl_path.to_string_lossy().to_string(),
        files_written,
        stl_triangle_count,
        omega_rad_s,
        domain_scope: "external_rotating_wall (chuckWall rotatingWallVelocity in SI meters; internal KSS flushing & annular gap leakage evaluated analytically)".to_string(),
        mrf_zone_generated: false,
        quick_analysis,
    })
}

// ============================================================================
// 5. OpenFOAM Binary Discovery & Live Case Solver Runner
// ============================================================================

/// Locates an installed OpenFOAM incompressible solver (`simpleFoam` or `foamRun`) via
/// `HAINBUCH_OPENFOAM_BIN`, `PATH`, `/opt/openfoam*`, and `/usr/lib/openfoam`.
pub fn find_openfoam_binary() -> Option<PathBuf> {
    let is_exec_file = |p: &Path| -> bool {
        if !p.is_file() {
            return false;
        }
        #[cfg(unix)]
        {
            use std::os::unix::fs::PermissionsExt;
            std::fs::metadata(p)
                .map(|m| (m.permissions().mode() & 0o111) != 0)
                .unwrap_or(false)
        }
        #[cfg(not(unix))]
        {
            true
        }
    };

    if let Some(env_bin) = std::env::var_os("HAINBUCH_OPENFOAM_BIN") {
        let p = PathBuf::from(env_bin);
        if is_exec_file(&p) {
            return Some(p);
        }
    }

    const SOLVER_NAMES: [&str; 2] = ["simpleFoam", "foamRun"];

    let scan_bin_dir = |dir: &Path| -> Option<PathBuf> {
        for name in SOLVER_NAMES {
            let p = dir.join(name);
            if is_exec_file(&p) {
                return Some(p);
            }
        }
        None
    };

    if let Some(path_var) = std::env::var_os("PATH") {
        for dir in std::env::split_paths(&path_var) {
            if let Some(found) = scan_bin_dir(&dir) {
                return Some(found);
            }
        }
    }

    for std_dir in ["/opt/homebrew/bin", "/usr/local/bin", "/usr/bin"] {
        if let Some(found) = scan_bin_dir(Path::new(std_dir)) {
            return Some(found);
        }
    }

    // Scan /opt/openfoam* and /usr/lib/openfoam/openfoam* installations
    let scan_openfoam_root = |root: &Path| -> Option<PathBuf> {
        if let Some(found) = scan_bin_dir(&root.join("bin")) {
            return Some(found);
        }
        let platforms = root.join("platforms");
        if let Ok(rd) = std::fs::read_dir(&platforms) {
            for entry in rd.filter_map(|e| e.ok()) {
                if let Some(found) = scan_bin_dir(&entry.path().join("bin")) {
                    return Some(found);
                }
            }
        }
        None
    };

    for base in [Path::new("/opt"), Path::new("/usr/lib/openfoam")] {
        if let Ok(rd) = std::fs::read_dir(base) {
            let mut dirs: Vec<PathBuf> = rd
                .filter_map(|e| e.ok())
                .map(|e| e.path())
                .filter(|p| {
                    p.is_dir()
                        && p.file_name()
                            .and_then(|n| n.to_str())
                            .is_some_and(|s| s.to_ascii_lowercase().contains("openfoam"))
                })
                .collect();
            dirs.sort_by(|a, b| b.file_name().cmp(&a.file_name()));
            for d in dirs {
                if let Some(found) = scan_openfoam_root(&d) {
                    return Some(found);
                }
            }
        }
    }

    None
}

/// Explicit solver convergence classification separating process completion, missing conservation
/// evidence, and true numerical convergence.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "SCREAMING_SNAKE_CASE")]
pub enum OpenFoamConvergenceStatus {
    /// Solver satisfied all `residualControl` criteria AND verified bounded mass continuity.
    Converged,
    /// Process completed cleanly (`exit_code == 0` and `End` marker), but numerical residuals or
    /// mass continuity violated convergence criteria.
    NotConverged,
    /// Residuals met targets, but mass-conservation diagnostics (`time step continuity errors`)
    /// were missing from solver output — NEVER treated as a verified `Converged` PASS.
    NotVerified,
    /// Process failed, aborted early, or produced no valid solver completion output.
    #[default]
    Failed,
}

/// Explicit mass-conservation verification status parsed from OpenFOAM continuity diagnostics.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "SCREAMING_SNAKE_CASE")]
pub enum ConservationStatus {
    /// Both local and cumulative continuity errors were parsed, finite, and within limits.
    Verified,
    /// Parsed local or cumulative continuity error exceeded acceptable mass-conservation limits.
    Violated,
    /// Solver log contained no continuity-error diagnostics (mass conservation unproven).
    #[default]
    Missing,
    /// Parsed continuity diagnostic was non-finite (NaN / Inf).
    Invalid,
}

/// Result of executing an exported OpenFOAM CFD case via `Allrun`.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct OpenFoamSolveResult {
    pub solver_binary: String,
    pub exit_code: i32,
    /// Whether the OpenFOAM process exited cleanly (`exit_code == 0` with `End` or convergence marker).
    /// Process completion alone does NOT imply numerical convergence.
    #[serde(default)]
    pub completed: bool,
    /// True ONLY when numerical convergence criteria (`SIMPLE solution converged` or `residualControl`) were met.
    pub converged: bool,
    #[serde(default)]
    pub convergence_status: OpenFoamConvergenceStatus,
    /// Number of SIMPLE outer iterations observed in solver stdout.
    #[serde(default)]
    pub iterations: usize,
    /// Final outer-iteration initial residuals parsed per field (`p`, `Ux`, `Uy`, `Uz`, `k`, `omega`).
    #[serde(default)]
    pub final_residuals: std::collections::BTreeMap<String, f64>,
    /// Final parsed OpenFOAM local continuity error (`sum local = ...`).
    #[serde(default)]
    pub final_local_continuity_error: Option<f64>,
    /// Final parsed OpenFOAM cumulative continuity error (`time step continuity errors : ... cumulative = ...`).
    #[serde(default)]
    pub final_continuity_error: Option<f64>,
    /// Explicit mass-conservation status (`Verified` | `Violated` | `Missing` | `Invalid`).
    #[serde(default)]
    pub conservation_status: ConservationStatus,
    /// `true` ONLY when `conservation_status == ConservationStatus::Verified` (missing data is `false`).
    #[serde(default)]
    pub continuity_ok: bool,
    /// Explicit human-readable termination / convergence diagnosis.
    #[serde(default)]
    pub termination_reason: String,
    pub elapsed_s: f64,
    pub pressure_drop_bar: Option<f64>,
    pub drag_torque_nm: Option<f64>,
    pub stdout_tail: String,
    pub stderr_tail: String,
}

/// Runs `Allrun` inside `case_dir` with a bounded wall-clock timeout if an OpenFOAM binary is
/// installed, returning convergence status and parsed `postProcessing` pressure drop & drag torque.
pub fn run_openfoam_case(
    case_dir: &Path,
    timeout_secs: u64,
) -> Result<OpenFoamSolveResult, CoreError> {
    run_openfoam_case_with_context(case_dir, timeout_secs, &crate::job::JobContext::new())
}

/// Runs `Allrun` inside `case_dir` with cooperative [`crate::job::JobContext`] cancellation and
/// full process-group termination (`kill -KILL -pgid` on Unix / `taskkill /F /T` on Windows).
pub fn run_openfoam_case_with_context(
    case_dir: &Path,
    timeout_secs: u64,
    ctx: &crate::job::JobContext,
) -> Result<OpenFoamSolveResult, CoreError> {
    if let Err(je) = ctx.check() {
        return Err(CoreError::InvalidDocument(format!("OpenFOAM {je}")));
    }
    if !case_dir.is_dir() {
        return Err(CoreError::InvalidDocument(format!(
            "OpenFOAM-Case-Verzeichnis nicht gefunden: {}",
            case_dir.display()
        )));
    }
    let allrun = case_dir.join("Allrun");
    if !allrun.is_file() {
        return Err(CoreError::InvalidDocument(format!(
            "OpenFOAM Allrun-Skript nicht gefunden: {}",
            allrun.display()
        )));
    }

    let solver_bin = find_openfoam_binary().ok_or_else(|| {
        CoreError::InvalidDocument(
            "OpenFOAM-Solver (simpleFoam / foamRun) nicht gefunden. Bitte OpenFOAM (z. B. OpenFOAM v2312, Linux-Paket oder Docker-Image `opencfd/openfoam-default`) installieren oder `HAINBUCH_OPENFOAM_BIN` setzen."
                .into(),
        )
    })?;

    let t0 = Instant::now();
    let timeout = Duration::from_secs(timeout_secs.clamp(5, 7200));
    const MAX_PIPE_BYTES: u64 = 4 * 1024 * 1024;

    let mut cmd = Command::new("bash");
    cmd.arg("./Allrun")
        .current_dir(case_dir)
        .stdout(Stdio::piped())
        .stderr(Stdio::piped());

    // Place bash + all spawned OpenFOAM tools (blockMesh/snappyHexMesh/simpleFoam) in their own
    // process group so timeouts terminate the entire tree and close inherited pipe FDs cleanly.
    #[cfg(unix)]
    {
        use std::os::unix::process::CommandExt;
        cmd.process_group(0);
    }

    if let Some(bin_dir) = solver_bin.parent() {
        let mut paths: Vec<PathBuf> = vec![bin_dir.to_path_buf()];
        if let Some(existing) = std::env::var_os("PATH") {
            paths.extend(std::env::split_paths(&existing));
        }
        if let Ok(joined) = std::env::join_paths(paths) {
            cmd.env("PATH", joined);
        }
    }

    let mut child = cmd.spawn().map_err(|e| {
        CoreError::InvalidDocument(format!(
            "OpenFOAM Allrun konnte nicht gestartet werden ({}): {e}",
            allrun.display()
        ))
    })?;
    let child_pid = child.id();

    let stdout_handle = child
        .stdout
        .take()
        .map(|pipe| std::thread::spawn(move || read_pipe_tail(pipe, MAX_PIPE_BYTES as usize)));
    let stderr_handle = child
        .stderr
        .take()
        .map(|pipe| std::thread::spawn(move || read_pipe_tail(pipe, MAX_PIPE_BYTES as usize)));

    let deadline = Instant::now() + timeout;
    let status = loop {
        match child.try_wait() {
            Ok(Some(st)) => break st,
            Ok(None) => {
                if let Err(je) = ctx.check() {
                    crate::job::terminate_child_process_tree(&mut child, child_pid);
                    if let Some(h) = stdout_handle {
                        let _ = h.join();
                    }
                    if let Some(h) = stderr_handle {
                        let _ = h.join();
                    }
                    return Err(CoreError::InvalidDocument(format!(
                        "OpenFOAM abgebrochen ({je}) - Subprozessgruppe beendet."
                    )));
                }
                let now = Instant::now();
                if now >= deadline {
                    crate::job::terminate_child_process_tree(&mut child, child_pid);
                    if let Some(h) = stdout_handle {
                        let _ = h.join();
                    }
                    if let Some(h) = stderr_handle {
                        let _ = h.join();
                    }
                    return Err(CoreError::InvalidDocument(format!(
                        "OpenFOAM Timeout nach {} s - Subprozess wurde abgebrochen.",
                        timeout.as_secs()
                    )));
                }
                let remaining = deadline.saturating_duration_since(now);
                std::thread::sleep(remaining.min(Duration::from_millis(25)));
            }
            Err(e) => {
                crate::job::terminate_child_process_tree(&mut child, child_pid);
                if let Some(h) = stdout_handle {
                    let _ = h.join();
                }
                if let Some(h) = stderr_handle {
                    let _ = h.join();
                }
                return Err(CoreError::InvalidDocument(format!(
                    "Fehler beim Warten auf OpenFOAM: {e}"
                )));
            }
        }
    };

    let elapsed_s = t0.elapsed().as_secs_f64();
    let stdout_str = stdout_handle
        .and_then(|h| h.join().ok())
        .map(|b| String::from_utf8_lossy(&b).to_string())
        .unwrap_or_default();
    let stderr_str = stderr_handle
        .and_then(|h| h.join().ok())
        .map(|b| String::from_utf8_lossy(&b).to_string())
        .unwrap_or_default();

    let exit_code = status.code().unwrap_or(-1);
    let residual_targets = parse_openfoam_residual_targets(&case_dir.join("system/fvSolution"));
    let log_analysis = parse_openfoam_solver_log(&stdout_str, exit_code, &residual_targets);

    let rho_inf = parse_rho_inf(&case_dir.join("system/controlDict")).unwrap_or(995.0);
    let p_in = parse_latest_surface_scalar(&case_dir.join("postProcessing/inletPressure"));
    let p_out = parse_latest_surface_scalar(&case_dir.join("postProcessing/outletPressure"));
    let pressure_drop_bar = match (p_in, p_out) {
        (Some(pi), Some(po)) if pi.is_finite() && po.is_finite() => {
            Some((pi - po) * rho_inf * 1.0e-5)
        }
        _ => None,
    };
    let drag_torque_nm = parse_latest_drag_torque_y(&case_dir.join("postProcessing/forces"));

    Ok(OpenFoamSolveResult {
        solver_binary: solver_bin.to_string_lossy().to_string(),
        exit_code,
        completed: log_analysis.completed,
        converged: log_analysis.converged,
        convergence_status: log_analysis.status,
        iterations: log_analysis.iterations,
        final_residuals: log_analysis.final_residuals,
        final_local_continuity_error: log_analysis.final_local_continuity_error,
        final_continuity_error: log_analysis.final_continuity_error,
        conservation_status: log_analysis.conservation_status,
        continuity_ok: log_analysis.continuity_ok,
        termination_reason: log_analysis.termination_reason,
        elapsed_s,
        pressure_drop_bar,
        drag_torque_nm,
        stdout_tail: tail_lines(&stdout_str, 40),
        stderr_tail: tail_lines(&stderr_str, 40),
    })
}

struct OpenFoamLogAnalysis {
    completed: bool,
    converged: bool,
    status: OpenFoamConvergenceStatus,
    iterations: usize,
    final_residuals: std::collections::BTreeMap<String, f64>,
    final_local_continuity_error: Option<f64>,
    final_continuity_error: Option<f64>,
    conservation_status: ConservationStatus,
    continuity_ok: bool,
    termination_reason: String,
}

fn default_openfoam_residual_targets() -> std::collections::BTreeMap<String, f64> {
    let mut map = std::collections::BTreeMap::new();
    for (k, v) in [
        ("p", 1.0e-4),
        ("Ux", 1.0e-4),
        ("Uy", 1.0e-4),
        ("Uz", 1.0e-4),
        ("k", 1.0e-4),
        ("omega", 1.0e-4),
    ] {
        map.insert(k.to_string(), v);
    }
    map
}

fn parse_openfoam_residual_targets(
    fv_solution_path: &Path,
) -> std::collections::BTreeMap<String, f64> {
    let mut targets = default_openfoam_residual_targets();
    let Ok(txt) = std::fs::read_to_string(fv_solution_path) else {
        return targets;
    };
    let mut in_rc = false;
    let mut brace_depth = 0usize;
    for line in txt.lines() {
        let trimmed = line.split("//").next().unwrap_or("").trim();
        if trimmed.is_empty() {
            continue;
        }
        if !in_rc {
            if trimmed.starts_with("residualControl") {
                in_rc = true;
                if trimmed.contains('{') {
                    brace_depth = 1;
                }
            }
            continue;
        }
        if trimmed.contains('{') {
            brace_depth += trimmed.matches('{').count();
        }
        if trimmed.contains('}') {
            let closes = trimmed.matches('}').count();
            if closes >= brace_depth {
                break;
            }
            brace_depth -= closes;
        }
        let cleaned = trimmed.trim_end_matches(';').trim();
        let parts: Vec<&str> = cleaned.split_whitespace().collect();
        if parts.len() >= 2 {
            if let Ok(val) = parts[1].parse::<f64>() {
                if val.is_finite() && val > 0.0 {
                    let key = parts[0].trim_matches('"');
                    match key {
                        "p" => {
                            targets.insert("p".into(), val);
                        }
                        "U" => {
                            targets.insert("Ux".into(), val);
                            targets.insert("Uy".into(), val);
                            targets.insert("Uz".into(), val);
                        }
                        "(k|omega)" | "k|omega" => {
                            targets.insert("k".into(), val);
                            targets.insert("omega".into(), val);
                        }
                        other => {
                            targets.insert(other.into(), val);
                        }
                    }
                }
            }
        }
    }
    targets
}

/// Parses OpenFOAM `simpleFoam` / `foamRun` stdout to distinguish process completion (`End`)
/// from genuine numerical convergence (`SIMPLE solution converged` or outer-iteration initial
/// residuals below `fvSolution` `residualControl` thresholds).
fn parse_openfoam_solver_log(
    stdout: &str,
    exit_code: i32,
    residual_targets: &std::collections::BTreeMap<String, f64>,
) -> OpenFoamLogAnalysis {
    let mut iterations = 0usize;
    let mut final_residuals: std::collections::BTreeMap<String, f64> =
        std::collections::BTreeMap::new();
    let mut seen_fields_in_step: std::collections::HashSet<String> =
        std::collections::HashSet::new();
    let mut residual_non_finite = false;
    let mut final_local_continuity_error: Option<f64> = None;
    let mut final_continuity_error: Option<f64> = None;
    let mut continuity_non_finite = false;
    let mut saw_simple_converged = false;
    let mut saw_end_marker = false;
    let mut saw_fatal_error = false;

    for raw_line in stdout.lines() {
        let line = raw_line.trim();
        if line == "End" {
            saw_end_marker = true;
        }
        if line.contains("FOAM FATAL ERROR") || line.contains("FOAM FATAL IO ERROR") {
            saw_fatal_error = true;
        }
        if line.contains("SIMPLE solution converged") {
            saw_simple_converged = true;
            if let Some(pos) = line.find(" in ") {
                if let Some(num_tok) = line[pos + 4..].split_whitespace().next() {
                    if let Ok(n) = num_tok.parse::<usize>() {
                        iterations = iterations.max(n);
                    }
                }
            }
        }
        if let Some(rest) = line.strip_prefix("Time = ") {
            // Reset `saw_end_marker` on every new solver time step so pre-processing utilities
            // (`blockMesh`, `snappyHexMesh`, `checkMesh`) emitting `End` in a shared `Allrun` log
            // NEVER falsely mark `simpleFoam` as finished.
            saw_end_marker = false;
            seen_fields_in_step.clear();
            if let Some(tok) = rest.split_whitespace().next() {
                if let Ok(n) = tok.parse::<usize>() {
                    iterations = iterations.max(n);
                } else if let Ok(t) = tok.parse::<f64>() {
                    if t.is_finite() && t > 0.0 {
                        iterations = iterations.saturating_add(1);
                    }
                }
            }
        }
        // Standard OpenFOAM mass conservation diagnostic:
        // "time step continuity errors : sum local = 1.2e-06, global = -3.4e-08, cumulative = 5.6e-05"
        if line.contains("continuity errors") {
            let parse_metric = |key: &str| -> Option<(f64, bool)> {
                let pos = line.find(key)?;
                let after = &line[pos + key.len()..];
                let tok = after.split([',', ' ', '\t']).next().unwrap_or("");
                if let Ok(val) = tok.parse::<f64>() {
                    Some((val, !val.is_finite()))
                } else if tok.eq_ignore_ascii_case("nan")
                    || tok.eq_ignore_ascii_case("inf")
                    || tok.eq_ignore_ascii_case("-inf")
                {
                    Some((f64::NAN, true))
                } else {
                    None
                }
            };
            if let Some((val, bad)) = parse_metric("sum local = ") {
                final_local_continuity_error = Some(val);
                if bad {
                    continuity_non_finite = true;
                }
            }
            if let Some((val, bad)) = parse_metric("cumulative = ") {
                final_continuity_error = Some(val);
                if bad {
                    continuity_non_finite = true;
                }
            }
        }
        // Standard OpenFOAM linear solver line:
        // "smoothSolver:  Solving for Ux, Initial residual = 0.00012, Final residual = 1.2e-06, No Iterations 3"
        // In OpenFOAM simpleControl, `residualControl` checks ONLY the FIRST outer-iteration
        // Initial residual per field per Time step (ignoring subsequent non-orthogonal corrector solves).
        // Any non-finite (`nan`/`inf`) or negative residual MUST poison the field and force failure.
        if let Some(sf_pos) = line.find("Solving for ") {
            let after_sf = &line[sf_pos + "Solving for ".len()..];
            if let Some(comma_pos) = after_sf.find(',') {
                let field = after_sf[..comma_pos].trim();
                if !field.is_empty() {
                    if let Some(ir_pos) = after_sf.find("Initial residual = ") {
                        let after_ir = &after_sf[ir_pos + "Initial residual = ".len()..];
                        let val_str = after_ir.split([',', ' ', '\t']).next().unwrap_or("");
                        let is_explicit_non_finite = val_str.eq_ignore_ascii_case("nan")
                            || val_str.eq_ignore_ascii_case("-nan")
                            || val_str.eq_ignore_ascii_case("inf")
                            || val_str.eq_ignore_ascii_case("-inf");
                        if is_explicit_non_finite {
                            residual_non_finite = true;
                            final_residuals.insert(field.to_string(), f64::NAN);
                        } else if let Ok(val) = val_str.parse::<f64>() {
                            if !val.is_finite() || val < 0.0 {
                                residual_non_finite = true;
                                final_residuals.insert(field.to_string(), f64::NAN);
                            } else if seen_fields_in_step.insert(field.to_string()) {
                                final_residuals.insert(field.to_string(), val);
                            }
                        }
                    }
                    // Also inspect `Final residual = ` so an inner linear solver diverging to NaN/Inf
                    // during a step can never pass unnoticed behind a finite Initial residual.
                    if let Some(fr_pos) = after_sf.find("Final residual = ") {
                        let after_fr = &after_sf[fr_pos + "Final residual = ".len()..];
                        let val_str = after_fr.split([',', ' ', '\t']).next().unwrap_or("");
                        let is_explicit_non_finite = val_str.eq_ignore_ascii_case("nan")
                            || val_str.eq_ignore_ascii_case("-nan")
                            || val_str.eq_ignore_ascii_case("inf")
                            || val_str.eq_ignore_ascii_case("-inf");
                        if is_explicit_non_finite {
                            residual_non_finite = true;
                            final_residuals.insert(field.to_string(), f64::NAN);
                        } else if let Ok(val) = val_str.parse::<f64>() {
                            if !val.is_finite() || val < 0.0 {
                                residual_non_finite = true;
                                final_residuals.insert(field.to_string(), f64::NAN);
                            }
                        }
                    }
                }
            }
        }
    }

    const MAX_LOCAL_CONTINUITY_ERR: f64 = 1.0e-3;
    const MAX_CUMULATIVE_CONTINUITY_ERR: f64 = 1.0e-2;
    let conservation_status = if continuity_non_finite {
        ConservationStatus::Invalid
    } else if final_continuity_error.is_none() || final_local_continuity_error.is_none() {
        ConservationStatus::Missing
    } else {
        let local_bad = final_local_continuity_error
            .is_some_and(|v| !v.is_finite() || v.abs() > MAX_LOCAL_CONTINUITY_ERR);
        let cum_bad = final_continuity_error
            .is_some_and(|v| !v.is_finite() || v.abs() > MAX_CUMULATIVE_CONTINUITY_ERR);
        if local_bad || cum_bad {
            ConservationStatus::Violated
        } else {
            ConservationStatus::Verified
        }
    };
    let continuity_ok = conservation_status == ConservationStatus::Verified;

    if exit_code != 0 || saw_fatal_error {
        return OpenFoamLogAnalysis {
            completed: false,
            converged: false,
            status: OpenFoamConvergenceStatus::Failed,
            iterations,
            final_residuals,
            final_local_continuity_error,
            final_continuity_error,
            conservation_status,
            continuity_ok,
            termination_reason: if saw_fatal_error {
                format!("OpenFOAM FATAL ERROR (exit code {exit_code})")
            } else {
                format!("OpenFOAM solver exited with non-zero code {exit_code}")
            },
        };
    }

    let completed = saw_simple_converged || saw_end_marker;
    if !completed {
        return OpenFoamLogAnalysis {
            completed: false,
            converged: false,
            status: OpenFoamConvergenceStatus::Failed,
            iterations,
            final_residuals,
            final_local_continuity_error,
            final_continuity_error,
            conservation_status,
            continuity_ok,
            termination_reason: "Process exited 0 without OpenFOAM 'End' or convergence marker"
                .to_string(),
        };
    }

    if matches!(
        conservation_status,
        ConservationStatus::Violated | ConservationStatus::Invalid
    ) {
        return OpenFoamLogAnalysis {
            completed: true,
            converged: false,
            status: OpenFoamConvergenceStatus::NotConverged,
            iterations,
            final_residuals,
            final_local_continuity_error,
            final_continuity_error,
            conservation_status,
            continuity_ok: false,
            termination_reason: format!(
                "Mass conservation violation at iteration {iterations}: local={:?} (limit {:.1e}), cumulative={:?} (limit {:.1e})",
                final_local_continuity_error,
                MAX_LOCAL_CONTINUITY_ERR,
                final_continuity_error,
                MAX_CUMULATIVE_CONTINUITY_ERR
            ),
        };
    }

    // Check residual criteria first so missing continuity is reported accurately vs unconverged residuals
    let mut missing_fields: Vec<String> = Vec::new();
    let mut failing_fields: Vec<String> = Vec::new();
    for (field, &limit) in residual_targets {
        match final_residuals.get(field) {
            None => missing_fields.push(field.clone()),
            Some(&val) if !val.is_finite() || val > limit => {
                failing_fields.push(format!("{field}={val:.2e} > {limit:.1e}"));
            }
            Some(_) => {}
        }
    }
    let residuals_converged = !residual_non_finite
        && (saw_simple_converged
            || (iterations > 0
                && !residual_targets.is_empty()
                && missing_fields.is_empty()
                && failing_fields.is_empty()));

    if !residuals_converged {
        let mut reasons: Vec<String> = Vec::new();
        if residual_non_finite {
            reasons.push("non-finite (NaN/Inf) or negative residual detected".to_string());
        }
        if iterations == 0 {
            reasons.push("0 solver iterations parsed".to_string());
        }
        if !missing_fields.is_empty() {
            reasons.push(format!(
                "missing residualControl fields [{}]",
                missing_fields.join(", ")
            ));
        }
        if !failing_fields.is_empty() {
            reasons.push(failing_fields.join(", "));
        }
        let detail = if reasons.is_empty() {
            "residualControl criteria not satisfied".to_string()
        } else {
            reasons.join("; ")
        };
        return OpenFoamLogAnalysis {
            completed: true,
            converged: false,
            status: OpenFoamConvergenceStatus::NotConverged,
            iterations,
            final_residuals,
            final_local_continuity_error,
            final_continuity_error,
            conservation_status,
            continuity_ok,
            termination_reason: format!(
                "Completed at End ({iterations} iterations), NOT converged: {detail}"
            ),
        };
    }

    // Residuals converged, now strictly enforce verified mass conservation (Missing -> NotVerified!)
    if conservation_status == ConservationStatus::Missing {
        return OpenFoamLogAnalysis {
            completed: true,
            converged: false,
            status: OpenFoamConvergenceStatus::NotVerified,
            iterations,
            final_residuals,
            final_local_continuity_error,
            final_continuity_error,
            conservation_status,
            continuity_ok: false,
            termination_reason: format!(
                "NOT_VERIFIED at iteration {iterations}: residuals satisfied, but mass continuity diagnostics ('time step continuity errors') are missing from OpenFOAM log"
            ),
        };
    }

    OpenFoamLogAnalysis {
        completed: true,
        converged: true,
        status: OpenFoamConvergenceStatus::Converged,
        iterations,
        final_residuals,
        final_local_continuity_error,
        final_continuity_error,
        conservation_status,
        continuity_ok: true,
        termination_reason: if saw_simple_converged {
            format!(
                "SIMPLE solution converged in {iterations} iterations (residualControl + mass continuity verified)"
            )
        } else {
            format!(
                "Completed at iteration {iterations} with all {} residualControl fields below targets + mass continuity verified",
                residual_targets.len()
            )
        },
    }
}

// ============================================================================
// Internal Helpers
// ============================================================================

fn read_pipe_tail<R: Read>(mut pipe: R, max_bytes: usize) -> Vec<u8> {
    let mut ring = std::collections::VecDeque::with_capacity(max_bytes.min(64 * 1024));
    let mut chunk = [0u8; 8192];
    while let Ok(n) = pipe.read(&mut chunk) {
        if n == 0 {
            break;
        }
        if max_bytes == 0 {
            continue;
        }
        if n >= max_bytes {
            ring.clear();
            ring.extend(&chunk[n - max_bytes..n]);
        } else {
            let overflow = (ring.len() + n).saturating_sub(max_bytes);
            if overflow > 0 {
                ring.drain(..overflow);
            }
            ring.extend(&chunk[..n]);
        }
    }
    ring.into_iter().collect()
}

fn sanitize_case_identifier(raw: &str) -> String {
    let mut out = String::with_capacity(raw.len());
    for ch in raw.chars() {
        if ch.is_ascii_alphanumeric() || ch == '_' || ch == '-' {
            out.push(ch);
        } else if (ch.is_whitespace() || ch == '.' || ch == '/')
            && !out.ends_with('_')
            && !out.is_empty()
        {
            out.push('_');
        }
    }
    let trimmed = out.trim_matches(|c| c == '_' || c == '-');
    if trimmed.is_empty() {
        String::new()
    } else if trimmed.chars().next().is_some_and(|c| c.is_ascii_digit()) {
        format!("part_{trimmed}")
    } else {
        trimmed.to_string()
    }
}

/// Scales an STL file written in millimeters into SI meters (`* 1e-3`) in place, returning the
/// triangle count so OpenFOAM `snappyHexMesh` matches `blockMeshDict` (`convertToMeters 0.001`).
fn scale_stl_mm_to_meters(path: &Path) -> Result<usize, CoreError> {
    let mut bytes = std::fs::read(path)?;
    if bytes.len() >= 84 {
        let count = u32::from_le_bytes([bytes[80], bytes[81], bytes[82], bytes[83]]) as usize;
        if bytes.len() == 84 + count.saturating_mul(50) {
            for t in 0..count {
                let base = 84 + t * 50;
                // Binary STL triangle: bytes 0..12 = unit normal (keep), bytes 12..48 = 9 vertex f32s
                for v in 0..9 {
                    let off = base + 12 + v * 4;
                    let val = f32::from_le_bytes([
                        bytes[off],
                        bytes[off + 1],
                        bytes[off + 2],
                        bytes[off + 3],
                    ]);
                    let scaled = (val * 1.0e-3_f32).to_le_bytes();
                    bytes[off..off + 4].copy_from_slice(&scaled);
                }
            }
            std::fs::write(path, &bytes)?;
            return Ok(count);
        }
    }
    // Fallback for ASCII STL
    let text = String::from_utf8_lossy(&bytes);
    let mut out = String::with_capacity(text.len());
    let mut count = 0usize;
    for line in text.lines() {
        let trimmed = line.trim_start();
        if trimmed.starts_with("facet normal") {
            count += 1;
            out.push_str(line);
            out.push('\n');
        } else if let Some(rest) = trimmed.strip_prefix("vertex ") {
            let nums: Vec<f64> = rest
                .split_whitespace()
                .filter_map(|t| t.parse::<f64>().ok())
                .collect();
            if nums.len() == 3 {
                out.push_str(&format!(
                    "      vertex {:.9e} {:.9e} {:.9e}\n",
                    nums[0] * 1.0e-3,
                    nums[1] * 1.0e-3,
                    nums[2] * 1.0e-3
                ));
            } else {
                out.push_str(line);
                out.push('\n');
            }
        } else {
            out.push_str(line);
            out.push('\n');
        }
    }
    std::fs::write(path, out.as_bytes())?;
    Ok(count)
}

fn tail_lines(s: &str, max_lines: usize) -> String {
    let lines: Vec<&str> = s.lines().collect();
    if lines.len() <= max_lines {
        s.to_string()
    } else {
        lines[lines.len() - max_lines..].join("\n")
    }
}

fn parse_rho_inf(control_dict: &Path) -> Option<f64> {
    let text = std::fs::read_to_string(control_dict).ok()?;
    for line in text.lines() {
        let trimmed = line.trim();
        if let Some(rest) = trimmed.strip_prefix("rhoInf") {
            let val_str = rest.trim().trim_end_matches(';').trim();
            if let Ok(v) = val_str.parse::<f64>() {
                if v.is_finite() && v > 0.0 {
                    return Some(v);
                }
            }
        }
    }
    None
}

fn find_latest_dat_file(root: &Path, filename_contains: &str) -> Option<PathBuf> {
    let rd = std::fs::read_dir(root).ok()?;
    let mut time_dirs: Vec<(f64, PathBuf)> = rd
        .filter_map(|e| e.ok())
        .map(|e| e.path())
        .filter(|p| p.is_dir())
        .filter_map(|p| {
            let t = p.file_name()?.to_str()?.parse::<f64>().ok()?;
            Some((t, p))
        })
        .collect();
    time_dirs.sort_by(|a, b| b.0.total_cmp(&a.0));
    for (_, dir) in time_dirs {
        if let Ok(files) = std::fs::read_dir(&dir) {
            for f in files.filter_map(|e| e.ok()).map(|e| e.path()) {
                if f.is_file()
                    && f.file_name()
                        .and_then(|n| n.to_str())
                        .is_some_and(|s| s.contains(filename_contains))
                {
                    return Some(f);
                }
            }
        }
    }
    None
}

fn parse_latest_surface_scalar(root: &Path) -> Option<f64> {
    let dat = find_latest_dat_file(root, "surfaceFieldValue")?;
    let text = std::fs::read_to_string(dat).ok()?;
    for line in text.lines().rev() {
        let t = line.trim();
        if t.is_empty() || t.starts_with('#') {
            continue;
        }
        let mut cols = t.split_whitespace();
        let _time = cols.next()?;
        let val = cols.next()?.parse::<f64>().ok()?;
        if val.is_finite() {
            return Some(val);
        }
    }
    None
}

fn parse_latest_drag_torque_y(root: &Path) -> Option<f64> {
    let (dat, is_moment_file) = if let Some(p) = find_latest_dat_file(root, "moment") {
        (p, true)
    } else {
        (find_latest_dat_file(root, "forces")?, false)
    };
    let text = std::fs::read_to_string(dat).ok()?;
    for line in text.lines().rev() {
        let t = line.trim();
        if t.is_empty() || t.starts_with('#') {
            continue;
        }
        let cleaned = t.replace(['(', ')'], " ");
        let nums: Vec<f64> = cleaned
            .split_whitespace()
            .filter_map(|tok| tok.parse::<f64>().ok())
            .collect();
        if is_moment_file {
            // OpenFOAM moment.dat columns: time, total(x y z), pressure(x y z), viscous(x y z)
            if nums.len() >= 4 && nums[2].is_finite() {
                return Some(nums[2].abs());
            }
        } else if nums.len() >= 19 {
            // Combined forces.dat with porous terms:
            // time, Fp(1..4), Fv(4..7), Fpor(7..10), Mp(10..13), Mv(13..16), Mpor(16..19)
            let my = nums[11] + nums[14] + nums[17];
            if my.is_finite() {
                return Some(my.abs());
            }
        } else if nums.len() >= 13 {
            // Combined forces.dat without porous terms:
            // time, Fp(1..4), Fv(4..7), Mp(7..10), Mv(10..13)
            let my = nums[8] + nums[11];
            if my.is_finite() {
                return Some(my.abs());
            }
        }
    }
    None
}

fn dot3(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn normalize3(v: [f64; 3]) -> Option<[f64; 3]> {
    let len = dot3(v, v).sqrt();
    if len.is_finite() && len > 1.0e-12 {
        Some([v[0] / len, v[1] / len, v[2] / len])
    } else {
        None
    }
}

fn point_to_line_dist(p: [f64; 3], orig: [f64; 3], unit_dir: [f64; 3]) -> f64 {
    let diff = [p[0] - orig[0], p[1] - orig[1], p[2] - orig[2]];
    let proj = dot3(diff, unit_dir);
    let perp = [
        diff[0] - proj * unit_dir[0],
        diff[1] - proj * unit_dir[1],
        diff[2] - proj * unit_dir[2],
    ];
    dot3(perp, perp).sqrt()
}

fn project_bbox_onto_dir(bmin: [f64; 3], bmax: [f64; 3], dir: [f64; 3]) -> (f64, f64) {
    let mut lo = f64::INFINITY;
    let mut hi = f64::NEG_INFINITY;
    for &x in &[bmin[0], bmax[0]] {
        for &y in &[bmin[1], bmax[1]] {
            for &z in &[bmin[2], bmax[2]] {
                let p = x * dir[0] + y * dir[1] + z * dir[2];
                lo = lo.min(p);
                hi = hi.max(p);
            }
        }
    }
    (lo, hi)
}

// ============================================================================
// Unit Tests
// ============================================================================

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{BasePlane, FeatureKind, PlaneRef};
    use hainbuch_sketch::Sketch2D;

    fn make_test_chuck_with_kss_bores() -> PartDocument {
        let mut doc = PartDocument::empty("TestChuck_KSS_CFD");
        let mut sk = Sketch2D::new();
        sk.add_circle(0.0, 0.0, 82.5, false);
        let sk_id = doc.push_feature(
            "Skizze_Aussen",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        doc.push_feature(
            "Grundkoerper",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_id,
                depth_mm: 100.0,
                symmetric: false,
                reverse: false,
            },
        );
        doc.push_feature(
            "KSS_Spuelbohrungen_6x5",
            FeatureKind::CircularHolePattern {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                bolt_circle_dia_mm: 120.0,
                hole_dia_mm: 5.0,
                count: 6,
                start_angle_deg: 0.0,
                depth_mm: 80.0,
                through_all: false,
            },
        );
        doc
    }

    #[test]
    fn kss_windage_cubic_gap_law_and_case_export_complete() {
        let cfg_tight = OpenFoamConfig {
            joint_gap_um: 5.0,
            ..Default::default()
        };
        let res_tight = compute_kss_windage_analysis(&cfg_tight);

        let mut cfg_3x = cfg_tight.clone();
        cfg_3x.joint_gap_um = 15.0;
        let res_3x = compute_kss_windage_analysis(&cfg_3x);

        // Exact cubic annular Poiseuille law: 3x gap => 27.0x leakage
        let ratio = res_3x.gap_leakage_ml_min / res_tight.gap_leakage_ml_min;
        assert!(
            (ratio - 27.0).abs() < 1.0e-6,
            "3x gap must scale leakage by exactly 27x, got {ratio:.9} (tight={}, wide={})",
            res_tight.gap_leakage_ml_min,
            res_3x.gap_leakage_ml_min
        );
        assert!(
            !res_tight.chip_ingress_risk,
            "5 µm tight flange should not flag chip ingress risk"
        );
        assert!(
            res_3x.chip_ingress_risk,
            "15 µm wide gap must flag chip ingress risk"
        );
        assert!(
            res_tight.jet_velocity_m_s > 30.0 && res_tight.total_flow_l_min > 50.0,
            "40 bar KSS across 6x Ø5 mm bores must yield strong turbulent jet: {res_tight:?}"
        );
        assert!(
            res_tight.reynolds_bore > 4000.0 && res_tight.flow_regime.contains("Turbulent"),
            "Expected turbulent regime, got Re={} ({})",
            res_tight.reynolds_bore,
            res_tight.flow_regime
        );
        assert!(
            res_tight.windage_torque_nm > 0.02
                && res_tight.windage_torque_nm < 0.2
                && res_tight.windage_power_loss_w > 15.0
                && res_tight.windage_power_loss_w < 100.0,
            "Rotating Ø165 chuck at 6000 rpm must report physically scaled windage loss (~0.05 Nm / ~32 W): {res_tight:?}"
        );
        assert!(
            (res_tight.pressure_drop_bar + res_tight.outlet_pressure_bar
                - cfg_tight.supply_pressure_bar)
                .abs()
                < 1.0e-6
        );

        // Verify fluid variants
        assert_eq!(CoolantFluid::Emulsion5Pct.density_kg_m3(), 995.0);
        assert_eq!(CoolantFluid::NeatCuttingOil.density_kg_m3(), 860.0);
        assert_eq!(CoolantFluid::CompressedAir.density_kg_m3(), 1.2);
        let custom = CoolantFluid::Custom {
            name: "Synthetik-KSS".into(),
            density_kg_m3: 1020.0,
            kinematic_viscosity_m2_s: 2.0e-6,
        };
        assert!((custom.dynamic_viscosity_pa_s() - 1020.0 * 2.0e-6).abs() < 1.0e-12);

        // Geometry inference from rebuilt CAD part with 6x Ø5 mm internal flush bores
        let doc = make_test_chuck_with_kss_bores();
        let build = doc.rebuild(0.25);
        let inferred = infer_openfoam_config_from_part(&doc, Some(&build));
        assert!(
            (inferred.outer_diameter_mm - 165.0).abs() < 1.0,
            "Inferred OD should be ~165 mm, got {}",
            inferred.outer_diameter_mm
        );
        assert!(
            (inferred.body_length_mm - 100.0).abs() < 1.0,
            "Inferred length should be ~100 mm, got {}",
            inferred.body_length_mm
        );
        assert_eq!(
            inferred.flush_bore_count, 6,
            "Should detect all 6 internal KSS bores"
        );
        assert!(
            (inferred.flush_bore_dia_mm - 5.0).abs() < 0.25,
            "Inferred KSS bore dia should be ~5 mm, got {}",
            inferred.flush_bore_dia_mm
        );

        // Complete OpenFOAM case tree export + real binary STL
        let case_dir = std::env::temp_dir().join(format!(
            "hainbuch_openfoam_test_{}_{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap_or_default()
                .as_nanos()
        ));
        let report =
            export_openfoam_case(&doc, &inferred, &case_dir).expect("export_openfoam_case");

        assert!(
            report.stl_triangle_count >= 100,
            "Binary STL must contain real triangulated solid, got {} tris",
            report.stl_triangle_count
        );
        assert!(Path::new(&report.stl_path).is_file());
        assert!((report.omega_rad_s - 2.0 * PI * 6000.0 / 60.0).abs() < 1.0e-6);

        let expected_files = [
            "0/U",
            "0/p",
            "0/k",
            "0/omega",
            "0/nut",
            "constant/transportProperties",
            "constant/turbulenceProperties",
            "constant/MRFProperties",
            "system/blockMeshDict",
            "system/surfaceFeatureExtractDict",
            "system/snappyHexMeshDict",
            "system/controlDict",
            "system/fvSchemes",
            "system/fvSolution",
            "Allrun",
        ];
        for rel in expected_files {
            let p = case_dir.join(rel);
            assert!(p.is_file(), "Missing expected OpenFOAM case file: {rel}");
        }

        let block_mesh = std::fs::read_to_string(case_dir.join("system/blockMeshDict")).unwrap();
        assert!(block_mesh.contains("convertToMeters 0.001;"));

        let mrf = std::fs::read_to_string(case_dir.join("constant/MRFProperties")).unwrap();
        assert!(mrf.contains("axis            (0 1 0);"));
        assert!(mrf.contains(&format!("{:.6}", report.omega_rad_s)));

        let control = std::fs::read_to_string(case_dir.join("system/controlDict")).unwrap();
        assert!(control.contains("type            forces;"));
        assert!(control.contains("type            surfaceFieldValue;"));

        #[cfg(unix)]
        {
            use std::os::unix::fs::PermissionsExt;
            let mode = std::fs::metadata(case_dir.join("Allrun"))
                .unwrap()
                .permissions()
                .mode();
            assert_ne!(mode & 0o111, 0, "Allrun must be executable (0o755)");
        }

        // Verify exported STL is scaled to SI meters (matching blockMeshDict convertToMeters 0.001)
        let stl_bytes = std::fs::read(&report.stl_path).unwrap();
        assert_eq!(stl_bytes.len(), 84 + report.stl_triangle_count * 50);
        let mut max_abs_m = 0.0_f32;
        for t in 0..report.stl_triangle_count {
            let base = 84 + t * 50;
            for v in 0..9 {
                let off = base + 12 + v * 4;
                let val = f32::from_le_bytes([
                    stl_bytes[off],
                    stl_bytes[off + 1],
                    stl_bytes[off + 2],
                    stl_bytes[off + 3],
                ]);
                max_abs_m = max_abs_m.max(val.abs());
            }
        }
        assert!(
            max_abs_m > 0.05 && max_abs_m < 0.25,
            "OpenFOAM STL must be scaled to SI meters (~0.10 m), got max_abs={max_abs_m}"
        );

        let p0 = std::fs::read_to_string(case_dir.join("0/p")).unwrap();
        assert!(
            p0.contains("inlet\n    {\n        type            zeroGradient;"),
            "0/p inlet must use zeroGradient when 0/U prescribes fixedValue"
        );
        assert!(
            mrf.contains("active          no;"),
            "MRFProperties must stay inactive unless rotorZone cellZone is generated"
        );

        // Cleanup temporary test directory
        let _ = std::fs::remove_dir_all(&case_dir);
    }

    #[test]
    fn thin_part_inference_identifier_sanitization_and_forces_dat_moment_parsing() {
        // Regression: thin part (1.0 < dy < 12.0 mm) must NOT panic in f64::clamp
        let mut thin = PartDocument::empty("ThinWasher_6mm");
        let mut sk = Sketch2D::new();
        sk.add_circle(0.0, 0.0, 11.0, false);
        let sk_id = thin.push_feature(
            "Skizze",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        thin.push_feature(
            "Scheibe",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_id,
                depth_mm: 6.0,
                symmetric: false,
                reverse: false,
            },
        );
        let cfg = infer_openfoam_config_from_part(&thin, None);
        assert!((cfg.body_length_mm - 6.0).abs() < 0.1);
        assert!(cfg.flush_bore_length_mm > 0.0 && cfg.flush_bore_length_mm <= 6.0);

        // Regression: leading '-' or digits must not break OpenFOAM dict keys
        assert_eq!(sanitize_case_identifier("-10000747"), "part_10000747");
        assert_eq!(sanitize_case_identifier("123_chuck"), "part_123_chuck");

        // Regression: infinite joint_gap_um must not flag chip_ingress_risk inconsistently
        let inf_res = compute_kss_windage_analysis(&OpenFoamConfig {
            joint_gap_um: f64::INFINITY,
            ..Default::default()
        });
        assert!(!inf_res.chip_ingress_risk);
        assert!(inf_res.gap_leakage_ml_min.is_finite());

        // Regression: forces.dat parser must extract moment M_y (not pressure force F_y!)
        let tmp =
            std::env::temp_dir().join(format!("hainbuch_of_forces_parse_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&tmp);
        let time_dir = tmp.join("100");
        std::fs::create_dir_all(&time_dir).unwrap();
        std::fs::write(
            time_dir.join("forces.dat"),
            "# Time (Fpx Fpy Fpz) (Fvx Fvy Fvz) (Mpx Mpy Mpz) (Mvx Mvy Mvz)\n\
             100 ((10.0 999.0 20.0) (1.0 2.0 3.0)) ((0.01 -0.04 0.02) (0.005 -0.015 0.002))\n",
        )
        .unwrap();
        let torque = parse_latest_drag_torque_y(&tmp).expect("parse forces.dat moment");
        assert!(
            (torque - 0.055).abs() < 1e-6,
            "expected |Mpy+Mvy| = 0.055 Nm (not Fpy=999 N), got {torque}"
        );
        let _ = std::fs::remove_dir_all(&tmp);
    }

    #[test]
    fn openfoam_solver_log_separates_completed_from_true_convergence() {
        let targets = default_openfoam_residual_targets();

        // 1. Reached 'End' at endTime=400 with high residuals -> completed=true, converged=false, NotConverged!
        let unconverged_log = "\
Time = 400
smoothSolver:  Solving for Ux, Initial residual = 0.012, Final residual = 0.001, No Iterations 3
smoothSolver:  Solving for Uy, Initial residual = 0.008, Final residual = 0.0005, No Iterations 3
GAMG:  Solving for p, Initial residual = 0.045, Final residual = 0.002, No Iterations 8
ExecutionTime = 12.5 s  ClockTime = 13 s

End
";
        let r_unconv = parse_openfoam_solver_log(unconverged_log, 0, &targets);
        assert!(r_unconv.completed, "process finished cleanly at End");
        assert!(
            !r_unconv.converged,
            "End alone with high residuals MUST NOT report converged=true"
        );
        assert_eq!(r_unconv.status, OpenFoamConvergenceStatus::NotConverged);
        assert_eq!(r_unconv.iterations, 400);
        assert!((r_unconv.final_residuals["p"] - 0.045).abs() < 1e-9);
        assert!(r_unconv.termination_reason.contains("NOT converged"));

        // 2. Explicit SIMPLE convergence banner WITH verified mass continuity -> Converged
        let converged_log = "\
Time = 187
smoothSolver:  Solving for Ux, Initial residual = 4.2e-05, Final residual = 3.1e-06, No Iterations 2
GAMG:  Solving for p, Initial residual = 8.5e-05, Final residual = 4.1e-06, No Iterations 5
time step continuity errors : sum local = 1.4e-07, global = -1.2e-09, cumulative = 2.8e-05

SIMPLE solution converged in 187 iterations

End
";
        let r_conv = parse_openfoam_solver_log(converged_log, 0, &targets);
        assert!(r_conv.completed);
        assert!(r_conv.converged);
        assert_eq!(r_conv.conservation_status, ConservationStatus::Verified);
        assert_eq!(r_conv.status, OpenFoamConvergenceStatus::Converged);
        assert_eq!(r_conv.iterations, 187);

        // 2b. Missing continuity diagnostics MUST NEVER pass as Converged (strict NotVerified!)
        let missing_continuity_log = "\
Time = 187
smoothSolver:  Solving for Ux, Initial residual = 4.2e-05, Final residual = 3.1e-06, No Iterations 2
GAMG:  Solving for p, Initial residual = 8.5e-05, Final residual = 4.1e-06, No Iterations 5

SIMPLE solution converged in 187 iterations

End
";
        let r_missing_mass = parse_openfoam_solver_log(missing_continuity_log, 0, &targets);
        assert!(r_missing_mass.completed);
        assert!(!r_missing_mass.converged);
        assert!(!r_missing_mass.continuity_ok);
        assert_eq!(
            r_missing_mass.conservation_status,
            ConservationStatus::Missing
        );
        assert_eq!(
            r_missing_mass.status,
            OpenFoamConvergenceStatus::NotVerified
        );

        // 3. Reached End with ALL configured residualControl fields + continuity below targets -> Converged
        let residual_ok_log = "\
Time = 250
smoothSolver:  Solving for Ux, Initial residual = 2.0e-05, Final residual = 1.0e-06, No Iterations 2
smoothSolver:  Solving for Uy, Initial residual = 3.0e-05, Final residual = 1.0e-06, No Iterations 2
smoothSolver:  Solving for Uz, Initial residual = 1.5e-05, Final residual = 1.0e-06, No Iterations 2
GAMG:  Solving for p, Initial residual = 5.0e-05, Final residual = 2.0e-06, No Iterations 4
smoothSolver:  Solving for k, Initial residual = 4.0e-05, Final residual = 2.0e-06, No Iterations 2
smoothSolver:  Solving for omega, Initial residual = 6.0e-05, Final residual = 3.0e-06, No Iterations 2
time step continuity errors : sum local = 8.0e-07, global = 1.0e-08, cumulative = 4.5e-05
End
";
        let r_res_ok = parse_openfoam_solver_log(residual_ok_log, 0, &targets);
        assert!(r_res_ok.completed && r_res_ok.converged);
        assert_eq!(r_res_ok.conservation_status, ConservationStatus::Verified);
        assert_eq!(r_res_ok.status, OpenFoamConvergenceStatus::Converged);

        // 3b. Missing configured residualControl fields (e.g. Uz, k, omega absent) MUST NOT pass as converged!
        let missing_fields_log = "\
Time = 250
smoothSolver:  Solving for Ux, Initial residual = 2.0e-05, Final residual = 1.0e-06, No Iterations 2
smoothSolver:  Solving for Uy, Initial residual = 3.0e-05, Final residual = 1.0e-06, No Iterations 2
GAMG:  Solving for p, Initial residual = 5.0e-05, Final residual = 2.0e-06, No Iterations 4
End
";
        let r_missing = parse_openfoam_solver_log(missing_fields_log, 0, &targets);
        assert!(r_missing.completed && !r_missing.converged);
        assert_eq!(r_missing.status, OpenFoamConvergenceStatus::NotConverged);
        assert!(
            r_missing.termination_reason.contains("Uz")
                && r_missing.termination_reason.contains("k")
                && r_missing.termination_reason.contains("omega"),
            "Missing fields must be explicitly named in termination_reason: {}",
            r_missing.termination_reason
        );

        // 4. Bare 'End' without any solver iterations/residuals -> completed=true, converged=false (NotConverged)
        let bare_end = "End\n";
        let r_bare = parse_openfoam_solver_log(bare_end, 0, &targets);
        assert!(r_bare.completed && !r_bare.converged);
        assert_eq!(r_bare.status, OpenFoamConvergenceStatus::NotConverged);

        // 5. Non-zero exit code -> Failed
        let r_fail =
            parse_openfoam_solver_log("FOAM FATAL ERROR: floating point exception\n", 1, &targets);
        assert!(!r_fail.completed && !r_fail.converged);
        assert_eq!(r_fail.status, OpenFoamConvergenceStatus::Failed);

        // 6. Exploding cumulative mass continuity error MUST block Converged even with SIMPLE banner!
        let bad_continuity_log = "\
Time = 120
smoothSolver:  Solving for Ux, Initial residual = 2.0e-05, Final residual = 1.0e-06, No Iterations 2
GAMG:  Solving for p, Initial residual = 5.0e-05, Final residual = 2.0e-06, No Iterations 4
time step continuity errors : sum local = 0.08, global = 0.02, cumulative = 1.45e+01
SIMPLE solution converged in 120 iterations
End
";
        let r_bad_mass = parse_openfoam_solver_log(bad_continuity_log, 0, &targets);
        assert!(r_bad_mass.completed);
        assert!(!r_bad_mass.converged);
        assert!(!r_bad_mass.continuity_ok);
        assert_eq!(r_bad_mass.conservation_status, ConservationStatus::Violated);
        assert_eq!(r_bad_mass.status, OpenFoamConvergenceStatus::NotConverged);
        assert!((r_bad_mass.final_continuity_error.unwrap() - 14.5).abs() < 1e-6);
        assert!(r_bad_mass.termination_reason.contains("Mass conservation"));

        // 6b. Cancelling cumulative error with high LOCAL continuity error MUST ALSO be caught!
        let local_bad_log = "\
Time = 135
time step continuity errors : sum local = 0.05, global = 0.0, cumulative = 1.0e-06
SIMPLE solution converged in 135 iterations
End
";
        let r_local_bad = parse_openfoam_solver_log(local_bad_log, 0, &targets);
        assert!(!r_local_bad.converged && !r_local_bad.continuity_ok);
        assert_eq!(
            r_local_bad.conservation_status,
            ConservationStatus::Violated
        );

        // 7. Bounded local + cumulative continuity error passes cleanly
        let good_continuity_log = "\
Time = 140
time step continuity errors : sum local = 1.2e-07, global = -2.0e-09, cumulative = 3.4e-05
SIMPLE solution converged in 140 iterations
End
";
        let r_good_mass = parse_openfoam_solver_log(good_continuity_log, 0, &targets);
        assert!(r_good_mass.converged && r_good_mass.continuity_ok);
        assert_eq!(
            r_good_mass.conservation_status,
            ConservationStatus::Verified
        );
        assert!((r_good_mass.final_continuity_error.unwrap() - 3.4e-5).abs() < 1e-9);

        // 8. Non-orthogonal corrector 2nd `p` solve MUST NOT overwrite unconverged outer SIMPLE `p` residual
        let non_orth_log = "\
Time = 150
smoothSolver:  Solving for Ux, Initial residual = 1.0e-05, Final residual = 1.0e-07, No Iterations 2
smoothSolver:  Solving for Uy, Initial residual = 1.0e-05, Final residual = 1.0e-07, No Iterations 2
smoothSolver:  Solving for Uz, Initial residual = 1.0e-05, Final residual = 1.0e-07, No Iterations 2
GAMG:  Solving for p, Initial residual = 0.05, Final residual = 1.0e-04, No Iterations 12
GAMG:  Solving for p, Initial residual = 1.0e-05, Final residual = 1.0e-07, No Iterations 2
smoothSolver:  Solving for k, Initial residual = 1.0e-05, Final residual = 1.0e-07, No Iterations 2
smoothSolver:  Solving for omega, Initial residual = 1.0e-05, Final residual = 1.0e-07, No Iterations 2
time step continuity errors : sum local = 1.0e-07, global = 0.0, cumulative = 1.0e-05
End
";
        let r_non_orth = parse_openfoam_solver_log(non_orth_log, 0, &targets);
        assert!(
            !r_non_orth.converged,
            "2nd non-orthogonal corrector p residual must NOT mask unconverged outer p=0.05"
        );
        assert!((r_non_orth.final_residuals["p"] - 0.05).abs() < 1e-9);

        // 9. NaN residual MUST poison earlier finite residual and prevent false convergence
        let nan_res_log = "\
Time = 10
GAMG:  Solving for p, Initial residual = 1.0e-05, Final residual = 1.0e-07, No Iterations 2
Time = 11
GAMG:  Solving for p, Initial residual = nan, Final residual = nan, No Iterations 1
time step continuity errors : sum local = 1.0e-07, global = 0.0, cumulative = 1.0e-05
SIMPLE solution converged in 11 iterations
End
";
        let r_nan_res = parse_openfoam_solver_log(nan_res_log, 0, &targets);
        assert!(!r_nan_res.converged, "NaN residual MUST block convergence");

        // 10. Partial continuity log missing `sum local` MUST report ConservationStatus::Missing
        let partial_cont_log = "\
Time = 100
time step continuity errors : cumulative = 1.0e-06
SIMPLE solution converged in 100 iterations
End
";
        let r_partial_cont = parse_openfoam_solver_log(partial_cont_log, 0, &targets);
        assert_eq!(
            r_partial_cont.conservation_status,
            ConservationStatus::Missing
        );
        assert!(!r_partial_cont.converged);

        // 11. Shared Allrun log: blockMesh emits `End`, then simpleFoam starts `Time = 1` and aborts without `End`!
        let allrun_aborted_log = "\
Writing polyMesh
End
Time = 1.0
Solving for Ux, Initial residual = 1e-6, Final residual = 1e-7, No Iterations 1
Solving for Uy, Initial residual = 1e-6, Final residual = 1e-7, No Iterations 1
Solving for Uz, Initial residual = 1e-6, Final residual = 1e-7, No Iterations 1
Solving for p, Initial residual = 1e-6, Final residual = 1e-7, No Iterations 1
Solving for k, Initial residual = 1e-6, Final residual = 1e-7, No Iterations 1
Solving for omega, Initial residual = 1e-6, Final residual = 1e-7, No Iterations 1
time step continuity errors : sum local = 1.0e-08, global = 1.0e-09, cumulative = 1.0e-08
";
        let r_allrun_abort = parse_openfoam_solver_log(allrun_aborted_log, 0, &targets);
        assert!(
            !r_allrun_abort.completed && !r_allrun_abort.converged,
            "Prior blockMesh End before Time = 1.0 must NOT count as solver completion (completed={}, converged={}, status={:?})",
            r_allrun_abort.completed,
            r_allrun_abort.converged,
            r_allrun_abort.status
        );
        assert_eq!(r_allrun_abort.iterations, 1);

        // 12. Valid Initial residual but NaN Final residual MUST poison convergence
        let nan_final_log = "\
Time = 10
Solving for Ux, Initial residual = 1e-6, Final residual = NaN, No Iterations 1
Solving for Uy, Initial residual = 1e-6, Final residual = 1e-7, No Iterations 1
Solving for Uz, Initial residual = 1e-6, Final residual = 1e-7, No Iterations 1
Solving for p, Initial residual = 1e-6, Final residual = 1e-7, No Iterations 1
Solving for k, Initial residual = 1e-6, Final residual = 1e-7, No Iterations 1
Solving for omega, Initial residual = 1e-6, Final residual = 1e-7, No Iterations 1
time step continuity errors : sum local = 1.0e-08, global = 1.0e-09, cumulative = 1.0e-08
SIMPLE solution converged in 10 iterations
End
";
        let r_nan_final = parse_openfoam_solver_log(nan_final_log, 0, &targets);
        assert!(
            !r_nan_final.converged,
            "NaN Final residual MUST block convergence even with valid Initial residual"
        );
    }

    #[test]
    fn strict_cfd_validation_rejects_invalid_inputs_instead_of_silent_defaults() {
        let bad_dia = OpenFoamConfig {
            flush_bore_count: 6,
            flush_bore_dia_mm: 0.0,
            ..OpenFoamConfig::default()
        };
        assert!(
            compute_kss_windage_analysis_strict(&bad_dia).is_err(),
            "Zero bore diameter must be rejected in strict mode (no silent 5 mm fallback)"
        );
        let preview = compute_kss_windage_analysis(&bad_dia);
        assert!(preview.used_fallback_defaults);
        assert!(preview
            .input_warnings
            .iter()
            .any(|w| w.contains("flush_bore_dia_mm")));

        let bad_nan = OpenFoamConfig {
            supply_pressure_bar: f64::NAN,
            spindle_rpm: -100.0,
            ..OpenFoamConfig::default()
        };
        let err = validate_openfoam_config(&bad_nan).unwrap_err();
        assert!(err.contains("supply_pressure_bar") && err.contains("spindle_rpm"));

        let good = compute_kss_windage_analysis_strict(&OpenFoamConfig::default())
            .expect("valid default config");
        assert!(!good.used_fallback_defaults);
        assert!(good.input_warnings.is_empty());
        assert!(good.conservation_passed);
        assert!(
            good.energy_balance_error_rel < 1e-9,
            "Analytical hydraulic balance must close tightly, got {:.3e}",
            good.energy_balance_error_rel
        );
    }
}
