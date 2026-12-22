//! Industrial ISO 261 / DIN 13 / ISO 228 Thread Engineering Database, DIN 82 Knurling,
//! DIN 76 Thread Undercuts, and Automatic Multi-Axis 3D Thread Recognition.

use hainbuch_kernel::{FaceInfo, RenderMesh, SurfaceKind};
use serde::{Deserialize, Serialize};

/// Engineering specification for a standardized ISO metric coarse, metric fine, or ISO 228 pipe thread.
///
/// Dimensions follow ISO 261 / DIN 13 (metric), ISO 228-1 (BSPP G-pipe), DIN 336 (core drill),
/// DIN EN 20273 (clearance hole medium), DIN 74 / ISO 10642 (90° countersink), and DIN 76-1 Form A
/// (thread undercut relief groove).
#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct IsoThreadSpec {
    /// Standard designation, e.g. `"M8"`, `"M8x1.0"`, `"M10"`, `"G1/4"`.
    pub designation: &'static str,
    /// Nominal major diameter `d` / `D` in mm.
    pub nominal_dia_mm: f64,
    /// Thread pitch `P` in mm.
    pub pitch_mm: f64,
    /// Exact DIN 336 core drill diameter (Kernlochbohrer) in mm.
    pub core_drill_mm: f64,
    /// Minor / root diameter `d3` (DIN 13 / ISO 724) in mm.
    pub minor_dia_mm: f64,
    /// Medium clearance hole diameter (DIN EN 20273 Durchgangsloch mittel) in mm.
    pub clearance_medium_mm: f64,
    /// Standard 90° countersink diameter in mm.
    pub countersink_90_dia_mm: f64,
    /// DIN 76-1 Form A thread undercut width `g1` in mm.
    pub din76_undercut_width_mm: f64,
    /// DIN 76-1 Form A external thread undercut diameter `dg` in mm.
    pub din76_undercut_dia_mm: f64,
    /// `true` for metric fine-pitch threads (`Feingewinde`), `false` for coarse / pipe threads.
    pub is_fine: bool,
}

impl IsoThreadSpec {
    /// Pitch diameter `d2 = d - 0.649519 * P` (ISO 724).
    pub fn pitch_diameter_mm(&self) -> f64 {
        self.nominal_dia_mm - 0.649_519 * self.pitch_mm
    }

    /// External thread profile depth `h3 = 0.613434 * P` (ISO 68-1).
    pub fn thread_depth_mm(&self) -> f64 {
        0.613_434 * self.pitch_mm
    }

    /// Radial depth of the DIN 76-1 Form A undercut groove from nominal diameter.
    pub fn din76_undercut_depth_mm(&self) -> f64 {
        (0.5 * (self.nominal_dia_mm - self.din76_undercut_dia_mm)).max(0.1)
    }

    /// Returns `true` if this entry is an ISO 228 cylindrical pipe thread (`G...`).
    pub fn is_pipe(&self) -> bool {
        self.designation.starts_with('G')
    }
}

/// Complete ISO 261 / DIN 13 Metric Coarse (`M2`..`M36`), Metric Fine, and ISO 228 Pipe (`G1/8`..`G1/2`) table.
///
/// Ordered with Metric Coarse first, Metric Fine second, and ISO 228 Pipe third so tie-breaking
/// in diameter matchers naturally prefers standard metric coarse threads.
#[allow(clippy::approx_constant)]
pub const ISO_THREAD_SPECS: &[IsoThreadSpec] = &[
    // --- ISO 261 / DIN 13 Metric Coarse (Regelgewinde M2..M36) ---
    IsoThreadSpec {
        designation: "M2",
        nominal_dia_mm: 2.0,
        pitch_mm: 0.4,
        core_drill_mm: 1.6,
        minor_dia_mm: 1.509,
        clearance_medium_mm: 2.4,
        countersink_90_dia_mm: 4.4,
        din76_undercut_width_mm: 1.4,
        din76_undercut_dia_mm: 1.4,
        is_fine: false,
    },
    IsoThreadSpec {
        designation: "M2.5",
        nominal_dia_mm: 2.5,
        pitch_mm: 0.45,
        core_drill_mm: 2.05,
        minor_dia_mm: 1.948,
        clearance_medium_mm: 2.9,
        countersink_90_dia_mm: 5.5,
        din76_undercut_width_mm: 1.6,
        din76_undercut_dia_mm: 1.8,
        is_fine: false,
    },
    IsoThreadSpec {
        designation: "M3",
        nominal_dia_mm: 3.0,
        pitch_mm: 0.5,
        core_drill_mm: 2.5,
        minor_dia_mm: 2.387,
        clearance_medium_mm: 3.4,
        countersink_90_dia_mm: 6.3,
        din76_undercut_width_mm: 1.8,
        din76_undercut_dia_mm: 2.2,
        is_fine: false,
    },
    IsoThreadSpec {
        designation: "M3.5",
        nominal_dia_mm: 3.5,
        pitch_mm: 0.6,
        core_drill_mm: 2.9,
        minor_dia_mm: 2.764,
        clearance_medium_mm: 3.9,
        countersink_90_dia_mm: 7.4,
        din76_undercut_width_mm: 2.1,
        din76_undercut_dia_mm: 2.6,
        is_fine: false,
    },
    IsoThreadSpec {
        designation: "M4",
        nominal_dia_mm: 4.0,
        pitch_mm: 0.7,
        core_drill_mm: 3.3,
        minor_dia_mm: 3.141,
        clearance_medium_mm: 4.5,
        countersink_90_dia_mm: 8.4,
        din76_undercut_width_mm: 2.4,
        din76_undercut_dia_mm: 3.0,
        is_fine: false,
    },
    IsoThreadSpec {
        designation: "M5",
        nominal_dia_mm: 5.0,
        pitch_mm: 0.8,
        core_drill_mm: 4.2,
        minor_dia_mm: 4.019,
        clearance_medium_mm: 5.5,
        countersink_90_dia_mm: 10.4,
        din76_undercut_width_mm: 2.8,
        din76_undercut_dia_mm: 3.9,
        is_fine: false,
    },
    IsoThreadSpec {
        designation: "M6",
        nominal_dia_mm: 6.0,
        pitch_mm: 1.0,
        core_drill_mm: 5.0,
        minor_dia_mm: 4.773,
        clearance_medium_mm: 6.6,
        countersink_90_dia_mm: 12.4,
        din76_undercut_width_mm: 3.5,
        din76_undercut_dia_mm: 4.7,
        is_fine: false,
    },
    IsoThreadSpec {
        designation: "M7",
        nominal_dia_mm: 7.0,
        pitch_mm: 1.0,
        core_drill_mm: 6.0,
        minor_dia_mm: 5.773,
        clearance_medium_mm: 7.6,
        countersink_90_dia_mm: 14.4,
        din76_undercut_width_mm: 3.5,
        din76_undercut_dia_mm: 5.7,
        is_fine: false,
    },
    IsoThreadSpec {
        designation: "M8",
        nominal_dia_mm: 8.0,
        pitch_mm: 1.25,
        core_drill_mm: 6.8,
        minor_dia_mm: 6.466,
        clearance_medium_mm: 9.0,
        countersink_90_dia_mm: 16.4,
        din76_undercut_width_mm: 4.0,
        din76_undercut_dia_mm: 6.2,
        is_fine: false,
    },
    IsoThreadSpec {
        designation: "M10",
        nominal_dia_mm: 10.0,
        pitch_mm: 1.5,
        core_drill_mm: 8.5,
        minor_dia_mm: 8.160,
        clearance_medium_mm: 11.0,
        countersink_90_dia_mm: 20.4,
        din76_undercut_width_mm: 4.5,
        din76_undercut_dia_mm: 7.9,
        is_fine: false,
    },
    IsoThreadSpec {
        designation: "M12",
        nominal_dia_mm: 12.0,
        pitch_mm: 1.75,
        core_drill_mm: 10.2,
        minor_dia_mm: 9.853,
        clearance_medium_mm: 13.5,
        countersink_90_dia_mm: 24.4,
        din76_undercut_width_mm: 5.0,
        din76_undercut_dia_mm: 9.5,
        is_fine: false,
    },
    IsoThreadSpec {
        designation: "M14",
        nominal_dia_mm: 14.0,
        pitch_mm: 2.0,
        core_drill_mm: 12.0,
        minor_dia_mm: 11.546,
        clearance_medium_mm: 15.5,
        countersink_90_dia_mm: 27.6,
        din76_undercut_width_mm: 5.5,
        din76_undercut_dia_mm: 11.2,
        is_fine: false,
    },
    IsoThreadSpec {
        designation: "M16",
        nominal_dia_mm: 16.0,
        pitch_mm: 2.0,
        core_drill_mm: 14.0,
        minor_dia_mm: 13.546,
        clearance_medium_mm: 17.5,
        countersink_90_dia_mm: 31.0,
        din76_undercut_width_mm: 5.5,
        din76_undercut_dia_mm: 13.2,
        is_fine: false,
    },
    IsoThreadSpec {
        designation: "M18",
        nominal_dia_mm: 18.0,
        pitch_mm: 2.5,
        core_drill_mm: 15.5,
        minor_dia_mm: 14.933,
        clearance_medium_mm: 20.0,
        countersink_90_dia_mm: 34.5,
        din76_undercut_width_mm: 6.5,
        din76_undercut_dia_mm: 14.5,
        is_fine: false,
    },
    IsoThreadSpec {
        designation: "M20",
        nominal_dia_mm: 20.0,
        pitch_mm: 2.5,
        core_drill_mm: 17.5,
        minor_dia_mm: 16.933,
        clearance_medium_mm: 22.0,
        countersink_90_dia_mm: 37.6,
        din76_undercut_width_mm: 6.5,
        din76_undercut_dia_mm: 16.5,
        is_fine: false,
    },
    IsoThreadSpec {
        designation: "M22",
        nominal_dia_mm: 22.0,
        pitch_mm: 2.5,
        core_drill_mm: 19.5,
        minor_dia_mm: 18.933,
        clearance_medium_mm: 24.0,
        countersink_90_dia_mm: 40.5,
        din76_undercut_width_mm: 6.5,
        din76_undercut_dia_mm: 18.5,
        is_fine: false,
    },
    IsoThreadSpec {
        designation: "M24",
        nominal_dia_mm: 24.0,
        pitch_mm: 3.0,
        core_drill_mm: 21.0,
        minor_dia_mm: 20.319,
        clearance_medium_mm: 26.0,
        countersink_90_dia_mm: 41.0,
        din76_undercut_width_mm: 7.5,
        din76_undercut_dia_mm: 19.8,
        is_fine: false,
    },
    IsoThreadSpec {
        designation: "M27",
        nominal_dia_mm: 27.0,
        pitch_mm: 3.0,
        core_drill_mm: 24.0,
        minor_dia_mm: 23.319,
        clearance_medium_mm: 30.0,
        countersink_90_dia_mm: 45.0,
        din76_undercut_width_mm: 7.5,
        din76_undercut_dia_mm: 22.8,
        is_fine: false,
    },
    IsoThreadSpec {
        designation: "M30",
        nominal_dia_mm: 30.0,
        pitch_mm: 3.5,
        core_drill_mm: 26.5,
        minor_dia_mm: 25.706,
        clearance_medium_mm: 33.0,
        countersink_90_dia_mm: 50.0,
        din76_undercut_width_mm: 8.5,
        din76_undercut_dia_mm: 25.1,
        is_fine: false,
    },
    IsoThreadSpec {
        designation: "M33",
        nominal_dia_mm: 33.0,
        pitch_mm: 3.5,
        core_drill_mm: 29.5,
        minor_dia_mm: 28.706,
        clearance_medium_mm: 36.0,
        countersink_90_dia_mm: 55.0,
        din76_undercut_width_mm: 8.5,
        din76_undercut_dia_mm: 28.1,
        is_fine: false,
    },
    IsoThreadSpec {
        designation: "M36",
        nominal_dia_mm: 36.0,
        pitch_mm: 4.0,
        core_drill_mm: 32.0,
        minor_dia_mm: 31.093,
        clearance_medium_mm: 39.0,
        countersink_90_dia_mm: 60.0,
        din76_undercut_width_mm: 9.5,
        din76_undercut_dia_mm: 30.4,
        is_fine: false,
    },
    // --- ISO 261 / DIN 13 Metric Fine (Feingewinde) ---
    IsoThreadSpec {
        designation: "M6x0.75",
        nominal_dia_mm: 6.0,
        pitch_mm: 0.75,
        core_drill_mm: 5.2,
        minor_dia_mm: 5.080,
        clearance_medium_mm: 6.6,
        countersink_90_dia_mm: 12.4,
        din76_undercut_width_mm: 2.6,
        din76_undercut_dia_mm: 5.0,
        is_fine: true,
    },
    IsoThreadSpec {
        designation: "M8x1.0",
        nominal_dia_mm: 8.0,
        pitch_mm: 1.0,
        core_drill_mm: 7.0,
        minor_dia_mm: 6.773,
        clearance_medium_mm: 9.0,
        countersink_90_dia_mm: 16.4,
        din76_undercut_width_mm: 3.5,
        din76_undercut_dia_mm: 6.7,
        is_fine: true,
    },
    IsoThreadSpec {
        designation: "M10x1.0",
        nominal_dia_mm: 10.0,
        pitch_mm: 1.0,
        core_drill_mm: 9.0,
        minor_dia_mm: 8.773,
        clearance_medium_mm: 11.0,
        countersink_90_dia_mm: 20.4,
        din76_undercut_width_mm: 3.5,
        din76_undercut_dia_mm: 8.7,
        is_fine: true,
    },
    IsoThreadSpec {
        designation: "M10x1.25",
        nominal_dia_mm: 10.0,
        pitch_mm: 1.25,
        core_drill_mm: 8.8,
        minor_dia_mm: 8.466,
        clearance_medium_mm: 11.0,
        countersink_90_dia_mm: 20.4,
        din76_undercut_width_mm: 4.0,
        din76_undercut_dia_mm: 8.2,
        is_fine: true,
    },
    IsoThreadSpec {
        designation: "M12x1.25",
        nominal_dia_mm: 12.0,
        pitch_mm: 1.25,
        core_drill_mm: 10.8,
        minor_dia_mm: 10.466,
        clearance_medium_mm: 13.5,
        countersink_90_dia_mm: 24.4,
        din76_undercut_width_mm: 4.0,
        din76_undercut_dia_mm: 10.2,
        is_fine: true,
    },
    IsoThreadSpec {
        designation: "M12x1.5",
        nominal_dia_mm: 12.0,
        pitch_mm: 1.5,
        core_drill_mm: 10.5,
        minor_dia_mm: 10.160,
        clearance_medium_mm: 13.5,
        countersink_90_dia_mm: 24.4,
        din76_undercut_width_mm: 4.5,
        din76_undercut_dia_mm: 9.9,
        is_fine: true,
    },
    IsoThreadSpec {
        designation: "M14x1.5",
        nominal_dia_mm: 14.0,
        pitch_mm: 1.5,
        core_drill_mm: 12.5,
        minor_dia_mm: 12.160,
        clearance_medium_mm: 15.5,
        countersink_90_dia_mm: 27.6,
        din76_undercut_width_mm: 4.5,
        din76_undercut_dia_mm: 11.9,
        is_fine: true,
    },
    IsoThreadSpec {
        designation: "M16x1.5",
        nominal_dia_mm: 16.0,
        pitch_mm: 1.5,
        core_drill_mm: 14.5,
        minor_dia_mm: 14.160,
        clearance_medium_mm: 17.5,
        countersink_90_dia_mm: 31.0,
        din76_undercut_width_mm: 4.5,
        din76_undercut_dia_mm: 13.9,
        is_fine: true,
    },
    IsoThreadSpec {
        designation: "M20x1.5",
        nominal_dia_mm: 20.0,
        pitch_mm: 1.5,
        core_drill_mm: 18.5,
        minor_dia_mm: 18.160,
        clearance_medium_mm: 22.0,
        countersink_90_dia_mm: 37.6,
        din76_undercut_width_mm: 4.5,
        din76_undercut_dia_mm: 17.9,
        is_fine: true,
    },
    IsoThreadSpec {
        designation: "M24x1.5",
        nominal_dia_mm: 24.0,
        pitch_mm: 1.5,
        core_drill_mm: 22.5,
        minor_dia_mm: 22.160,
        clearance_medium_mm: 26.0,
        countersink_90_dia_mm: 41.0,
        din76_undercut_width_mm: 4.5,
        din76_undercut_dia_mm: 21.9,
        is_fine: true,
    },
    IsoThreadSpec {
        designation: "M30x1.5",
        nominal_dia_mm: 30.0,
        pitch_mm: 1.5,
        core_drill_mm: 28.5,
        minor_dia_mm: 28.160,
        clearance_medium_mm: 33.0,
        countersink_90_dia_mm: 50.0,
        din76_undercut_width_mm: 4.5,
        din76_undercut_dia_mm: 27.9,
        is_fine: true,
    },
    // --- ISO 228-1 Whitworth Pipe Threads (Rohrgewinde G1/8..G1/2) ---
    IsoThreadSpec {
        designation: "G1/8",
        nominal_dia_mm: 9.728,
        pitch_mm: 0.907,
        core_drill_mm: 8.8,
        minor_dia_mm: 8.566,
        clearance_medium_mm: 10.5,
        countersink_90_dia_mm: 11.5,
        din76_undercut_width_mm: 3.2,
        din76_undercut_dia_mm: 8.2,
        is_fine: false,
    },
    IsoThreadSpec {
        designation: "G1/4",
        nominal_dia_mm: 13.157,
        pitch_mm: 1.337,
        core_drill_mm: 11.8,
        minor_dia_mm: 11.445,
        clearance_medium_mm: 14.0,
        countersink_90_dia_mm: 15.0,
        din76_undercut_width_mm: 4.2,
        din76_undercut_dia_mm: 11.1,
        is_fine: false,
    },
    IsoThreadSpec {
        designation: "G3/8",
        nominal_dia_mm: 16.662,
        pitch_mm: 1.337,
        core_drill_mm: 15.25,
        minor_dia_mm: 14.950,
        clearance_medium_mm: 17.5,
        countersink_90_dia_mm: 18.5,
        din76_undercut_width_mm: 4.2,
        din76_undercut_dia_mm: 14.6,
        is_fine: false,
    },
    IsoThreadSpec {
        designation: "G1/2",
        nominal_dia_mm: 20.955,
        pitch_mm: 1.814,
        core_drill_mm: 19.0,
        minor_dia_mm: 18.631,
        clearance_medium_mm: 22.0,
        countersink_90_dia_mm: 23.0,
        din76_undercut_width_mm: 5.2,
        din76_undercut_dia_mm: 18.2,
        is_fine: false,
    },
];

/// Looks up an [`IsoThreadSpec`] by designation (case-insensitive).
///
/// Accepts formats such as `"M8"`, `"m10"`, `"M8x1.25"`, `"M8×1.25"`, `"M8 x 1,25"`,
/// `"M8x1"`, `"M8x1.0"`, `"M8 LH"`, `"M8-6H"`, `"G1/4"`, `"G 1/4\""`, etc.
pub fn lookup_thread_spec(designation: &str) -> Option<&'static IsoThreadSpec> {
    let mut norm = String::with_capacity(designation.len());
    for ch in designation.trim().chars() {
        match ch {
            '×' | '*' => norm.push('X'),
            ',' => norm.push('.'),
            '"' | ' ' | '\t' => {}
            c => norm.push(c.to_ascii_uppercase()),
        }
    }
    if norm.is_empty() {
        return None;
    }

    // Strip common trailing handedness / ISO tolerance class tokens iteratively
    // so combined designations like "M8-6H LH" or "M12x1.5-6g-LH" resolve cleanly.
    loop {
        let mut stripped_any = false;
        for suffix in [
            "-LH", "-RH", "LH", "RH", "-6H", "-6G", "-5H", "-4G", "-4H", "-7H", "-8G", "6H", "6G",
        ] {
            if let Some(stripped) = norm.strip_suffix(suffix) {
                if !stripped.is_empty() {
                    norm = stripped.to_string();
                    stripped_any = true;
                    break;
                }
            }
        }
        if !stripped_any {
            break;
        }
    }

    // 1. Direct exact string match against canonical table designations
    for spec in ISO_THREAD_SPECS {
        if spec.designation.eq_ignore_ascii_case(&norm) {
            return Some(spec);
        }
    }

    // 2. Metric thread with explicit pitch: "M<nom>X<pitch>" (matches both coarse and fine!)
    if let Some(rest) = norm.strip_prefix('M') {
        if let Some((nom_s, pitch_s)) = rest.split_once('X') {
            let nom: f64 = nom_s.parse().ok()?;
            let pitch: f64 = pitch_s.parse().ok()?;
            return ISO_THREAD_SPECS.iter().find(|s| {
                s.designation.starts_with('M')
                    && (s.nominal_dia_mm - nom).abs() < 1e-3
                    && (s.pitch_mm - pitch).abs() < 1e-3
            });
        }
        // Metric nominal without pitch -> match coarse metric thread (e.g. "M8.0" -> M8)
        if let Ok(nom) = rest.parse::<f64>() {
            return ISO_THREAD_SPECS.iter().find(|s| {
                s.designation.starts_with('M')
                    && !s.is_fine
                    && (s.nominal_dia_mm - nom).abs() < 1e-3
            });
        }
    }

    // 3. Pipe thread fallback (e.g. "G1/4")
    if norm.starts_with('G') {
        return ISO_THREAD_SPECS
            .iter()
            .find(|s| s.designation.eq_ignore_ascii_case(&norm));
    }

    None
}

/// Finds the closest [`IsoThreadSpec`] whose DIN 336 core drill diameter matches `dia_mm`
/// within `±tol_mm`.
///
/// Ties (within `1e-4 mm`) prefer metric coarse over metric fine and ISO 228 pipe threads.
pub fn match_internal_core_diameter(dia_mm: f64, tol_mm: f64) -> Option<&'static IsoThreadSpec> {
    if !dia_mm.is_finite() || !tol_mm.is_finite() || dia_mm <= 0.0 || tol_mm < 0.0 {
        return None;
    }
    let mut best: Option<(&'static IsoThreadSpec, f64, usize)> = None;
    for (idx, spec) in ISO_THREAD_SPECS.iter().enumerate() {
        let err = (spec.core_drill_mm - dia_mm).abs();
        if err <= tol_mm + 1e-9 {
            let replace = match best {
                None => true,
                Some((_, best_err, best_idx)) => {
                    err + 1e-4 < best_err || ((err - best_err).abs() <= 1e-4 && idx < best_idx)
                }
            };
            if replace {
                best = Some((spec, err, idx));
            }
        }
    }
    best.map(|(spec, _, _)| spec)
}

/// Finds the closest [`IsoThreadSpec`] whose external nominal diameter matches `dia_mm`
/// within `±tol_mm`.
///
/// Ties (e.g. `M12` coarse vs `M12x1.5` fine) always prefer standard coarse (`!is_fine`) threads.
pub fn match_external_nominal_diameter(dia_mm: f64, tol_mm: f64) -> Option<&'static IsoThreadSpec> {
    if !dia_mm.is_finite() || !tol_mm.is_finite() || dia_mm <= 0.0 || tol_mm < 0.0 {
        return None;
    }
    let mut best: Option<(&'static IsoThreadSpec, f64, usize)> = None;
    for (idx, spec) in ISO_THREAD_SPECS.iter().enumerate() {
        let err = (spec.nominal_dia_mm - dia_mm).abs();
        if err <= tol_mm + 1e-9 {
            let replace = match best {
                None => true,
                Some((_, best_err, best_idx)) => {
                    err + 1e-4 < best_err || ((err - best_err).abs() <= 1e-4 && idx < best_idx)
                }
            };
            if replace {
                best = Some((spec, err, idx));
            }
        }
    }
    best.map(|(spec, _, _)| spec)
}

/// DIN 82 standardized knurling patterns (Rändelformen).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum KnurlPattern {
    /// Achsparallel (RAA) — straight axial grooves.
    StraightRAA,
    /// Kreuzrändel (RGE) — diamond cross-hatch (±30°), raised peaks.
    DiamondRGE,
    /// Linksrändel (RBL) — left-hand spiral (-30°).
    LeftRBL,
    /// Rechtsrändel (RBR) — right-hand spiral (+30°).
    RightRBR,
}

/// DIN 82 standardized knurling pitches `t` in mm.
pub const DIN82_PITCHES_MM: [f64; 6] = [0.5, 0.6, 0.8, 1.0, 1.2, 1.6];

impl KnurlPattern {
    pub const ALL: [KnurlPattern; 4] = [
        KnurlPattern::StraightRAA,
        KnurlPattern::DiamondRGE,
        KnurlPattern::LeftRBL,
        KnurlPattern::RightRBR,
    ];

    /// DIN 82 pattern code (`"RAA"`, `"RGE"`, `"RBL"`, `"RBR"`).
    pub fn code(&self) -> &'static str {
        match self {
            KnurlPattern::StraightRAA => "RAA",
            KnurlPattern::DiamondRGE => "RGE",
            KnurlPattern::LeftRBL => "RBL",
            KnurlPattern::RightRBR => "RBR",
        }
    }

    /// Parses a DIN 82 pattern code (case-insensitive).
    pub fn from_code(code: &str) -> Option<Self> {
        match code.trim().to_ascii_uppercase().as_str() {
            "RAA" | "STRAIGHT" | "PARALLEL" => Some(KnurlPattern::StraightRAA),
            "RGE" | "DIAMOND" | "KREUZ" => Some(KnurlPattern::DiamondRGE),
            "RBL" | "LEFT" | "LINKS" => Some(KnurlPattern::LeftRBL),
            "RBR" | "RIGHT" | "RECHTS" => Some(KnurlPattern::RightRBR),
            _ => None,
        }
    }

    /// German engineering UI label.
    pub fn label_de(&self) -> &'static str {
        match self {
            KnurlPattern::StraightRAA => "RAA – Achsparallel (gerade)",
            KnurlPattern::DiamondRGE => "RGE – Kreuzrändel (Spitzen erhöht, ±30°)",
            KnurlPattern::LeftRBL => "RBL – Linksrändel (-30°)",
            KnurlPattern::RightRBR => "RBR – Rechtsrändel (+30°)",
        }
    }

    /// Kernel FFI pattern code matching `BrepSolid::apply_knurl`.
    pub fn to_kernel_code(&self) -> u8 {
        match self {
            KnurlPattern::StraightRAA => 0,
            KnurlPattern::DiamondRGE => 1,
            KnurlPattern::LeftRBL => 2,
            KnurlPattern::RightRBR => 3,
        }
    }

    /// Returns the mirrored DIN 82 knurling pattern (`LeftRBL` <-> `RightRBR`).
    pub fn mirrored(self) -> Self {
        match self {
            KnurlPattern::LeftRBL => KnurlPattern::RightRBR,
            KnurlPattern::RightRBR => KnurlPattern::LeftRBL,
            KnurlPattern::StraightRAA => KnurlPattern::StraightRAA,
            KnurlPattern::DiamondRGE => KnurlPattern::DiamondRGE,
        }
    }

    /// Standardized DIN 82 drawing callout string, e.g. `"RGE 0,8 DIN 82"`.
    pub fn din82_callout(&self, pitch_mm: f64) -> String {
        let p_str = if (pitch_mm * 10.0 - (pitch_mm * 10.0).round()).abs() < 1e-4 {
            format!("{:.1}", pitch_mm).replace('.', ",")
        } else {
            format!("{:.2}", pitch_mm)
                .trim_end_matches('0')
                .replace('.', ",")
        };
        format!("{} {} DIN 82", self.code(), p_str)
    }
}

/// Origin / confidence category of a detected thread on a 3D CAD part.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum ThreadDetectionSource {
    /// Defined explicitly in the parametric feature tree.
    ExplicitFeature,
    /// Recognized automatically from an internal cylindrical core-drill diameter (DIN 336).
    IsoCoreDrillMatch,
    /// Recognized automatically from an external cylindrical shaft matching an ISO nominal diameter.
    IsoExternalNominalMatch,
    /// Recognized automatically from modeled 3D helical thread faces (`BSpline`/`Other` cluster).
    Modeled3DHelix,
}

/// A recognized or explicitly authored thread on any 3D axis (X, Y, Z, or arbitrary tilted axis).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DetectedThread {
    pub face_id: u32,
    pub designation: String,
    pub nominal_dia_mm: f64,
    pub pitch_mm: f64,
    pub core_dia_mm: f64,
    pub length_mm: f64,
    pub axis_origin: [f64; 3],
    pub axis_dir: [f64; 3],
    pub is_internal: bool,
    pub left_hand: bool,
    pub modeled_3d: bool,
    pub source: ThreadDetectionSource,
    pub confidence: f64,
    pub label_de: String,
}

impl DetectedThread {
    /// Constructs an authoritative `ExplicitFeature` thread (`confidence = 1.0`).
    #[allow(clippy::too_many_arguments)]
    pub fn explicit(
        face_id: u32,
        designation: &str,
        nominal_dia_mm: f64,
        pitch_mm: f64,
        core_dia_mm: f64,
        length_mm: f64,
        axis_origin: [f64; 3],
        axis_dir: [f64; 3],
        is_internal: bool,
        left_hand: bool,
        modeled_3d: bool,
    ) -> Self {
        let base_desig = strip_handedness_suffix(designation);
        let full_desig = if left_hand {
            format!("{base_desig} LH")
        } else {
            base_desig.to_string()
        };
        let label_de = format_thread_label_de(
            base_desig,
            is_internal,
            left_hand,
            pitch_mm,
            core_dia_mm,
            ThreadDetectionSource::ExplicitFeature,
        );
        Self {
            face_id,
            designation: full_desig,
            nominal_dia_mm,
            pitch_mm,
            core_dia_mm,
            length_mm,
            axis_origin,
            axis_dir: normalize_or_default(axis_dir),
            is_internal,
            left_hand,
            modeled_3d,
            source: ThreadDetectionSource::ExplicitFeature,
            confidence: 1.0,
            label_de,
        }
    }

    /// Mirrors this thread across a plane `(plane_origin, plane_normal)`, flipping handedness
    /// (`RH` <-> `LH`) and updating `designation` and `label_de` accordingly.
    pub fn mirrored(&self, plane_origin: [f64; 3], plane_normal: [f64; 3]) -> Self {
        let n = normalize_or_default(plane_normal);
        let d_o = v3_dot(v3_sub(self.axis_origin, plane_origin), n);
        let new_origin = v3_sub(self.axis_origin, v3_scale(n, 2.0 * d_o));
        let d_v = v3_dot(self.axis_dir, n);
        let new_dir = normalize_or_default(v3_sub(self.axis_dir, v3_scale(n, 2.0 * d_v)));
        let new_left_hand = !self.left_hand;
        let base_desig = strip_handedness_suffix(&self.designation);
        let new_desig = if new_left_hand {
            format!("{base_desig} LH")
        } else {
            base_desig.to_string()
        };
        let new_label_de = format_thread_label_de(
            base_desig,
            self.is_internal,
            new_left_hand,
            self.pitch_mm,
            self.core_dia_mm,
            self.source,
        );
        Self {
            face_id: 0,
            designation: new_desig,
            nominal_dia_mm: self.nominal_dia_mm,
            pitch_mm: self.pitch_mm,
            core_dia_mm: self.core_dia_mm,
            length_mm: self.length_mm,
            axis_origin: new_origin,
            axis_dir: new_dir,
            is_internal: self.is_internal,
            left_hand: new_left_hand,
            modeled_3d: self.modeled_3d,
            source: self.source,
            confidence: self.confidence,
            label_de: new_label_de,
        }
    }

    /// Translates this thread by `delta` (for linear patterns).
    pub fn translated(&self, delta: [f64; 3]) -> Self {
        let mut copy = self.clone();
        copy.face_id = 0;
        copy.axis_origin = v3_add(self.axis_origin, delta);
        copy
    }

    /// Rotates this thread around an axis `(origin, axis_dir)` by `angle_rad` (for circular patterns).
    pub fn rotated_around_axis(
        &self,
        origin: [f64; 3],
        axis_dir: [f64; 3],
        angle_rad: f64,
    ) -> Self {
        let u = normalize_or_default(axis_dir);
        let rel = v3_sub(self.axis_origin, origin);
        let rot_rel = rodrigues_rotate(rel, u, angle_rad);
        let rot_dir = normalize_or_default(rodrigues_rotate(self.axis_dir, u, angle_rad));
        let mut copy = self.clone();
        copy.face_id = 0;
        copy.axis_origin = v3_add(origin, rot_rel);
        copy.axis_dir = rot_dir;
        copy
    }
}

fn strip_handedness_suffix(designation: &str) -> &str {
    let mut s = designation.trim();
    loop {
        let upper = s.to_ascii_uppercase();
        if let Some(prefix) = upper
            .strip_suffix(" LH")
            .or_else(|| upper.strip_suffix("-LH"))
            .or_else(|| upper.strip_suffix(" RH"))
            .or_else(|| upper.strip_suffix("-RH"))
        {
            s = s[..prefix.len()].trim_end();
        } else if upper.len() > 2 && (upper.ends_with("LH") || upper.ends_with("RH")) {
            let cut = s.len() - 2;
            s = s[..cut].trim_end_matches([' ', '-']);
        } else {
            break;
        }
    }
    s
}

fn v3_cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn rodrigues_rotate(v: [f64; 3], unit_axis: [f64; 3], angle_rad: f64) -> [f64; 3] {
    let (s, c) = angle_rad.sin_cos();
    let k_cross_v = v3_cross(unit_axis, v);
    let k_dot_v = v3_dot(unit_axis, v);
    [
        v[0] * c + k_cross_v[0] * s + unit_axis[0] * k_dot_v * (1.0 - c),
        v[1] * c + k_cross_v[1] * s + unit_axis[1] * k_dot_v * (1.0 - c),
        v[2] * c + k_cross_v[2] * s + unit_axis[2] * k_dot_v * (1.0 - c),
    ]
}

/// A recognized or explicitly authored DIN 82 knurled cylindrical surface.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DetectedKnurl {
    pub face_id: u32,
    pub pattern: KnurlPattern,
    pub pitch_mm: f64,
    pub diameter_mm: f64,
    pub length_mm: f64,
    pub axis_origin: [f64; 3],
    pub axis_dir: [f64; 3],
    pub callout: String,
}

impl DetectedKnurl {
    pub fn new(
        face_id: u32,
        pattern: KnurlPattern,
        pitch_mm: f64,
        diameter_mm: f64,
        length_mm: f64,
        axis_origin: [f64; 3],
        axis_dir: [f64; 3],
    ) -> Self {
        let callout = pattern.din82_callout(pitch_mm);
        Self {
            face_id,
            pattern,
            pitch_mm,
            diameter_mm,
            length_mm,
            axis_origin,
            axis_dir: normalize_or_default(axis_dir),
            callout,
        }
    }

    /// Mirrors this knurl across a plane `(plane_origin, plane_normal)`, flipping helical
    /// handedness (`RBL` <-> `RBR`) and updating the DIN 82 `callout`.
    pub fn mirrored(&self, plane_origin: [f64; 3], plane_normal: [f64; 3]) -> Self {
        let n = normalize_or_default(plane_normal);
        let d_o = v3_dot(v3_sub(self.axis_origin, plane_origin), n);
        let new_origin = v3_sub(self.axis_origin, v3_scale(n, 2.0 * d_o));
        let d_v = v3_dot(self.axis_dir, n);
        let new_dir = normalize_or_default(v3_sub(self.axis_dir, v3_scale(n, 2.0 * d_v)));
        let new_pattern = self.pattern.mirrored();
        Self {
            face_id: 0,
            pattern: new_pattern,
            pitch_mm: self.pitch_mm,
            diameter_mm: self.diameter_mm,
            length_mm: self.length_mm,
            axis_origin: new_origin,
            axis_dir: new_dir,
            callout: new_pattern.din82_callout(self.pitch_mm),
        }
    }

    /// Translates this knurl by `delta` (for linear patterns).
    pub fn translated(&self, delta: [f64; 3]) -> Self {
        let mut copy = self.clone();
        copy.face_id = 0;
        copy.axis_origin = v3_add(self.axis_origin, delta);
        copy
    }

    /// Rotates this knurl around an axis `(origin, axis_dir)` by `angle_rad` (for circular patterns).
    pub fn rotated_around_axis(
        &self,
        origin: [f64; 3],
        axis_dir: [f64; 3],
        angle_rad: f64,
    ) -> Self {
        let u = normalize_or_default(axis_dir);
        let rel = v3_sub(self.axis_origin, origin);
        let rot_rel = rodrigues_rotate(rel, u, angle_rad);
        let rot_dir = normalize_or_default(rodrigues_rotate(self.axis_dir, u, angle_rad));
        let mut copy = self.clone();
        copy.face_id = 0;
        copy.axis_origin = v3_add(origin, rot_rel);
        copy.axis_dir = rot_dir;
        copy
    }
}

// ============================================================================
// Pure 3D Vector Helpers (axis-independent, works on X/Y/Z and arbitrary axes)
// ============================================================================

#[inline]
fn v3_add(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

#[inline]
fn v3_sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

#[inline]
fn v3_scale(a: [f64; 3], s: f64) -> [f64; 3] {
    [a[0] * s, a[1] * s, a[2] * s]
}

#[inline]
fn v3_dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

#[inline]
fn v3_len(a: [f64; 3]) -> f64 {
    v3_dot(a, a).sqrt()
}

fn v3_normalize(a: [f64; 3]) -> Option<[f64; 3]> {
    if !a[0].is_finite() || !a[1].is_finite() || !a[2].is_finite() {
        return None;
    }
    let len = v3_len(a);
    if !len.is_finite() || len < 1e-9 {
        return None;
    }
    Some([a[0] / len, a[1] / len, a[2] / len])
}

fn normalize_or_default(a: [f64; 3]) -> [f64; 3] {
    v3_normalize(a).unwrap_or([0.0, 0.0, 1.0])
}

/// Canonicalizes a unit direction so opposite orientations map to the same representative sign.
fn canonical_unit(u: [f64; 3]) -> [f64; 3] {
    if u[0].abs() > 1e-6 {
        if u[0] < 0.0 {
            [-u[0], -u[1], -u[2]]
        } else {
            u
        }
    } else if u[1].abs() > 1e-6 {
        if u[1] < 0.0 {
            [-u[0], -u[1], -u[2]]
        } else {
            u
        }
    } else if u[2] < 0.0 {
        [-u[0], -u[1], -u[2]]
    } else {
        u
    }
}

#[inline]
fn to_f64_3(p: [f32; 3]) -> [f64; 3] {
    [p[0] as f64, p[1] as f64, p[2] as f64]
}

/// Perpendicular distance from point `p` to infinite line `(line_origin, unit_dir)`.
fn point_to_axis_dist(p: [f64; 3], line_origin: [f64; 3], unit_dir: [f64; 3]) -> f64 {
    let d = v3_sub(p, line_origin);
    let proj = v3_dot(d, unit_dir);
    let perp = v3_sub(d, v3_scale(unit_dir, proj));
    v3_len(perp)
}

/// Returns `true` if two axes are parallel within `angle_cos_min` and separated radially by `<= radial_tol_mm`.
fn axes_coaxial(
    o1: [f64; 3],
    d1: [f64; 3],
    o2: [f64; 3],
    d2: [f64; 3],
    angle_cos_min: f64,
    radial_tol_mm: f64,
) -> bool {
    let (Some(u1), Some(u2)) = (v3_normalize(d1), v3_normalize(d2)) else {
        return false;
    };
    if v3_dot(u1, u2).abs() < angle_cos_min {
        return false;
    }
    point_to_axis_dist(o2, o1, u1) <= radial_tol_mm
}

fn format_de_mm(val: f64) -> String {
    let rounded_2 = (val * 100.0).round() / 100.0;
    if (rounded_2 - rounded_2.round()).abs() < 1e-4 {
        format!("{}", rounded_2.round() as i64)
    } else if (rounded_2 * 10.0 - (rounded_2 * 10.0).round()).abs() < 1e-4 {
        format!("{:.1}", rounded_2).replace('.', ",")
    } else {
        format!("{:.2}", rounded_2).replace('.', ",")
    }
}

fn format_thread_label_de(
    designation: &str,
    is_internal: bool,
    left_hand: bool,
    pitch_mm: f64,
    core_dia_mm: f64,
    source: ThreadDetectionSource,
) -> String {
    let kind = if is_internal {
        "Innengewinde"
    } else {
        "Außengewinde"
    };
    let lh = if left_hand { " LH" } else { "" };
    match source {
        ThreadDetectionSource::IsoCoreDrillMatch => format!(
            "{} {}{} (Kernloch Ø{} mm, P={} mm)",
            kind,
            designation,
            lh,
            format_de_mm(core_dia_mm),
            format_de_mm(pitch_mm)
        ),
        ThreadDetectionSource::Modeled3DHelix => format!(
            "3D-{} {}{} (modelliert, P={} mm)",
            kind,
            designation,
            lh,
            format_de_mm(pitch_mm)
        ),
        ThreadDetectionSource::IsoExternalNominalMatch => format!(
            "{} {}{} (Schaft-Ø-Erkennung, P={} mm)",
            kind,
            designation,
            lh,
            format_de_mm(pitch_mm)
        ),
        ThreadDetectionSource::ExplicitFeature => format!(
            "{} {}{} (P={} mm)",
            kind,
            designation,
            lh,
            format_de_mm(pitch_mm)
        ),
    }
}

// ============================================================================
// Axial Extent Extraction for Cylindrical Faces (Exact on ANY 3D Axis)
// ============================================================================

/// Computes `(axis_origin_ref, unit_dir, t_min, t_max)` for a cylindrical face along its axis.
///
/// Uses exact mesh vertices when present, and falls back to exact radial-leak-compensated AABB
/// projection (and area fallback) when `RenderMesh.positions` is empty.
pub fn cylinder_face_axial_interval(
    face: &FaceInfo,
    mesh: &RenderMesh,
) -> Option<([f64; 3], [f64; 3], f64, f64)> {
    let dir = canonical_unit(v3_normalize(to_f64_3(face.normal))?);
    let r = face.radius_mm;
    if !r.is_finite() || r <= 1e-4 {
        return None;
    }

    let bmin = to_f64_3(face.bbox_min);
    let bmax = to_f64_3(face.bbox_max);
    let has_bbox = (bmax[0] - bmin[0]).abs() > 1e-5
        || (bmax[1] - bmin[1]).abs() > 1e-5
        || (bmax[2] - bmin[2]).abs() > 1e-5;
    let bbox_center = v3_scale(v3_add(bmin, bmax), 0.5);
    let centroid = to_f64_3(face.centroid);

    // Choose reliable axis reference point: OCCT populates `axis_origin` on the cylinder axis,
    // while minimal synthetic fixtures may leave `axis_origin = [0,0,0]`.
    let raw_origin = to_f64_3(face.axis_origin);
    let axis_ref = if point_to_axis_dist(centroid, raw_origin, dir) <= r + 0.5
        || (has_bbox && point_to_axis_dist(bbox_center, raw_origin, dir) <= r + 0.5)
    {
        raw_origin
    } else if has_bbox {
        bbox_center
    } else {
        centroid
    };

    // 1. Exact vertex projection if mesh triangulation is present
    if !mesh.positions.is_empty() && mesh.positions.len() == mesh.vert_face_ids.len() {
        let mut t_min = f64::INFINITY;
        let mut t_max = f64::NEG_INFINITY;
        let mut count = 0usize;
        for (pos, &fid) in mesh.positions.iter().zip(mesh.vert_face_ids.iter()) {
            if fid == face.id {
                let p = to_f64_3(*pos);
                let t = v3_dot(v3_sub(p, axis_ref), dir);
                if t < t_min {
                    t_min = t;
                }
                if t > t_max {
                    t_max = t;
                }
                count += 1;
            }
        }
        if count >= 2 && t_max > t_min + 1e-5 {
            return Some((axis_ref, dir, t_min, t_max));
        }
    }

    // 2. Exact radial-leak-compensated AABB projection along arbitrary 3D axis `dir`
    if has_bbox {
        let dx = (bmax[0] - bmin[0]).abs();
        let dy = (bmax[1] - bmin[1]).abs();
        let dz = (bmax[2] - bmin[2]).abs();
        let span_aabb = dir[0].abs() * dx + dir[1].abs() * dy + dir[2].abs() * dz;
        let radial_leak = 2.0
            * r
            * (dir[0].abs() * (1.0 - dir[0] * dir[0]).max(0.0).sqrt()
                + dir[1].abs() * (1.0 - dir[1] * dir[1]).max(0.0).sqrt()
                + dir[2].abs() * (1.0 - dir[2] * dir[2]).max(0.0).sqrt());
        let len_est = (span_aabb - radial_leak).max(0.0);
        if len_est > 1e-3 {
            let t_mid = v3_dot(v3_sub(bbox_center, axis_ref), dir);
            return Some((axis_ref, dir, t_mid - 0.5 * len_est, t_mid + 0.5 * len_est));
        }
    }

    // 3. Area fallback (assuming full cylinder)
    if face.area_mm2.is_finite() && face.area_mm2 > 1e-5 {
        let len_est = face.area_mm2 / (2.0 * std::f64::consts::PI * r);
        let t_mid = v3_dot(v3_sub(centroid, axis_ref), dir);
        return Some((axis_ref, dir, t_mid - 0.5 * len_est, t_mid + 0.5 * len_est));
    }

    None
}

/// Coaxial merged group of one or more split cylindrical faces belonging to the same bore or shaft.
struct CylinderGroup {
    face_ids: Vec<u32>,
    is_internal: bool,
    axis_ref: [f64; 3],
    axis_dir: [f64; 3],
    radius_sum: f64,
    radius_count: usize,
    t_min: f64,
    t_max: f64,
    total_area_mm2: f64,
}

impl CylinderGroup {
    fn avg_radius(&self) -> f64 {
        self.radius_sum / (self.radius_count.max(1) as f64)
    }

    fn length_mm(&self) -> f64 {
        (self.t_max - self.t_min).max(0.0)
    }

    fn axis_midpoint(&self) -> [f64; 3] {
        let t_mid = 0.5 * (self.t_min + self.t_max);
        v3_add(self.axis_ref, v3_scale(self.axis_dir, t_mid))
    }

    fn primary_face_id(&self) -> u32 {
        self.face_ids.iter().copied().min().unwrap_or(0)
    }

    /// Ratio of observed surface area to a full 360° cylinder of the same radius and axial span.
    fn angular_coverage(&self) -> Option<f64> {
        let len = self.length_mm();
        let r = self.avg_radius();
        if self.total_area_mm2 <= 1e-6 || len <= 1e-6 || r <= 1e-6 {
            return None;
        }
        let full_area = 2.0 * std::f64::consts::PI * r * len;
        Some(self.total_area_mm2 / full_area)
    }
}

fn group_coaxial_cylinders(mesh: &RenderMesh) -> Vec<CylinderGroup> {
    let mut groups: Vec<CylinderGroup> = Vec::new();

    for face in &mesh.faces {
        if !(face.is_cylindrical || face.surface_type == SurfaceKind::Cylinder) {
            continue;
        }
        let Some((axis_ref, axis_dir, t_min, t_max)) = cylinder_face_axial_interval(face, mesh)
        else {
            continue;
        };

        let mut merged = false;
        for g in &mut groups {
            if g.is_internal != face.is_internal {
                continue;
            }
            let r_tol = (0.01 * g.avg_radius()).max(0.05);
            if (face.radius_mm - g.avg_radius()).abs() > r_tol {
                continue;
            }
            if !axes_coaxial(g.axis_ref, g.axis_dir, axis_ref, axis_dir, 0.995, 0.15) {
                continue;
            }
            // Project face's axial endpoints into group's axis parameter frame
            let p_lo = v3_add(axis_ref, v3_scale(axis_dir, t_min));
            let p_hi = v3_add(axis_ref, v3_scale(axis_dir, t_max));
            let gt_a = v3_dot(v3_sub(p_lo, g.axis_ref), g.axis_dir);
            let gt_b = v3_dot(v3_sub(p_hi, g.axis_ref), g.axis_dir);
            let (ft_min, ft_max) = if gt_a <= gt_b {
                (gt_a, gt_b)
            } else {
                (gt_b, gt_a)
            };

            // Merge split halves or contiguous axial segments (gap <= 0.5 mm)
            if ft_min <= g.t_max + 0.5 && ft_max >= g.t_min - 0.5 {
                g.face_ids.push(face.id);
                g.radius_sum += face.radius_mm;
                g.radius_count += 1;
                g.t_min = g.t_min.min(ft_min);
                g.t_max = g.t_max.max(ft_max);
                if face.area_mm2.is_finite() && face.area_mm2 > 0.0 {
                    g.total_area_mm2 += face.area_mm2;
                }
                merged = true;
                break;
            }
        }

        if !merged {
            groups.push(CylinderGroup {
                face_ids: vec![face.id],
                is_internal: face.is_internal,
                axis_ref,
                axis_dir,
                radius_sum: face.radius_mm,
                radius_count: 1,
                t_min,
                t_max,
                total_area_mm2: if face.area_mm2.is_finite() && face.area_mm2 > 0.0 {
                    face.area_mm2
                } else {
                    0.0
                },
            });
        }
    }

    groups
}

// ============================================================================
// Modeled 3D Helical Thread Cluster Recognition (Coaxial BSpline/Other Faces)
// ============================================================================

/// Principal eigenvector of a 3x3 symmetric covariance matrix via power iteration.
fn principal_axis_3x3(points: &[[f64; 3]]) -> Option<([f64; 3], [f64; 3])> {
    if points.len() < 2 {
        return None;
    }
    let n = points.len() as f64;
    let mut mean = [0.0; 3];
    for p in points {
        mean[0] += p[0];
        mean[1] += p[1];
        mean[2] += p[2];
    }
    mean = v3_scale(mean, 1.0 / n);

    let mut cov = [[0.0_f64; 3]; 3];
    for p in points {
        let d = v3_sub(*p, mean);
        for i in 0..3 {
            for j in 0..3 {
                cov[i][j] += d[i] * d[j];
            }
        }
    }

    // Check total variance is non-zero
    let trace = cov[0][0] + cov[1][1] + cov[2][2];
    if trace < 1e-8 {
        return None;
    }

    // Start from the farthest point vector from mean to avoid orthogonal fixed-point stalls
    let mut best_init = [1.0, 0.0, 0.0];
    let mut best_d2 = -1.0;
    for p in points {
        let d = v3_sub(*p, mean);
        let d2 = v3_dot(d, d);
        if d2 > best_d2 {
            best_d2 = d2;
            best_init = d;
        }
    }
    let mut v = v3_normalize(best_init)?;

    for _ in 0..32 {
        let mv = [
            cov[0][0] * v[0] + cov[0][1] * v[1] + cov[0][2] * v[2],
            cov[1][0] * v[0] + cov[1][1] * v[1] + cov[1][2] * v[2],
            cov[2][0] * v[0] + cov[2][1] * v[1] + cov[2][2] * v[2],
        ];
        if let Some(next) = v3_normalize(mv) {
            v = next;
        } else {
            break;
        }
    }

    Some((mean, canonical_unit(v)))
}

fn median_f64(values: &mut [f64]) -> Option<f64> {
    if values.is_empty() {
        return None;
    }
    values.sort_by(|a, b| a.total_cmp(b));
    let mid = values.len() / 2;
    if values.len() % 2 == 1 {
        Some(values[mid])
    } else {
        Some(0.5 * (values[mid - 1] + values[mid]))
    }
}

fn aabb_overlaps_expanded(
    min_a: [f64; 3],
    max_a: [f64; 3],
    min_b: [f64; 3],
    max_b: [f64; 3],
    pad: f64,
) -> bool {
    min_a[0] <= max_b[0] + pad
        && max_a[0] >= min_b[0] - pad
        && min_a[1] <= max_b[1] + pad
        && max_a[1] >= min_b[1] - pad
        && min_a[2] <= max_b[2] + pad
        && max_a[2] >= min_b[2] - pad
}

/// Estimates axial span and outer diameter of a single narrow band face around `axis_dir` from its AABB.
fn face_band_axial_and_dia_from_aabb(face: &FaceInfo, axis_dir: [f64; 3]) -> Option<(f64, f64)> {
    let bmin = to_f64_3(face.bbox_min);
    let bmax = to_f64_3(face.bbox_max);
    let ext = [
        (bmax[0] - bmin[0]).abs(),
        (bmax[1] - bmin[1]).abs(),
        (bmax[2] - bmin[2]).abs(),
    ];
    if ext[0] + ext[1] + ext[2] < 1e-4 {
        return None;
    }

    // Estimate diameter from components perpendicular to axis_dir.
    // For a narrow band of axial height h and diameter D:
    //   ext[k] = |u[k]| * h + D * sqrt(1 - u[k]^2)
    // First approximate D ignoring small h, then solve iteratively once for exactness.
    let mut dia_sum = 0.0;
    let mut w_sum = 0.0;
    for k in 0..3 {
        let sin_k = (1.0 - axis_dir[k] * axis_dir[k]).max(0.0).sqrt();
        if sin_k > 0.35 {
            dia_sum += (ext[k] / sin_k) * sin_k;
            w_sum += sin_k;
        }
    }
    if w_sum < 1e-6 {
        return None;
    }
    let dia_approx = dia_sum / w_sum;

    let radial_leak = dia_approx
        * (axis_dir[0].abs() * (1.0 - axis_dir[0] * axis_dir[0]).max(0.0).sqrt()
            + axis_dir[1].abs() * (1.0 - axis_dir[1] * axis_dir[1]).max(0.0).sqrt()
            + axis_dir[2].abs() * (1.0 - axis_dir[2] * axis_dir[2]).max(0.0).sqrt());
    let span_aabb =
        axis_dir[0].abs() * ext[0] + axis_dir[1].abs() * ext[1] + axis_dir[2].abs() * ext[2];
    let h_est = (span_aabb - radial_leak).max(0.0);

    // Refine diameter removing axial contribution |u[k]| * h_est
    let mut dia_refined_sum = 0.0;
    let mut w_refined = 0.0;
    for k in 0..3 {
        let sin_k = (1.0 - axis_dir[k] * axis_dir[k]).max(0.0).sqrt();
        if sin_k > 0.35 {
            let dk = ((ext[k] - axis_dir[k].abs() * h_est) / sin_k).max(0.0);
            dia_refined_sum += dk * sin_k;
            w_refined += sin_k;
        }
    }
    let dia_final = if w_refined > 1e-6 && dia_refined_sum > 1e-4 {
        dia_refined_sum / w_refined
    } else {
        dia_approx
    };

    Some((h_est, dia_final))
}

fn detect_modeled_3d_helix_clusters(
    mesh: &RenderMesh,
    cyl_groups: &[CylinderGroup],
) -> Vec<(DetectedThread, Vec<u32>)> {
    // Gather candidate non-planar, non-cylindrical freeform faces (BSpline / Other)
    let candidates: Vec<&FaceInfo> = mesh
        .faces
        .iter()
        .filter(|f| {
            !f.is_planar
                && !f.is_cylindrical
                && matches!(f.surface_type, SurfaceKind::BSpline | SurfaceKind::Other)
        })
        .collect();

    if candidates.len() < 3 {
        return Vec::new();
    }

    // Connected components by spatial AABB / centroid proximity (pad = 4.5 mm covers max M36 pitch 4.0 mm)
    let n = candidates.len();
    let mut visited = vec![false; n];
    let mut clusters: Vec<Vec<&FaceInfo>> = Vec::new();

    for start in 0..n {
        if visited[start] {
            continue;
        }
        visited[start] = true;
        let mut queue = vec![start];
        let mut comp = Vec::new();
        while let Some(idx) = queue.pop() {
            let fi = candidates[idx];
            comp.push(fi);
            let min_i = to_f64_3(fi.bbox_min);
            let max_i = to_f64_3(fi.bbox_max);
            let has_box_i = v3_len(v3_sub(max_i, min_i)) > 1e-4;
            let ci = to_f64_3(fi.centroid);

            for j in 0..n {
                if visited[j] {
                    continue;
                }
                let fj = candidates[j];
                let min_j = to_f64_3(fj.bbox_min);
                let max_j = to_f64_3(fj.bbox_max);
                let has_box_j = v3_len(v3_sub(max_j, min_j)) > 1e-4;
                let close = if has_box_i && has_box_j {
                    aabb_overlaps_expanded(min_i, max_i, min_j, max_j, 4.5)
                } else {
                    v3_len(v3_sub(ci, to_f64_3(fj.centroid))) <= 6.0
                };
                if close {
                    visited[j] = true;
                    queue.push(j);
                }
            }
        }
        if comp.len() >= 3 {
            clusters.push(comp);
        }
    }

    let has_mesh_verts =
        !mesh.positions.is_empty() && mesh.positions.len() == mesh.vert_face_ids.len();
    let has_mesh_normals = mesh.normals.len() == mesh.positions.len();

    let mut results = Vec::new();

    for cluster in clusters {
        let centroids: Vec<[f64; 3]> = cluster.iter().map(|f| to_f64_3(f.centroid)).collect();
        let Some((mean_c, pca_dir)) = principal_axis_3x3(&centroids) else {
            continue;
        };

        // Refine axis using any coaxial nearby cylinder group if aligned with PCA direction
        let mut axis_origin = mean_c;
        let mut axis_dir = pca_dir;
        let mut hint_is_internal: Option<bool> = None;
        for g in cyl_groups {
            if axes_coaxial(
                mean_c,
                pca_dir,
                g.axis_midpoint(),
                g.axis_dir,
                0.96,
                (g.avg_radius() * 0.5).max(1.5),
            ) {
                axis_dir = g.axis_dir;
                // Project mean_c onto cylinder axis for exact centerline
                let proj = v3_dot(v3_sub(mean_c, g.axis_ref), g.axis_dir);
                axis_origin = v3_add(g.axis_ref, v3_scale(g.axis_dir, proj));
                hint_is_internal = Some(g.is_internal);
                break;
            }
        }

        // Verify centroids are radially close to the axis (coaxial ring / helical stack)
        let mut radial_offsets: Vec<f64> = cluster
            .iter()
            .map(|f| point_to_axis_dist(to_f64_3(f.centroid), axis_origin, axis_dir))
            .collect();
        let max_centroid_offset = radial_offsets.iter().copied().fold(0.0_f64, f64::max);

        // Estimate diameter, axial span, and internal/external orientation
        let cluster_face_ids: Vec<u32> = cluster.iter().map(|f| f.id).collect();
        let cluster_face_id_set: std::collections::HashSet<u32> =
            cluster_face_ids.iter().copied().collect();
        let mut est_dia: Option<f64> = None;
        let mut est_internal_votes_in = 0usize;
        let mut est_internal_votes_out = 0usize;
        let mut t_vert_min = f64::INFINITY;
        let mut t_vert_max = f64::NEG_INFINITY;

        if has_mesh_verts {
            let mut r_max = 0.0_f64;
            let mut r_min = f64::INFINITY;
            let mut v_count = 0usize;
            for (idx, (&pos, &fid)) in mesh
                .positions
                .iter()
                .zip(mesh.vert_face_ids.iter())
                .enumerate()
            {
                if !cluster_face_id_set.contains(&fid) {
                    continue;
                }
                let p = to_f64_3(pos);
                let rel = v3_sub(p, axis_origin);
                let t = v3_dot(rel, axis_dir);
                let radial = v3_sub(rel, v3_scale(axis_dir, t));
                let r = v3_len(radial);
                r_max = r_max.max(r);
                r_min = r_min.min(r);
                t_vert_min = t_vert_min.min(t);
                t_vert_max = t_vert_max.max(t);
                v_count += 1;

                if has_mesh_normals && r > 1e-4 {
                    let nrm = to_f64_3(mesh.normals[idx]);
                    if v3_dot(nrm, radial) < 0.0 {
                        est_internal_votes_in += 1;
                    } else {
                        est_internal_votes_out += 1;
                    }
                }
            }
            if v_count >= 6 && r_max > 0.5 && r_max < 35.0 {
                est_dia = Some(2.0 * r_max);
            }
        }

        // Metadata-only AABB diameter estimation fallback
        let mut band_heights = Vec::new();
        let mut band_dias = Vec::new();
        for f in &cluster {
            if let Some((h, d)) = face_band_axial_and_dia_from_aabb(f, axis_dir) {
                band_heights.push(h);
                if d > 1.0 && d < 60.0 {
                    band_dias.push(d);
                }
            }
        }
        if est_dia.is_none() {
            est_dia = median_f64(&mut band_dias);
        }
        let Some(mut nom_dia) = est_dia else {
            continue;
        };
        if !(1.5..=60.0).contains(&nom_dia) {
            continue;
        }

        // Centroids of coaxial helical faces must stay within the thread radius of the axis
        if max_centroid_offset > nom_dia * 0.55 + 0.5 {
            continue;
        }
        // Check that face diameters in the cluster are mutually consistent (narrow-band coaxiality)
        if let Some(med_off) = median_f64(&mut radial_offsets) {
            if med_off > nom_dia * 0.55 + 0.5 {
                continue;
            }
        }

        // Project centroids along axis_dir and collapse coincident bands (e.g. split left/right half-rings)
        let mut t_vals: Vec<f64> = cluster
            .iter()
            .map(|f| v3_dot(v3_sub(to_f64_3(f.centroid), axis_origin), axis_dir))
            .collect();
        t_vals.sort_by(|a, b| a.total_cmp(b));

        let mut bands: Vec<f64> = Vec::new();
        for t in t_vals {
            if let Some(&last) = bands.last() {
                if (t - last).abs() < 0.08 {
                    let len = bands.len();
                    bands[len - 1] = 0.5 * (last + t);
                    continue;
                }
            }
            bands.push(t);
        }

        if bands.len() < 3 {
            continue;
        }

        let diffs: Vec<f64> = bands.windows(2).map(|w| w[1] - w[0]).collect();
        let Some(d_med) = median_f64(&mut diffs.clone()) else {
            continue;
        };
        if !(0.15..=6.0).contains(&d_med) {
            continue;
        }

        // Check periodic spacing: either uniform spacing d_med, or alternating upper/lower flank pairs
        let uniform_hits = diffs
            .iter()
            .filter(|&&d| (d - d_med).abs() <= 0.35 * d_med)
            .count();
        let uniform_ratio = uniform_hits as f64 / diffs.len() as f64;

        let mut est_pitch = d_med;
        if uniform_ratio < 0.65 && bands.len() >= 5 {
            // Test 2-step periodicity (upper + lower flank alternating spacing)
            let pair_diffs: Vec<f64> = bands.windows(3).map(|w| w[2] - w[0]).collect();
            let Some(p_med) = median_f64(&mut pair_diffs.clone()) else {
                continue;
            };
            let pair_hits = pair_diffs
                .iter()
                .filter(|&&d| (d - p_med).abs() <= 0.30 * p_med)
                .count();
            if (pair_hits as f64 / pair_diffs.len() as f64) < 0.65 || !(0.3..=6.0).contains(&p_med)
            {
                continue;
            }
            est_pitch = p_med;
        } else if uniform_ratio < 0.65 {
            continue;
        }

        // Verify individual faces are narrow axial bands (not huge unrelated loft surfaces)
        let total_span = if t_vert_max > t_vert_min + 1e-4 {
            t_vert_max - t_vert_min
        } else {
            let avg_h = median_f64(&mut band_heights.clone()).unwrap_or(est_pitch);
            (bands.last().copied().unwrap_or(0.0) - bands.first().copied().unwrap_or(0.0)) + avg_h
        };
        if total_span < est_pitch * 1.2 {
            continue;
        }
        if let Some(med_h) = median_f64(&mut band_heights) {
            if med_h > (total_span * 0.65).max(est_pitch * 3.0) {
                continue;
            }
        }

        // Determine internal vs external
        let is_internal = if est_internal_votes_in + est_internal_votes_out > 0 {
            est_internal_votes_in > est_internal_votes_out
        } else if let Some(hint) = hint_is_internal {
            hint
        } else {
            let in_cnt = cluster.iter().filter(|f| f.is_internal).count();
            in_cnt * 2 > cluster.len()
        };

        // Match (nom_dia, est_pitch) or (nom_dia, 2 * est_pitch) against ISO_THREAD_SPECS
        let matched_spec = match_helix_to_iso_spec(nom_dia, est_pitch);
        let (designation, pitch_mm, core_dia_mm) = if let Some(spec) = matched_spec {
            nom_dia = spec.nominal_dia_mm;
            (
                spec.designation.to_string(),
                spec.pitch_mm,
                spec.core_drill_mm,
            )
        } else {
            // Round to plausible metric values
            let p = (est_pitch * 20.0).round() / 20.0;
            let d = (nom_dia * 10.0).round() / 10.0;
            nom_dia = d;
            (
                format!("M{}x{}", format_dot_num(d), format_dot_num(p)),
                p,
                (d - p).max(0.5),
            )
        };

        let t_mid = if t_vert_max > t_vert_min + 1e-4 {
            0.5 * (t_vert_min + t_vert_max)
        } else {
            0.5 * (bands.first().copied().unwrap_or(0.0) + bands.last().copied().unwrap_or(0.0))
        };
        let mid_origin = v3_add(axis_origin, v3_scale(axis_dir, t_mid));
        let face_id = cluster_face_ids.iter().copied().min().unwrap_or(0);
        let label_de = format_thread_label_de(
            &designation,
            is_internal,
            false,
            pitch_mm,
            core_dia_mm,
            ThreadDetectionSource::Modeled3DHelix,
        );

        results.push((
            DetectedThread {
                face_id,
                designation,
                nominal_dia_mm: nom_dia,
                pitch_mm,
                core_dia_mm,
                length_mm: total_span,
                axis_origin: mid_origin,
                axis_dir,
                is_internal,
                left_hand: false,
                modeled_3d: true,
                source: ThreadDetectionSource::Modeled3DHelix,
                confidence: 0.75,
                label_de,
            },
            cluster_face_ids,
        ));
    }

    results
}

fn format_dot_num(val: f64) -> String {
    if (val - val.round()).abs() < 1e-3 {
        format!("{}", val.round() as i64)
    } else if (val * 10.0 - (val * 10.0).round()).abs() < 1e-3 {
        format!("{:.1}", val)
    } else {
        format!("{:.2}", val)
    }
}

fn match_helix_to_iso_spec(est_dia_mm: f64, est_pitch_mm: f64) -> Option<&'static IsoThreadSpec> {
    let mut best: Option<(&'static IsoThreadSpec, f64, usize)> = None;
    for (idx, spec) in ISO_THREAD_SPECS.iter().enumerate() {
        let dia_tol = (0.08 * spec.nominal_dia_mm).max(0.45);
        // Allow matching against either nominal major diameter or core/minor diameter
        let err_nom = (spec.nominal_dia_mm - est_dia_mm).abs();
        let err_core = (spec.core_drill_mm - est_dia_mm).abs();
        let dia_err = err_nom.min(err_core);
        if dia_err > dia_tol {
            continue;
        }
        // Spacing between consecutive thread flank faces is either P (1 face/turn) or P/2 (2 flanks/turn)
        let p_err_1 = (spec.pitch_mm - est_pitch_mm).abs();
        let p_err_2 = (spec.pitch_mm - 2.0 * est_pitch_mm).abs();
        let p_err = p_err_1.min(p_err_2);
        if p_err > 0.22 * spec.pitch_mm {
            continue;
        }
        // Combined normalized score (prefer nominal diameter match & exact 1x pitch)
        let score =
            (err_nom / dia_tol) * 0.7 + (dia_err / dia_tol) * 0.3 + (p_err / spec.pitch_mm) * 2.0;
        let replace = match best {
            None => true,
            Some((_, best_score, best_idx)) => {
                score + 1e-4 < best_score || ((score - best_score).abs() <= 1e-4 && idx < best_idx)
            }
        };
        if replace {
            best = Some((spec, score, idx));
        }
    }
    best.map(|(spec, _, _)| spec)
}

/// Checks whether a candidate thread overlaps an already-recorded thread on the same axis & side.
fn overlaps_existing(
    existing: &[DetectedThread],
    face_ids: &[u32],
    axis_origin: [f64; 3],
    axis_dir: [f64; 3],
    length_mm: f64,
    nominal_dia_mm: f64,
    is_internal: bool,
) -> bool {
    for t in existing {
        if t.face_id != 0 && face_ids.contains(&t.face_id) {
            return true;
        }
        if t.is_internal != is_internal {
            continue;
        }
        let radial_tol = (0.25 * nominal_dia_mm).max(0.75);
        if !axes_coaxial(
            t.axis_origin,
            t.axis_dir,
            axis_origin,
            axis_dir,
            0.985,
            radial_tol,
        ) {
            continue;
        }
        if let Some(u) = v3_normalize(t.axis_dir) {
            let axial_dist = v3_dot(v3_sub(axis_origin, t.axis_origin), u).abs();
            if axial_dist <= 0.5 * (t.length_mm + length_mm) + 1.5 {
                return true;
            }
        }
    }
    false
}

/// Automatically recognizes ISO threads across **all 3D axes** (X, Y, Z, and arbitrary tilted axes)
/// from a tessellated [`RenderMesh`], combined with any explicit parametric [`DetectedThread`]s.
///
/// Pipeline:
/// 1. Preserves all `explicit` threads (`ExplicitFeature`) with top priority.
/// 2. Deduplicates coaxial split-cylinder faces (e.g. two 180° half-cylinders merge into one bore/shaft).
/// 3. Detects modeled 3D helical thread face clusters (`BSpline` / `Other` narrow axial-band faces
///    with periodic pitch spacing -> `Modeled3DHelix`, `confidence = 0.75`).
/// 4. Matches internal full cylindrical bores against `ISO_THREAD_SPECS` DIN 336 core drill diameters
///    within `±0.12 mm` (`IsoCoreDrillMatch`, `confidence = 0.85`).
/// 5. Detects external cylindrical shafts matching standard ISO external nominal diameters when
///    cylindrical span `>= 1.5 * pitch` and not already covered (`IsoExternalNominalMatch`,
///    `confidence = 0.65`).
pub fn recognize_threads_from_mesh(
    mesh: &RenderMesh,
    explicit: &[DetectedThread],
) -> Vec<DetectedThread> {
    let mut detected: Vec<DetectedThread> = explicit.to_vec();
    let cyl_groups = group_coaxial_cylinders(mesh);

    // 1. Detect modeled 3D helical thread clusters (BSpline / Other periodic axial bands)
    let helix_clusters = detect_modeled_3d_helix_clusters(mesh, &cyl_groups);
    for (helix_thread, cluster_face_ids) in helix_clusters {
        if !overlaps_existing(
            &detected,
            &cluster_face_ids,
            helix_thread.axis_origin,
            helix_thread.axis_dir,
            helix_thread.length_mm,
            helix_thread.nominal_dia_mm,
            helix_thread.is_internal,
        ) {
            detected.push(helix_thread);
        }
    }

    // 2. Match internal full cylindrical bores against DIN 336 core drill diameters (±0.12 mm)
    for g in &cyl_groups {
        if !g.is_internal {
            continue;
        }
        // Reject partial arcs / corner fillets (< 72% of full 360° circumference)
        if let Some(cov) = g.angular_coverage() {
            if cov < 0.72 {
                continue;
            }
        }
        let dia_mm = 2.0 * g.avg_radius();
        let Some(spec) = match_internal_core_diameter(dia_mm, 0.12) else {
            continue;
        };
        let len = g.length_mm();
        if len < spec.pitch_mm * 0.9 {
            continue;
        }
        let origin = g.axis_midpoint();
        if overlaps_existing(
            &detected,
            &g.face_ids,
            origin,
            g.axis_dir,
            len,
            spec.nominal_dia_mm,
            true,
        ) {
            continue;
        }

        let label_de = format_thread_label_de(
            spec.designation,
            true,
            false,
            spec.pitch_mm,
            spec.core_drill_mm,
            ThreadDetectionSource::IsoCoreDrillMatch,
        );
        detected.push(DetectedThread {
            face_id: g.primary_face_id(),
            designation: spec.designation.to_string(),
            nominal_dia_mm: spec.nominal_dia_mm,
            pitch_mm: spec.pitch_mm,
            core_dia_mm: spec.core_drill_mm,
            length_mm: len,
            axis_origin: origin,
            axis_dir: g.axis_dir,
            is_internal: true,
            left_hand: false,
            modeled_3d: false,
            source: ThreadDetectionSource::IsoCoreDrillMatch,
            confidence: 0.85,
            label_de,
        });
    }

    // 3. Match external cylindrical shafts against ISO nominal diameters (span >= 1.5 * pitch),
    //    requiring geometric thread-end evidence (coaxial lead-in chamfer cone or DIN 76 undercut
    //    groove) so smooth pins/dowels/journals (e.g. wrist pins) are NOT falsely tagged as threads.
    for g in &cyl_groups {
        if g.is_internal {
            continue;
        }
        if let Some(cov) = g.angular_coverage() {
            if cov < 0.72 {
                continue;
            }
        }
        let dia_mm = 2.0 * g.avg_radius();
        let Some(spec) = match_external_nominal_diameter(dia_mm, 0.12) else {
            continue;
        };
        let len = g.length_mm();
        if len < 1.5 * spec.pitch_mm {
            continue;
        }
        let shaft_r = g.avg_radius();
        let end_tol = (2.0 * spec.pitch_mm).max(2.0);
        let radial_tol = (0.25 * shaft_r).max(0.6);
        let has_mesh_verts =
            !mesh.positions.is_empty() && mesh.positions.len() == mesh.vert_face_ids.len();
        let has_thread_end_evidence = mesh.faces.iter().any(|f| {
            if g.face_ids.contains(&f.id) {
                return false;
            }
            if !matches!(f.surface_type, SurfaceKind::Cone | SurfaceKind::Cylinder) {
                return false;
            }
            let fc = to_f64_3(f.centroid);
            let f_ax_orig = to_f64_3(f.axis_origin);
            let centroid_coaxial = point_to_axis_dist(fc, g.axis_ref, g.axis_dir) <= radial_tol;
            let axis_orig_coaxial = (f_ax_orig[0].abs() + f_ax_orig[1].abs() + f_ax_orig[2].abs()
                > 1e-6
                || point_to_axis_dist(fc, f_ax_orig, g.axis_dir) <= shaft_r + 1.0)
                && point_to_axis_dist(f_ax_orig, g.axis_ref, g.axis_dir) <= radial_tol;
            if !centroid_coaxial && !axis_orig_coaxial {
                return false;
            }

            // Compute exact axial span [ft_min, ft_max] along inclined `g.axis_dir`:
            // 1) exact mesh vertex projection when triangulation is available (zero AABB radial leak!),
            // 2) exact `cylinder_face_axial_interval` for cylinders,
            // 3) radial-leak-compensated AABB projection fallback for metadata-only inclined faces.
            let mut ft_min = f64::INFINITY;
            let mut ft_max = f64::NEG_INFINITY;
            if has_mesh_verts {
                let mut v_cnt = 0usize;
                for (pos, &fid) in mesh.positions.iter().zip(mesh.vert_face_ids.iter()) {
                    if fid == f.id {
                        let t = v3_dot(v3_sub(to_f64_3(*pos), g.axis_ref), g.axis_dir);
                        ft_min = ft_min.min(t);
                        ft_max = ft_max.max(t);
                        v_cnt += 1;
                    }
                }
                if v_cnt < 2 {
                    ft_min = f64::INFINITY;
                    ft_max = f64::NEG_INFINITY;
                }
            }
            if (!ft_min.is_finite() || !ft_max.is_finite())
                && f.surface_type == SurfaceKind::Cylinder
            {
                if let Some((c_ref, c_dir, c_tmin, c_tmax)) = cylinder_face_axial_interval(f, mesh)
                {
                    let p_lo = v3_add(c_ref, v3_scale(c_dir, c_tmin));
                    let p_hi = v3_add(c_ref, v3_scale(c_dir, c_tmax));
                    let ta = v3_dot(v3_sub(p_lo, g.axis_ref), g.axis_dir);
                    let tb = v3_dot(v3_sub(p_hi, g.axis_ref), g.axis_dir);
                    ft_min = ta.min(tb);
                    ft_max = ta.max(tb);
                }
            }
            if !ft_min.is_finite() || !ft_max.is_finite() {
                let bmin = to_f64_3(f.bbox_min);
                let bmax = to_f64_3(f.bbox_max);
                let dx = (bmax[0] - bmin[0]).abs();
                let dy = (bmax[1] - bmin[1]).abs();
                let dz = (bmax[2] - bmin[2]).abs();
                let u = g.axis_dir;
                let span_aabb = u[0].abs() * dx + u[1].abs() * dy + u[2].abs() * dz;
                let est_r = if f.radius_mm.is_finite() && f.radius_mm > 1e-4 {
                    f.radius_mm
                } else {
                    shaft_r
                };
                let radial_leak = 2.0
                    * est_r
                    * (u[0].abs() * (1.0 - u[0] * u[0]).max(0.0).sqrt()
                        + u[1].abs() * (1.0 - u[1] * u[1]).max(0.0).sqrt()
                        + u[2].abs() * (1.0 - u[2] * u[2]).max(0.0).sqrt());
                let len_comp = (span_aabb - radial_leak).max(0.0);
                let bbox_mid = v3_scale(v3_add(bmin, bmax), 0.5);
                let t_mid = v3_dot(v3_sub(bbox_mid, g.axis_ref), g.axis_dir);
                ft_min = t_mid - 0.5 * len_comp;
                ft_max = t_mid + 0.5 * len_comp;
            }

            let near_start = (ft_max - g.t_min).abs() <= end_tol
                || (ft_min - g.t_min).abs() <= end_tol
                || (ft_min <= g.t_min + end_tol && ft_max >= g.t_min - end_tol);
            let near_end = (ft_min - g.t_max).abs() <= end_tol
                || (ft_max - g.t_max).abs() <= end_tol
                || (ft_min <= g.t_max + end_tol && ft_max >= g.t_max - end_tol);
            if !near_start && !near_end {
                return false;
            }
            match f.surface_type {
                SurfaceKind::Cone => {
                    // Coaxial lead-in chamfer cone at shaft end (supports arbitrary inclined axes)
                    let fnrm = v3_normalize(to_f64_3(f.normal)).unwrap_or(g.axis_dir);
                    v3_dot(fnrm, g.axis_dir).abs() > 0.5 || centroid_coaxial || axis_orig_coaxial
                }
                SurfaceKind::Cylinder if !f.is_internal => {
                    // Coaxial DIN 76 thread undercut groove (smaller diameter neck beside shaft end)
                    let f_dir = v3_normalize(to_f64_3(f.normal)).unwrap_or(g.axis_dir);
                    let f_len = (ft_max - ft_min).max(0.0);
                    v3_dot(f_dir, g.axis_dir).abs() > 0.96
                        && f.radius_mm >= 0.65 * shaft_r
                        && f.radius_mm <= 0.96 * shaft_r
                        && f_len <= 4.5 * spec.pitch_mm
                }
                _ => false,
            }
        });
        if !has_thread_end_evidence {
            continue;
        }
        let origin = g.axis_midpoint();
        if overlaps_existing(
            &detected,
            &g.face_ids,
            origin,
            g.axis_dir,
            len,
            spec.nominal_dia_mm,
            false,
        ) {
            continue;
        }

        let label_de = format_thread_label_de(
            spec.designation,
            false,
            false,
            spec.pitch_mm,
            spec.core_drill_mm,
            ThreadDetectionSource::IsoExternalNominalMatch,
        );
        detected.push(DetectedThread {
            face_id: g.primary_face_id(),
            designation: spec.designation.to_string(),
            nominal_dia_mm: spec.nominal_dia_mm,
            pitch_mm: spec.pitch_mm,
            core_dia_mm: spec.core_drill_mm,
            length_mm: len,
            axis_origin: origin,
            axis_dir: g.axis_dir,
            is_internal: false,
            left_hand: false,
            modeled_3d: false,
            source: ThreadDetectionSource::IsoExternalNominalMatch,
            confidence: 0.65,
            label_de,
        });
    }

    // Deterministic ordering: highest confidence first, then face_id
    detected.sort_by(|a, b| {
        b.confidence
            .total_cmp(&a.confidence)
            .then_with(|| a.face_id.cmp(&b.face_id))
    });

    detected
}

/// Convenience alias for [`recognize_threads_from_mesh`].
pub fn recognize_threads(mesh: &RenderMesh, explicit: &[DetectedThread]) -> Vec<DetectedThread> {
    recognize_threads_from_mesh(mesh, explicit)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn make_cyl_face(
        id: u32,
        radius_mm: f64,
        length_mm: f64,
        axis_origin: [f64; 3],
        axis_dir: [f64; 3],
        is_internal: bool,
        coverage_frac: f64,
    ) -> FaceInfo {
        let u = v3_normalize(axis_dir).unwrap();
        let half_l = 0.5 * length_mm;
        // Compute exact tight AABB of a cylinder centered at axis_origin along u
        let rx = radius_mm * (1.0 - u[0] * u[0]).max(0.0).sqrt();
        let ry = radius_mm * (1.0 - u[1] * u[1]).max(0.0).sqrt();
        let rz = radius_mm * (1.0 - u[2] * u[2]).max(0.0).sqrt();
        let hx = u[0].abs() * half_l + rx;
        let hy = u[1].abs() * half_l + ry;
        let hz = u[2].abs() * half_l + rz;

        FaceInfo {
            id,
            area_mm2: 2.0 * std::f64::consts::PI * radius_mm * length_mm * coverage_frac,
            centroid: [
                axis_origin[0] as f32,
                axis_origin[1] as f32,
                axis_origin[2] as f32,
            ],
            normal: [u[0] as f32, u[1] as f32, u[2] as f32],
            is_planar: false,
            is_cylindrical: true,
            is_internal,
            radius_mm,
            axis_origin: [
                axis_origin[0] as f32,
                axis_origin[1] as f32,
                axis_origin[2] as f32,
            ],
            surface_type: SurfaceKind::Cylinder,
            bbox_min: [
                (axis_origin[0] - hx) as f32,
                (axis_origin[1] - hy) as f32,
                (axis_origin[2] - hz) as f32,
            ],
            bbox_max: [
                (axis_origin[0] + hx) as f32,
                (axis_origin[1] + hy) as f32,
                (axis_origin[2] + hz) as f32,
            ],
            adjacency_hash: 0,
            ..Default::default()
        }
    }

    fn make_helix_band_face(
        id: u32,
        center: [f64; 3],
        axis_dir: [f64; 3],
        outer_dia_mm: f64,
        band_height_mm: f64,
        is_internal: bool,
        surface_type: SurfaceKind,
    ) -> FaceInfo {
        let u = v3_normalize(axis_dir).unwrap();
        let r = 0.5 * outer_dia_mm;
        let half_h = 0.5 * band_height_mm;
        let rx = r * (1.0 - u[0] * u[0]).max(0.0).sqrt();
        let ry = r * (1.0 - u[1] * u[1]).max(0.0).sqrt();
        let rz = r * (1.0 - u[2] * u[2]).max(0.0).sqrt();
        let hx = u[0].abs() * half_h + rx;
        let hy = u[1].abs() * half_h + ry;
        let hz = u[2].abs() * half_h + rz;

        FaceInfo {
            id,
            area_mm2: std::f64::consts::PI * outer_dia_mm * band_height_mm,
            centroid: [center[0] as f32, center[1] as f32, center[2] as f32],
            normal: [0.0, 0.0, 1.0],
            is_planar: false,
            is_cylindrical: false,
            is_internal,
            radius_mm: 0.0,
            axis_origin: [0.0, 0.0, 0.0],
            surface_type,
            bbox_min: [
                (center[0] - hx) as f32,
                (center[1] - hy) as f32,
                (center[2] - hz) as f32,
            ],
            bbox_max: [
                (center[0] + hx) as f32,
                (center[1] + hy) as f32,
                (center[2] + hz) as f32,
            ],
            adjacency_hash: 0,
            ..Default::default()
        }
    }

    #[test]
    fn test_din336_core_drills_and_database_integrity() {
        let expected_cores = [
            ("M3", 2.5),
            ("M4", 3.3),
            ("M5", 4.2),
            ("M6", 5.0),
            ("M8", 6.8),
            ("M10", 8.5),
            ("M12", 10.2),
            ("M16", 14.0),
            ("M20", 17.5),
            ("M24", 21.0),
        ];
        for (des, core) in expected_cores {
            let spec = lookup_thread_spec(des).expect(des);
            assert!(
                (spec.core_drill_mm - core).abs() < 1e-6,
                "{des}: expected core {core}, got {}",
                spec.core_drill_mm
            );
            assert!(!spec.is_fine);
        }

        // Verify all fine threads and ISO 228 pipe threads exist and have consistent geometry
        for des in [
            "M6x0.75", "M8x1.0", "M10x1.0", "M10x1.25", "M12x1.25", "M12x1.5", "M14x1.5",
            "M16x1.5", "M20x1.5", "M24x1.5", "M30x1.5",
        ] {
            let spec = lookup_thread_spec(des).expect(des);
            assert!(spec.is_fine, "{des} must be marked is_fine=true");
        }
        for des in ["G1/8", "G1/4", "G3/8", "G1/2"] {
            let spec = lookup_thread_spec(des).expect(des);
            assert!(spec.is_pipe());
        }

        for spec in ISO_THREAD_SPECS {
            assert!(spec.nominal_dia_mm > spec.core_drill_mm);
            assert!(spec.core_drill_mm > spec.minor_dia_mm);
            assert!(spec.clearance_medium_mm > spec.nominal_dia_mm);
            assert!(spec.countersink_90_dia_mm > spec.nominal_dia_mm);
            assert!(spec.din76_undercut_dia_mm < spec.nominal_dia_mm);
            assert!(spec.din76_undercut_width_mm > spec.pitch_mm);
        }
    }

    #[test]
    fn test_lookup_variants_case_and_multiplication_symbols() {
        assert_eq!(lookup_thread_spec("M8").unwrap().designation, "M8");
        assert_eq!(lookup_thread_spec("m8").unwrap().designation, "M8");
        assert_eq!(lookup_thread_spec("M8x1.25").unwrap().designation, "M8");
        assert_eq!(lookup_thread_spec("M8×1.25").unwrap().designation, "M8");
        assert_eq!(lookup_thread_spec("M8 x 1,25").unwrap().designation, "M8");
        assert_eq!(lookup_thread_spec("M8x1.25 LH").unwrap().designation, "M8");
        assert_eq!(lookup_thread_spec("M8-6H LH").unwrap().designation, "M8");
        assert_eq!(
            lookup_thread_spec("M12x1.5-6g-LH").unwrap().designation,
            "M12x1.5"
        );
        assert_eq!(lookup_thread_spec("m10").unwrap().designation, "M10");
        assert_eq!(lookup_thread_spec("M8x1").unwrap().designation, "M8x1.0");
        assert_eq!(lookup_thread_spec("M8×1.0").unwrap().designation, "M8x1.0");
        assert_eq!(lookup_thread_spec("g 1/4\"").unwrap().designation, "G1/4");
        assert!(lookup_thread_spec("M99").is_none());
    }

    #[test]
    fn test_diameter_matchers_prefer_coarse_over_fine() {
        assert_eq!(
            match_internal_core_diameter(6.8, 0.12).unwrap().designation,
            "M8"
        );
        assert_eq!(
            match_internal_core_diameter(7.0, 0.12).unwrap().designation,
            "M8x1.0"
        );
        assert_eq!(
            match_internal_core_diameter(11.8, 0.12)
                .unwrap()
                .designation,
            "G1/4"
        );
        assert_eq!(
            match_external_nominal_diameter(12.0, 0.12)
                .unwrap()
                .designation,
            "M12"
        );
        assert_eq!(
            match_external_nominal_diameter(13.16, 0.12)
                .unwrap()
                .designation,
            "G1/4"
        );
        assert!(match_internal_core_diameter(7.45, 0.12).is_none());
    }

    #[test]
    fn test_din82_knurl_patterns_and_callouts() {
        assert_eq!(DIN82_PITCHES_MM, [0.5, 0.6, 0.8, 1.0, 1.2, 1.6]);
        assert_eq!(KnurlPattern::StraightRAA.code(), "RAA");
        assert_eq!(KnurlPattern::DiamondRGE.code(), "RGE");
        assert_eq!(KnurlPattern::LeftRBL.code(), "RBL");
        assert_eq!(KnurlPattern::RightRBR.code(), "RBR");

        assert_eq!(KnurlPattern::StraightRAA.to_kernel_code(), 0);
        assert_eq!(KnurlPattern::DiamondRGE.to_kernel_code(), 1);
        assert_eq!(KnurlPattern::LeftRBL.to_kernel_code(), 2);
        assert_eq!(KnurlPattern::RightRBR.to_kernel_code(), 3);

        assert_eq!(
            KnurlPattern::DiamondRGE.din82_callout(0.8),
            "RGE 0,8 DIN 82"
        );
        assert_eq!(
            KnurlPattern::StraightRAA.din82_callout(1.0),
            "RAA 1,0 DIN 82"
        );
        assert_eq!(KnurlPattern::LeftRBL.din82_callout(1.2), "RBL 1,2 DIN 82");
        assert_eq!(KnurlPattern::RightRBR.din82_callout(1.6), "RBR 1,6 DIN 82");
        assert!(!KnurlPattern::DiamondRGE.label_de().is_empty());

        let dk = DetectedKnurl::new(
            7,
            KnurlPattern::DiamondRGE,
            0.8,
            20.0,
            15.0,
            [0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
        );
        assert_eq!(dk.callout, "RGE 0,8 DIN 82");
    }

    #[test]
    fn test_recognize_internal_m8_on_all_axes_and_tilted() {
        let axes = [
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
            [1.0, 1.0, 0.0],
            [1.0, 2.0, 3.0],
        ];
        for (i, ax) in axes.iter().enumerate() {
            let mut mesh = RenderMesh::default();
            mesh.faces.push(make_cyl_face(
                (i + 1) as u32,
                3.4, // Ø6.8 mm = exact M8 DIN 336 core drill
                18.0,
                [10.0, -5.0, 20.0],
                *ax,
                true,
                1.0,
            ));

            let found = recognize_threads_from_mesh(&mesh, &[]);
            assert_eq!(
                found.len(),
                1,
                "axis {ax:?} should detect exactly 1 M8 bore"
            );
            let t = &found[0];
            assert_eq!(t.designation, "M8");
            assert!((t.nominal_dia_mm - 8.0).abs() < 1e-6);
            assert!((t.pitch_mm - 1.25).abs() < 1e-6);
            assert!((t.core_dia_mm - 6.8).abs() < 1e-6);
            assert!((t.length_mm - 18.0).abs() < 0.1, "got len {}", t.length_mm);
            assert!(t.is_internal);
            assert!(!t.modeled_3d);
            assert_eq!(t.source, ThreadDetectionSource::IsoCoreDrillMatch);
            assert!((t.confidence - 0.85).abs() < 1e-6);
        }
    }

    #[test]
    fn test_deduplicates_coaxial_split_half_cylinders() {
        let mut mesh = RenderMesh::default();
        // Two 180° half-cylinders forming one M10 internal bore (Ø8.5 mm -> r=4.25) along X-axis,
        // even with opposite normal signs (+X and -X)!
        mesh.faces.push(make_cyl_face(
            10,
            4.25,
            25.0,
            [12.5, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            true,
            0.5,
        ));
        mesh.faces.push(make_cyl_face(
            11,
            4.25,
            25.0,
            [12.5, 0.0, 0.0],
            [-1.0, 0.0, 0.0],
            true,
            0.5,
        ));

        let found = recognize_threads_from_mesh(&mesh, &[]);
        assert_eq!(
            found.len(),
            1,
            "two half-cylinders must merge into one thread"
        );
        assert_eq!(found[0].designation, "M10");
        assert_eq!(found[0].face_id, 10);
        assert!((found[0].length_mm - 25.0).abs() < 0.1);
    }

    #[test]
    fn test_rejects_partial_90_deg_corner_fillet() {
        let mut mesh = RenderMesh::default();
        // Quarter-cylinder (90° corner fillet) with radius 3.4 mm should NOT be detected as M8 bore!
        mesh.faces.push(make_cyl_face(
            1,
            3.4,
            20.0,
            [0.0, 0.0, 0.0],
            [0.0, 0.0, 1.0],
            true,
            0.25,
        ));
        let found = recognize_threads_from_mesh(&mesh, &[]);
        assert!(found.is_empty(), "90° fillet must not match as thread");
    }

    #[test]
    fn test_recognize_modeled_3d_helix_cluster_on_tilted_axis() {
        let mut mesh = RenderMesh::default();
        let axis = v3_normalize([0.0, 3.0, 4.0]).unwrap();
        let start = [5.0, 10.0, -2.0];
        // 8 periodic BSpline faces spaced by M8 pitch 1.25 mm along tilted axis
        for k in 0..8 {
            let center = v3_add(start, v3_scale(axis, k as f64 * 1.25));
            mesh.faces.push(make_helix_band_face(
                100 + k,
                center,
                axis,
                8.0,
                1.0,
                false,
                SurfaceKind::BSpline,
            ));
        }

        let found = recognize_threads_from_mesh(&mesh, &[]);
        assert_eq!(found.len(), 1);
        let t = &found[0];
        assert_eq!(t.designation, "M8");
        assert!((t.pitch_mm - 1.25).abs() < 1e-6);
        assert!((t.nominal_dia_mm - 8.0).abs() < 1e-6);
        assert!(t.modeled_3d);
        assert!(!t.is_internal);
        assert_eq!(t.source, ThreadDetectionSource::Modeled3DHelix);
        assert!((t.confidence - 0.75).abs() < 1e-6);
    }

    #[test]
    fn test_external_shaft_match_span_and_explicit_dedup() {
        let mut mesh = RenderMesh::default();
        // Smooth Ø22 mm wrist-pin shaft with NO lead-in chamfer or undercut -> must NOT be falsely tagged!
        mesh.faces.push(make_cyl_face(
            4,
            11.0,
            60.0,
            [-40.0, 10.0, 0.0],
            [0.0, 1.0, 0.0],
            false,
            1.0,
        ));
        // External Ø12 mm threaded stud with coaxial lead-in chamfer cone at Y=20 -> M12 external match
        mesh.faces.push(make_cyl_face(
            5,
            6.0,
            20.0,
            [0.0, 10.0, 0.0],
            [0.0, 1.0, 0.0],
            false,
            1.0,
        ));
        mesh.faces.push(FaceInfo {
            id: 50,
            area_mm2: 35.0,
            centroid: [0.0, 20.5, 0.0],
            normal: [0.0, 1.0, 0.0],
            is_planar: false,
            is_cylindrical: false,
            is_internal: false,
            radius_mm: 5.5,
            axis_origin: [0.0, 20.0, 0.0],
            surface_type: SurfaceKind::Cone,
            bbox_min: [-6.0, 20.0, -6.0],
            bbox_max: [6.0, 21.5, 6.0],
            adjacency_hash: 0,
            ..Default::default()
        });
        // Short Ø8 mm ring, length 1.2 mm (< 1.5 * 1.25 = 1.875 mm) -> must NOT match
        mesh.faces.push(make_cyl_face(
            6,
            4.0,
            1.2,
            [30.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            false,
            1.0,
        ));

        let found = recognize_threads_from_mesh(&mesh, &[]);
        assert_eq!(found.len(), 1);
        assert_eq!(found[0].designation, "M12");
        assert!(!found[0].is_internal);
        assert_eq!(
            found[0].source,
            ThreadDetectionSource::IsoExternalNominalMatch
        );
        assert!((found[0].confidence - 0.65).abs() < 1e-6);

        // When explicit feature is present on the same shaft, no duplicate external match is emitted
        let explicit = vec![DetectedThread {
            face_id: 5,
            designation: "M12x1.5 LH".to_string(),
            nominal_dia_mm: 12.0,
            pitch_mm: 1.5,
            core_dia_mm: 10.5,
            length_mm: 20.0,
            axis_origin: [0.0, 10.0, 0.0],
            axis_dir: [0.0, 1.0, 0.0],
            is_internal: false,
            left_hand: true,
            modeled_3d: true,
            source: ThreadDetectionSource::ExplicitFeature,
            confidence: 1.0,
            label_de: "Außengewinde M12x1.5 LH (P=1,5 mm)".to_string(),
        }];
        let found_with_explicit = recognize_threads_from_mesh(&mesh, &explicit);
        assert_eq!(found_with_explicit.len(), 1);
        assert_eq!(
            found_with_explicit[0].source,
            ThreadDetectionSource::ExplicitFeature
        );
        assert_eq!(found_with_explicit[0].designation, "M12x1.5 LH");
        assert!((found_with_explicit[0].confidence - 1.0).abs() < 1e-6);
    }

    #[test]
    fn test_modeled_3d_helix_with_vertices_internal_and_dedup_remnant_cylinder() {
        let mut mesh = RenderMesh::default();
        let axis = [0.0, 0.0, 1.0];
        let mut pos_list = Vec::new();
        let mut nrm_list = Vec::new();
        let mut vfid_list = Vec::new();

        // 6 periodic internal M10 (P=1.5, nominal Ø10 -> r=5.0) helical BSpline faces with inward normals
        for k in 0..6u32 {
            let z = k as f64 * 1.5;
            let fid = 200 + k;
            mesh.faces.push(make_helix_band_face(
                fid,
                [0.0, 0.0, z],
                axis,
                10.0,
                1.2,
                true,
                SurfaceKind::Other,
            ));
            for a_idx in 0..8 {
                let ang = (a_idx as f64) * std::f64::consts::FRAC_PI_4;
                let (s, c) = ang.sin_cos();
                pos_list.push([(5.0 * c) as f32, (5.0 * s) as f32, z as f32]);
                // Inward radial normal -> internal thread!
                nrm_list.push([-c as f32, -s as f32, 0.0]);
                vfid_list.push(fid);
            }
        }
        // Remnant coaxial Ø8.5 mm core cylinder overlapping the exact same axial interval:
        // must be deduplicated against the modeled 3D helix!
        mesh.faces.push(make_cyl_face(
            300,
            4.25,
            8.0,
            [0.0, 0.0, 3.75],
            axis,
            true,
            1.0,
        ));
        mesh.positions = pos_list;
        mesh.normals = nrm_list;
        mesh.vert_face_ids = vfid_list;

        let found = recognize_threads(&mesh, &[]);
        assert_eq!(found.len(), 1);
        assert_eq!(found[0].designation, "M10");
        assert!(found[0].is_internal);
        assert!(found[0].modeled_3d);
        assert_eq!(found[0].source, ThreadDetectionSource::Modeled3DHelix);
    }

    #[test]
    fn test_modeled_3d_helix_alternating_flank_pair_spacing() {
        let mut mesh = RenderMesh::default();
        let axis = [1.0, 0.0, 0.0];
        // Upper & lower flanks per turn: alternating gaps 0.45 mm and 0.80 mm -> sum = 1.25 mm (M8)
        let mut x = 0.0;
        for k in 0..10u32 {
            mesh.faces.push(make_helix_band_face(
                400 + k,
                [x, 0.0, 0.0],
                axis,
                8.0,
                0.6,
                false,
                SurfaceKind::BSpline,
            ));
            x += if k % 2 == 0 { 0.45 } else { 0.80 };
        }
        let found = recognize_threads_from_mesh(&mesh, &[]);
        assert_eq!(found.len(), 1);
        assert_eq!(found[0].designation, "M8");
        assert!((found[0].pitch_mm - 1.25).abs() < 1e-6);
        assert_eq!(found[0].source, ThreadDetectionSource::Modeled3DHelix);
    }

    #[test]
    fn wave4_mirrored_thread_and_knurl_flip_handedness_and_callouts() {
        // RH thread mirrored across YZ plane (X=0) -> LH thread with updated designation & label_de
        let t_rh = DetectedThread::explicit(
            7,
            "M10",
            10.0,
            1.5,
            8.5,
            20.0,
            [15.0, 5.0, 0.0],
            [0.0, 1.0, 0.0],
            true,
            false,
            false,
        );
        assert_eq!(t_rh.designation, "M10");
        assert!(!t_rh.left_hand);
        assert!(!t_rh.label_de.contains("LH"));

        let t_lh = t_rh.mirrored([0.0, 0.0, 0.0], [1.0, 0.0, 0.0]);
        assert!(t_lh.left_hand);
        assert_eq!(t_lh.designation, "M10 LH");
        assert!(t_lh.label_de.contains("LH"), "label_de={}", t_lh.label_de);
        assert!((t_lh.axis_origin[0] - (-15.0)).abs() < 1e-6);

        // Mirroring LH back -> RH with no "LH" left in designation or label_de
        let t_back = t_lh.mirrored([0.0, 0.0, 0.0], [1.0, 0.0, 0.0]);
        assert!(!t_back.left_hand);
        assert_eq!(t_back.designation, "M10");
        assert!(
            !t_back.label_de.contains("LH"),
            "label_de={}",
            t_back.label_de
        );

        // Helical knurl RBL <-> RBR flip updates pattern & DIN 82 callout
        let k_rbl = DetectedKnurl::new(
            3,
            KnurlPattern::LeftRBL,
            0.8,
            20.0,
            15.0,
            [10.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
        );
        assert_eq!(k_rbl.callout, "RBL 0,8 DIN 82");
        let k_rbr = k_rbl.mirrored([0.0, 0.0, 0.0], [1.0, 0.0, 0.0]);
        assert_eq!(k_rbr.pattern, KnurlPattern::RightRBR);
        assert_eq!(k_rbr.callout, "RBR 0,8 DIN 82");
        assert!((k_rbr.axis_origin[0] - (-10.0)).abs() < 1e-6);
    }

    #[test]
    fn wave4_inclined_shaft_thread_end_evidence_with_din76_undercut() {
        // M20 external shaft (R=10 mm, length=24 mm) inclined at 45 deg in XY plane
        // with a coaxial DIN 76 undercut groove (R=8.25 mm, width=6.5 mm) at its end.
        // Without radial-leak compensation / vertex projection, the 45-deg AABB inflates
        // the undercut's axial length from 6.5 mm to ~23 mm (> 4.5 * 2.5 = 11.25 mm)!
        let inv_s2 = std::f64::consts::FRAC_1_SQRT_2;
        let axis = [inv_s2, inv_s2, 0.0];
        let mut mesh = RenderMesh::default();
        let shaft_mid = [12.0 * inv_s2, 12.0 * inv_s2, 0.0];
        let undercut_mid = [27.25 * inv_s2, 27.25 * inv_s2, 0.0];
        mesh.faces
            .push(make_cyl_face(1, 10.0, 24.0, shaft_mid, axis, false, 1.0));
        mesh.faces
            .push(make_cyl_face(2, 8.25, 6.5, undercut_mid, axis, false, 1.0));
        let found = recognize_threads_from_mesh(&mesh, &[]);
        assert!(
            found
                .iter()
                .any(|t| t.designation == "M20" && !t.is_internal),
            "inclined M20 shaft with DIN 76 undercut must be recognized, got: {:?}",
            found
        );
    }
}
