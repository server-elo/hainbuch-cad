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

    // 4. Extended industrial standards (DIN 103 Trapezoidal `Tr`, ASME B1.1 `UNC`/`UNF`, ASME B1.20.1 `NPT`)
    lookup_extended_thread_spec(designation)
}

/// Extended industrial thread standards: DIN 103 ISO metric trapezoidal (`Tr`, 30° flank —
/// spindle drawtubes & collet actuators), ASME B1.1 Unified Inch (`UNC`/`UNF`), and
/// ASME B1.20.1 Taper Pipe (`NPT`, 1:16 taper).
pub const EXTENDED_THREAD_SPECS: &[IsoThreadSpec] = &[
    // --- DIN 103 ISO Metric Trapezoidal (Tr10x2 .. Tr60x9) ---
    IsoThreadSpec {
        designation: "Tr10x2",
        nominal_dia_mm: 10.0,
        pitch_mm: 2.0,
        core_drill_mm: 8.0,
        minor_dia_mm: 7.5,
        clearance_medium_mm: 11.0,
        countersink_90_dia_mm: 11.5,
        din76_undercut_width_mm: 5.0,
        din76_undercut_dia_mm: 7.2,
        is_fine: false,
    },
    IsoThreadSpec {
        designation: "Tr12x3",
        nominal_dia_mm: 12.0,
        pitch_mm: 3.0,
        core_drill_mm: 9.0,
        minor_dia_mm: 8.5,
        clearance_medium_mm: 13.5,
        countersink_90_dia_mm: 14.0,
        din76_undercut_width_mm: 7.0,
        din76_undercut_dia_mm: 8.1,
        is_fine: false,
    },
    IsoThreadSpec {
        designation: "Tr16x4",
        nominal_dia_mm: 16.0,
        pitch_mm: 4.0,
        core_drill_mm: 12.0,
        minor_dia_mm: 11.5,
        clearance_medium_mm: 17.5,
        countersink_90_dia_mm: 18.0,
        din76_undercut_width_mm: 9.0,
        din76_undercut_dia_mm: 11.0,
        is_fine: false,
    },
    IsoThreadSpec {
        designation: "Tr20x4",
        nominal_dia_mm: 20.0,
        pitch_mm: 4.0,
        core_drill_mm: 16.0,
        minor_dia_mm: 15.5,
        clearance_medium_mm: 22.0,
        countersink_90_dia_mm: 22.5,
        din76_undercut_width_mm: 9.0,
        din76_undercut_dia_mm: 15.0,
        is_fine: false,
    },
    IsoThreadSpec {
        designation: "Tr24x5",
        nominal_dia_mm: 24.0,
        pitch_mm: 5.0,
        core_drill_mm: 19.0,
        minor_dia_mm: 18.5,
        clearance_medium_mm: 26.0,
        countersink_90_dia_mm: 26.5,
        din76_undercut_width_mm: 11.0,
        din76_undercut_dia_mm: 18.0,
        is_fine: false,
    },
    IsoThreadSpec {
        designation: "Tr28x5",
        nominal_dia_mm: 28.0,
        pitch_mm: 5.0,
        core_drill_mm: 23.0,
        minor_dia_mm: 22.5,
        clearance_medium_mm: 30.0,
        countersink_90_dia_mm: 30.5,
        din76_undercut_width_mm: 11.0,
        din76_undercut_dia_mm: 22.0,
        is_fine: false,
    },
    IsoThreadSpec {
        designation: "Tr32x6",
        nominal_dia_mm: 32.0,
        pitch_mm: 6.0,
        core_drill_mm: 26.0,
        minor_dia_mm: 25.0,
        clearance_medium_mm: 34.0,
        countersink_90_dia_mm: 35.0,
        din76_undercut_width_mm: 13.0,
        din76_undercut_dia_mm: 24.5,
        is_fine: false,
    },
    IsoThreadSpec {
        designation: "Tr36x6",
        nominal_dia_mm: 36.0,
        pitch_mm: 6.0,
        core_drill_mm: 30.0,
        minor_dia_mm: 29.0,
        clearance_medium_mm: 39.0,
        countersink_90_dia_mm: 39.5,
        din76_undercut_width_mm: 13.0,
        din76_undercut_dia_mm: 28.5,
        is_fine: false,
    },
    IsoThreadSpec {
        designation: "Tr40x7",
        nominal_dia_mm: 40.0,
        pitch_mm: 7.0,
        core_drill_mm: 33.0,
        minor_dia_mm: 32.0,
        clearance_medium_mm: 43.0,
        countersink_90_dia_mm: 43.5,
        din76_undercut_width_mm: 15.0,
        din76_undercut_dia_mm: 31.5,
        is_fine: false,
    },
    IsoThreadSpec {
        designation: "Tr48x8",
        nominal_dia_mm: 48.0,
        pitch_mm: 8.0,
        core_drill_mm: 40.0,
        minor_dia_mm: 39.0,
        clearance_medium_mm: 52.0,
        countersink_90_dia_mm: 52.5,
        din76_undercut_width_mm: 17.0,
        din76_undercut_dia_mm: 38.5,
        is_fine: false,
    },
    IsoThreadSpec {
        designation: "Tr50x8",
        nominal_dia_mm: 50.0,
        pitch_mm: 8.0,
        core_drill_mm: 42.0,
        minor_dia_mm: 41.0,
        clearance_medium_mm: 54.0,
        countersink_90_dia_mm: 54.5,
        din76_undercut_width_mm: 17.0,
        din76_undercut_dia_mm: 40.5,
        is_fine: false,
    },
    IsoThreadSpec {
        designation: "Tr60x9",
        nominal_dia_mm: 60.0,
        pitch_mm: 9.0,
        core_drill_mm: 51.0,
        minor_dia_mm: 50.0,
        clearance_medium_mm: 64.0,
        countersink_90_dia_mm: 64.5,
        din76_undercut_width_mm: 19.0,
        din76_undercut_dia_mm: 49.5,
        is_fine: false,
    },
    // --- ASME B1.1 Unified Inch Coarse & Fine (UNC / UNF) ---
    IsoThreadSpec {
        designation: "1/4-20UNC",
        nominal_dia_mm: 6.350,
        pitch_mm: 1.270,
        core_drill_mm: 5.10,
        minor_dia_mm: 4.976,
        clearance_medium_mm: 6.80,
        countersink_90_dia_mm: 7.40,
        din76_undercut_width_mm: 3.6,
        din76_undercut_dia_mm: 4.8,
        is_fine: false,
    },
    IsoThreadSpec {
        designation: "5/16-18UNC",
        nominal_dia_mm: 7.938,
        pitch_mm: 1.411,
        core_drill_mm: 6.60,
        minor_dia_mm: 6.411,
        clearance_medium_mm: 8.60,
        countersink_90_dia_mm: 9.20,
        din76_undercut_width_mm: 4.0,
        din76_undercut_dia_mm: 6.2,
        is_fine: false,
    },
    IsoThreadSpec {
        designation: "3/8-16UNC",
        nominal_dia_mm: 9.525,
        pitch_mm: 1.588,
        core_drill_mm: 8.00,
        minor_dia_mm: 7.805,
        clearance_medium_mm: 10.30,
        countersink_90_dia_mm: 11.00,
        din76_undercut_width_mm: 4.5,
        din76_undercut_dia_mm: 7.6,
        is_fine: false,
    },
    IsoThreadSpec {
        designation: "1/2-13UNC",
        nominal_dia_mm: 12.700,
        pitch_mm: 1.954,
        core_drill_mm: 10.80,
        minor_dia_mm: 10.584,
        clearance_medium_mm: 13.50,
        countersink_90_dia_mm: 14.50,
        din76_undercut_width_mm: 5.4,
        din76_undercut_dia_mm: 10.3,
        is_fine: false,
    },
    IsoThreadSpec {
        designation: "1/4-28UNF",
        nominal_dia_mm: 6.350,
        pitch_mm: 0.907,
        core_drill_mm: 5.50,
        minor_dia_mm: 5.368,
        clearance_medium_mm: 6.80,
        countersink_90_dia_mm: 7.40,
        din76_undercut_width_mm: 2.8,
        din76_undercut_dia_mm: 5.2,
        is_fine: true,
    },
    IsoThreadSpec {
        designation: "3/8-24UNF",
        nominal_dia_mm: 9.525,
        pitch_mm: 1.058,
        core_drill_mm: 8.50,
        minor_dia_mm: 8.379,
        clearance_medium_mm: 10.30,
        countersink_90_dia_mm: 11.00,
        din76_undercut_width_mm: 3.2,
        din76_undercut_dia_mm: 8.2,
        is_fine: true,
    },
    IsoThreadSpec {
        designation: "1/2-20UNF",
        nominal_dia_mm: 12.700,
        pitch_mm: 1.270,
        core_drill_mm: 11.50,
        minor_dia_mm: 11.326,
        clearance_medium_mm: 13.50,
        countersink_90_dia_mm: 14.50,
        din76_undercut_width_mm: 3.6,
        din76_undercut_dia_mm: 11.1,
        is_fine: true,
    },
    // --- ASME B1.20.1 Taper Pipe (NPT, 1:16 taper) ---
    IsoThreadSpec {
        designation: "1/8NPT",
        nominal_dia_mm: 10.287,
        pitch_mm: 0.941,
        core_drill_mm: 8.40,
        minor_dia_mm: 8.780,
        clearance_medium_mm: 11.0,
        countersink_90_dia_mm: 11.5,
        din76_undercut_width_mm: 3.0,
        din76_undercut_dia_mm: 8.4,
        is_fine: false,
    },
    IsoThreadSpec {
        designation: "1/4NPT",
        nominal_dia_mm: 13.716,
        pitch_mm: 1.411,
        core_drill_mm: 11.10,
        minor_dia_mm: 11.456,
        clearance_medium_mm: 14.5,
        countersink_90_dia_mm: 15.0,
        din76_undercut_width_mm: 4.0,
        din76_undercut_dia_mm: 11.0,
        is_fine: false,
    },
    IsoThreadSpec {
        designation: "3/8NPT",
        nominal_dia_mm: 17.145,
        pitch_mm: 1.411,
        core_drill_mm: 14.50,
        minor_dia_mm: 14.885,
        clearance_medium_mm: 18.0,
        countersink_90_dia_mm: 18.5,
        din76_undercut_width_mm: 4.0,
        din76_undercut_dia_mm: 14.4,
        is_fine: false,
    },
    IsoThreadSpec {
        designation: "1/2NPT",
        nominal_dia_mm: 21.336,
        pitch_mm: 1.814,
        core_drill_mm: 17.80,
        minor_dia_mm: 18.432,
        clearance_medium_mm: 22.5,
        countersink_90_dia_mm: 23.0,
        din76_undercut_width_mm: 5.0,
        din76_undercut_dia_mm: 18.0,
        is_fine: false,
    },
    IsoThreadSpec {
        designation: "3/4NPT",
        nominal_dia_mm: 26.670,
        pitch_mm: 1.814,
        core_drill_mm: 23.00,
        minor_dia_mm: 23.766,
        clearance_medium_mm: 28.0,
        countersink_90_dia_mm: 28.5,
        din76_undercut_width_mm: 5.0,
        din76_undercut_dia_mm: 23.3,
        is_fine: false,
    },
    IsoThreadSpec {
        designation: "1NPT",
        nominal_dia_mm: 33.401,
        pitch_mm: 2.209,
        core_drill_mm: 29.00,
        minor_dia_mm: 29.866,
        clearance_medium_mm: 35.0,
        countersink_90_dia_mm: 35.5,
        din76_undercut_width_mm: 6.0,
        din76_undercut_dia_mm: 29.3,
        is_fine: false,
    },
];

/// Looks up an extended industrial thread (`Tr`, `UNC`, `UNF`, `NPT`).
pub fn lookup_extended_thread_spec(designation: &str) -> Option<&'static IsoThreadSpec> {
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
    // Iteratively strip trailing DIN 103 / ASME class and handedness tokens in any order
    // (handles e.g. "Tr20x4 LH", "Tr20x4-LH-7H", "Tr20x4-7e-LH")
    loop {
        let mut changed = false;
        for suffix in [
            "-LH", "-RH", "-7E", "-7H", "-8E", "-8H", "-2A", "-2B", "-3A", "-3B", "LH", "RH",
        ] {
            if let Some(stripped) = norm.strip_suffix(suffix) {
                let candidate = stripped.trim_end_matches('-');
                if !candidate.is_empty()
                    && (suffix.starts_with('-')
                        || candidate.as_bytes().last().is_some_and(u8::is_ascii_digit))
                {
                    norm = candidate.to_string();
                    changed = true;
                    break;
                }
            }
        }
        if !changed {
            break;
        }
    }
    for spec in EXTENDED_THREAD_SPECS {
        if spec.designation.eq_ignore_ascii_case(&norm) {
            return Some(spec);
        }
    }
    // Match Tr<d>X<p> numerically (e.g. "Tr20x4.0" -> "Tr20x4")
    if let Some(rest) = norm.strip_prefix("TR") {
        if let Some((d_s, p_s)) = rest.split_once('X') {
            if let (Ok(d), Ok(p)) = (d_s.parse::<f64>(), p_s.parse::<f64>()) {
                return EXTENDED_THREAD_SPECS.iter().find(|s| {
                    s.designation.starts_with("Tr")
                        && (s.nominal_dia_mm - d).abs() < 1e-3
                        && (s.pitch_mm - p).abs() < 1e-3
                });
            }
        }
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

impl ThreadDetectionSource {
    /// Returns `true` iff this detection source is authoritative (`ExplicitFeature` or
    /// `Modeled3DHelix`). Pure geometric diameter matches (`IsoCoreDrillMatch` /
    /// `IsoExternalNominalMatch`) ALWAYS return `false`.
    pub const fn is_authoritative(self) -> bool {
        matches!(self, Self::ExplicitFeature | Self::Modeled3DHelix)
    }

    /// Returns `true` iff this detection source is an unverified heuristic diameter inference.
    pub const fn is_inferred(self) -> bool {
        !self.is_authoritative()
    }
}

/// A recognized or explicitly authored thread on any 3D axis (X, Y, Z, or arbitrary tilted axis).
#[derive(Debug, Clone, Serialize)]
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
    /// Explicitly serialized authority flag: `true` ONLY for `ExplicitFeature` / `Modeled3DHelix`,
    /// ALWAYS `false` for heuristic diameter matches (`IsoCoreDrillMatch` / `IsoExternalNominalMatch`).
    pub verified: bool,
    /// Explicitly serialized authoritative-thread flag matching [`Self::is_authoritative()`].
    pub is_authoritative: bool,
    /// Explicitly serialized heuristic-inference flag: `true` ONLY for `IsoCoreDrillMatch` /
    /// `IsoExternalNominalMatch`, ALWAYS `false` for `ExplicitFeature` / `Modeled3DHelix`.
    pub inferred: bool,
    pub confidence: f64,
    pub label_de: String,
}

impl<'de> Deserialize<'de> for DetectedThread {
    fn deserialize<D>(deserializer: D) -> Result<Self, D::Error>
    where
        D: serde::Deserializer<'de>,
    {
        #[derive(Deserialize)]
        struct DetectedThreadWire {
            face_id: u32,
            designation: String,
            nominal_dia_mm: f64,
            pitch_mm: f64,
            core_dia_mm: f64,
            length_mm: f64,
            axis_origin: [f64; 3],
            axis_dir: [f64; 3],
            is_internal: bool,
            left_hand: bool,
            modeled_3d: bool,
            source: ThreadDetectionSource,
            #[serde(default)]
            verified: Option<bool>,
            #[serde(default)]
            is_authoritative: Option<bool>,
            #[serde(default)]
            inferred: Option<bool>,
            confidence: f64,
            label_de: String,
        }
        let w = DetectedThreadWire::deserialize(deserializer)?;
        let authoritative = w.source.is_authoritative();
        // Fail-closed invariant: heuristic diameter matches can NEVER claim verified=true / inferred=false.
        let verified = if authoritative {
            w.verified.unwrap_or(true)
        } else {
            false
        };
        let is_authoritative = if authoritative {
            w.is_authoritative.unwrap_or(true)
        } else {
            false
        };
        let inferred = if authoritative {
            w.inferred.unwrap_or(false)
        } else {
            true
        };
        Ok(Self {
            face_id: w.face_id,
            designation: w.designation,
            nominal_dia_mm: w.nominal_dia_mm,
            pitch_mm: w.pitch_mm,
            core_dia_mm: w.core_dia_mm,
            length_mm: w.length_mm,
            axis_origin: w.axis_origin,
            axis_dir: w.axis_dir,
            is_internal: w.is_internal,
            left_hand: w.left_hand,
            modeled_3d: w.modeled_3d,
            source: w.source,
            verified,
            is_authoritative,
            inferred,
            confidence: w.confidence,
            label_de: w.label_de,
        })
    }
}

impl DetectedThread {
    /// Returns `true` iff this thread comes from an authoritative engineering definition
    /// (`ExplicitFeature` or modeled 3D helical thread geometry `Modeled3DHelix`), matching
    /// CAM tapping eligibility. Pure geometric diameter matches (`IsoCoreDrillMatch` /
    /// `IsoExternalNominalMatch`) return `false` and MUST be treated strictly as unverified hints.
    pub const fn is_authoritative(&self) -> bool {
        self.source.is_authoritative()
    }

    /// Returns `true` iff this entry is an unverified geometric diameter heuristic hint.
    pub const fn is_heuristic(&self) -> bool {
        self.source.is_inferred()
    }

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
            verified: true,
            is_authoritative: true,
            inferred: false,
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
        let auth = self.source.is_authoritative();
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
            verified: auth,
            is_authoritative: auth,
            inferred: !auth,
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
                verified: true,
                is_authoritative: true,
                inferred: false,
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
            // Require true axial overlap or direct contact (<= 0.25 mm gap) so two opposing
            // coaxial blind holes separated by a thin solid web (e.g. 1.0 mm) stay distinct.
            if axial_dist <= 0.5 * (t.length_mm + length_mm) + 0.25 {
                return true;
            }
        }
    }
    false
}

fn thread_source_priority(source: ThreadDetectionSource) -> u8 {
    match source {
        ThreadDetectionSource::ExplicitFeature => 3,
        ThreadDetectionSource::Modeled3DHelix => 2,
        ThreadDetectionSource::IsoCoreDrillMatch => 1,
        ThreadDetectionSource::IsoExternalNominalMatch => 0,
    }
}

/// Deduplicates coaxial, axially overlapping or contacting threads on the same internal/external
/// side (e.g. two 180° circumferentially split STEP half-cylinders or axially split through-bore
/// segments), preserving authoritative sources first while keeping opposing blind holes separated
/// by a solid web (> 0.25 mm axial gap) strictly distinct.
pub fn deduplicate_coaxial_threads(mut threads: Vec<DetectedThread>) -> Vec<DetectedThread> {
    if threads.len() <= 1 {
        return threads;
    }
    threads.sort_by(|a, b| {
        thread_source_priority(b.source)
            .cmp(&thread_source_priority(a.source))
            .then_with(|| b.confidence.total_cmp(&a.confidence))
            .then_with(|| {
                let fa = if a.face_id == 0 { u32::MAX } else { a.face_id };
                let fb = if b.face_id == 0 { u32::MAX } else { b.face_id };
                fa.cmp(&fb)
            })
            .then_with(|| a.designation.cmp(&b.designation))
    });

    let mut deduped: Vec<DetectedThread> = Vec::with_capacity(threads.len());
    for cand in threads {
        let mut merged_into: Option<usize> = None;
        for (idx, existing) in deduped.iter().enumerate() {
            if existing.is_internal != cand.is_internal {
                continue;
            }
            let radial_tol = (0.25 * existing.nominal_dia_mm.max(cand.nominal_dia_mm)).max(0.75);
            if !axes_coaxial(
                existing.axis_origin,
                existing.axis_dir,
                cand.axis_origin,
                cand.axis_dir,
                0.985,
                radial_tol,
            ) {
                continue;
            }
            if let Some(u) = v3_normalize(existing.axis_dir) {
                let axial_dist = v3_dot(v3_sub(cand.axis_origin, existing.axis_origin), u).abs();
                if axial_dist <= 0.5 * (existing.length_mm + cand.length_mm) + 0.25 {
                    merged_into = Some(idx);
                    break;
                }
            }
        }
        if let Some(idx) = merged_into {
            let ex = &mut deduped[idx];
            if cand.face_id != 0
                && (ex.face_id == 0 || (cand.face_id < ex.face_id && cand.source == ex.source))
            {
                ex.face_id = cand.face_id;
            }
            // If both entries describe the same thread across axially split segments, union their axial span.
            if ex.designation.eq_ignore_ascii_case(&cand.designation)
                && ex.left_hand == cand.left_hand
                && (ex.pitch_mm - cand.pitch_mm).abs() <= 0.05
            {
                if let Some(u) = v3_normalize(ex.axis_dir) {
                    let ex_lo = -0.5 * ex.length_mm.max(0.0);
                    let ex_hi = 0.5 * ex.length_mm.max(0.0);
                    let c_mid = v3_dot(v3_sub(cand.axis_origin, ex.axis_origin), u);
                    let c_half = 0.5 * cand.length_mm.max(0.0);
                    let u_lo = ex_lo.min(c_mid - c_half);
                    let u_hi = ex_hi.max(c_mid + c_half);
                    let new_len = (u_hi - u_lo).max(ex.length_mm);
                    let shift = 0.5 * (u_lo + u_hi);
                    ex.axis_origin = v3_add(ex.axis_origin, v3_scale(u, shift));
                    ex.length_mm = new_len;
                }
            }
        } else {
            deduped.push(cand);
        }
    }
    deduped
}

/// Partitions a thread list strictly into `(authoritative_threads, heuristic_thread_hints)`.
///
/// Authoritative threads (`ExplicitFeature` | `Modeled3DHelix`) are safe for manufacturing
/// drawings (SVG/PDF/DXF/hole table), STEP AP242 `THREAD:` annotations, PMI JSON `"threads"`,
/// and CAM tapping. Pure diameter matches (`IsoCoreDrillMatch` / `IsoExternalNominalMatch`) are
/// separated into unverified `heuristic_thread_hints`.
pub fn partition_authoritative_and_heuristic_threads(
    threads: &[DetectedThread],
) -> (Vec<DetectedThread>, Vec<DetectedThread>) {
    let mut authoritative = Vec::new();
    let mut heuristic = Vec::new();
    for t in threads {
        if t.is_authoritative() {
            authoritative.push(t.clone());
        } else {
            heuristic.push(t.clone());
        }
    }
    (authoritative, heuristic)
}

/// Automatically recognizes ISO threads across **all 3D axes** (X, Y, Z, and arbitrary tilted axes)
/// from a tessellated [`RenderMesh`], combined with any explicit parametric [`DetectedThread`]s.
///
/// Pipeline:
/// 1. Preserves and deduplicates all `explicit` threads (`ExplicitFeature`) with top priority
///    (merging duplicate annotations on 2×180° split through-cylinders while keeping opposing
///    blind holes separated by a solid web strictly distinct).
/// 2. Deduplicates coaxial split-cylinder faces (e.g. two 180° half-cylinders merge into one bore/shaft).
/// 3. Detects modeled 3D helical thread face clusters (`BSpline` / `Other` narrow axial-band faces
///    with periodic pitch spacing -> `Modeled3DHelix`, `confidence = 0.75`).
/// 4. Matches internal full cylindrical bores against `ISO_THREAD_SPECS` DIN 336 core drill diameters
///    within `±0.12 mm` (`IsoCoreDrillMatch`, `confidence = 0.85`).
/// 5. Detects external cylindrical shafts matching standard ISO nominal diameters when
///    cylindrical span `>= 1.5 * pitch` and not already covered (`IsoExternalNominalMatch`,
///    `confidence = 0.65`).
pub fn recognize_threads_from_mesh(
    mesh: &RenderMesh,
    explicit: &[DetectedThread],
) -> Vec<DetectedThread> {
    let mut detected: Vec<DetectedThread> = deduplicate_coaxial_threads(explicit.to_vec());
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
            verified: false,
            is_authoritative: false,
            inferred: true,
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
                SurfaceKind::Cone if !f.is_internal => {
                    // External coaxial lead-in chamfer cone at shaft end (never internal bore countersink)
                    let fnrm = v3_normalize(to_f64_3(f.normal)).unwrap_or([0.0, 0.0, 0.0]);
                    v3_dot(fnrm, g.axis_dir).abs() > 0.5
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
            verified: false,
            is_authoritative: false,
            inferred: true,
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

// ================================================================================================
// ISO 965-1:2013 Metric Thread Tolerance Engine (Tables 1-5 + ISO 3 R40 Preferred Number Rounding)
// ================================================================================================

/// Internal (nut/bore) vs. external (bolt/shaft) thread side.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum ThreadSide {
    Internal,
    External,
}

/// ISO 965-1 clause 5 fundamental deviation position (`G`/`H` internal; `e`/`f`/`g`/`h` external).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum Iso965Position {
    InternalG,
    InternalH,
    ExternalE,
    ExternalF,
    ExternalG,
    ExternalH,
}

impl Iso965Position {
    pub const fn side(self) -> ThreadSide {
        match self {
            Self::InternalG | Self::InternalH => ThreadSide::Internal,
            Self::ExternalE | Self::ExternalF | Self::ExternalG | Self::ExternalH => {
                ThreadSide::External
            }
        }
    }

    pub const fn letter(self) -> char {
        match self {
            Self::InternalG => 'G',
            Self::InternalH => 'H',
            Self::ExternalE => 'e',
            Self::ExternalF => 'f',
            Self::ExternalG => 'g',
            Self::ExternalH => 'h',
        }
    }

    /// Case-sensitive ISO 965-1 position parser (`G`/`H` = internal; `e`/`f`/`g`/`h` = external).
    pub fn from_letter(c: char) -> Option<Self> {
        match c {
            'G' => Some(Self::InternalG),
            'H' => Some(Self::InternalH),
            'e' => Some(Self::ExternalE),
            'f' => Some(Self::ExternalF),
            'g' => Some(Self::ExternalG),
            'h' => Some(Self::ExternalH),
            _ => None,
        }
    }
}

/// Parsed ISO 965-1 tolerance class (e.g., `6g`, `6H`, `4h`, `5H`, `6e`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub struct Iso965ToleranceClass {
    /// Pitch-diameter tolerance grade (`3..=9` external, `4..=8` internal).
    pub pitch_grade: u8,
    /// Crest-diameter tolerance grade (`4 | 6 | 8` external `Td`, `4..=8` internal `TD1`).
    pub crest_grade: u8,
    pub position: Iso965Position,
}

impl Iso965ToleranceClass {
    /// Parses compact (`"6g"`, `"6H"`, `"4h"`) or dual-grade (`"4g6g"`, `"5H6H"`) ISO 965-1 class tokens.
    pub fn parse(token: &str) -> Option<Self> {
        let t = token.trim();
        let bytes = t.as_bytes();
        if bytes.len() == 2 && bytes[0].is_ascii_digit() {
            let g = bytes[0] - b'0';
            let pos = Iso965Position::from_letter(bytes[1] as char)?;
            if !Self::valid_grades(g, g, pos) {
                return None;
            }
            return Some(Self {
                pitch_grade: g,
                crest_grade: g,
                position: pos,
            });
        }
        if bytes.len() == 4 && bytes[0].is_ascii_digit() && bytes[2].is_ascii_digit() {
            let pg = bytes[0] - b'0';
            let pos1 = Iso965Position::from_letter(bytes[1] as char)?;
            let cg = bytes[2] - b'0';
            let pos2 = Iso965Position::from_letter(bytes[3] as char)?;
            if pos1 != pos2 || !Self::valid_grades(pg, cg, pos1) {
                return None;
            }
            return Some(Self {
                pitch_grade: pg,
                crest_grade: cg,
                position: pos1,
            });
        }
        None
    }

    fn valid_grades(pg: u8, cg: u8, pos: Iso965Position) -> bool {
        match pos.side() {
            ThreadSide::Internal => (4..=8).contains(&pg) && (4..=8).contains(&cg),
            // ISO 965-1 Table 2 defines ONLY crest grades 4, 6, 8 for external major diameter Td
            // (grades 5 and 7 do NOT exist for external crest tolerances).
            ThreadSide::External => (3..=9).contains(&pg) && matches!(cg, 4 | 6 | 8),
        }
    }

    pub fn code(&self) -> String {
        let ch = self.position.letter();
        if self.pitch_grade == self.crest_grade {
            format!("{}{ch}", self.pitch_grade)
        } else {
            format!("{}{ch}{}{ch}", self.pitch_grade, self.crest_grade)
        }
    }
}

/// Complete ISO 965-1:2013 dimensional limits for a metric thread in millimetres and micrometres.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Iso965ThreadLimits {
    pub designation: String,
    pub nominal_dia_mm: f64,
    pub pitch_mm: f64,
    pub side: ThreadSide,
    pub tolerance_class: String,
    /// `true` for left-hand threads (`-LH` / `LH`), `false` for standard right-hand (`RH`).
    #[serde(default)]
    pub left_hand: bool,
    /// Fundamental deviation `EI` (>= 0 internal) or `es` (<= 0 external) in micrometres.
    pub fundamental_deviation_um: f64,
    /// Pitch diameter tolerance `TD2` (internal) or `Td2` (external) in micrometres.
    pub pitch_tolerance_um: f64,
    /// Crest diameter tolerance `TD1` (internal minor) or `Td` (external major) in micrometres.
    pub crest_tolerance_um: f64,
    /// Nominal pitch diameter `d2 = D2 = d - 0.64951905 * P` (mm).
    pub nominal_pitch_dia_mm: f64,
    /// Minimum major diameter (`d_min` external or `D_min` internal) in mm.
    pub major_min_mm: f64,
    /// Maximum major diameter (`d_max` external; `None` for internal threads per ISO 965-1).
    pub major_max_mm: Option<f64>,
    /// Minimum pitch diameter (`d2_min` / `D2_min`) in mm.
    pub pitch_min_mm: f64,
    /// Maximum pitch diameter (`d2_max` / `D2_max`) in mm.
    pub pitch_max_mm: f64,
    /// Minimum minor diameter (`d3_min` external or `D1_min` internal) in mm.
    pub minor_min_mm: f64,
    /// Maximum minor diameter (`d3_max` external or `D1_max` internal) in mm.
    pub minor_max_mm: f64,
    /// Recommended tap drill diameter inside `[D1_min, D1_max]` (for internal threads).
    pub tap_drill_recommended_mm: Option<f64>,
}

/// Verification result for a mating external/internal ISO 965-1 thread pair (e.g. `M12x1.5-6g` in `M12x1.5-6H`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Iso965ThreadFitReport {
    pub external: Iso965ThreadLimits,
    pub internal: Iso965ThreadLimits,
    /// Minimum radial/diametral pitch clearance `D2_min - d2_max` in micrometres (`>= 0` means clearance).
    pub min_pitch_clearance_um: f64,
    /// Maximum diametral pitch clearance `D2_max - d2_min` in micrometres.
    pub max_pitch_clearance_um: f64,
    /// Minimum major-crest clearance `D_min - d_max` in micrometres.
    pub min_major_clearance_um: f64,
    /// Minimum minor-root clearance `D1_min - d3_max` in micrometres.
    pub min_minor_clearance_um: f64,
    /// `true` iff pitch, major, and minor diameters have non-negative clearance (no interference).
    pub interference_free: bool,
    pub summary_de: String,
}

/// Canonical R40 decade mantissas (40 steps per decade, ISO 3 / ISO 965-1 printed values).
const ISO3_R40_MANTISSAS: [f64; 40] = [
    1.00, 1.06, 1.12, 1.18, 1.25, 1.32, 1.40, 1.50, 1.60, 1.70, 1.80, 1.90, 2.00, 2.12, 2.24, 2.36,
    2.50, 2.65, 2.80, 3.00, 3.15, 3.35, 3.55, 3.75, 4.00, 4.25, 4.50, 4.75, 5.00, 5.30, 5.60, 6.00,
    6.30, 6.70, 7.10, 7.50, 8.00, 8.50, 9.00, 9.50,
];

/// Converts an integer ISO 3 R40 step index (`step = 40 * decade + slot`) into the exact
/// ISO 965-1 printed micrometre value.
fn iso3_r40_from_step(step: i32) -> f64 {
    let decade = step.div_euclid(40);
    let slot = step.rem_euclid(40) as usize;
    let raw = ISO3_R40_MANTISSAS[slot] * 10.0_f64.powi(decade);
    if raw < 100.0 {
        // ISO 965-1 prints values < 100 um as two-digit integers (exact exception: 42.5 -> 42)
        if (raw - 42.5).abs() < 1e-6 {
            42.0
        } else {
            raw.round()
        }
    } else {
        raw.round()
    }
}

/// Finds the nearest ISO 3 R40 integer step index by geometric ratio (exact tie -> larger step).
fn iso3_r40_nearest_step(raw_um: f64) -> Option<i32> {
    if !raw_um.is_finite() || raw_um <= 0.0 {
        return None;
    }
    let decade = raw_um.log10().floor() as i32;
    let mut best_step = 40 * (decade + 1);
    let mut best_val = 10.0_f64.powi(decade + 1);
    let mut best_ratio = (best_val / raw_um).max(raw_um / best_val);
    for (slot, &b) in ISO3_R40_MANTISSAS.iter().enumerate() {
        let cand_step = 40 * decade + slot as i32;
        let cand_val = b * 10.0_f64.powi(decade);
        let ratio = (cand_val / raw_um).max(raw_um / cand_val);
        if ratio < best_ratio - 1e-12
            || ((ratio - best_ratio).abs() <= 1e-12 && cand_step > best_step)
        {
            best_ratio = ratio;
            best_val = cand_val;
            best_step = cand_step;
        }
    }
    let _ = best_val;
    Some(best_step)
}

/// Rounds a positive raw micrometre value to its ISO 965-1 printed R40 value.
fn iso3_r40_round_um(raw_um: f64) -> f64 {
    iso3_r40_nearest_step(raw_um).map_or(0.0, iso3_r40_from_step)
}

/// Geometric mean diameter `sqrt(d_lo * d_hi)` of the ISO 965-1 Table 4/5 diameter step containing `d`.
fn iso965_diameter_step_geom_mean(d_mm: f64) -> f64 {
    const STEPS: [(f64, f64); 9] = [
        (0.99, 1.4),
        (1.4, 2.8),
        (2.8, 5.6),
        (5.6, 11.2),
        (11.2, 22.4),
        (22.4, 45.0),
        (45.0, 90.0),
        (90.0, 180.0),
        (180.0, 355.0),
    ];
    for &(lo, hi) in &STEPS {
        if d_mm > lo && d_mm <= hi {
            return (lo * hi).sqrt();
        }
    }
    d_mm.clamp(1.0, 355.0)
}

/// Computes exact ISO 965-1:2013 dimensional limits for any metric diameter `d_mm`, pitch `p_mm`,
/// and tolerance class (`6g`, `6H`, `4h`, `5H`, `6e`, `4g6g`, etc.).
pub fn compute_iso965_thread_limits(
    nominal_dia_mm: f64,
    pitch_mm: f64,
    class: Iso965ToleranceClass,
) -> Result<Iso965ThreadLimits, String> {
    if !nominal_dia_mm.is_finite()
        || !pitch_mm.is_finite()
        || !(1.0..=355.0).contains(&nominal_dia_mm)
        || !(0.2..=8.0).contains(&pitch_mm)
    {
        return Err(format!(
            "ISO 965-1 Parameter ausserhalb des gueltigen Bereichs (d={nominal_dia_mm} mm, P={pitch_mm} mm)"
        ));
    }

    // 1. Fundamental deviation (ISO 965-1 Table 1)
    let dev_um = match class.position {
        Iso965Position::InternalH | Iso965Position::ExternalH => 0.0,
        Iso965Position::InternalG => iso3_r40_round_um(15.0 + 11.0 * pitch_mm),
        Iso965Position::ExternalG => -iso3_r40_round_um(15.0 + 11.0 * pitch_mm),
        Iso965Position::ExternalF => {
            if pitch_mm < 0.3 {
                return Err(
                    "ISO 965-1 Position 'f' ist erst ab Steigung P >= 0.3 mm definiert".into(),
                );
            }
            -iso3_r40_round_um(30.0 + 11.0 * pitch_mm)
        }
        Iso965Position::ExternalE => {
            if pitch_mm < 0.5 {
                return Err(
                    "ISO 965-1 Position 'e' ist erst ab Steigung P >= 0.5 mm definiert".into(),
                );
            }
            -iso3_r40_round_um(50.0 + 11.0 * pitch_mm)
        }
    };

    // 2. Pitch diameter tolerances Td2 / TD2 (ISO 965-1 Tables 4 & 5: exact integer R40 steps —
    //    4 steps per grade from grade 6, and TD2 is exactly +5 R40 steps above Td2!)
    let d_geom = iso965_diameter_step_geom_mean(nominal_dia_mm);
    let td2_6_raw = 90.0 * pitch_mm.powf(0.4) * d_geom.powf(0.1);
    let td2_6_step = iso3_r40_nearest_step(td2_6_raw)
        .ok_or_else(|| "ISO 965-1 Flankendurchmesser-Toleranz nicht berechenbar".to_string())?;
    let pitch_extra_steps = match class.position.side() {
        ThreadSide::External => 0,
        ThreadSide::Internal => 5,
    };
    let pitch_tol_um =
        iso3_r40_from_step(td2_6_step + 4 * (i32::from(class.pitch_grade) - 6) + pitch_extra_steps);

    // 3. Crest diameter tolerances TD1 / Td (ISO 965-1 Tables 2 & 3: exact integer R40 steps —
    //    4 steps per grade from grade 6)
    let crest_6_raw = match class.position.side() {
        ThreadSide::Internal => {
            if pitch_mm < 1.0 {
                433.0 * pitch_mm - 190.0 * pitch_mm.powf(1.22)
            } else {
                230.0 * pitch_mm.powf(0.7)
            }
        }
        ThreadSide::External => 180.0 * pitch_mm.powf(2.0 / 3.0) - 3.15 / pitch_mm.sqrt(),
    };
    let crest_6_step = iso3_r40_nearest_step(crest_6_raw).ok_or_else(|| {
        "ISO 965-1 Kerndurchmesser-/Aussendurchmesser-Toleranz nicht berechenbar".to_string()
    })?;
    let crest_tol_um = iso3_r40_from_step(crest_6_step + 4 * (i32::from(class.crest_grade) - 6));

    // 4. Exact ISO 724 basic profile geometry (`H = sqrt(3)/2 * P`)
    let h_tri = 0.866_025_403_784_438_6 * pitch_mm;
    let d2_nom = nominal_dia_mm - 0.75 * h_tri; // d - 0.64951905 * P
    let d1_nom = nominal_dia_mm - 1.25 * h_tri; // D1 = d - 1.08253175 * P
    let d3_nom = nominal_dia_mm - (17.0 / 12.0) * h_tri; // d3 = d - 1.22686932 * P

    let dev_mm = dev_um * 1e-3;
    let pitch_tol_mm = pitch_tol_um * 1e-3;
    let crest_tol_mm = crest_tol_um * 1e-3;

    let (major_min, major_max, pitch_min, pitch_max, minor_min, minor_max, tap_drill) =
        match class.position.side() {
            ThreadSide::External => {
                let d_max = nominal_dia_mm + dev_mm;
                let d_min = d_max - crest_tol_mm;
                let d2_max = d2_nom + dev_mm;
                let d2_min = d2_max - pitch_tol_mm;
                let d3_max = d3_nom + dev_mm;
                // ISO 965-1 root radius allowance `H/6`
                let d3_min = d3_max - pitch_tol_mm - (h_tri / 6.0);
                (d_min, Some(d_max), d2_min, d2_max, d3_min, d3_max, None)
            }
            ThreadSide::Internal => {
                let d_min = nominal_dia_mm + dev_mm;
                let d2_min = d2_nom + dev_mm;
                let d2_max = d2_min + pitch_tol_mm;
                let d1_min = d1_nom + dev_mm;
                let d1_max = d1_min + crest_tol_mm;
                // Recommended DIN 336 tap drill rounded to 0.05 mm inside the lower third of [D1_min, D1_max]
                let drill_target = d1_min + 0.35 * crest_tol_mm;
                let drill_05 = (drill_target * 20.0).round() / 20.0;
                let drill_clamped = drill_05.clamp(d1_min, d1_max);
                (
                    d_min,
                    None,
                    d2_min,
                    d2_max,
                    d1_min,
                    d1_max,
                    Some(drill_clamped),
                )
            }
        };

    if !minor_min.is_finite()
        || !pitch_min.is_finite()
        || !major_min.is_finite()
        || minor_min <= 0.0
        || pitch_min <= minor_min
        || major_min <= pitch_min
    {
        return Err(format!(
            "Physikalisch unzulaessiges ISO-965-1-Gewindeprofil (d={nominal_dia_mm} mm, P={pitch_mm} mm -> Kerndurchmesser {minor_min:.3} mm <= 0)"
        ));
    }

    let class_code = class.code();
    let desig = format!("M{nominal_dia_mm}x{pitch_mm}-{class_code}");
    Ok(Iso965ThreadLimits {
        designation: desig,
        nominal_dia_mm,
        pitch_mm,
        side: class.position.side(),
        tolerance_class: class_code,
        left_hand: false,
        fundamental_deviation_um: dev_um,
        pitch_tolerance_um: pitch_tol_um,
        crest_tolerance_um: crest_tol_um,
        nominal_pitch_dia_mm: d2_nom,
        major_min_mm: major_min,
        major_max_mm: major_max,
        pitch_min_mm: pitch_min,
        pitch_max_mm: pitch_max,
        minor_min_mm: minor_min,
        minor_max_mm: minor_max,
        tap_drill_recommended_mm: tap_drill,
    })
}

/// Parses a full metric thread callout with ISO 965-1 tolerance class, e.g.
/// `"M10-6g"`, `"M10x1.5-6H"`, `"M12x1.5-6g-LH"`, `"M8-4h"`, `"M20x1.5-5H"`.
pub fn parse_iso965_thread_limits(designation: &str) -> Result<Iso965ThreadLimits, String> {
    let raw = designation.trim();
    if raw.is_empty() {
        return Err("Leere Gewindebezeichnung".into());
    }
    // Preserve case for ISO 965-1 position letter (H/G internal vs e/f/g/h external)!
    // Split on '-' first so spaces inside "M 10 x 1.5" don't break base parsing, while
    // space-separated handedness ("M10-6g LH") or no-hyphen forms ("M10 6g LH") still parse cleanly.
    let cleaned = raw.replace(['×', '*'], "x").replace(',', ".");
    let mut base_tokens: Vec<String> = Vec::new();
    let mut class_opt: Option<Iso965ToleranceClass> = None;
    let hyphen_parts: Vec<&str> = cleaned
        .split('-')
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .collect();
    if hyphen_parts.is_empty() {
        return Err(format!("Ungueltige Gewindebezeichnung '{raw}'"));
    }
    let mut left_hand = false;
    let mut saw_lh = false;
    let mut saw_rh = false;
    for (idx, seg) in hyphen_parts.iter().enumerate() {
        if idx == 0 {
            for w in seg.split_whitespace() {
                if w.eq_ignore_ascii_case("LH") {
                    saw_lh = true;
                    left_hand = true;
                    continue;
                }
                if w.eq_ignore_ascii_case("RH") {
                    saw_rh = true;
                    continue;
                }
                if class_opt.is_none()
                    && !base_tokens.is_empty()
                    && Iso965ToleranceClass::parse(w).is_some()
                {
                    class_opt = Iso965ToleranceClass::parse(w);
                    continue;
                }
                base_tokens.push(w.to_string());
            }
        } else {
            for w in seg.split_whitespace() {
                if w.eq_ignore_ascii_case("LH") {
                    saw_lh = true;
                    left_hand = true;
                    continue;
                }
                if w.eq_ignore_ascii_case("RH") {
                    saw_rh = true;
                    continue;
                }
                if class_opt.is_none() {
                    if let Some(cls) = Iso965ToleranceClass::parse(w) {
                        class_opt = Some(cls);
                    }
                }
            }
        }
    }
    if saw_lh && saw_rh {
        return Err(format!(
            "Widerspruechliche Gangrichtung (LH und RH gleichzeitig) in '{raw}'"
        ));
    }
    let base_part = base_tokens.concat();
    let class = class_opt.ok_or_else(|| {
        format!("Keine gueltige ISO 965-1 Toleranzklasse (z. B. -6g, -6H, -4h) in '{raw}' gefunden")
    })?;

    // Resolve nominal diameter & pitch from `base_part` (explicit `M<d>x<P>` or coarse `M<d>`)
    let base_upper = base_part.to_ascii_uppercase();
    let rest = base_upper
        .strip_prefix('M')
        .ok_or_else(|| format!("ISO 965-1 erfordert metrisches M-Gewinde, erhalten: '{raw}'"))?;
    let (d_mm, p_mm) = if let Some((d_s, p_s)) = rest.split_once('X') {
        let d: f64 = d_s
            .parse()
            .map_err(|_| format!("Ungueltiger Nenndurchmesser in '{raw}'"))?;
        let p: f64 = p_s
            .parse()
            .map_err(|_| format!("Ungueltige Steigung in '{raw}'"))?;
        (d, p)
    } else {
        let spec = lookup_thread_spec(&base_upper).ok_or_else(|| {
            format!("Regelgewinde '{base_part}' nicht in ISO 261/DIN 13 Tabelle gefunden")
        })?;
        (spec.nominal_dia_mm, spec.pitch_mm)
    };

    let mut limits = compute_iso965_thread_limits(d_mm, p_mm, class)?;
    limits.left_hand = left_hand;
    if left_hand {
        limits.designation.push_str("-LH");
    }
    Ok(limits)
}

/// Checks mechanical fit & flank clearance between a mating external and internal ISO 965-1 thread
/// (e.g. `"M12x1.5-6g"` inside `"M12x1.5-6H"`).
pub fn check_iso965_thread_fit(
    external_designation: &str,
    internal_designation: &str,
) -> Result<Iso965ThreadFitReport, String> {
    let ext = parse_iso965_thread_limits(external_designation)?;
    let int = parse_iso965_thread_limits(internal_designation)?;
    if ext.side != ThreadSide::External {
        return Err(format!(
            "Erster Operand '{external_designation}' ist kein Aussengewinde (Kleinbuchstaben e/f/g/h)"
        ));
    }
    if int.side != ThreadSide::Internal {
        return Err(format!(
            "Zweiter Operand '{internal_designation}' ist kein Innengewinde (Grossbuchstaben G/H)"
        ));
    }
    if ext.left_hand != int.left_hand {
        return Err(format!(
            "Gewindepaarung inkompatibel (gegenlaeufige Gangrichtung): {} ({}) vs {} ({})",
            ext.designation,
            if ext.left_hand { "LH" } else { "RH" },
            int.designation,
            if int.left_hand { "LH" } else { "RH" }
        ));
    }
    if (ext.nominal_dia_mm - int.nominal_dia_mm).abs() > 1e-4
        || (ext.pitch_mm - int.pitch_mm).abs() > 1e-4
    {
        return Err(format!(
            "Gewindepaarung inkompatibel: M{}x{} vs M{}x{}",
            ext.nominal_dia_mm, ext.pitch_mm, int.nominal_dia_mm, int.pitch_mm
        ));
    }
    let ext_major_max = ext.major_max_mm.unwrap_or(ext.major_min_mm);
    let min_pitch_clearance_um = (int.pitch_min_mm - ext.pitch_max_mm) * 1000.0;
    let max_pitch_clearance_um = (int.pitch_max_mm - ext.pitch_min_mm) * 1000.0;
    let min_major_clearance_um = (int.major_min_mm - ext_major_max) * 1000.0;
    let min_minor_clearance_um = (int.minor_min_mm - ext.minor_max_mm) * 1000.0;
    let interference_free = min_pitch_clearance_um >= -1e-6
        && min_major_clearance_um >= -1e-6
        && min_minor_clearance_um >= -1e-6;
    let summary_de = format!(
        "ISO 965-1 Paarung {} / {}: Flankenspiel {:.1}..{:.1} um, Aussenspiel >= {:.1} um, Kernspiel >= {:.1} um ({})",
        ext.designation,
        int.designation,
        min_pitch_clearance_um,
        max_pitch_clearance_um,
        min_major_clearance_um,
        min_minor_clearance_um,
        if interference_free {
            "PASS (spielfrei montierbar)"
        } else {
            "FAIL (Uebermass / Klemmen)"
        }
    );
    Ok(Iso965ThreadFitReport {
        external: ext,
        internal: int,
        min_pitch_clearance_um,
        max_pitch_clearance_um,
        min_major_clearance_um,
        min_minor_clearance_um,
        interference_free,
        summary_de,
    })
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
            verified: true,
            is_authoritative: true,
            inferred: false,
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
