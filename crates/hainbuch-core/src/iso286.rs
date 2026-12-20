//! ISO 286-1 / ISO 286-2 Limits, Fits & Fundamental Deviations Engine (ISO-Passungssystem).
//!
//! Provides exact standard IT tolerance grades (IT5..IT16), fundamental deviations for
//! holes (`E`, `F`, `G`, `H`, `JS`, `K`, `M`, `N`, `P`, `R`, `S`) and shafts
//! (`d`, `e`, `f`, `g`, `h`, `js`, `k`, `m`, `n`, `p`, `r`, `s`) across nominal diameters
//! `1..=500 mm`, fit classification (Spielpassung / Übergangspassung / Presspassung),
//! and drawing / assembly fit formatting & verification.

use serde::{Deserialize, Serialize};

/// ISO 286 nominal diameter band upper bounds (mm): `(1..3], (3..6], ..., (400..500]`.
const DIA_UPPER_BOUNDS: [f64; 13] = [
    3.0, 6.0, 10.0, 18.0, 30.0, 50.0, 80.0, 120.0, 180.0, 250.0, 315.0, 400.0, 500.0,
];

/// Standard ISO 286-1 IT4 values in µm (used for exact `Delta = IT5 - IT4` on hole zones K..S).
const IT4_UM: [i32; 13] = [3, 4, 4, 5, 6, 7, 8, 10, 12, 14, 16, 18, 20];

/// Standard ISO 286-1 IT tolerance values in micrometers (µm) for grades IT5..=IT12.
/// Indexed by `[grade - 5][band_idx]`.
const IT_TABLE_UM: [[i32; 13]; 8] = [
    // IT5
    [4, 5, 6, 8, 9, 11, 13, 15, 18, 20, 23, 25, 27],
    // IT6
    [6, 8, 9, 11, 13, 16, 19, 22, 25, 29, 32, 36, 40],
    // IT7
    [10, 12, 15, 18, 21, 25, 30, 35, 40, 46, 52, 57, 63],
    // IT8
    [14, 18, 22, 27, 33, 39, 46, 54, 63, 72, 81, 89, 97],
    // IT9
    [25, 30, 36, 43, 52, 62, 74, 87, 100, 115, 130, 140, 155],
    // IT10
    [40, 48, 58, 70, 84, 100, 120, 140, 160, 185, 210, 230, 250],
    // IT11
    [60, 75, 90, 110, 130, 160, 190, 220, 250, 290, 320, 360, 400],
    // IT12
    [
        100, 120, 150, 180, 210, 250, 300, 350, 400, 460, 520, 570, 630,
    ],
];

/// Shaft upper fundamental deviations `es` (negative, in µm) for `d`, `e`, `f`, `g`.
const SHAFT_ES_D: [i32; 13] = [
    -20, -30, -40, -50, -65, -80, -100, -120, -145, -170, -190, -210, -230,
];
const SHAFT_ES_E: [i32; 13] = [
    -14, -20, -25, -32, -40, -50, -60, -72, -85, -100, -110, -125, -135,
];
const SHAFT_ES_F: [i32; 13] = [
    -6, -10, -13, -16, -20, -25, -30, -36, -43, -50, -56, -62, -68,
];
const SHAFT_ES_G: [i32; 13] = [-2, -4, -5, -6, -7, -9, -10, -12, -14, -15, -17, -18, -20];

/// Shaft lower fundamental deviations `ei` (positive, in µm) for `k` (IT4..7), `m`, `n`, `p`.
const SHAFT_EI_K: [i32; 13] = [0, 1, 1, 1, 2, 2, 2, 3, 3, 4, 4, 4, 5];
const SHAFT_EI_M: [i32; 13] = [2, 4, 6, 7, 8, 9, 11, 13, 15, 17, 20, 21, 23];
const SHAFT_EI_N: [i32; 13] = [4, 8, 10, 12, 15, 17, 20, 23, 27, 31, 34, 37, 40];
const SHAFT_EI_P: [i32; 13] = [6, 12, 15, 18, 22, 26, 32, 37, 43, 50, 56, 62, 68];

/// ISO 286-1 Table 2 fine sub-band upper bounds (mm) for shaft zones `r` and `s` (subdivided above 50 mm).
const SUB_DIA_UPPER_BOUNDS: [f64; 22] = [
    3.0, 6.0, 10.0, 18.0, 30.0, 50.0, 65.0, 80.0, 100.0, 120.0, 140.0, 160.0, 180.0, 200.0, 225.0,
    250.0, 280.0, 315.0, 355.0, 400.0, 450.0, 500.0,
];
/// Exact ISO 286-1 Table 2 shaft `ei` (µm) for zone `r` across all 22 sub-bands `(0..500] mm`.
const SHAFT_EI_R_SUB: [i32; 22] = [
    10, 15, 19, 23, 28, 34, 41, 43, 51, 54, 63, 65, 68, 77, 80, 84, 94, 98, 108, 114, 126, 132,
];
/// Exact ISO 286-1 Table 2 shaft `ei` (µm) for zone `s` across all 22 sub-bands `(0..500] mm`.
const SHAFT_EI_S_SUB: [i32; 22] = [
    14, 19, 23, 28, 35, 43, 53, 59, 71, 79, 92, 100, 108, 122, 130, 140, 158, 170, 190, 208, 232,
    252,
];

fn sub_diameter_band_index(nominal_mm: f64) -> Result<usize, String> {
    if !nominal_mm.is_finite() || !(1.0..=500.0).contains(&nominal_mm) {
        return Err(format!(
            "ISO-286-Nenndurchmesser muss in [1, 500] mm liegen (erhalten: {nominal_mm})"
        ));
    }
    for (idx, &upper) in SUB_DIA_UPPER_BOUNDS.iter().enumerate() {
        if nominal_mm <= upper {
            return Ok(idx);
        }
    }
    Ok(SUB_DIA_UPPER_BOUNDS.len() - 1)
}

/// Whether an ISO 286 tolerance zone applies to a hole (uppercase) or a shaft (lowercase).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Iso286FeatureKind {
    Hole,
    Shaft,
}

/// Parsed ISO 286 tolerance zone designation (e.g. `H7`, `g6`, `js6`, `P7`).
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct Iso286Code {
    pub kind: Iso286FeatureKind,
    pub letter: String,
    pub grade: u8,
}

impl Iso286Code {
    /// Parses a standard ISO 286 zone designation such as `"H7"`, `"g6"`, `"JS7"`, `"js6"`, `"p6"`.
    pub fn parse(raw: &str) -> Result<Self, String> {
        let s = raw.trim();
        if s.len() < 2 {
            return Err(format!("Ungültige ISO-286-Passungsangabe: '{raw}'"));
        }
        let split_pos = s
            .find(|c: char| c.is_ascii_digit())
            .ok_or_else(|| format!("ISO-286-Toleranzgrad (Zahl) fehlt in '{raw}'"))?;
        let letter = &s[..split_pos];
        let grade_str = &s[split_pos..];
        if letter.is_empty() || !letter.chars().all(|c| c.is_ascii_alphabetic()) {
            return Err(format!("Ungültiger ISO-286-Buchstabe in '{raw}'"));
        }
        let grade: u8 = grade_str
            .parse()
            .map_err(|_| format!("Ungültiger ISO-286-Grad '{grade_str}' in '{raw}'"))?;
        if !(5..=16).contains(&grade) {
            return Err(format!(
                "ISO-286-Toleranzgrad IT{grade} liegt außerhalb des unterstützten Bereichs IT5..IT16"
            ));
        }
        let all_upper = letter.chars().all(|c| c.is_ascii_uppercase());
        let all_lower = letter.chars().all(|c| c.is_ascii_lowercase());
        let kind = if all_upper {
            Iso286FeatureKind::Hole
        } else if all_lower {
            Iso286FeatureKind::Shaft
        } else {
            return Err(format!(
                "ISO-286-Buchstabe muss einheitlich groß (Bohrung) oder klein (Welle) sein: '{raw}'"
            ));
        };
        Ok(Self {
            kind,
            letter: letter.to_string(),
            grade,
        })
    }

    pub fn canonical(&self) -> String {
        format!("{}{}", self.letter, self.grade)
    }
}

/// Evaluated ISO 286 limit deviations for a single feature (hole or shaft).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Iso286Deviation {
    pub nominal_mm: f64,
    pub code: String,
    pub kind: Iso286FeatureKind,
    pub upper_um: f64,
    pub lower_um: f64,
    pub upper_mm: f64,
    pub lower_mm: f64,
    pub tolerance_um: f64,
    pub max_mm: f64,
    pub min_mm: f64,
    pub formatted_callout: String,
}

/// Mechanical classification of a hole/shaft fit pair per ISO 286-1.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum FitType {
    /// Clearance fit (Spielpassung): always positive clearance (`min_clearance_mm >= 0`).
    Clearance,
    /// Transition fit (Übergangspassung): clearance or interference possible.
    Transition,
    /// Interference / press fit (Presspassung): always negative clearance (`max_clearance_mm <= 0`).
    Interference,
}

impl FitType {
    pub fn label_de(self) -> &'static str {
        match self {
            FitType::Clearance => "Spielpassung",
            FitType::Transition => "Uebergangspassung",
            FitType::Interference => "Presspassung",
        }
    }
}

/// Complete ISO 286 fit evaluation between a mating hole and shaft.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Iso286FitResult {
    pub nominal_mm: f64,
    pub designation: String,
    pub hole: Iso286Deviation,
    pub shaft: Iso286Deviation,
    pub fit_type: FitType,
    /// `hole.min_mm - shaft.max_mm` (negative indicates interference / Übermaß).
    pub min_clearance_mm: f64,
    /// `hole.max_mm - shaft.min_mm` (negative indicates guaranteed interference).
    pub max_clearance_mm: f64,
    pub summary_de: String,
}

fn diameter_band_index(nominal_mm: f64) -> Result<usize, String> {
    if !nominal_mm.is_finite() || !(1.0..=500.0).contains(&nominal_mm) {
        return Err(format!(
            "ISO-286-Nenndurchmesser muss in [1, 500] mm liegen (erhalten: {nominal_mm})"
        ));
    }
    for (idx, &ub) in DIA_UPPER_BOUNDS.iter().enumerate() {
        if nominal_mm <= ub {
            return Ok(idx);
        }
    }
    Ok(DIA_UPPER_BOUNDS.len() - 1)
}

/// Returns the standard ISO 286 IT tolerance width in micrometers (µm).
pub fn iso286_it_um(nominal_mm: f64, grade: u8) -> Result<f64, String> {
    let band = diameter_band_index(nominal_mm)?;
    match grade {
        5..=12 => Ok(IT_TABLE_UM[(grade - 5) as usize][band] as f64),
        // ISO 286-1 exact 10x scaling rule: IT(k+5) = 10 * IT(k) for k >= 8
        13 => Ok(10.0 * IT_TABLE_UM[8 - 5][band] as f64),
        14 => Ok(10.0 * IT_TABLE_UM[9 - 5][band] as f64),
        15 => Ok(10.0 * IT_TABLE_UM[10 - 5][band] as f64),
        16 => Ok(10.0 * IT_TABLE_UM[11 - 5][band] as f64),
        _ => Err(format!("ISO-286-Grad IT{grade} wird nicht unterstützt")),
    }
}

/// Computes exact ISO 286 upper and lower limit deviations for a nominal diameter and tolerance zone.
pub fn evaluate_iso286(nominal_mm: f64, zone: &str) -> Result<Iso286Deviation, String> {
    let parsed = Iso286Code::parse(zone)?;
    let band = diameter_band_index(nominal_mm)?;
    let it = iso286_it_um(nominal_mm, parsed.grade)?;

    let (upper_um, lower_um) = match parsed.kind {
        Iso286FeatureKind::Shaft => match parsed.letter.as_str() {
            "h" => (0.0, -it),
            "g" => {
                let es = SHAFT_ES_G[band] as f64;
                (es, es - it)
            }
            "f" => {
                let es = SHAFT_ES_F[band] as f64;
                (es, es - it)
            }
            "e" => {
                let es = SHAFT_ES_E[band] as f64;
                (es, es - it)
            }
            "d" => {
                let es = SHAFT_ES_D[band] as f64;
                (es, es - it)
            }
            "js" => {
                // ISO 286-1 Table 2: for odd IT values (grades 7..11), js/JS rounds inward to floor(IT/2)
                let half = if parsed.grade >= 7 {
                    (0.5 * it).floor()
                } else {
                    0.5 * it
                };
                (half, -half)
            }
            "k" => {
                let ei = if parsed.grade <= 7 {
                    SHAFT_EI_K[band] as f64
                } else {
                    0.0
                };
                (ei + it, ei)
            }
            "m" => {
                let ei = SHAFT_EI_M[band] as f64;
                (ei + it, ei)
            }
            "n" => {
                let ei = SHAFT_EI_N[band] as f64;
                (ei + it, ei)
            }
            "p" => {
                let ei = SHAFT_EI_P[band] as f64;
                (ei + it, ei)
            }
            "r" => {
                let sub = sub_diameter_band_index(nominal_mm)?;
                let ei = SHAFT_EI_R_SUB[sub] as f64;
                (ei + it, ei)
            }
            "s" => {
                let sub = sub_diameter_band_index(nominal_mm)?;
                let ei = SHAFT_EI_S_SUB[sub] as f64;
                (ei + it, ei)
            }
            other => {
                return Err(format!(
                    "Unbekannte ISO-286-Wellentoleranzlage '{other}' (unterstützt: d,e,f,g,h,js,k,m,n,p,r,s)"
                ));
            }
        },
        Iso286FeatureKind::Hole => {
            // Exact ISO 286-1 Table 3 Delta = IT_n - IT_{n-1}:
            // - For nominal diameters <= 3 mm (`band == 0`), Delta = 0 for all hole zones!
            // - Above 3 mm: applies to K, M, N for grades IT3..=IT8 (including IT5 via IT4_UM)
            // - Above 3 mm: applies to P, R, S ONLY for grades IT3..=IT7 (NOT IT8!)
            let it_prev = if parsed.grade == 5 {
                IT4_UM[band] as f64
            } else if parsed.grade >= 6 {
                iso286_it_um(nominal_mm, parsed.grade - 1)?
            } else {
                0.0
            };
            let delta_kmn = if band > 0 && (5..=8).contains(&parsed.grade) {
                it - it_prev
            } else {
                0.0
            };
            let delta_prs = if band > 0 && (5..=7).contains(&parsed.grade) {
                it - it_prev
            } else {
                0.0
            };
            let sub = sub_diameter_band_index(nominal_mm)?;
            match parsed.letter.as_str() {
                "H" => (it, 0.0),
                "G" => {
                    let ei = -(SHAFT_ES_G[band] as f64);
                    (ei + it, ei)
                }
                "F" => {
                    let ei = -(SHAFT_ES_F[band] as f64);
                    (ei + it, ei)
                }
                "E" => {
                    let ei = -(SHAFT_ES_E[band] as f64);
                    (ei + it, ei)
                }
                "D" => {
                    let ei = -(SHAFT_ES_D[band] as f64);
                    (ei + it, ei)
                }
                "JS" => {
                    let half = if parsed.grade >= 7 {
                        (0.5 * it).floor()
                    } else {
                        0.5 * it
                    };
                    (half, -half)
                }
                "K" => {
                    let es = if parsed.grade <= 8 {
                        -(SHAFT_EI_K[band] as f64) + delta_kmn
                    } else {
                        0.0
                    };
                    (es, es - it)
                }
                "M" => {
                    let es = -(SHAFT_EI_M[band] as f64) + delta_kmn;
                    (es, es - it)
                }
                "N" => {
                    let es = if parsed.grade <= 8 {
                        -(SHAFT_EI_N[band] as f64) + delta_kmn
                    } else if nominal_mm > 3.0 {
                        0.0
                    } else {
                        -(SHAFT_EI_N[band] as f64)
                    };
                    (es, es - it)
                }
                "P" => {
                    let es = -(SHAFT_EI_P[band] as f64) + delta_prs;
                    (es, es - it)
                }
                "R" => {
                    let es = -(SHAFT_EI_R_SUB[sub] as f64) + delta_prs;
                    (es, es - it)
                }
                "S" => {
                    let es = -(SHAFT_EI_S_SUB[sub] as f64) + delta_prs;
                    (es, es - it)
                }
                other => {
                    return Err(format!(
                        "Unbekannte ISO-286-Bohrungstoleranzlage '{other}' (unterstützt: D,E,F,G,H,JS,K,M,N,P,R,S)"
                    ));
                }
            }
        }
    };

    let upper_mm = upper_um * 1e-3;
    let lower_mm = lower_um * 1e-3;
    let formatted_callout = format!("{} ({:+.3}/{:+.3})", parsed.canonical(), upper_mm, lower_mm);
    Ok(Iso286Deviation {
        nominal_mm,
        code: parsed.canonical(),
        kind: parsed.kind,
        upper_um,
        lower_um,
        upper_mm,
        lower_mm,
        tolerance_um: it,
        max_mm: nominal_mm + upper_mm,
        min_mm: nominal_mm + lower_mm,
        formatted_callout,
    })
}

/// Evaluates an ISO 286 fit pair (e.g. `30.0, "H7", "g6"` or `"H7/g6"`).
pub fn evaluate_fit_pair(
    nominal_mm: f64,
    hole_zone: &str,
    shaft_zone: &str,
) -> Result<Iso286FitResult, String> {
    let hole = evaluate_iso286(nominal_mm, hole_zone)?;
    let shaft = evaluate_iso286(nominal_mm, shaft_zone)?;
    if hole.kind != Iso286FeatureKind::Hole {
        return Err(format!(
            "Erste Passungsangabe '{}' muss eine Bohrung (Großbuchstabe, z. B. H7) sein",
            hole_zone
        ));
    }
    if shaft.kind != Iso286FeatureKind::Shaft {
        return Err(format!(
            "Zweite Passungsangabe '{}' muss eine Welle (Kleinbuchstabe, z. B. g6) sein",
            shaft_zone
        ));
    }
    let min_clearance_mm = hole.min_mm - shaft.max_mm;
    let max_clearance_mm = hole.max_mm - shaft.min_mm;
    let fit_type = if min_clearance_mm >= -1e-9 {
        FitType::Clearance
    } else if max_clearance_mm <= 1e-9 {
        FitType::Interference
    } else {
        FitType::Transition
    };
    let designation =
        format!("Ø{nominal_mm:.3} {}/{}", hole.code, shaft.code).replace(".000 ", " ");
    let summary_de = format!(
        "{designation} -> {}: Min-Spiel {:+.3} mm, Max-Spiel {:+.3} mm (Bohrung {:+.3}/{:+.3}, Welle {:+.3}/{:+.3})",
        fit_type.label_de(),
        min_clearance_mm,
        max_clearance_mm,
        hole.upper_mm,
        hole.lower_mm,
        shaft.upper_mm,
        shaft.lower_mm
    );
    Ok(Iso286FitResult {
        nominal_mm,
        designation,
        hole,
        shaft,
        fit_type,
        min_clearance_mm,
        max_clearance_mm,
        summary_de,
    })
}

/// Expands a drawing dimension tolerance string such as `"H7"` or `"H7/g6"` into an explicit
/// ISO 286 upper/lower deviation string (e.g. `"H7 (+0.021/+0.000)"`). Returns `None` if `raw`
/// is not an ISO 286 code (e.g. freeform `"±0.05"`).
pub fn format_drawing_iso286_callout(nominal_mm: f64, raw: &str) -> Option<String> {
    let trimmed = raw.trim();
    if trimmed.is_empty() {
        return None;
    }
    if let Some((h, s)) = trimmed.split_once('/') {
        if let Ok(fit) = evaluate_fit_pair(nominal_mm, h.trim(), s.trim()) {
            return Some(format!(
                "{}/{} ({}, {:+.3}..{:+.3})",
                fit.hole.code,
                fit.shaft.code,
                fit.fit_type.label_de(),
                fit.min_clearance_mm,
                fit.max_clearance_mm
            ));
        }
    }
    evaluate_iso286(nominal_mm, trimmed)
        .ok()
        .map(|d| d.formatted_callout)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn iso286_standard_tables_match_published_values() {
        // Ø30 H7 -> +21 / 0 µm
        let h7 = evaluate_iso286(30.0, "H7").expect("H7");
        assert!((h7.upper_um - 21.0).abs() < 1e-6);
        assert!((h7.lower_um - 0.0).abs() < 1e-6);

        // Ø30 g6 -> -7 / -20 µm
        let g6 = evaluate_iso286(30.0, "g6").expect("g6");
        assert!((g6.upper_um - (-7.0)).abs() < 1e-6);
        assert!((g6.lower_um - (-20.0)).abs() < 1e-6);

        // Ø30 H7/g6 -> Clearance fit (+0.007 .. +0.041 mm)
        let fit_cl = evaluate_fit_pair(30.0, "H7", "g6").expect("H7/g6");
        assert_eq!(fit_cl.fit_type, FitType::Clearance);
        assert!((fit_cl.min_clearance_mm - 0.007).abs() < 1e-6);
        assert!((fit_cl.max_clearance_mm - 0.041).abs() < 1e-6);

        // Ø30 H7/k6 -> Transition fit (-0.015 .. +0.019 mm)
        let fit_tr = evaluate_fit_pair(30.0, "H7", "k6").expect("H7/k6");
        assert_eq!(fit_tr.fit_type, FitType::Transition);
        assert!((fit_tr.min_clearance_mm - (-0.015)).abs() < 1e-6);
        assert!((fit_tr.max_clearance_mm - 0.019).abs() < 1e-6);

        // Ø30 H7/p6 -> Interference / Press fit (-0.035 .. -0.001 mm)
        let fit_in = evaluate_fit_pair(30.0, "H7", "p6").expect("H7/p6");
        assert_eq!(fit_in.fit_type, FitType::Interference);
        assert!((fit_in.min_clearance_mm - (-0.035)).abs() < 1e-6);
        assert!((fit_in.max_clearance_mm - (-0.001)).abs() < 1e-6);

        // Ø50 H7/f7 -> Clearance fit (+0.025 .. +0.075 mm)
        let fit_50 = evaluate_fit_pair(50.0, "H7", "f7").expect("50 H7/f7");
        assert_eq!(fit_50.fit_type, FitType::Clearance);
        assert!((fit_50.min_clearance_mm - 0.025).abs() < 1e-6);
        assert!((fit_50.max_clearance_mm - 0.075).abs() < 1e-6);

        // Drawing helper formats ISO 286 cleanly and ignores non-ISO strings
        let callout = format_drawing_iso286_callout(30.0, "H7").expect("callout");
        assert!(callout.contains("+0.021") && callout.contains("+0.000"));
        assert!(format_drawing_iso286_callout(30.0, "±0.1").is_none());
    }

    #[test]
    fn iso286_sub_bands_and_table3_hole_delta_rules_match_standard() {
        // ISO 286-1 Table 2 sub-band (450..500] mm: Ø500 s6 = +252 / +292 µm
        let s500 = evaluate_iso286(500.0, "s6").expect("500 s6");
        assert!((s500.lower_um - 252.0).abs() < 1e-6);
        assert!((s500.upper_um - 292.0).abs() < 1e-6);

        // ISO 286-1 Table 2 sub-band (65..80] mm vs (50..65] mm for s6: +59 vs +53 µm
        assert!((evaluate_iso286(60.0, "s6").unwrap().lower_um - 53.0).abs() < 1e-6);
        assert!((evaluate_iso286(70.0, "s6").unwrap().lower_um - 59.0).abs() < 1e-6);

        // ISO 286-1 Table 3: Ø30 N9 has ES = 0, EI = -52 µm (NOT -15/-67)
        let n9 = evaluate_iso286(30.0, "N9").expect("30 N9");
        assert!((n9.upper_um - 0.0).abs() < 1e-6);
        assert!((n9.lower_um - (-52.0)).abs() < 1e-6);

        // ISO 286-1 Table 3: Ø30 K9 has ES = 0, EI = -52 µm
        let k9 = evaluate_iso286(30.0, "K9").expect("30 K9");
        assert!((k9.upper_um - 0.0).abs() < 1e-6);
        assert!((k9.lower_um - (-52.0)).abs() < 1e-6);

        // ISO 286-1 Table 3: Ø30 P8 has NO Delta -> ES = -22, EI = -55 µm
        let p8 = evaluate_iso286(30.0, "P8").expect("30 P8");
        assert!((p8.upper_um - (-22.0)).abs() < 1e-6);
        assert!((p8.lower_um - (-55.0)).abs() < 1e-6);

        // ISO 286-1 Table 3: Ø30 K5 includes Delta = IT5(9) - IT4(6) = +3 -> ES = -2 + 3 = +1, EI = -8 µm
        let k5 = evaluate_iso286(30.0, "K5").expect("30 K5");
        assert!((k5.upper_um - 1.0).abs() < 1e-6);
        assert!((k5.lower_um - (-8.0)).abs() < 1e-6);

        // ISO 286-1 odd-IT JS7 rule: Ø30 IT7=21 µm -> ±floor(21/2) = ±10 µm (never ±10.5 -> ±0.011)
        let js7 = evaluate_iso286(30.0, "JS7").expect("30 JS7");
        assert!((js7.upper_um - 10.0).abs() < 1e-6);
        assert!((js7.lower_um - (-10.0)).abs() < 1e-6);

        // ISO 286-1 Table 3: for nominal_mm <= 3.0 (band == 0), Delta = 0 for all K..S zones!
        let k7_small = evaluate_iso286(2.5, "K7").expect("2.5 K7");
        assert!((k7_small.upper_um - 0.0).abs() < 1e-6);
        assert!((k7_small.lower_um - (-10.0)).abs() < 1e-6);
        let m7_small = evaluate_iso286(3.0, "M7").expect("3.0 M7");
        assert!((m7_small.upper_um - (-2.0)).abs() < 1e-6);
        assert!((m7_small.lower_um - (-12.0)).abs() < 1e-6);
        let p7_small = evaluate_iso286(3.0, "P7").expect("3.0 P7");
        assert!((p7_small.upper_um - (-6.0)).abs() < 1e-6);
        assert!((p7_small.lower_um - (-16.0)).abs() < 1e-6);

        // Out-of-table sub-1mm diameters (< 1.0 mm) must be rejected cleanly
        assert!(evaluate_iso286(0.5, "d6").is_err());
    }
}
