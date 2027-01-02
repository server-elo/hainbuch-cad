//! Parametric DIN/ISO Standard Parts Toolbox (Normteile).
//!
//! Generates watertight 3D OpenCASCADE B-Rep solids (`BrepSolid`) and fully editable
//! parametric `PartDocument`s for 6 industrial DIN/ISO standard part families:
//! - DIN 912 / ISO 4762: Zylinderschraube mit Innensechskant (Socket Head Cap Screw)
//! - DIN 933 / ISO 4017: Sechskantschraube (Hex Head Bolt)
//! - DIN 934 / ISO 4032: Sechskantmutter (Hex Nut)
//! - DIN 125 / ISO 7089: Unterlegscheibe (Flat Washer)
//! - DIN 7 / ISO 2338: Zylinderstift / Passstift (Parallel Dowel Pin)
//! - DIN 625 / ISO 15: Rillenkugellager (Deep Groove Ball Bearing)

use crate::{BasePlane, CoreError, FeatureKind, MaterialKind, PartDocument, PlaneRef};
use hainbuch_kernel::{BrepSolid, PlaneFrame};
use hainbuch_sketch::Sketch2D;
use serde::{Deserialize, Serialize};
use std::f64::consts::{PI, TAU};

/// Supported nominal metric sizes (M3..M24) for metric fasteners and washers.
pub const METRIC_SIZES: [u32; 10] = [3, 4, 5, 6, 8, 10, 12, 16, 20, 24];

/// Supported DIN 625 deep groove ball bearing codes.
pub const BEARING_CODES: [&str; 12] = [
    "608", "6000", "6001", "6002", "6004", "6200", "6202", "6204", "6205", "6206", "6208", "6210",
];

/// Exact DIN 912 / ISO 4762 socket head cap screw dimensions (mm).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Din912Dims {
    pub metric_size: u32,
    /// Nominal shank diameter `d` (mm).
    pub d: f64,
    /// Cylindrical head outer diameter `dk` (mm).
    pub dk: f64,
    /// Cylindrical head height `k` (mm).
    pub k: f64,
    /// Internal hexagon socket across-flats `s` (mm).
    pub s: f64,
    /// Internal hexagon socket depth `t` (mm).
    pub t: f64,
}

/// Exact DIN 933 / ISO 4017 hexagon head bolt dimensions (mm).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Din933Dims {
    pub metric_size: u32,
    /// Nominal shank diameter `d` (mm).
    pub d: f64,
    /// Hexagon head across-flats `s` (mm).
    pub s: f64,
    /// Hexagon head height `k` (mm).
    pub k: f64,
}

/// Exact DIN 934 / ISO 4032 hexagon nut dimensions (mm).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Din934Dims {
    pub metric_size: u32,
    /// Hexagon across-flats `s` (mm).
    pub s: f64,
    /// Nut height `m` (mm).
    pub m: f64,
    /// ISO metric coarse thread core bore diameter (mm).
    pub core_dia: f64,
}

/// Exact DIN 125 / ISO 7089 flat washer dimensions (mm).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Din125Dims {
    pub metric_size: u32,
    /// Inner bore diameter `d1` (mm).
    pub d1: f64,
    /// Outer diameter `d2` (mm).
    pub d2: f64,
    /// Washer thickness `h` (mm).
    pub h: f64,
}

/// Exact DIN 625 / ISO 15 deep groove ball bearing dimensions (mm).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Din625Dims {
    pub code: &'static str,
    /// Bore diameter `d` (mm).
    pub d: f64,
    /// Outer diameter `D` (mm).
    pub outer_d: f64,
    /// Bearing width `B` (mm).
    pub width_b: f64,
}

pub const DIN912_TABLE: [Din912Dims; 10] = [
    Din912Dims {
        metric_size: 3,
        d: 3.0,
        dk: 5.5,
        k: 3.0,
        s: 2.5,
        t: 1.3,
    },
    Din912Dims {
        metric_size: 4,
        d: 4.0,
        dk: 7.0,
        k: 4.0,
        s: 3.0,
        t: 2.0,
    },
    Din912Dims {
        metric_size: 5,
        d: 5.0,
        dk: 8.5,
        k: 5.0,
        s: 4.0,
        t: 2.5,
    },
    Din912Dims {
        metric_size: 6,
        d: 6.0,
        dk: 10.0,
        k: 6.0,
        s: 5.0,
        t: 3.0,
    },
    Din912Dims {
        metric_size: 8,
        d: 8.0,
        dk: 13.0,
        k: 8.0,
        s: 6.0,
        t: 4.0,
    },
    Din912Dims {
        metric_size: 10,
        d: 10.0,
        dk: 16.0,
        k: 10.0,
        s: 8.0,
        t: 5.0,
    },
    Din912Dims {
        metric_size: 12,
        d: 12.0,
        dk: 18.0,
        k: 12.0,
        s: 10.0,
        t: 6.0,
    },
    Din912Dims {
        metric_size: 16,
        d: 16.0,
        dk: 24.0,
        k: 16.0,
        s: 14.0,
        t: 8.0,
    },
    Din912Dims {
        metric_size: 20,
        d: 20.0,
        dk: 30.0,
        k: 20.0,
        s: 17.0,
        t: 10.0,
    },
    Din912Dims {
        metric_size: 24,
        d: 24.0,
        dk: 36.0,
        k: 24.0,
        s: 19.0,
        t: 12.0,
    },
];

pub const DIN933_TABLE: [Din933Dims; 10] = [
    Din933Dims {
        metric_size: 3,
        d: 3.0,
        s: 5.5,
        k: 2.0,
    },
    Din933Dims {
        metric_size: 4,
        d: 4.0,
        s: 7.0,
        k: 2.8,
    },
    Din933Dims {
        metric_size: 5,
        d: 5.0,
        s: 8.0,
        k: 3.5,
    },
    Din933Dims {
        metric_size: 6,
        d: 6.0,
        s: 10.0,
        k: 4.0,
    },
    Din933Dims {
        metric_size: 8,
        d: 8.0,
        s: 13.0,
        k: 5.3,
    },
    Din933Dims {
        metric_size: 10,
        d: 10.0,
        s: 17.0,
        k: 6.4,
    },
    Din933Dims {
        metric_size: 12,
        d: 12.0,
        s: 19.0,
        k: 7.5,
    },
    Din933Dims {
        metric_size: 16,
        d: 16.0,
        s: 24.0,
        k: 10.0,
    },
    Din933Dims {
        metric_size: 20,
        d: 20.0,
        s: 30.0,
        k: 12.5,
    },
    Din933Dims {
        metric_size: 24,
        d: 24.0,
        s: 36.0,
        k: 15.0,
    },
];

pub const DIN934_TABLE: [Din934Dims; 10] = [
    Din934Dims {
        metric_size: 3,
        s: 5.5,
        m: 2.4,
        core_dia: 2.5,
    },
    Din934Dims {
        metric_size: 4,
        s: 7.0,
        m: 3.2,
        core_dia: 3.3,
    },
    Din934Dims {
        metric_size: 5,
        s: 8.0,
        m: 4.0,
        core_dia: 4.2,
    },
    Din934Dims {
        metric_size: 6,
        s: 10.0,
        m: 5.0,
        core_dia: 5.0,
    },
    Din934Dims {
        metric_size: 8,
        s: 13.0,
        m: 6.5,
        core_dia: 6.8,
    },
    Din934Dims {
        metric_size: 10,
        s: 17.0,
        m: 8.0,
        core_dia: 8.5,
    },
    Din934Dims {
        metric_size: 12,
        s: 19.0,
        m: 10.0,
        core_dia: 10.2,
    },
    Din934Dims {
        metric_size: 16,
        s: 24.0,
        m: 13.0,
        core_dia: 14.0,
    },
    Din934Dims {
        metric_size: 20,
        s: 30.0,
        m: 16.0,
        core_dia: 17.5,
    },
    Din934Dims {
        metric_size: 24,
        s: 36.0,
        m: 19.0,
        core_dia: 21.0,
    },
];

pub const DIN125_TABLE: [Din125Dims; 10] = [
    Din125Dims {
        metric_size: 3,
        d1: 3.2,
        d2: 7.0,
        h: 0.5,
    },
    Din125Dims {
        metric_size: 4,
        d1: 4.3,
        d2: 9.0,
        h: 0.8,
    },
    Din125Dims {
        metric_size: 5,
        d1: 5.3,
        d2: 10.0,
        h: 1.0,
    },
    Din125Dims {
        metric_size: 6,
        d1: 6.4,
        d2: 12.0,
        h: 1.6,
    },
    Din125Dims {
        metric_size: 8,
        d1: 8.4,
        d2: 16.0,
        h: 1.6,
    },
    Din125Dims {
        metric_size: 10,
        d1: 10.5,
        d2: 20.0,
        h: 2.0,
    },
    Din125Dims {
        metric_size: 12,
        d1: 13.0,
        d2: 24.0,
        h: 2.5,
    },
    Din125Dims {
        metric_size: 16,
        d1: 17.0,
        d2: 30.0,
        h: 3.0,
    },
    Din125Dims {
        metric_size: 20,
        d1: 21.0,
        d2: 37.0,
        h: 3.0,
    },
    Din125Dims {
        metric_size: 24,
        d1: 25.0,
        d2: 44.0,
        h: 4.0,
    },
];

pub const DIN625_TABLE: [Din625Dims; 12] = [
    Din625Dims {
        code: "608",
        d: 8.0,
        outer_d: 22.0,
        width_b: 7.0,
    },
    Din625Dims {
        code: "6000",
        d: 10.0,
        outer_d: 26.0,
        width_b: 8.0,
    },
    Din625Dims {
        code: "6001",
        d: 12.0,
        outer_d: 28.0,
        width_b: 8.0,
    },
    Din625Dims {
        code: "6002",
        d: 15.0,
        outer_d: 32.0,
        width_b: 9.0,
    },
    Din625Dims {
        code: "6004",
        d: 20.0,
        outer_d: 42.0,
        width_b: 12.0,
    },
    Din625Dims {
        code: "6200",
        d: 10.0,
        outer_d: 30.0,
        width_b: 9.0,
    },
    Din625Dims {
        code: "6202",
        d: 15.0,
        outer_d: 35.0,
        width_b: 11.0,
    },
    Din625Dims {
        code: "6204",
        d: 20.0,
        outer_d: 47.0,
        width_b: 14.0,
    },
    Din625Dims {
        code: "6205",
        d: 25.0,
        outer_d: 52.0,
        width_b: 15.0,
    },
    Din625Dims {
        code: "6206",
        d: 30.0,
        outer_d: 62.0,
        width_b: 16.0,
    },
    Din625Dims {
        code: "6208",
        d: 40.0,
        outer_d: 80.0,
        width_b: 18.0,
    },
    Din625Dims {
        code: "6210",
        d: 50.0,
        outer_d: 90.0,
        width_b: 20.0,
    },
];

pub fn lookup_din912(metric_size: u32) -> Option<Din912Dims> {
    DIN912_TABLE
        .iter()
        .copied()
        .find(|d| d.metric_size == metric_size)
}

pub fn lookup_din933(metric_size: u32) -> Option<Din933Dims> {
    DIN933_TABLE
        .iter()
        .copied()
        .find(|d| d.metric_size == metric_size)
}

pub fn lookup_din934(metric_size: u32) -> Option<Din934Dims> {
    DIN934_TABLE
        .iter()
        .copied()
        .find(|d| d.metric_size == metric_size)
}

pub fn lookup_din125(metric_size: u32) -> Option<Din125Dims> {
    DIN125_TABLE
        .iter()
        .copied()
        .find(|d| d.metric_size == metric_size)
}

pub fn lookup_din625(code: &str) -> Option<Din625Dims> {
    let trimmed = code.trim();
    DIN625_TABLE
        .iter()
        .copied()
        .find(|d| d.code.eq_ignore_ascii_case(trimmed))
}

/// Parametric specification for a DIN/ISO standard part from the Hainbuch CAD Toolbox.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum ToolboxSpec {
    /// DIN 912 / ISO 4762 Zylinderschraube mit Innensechskant (M3..M24).
    Din912SocketScrew { metric_size: u32, length_mm: f64 },
    /// DIN 933 / ISO 4017 Sechskantschraube mit Gewinde bis Kopf (M3..M24).
    Din933HexBolt { metric_size: u32, length_mm: f64 },
    /// DIN 934 / ISO 4032 Sechskantmutter (M3..M24).
    Din934HexNut { metric_size: u32 },
    /// DIN 125 / ISO 7089 Unterlegscheibe Form A (M3..M24).
    Din125Washer { metric_size: u32 },
    /// DIN 7 / ISO 2338 Zylinderstift / Passstift mit Endfasen.
    Din7DowelPin { diameter_mm: f64, length_mm: f64 },
    /// DIN 625 / ISO 15 Rillenkugellager (608..6210).
    Din625BallBearing { code: String },
}

/// Catalog metadata descriptor for UI Task Pane, Assembly Picker, and MCP discovery.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ToolboxCatalogEntry {
    pub id: String,
    pub standard: String,
    pub name_de: String,
    pub category: String,
    pub description_de: String,
    pub default_spec: ToolboxSpec,
    pub available_sizes: Vec<String>,
}

/// Returns the complete catalog of parametric DIN/ISO standard part families.
pub fn list_toolbox_catalog() -> Vec<ToolboxCatalogEntry> {
    let metric_labels: Vec<String> = METRIC_SIZES.iter().map(|m| format!("M{m}")).collect();
    let bearing_labels: Vec<String> = BEARING_CODES.iter().map(|c| (*c).to_string()).collect();

    vec![
        ToolboxCatalogEntry {
            id: "din912".to_string(),
            standard: "DIN 912 / ISO 4762".to_string(),
            name_de: "Zylinderschraube mit Innensechskant".to_string(),
            category: "Schrauben".to_string(),
            description_de:
                "Zylinderschraube mit exaktem Innensechskant nach DIN 912 / ISO 4762 (M3 bis M24)"
                    .to_string(),
            default_spec: ToolboxSpec::Din912SocketScrew {
                metric_size: 8,
                length_mm: 30.0,
            },
            available_sizes: metric_labels.clone(),
        },
        ToolboxCatalogEntry {
            id: "din933".to_string(),
            standard: "DIN 933 / ISO 4017".to_string(),
            name_de: "Sechskantschraube".to_string(),
            category: "Schrauben".to_string(),
            description_de:
                "Sechskantschraube mit Schaft und exakter Schlüsselweite nach DIN 933 / ISO 4017 (M3 bis M24)"
                    .to_string(),
            default_spec: ToolboxSpec::Din933HexBolt {
                metric_size: 8,
                length_mm: 30.0,
            },
            available_sizes: metric_labels.clone(),
        },
        ToolboxCatalogEntry {
            id: "din934".to_string(),
            standard: "DIN 934 / ISO 4032".to_string(),
            name_de: "Sechskantmutter".to_string(),
            category: "Muttern".to_string(),
            description_de:
                "Sechskantmutter mit metrischer Kernbohrung nach DIN 934 / ISO 4032 (M3 bis M24)"
                    .to_string(),
            default_spec: ToolboxSpec::Din934HexNut { metric_size: 8 },
            available_sizes: metric_labels.clone(),
        },
        ToolboxCatalogEntry {
            id: "din125".to_string(),
            standard: "DIN 125 / ISO 7089".to_string(),
            name_de: "Unterlegscheibe".to_string(),
            category: "Scheiben".to_string(),
            description_de:
                "Flache Unterlegscheibe Form A nach DIN 125 / ISO 7089 (M3 bis M24)".to_string(),
            default_spec: ToolboxSpec::Din125Washer { metric_size: 8 },
            available_sizes: metric_labels,
        },
        ToolboxCatalogEntry {
            id: "din7".to_string(),
            standard: "DIN 7 / ISO 2338".to_string(),
            name_de: "Zylinderstift / Passstift".to_string(),
            category: "Stifte".to_string(),
            description_de:
                "Gehärteter Zylinderstift mit beidseitiger 45°-Endfase nach DIN 7 / ISO 2338"
                    .to_string(),
            default_spec: ToolboxSpec::Din7DowelPin {
                diameter_mm: 6.0,
                length_mm: 24.0,
            },
            available_sizes: vec![
                "Ø3".into(),
                "Ø4".into(),
                "Ø5".into(),
                "Ø6".into(),
                "Ø8".into(),
                "Ø10".into(),
                "Ø12".into(),
                "Ø16".into(),
                "Ø20".into(),
            ],
        },
        ToolboxCatalogEntry {
            id: "din625".to_string(),
            standard: "DIN 625 / ISO 15".to_string(),
            name_de: "Rillenkugellager".to_string(),
            category: "Wälzlager".to_string(),
            description_de:
                "Einreihiges Rillenkugellager mit abgesetzter Deckscheiben-/Laufbahnkontur nach DIN 625"
                    .to_string(),
            default_spec: ToolboxSpec::Din625BallBearing {
                code: "6204".to_string(),
            },
            available_sizes: bearing_labels,
        },
    ]
}

fn validate_length(length_mm: f64, min_mm: f64, max_mm: f64, label: &str) -> Result<(), CoreError> {
    if !length_mm.is_finite() || length_mm < min_mm || length_mm > max_mm {
        return Err(CoreError::InvalidDocument(format!(
            "{label}: Länge {length_mm} mm muss endlich zwischen {min_mm} und {max_mm} mm liegen."
        )));
    }
    Ok(())
}

/// Computes the standardized DIN 912 / ISO 4762 external thread length `b` (mm).
pub fn din912_thread_length_mm(d: f64, length_mm: f64) -> f64 {
    let raw = if length_mm <= 125.0 {
        2.0 * d + 12.0
    } else if length_mm <= 200.0 {
        2.0 * d + 18.0
    } else {
        2.0 * d + 25.0
    };
    raw.min(length_mm).clamp(d.min(length_mm), length_mm)
}

/// Computes the 45° end chamfer leg for a DIN 7 dowel pin, guaranteed strictly inside diameter and length.
pub fn dowel_pin_chamfer_mm(diameter_mm: f64, length_mm: f64) -> f64 {
    (0.12 * diameter_mm)
        .clamp(0.15, 2.5)
        .min(0.25 * length_mm)
        .min(0.30 * diameter_mm)
}

/// Computes the bearing inner/outer ring shoulder radii `(r_in, r_1, r_2, r_out)` and side recess depth.
fn bearing_profile_params(dims: Din625Dims) -> (f64, f64, f64, f64, f64) {
    let r_in = dims.d * 0.5;
    let r_out = dims.outer_d * 0.5;
    let span = r_out - r_in;
    let r_1 = r_in + 0.28 * span;
    let r_2 = r_out - 0.28 * span;
    let recess = (0.18 * dims.width_b)
        .clamp(0.5, 2.5)
        .min(0.35 * dims.width_b);
    (r_in, r_1, r_2, r_out, recess)
}

fn regular_hex_points_2d(across_flats_s: f64) -> [[f64; 2]; 6] {
    let circumradius = across_flats_s / 3.0_f64.sqrt();
    let mut pts = [[0.0_f64; 2]; 6];
    for (i, pt) in pts.iter_mut().enumerate() {
        let angle = (i as f64) * TAU / 6.0;
        *pt = [circumradius * angle.cos(), circumradius * angle.sin()];
    }
    pts
}

fn hex_area(across_flats_s: f64) -> f64 {
    0.5 * 3.0_f64.sqrt() * across_flats_s * across_flats_s
}

fn add_closed_polyline_to_sketch(
    sk: &mut Sketch2D,
    pts: &[[f64; 2]],
) -> Vec<hainbuch_sketch::EntityId> {
    let ids: Vec<_> = pts
        .iter()
        .map(|p| sk.add_point(p[0], p[1], false))
        .collect();
    for i in 0..ids.len() {
        sk.add_line(ids[i], ids[(i + 1) % ids.len()], false);
    }
    ids
}

fn format_dim(val: f64) -> String {
    if (val - val.round()).abs() < 1e-6 {
        format!("{}", val.round() as i64)
    } else {
        format!("{val:.1}")
    }
}

impl ToolboxSpec {
    /// Validates all parameters against the supported DIN/ISO tables and finite numeric bounds.
    pub fn validate(&self) -> Result<(), CoreError> {
        match self {
            ToolboxSpec::Din912SocketScrew {
                metric_size,
                length_mm,
            } => {
                if lookup_din912(*metric_size).is_none() {
                    return Err(CoreError::InvalidDocument(format!(
                        "DIN 912: Nicht unterstützte Gewindegröße M{metric_size} (erlaubt: M3, M4, M5, M6, M8, M10, M12, M16, M20, M24)."
                    )));
                }
                validate_length(*length_mm, 2.0, 500.0, "DIN 912")?;
            }
            ToolboxSpec::Din933HexBolt {
                metric_size,
                length_mm,
            } => {
                if lookup_din933(*metric_size).is_none() {
                    return Err(CoreError::InvalidDocument(format!(
                        "DIN 933: Nicht unterstützte Gewindegröße M{metric_size} (erlaubt: M3, M4, M5, M6, M8, M10, M12, M16, M20, M24)."
                    )));
                }
                validate_length(*length_mm, 2.0, 500.0, "DIN 933")?;
            }
            ToolboxSpec::Din934HexNut { metric_size } => {
                if lookup_din934(*metric_size).is_none() {
                    return Err(CoreError::InvalidDocument(format!(
                        "DIN 934: Nicht unterstützte Gewindegröße M{metric_size} (erlaubt: M3, M4, M5, M6, M8, M10, M12, M16, M20, M24)."
                    )));
                }
            }
            ToolboxSpec::Din125Washer { metric_size } => {
                if lookup_din125(*metric_size).is_none() {
                    return Err(CoreError::InvalidDocument(format!(
                        "DIN 125: Nicht unterstützte Gewindegröße M{metric_size} (erlaubt: M3, M4, M5, M6, M8, M10, M12, M16, M20, M24)."
                    )));
                }
            }
            ToolboxSpec::Din7DowelPin {
                diameter_mm,
                length_mm,
            } => {
                if !diameter_mm.is_finite() || *diameter_mm < 1.0 || *diameter_mm > 100.0 {
                    return Err(CoreError::InvalidDocument(format!(
                        "DIN 7: Durchmesser {diameter_mm} mm muss endlich zwischen 1,0 und 100,0 mm liegen."
                    )));
                }
                validate_length(*length_mm, 2.0, 500.0, "DIN 7")?;
            }
            ToolboxSpec::Din625BallBearing { code } => {
                if lookup_din625(code).is_none() {
                    return Err(CoreError::InvalidDocument(format!(
                        "DIN 625: Unbekannter Lager-Kurzzeichen-Code '{}' (erlaubt: {}).",
                        code.trim(),
                        BEARING_CODES.join(", ")
                    )));
                }
            }
        }
        Ok(())
    }

    /// Authentic German DIN designation suitable for part names and BOM rows.
    pub fn display_name(&self) -> String {
        match self {
            ToolboxSpec::Din912SocketScrew {
                metric_size,
                length_mm,
            } => format!("DIN 912 M{metric_size}x{}", format_dim(*length_mm)),
            ToolboxSpec::Din933HexBolt {
                metric_size,
                length_mm,
            } => format!("DIN 933 M{metric_size}x{}", format_dim(*length_mm)),
            ToolboxSpec::Din934HexNut { metric_size } => format!("DIN 934 M{metric_size}"),
            ToolboxSpec::Din125Washer { metric_size } => format!("DIN 125 M{metric_size}"),
            ToolboxSpec::Din7DowelPin {
                diameter_mm,
                length_mm,
            } => format!(
                "DIN 7 {}x{}",
                format_dim(*diameter_mm),
                format_dim(*length_mm)
            ),
            ToolboxSpec::Din625BallBearing { code } => format!("DIN 625 {}", code.trim()),
        }
    }

    /// Standard normalized part number for BOM rollups.
    pub fn part_number(&self) -> String {
        match self {
            ToolboxSpec::Din912SocketScrew {
                metric_size,
                length_mm,
            } => format!("DIN912-M{metric_size}x{}", format_dim(*length_mm)),
            ToolboxSpec::Din933HexBolt {
                metric_size,
                length_mm,
            } => format!("DIN933-M{metric_size}x{}", format_dim(*length_mm)),
            ToolboxSpec::Din934HexNut { metric_size } => format!("DIN934-M{metric_size}"),
            ToolboxSpec::Din125Washer { metric_size } => format!("DIN125-M{metric_size}"),
            ToolboxSpec::Din7DowelPin {
                diameter_mm,
                length_mm,
            } => format!(
                "DIN7-D{}x{}",
                format_dim(*diameter_mm),
                format_dim(*length_mm)
            ),
            ToolboxSpec::Din625BallBearing { code } => format!("DIN625-{}", code.trim()),
        }
    }

    /// Default engineering material for this standard part family.
    pub fn default_material(&self) -> MaterialKind {
        MaterialKind::AlloySteel42CrMo4
    }

    /// Exact closed-form analytical 3D volume (mm³) for B-Rep verification and mass checks.
    pub fn analytical_volume_mm3(&self) -> Result<f64, CoreError> {
        self.validate()?;
        let vol = match self {
            ToolboxSpec::Din912SocketScrew {
                metric_size,
                length_mm,
            } => {
                let d = lookup_din912(*metric_size).ok_or_else(|| {
                    CoreError::InvalidDocument(format!("Ungültige DIN 912 Größe M{metric_size}"))
                })?;
                let v_head = PI * (d.dk * 0.5).powi(2) * d.k;
                let v_shank = PI * (d.d * 0.5).powi(2) * (*length_mm);
                let v_socket = hex_area(d.s) * d.t;
                v_head + v_shank - v_socket
            }
            ToolboxSpec::Din933HexBolt {
                metric_size,
                length_mm,
            } => {
                let d = lookup_din933(*metric_size).ok_or_else(|| {
                    CoreError::InvalidDocument(format!("Ungültige DIN 933 Größe M{metric_size}"))
                })?;
                let v_head = hex_area(d.s) * d.k;
                let v_shank = PI * (d.d * 0.5).powi(2) * (*length_mm);
                v_head + v_shank
            }
            ToolboxSpec::Din934HexNut { metric_size } => {
                let d = lookup_din934(*metric_size).ok_or_else(|| {
                    CoreError::InvalidDocument(format!("Ungültige DIN 934 Größe M{metric_size}"))
                })?;
                (hex_area(d.s) - PI * (d.core_dia * 0.5).powi(2)) * d.m
            }
            ToolboxSpec::Din125Washer { metric_size } => {
                let d = lookup_din125(*metric_size).ok_or_else(|| {
                    CoreError::InvalidDocument(format!("Ungültige DIN 125 Größe M{metric_size}"))
                })?;
                PI * ((d.d2 * 0.5).powi(2) - (d.d1 * 0.5).powi(2)) * d.h
            }
            ToolboxSpec::Din7DowelPin {
                diameter_mm,
                length_mm,
            } => {
                let r = diameter_mm * 0.5;
                let c = dowel_pin_chamfer_mm(*diameter_mm, *length_mm);
                let r_end = r - c;
                let v_mid = PI * r * r * (length_mm - 2.0 * c);
                let v_frustum = (PI * c / 3.0) * (r * r + r * r_end + r_end * r_end);
                v_mid + 2.0 * v_frustum
            }
            ToolboxSpec::Din625BallBearing { code } => {
                let dims = lookup_din625(code).ok_or_else(|| {
                    CoreError::InvalidDocument(format!("Ungültiger DIN 625 Lager-Code '{code}'"))
                })?;
                let (r_in, r_1, r_2, r_out, recess) = bearing_profile_params(dims);
                let v_full = PI * (r_out * r_out - r_in * r_in) * dims.width_b;
                let v_recess = 2.0 * PI * (r_2 * r_2 - r_1 * r_1) * recess;
                v_full - v_recess
            }
        };
        Ok(vol)
    }
}

/// Generates a watertight 3D OpenCASCADE B-Rep solid for any DIN/ISO standard part specification.
///
/// Coordinate convention (Hainbuch CAD spindle/vertical `+Y` axis):
/// - Screws/Bolts (`DIN 912`, `DIN 933`): bearing surface under head at `Y = 0`, head `[0, +k]`, shank `[-L, 0]`.
/// - Nuts/Washers/Pins/Bearings (`DIN 934`, `DIN 125`, `DIN 7`, `DIN 625`): seated on `Y = 0`, extending to `+Y`.
pub fn generate_toolbox_solid(spec: &ToolboxSpec) -> Result<BrepSolid, CoreError> {
    spec.validate()?;

    match spec {
        ToolboxSpec::Din912SocketScrew {
            metric_size,
            length_mm,
        } => {
            let dims = lookup_din912(*metric_size).ok_or_else(|| {
                CoreError::InvalidDocument(format!("Ungültige DIN 912 Größe M{metric_size}"))
            })?;
            let overlap = (dims.k * 0.25).min(0.5);
            let head =
                BrepSolid::make_cylinder(dims.dk * 0.5, dims.k, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0])?;
            let shank = BrepSolid::make_cylinder(
                dims.d * 0.5,
                *length_mm + overlap,
                [0.0, -*length_mm, 0.0],
                [0.0, 1.0, 0.0],
            )?;
            let body = head.fuse(&shank)?;
            let hex_pts = regular_hex_points_2d(dims.s);
            let socket_tool = BrepSolid::extrude_polygon(
                PlaneFrame::top().offset(dims.k - dims.t),
                &hex_pts,
                dims.t + 0.5,
                false,
            )?;
            let screw = body.cut(&socket_tool)?;
            Ok(screw)
        }
        ToolboxSpec::Din933HexBolt {
            metric_size,
            length_mm,
        } => {
            let dims = lookup_din933(*metric_size).ok_or_else(|| {
                CoreError::InvalidDocument(format!("Ungültige DIN 933 Größe M{metric_size}"))
            })?;
            let overlap = (dims.k * 0.25).min(0.5);
            let hex_pts = regular_hex_points_2d(dims.s);
            let head = BrepSolid::extrude_polygon(PlaneFrame::top(), &hex_pts, dims.k, false)?;
            let shank = BrepSolid::make_cylinder(
                dims.d * 0.5,
                *length_mm + overlap,
                [0.0, -*length_mm, 0.0],
                [0.0, 1.0, 0.0],
            )?;
            let bolt = head.fuse(&shank)?;
            Ok(bolt)
        }
        ToolboxSpec::Din934HexNut { metric_size } => {
            let dims = lookup_din934(*metric_size).ok_or_else(|| {
                CoreError::InvalidDocument(format!("Ungültige DIN 934 Größe M{metric_size}"))
            })?;
            let hex_pts = regular_hex_points_2d(dims.s);
            let outer = BrepSolid::extrude_polygon(PlaneFrame::top(), &hex_pts, dims.m, false)?;
            let bore = BrepSolid::make_cylinder(
                dims.core_dia * 0.5,
                dims.m + 1.0,
                [0.0, -0.5, 0.0],
                [0.0, 1.0, 0.0],
            )?;
            let nut = outer.cut(&bore)?;
            Ok(nut)
        }
        ToolboxSpec::Din125Washer { metric_size } => {
            let dims = lookup_din125(*metric_size).ok_or_else(|| {
                CoreError::InvalidDocument(format!("Ungültige DIN 125 Größe M{metric_size}"))
            })?;
            let outer =
                BrepSolid::make_cylinder(dims.d2 * 0.5, dims.h, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0])?;
            let bore = BrepSolid::make_cylinder(
                dims.d1 * 0.5,
                dims.h + 1.0,
                [0.0, -0.5, 0.0],
                [0.0, 1.0, 0.0],
            )?;
            let washer = outer.cut(&bore)?;
            Ok(washer)
        }
        ToolboxSpec::Din7DowelPin {
            diameter_mm,
            length_mm,
        } => {
            let r = diameter_mm * 0.5;
            let c = dowel_pin_chamfer_mm(*diameter_mm, *length_mm);
            let profile = [
                [0.0, 0.0],
                [r - c, 0.0],
                [r, c],
                [r, *length_mm - c],
                [r - c, *length_mm],
                [0.0, *length_mm],
            ];
            let pin = BrepSolid::revolve_polygon(
                PlaneFrame::front(),
                &profile,
                [0.0, 0.0, 0.0],
                [0.0, 1.0, 0.0],
                360.0,
            )?;
            Ok(pin)
        }
        ToolboxSpec::Din625BallBearing { code } => {
            let dims = lookup_din625(code).ok_or_else(|| {
                CoreError::InvalidDocument(format!("Ungültiger DIN 625 Lager-Code '{code}'"))
            })?;
            let (r_in, r_1, r_2, r_out, recess) = bearing_profile_params(dims);
            let b = dims.width_b;
            let profile = [
                [r_in, 0.0],
                [r_1, 0.0],
                [r_1, recess],
                [r_2, recess],
                [r_2, 0.0],
                [r_out, 0.0],
                [r_out, b],
                [r_2, b],
                [r_2, b - recess],
                [r_1, b - recess],
                [r_1, b],
                [r_in, b],
            ];
            let bearing = BrepSolid::revolve_polygon(
                PlaneFrame::front(),
                &profile,
                [0.0, 0.0, 0.0],
                [0.0, 1.0, 0.0],
                360.0,
            )?;
            Ok(bearing)
        }
    }
}

/// Generates a full editable parametric `PartDocument` with authentic DIN name, material,
/// global parameters, and feature tree for any DIN/ISO standard part specification.
pub fn generate_toolbox_part_document(spec: &ToolboxSpec) -> Result<PartDocument, CoreError> {
    spec.validate()?;

    let mut doc = PartDocument::empty(spec.display_name());
    doc.material = spec.default_material();

    match spec {
        ToolboxSpec::Din912SocketScrew {
            metric_size,
            length_mm,
        } => {
            let dims = lookup_din912(*metric_size).ok_or_else(|| {
                CoreError::InvalidDocument(format!("Ungültige DIN 912 Größe M{metric_size}"))
            })?;
            let thread_spec = crate::threads::lookup_thread_spec(&format!("M{metric_size}"))
                .ok_or_else(|| {
                    CoreError::InvalidDocument(format!(
                        "Ungültiges ISO-Regelgewinde M{metric_size} für DIN 912"
                    ))
                })?;
            let thread_len = din912_thread_length_mm(dims.d, *length_mm);
            let overlap = (dims.k * 0.25).min(0.5);

            doc.set_parameter(
                "d",
                format!("{}", dims.d),
                "mm",
                "Nenndurchmesser (DIN 912)",
            );
            doc.set_parameter("L", format!("{length_mm}"), "mm", "Schaftlänge (DIN 912)");
            doc.set_parameter(
                "dk",
                format!("{}", dims.dk),
                "mm",
                "Kopfdurchmesser (DIN 912)",
            );
            doc.set_parameter("k", format!("{}", dims.k), "mm", "Kopfhöhe (DIN 912)");
            doc.set_parameter(
                "s",
                format!("{}", dims.s),
                "mm",
                "Innensechskant Schlüsselweite (DIN 912)",
            );
            doc.set_parameter(
                "t",
                format!("{}", dims.t),
                "mm",
                "Innensechskant Tiefe (DIN 912)",
            );
            doc.set_parameter(
                "P",
                format!("{}", thread_spec.pitch_mm),
                "mm",
                "Gewindesteigung (ISO 261)",
            );
            doc.set_parameter("b", format!("{thread_len}"), "mm", "Gewindelänge (DIN 912)");

            // 1. Cylindrical head [0, +k]
            let mut sk_head = Sketch2D::new();
            let c_head = sk_head.add_circle(0.0, 0.0, dims.dk * 0.5, false);
            let sk_head_id = doc.push_feature(
                format!("Skizze Zylinderkopf Ø{}", format_dim(dims.dk)),
                FeatureKind::Sketch {
                    plane: PlaneRef::new(BasePlane::Top, 0.0),
                    plane_feature_id: None,
                    sketch: sk_head,
                },
            );
            let boss_head_id = doc.push_feature(
                format!("Zylinderkopf k={}", format_dim(dims.k)),
                FeatureKind::ExtrudeBoss {
                    sketch_id: sk_head_id,
                    depth_mm: dims.k,
                    symmetric: false,
                    reverse: false,
                },
            );
            doc.bind_parameter(sk_head_id, format!("circle_radius:{c_head}"), "dk * 0.5");
            doc.bind_parameter(boss_head_id, "depth_mm", "k");

            // 2. Shank [-L, +overlap] fused cleanly into head
            let mut sk_shank = Sketch2D::new();
            let c_shank = sk_shank.add_circle(0.0, 0.0, dims.d * 0.5, false);
            let sk_shank_id = doc.push_feature(
                format!("Skizze Schaft M{metric_size}"),
                FeatureKind::Sketch {
                    plane: PlaneRef::new(BasePlane::Top, overlap),
                    plane_feature_id: None,
                    sketch: sk_shank,
                },
            );
            let boss_shank_id = doc.push_feature(
                format!("Schaft L={}", format_dim(*length_mm)),
                FeatureKind::ExtrudeBoss {
                    sketch_id: sk_shank_id,
                    depth_mm: *length_mm + overlap,
                    symmetric: false,
                    reverse: true,
                },
            );
            doc.bind_parameter(sk_shank_id, format!("circle_radius:{c_shank}"), "d * 0.5");
            doc.bind_parameter(sk_shank_id, "offset_mm", "min(k * 0.25, 0.5)");
            doc.bind_parameter(boss_shank_id, "depth_mm", "L + min(k * 0.25, 0.5)");

            // 3. Internal hex socket cut [k - t, k + 0.2]
            let mut sk_hex = Sketch2D::new();
            sk_hex.add_polygon(0.0, 0.0, dims.s / 3.0_f64.sqrt(), 6, false);
            let sk_hex_id = doc.push_feature(
                format!("Skizze Innensechskant SW{}", format_dim(dims.s)),
                FeatureKind::Sketch {
                    plane: PlaneRef::new(BasePlane::Top, dims.k + 0.2),
                    plane_feature_id: None,
                    sketch: sk_hex,
                },
            );
            let cut_hex_id = doc.push_feature(
                format!(
                    "Innensechskant SW{} x {}",
                    format_dim(dims.s),
                    format_dim(dims.t)
                ),
                FeatureKind::ExtrudeCut {
                    sketch_id: sk_hex_id,
                    depth_mm: dims.t + 0.2,
                    through_all: false,
                    symmetric: false,
                    reverse: true,
                },
            );
            doc.bind_parameter(sk_hex_id, "polygon_circumradius", "s / sqrt(3)");
            doc.bind_parameter(sk_hex_id, "offset_mm", "k + 0.2");
            doc.bind_parameter(cut_hex_id, "depth_mm", "t + 0.2");

            // 4. Authoritative external ISO metric thread along shank [-L, -L + b]
            let thread_id = doc.push_feature(
                format!("Außengewinde M{metric_size} (b={})", format_dim(thread_len)),
                FeatureKind::Thread {
                    face_id: 0,
                    face_signature: None,
                    plane: PlaneRef::new(BasePlane::Top, -*length_mm),
                    x_mm: 0.0,
                    y_mm: 0.0,
                    designation: format!("M{metric_size}"),
                    nominal_dia_mm: dims.d,
                    pitch_mm: thread_spec.pitch_mm,
                    length_mm: thread_len,
                    through_all: false,
                    is_internal: false,
                    left_hand: false,
                    modeled_3d: false,
                    add_chamfer_lead: false,
                },
            );
            doc.bind_parameter(thread_id, "nominal_dia_mm", "d");
            doc.bind_parameter(thread_id, "pitch_mm", "P");
            doc.bind_parameter(thread_id, "length_mm", "b");
            doc.bind_parameter(thread_id, "offset_mm", "-L");
        }
        ToolboxSpec::Din933HexBolt {
            metric_size,
            length_mm,
        } => {
            let dims = lookup_din933(*metric_size).ok_or_else(|| {
                CoreError::InvalidDocument(format!("Ungültige DIN 933 Größe M{metric_size}"))
            })?;
            let thread_spec = crate::threads::lookup_thread_spec(&format!("M{metric_size}"))
                .ok_or_else(|| {
                    CoreError::InvalidDocument(format!(
                        "Ungültiges ISO-Regelgewinde M{metric_size} für DIN 933"
                    ))
                })?;
            let overlap = (dims.k * 0.25).min(0.5);

            doc.set_parameter(
                "d",
                format!("{}", dims.d),
                "mm",
                "Nenndurchmesser (DIN 933)",
            );
            doc.set_parameter("L", format!("{length_mm}"), "mm", "Schaftlänge (DIN 933)");
            doc.set_parameter("s", format!("{}", dims.s), "mm", "Schlüsselweite (DIN 933)");
            doc.set_parameter("k", format!("{}", dims.k), "mm", "Kopfhöhe (DIN 933)");
            doc.set_parameter(
                "P",
                format!("{}", thread_spec.pitch_mm),
                "mm",
                "Gewindesteigung (ISO 261)",
            );

            // 1. Hex head [0, +k]
            let mut sk_head = Sketch2D::new();
            sk_head.add_polygon(0.0, 0.0, dims.s / 3.0_f64.sqrt(), 6, false);
            let sk_head_id = doc.push_feature(
                format!("Skizze Sechskantkopf SW{}", format_dim(dims.s)),
                FeatureKind::Sketch {
                    plane: PlaneRef::new(BasePlane::Top, 0.0),
                    plane_feature_id: None,
                    sketch: sk_head,
                },
            );
            let boss_head_id = doc.push_feature(
                format!("Sechskantkopf k={}", format_dim(dims.k)),
                FeatureKind::ExtrudeBoss {
                    sketch_id: sk_head_id,
                    depth_mm: dims.k,
                    symmetric: false,
                    reverse: false,
                },
            );
            doc.bind_parameter(sk_head_id, "polygon_circumradius", "s / sqrt(3)");
            doc.bind_parameter(boss_head_id, "depth_mm", "k");

            // 2. Shank [-L, +overlap]
            let mut sk_shank = Sketch2D::new();
            let c_shank = sk_shank.add_circle(0.0, 0.0, dims.d * 0.5, false);
            let sk_shank_id = doc.push_feature(
                format!("Skizze Schaft M{metric_size}"),
                FeatureKind::Sketch {
                    plane: PlaneRef::new(BasePlane::Top, overlap),
                    plane_feature_id: None,
                    sketch: sk_shank,
                },
            );
            let boss_shank_id = doc.push_feature(
                format!("Schaft L={}", format_dim(*length_mm)),
                FeatureKind::ExtrudeBoss {
                    sketch_id: sk_shank_id,
                    depth_mm: *length_mm + overlap,
                    symmetric: false,
                    reverse: true,
                },
            );
            doc.bind_parameter(sk_shank_id, format!("circle_radius:{c_shank}"), "d * 0.5");
            doc.bind_parameter(sk_shank_id, "offset_mm", "min(k * 0.25, 0.5)");
            doc.bind_parameter(boss_shank_id, "depth_mm", "L + min(k * 0.25, 0.5)");

            // 3. Authoritative full-length external ISO thread along shank [-L, 0] (DIN 933 = Gewinde bis Kopf)
            let thread_id = doc.push_feature(
                format!(
                    "Außengewinde M{metric_size} bis Kopf (L={})",
                    format_dim(*length_mm)
                ),
                FeatureKind::Thread {
                    face_id: 0,
                    face_signature: None,
                    plane: PlaneRef::new(BasePlane::Top, -*length_mm),
                    x_mm: 0.0,
                    y_mm: 0.0,
                    designation: format!("M{metric_size}"),
                    nominal_dia_mm: dims.d,
                    pitch_mm: thread_spec.pitch_mm,
                    length_mm: *length_mm,
                    through_all: false,
                    is_internal: false,
                    left_hand: false,
                    modeled_3d: false,
                    add_chamfer_lead: false,
                },
            );
            doc.bind_parameter(thread_id, "nominal_dia_mm", "d");
            doc.bind_parameter(thread_id, "pitch_mm", "P");
            doc.bind_parameter(thread_id, "length_mm", "L");
            doc.bind_parameter(thread_id, "offset_mm", "-L");
        }
        ToolboxSpec::Din934HexNut { metric_size } => {
            let dims = lookup_din934(*metric_size).ok_or_else(|| {
                CoreError::InvalidDocument(format!("Ungültige DIN 934 Größe M{metric_size}"))
            })?;
            let thread_spec = crate::threads::lookup_thread_spec(&format!("M{metric_size}"))
                .ok_or_else(|| {
                    CoreError::InvalidDocument(format!(
                        "Ungültiges ISO-Regelgewinde M{metric_size} für DIN 934"
                    ))
                })?;

            doc.set_parameter(
                "d",
                format!("{}", thread_spec.nominal_dia_mm),
                "mm",
                "Nenndurchmesser (DIN 934)",
            );
            doc.set_parameter("s", format!("{}", dims.s), "mm", "Schlüsselweite (DIN 934)");
            doc.set_parameter("m", format!("{}", dims.m), "mm", "Mutternhöhe (DIN 934)");
            doc.set_parameter(
                "d_kern",
                format!("{}", dims.core_dia),
                "mm",
                "Kernlochdurchmesser (ISO 724)",
            );
            doc.set_parameter(
                "P",
                format!("{}", thread_spec.pitch_mm),
                "mm",
                "Gewindesteigung (ISO 261)",
            );

            // 1. Hex body [0, +m]
            let mut sk_hex = Sketch2D::new();
            sk_hex.add_polygon(0.0, 0.0, dims.s / 3.0_f64.sqrt(), 6, false);
            let sk_hex_id = doc.push_feature(
                format!("Skizze Sechskant SW{}", format_dim(dims.s)),
                FeatureKind::Sketch {
                    plane: PlaneRef::new(BasePlane::Top, 0.0),
                    plane_feature_id: None,
                    sketch: sk_hex,
                },
            );
            let boss_hex_id = doc.push_feature(
                format!("Mutternkörper m={}", format_dim(dims.m)),
                FeatureKind::ExtrudeBoss {
                    sketch_id: sk_hex_id,
                    depth_mm: dims.m,
                    symmetric: false,
                    reverse: false,
                },
            );
            doc.bind_parameter(sk_hex_id, "polygon_circumradius", "s / sqrt(3)");
            doc.bind_parameter(boss_hex_id, "depth_mm", "m");

            // 2. Through core bore
            let mut sk_bore = Sketch2D::new();
            let c_bore = sk_bore.add_circle(0.0, 0.0, dims.core_dia * 0.5, false);
            let sk_bore_id = doc.push_feature(
                format!("Skizze Kernbohrung Ø{}", format_dim(dims.core_dia)),
                FeatureKind::Sketch {
                    plane: PlaneRef::new(BasePlane::Top, 0.0),
                    plane_feature_id: None,
                    sketch: sk_bore,
                },
            );
            let cut_bore_id = doc.push_feature(
                format!("Kernbohrung M{metric_size}"),
                FeatureKind::ExtrudeCut {
                    sketch_id: sk_bore_id,
                    depth_mm: dims.m + 2.0,
                    through_all: true,
                    symmetric: false,
                    reverse: false,
                },
            );
            doc.bind_parameter(
                sk_bore_id,
                format!("circle_radius:{c_bore}"),
                "d_kern * 0.5",
            );
            doc.bind_parameter(cut_bore_id, "depth_mm", "m + 2.0");

            // 3. Authoritative through internal ISO thread [0, +m]
            let thread_id = doc.push_feature(
                format!("Innengewinde M{metric_size} (durchgehend)"),
                FeatureKind::Thread {
                    face_id: 0,
                    face_signature: None,
                    plane: PlaneRef::new(BasePlane::Top, 0.0),
                    x_mm: 0.0,
                    y_mm: 0.0,
                    designation: format!("M{metric_size}"),
                    nominal_dia_mm: thread_spec.nominal_dia_mm,
                    pitch_mm: thread_spec.pitch_mm,
                    length_mm: dims.m,
                    through_all: true,
                    is_internal: true,
                    left_hand: false,
                    modeled_3d: false,
                    add_chamfer_lead: false,
                },
            );
            doc.bind_parameter(thread_id, "nominal_dia_mm", "d");
            doc.bind_parameter(thread_id, "pitch_mm", "P");
            doc.bind_parameter(thread_id, "length_mm", "m");
        }
        ToolboxSpec::Din125Washer { metric_size } => {
            let dims = lookup_din125(*metric_size).ok_or_else(|| {
                CoreError::InvalidDocument(format!("Ungültige DIN 125 Größe M{metric_size}"))
            })?;

            doc.set_parameter(
                "d1",
                format!("{}", dims.d1),
                "mm",
                "Innendurchmesser (DIN 125)",
            );
            doc.set_parameter(
                "d2",
                format!("{}", dims.d2),
                "mm",
                "Außendurchmesser (DIN 125)",
            );
            doc.set_parameter("h", format!("{}", dims.h), "mm", "Scheibendicke (DIN 125)");

            // 1. Outer disc [0, +h]
            let mut sk_outer = Sketch2D::new();
            let c_outer = sk_outer.add_circle(0.0, 0.0, dims.d2 * 0.5, false);
            let sk_outer_id = doc.push_feature(
                format!("Skizze Außendurchmesser Ø{}", format_dim(dims.d2)),
                FeatureKind::Sketch {
                    plane: PlaneRef::new(BasePlane::Top, 0.0),
                    plane_feature_id: None,
                    sketch: sk_outer,
                },
            );
            let boss_outer_id = doc.push_feature(
                format!("Scheibe h={}", format_dim(dims.h)),
                FeatureKind::ExtrudeBoss {
                    sketch_id: sk_outer_id,
                    depth_mm: dims.h,
                    symmetric: false,
                    reverse: false,
                },
            );
            doc.bind_parameter(sk_outer_id, format!("circle_radius:{c_outer}"), "d2 * 0.5");
            doc.bind_parameter(boss_outer_id, "depth_mm", "h");

            // 2. Inner bore through-cut
            let mut sk_inner = Sketch2D::new();
            let c_inner = sk_inner.add_circle(0.0, 0.0, dims.d1 * 0.5, false);
            let sk_inner_id = doc.push_feature(
                format!("Skizze Bohrung Ø{}", format_dim(dims.d1)),
                FeatureKind::Sketch {
                    plane: PlaneRef::new(BasePlane::Top, 0.0),
                    plane_feature_id: None,
                    sketch: sk_inner,
                },
            );
            let cut_inner_id = doc.push_feature(
                format!("Durchgangsbohrung Ø{}", format_dim(dims.d1)),
                FeatureKind::ExtrudeCut {
                    sketch_id: sk_inner_id,
                    depth_mm: dims.h + 2.0,
                    through_all: true,
                    symmetric: false,
                    reverse: false,
                },
            );
            doc.bind_parameter(sk_inner_id, format!("circle_radius:{c_inner}"), "d1 * 0.5");
            doc.bind_parameter(cut_inner_id, "depth_mm", "h + 2.0");
        }
        ToolboxSpec::Din7DowelPin {
            diameter_mm,
            length_mm,
        } => {
            let r = diameter_mm * 0.5;
            let c = dowel_pin_chamfer_mm(*diameter_mm, *length_mm);

            doc.set_parameter(
                "d",
                format!("{diameter_mm}"),
                "mm",
                "Stiftdurchmesser (DIN 7)",
            );
            doc.set_parameter("L", format!("{length_mm}"), "mm", "Stiftlänge (DIN 7)");
            doc.set_parameter(
                "c",
                "min(min(max(0.15, min(2.5, 0.12 * d)), 0.25 * L), 0.30 * d)",
                "mm",
                "Endfase 45° (DIN 7)",
            );

            let profile = [
                [0.0, 0.0],
                [r - c, 0.0],
                [r, c],
                [r, *length_mm - c],
                [r - c, *length_mm],
                [0.0, *length_mm],
            ];
            let mut sk_pin = Sketch2D::new();
            let pids = add_closed_polyline_to_sketch(&mut sk_pin, &profile);
            let sk_pin_id = doc.push_feature(
                format!(
                    "Skizze Stiftkontur Ø{}x{}",
                    format_dim(*diameter_mm),
                    format_dim(*length_mm)
                ),
                FeatureKind::Sketch {
                    plane: PlaneRef::new(BasePlane::Front, 0.0),
                    plane_feature_id: None,
                    sketch: sk_pin,
                },
            );
            doc.bind_parameter(sk_pin_id, format!("point_x:{}", pids[1]), "d * 0.5 - c");
            doc.bind_parameter(sk_pin_id, format!("point_x:{}", pids[2]), "d * 0.5");
            doc.bind_parameter(sk_pin_id, format!("point_y:{}", pids[2]), "c");
            doc.bind_parameter(sk_pin_id, format!("point_x:{}", pids[3]), "d * 0.5");
            doc.bind_parameter(sk_pin_id, format!("point_y:{}", pids[3]), "L - c");
            doc.bind_parameter(sk_pin_id, format!("point_x:{}", pids[4]), "d * 0.5 - c");
            doc.bind_parameter(sk_pin_id, format!("point_y:{}", pids[4]), "L");
            doc.bind_parameter(sk_pin_id, format!("point_y:{}", pids[5]), "L");
            doc.push_feature(
                "Zylinderstift mit Endfasen (360°)",
                FeatureKind::RevolveBoss {
                    sketch_id: sk_pin_id,
                    angle_deg: 360.0,
                },
            );
        }
        ToolboxSpec::Din625BallBearing { code } => {
            let dims = lookup_din625(code).ok_or_else(|| {
                CoreError::InvalidDocument(format!("Ungültiger DIN 625 Lager-Code '{code}'"))
            })?;
            let (r_in, r_1, r_2, r_out, recess) = bearing_profile_params(dims);
            let b = dims.width_b;

            doc.set_parameter(
                "d",
                format!("{}", dims.d),
                "mm",
                "Bohrungsdurchmesser (DIN 625)",
            );
            doc.set_parameter(
                "D",
                format!("{}", dims.outer_d),
                "mm",
                "Außendurchmesser (DIN 625)",
            );
            doc.set_parameter("B", format!("{b}"), "mm", "Lagerbreite (DIN 625)");

            let profile = [
                [r_in, 0.0],
                [r_1, 0.0],
                [r_1, recess],
                [r_2, recess],
                [r_2, 0.0],
                [r_out, 0.0],
                [r_out, b],
                [r_2, b],
                [r_2, b - recess],
                [r_1, b - recess],
                [r_1, b],
                [r_in, b],
            ];
            let mut sk_brg = Sketch2D::new();
            let pids = add_closed_polyline_to_sketch(&mut sk_brg, &profile);
            let sk_brg_id = doc.push_feature(
                format!(
                    "Skizze Lagerquerschnitt {} ({}x{}x{})",
                    dims.code,
                    format_dim(dims.d),
                    format_dim(dims.outer_d),
                    format_dim(dims.width_b)
                ),
                FeatureKind::Sketch {
                    plane: PlaneRef::new(BasePlane::Front, 0.0),
                    plane_feature_id: None,
                    sketch: sk_brg,
                },
            );
            let r_in_expr = "d * 0.5";
            let r_out_expr = "D * 0.5";
            let r_1_expr = "d * 0.5 + 0.14 * (D - d)";
            let r_2_expr = "D * 0.5 - 0.14 * (D - d)";
            let rec_expr = "min(max(0.5, min(2.5, 0.18 * B)), 0.35 * B)";
            let b_minus_rec_expr = "B - min(max(0.5, min(2.5, 0.18 * B)), 0.35 * B)";
            for (idx, x_expr) in [
                (0, r_in_expr),
                (1, r_1_expr),
                (2, r_1_expr),
                (3, r_2_expr),
                (4, r_2_expr),
                (5, r_out_expr),
                (6, r_out_expr),
                (7, r_2_expr),
                (8, r_2_expr),
                (9, r_1_expr),
                (10, r_1_expr),
                (11, r_in_expr),
            ] {
                doc.bind_parameter(sk_brg_id, format!("point_x:{}", pids[idx]), x_expr);
            }
            for (idx, y_expr) in [
                (2, rec_expr),
                (3, rec_expr),
                (6, "B"),
                (7, "B"),
                (8, b_minus_rec_expr),
                (9, b_minus_rec_expr),
                (10, "B"),
                (11, "B"),
            ] {
                doc.bind_parameter(sk_brg_id, format!("point_y:{}", pids[idx]), y_expr);
            }
            doc.push_feature(
                format!("Rillenkugellager DIN 625 {}", dims.code),
                FeatureKind::RevolveBoss {
                    sketch_id: sk_brg_id,
                    angle_deg: 360.0,
                },
            );
        }
    }

    Ok(doc)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn assert_toolbox_family_valid(spec: &ToolboxSpec) {
        let expected_vol = spec.analytical_volume_mm3().expect("analytical volume");
        assert!(
            expected_vol > 0.0 && expected_vol.is_finite(),
            "analytical volume must be finite positive for {:?}",
            spec
        );

        // 1. Direct B-Rep generator
        let solid = generate_toolbox_solid(spec).expect("generate_toolbox_solid");
        let audit = solid.validate_geometry_report();
        assert!(
            audit.is_valid && audit.solid_count >= 1 && audit.open_shell_count == 0,
            "direct solid for {:?} must be watertight valid B-Rep, audit={:?}",
            spec,
            audit
        );
        let mp = solid.mass_properties();
        let rel_err = (mp.volume_mm3 - expected_vol).abs() / expected_vol;
        assert!(
            rel_err < 1e-3,
            "direct solid volume mismatch for {:?}: got {:.4} mm³, expected {:.4} mm³ (rel_err={:.6})",
            spec,
            mp.volume_mm3,
            expected_vol,
            rel_err
        );

        // 2. Parametric editable PartDocument rebuild
        let part_doc =
            generate_toolbox_part_document(spec).expect("generate_toolbox_part_document");
        assert_eq!(part_doc.name, spec.display_name());
        assert!(!part_doc.features.is_empty());
        let out = part_doc.rebuild(0.25);
        assert!(
            !out.has_errors(),
            "PartDocument rebuild for {:?} had errors: {:?}",
            spec,
            out.diagnostics
        );
        let doc_solid = out
            .solid
            .as_ref()
            .expect("PartDocument rebuild must produce solid");
        let doc_audit = doc_solid.validate_geometry_report();
        assert!(
            doc_audit.is_valid && doc_audit.solid_count >= 1 && doc_audit.open_shell_count == 0,
            "PartDocument solid for {:?} must be watertight valid B-Rep, audit={:?}",
            spec,
            doc_audit
        );
        let doc_rel_err = (out.mass_props.volume_mm3 - expected_vol).abs() / expected_vol;
        assert!(
            doc_rel_err < 1e-3,
            "PartDocument volume mismatch for {:?}: got {:.4} mm³, expected {:.4} mm³ (rel_err={:.6})",
            spec,
            out.mass_props.volume_mm3,
            expected_vol,
            doc_rel_err
        );

        // 3. Authoritative ISO threads on metric fasteners (DIN 912, DIN 933, DIN 934)
        match spec {
            ToolboxSpec::Din912SocketScrew {
                metric_size,
                length_mm,
            } => {
                let dims = lookup_din912(*metric_size).expect("din912 dims");
                let iso = crate::threads::lookup_thread_spec(&format!("M{metric_size}"))
                    .expect("iso thread");
                let expected_b = din912_thread_length_mm(dims.d, *length_mm);
                let auth = out.authoritative_threads();
                assert_eq!(
                    auth.len(),
                    1,
                    "DIN 912 M{metric_size}x{length_mm} must have 1 authoritative thread"
                );
                let th = auth[0];
                assert_eq!(th.designation, format!("M{metric_size}"));
                assert!(th.is_authoritative && !th.is_internal);
                assert!((th.pitch_mm - iso.pitch_mm).abs() < 1e-6);
                assert!((th.length_mm - expected_b).abs() < 1e-6);
            }
            ToolboxSpec::Din933HexBolt {
                metric_size,
                length_mm,
            } => {
                let iso = crate::threads::lookup_thread_spec(&format!("M{metric_size}"))
                    .expect("iso thread");
                let auth = out.authoritative_threads();
                assert_eq!(
                    auth.len(),
                    1,
                    "DIN 933 M{metric_size}x{length_mm} must have 1 authoritative thread"
                );
                let th = auth[0];
                assert_eq!(th.designation, format!("M{metric_size}"));
                assert!(th.is_authoritative && !th.is_internal);
                assert!((th.pitch_mm - iso.pitch_mm).abs() < 1e-6);
                assert!((th.length_mm - *length_mm).abs() < 1e-6);
            }
            ToolboxSpec::Din934HexNut { metric_size } => {
                let dims = lookup_din934(*metric_size).expect("din934 dims");
                let iso = crate::threads::lookup_thread_spec(&format!("M{metric_size}"))
                    .expect("iso thread");
                let auth = out.authoritative_threads();
                assert_eq!(
                    auth.len(),
                    1,
                    "DIN 934 M{metric_size} must have 1 authoritative thread"
                );
                let th = auth[0];
                assert_eq!(th.designation, format!("M{metric_size}"));
                assert!(th.is_authoritative && th.is_internal);
                assert!((th.pitch_mm - iso.pitch_mm).abs() < 1e-6);
                assert!((th.length_mm - dims.m).abs() < 1e-3);
            }
            _ => {}
        }
    }

    #[test]
    fn all_six_din_standard_part_families_build_watertight_with_exact_volumes() {
        let specs = vec![
            ToolboxSpec::Din912SocketScrew {
                metric_size: 8,
                length_mm: 30.0,
            },
            ToolboxSpec::Din933HexBolt {
                metric_size: 10,
                length_mm: 40.0,
            },
            ToolboxSpec::Din934HexNut { metric_size: 10 },
            ToolboxSpec::Din125Washer { metric_size: 12 },
            ToolboxSpec::Din7DowelPin {
                diameter_mm: 8.0,
                length_mm: 32.0,
            },
            ToolboxSpec::Din625BallBearing {
                code: "6204".to_string(),
            },
        ];

        for spec in &specs {
            assert_toolbox_family_valid(spec);
        }
    }

    #[test]
    fn din912_and_din625_full_catalog_sizes_build_cleanly() {
        // Verify extremes & representative sizes across DIN 912 (M3, M6, M16, M24)
        for &(m, len) in &[(3, 10.0), (6, 20.0), (16, 50.0), (24, 80.0)] {
            assert_toolbox_family_valid(&ToolboxSpec::Din912SocketScrew {
                metric_size: m,
                length_mm: len,
            });
        }
        // Verify DIN 625 catalog bearings (all 12 codes)
        for &code in &BEARING_CODES {
            let spec = ToolboxSpec::Din625BallBearing {
                code: code.to_string(),
            };
            let expected_vol = spec.analytical_volume_mm3().expect("analytical volume");
            let solid = generate_toolbox_solid(&spec).expect("bearing solid");
            let audit = solid.validate_geometry_report();
            assert!(
                audit.is_valid && audit.solid_count >= 1 && audit.open_shell_count == 0,
                "DIN 625 {code} must be watertight valid B-Rep"
            );
            let mp = solid.mass_properties();
            let rel_err = (mp.volume_mm3 - expected_vol).abs() / expected_vol;
            assert!(
                rel_err < 1e-3,
                "DIN 625 {code} volume mismatch: got {}, expected {}",
                mp.volume_mm3,
                expected_vol
            );
        }
        // Verify all 10 metric sizes across DIN 912, 933, 934, 125
        for &m in &METRIC_SIZES {
            let len = (m as f64) * 3.0;
            for spec in [
                ToolboxSpec::Din912SocketScrew {
                    metric_size: m,
                    length_mm: len,
                },
                ToolboxSpec::Din933HexBolt {
                    metric_size: m,
                    length_mm: len,
                },
                ToolboxSpec::Din934HexNut { metric_size: m },
                ToolboxSpec::Din125Washer { metric_size: m },
            ] {
                let expected_vol = spec.analytical_volume_mm3().expect("analytical volume");
                let solid = generate_toolbox_solid(&spec).expect("metric solid");
                let mp = solid.mass_properties();
                let rel_err = (mp.volume_mm3 - expected_vol).abs() / expected_vol;
                assert!(
                    rel_err < 1e-3,
                    "{:?} volume mismatch: got {}, expected {}",
                    spec,
                    mp.volume_mm3,
                    expected_vol
                );
            }
        }
        // Verify catalog listing returns all 6 families
        let catalog = list_toolbox_catalog();
        assert_eq!(catalog.len(), 6);
        for entry in &catalog {
            assert!(!entry.id.is_empty());
            assert!(!entry.standard.is_empty());
            assert!(!entry.available_sizes.is_empty());
            entry.default_spec.validate().expect("default spec valid");
        }
    }

    #[test]
    fn toolbox_validation_rejects_invalid_dimensions_and_codes() {
        assert!(generate_toolbox_solid(&ToolboxSpec::Din912SocketScrew {
            metric_size: 7,
            length_mm: 20.0,
        })
        .is_err());
        assert!(generate_toolbox_solid(&ToolboxSpec::Din912SocketScrew {
            metric_size: 8,
            length_mm: f64::NAN,
        })
        .is_err());
        assert!(generate_toolbox_solid(&ToolboxSpec::Din933HexBolt {
            metric_size: 8,
            length_mm: -10.0,
        })
        .is_err());
        assert!(generate_toolbox_solid(&ToolboxSpec::Din934HexNut { metric_size: 14 }).is_err());
        assert!(generate_toolbox_solid(&ToolboxSpec::Din125Washer { metric_size: 0 }).is_err());
        assert!(generate_toolbox_solid(&ToolboxSpec::Din7DowelPin {
            diameter_mm: 0.0,
            length_mm: 20.0,
        })
        .is_err());
        assert!(generate_toolbox_solid(&ToolboxSpec::Din7DowelPin {
            diameter_mm: 6.0,
            length_mm: f64::INFINITY,
        })
        .is_err());
        assert!(generate_toolbox_solid(&ToolboxSpec::Din625BallBearing {
            code: "9999".to_string(),
        })
        .is_err());
    }
}
