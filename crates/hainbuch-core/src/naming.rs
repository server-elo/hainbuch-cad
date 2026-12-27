//! Geometric signature fallback for edge and face topological resolution
//! (used as secondary fallback behind OCCT `BRepTools_History` TNP in [`crate::tnp`]).
//!
//! ## Coordinate Precision & Backwards Compatibility
//! - Newly captured [`FaceSignature`] and [`EdgeSignature`] values store exact `f64` world-space
//!   coordinates (`centroid_world_f64` / `midpoint_world_f64` and `bbox_min_world_f64` /
//!   `bbox_max_world_f64`) alongside the legacy `f32` fields (`centroid` / `midpoint` / `bbox_*`)
//!   for older readers.
//! - Unit-magnitude direction vectors (`normal`, `tangent`, `adjacent_normals`) remain `[f32; 3]`
//!   because unit vectors have `~1.2e-7` ULP regardless of world translation (completely invariant
//!   to `250 m / 750 m` offsets), while all dot products and norms are evaluated in `f64`.
//! - Legacy `.hcad` / `.hcproj` JSON files lacking `*_world_f64` deserialize cleanly with
//!   [`SignaturePrecision::LegacyF32Quantized`] provenance — exact `f64` coordinates are NEVER
//!   retroactively fabricated from quantized `f32` values. Instead, resolution accounts for the
//!   exact IEEE-754 `f32` quantization uncertainty radius at that world coordinate: unique legacy
//!   references still resolve cleanly, while competing candidates inside the quantization band
//!   fail closed as [`Resolution::ambiguous`].

use hainbuch_kernel::{CurveKind, EdgeInfo, FaceInfo, RenderMesh, SurfaceKind};
use serde::{Deserialize, Serialize};

/// Geometric coordinate precision provenance of a stored [`FaceSignature`] or [`EdgeSignature`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum SignaturePrecision {
    /// Signature carries exact, finite `f64` world-space centroid/midpoint coordinates.
    ExactF64,
    /// Legacy signature carrying only `f32`-quantized world coordinates (no `*_world_f64`).
    /// Resolution enforces IEEE-754 `f32` ULP uncertainty bounds and fails closed on ambiguity.
    LegacyF32Quantized,
}

#[inline]
fn is_finite_v3(v: [f64; 3]) -> bool {
    v[0].is_finite() && v[1].is_finite() && v[2].is_finite()
}

#[inline]
fn f32_to_f64_v3(v: [f32; 3]) -> [f64; 3] {
    [f64::from(v[0]), f64::from(v[1]), f64::from(v[2])]
}

/// Single `serde_json` serialize -> `Value` parse round-trip matching `PartDocument::save_to_file`
/// and `PartDocument::load_from_file`.
fn json_value_roundtrip_f64(v: f64) -> Option<f64> {
    if !v.is_finite() {
        return None;
    }
    let norm = if v == 0.0 { 0.0 } else { v };
    let text = serde_json::to_string(&norm).ok()?;
    let val: serde_json::Value = serde_json::from_str(&text).ok()?;
    let parsed = val.as_f64()?;
    if parsed.is_finite() {
        Some(if parsed == 0.0 { 0.0 } else { parsed })
    } else {
        None
    }
}

/// Canonicalizes a finite `f64` to an exact fixed point of `serde_json` (`Value` parse) with
/// `-0.0` normalized to `+0.0`, guaranteeing bit-identical `.hcad` / `.hcproj` `ContentHash`
/// round-trips even when `serde_json` is compiled without `float_roundtrip`.
///
/// - If `v` is already a fixed point (`roundtrip(v).to_bits() == v.to_bits()`), returns `v`
///   unchanged (`0` ULP drift).
/// - Otherwise steps to the nearest `serde_json` fixed point (typically `1` ULP, `~1e-10 mm` at
///   `750 m`). If a rare 2-cycle occurs under approximate decimal parsing, falls back to shorter
///   decimal precision (14, then 10 significant digits) where `serde_json` parsing is exact.
fn canonicalize_json_f64(v: f64) -> f64 {
    if !v.is_finite() {
        return v;
    }
    let mut cur = if v == 0.0 { 0.0 } else { v };
    for _ in 0..4 {
        let Some(next) = json_value_roundtrip_f64(cur) else {
            return cur;
        };
        if next.to_bits() == cur.to_bits() {
            return cur;
        }
        cur = next;
    }
    for formatted in [format!("{cur:.13e}"), format!("{cur:.9e}")] {
        if let Ok(val) = serde_json::from_str::<serde_json::Value>(&formatted) {
            if let Some(p) = val.as_f64().filter(|x| x.is_finite()) {
                let p = if p == 0.0 { 0.0 } else { p };
                if let Some(rt) = json_value_roundtrip_f64(p) {
                    if rt.to_bits() == p.to_bits() {
                        return p;
                    }
                    if let Some(rt2) = json_value_roundtrip_f64(rt) {
                        if rt2.to_bits() == rt.to_bits() {
                            return rt;
                        }
                    }
                }
            }
        }
    }
    cur
}

#[inline]
fn canonicalize_json_v3(v: [f64; 3]) -> [f64; 3] {
    [
        canonicalize_json_f64(v[0]),
        canonicalize_json_f64(v[1]),
        canonicalize_json_f64(v[2]),
    ]
}

/// Returns `true` iff `p64` is finite and agrees with its companion `f32` field `p32` within
/// IEEE-754 `f32` quantization tolerance (`<= max(ulp_f32(p64[k]), 1e-6)`).
///
/// Guards against callers mutating only the legacy public `f32` field (`sig.centroid = ...` /
/// `sig.midpoint = ...`): a stale `*_world_f64` shadow copy MUST NEVER override a mutated `f32`
/// coordinate.
#[inline]
fn f64_consistent_with_f32_v3(p64: [f64; 3], p32: [f32; 3]) -> bool {
    if !is_finite_v3(p64) {
        return false;
    }
    for k in 0..3 {
        if !p32[k].is_finite() {
            return false;
        }
        let tol = ulp_f32_mm(p64[k]).max(1e-6);
        if (p64[k] - f64::from(p32[k])).abs() > tol {
            return false;
        }
    }
    true
}

/// Returns the IEEE-754 single-precision (`f32`) Unit in the Last Place (ULP) in mm at
/// coordinate `coord_mm`.
///
/// Examples:
/// - `250_000.0 mm` (`250 m`): `0.015625 mm` (`15.625 µm`)
/// - `750_000.0 mm` (`750 m`): `0.0625 mm` (`62.5 µm`)
pub fn ulp_f32_mm(coord_mm: f64) -> f64 {
    if !coord_mm.is_finite() {
        return f64::INFINITY;
    }
    let a = coord_mm.abs() as f32;
    if !a.is_finite() {
        return f64::INFINITY;
    }
    if a == 0.0 {
        return 0.0;
    }
    let bits = a.to_bits();
    if bits == f32::MAX.to_bits() {
        f64::from(a) - f64::from(f32::from_bits(bits - 1))
    } else {
        f64::from(f32::from_bits(bits + 1)) - f64::from(a)
    }
}

/// Worst-case Euclidean 3D rounding radius (mm) introduced by quantizing `point_mm` to `f32`:
/// `sqrt(sum_k (0.5 * ulp_f32(point_mm[k]))^2)`.
pub fn point_quantization_radius_f32_mm(point_mm: [f64; 3]) -> f64 {
    if !is_finite_v3(point_mm) {
        return f64::INFINITY;
    }
    let hx = 0.5 * ulp_f32_mm(point_mm[0]);
    let hy = 0.5 * ulp_f32_mm(point_mm[1]);
    let hz = 0.5 * ulp_f32_mm(point_mm[2]);
    (hx * hx + hy * hy + hz * hz).sqrt()
}

/// Worst-case L1 rounding bound (mm) for a 3D point quantized to `f32`:
/// `sum_k (0.5 * ulp_f32(point_mm[k]))`.
fn point_quantization_l1_f32_mm(point_mm: [f64; 3]) -> f64 {
    if !is_finite_v3(point_mm) {
        return f64::INFINITY;
    }
    0.5 * (ulp_f32_mm(point_mm[0]) + ulp_f32_mm(point_mm[1]) + ulp_f32_mm(point_mm[2]))
}

/// Persistent geometric/topological signature for an edge so targeted Fillets & Chamfers
/// survive upstream parametric sketch/depth edits even when OCCT renumbers raw edge indices.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct EdgeSignature {
    pub midpoint: [f32; 3],
    pub length_mm: f64,
    pub is_circular: bool,
    pub radius_mm: f64,
    #[serde(default)]
    pub curve_type: Option<CurveKind>,
    /// Unit-magnitude curve tangent direction (translation-invariant; `f32` ULP `~1.2e-7`;
    /// dot products and norms are evaluated in `f64`).
    #[serde(default)]
    pub tangent: Option<[f32; 3]>,
    #[serde(default)]
    pub bbox_min: Option<[f32; 3]>,
    #[serde(default)]
    pub bbox_max: Option<[f32; 3]>,
    /// Unit-magnitude adjacent face outward normals (translation-invariant; evaluated in `f64`).
    #[serde(default)]
    pub adjacent_normals: Vec<[f32; 3]>,
    #[serde(default)]
    pub adjacent_surface_types: Vec<SurfaceKind>,
    /// Exact `f64` world-space edge midpoint (mm), immune to `f32` quantization at `250/750 m`.
    /// `None` for legacy `.hcad`/`.hcproj` JSON files lacking `f64` coordinates.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub midpoint_world_f64: Option<[f64; 3]>,
    /// Exact `f64` world-space edge bounding box minimum (mm).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub bbox_min_world_f64: Option<[f64; 3]>,
    /// Exact `f64` world-space edge bounding box maximum (mm).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub bbox_max_world_f64: Option<[f64; 3]>,
}

impl EdgeSignature {
    /// Returns `true` when this signature carries exact, finite `f64` world midpoint geometry
    /// consistent with its companion `f32` `midpoint`.
    pub fn has_exact_f64_geometry(&self) -> bool {
        self.midpoint_f64().is_some()
    }

    /// Reports whether this signature has exact `f64` world coordinates or legacy `f32` provenance.
    pub fn precision_provenance(&self) -> SignaturePrecision {
        if self.has_exact_f64_geometry() {
            SignaturePrecision::ExactF64
        } else {
            SignaturePrecision::LegacyF32Quantized
        }
    }

    /// Returns the exact `f64` world-space midpoint when present, finite, and consistent with
    /// `self.midpoint`, or `None` for legacy `f32`-only signatures (never fabricates fake `f64`
    /// precision and never returns a stale shadow copy if `self.midpoint` was mutated).
    pub fn midpoint_f64(&self) -> Option<[f64; 3]> {
        self.midpoint_world_f64
            .filter(|m| f64_consistent_with_f32_v3(*m, self.midpoint))
    }

    /// Returns exact `f64` world-space midpoint when present, falling back to promoted legacy `f32`.
    pub fn midpoint_world_f64(&self) -> [f64; 3] {
        self.midpoint_f64()
            .unwrap_or_else(|| f32_to_f64_v3(self.midpoint))
    }

    /// Returns exact `f64` world-space bbox minimum when present, finite, and consistent with `bbox_min`.
    pub fn bbox_min_f64(&self) -> Option<[f64; 3]> {
        self.bbox_min_world_f64.filter(|b| match self.bbox_min {
            Some(b32) => f64_consistent_with_f32_v3(*b, b32),
            None => is_finite_v3(*b),
        })
    }

    /// Returns exact `f64` world-space bbox maximum when present, finite, and consistent with `bbox_max`.
    pub fn bbox_max_f64(&self) -> Option<[f64; 3]> {
        self.bbox_max_world_f64.filter(|b| match self.bbox_max {
            Some(b32) => f64_consistent_with_f32_v3(*b, b32),
            None => is_finite_v3(*b),
        })
    }

    /// Returns exact `f64` bbox minimum when present, falling back to promoted legacy `f32`.
    pub fn bbox_min_world_f64(&self) -> Option<[f64; 3]> {
        self.bbox_min_f64()
            .or_else(|| self.bbox_min.map(f32_to_f64_v3))
    }

    /// Returns exact `f64` bbox maximum when present, falling back to promoted legacy `f32`.
    pub fn bbox_max_world_f64(&self) -> Option<[f64; 3]> {
        self.bbox_max_f64()
            .or_else(|| self.bbox_max.map(f32_to_f64_v3))
    }

    /// Verifies that a live B-Rep `EdgeInfo` still matches this stored geometric signature
    /// within tight precision bounds (curve kind, tangent alignment `< 5.7°` in `f64`, midpoint
    /// drift `<= clamp(0.1% * L_char, 0.001..=0.25) mm` in `f64`, relative length `<= 5%`, and
    /// circular radius `<= max(0.05 mm, 0.5% * R)`).
    ///
    /// For [`SignaturePrecision::LegacyF32Quantized`] signatures (or legacy meshes lacking
    /// `EdgeInfo::midpoint_f64`), the worst-case `f32` quantization uncertainty radius is added
    /// to the distance check so legacy signatures never falsely certify a sub-ULP match.
    pub fn matches_live_edge(&self, e: &EdgeInfo, char_length_mm: f64) -> bool {
        if self.curve_type.is_none()
            && self.tangent.is_none()
            && !self.is_circular
            && self.length_mm <= 0.0
        {
            return false;
        }
        if let Some(ct) = self.curve_type {
            if ct != e.curve_type {
                return false;
            }
        } else if self.is_circular != e.is_circular {
            return false;
        }
        if let Some(st) = self.tangent {
            let n1 = vec3_norm_f32(st);
            let n2 = vec3_norm_f32(e.tangent);
            if n1 > 1e-6 && n2 > 1e-6 {
                let abs_dot = (vec3_dot_f32(st, e.tangent) / (n1 * n2)).abs();
                if !abs_dot.is_finite() || abs_dot < 0.995 {
                    return false;
                }
            }
        }
        let midpoint_tol = (char_length_mm.max(1.0) * 1e-3).clamp(1e-3, 0.25);
        let sig_mid = self.midpoint_world_f64();
        let live_mid = e.midpoint_world_f64();
        let dist = vec3_dist_f64(sig_mid, live_mid);
        let quant_rad = (if self.has_exact_f64_geometry() {
            0.0
        } else {
            point_quantization_radius_f32_mm(sig_mid)
        }) + (if e.has_exact_midpoint_f64() {
            0.0
        } else {
            point_quantization_radius_f32_mm(live_mid)
        });
        let worst_dist = dist + quant_rad;
        if !worst_dist.is_finite() || worst_dist > midpoint_tol {
            return false;
        }
        if self.length_mm.is_finite() && self.length_mm > 0.0 && e.length_mm.is_finite() {
            let denom = self.length_mm.abs().max(e.length_mm.abs()).max(1e-6);
            if (self.length_mm - e.length_mm).abs() / denom > 0.05 {
                return false;
            }
        }
        if self.is_circular && self.radius_mm.is_finite() && self.radius_mm > 0.0 {
            let r_tol = (self.radius_mm * 0.005).max(0.05);
            if !e.radius_mm.is_finite() || (self.radius_mm - e.radius_mm).abs() > r_tol {
                return false;
            }
        }
        true
    }
}

impl From<&EdgeInfo> for EdgeSignature {
    fn from(e: &EdgeInfo) -> Self {
        let exact_midpoint = e
            .has_exact_midpoint_f64()
            .then(|| canonicalize_json_v3(e.midpoint_world_f64()));
        let exact_bmin = e
            .bbox_min_f64
            .filter(|b| is_finite_v3(*b))
            .map(canonicalize_json_v3);
        let exact_bmax = e
            .bbox_max_f64
            .filter(|b| is_finite_v3(*b))
            .map(canonicalize_json_v3);
        Self {
            midpoint: e.midpoint,
            length_mm: canonicalize_json_f64(e.length_mm),
            is_circular: e.is_circular,
            radius_mm: canonicalize_json_f64(e.radius_mm),
            curve_type: Some(e.curve_type),
            tangent: Some(e.tangent),
            bbox_min: Some(e.bbox_min),
            bbox_max: Some(e.bbox_max),
            adjacent_normals: e.adjacent_normals.clone(),
            adjacent_surface_types: e.adjacent_surface_types.clone(),
            midpoint_world_f64: exact_midpoint,
            bbox_min_world_f64: exact_bmin,
            bbox_max_world_f64: exact_bmax,
        }
    }
}

/// Persistent geometric/topological signature for a face so targeted Shell openings
/// survive upstream edits.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct FaceSignature {
    pub centroid: [f32; 3],
    /// Unit-magnitude outward surface normal (translation-invariant; `f32` ULP `~1.2e-7`;
    /// dot products and norms are evaluated in `f64`).
    pub normal: [f32; 3],
    pub is_planar: bool,
    pub is_cylindrical: bool,
    pub radius_mm: f64,
    #[serde(default)]
    pub surface_type: Option<SurfaceKind>,
    #[serde(default)]
    pub bbox_min: Option<[f32; 3]>,
    #[serde(default)]
    pub bbox_max: Option<[f32; 3]>,
    #[serde(default)]
    pub area_mm2: Option<f64>,
    #[serde(default)]
    pub is_internal: Option<bool>,
    #[serde(default)]
    pub adjacency_hash: u64,
    /// Exact `f64` world-space face centroid (mm), immune to `f32` quantization at `250/750 m`.
    /// `None` for legacy `.hcad`/`.hcproj` JSON files lacking `f64` coordinates.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub centroid_world_f64: Option<[f64; 3]>,
    /// Exact `f64` world-space face bounding box minimum (mm).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub bbox_min_world_f64: Option<[f64; 3]>,
    /// Exact `f64` world-space face bounding box maximum (mm).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub bbox_max_world_f64: Option<[f64; 3]>,
}

impl FaceSignature {
    /// Returns `true` when this signature carries exact, finite `f64` world centroid geometry
    /// consistent with its companion `f32` `centroid`.
    pub fn has_exact_f64_geometry(&self) -> bool {
        self.centroid_f64().is_some()
    }

    /// Reports whether this signature has exact `f64` world coordinates or legacy `f32` provenance.
    pub fn precision_provenance(&self) -> SignaturePrecision {
        if self.has_exact_f64_geometry() {
            SignaturePrecision::ExactF64
        } else {
            SignaturePrecision::LegacyF32Quantized
        }
    }

    /// Returns the exact `f64` world-space centroid when present, finite, and consistent with
    /// `self.centroid`, or `None` for legacy `f32`-only signatures (never fabricates fake `f64`
    /// precision and never returns a stale shadow copy if `self.centroid` was mutated).
    pub fn centroid_f64(&self) -> Option<[f64; 3]> {
        self.centroid_world_f64
            .filter(|c| f64_consistent_with_f32_v3(*c, self.centroid))
    }

    /// Returns exact `f64` world-space centroid when present, falling back to promoted legacy `f32`.
    pub fn centroid_world_f64(&self) -> [f64; 3] {
        self.centroid_f64()
            .unwrap_or_else(|| f32_to_f64_v3(self.centroid))
    }

    /// Returns exact `f64` world-space bbox minimum when present, finite, and consistent with `bbox_min`.
    pub fn bbox_min_f64(&self) -> Option<[f64; 3]> {
        self.bbox_min_world_f64.filter(|b| match self.bbox_min {
            Some(b32) => f64_consistent_with_f32_v3(*b, b32),
            None => is_finite_v3(*b),
        })
    }

    /// Returns exact `f64` world-space bbox maximum when present, finite, and consistent with `bbox_max`.
    pub fn bbox_max_f64(&self) -> Option<[f64; 3]> {
        self.bbox_max_world_f64.filter(|b| match self.bbox_max {
            Some(b32) => f64_consistent_with_f32_v3(*b, b32),
            None => is_finite_v3(*b),
        })
    }

    /// Returns exact `f64` bbox minimum when present, falling back to promoted legacy `f32`.
    pub fn bbox_min_world_f64(&self) -> Option<[f64; 3]> {
        self.bbox_min_f64()
            .or_else(|| self.bbox_min.map(f32_to_f64_v3))
    }

    /// Returns exact `f64` bbox maximum when present, falling back to promoted legacy `f32`.
    pub fn bbox_max_world_f64(&self) -> Option<[f64; 3]> {
        self.bbox_max_f64()
            .or_else(|| self.bbox_max.map(f32_to_f64_v3))
    }

    /// Returns true when this signature has been explicitly cleared (e.g. via `repair_broken_reference`)
    /// so face resolution relies directly on the newly bound raw `face_id` / TNP reference.
    pub fn is_cleared(&self) -> bool {
        !self.is_planar
            && !self.is_cylindrical
            && self.surface_type.is_none()
            && self.area_mm2.is_none()
            && vec3_norm_f32(self.normal) < 1e-6
    }

    /// Verifies that a live B-Rep `FaceInfo` still matches this stored geometric signature
    /// within tight precision bounds (surface kind, internal/external concavity, normal alignment
    /// `< 5.7°` in `f64`, centroid drift `<= clamp(0.1% * L_char, 0.001..=0.25) mm` in `f64`,
    /// relative area `<= 5%`, and cylinder radius `<= max(0.05 mm, 0.5% * R)`). Prevents stale
    /// numeric face IDs from silently re-binding PMI/BCs to a different renumbered face after
    /// parametric edits.
    ///
    /// For [`SignaturePrecision::LegacyF32Quantized`] signatures (or legacy meshes lacking
    /// `FaceInfo::centroid_f64`), the worst-case `f32` quantization uncertainty radius is added
    /// to the centroid distance check so legacy signatures never falsely certify a sub-ULP match.
    pub fn matches_live_face(&self, f: &FaceInfo, char_length_mm: f64) -> bool {
        if self.is_cleared() {
            return false;
        }
        if let Some(st) = self.surface_type {
            if st != f.surface_type {
                return false;
            }
        }
        if self.is_planar != f.is_planar || self.is_cylindrical != f.is_cylindrical {
            return false;
        }
        if let Some(int) = self.is_internal {
            if int != f.is_internal {
                return false;
            }
        }
        let n1 = vec3_norm_f32(self.normal);
        let n2 = vec3_norm_f32(f.normal);
        if n1 > 1e-6 && n2 > 1e-6 {
            let dot = vec3_dot_f32(self.normal, f.normal) / (n1 * n2);
            if !dot.is_finite() || dot < 0.995 {
                return false;
            }
        }
        let centroid_tol = (char_length_mm.max(1.0) * 1e-3).clamp(1e-3, 0.25);
        let sig_c = self.centroid_world_f64();
        let live_c = f.centroid_world_f64();
        let dist = vec3_dist_f64(sig_c, live_c);
        let quant_rad = (if self.has_exact_f64_geometry() {
            0.0
        } else {
            point_quantization_radius_f32_mm(sig_c)
        }) + (if f.has_exact_centroid_f64() {
            0.0
        } else {
            point_quantization_radius_f32_mm(live_c)
        });
        let worst_dist = dist + quant_rad;
        if !worst_dist.is_finite() || worst_dist > centroid_tol {
            return false;
        }
        if let Some(area) = self.area_mm2 {
            if area.is_finite() && f.area_mm2.is_finite() {
                let denom = area.abs().max(f.area_mm2.abs()).max(1e-6);
                if (area - f.area_mm2).abs() / denom > 0.05 {
                    return false;
                }
            }
        }
        if self.is_cylindrical && self.radius_mm.is_finite() && self.radius_mm > 0.0 {
            let r_tol = (self.radius_mm * 0.005).max(0.05);
            if !f.radius_mm.is_finite() || (self.radius_mm - f.radius_mm).abs() > r_tol {
                return false;
            }
        }
        true
    }
}

impl From<&FaceInfo> for FaceSignature {
    fn from(f: &FaceInfo) -> Self {
        let exact_centroid = f
            .has_exact_centroid_f64()
            .then(|| canonicalize_json_v3(f.centroid_world_f64()));
        let exact_bmin = f
            .bbox_min_f64
            .filter(|b| is_finite_v3(*b))
            .map(canonicalize_json_v3);
        let exact_bmax = f
            .bbox_max_f64
            .filter(|b| is_finite_v3(*b))
            .map(canonicalize_json_v3);
        Self {
            centroid: f.centroid,
            normal: f.normal,
            is_planar: f.is_planar,
            is_cylindrical: f.is_cylindrical,
            radius_mm: canonicalize_json_f64(f.radius_mm),
            surface_type: Some(f.surface_type),
            bbox_min: Some(f.bbox_min),
            bbox_max: Some(f.bbox_max),
            area_mm2: Some(canonicalize_json_f64(f.area_mm2)),
            is_internal: Some(f.is_internal),
            adjacency_hash: f.adjacency_hash,
            centroid_world_f64: exact_centroid,
            bbox_min_world_f64: exact_bmin,
            bbox_max_world_f64: exact_bmax,
        }
    }
}

/// Result of resolving stored geometric face or edge signatures against a live [`RenderMesh`].
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Resolution {
    pub ids: Vec<u32>,
    pub ambiguous: Vec<usize>,
    pub missing: Vec<usize>,
    pub uncertain: Vec<(usize, f64)>,
}

#[inline]
fn vec3_dot_f32(a: [f32; 3], b: [f32; 3]) -> f64 {
    f64::from(a[0]) * f64::from(b[0])
        + f64::from(a[1]) * f64::from(b[1])
        + f64::from(a[2]) * f64::from(b[2])
}

#[inline]
fn vec3_norm_f32(a: [f32; 3]) -> f64 {
    vec3_dot_f32(a, a).sqrt()
}

#[inline]
fn vec3_dist_f64(a: [f64; 3], b: [f64; 3]) -> f64 {
    let dx = a[0] - b[0];
    let dy = a[1] - b[1];
    let dz = a[2] - b[2];
    (dx * dx + dy * dy + dz * dz).sqrt()
}

#[inline]
fn vec3_l1_f64(a: [f64; 3], b: [f64; 3]) -> f64 {
    (a[0] - b[0]).abs() + (a[1] - b[1]).abs() + (a[2] - b[2]).abs()
}

#[inline]
fn expand_bounds(min_p: &mut [f64; 3], max_p: &mut [f64; 3], p: [f64; 3]) {
    if is_finite_v3(p) {
        for k in 0..3 {
            min_p[k] = min_p[k].min(p[k]);
            max_p[k] = max_p[k].max(p[k]);
        }
    }
}

/// Computes the exact unclamped `f64` bounding-box diagonal (mm) of `mesh` from
/// `FaceInfo::bbox_min_world_f64` / `bbox_max_world_f64` (falling back to `centroid_world_f64`
/// or `EdgeInfo` `f64` bounds when face bboxes are absent), immune to `f32` quantization at
/// large world offsets (`250 m / 750 m`).
pub fn mesh_bbox_diagonal_f64(mesh: &RenderMesh) -> Option<f64> {
    let mut min_p = [f64::INFINITY; 3];
    let mut max_p = [f64::NEG_INFINITY; 3];
    for f in &mesh.faces {
        let bmin = f.bbox_min_world_f64();
        let bmax = f.bbox_max_world_f64();
        let has_bbox = is_finite_v3(bmin)
            && is_finite_v3(bmax)
            && bmin[0] <= bmax[0]
            && bmin[1] <= bmax[1]
            && bmin[2] <= bmax[2]
            && (f.bbox_min_f64.is_some()
                || f.bbox_max_f64.is_some()
                || bmin != [0.0; 3]
                || bmax != [0.0; 3]);
        if has_bbox {
            expand_bounds(&mut min_p, &mut max_p, bmin);
            expand_bounds(&mut min_p, &mut max_p, bmax);
        } else {
            expand_bounds(&mut min_p, &mut max_p, f.centroid_world_f64());
        }
    }
    if !is_finite_v3(min_p) {
        for e in &mesh.edges {
            let bmin = e.bbox_min_world_f64();
            let bmax = e.bbox_max_world_f64();
            let has_bbox = is_finite_v3(bmin)
                && is_finite_v3(bmax)
                && bmin[0] <= bmax[0]
                && bmin[1] <= bmax[1]
                && bmin[2] <= bmax[2]
                && (e.bbox_min_f64.is_some()
                    || e.bbox_max_f64.is_some()
                    || bmin != [0.0; 3]
                    || bmax != [0.0; 3]);
            if has_bbox {
                expand_bounds(&mut min_p, &mut max_p, bmin);
                expand_bounds(&mut min_p, &mut max_p, bmax);
            } else {
                expand_bounds(&mut min_p, &mut max_p, e.midpoint_world_f64());
            }
        }
    }
    if is_finite_v3(min_p) && is_finite_v3(max_p) {
        let dx = (max_p[0] - min_p[0]).max(0.0);
        let dy = (max_p[1] - min_p[1]).max(0.0);
        let dz = (max_p[2] - min_p[2]).max(0.0);
        let diag = (dx * dx + dy * dy + dz * dz).sqrt();
        diag.is_finite().then_some(diag)
    } else {
        None
    }
}

/// Computes the characteristic bounding-box diagonal (mm, floored at `50.0 mm`, defaulting to
/// `100.0 mm` for empty meshes) in exact `f64` world coordinates.
pub fn mesh_characteristic_diagonal(mesh: &RenderMesh) -> f64 {
    mesh_bbox_diagonal_f64(mesh)
        .map(|d| d.max(50.0))
        .unwrap_or(100.0)
}

fn surface_kind_mismatch_count(a: &[SurfaceKind], b: &[SurfaceKind]) -> usize {
    let mut rem: Vec<SurfaceKind> = b.to_vec();
    let mut mismatches = 0usize;
    for kind in a {
        if let Some(pos) = rem.iter().position(|k| k == kind) {
            rem.swap_remove(pos);
        } else {
            mismatches += 1;
        }
    }
    mismatches + rem.len()
}

/// Resolves a list of geometric [`EdgeSignature`]s against live `mesh.edges`.
///
/// - Signatures with [`SignaturePrecision::ExactF64`] compare midpoints and bounding boxes
///   strictly in `f64`, preserving sub-10 µm separation at `250 m / 750 m`.
/// - Signatures with [`SignaturePrecision::LegacyF32Quantized`] never fabricate fake `f64`
///   precision: unique candidates outside the `f32` quantization uncertainty band resolve cleanly,
///   while competing candidates inside the band fail closed into [`Resolution::ambiguous`].
pub fn resolve_edges(mesh: &RenderMesh, raw_ids: &[u32], sigs: &[EdgeSignature]) -> Resolution {
    if sigs.is_empty() {
        return Resolution {
            ids: raw_ids.to_vec(),
            ambiguous: Vec::new(),
            missing: Vec::new(),
            uncertain: Vec::new(),
        };
    }
    let max_score = (mesh_characteristic_diagonal(mesh) * 0.5).clamp(60.0, 250.0);
    let mut ids = Vec::with_capacity(sigs.len());
    let mut ambiguous = Vec::new();
    let mut missing = Vec::new();
    let mut uncertain = Vec::new();

    for (idx, sig) in sigs.iter().enumerate() {
        let sig_mid = sig.midpoint_world_f64();
        let sig_pos_unc = if sig.has_exact_f64_geometry() {
            0.0
        } else {
            point_quantization_radius_f32_mm(sig_mid)
        };
        let sig_bbox_exact = sig.bbox_min_f64().is_some() && sig.bbox_max_f64().is_some();
        let sig_bbox = match (sig.bbox_min_world_f64(), sig.bbox_max_world_f64()) {
            (Some(bmin), Some(bmax)) if is_finite_v3(bmin) && is_finite_v3(bmax) => {
                Some((bmin, bmax))
            }
            _ => None,
        };
        let sig_bbox_l1_unc = if sig_bbox_exact {
            0.0
        } else if let Some((bmin, bmax)) = sig_bbox {
            point_quantization_l1_f32_mm(bmin) + point_quantization_l1_f32_mm(bmax)
        } else {
            0.0
        };

        let mut scored: Vec<(u32, f64, f64)> = Vec::new();

        for e in &mesh.edges {
            if let Some(ct) = sig.curve_type {
                if e.curve_type != ct {
                    continue;
                }
            } else if e.is_circular != sig.is_circular {
                continue;
            }

            let live_mid = e.midpoint_world_f64();
            let mut score = vec3_dist_f64(live_mid, sig_mid)
                + 0.1 * (e.length_mm - sig.length_mm).abs()
                + 0.5 * (e.radius_mm - sig.radius_mm).abs();

            if let Some(st) = sig.tangent {
                let n1 = vec3_norm_f32(st);
                let n2 = vec3_norm_f32(e.tangent);
                if n1 > 1e-6 && n2 > 1e-6 {
                    let dot = (vec3_dot_f32(st, e.tangent) / (n1 * n2)).abs().min(1.0);
                    score += 15.0 * (1.0 - dot);
                }
            }

            let mut live_bbox_l1_unc = 0.0;
            if let Some((bmin, bmax)) = sig_bbox {
                let live_bmin = e.bbox_min_world_f64();
                let live_bmax = e.bbox_max_world_f64();
                score += 0.1 * (vec3_l1_f64(live_bmin, bmin) + vec3_l1_f64(live_bmax, bmax));
                if e.bbox_min_f64.is_none() || e.bbox_max_f64.is_none() {
                    live_bbox_l1_unc = point_quantization_l1_f32_mm(live_bmin)
                        + point_quantization_l1_f32_mm(live_bmax);
                }
            }

            if !sig.adjacent_normals.is_empty() && !e.adjacent_normals.is_empty() {
                let adj_sum: f64 = sig
                    .adjacent_normals
                    .iter()
                    .map(|sn| {
                        let max_match = e
                            .adjacent_normals
                            .iter()
                            .map(|en| vec3_dot_f32(*sn, *en).abs().min(1.0))
                            .fold(0.0_f64, f64::max);
                        1.0 - max_match
                    })
                    .sum();
                score += 8.0 * (adj_sum / sig.adjacent_normals.len() as f64);
            }

            if !sig.adjacent_surface_types.is_empty() && !e.adjacent_surface_types.is_empty() {
                let mm = surface_kind_mismatch_count(
                    &sig.adjacent_surface_types,
                    &e.adjacent_surface_types,
                );
                score += 12.0 * (mm as f64);
            }

            if !score.is_finite() {
                continue;
            }

            let live_pos_unc = if e.has_exact_midpoint_f64() {
                0.0
            } else {
                point_quantization_radius_f32_mm(live_mid)
            };
            let cand_unc =
                (sig_pos_unc + live_pos_unc) + 0.1 * (sig_bbox_l1_unc + live_bbox_l1_unc);

            if let Some(existing) = scored.iter_mut().find(|(eid, _, _)| *eid == e.id) {
                if score < existing.1 {
                    existing.1 = score;
                    existing.2 = cand_unc;
                }
            } else {
                scored.push((e.id, score, cand_unc));
            }
        }

        scored.sort_by(|a, b| a.1.total_cmp(&b.1).then_with(|| a.0.cmp(&b.0)));

        match scored.first().copied() {
            None => missing.push(idx),
            Some((_id, best_score, _best_unc)) if best_score > max_score => {
                missing.push(idx);
            }
            Some((id, best_score, best_unc)) => {
                let base_margin = 1e-3 + 0.01 * best_score.max(0.0);
                let has_competitor = scored.iter().skip(1).any(|&(_oid, oscore, ounc)| {
                    let quant_margin = best_unc + ounc;
                    !quant_margin.is_finite() || (oscore - best_score) < base_margin + quant_margin
                });
                if has_competitor || ids.contains(&id) {
                    ambiguous.push(idx);
                } else {
                    if best_score > 10.0 {
                        uncertain.push((idx, best_score));
                    }
                    ids.push(id);
                }
            }
        }
    }

    Resolution {
        ids,
        ambiguous,
        missing,
        uncertain,
    }
}

/// Resolves a list of geometric [`FaceSignature`]s against live `mesh.faces`.
///
/// - Signatures with [`SignaturePrecision::ExactF64`] compare centroids and bounding boxes
///   strictly in `f64`, preserving sub-10 µm separation at `250 m / 750 m`.
/// - Signatures with [`SignaturePrecision::LegacyF32Quantized`] never fabricate fake `f64`
///   precision: unique candidates outside the `f32` quantization uncertainty band resolve cleanly,
///   while competing candidates inside the band fail closed into [`Resolution::ambiguous`].
pub fn resolve_faces(mesh: &RenderMesh, raw_ids: &[u32], sigs: &[FaceSignature]) -> Resolution {
    if sigs.is_empty() {
        return Resolution {
            ids: raw_ids.to_vec(),
            ambiguous: Vec::new(),
            missing: Vec::new(),
            uncertain: Vec::new(),
        };
    }
    let max_score = (mesh_characteristic_diagonal(mesh) * 0.5).clamp(60.0, 250.0);
    let mut ids = Vec::with_capacity(sigs.len());
    let mut ambiguous = Vec::new();
    let mut missing = Vec::new();
    let mut uncertain = Vec::new();

    for (idx, sig) in sigs.iter().enumerate() {
        let sig_c = sig.centroid_world_f64();
        let sig_pos_unc = if sig.has_exact_f64_geometry() {
            0.0
        } else {
            point_quantization_radius_f32_mm(sig_c)
        };
        let sig_bbox_exact = sig.bbox_min_f64().is_some() && sig.bbox_max_f64().is_some();
        let sig_bbox = match (sig.bbox_min_world_f64(), sig.bbox_max_world_f64()) {
            (Some(bmin), Some(bmax)) if is_finite_v3(bmin) && is_finite_v3(bmax) => {
                Some((bmin, bmax))
            }
            _ => None,
        };
        let sig_bbox_l1_unc = if sig_bbox_exact {
            0.0
        } else if let Some((bmin, bmax)) = sig_bbox {
            point_quantization_l1_f32_mm(bmin) + point_quantization_l1_f32_mm(bmax)
        } else {
            0.0
        };

        let is_planar_sig = sig
            .surface_type
            .map(|st| st == SurfaceKind::Plane)
            .unwrap_or(sig.is_planar);

        let mut scored: Vec<(u32, f64, f64)> = Vec::new();

        for f in &mesh.faces {
            if let Some(st) = sig.surface_type {
                if f.surface_type != st {
                    continue;
                }
            } else if f.is_planar != sig.is_planar {
                continue;
            }
            if let Some(want_internal) = sig.is_internal {
                if (sig.is_cylindrical || f.is_cylindrical) && f.is_internal != want_internal {
                    continue;
                }
            }

            let ndot = vec3_dot_f32(f.normal, sig.normal);
            if is_planar_sig && ndot < 0.90 {
                continue;
            }
            let d = if is_planar_sig {
                ndot.min(1.0)
            } else {
                ndot.abs().min(1.0)
            };

            let live_c = f.centroid_world_f64();
            let mut score = vec3_dist_f64(live_c, sig_c)
                + 100.0 * (1.0 - d).max(0.0)
                + 0.5 * (f.radius_mm - sig.radius_mm).abs();

            if let Some(want_internal) = sig.is_internal {
                if f.is_internal != want_internal {
                    score += 40.0;
                }
            }
            if let Some(area) = sig.area_mm2 {
                score += 0.05 * (f.area_mm2 - area).abs().sqrt();
            }

            let mut live_bbox_l1_unc = 0.0;
            if let Some((bmin, bmax)) = sig_bbox {
                let live_bmin = f.bbox_min_world_f64();
                let live_bmax = f.bbox_max_world_f64();
                score += 0.1 * (vec3_l1_f64(live_bmin, bmin) + vec3_l1_f64(live_bmax, bmax));
                if f.bbox_min_f64.is_none() || f.bbox_max_f64.is_none() {
                    live_bbox_l1_unc = point_quantization_l1_f32_mm(live_bmin)
                        + point_quantization_l1_f32_mm(live_bmax);
                }
            }

            if sig.adjacency_hash != 0 && f.adjacency_hash == sig.adjacency_hash {
                // Deterministic tie-break score bonus for exact topological neighborhood match.
                score -= 2.0;
            }

            if !score.is_finite() {
                continue;
            }

            let live_pos_unc = if f.has_exact_centroid_f64() {
                0.0
            } else {
                point_quantization_radius_f32_mm(live_c)
            };
            let cand_unc =
                (sig_pos_unc + live_pos_unc) + 0.1 * (sig_bbox_l1_unc + live_bbox_l1_unc);

            if let Some(existing) = scored.iter_mut().find(|(fid, _, _)| *fid == f.id) {
                if score < existing.1 {
                    existing.1 = score;
                    existing.2 = cand_unc;
                }
            } else {
                scored.push((f.id, score, cand_unc));
            }
        }

        scored.sort_by(|a, b| a.1.total_cmp(&b.1).then_with(|| a.0.cmp(&b.0)));

        match scored.first().copied() {
            None => missing.push(idx),
            Some((_id, best_score, _best_unc)) if best_score > max_score => {
                missing.push(idx);
            }
            Some((id, best_score, best_unc)) => {
                let base_margin = 1e-3 + 0.01 * best_score.max(0.0);
                let has_competitor = scored.iter().skip(1).any(|&(_oid, oscore, ounc)| {
                    let quant_margin = best_unc + ounc;
                    !quant_margin.is_finite() || (oscore - best_score) < base_margin + quant_margin
                });
                if has_competitor || ids.contains(&id) {
                    ambiguous.push(idx);
                } else {
                    if best_score > 10.0 {
                        uncertain.push((idx, best_score));
                    }
                    ids.push(id);
                }
            }
        }
    }

    Resolution {
        ids,
        ambiguous,
        missing,
        uncertain,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn mk_face(id: u32, y_f64: f64) -> FaceInfo {
        FaceInfo {
            id,
            area_mm2: 100.0,
            centroid: [0.0, y_f64 as f32, 0.0],
            centroid_f64: Some([0.0, y_f64, 0.0]),
            normal: [0.0, 1.0, 0.0],
            is_planar: true,
            is_cylindrical: false,
            is_internal: false,
            radius_mm: 0.0,
            surface_type: SurfaceKind::Plane,
            bbox_min: [-5.0, y_f64 as f32, -5.0],
            bbox_max: [5.0, y_f64 as f32, 5.0],
            bbox_min_f64: Some([-5.0, y_f64, -5.0]),
            bbox_max_f64: Some([5.0, y_f64, 5.0]),
            ..Default::default()
        }
    }

    fn mk_edge(id: u32, y_f64: f64) -> EdgeInfo {
        EdgeInfo {
            id,
            length_mm: 20.0,
            midpoint: [0.0, y_f64 as f32, 0.0],
            midpoint_f64: Some([0.0, y_f64, 0.0]),
            is_circular: false,
            radius_mm: 0.0,
            curve_type: CurveKind::Line,
            tangent: [0.0, 0.0, 1.0],
            bbox_min: [0.0, y_f64 as f32, -10.0],
            bbox_max: [0.0, y_f64 as f32, 10.0],
            bbox_min_f64: Some([0.0, y_f64, -10.0]),
            bbox_max_f64: Some([0.0, y_f64, 10.0]),
            ..Default::default()
        }
    }

    #[test]
    fn ulp_f32_matches_ieee754_at_250m_and_750m() {
        assert!((ulp_f32_mm(250_000.0) - 0.015625).abs() < 1e-12);
        assert!((ulp_f32_mm(750_000.0) - 0.0625).abs() < 1e-12);
        assert!(
            (point_quantization_radius_f32_mm([0.0, 250_000.0, 0.0]) - 0.0078125).abs() < 1e-12
        );
        assert!((point_quantization_radius_f32_mm([0.0, 750_000.0, 0.0]) - 0.03125).abs() < 1e-12);
    }

    #[test]
    fn exact_f64_signatures_distinguish_5um_neighbors_at_0m_250m_750m() {
        for y0 in [20.0_f64, 250_000.0_f64, 750_000.0_f64] {
            let fa = mk_face(11, y0);
            let fb = mk_face(22, y0 + 0.005);
            let sig_a = FaceSignature::from(&fa);
            assert_eq!(sig_a.precision_provenance(), SignaturePrecision::ExactF64);
            assert!(sig_a.has_exact_f64_geometry());
            assert!(sig_a.matches_live_face(&fa, 2.0));
            assert!(!sig_a.matches_live_face(&fb, 2.0));

            let mut mesh = RenderMesh::default();
            mesh.faces.push(fa);
            mesh.faces.push(fb);
            let rf = resolve_faces(&mesh, &[], &[sig_a]);
            assert_eq!(rf.ids, vec![11]);
            assert!(rf.ambiguous.is_empty());
            assert!(rf.missing.is_empty());

            let ea = mk_edge(31, y0);
            let eb = mk_edge(32, y0 + 0.005);
            let esig_a = EdgeSignature::from(&ea);
            assert_eq!(esig_a.precision_provenance(), SignaturePrecision::ExactF64);
            assert!(esig_a.matches_live_edge(&ea, 2.0));
            assert!(!esig_a.matches_live_edge(&eb, 2.0));

            let mut emesh = RenderMesh::default();
            emesh.edges.push(ea);
            emesh.edges.push(eb);
            let re = resolve_edges(&emesh, &[], &[esig_a]);
            assert_eq!(re.ids, vec![31]);
            assert!(re.ambiguous.is_empty());
            assert!(re.missing.is_empty());
        }
    }

    #[test]
    fn legacy_f32_json_preserves_provenance_and_fails_closed_on_750m_ambiguity() {
        let legacy_face_json = r#"{
            "centroid": [0.0, 750000.0, 0.0],
            "normal": [0.0, 1.0, 0.0],
            "is_planar": true,
            "is_cylindrical": false,
            "radius_mm": 0.0,
            "surface_type": "Plane",
            "bbox_min": [-5.0, 750000.0, -5.0],
            "bbox_max": [5.0, 750000.0, 5.0],
            "area_mm2": 100.0,
            "is_internal": false,
            "adjacency_hash": 0
        }"#;
        let legacy_sig: FaceSignature =
            serde_json::from_str(legacy_face_json).expect("deserialize legacy FaceSignature");
        assert_eq!(
            legacy_sig.precision_provenance(),
            SignaturePrecision::LegacyF32Quantized
        );
        assert!(!legacy_sig.has_exact_f64_geometry());
        assert!(legacy_sig.centroid_f64().is_none());
        assert!(legacy_sig.bbox_min_f64().is_none());
        assert!(legacy_sig.bbox_max_f64().is_none());

        // Unique candidate far from others -> backwards-compatible resolution succeeds!
        let mut unique_mesh = RenderMesh::default();
        unique_mesh.faces.push(mk_face(101, 750_000.010));
        unique_mesh.faces.push(mk_face(102, 750_020.0));
        let r_ok = resolve_faces(&unique_mesh, &[], std::slice::from_ref(&legacy_sig));
        assert_eq!(r_ok.ids, vec![101]);
        assert!(r_ok.ambiguous.is_empty());

        // Competing neighbor inside f32 ULP band -> MUST fail closed as ambiguous!
        let mut ambig_mesh = RenderMesh::default();
        ambig_mesh.faces.push(mk_face(201, 750_000.000));
        ambig_mesh.faces.push(mk_face(202, 750_000.025));
        let r_amb = resolve_faces(&ambig_mesh, &[], &[legacy_sig]);
        assert!(r_amb.ids.is_empty());
        assert_eq!(r_amb.ambiguous, vec![0]);
    }

    #[test]
    fn mesh_characteristic_diagonal_is_translation_invariant_at_750m() {
        let mut m0 = RenderMesh::default();
        m0.faces.push(FaceInfo {
            id: 1,
            bbox_min: [0.0, 0.0, 0.0],
            bbox_max: [100.0, 80.0, 60.0],
            bbox_min_f64: Some([0.0, 0.0, 0.0]),
            bbox_max_f64: Some([100.0, 80.0, 60.0]),
            ..Default::default()
        });
        let shift = [750_000.37, -375_000.19, 562_500.83];
        let mut m750 = RenderMesh::default();
        m750.faces.push(FaceInfo {
            id: 1,
            bbox_min: [shift[0] as f32, shift[1] as f32, shift[2] as f32],
            bbox_max: [
                (shift[0] + 100.0) as f32,
                (shift[1] + 80.0) as f32,
                (shift[2] + 60.0) as f32,
            ],
            bbox_min_f64: Some(shift),
            bbox_max_f64: Some([shift[0] + 100.0, shift[1] + 80.0, shift[2] + 60.0]),
            ..Default::default()
        });
        let d0 = mesh_characteristic_diagonal(&m0);
        let d750 = mesh_characteristic_diagonal(&m750);
        assert!((d750 - d0).abs() < 1e-10, "diag drift: d0={d0} d750={d750}");
    }

    #[test]
    fn stale_world_f64_after_f32_mutation_does_not_override_mutated_f32() {
        let fa = mk_face(1, 20.0);
        let mut sig = FaceSignature::from(&fa);
        assert_eq!(sig.precision_provenance(), SignaturePrecision::ExactF64);
        // Simulate legacy caller mutating only the public `f32` centroid field
        sig.centroid = [500.0, 500.0, 500.0];
        assert_eq!(
            sig.precision_provenance(),
            SignaturePrecision::LegacyF32Quantized
        );
        assert!(sig.centroid_f64().is_none());
        assert_eq!(sig.centroid_world_f64(), [500.0, 500.0, 500.0]);
        assert!(!sig.matches_live_face(&fa, 100.0));

        let mut mesh = RenderMesh::default();
        mesh.faces.push(fa);
        let r = resolve_faces(&mesh, &[1], &[sig]);
        assert!(r.ids.is_empty());
        assert_eq!(r.missing, vec![0]);

        let ea = mk_edge(2, 20.0);
        let mut esig = EdgeSignature::from(&ea);
        esig.midpoint = [500.0, 500.0, 500.0];
        assert_eq!(
            esig.precision_provenance(),
            SignaturePrecision::LegacyF32Quantized
        );
        assert!(esig.midpoint_f64().is_none());
        assert_eq!(esig.midpoint_world_f64(), [500.0, 500.0, 500.0]);
        assert!(!esig.matches_live_edge(&ea, 100.0));
    }

    #[test]
    fn canonicalize_json_f64_is_exact_serde_fixed_point_across_scales() {
        let samples: Vec<f64> = [
            -0.0,
            0.0,
            199.960_000_000_428_38,
            -1.234_567_890_123_456_7e-16,
            2.987_654_321_987_654e-15,
            250_000.000_000_000_15,
            750_000.37,
            -375_000.19,
            562_500.83,
            750_000.370_000_000_1,
        ]
        .into_iter()
        .chain((0..2000).map(|i| {
            let t = i as f64;
            match i % 4 {
                0 => 750_000.0 + t * 0.000_137_913_579_246_8,
                1 => -250_000.0 + t * 0.000_271_828_182_845_9,
                2 => (t + 1.0) * 1.111_111_111_111_111_1e-16,
                _ => 199.96 + t * 1.379_135_792_468e-11,
            }
        }))
        .collect();

        for x in samples {
            let c = canonicalize_json_f64(x);
            assert!(c.is_finite());
            if x == 0.0 {
                assert_eq!(
                    c.to_bits(),
                    0.0_f64.to_bits(),
                    "-0.0 must normalize to +0.0"
                );
            }
            let rt = json_value_roundtrip_f64(c).expect("roundtrip");
            assert_eq!(
                rt.to_bits(),
                c.to_bits(),
                "canonicalized f64 {c:?} (from {x:?}) is not a serde_json Value fixed point (got {rt:?})"
            );
            let direct: f64 =
                serde_json::from_str(&serde_json::to_string(&c).expect("ser")).expect("de");
            assert_eq!(
                direct.to_bits(),
                c.to_bits(),
                "canonicalized f64 {c:?} is not a direct serde_json f64 fixed point"
            );
            let tol = (x.abs() * 1e-12).max(1e-15);
            assert!(
                (c - x).abs() <= tol,
                "canonicalize_json_f64 drifted too far: x={x:?} c={c:?} diff={}",
                (c - x).abs()
            );
        }
    }
}
