//! Parametric Surfacing Workbench (`surfacing.rs`):
//! - Surface Knit / Sew & Thicken (`knit_surface_patches`)
//! - Surface Plane Trim (`trim_surface_by_plane`)
//! - Ruled / Smooth Lofted Surface Sheet (`loft_surface_sheet`)
//! - Re-exports of verified B-Rep seam continuity report types from `hainbuch-kernel`
//!
//! **Audit transparency note:** `knit_surface_patches`, `trim_surface_by_plane`, and
//! `loft_surface_sheet` are public standalone `hainbuch-core::surfacing` API helpers.
//! The parametric feature tree evaluator (`eval.rs`) invokes `BrepSolid` kernel methods
//! directly (`knit_sew`, `trim_by_plane`, `make_ruled_surface`, `make_guide_loft`,
//! `build_supported_boundary_patch_verified`) and does **not** currently route through
//! these three helper functions.

use hainbuch_kernel::{BrepSolid, KernelError, KernelErrorCode, PlaneFrame};
pub use hainbuch_kernel::{
    CurvatureCombSample, FaceCurvatureCombVisualDiagnostic, SeamContinuityLevel,
    SeamContinuityTolerances, SeamEdgeContinuity, SurfaceSeamContinuityReport,
};
use serde::{Deserialize, Serialize};

/// Minimum strictly positive inner cavity radius permitted in [`loft_surface_sheet`] (mm).
/// Sections whose `outer_radius - wall_thickness_mm` falls at or below this threshold are
/// rejected fail-closed rather than silently clamped.
pub const MIN_LOFT_INNER_RADIUS_MM: f64 = 0.2;

/// Continuity specification for lofted / boundary surface operations.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum SurfaceContinuity {
    /// Positional continuity ($C^0$ / $G^0$).
    G0Position,
    /// Tangent continuity ($G^1$).
    G1Tangent,
    /// Curvature continuity ($G^2$).
    G2Curvature,
}

/// Knits/fuses multiple thickened surface patches into a single manifold solid body
/// and optionally heals sliver faces via OpenCASCADE `UnifySameDomain`.
///
/// Strictly fails closed if both the unified candidate and the raw fused fallback fail
/// `validate_geometry_report().is_valid`.
pub fn knit_surface_patches(patches: &[&BrepSolid]) -> Result<BrepSolid, KernelError> {
    if patches.is_empty() {
        return Err(KernelError {
            code: KernelErrorCode::NullShape,
            message: "Surface Knit erfordert mindestens ein Flaechen-Patch".into(),
        });
    }
    if patches.len() == 1 {
        let single = patches[0].deep_copy()?;
        let rep = single.validate_geometry_report();
        if !rep.is_valid {
            return Err(KernelError {
                code: KernelErrorCode::OperationFailed,
                message: format!(
                    "Surface Knit Einzel-Patch ist kein gueltiger B-Rep-Koerper: {}",
                    rep.issues.join("; ")
                ),
            });
        }
        return Ok(single);
    }
    let fused = patches[0].fuse_many(&patches[1..])?;
    if let Ok(unified) = fused.unify_same_domain() {
        if unified.validate_geometry_report().is_valid {
            return Ok(unified);
        }
    }
    let fused_report = fused.validate_geometry_report();
    if !fused_report.is_valid {
        return Err(KernelError {
            code: KernelErrorCode::OperationFailed,
            message: format!(
                "Surface Knit fehlgeschlagen: weder UnifySameDomain noch Fused-Fallback ergaben einen gueltigen B-Rep-Koerper ({})",
                fused_report.issues.join("; ")
            ),
        });
    }
    Ok(fused)
}

/// Trims a surface body / shell solid against a half-space plane (`keep_positive` selects which side
/// of `plane` to retain along `plane.normal`).
pub fn trim_surface_by_plane(
    surface_solid: &BrepSolid,
    plane: PlaneFrame,
    keep_positive: bool,
) -> Result<BrepSolid, KernelError> {
    let n = if keep_positive {
        [-plane.normal[0], -plane.normal[1], -plane.normal[2]]
    } else {
        plane.normal
    };
    let offset = plane.origin[0] * n[0] + plane.origin[1] * n[1] + plane.origin[2] * n[2];
    surface_solid.section_half_space(n, offset)
}

/// Computes the perpendicular normal wall thickness of a tapered cone/frustum given radial wall
/// thickness `radial_thickness_mm` and taper slope `dr_dh = |dR / dH|`:
///
/// $$t_{\text{normal}} = t_{\text{radial}} \cdot \cos(\alpha) = \frac{t_{\text{radial}}}{\sqrt{1 + (dR/dH)^2}}$$
pub fn cone_normal_wall_thickness_mm(radial_thickness_mm: f64, dr_dh: f64) -> f64 {
    let cos_alpha = 1.0 / (1.0 + dr_dh * dr_dh).sqrt();
    radial_thickness_mm * cos_alpha
}

/// Builds a thin-walled lofted surface sheet between circular cross-sections along `plane.normal`,
/// hollowed to **radial** wall thickness `wall_thickness_mm` (for shrouds, ducts, and aerodynamic
/// fairings).
///
/// **Geometry semantics (radial vs. normal wall thickness):**
/// `wall_thickness_mm` is subtracted **radially** at each cross-section
/// (`r_inner[i] = outer_radii[i] - wall_thickness_mm`). On a cylindrical section ($\alpha = 0$),
/// radial and normal wall thickness coincide; on a tapered cone/frustum with half-apex angle
/// $\alpha = \arctan(|dR/dH|)$, the perpendicular normal wall thickness is
/// `t_normal = t_radial * cos(alpha)` (see [`cone_normal_wall_thickness_mm`]).
///
/// **Fail-closed inner-radius guard:** Rejects any section where `r_outer - wall_thickness_mm`
/// collapses to `<= MIN_LOFT_INNER_RADIUS_MM` (`0.2 mm`) instead of silently clamping.
pub fn loft_surface_sheet(
    plane: PlaneFrame,
    heights: &[f64],
    outer_radii: &[f64],
    wall_thickness_mm: f64,
    ruled: bool,
) -> Result<BrepSolid, KernelError> {
    if wall_thickness_mm <= 0.05 || !wall_thickness_mm.is_finite() {
        return Err(KernelError {
            code: KernelErrorCode::InvalidInput,
            message: "Wandstaerke fuer Loft-Flaeche muss endlich und > 0,05 mm sein".into(),
        });
    }
    if heights.len() < 2 || heights.len() != outer_radii.len() {
        return Err(KernelError {
            code: KernelErrorCode::InvalidInput,
            message: "Loft-Flaeche erfordert mindestens 2 gleichlange Hoehen- und Radien-Listen"
                .into(),
        });
    }
    let mut base_inner = Vec::with_capacity(outer_radii.len());
    for (idx, (&h, &r)) in heights.iter().zip(outer_radii.iter()).enumerate() {
        if !h.is_finite() || !r.is_finite() || r <= 0.0 {
            return Err(KernelError {
                code: KernelErrorCode::InvalidInput,
                message: format!(
                    "Loft-Flaeche Schnitt #{idx} enthaelt ungueltige Hoehe ({h}) oder Aussenradius ({r})"
                ),
            });
        }
        let r_in = r - wall_thickness_mm;
        if !r_in.is_finite() || r_in <= MIN_LOFT_INNER_RADIUS_MM {
            return Err(KernelError {
                code: KernelErrorCode::InvalidInput,
                message: format!(
                    "Loft-Flaeche Innenradius-Kollaps an Schnitt #{idx}: r_aussen ({r:.3} mm) - Wandstaerke ({wall_thickness_mm:.3} mm) = {r_in:.3} mm <= Minimum {MIN_LOFT_INNER_RADIUS_MM:.2} mm"
                ),
            });
        }
        base_inner.push(r_in);
    }

    let outer = BrepSolid::loft_circles(plane, heights, outer_radii, ruled)?;
    let mut inner_radii = base_inner.clone();
    let mut inner_heights = heights.to_vec();
    let n = heights.len();
    let dir = if heights[n - 1] >= heights[0] {
        1.0
    } else {
        -1.0
    };

    let dh0 = heights[1] - heights[0];
    let slope0 = if dh0.abs() > 1e-9 {
        (base_inner[1] - base_inner[0]) / dh0
    } else {
        0.0
    };
    let mut ext0 = 1.0_f64;
    if slope0 * (-dir) < -1e-9 {
        let headroom = base_inner[0] - (MIN_LOFT_INNER_RADIUS_MM + 0.05);
        if headroom <= 0.0 {
            return Err(KernelError {
                code: KernelErrorCode::InvalidInput,
                message: format!(
                    "Loft-Flaeche Start-Endkappe kollabiert bei Extrapolation (Innenradius {:.3} mm zu nahe an Minimum {:.2} mm)",
                    base_inner[0], MIN_LOFT_INNER_RADIUS_MM
                ),
            });
        }
        let max_ext = headroom / (slope0 * dir).abs();
        if max_ext < 0.02 {
            return Err(KernelError {
                code: KernelErrorCode::InvalidInput,
                message: format!(
                    "Loft-Flaeche Start-Taper zu steil fuer kollapsfreie Innenkappe (max_ext={max_ext:.4} mm)"
                ),
            });
        }
        ext0 = ext0.min(max_ext);
    }
    let new_h0 = heights[0] - dir * ext0;
    let new_r0 = base_inner[0] + slope0 * (new_h0 - heights[0]);
    if !new_r0.is_finite() || new_r0 <= MIN_LOFT_INNER_RADIUS_MM {
        return Err(KernelError {
            code: KernelErrorCode::InvalidInput,
            message: format!(
                "Loft-Flaeche extrapolierter Start-Innenradius kollabiert ({new_r0:.3} mm <= {MIN_LOFT_INNER_RADIUS_MM:.2} mm)"
            ),
        });
    }
    inner_heights[0] = new_h0;
    inner_radii[0] = new_r0;

    let dh1 = heights[n - 1] - heights[n - 2];
    let slope1 = if dh1.abs() > 1e-9 {
        (base_inner[n - 1] - base_inner[n - 2]) / dh1
    } else {
        0.0
    };
    let mut ext1 = 1.0_f64;
    if slope1 * dir < -1e-9 {
        let headroom = base_inner[n - 1] - (MIN_LOFT_INNER_RADIUS_MM + 0.05);
        if headroom <= 0.0 {
            return Err(KernelError {
                code: KernelErrorCode::InvalidInput,
                message: format!(
                    "Loft-Flaeche Ziel-Endkappe kollabiert bei Extrapolation (Innenradius {:.3} mm zu nahe an Minimum {:.2} mm)",
                    base_inner[n - 1], MIN_LOFT_INNER_RADIUS_MM
                ),
            });
        }
        let max_ext = headroom / (slope1 * dir).abs();
        if max_ext < 0.02 {
            return Err(KernelError {
                code: KernelErrorCode::InvalidInput,
                message: format!(
                    "Loft-Flaeche Ziel-Taper zu steil fuer kollapsfreie Innenkappe (max_ext={max_ext:.4} mm)"
                ),
            });
        }
        ext1 = ext1.min(max_ext);
    }
    let new_hn = heights[n - 1] + dir * ext1;
    let new_rn = base_inner[n - 1] + slope1 * (new_hn - heights[n - 1]);
    if !new_rn.is_finite() || new_rn <= MIN_LOFT_INNER_RADIUS_MM {
        return Err(KernelError {
            code: KernelErrorCode::InvalidInput,
            message: format!(
                "Loft-Flaeche extrapolierter Ziel-Innenradius kollabiert ({new_rn:.3} mm <= {MIN_LOFT_INNER_RADIUS_MM:.2} mm)"
            ),
        });
    }
    inner_heights[n - 1] = new_hn;
    inner_radii[n - 1] = new_rn;

    let inner = BrepSolid::loft_circles(plane, &inner_heights, &inner_radii, ruled)?;
    let hollow = outer.cut(&inner)?;
    let audit = hollow.validate_geometry_report();
    if !audit.is_valid {
        return Err(KernelError {
            code: KernelErrorCode::OperationFailed,
            message: format!(
                "Loft-Flaeche Schnitt ergab keinen gueltigen B-Rep-Koerper: {}",
                audit.issues.join("; ")
            ),
        });
    }
    Ok(hollow)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn surfacing_knit_trim_and_loft_sheet_produce_valid_brep_solids() {
        // 1. Two overlapping boundary fill patches knitted into 1 solid
        let p1 = BrepSolid::fill_boundary_patch(
            &[
                [-20.0, 0.0, -15.0],
                [5.0, 0.0, -15.0],
                [5.0, 0.0, 15.0],
                [-20.0, 0.0, 15.0],
            ],
            2.0,
        )
        .expect("patch 1");
        let p2 = BrepSolid::fill_boundary_patch(
            &[
                [0.0, 0.0, -15.0],
                [25.0, 0.0, -15.0],
                [25.0, 0.0, 15.0],
                [0.0, 0.0, 15.0],
            ],
            2.0,
        )
        .expect("patch 2");
        let knitted = knit_surface_patches(&[&p1, &p2]).expect("knit patches");
        assert!(knitted.validate_geometry_report().is_valid);
        assert!(knitted.mass_properties().volume_mm3 > 2000.0);

        // 2. Trim knitted surface at X = 0 keeping negative side
        let trimmed = trim_surface_by_plane(&knitted, PlaneFrame::right(), false).expect("trim");
        assert!(trimmed.validate_geometry_report().is_valid);
        assert!(trimmed.mass_properties().bbox_max[0] <= 0.2);

        // 3. Thin-walled aerodynamic shroud via loft_surface_sheet
        let shroud = loft_surface_sheet(
            PlaneFrame::top(),
            &[0.0, 20.0, 40.0],
            &[30.0, 24.0, 18.0],
            2.0,
            false,
        )
        .expect("loft sheet");
        assert!(shroud.validate_geometry_report().is_valid);
        assert!(shroud.mass_properties().volume_mm3 > 1000.0);

        // 4. Tapered cone ruled loft_surface_sheet must extrapolate inner_radii linearly so
        //    volume matches exact analytical hollow frustum within 0.5% (no end-clamping barrel kink!)
        let cone = loft_surface_sheet(PlaneFrame::top(), &[0.0, 20.0], &[30.0, 15.0], 2.0, true)
            .expect("tapered cone sheet");
        let v_outer =
            (std::f64::consts::PI * 20.0 / 3.0) * (30.0 * 30.0 + 30.0 * 15.0 + 15.0 * 15.0);
        let v_inner =
            (std::f64::consts::PI * 20.0 / 3.0) * (28.0 * 28.0 + 28.0 * 13.0 + 13.0 * 13.0);
        let expected_vol = v_outer - v_inner;
        let actual_vol = cone.mass_properties().volume_mm3;
        assert!(
            ((actual_vol - expected_vol) / expected_vol).abs() < 0.005,
            "Cone loft_surface_sheet volume {:.1} must match exact extrapolated frustum {:.1} within 0.5%",
            actual_vol,
            expected_vol
        );
    }
}
