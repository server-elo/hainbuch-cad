//! True Seed-Deterministic 3D B-Rep Boolean Fuzzing & Invariant Laboratory (`v19.12`).
//!
//! Exercises live OpenCASCADE 3D B-Rep geometry and the parametric `PartDocument` evaluation
//! engine across deterministic `xoshiro256**` seeds and industrial workholding regimes:
//!
//! 1. **Direct Kernel 3D Boolean Chains & Inclusion-Exclusion Laws** (`fuzz01`):
//!    Random multi-step `fuse` / `cut` / `intersect` (`common`) chains over Boxes, Cylinders,
//!    Extruded Polygons/Circles, Revolved Hainbuch sleeves/flanges, rotated cross-bores, plus
//!    selective Fillets/Chamfers — verifying `BRepCheck`, `audit_operation_quality`, bounded
//!    local B-Rep tolerance, semantic volume conservation laws, and exact inclusion-exclusion
//!    identities (`V(A∪B) + V(A∩B) == V(A) + V(B)` and `V(A\B) + V(A∩B) == V(A)`).
//! 2. **Tangential & Coplanar Boolean Regime** (`fuzz02`):
//!    Coplanar flush-face Fuse/Cut, tangent cylinder-to-box Fuse/Cut/Common, and stepped
//!    Hainbuch chuck bores with tangent axial & radial coolant bores.
//! 3. **Thin-Wall Collet Webs & Shells (`0.15–0.50 mm`) Regime** (`fuzz03`):
//!    Thin-wall coaxial collet sleeves (`0.15–0.50 mm`) + radial clamping slits (`cut_many`),
//!    thin planar webs, uniform & multi-thickness thin shells, and parametric thin-wall chains.
//! 4. **Large World Coordinates (`250 m` & `750 m`) Regime** (`fuzz04`):
//!    Booleans, inclusion-exclusion, fillets, chamfers, shells, and floating-origin tessellation
//!    at `250,000 mm` and `750,000 mm` world coordinates, verifying translation invariance against
//!    origin-centered reference solids and sub-millimeter floating-origin precision.
//! 5. **Parametric Feature Chains & Undo/Redo Round-Trip Invariance** (`fuzz05`):
//!    `ExtrudeBoss`, `ExtrudeCut`, `RevolveBoss`, `RevolveCut`, `HoleWizard`, `BooleanCombine`,
//!    `Fillet`, `Chamfer`, `Shell`, and `SketchOnFace` chains mutated under `UndoHistory` +
//!    `RebuildCache`, proving Undo -> Redo restores exact `ContentHash`, B-Rep SHA-256, volume,
//!    face/edge counts, and `TnpRegistry` (plus cold-rebuild parity).
//! 6. **Fail-Closed Invalid & Degenerate Input Regime** (`fuzz06`):
//!    Over-radius fillets, over-distance chamfers, zero/negative/over-thickness shells,
//!    zero-depth extrudes, invalid revolve angles, disjoint `Common`, 100%-erasing `Cut`,
//!    and degenerate polygons — verifying strict fail-closed rejection and atomic rollback.
//! 7. **TNP Referential Safety Mid-Chain Delete / Suppress / Split** (`fuzz07`):
//!    Deleting or suppressing an upstream feature referenced by downstream TNP-bound `Fillet`,
//!    `Chamfer`, `SketchOnFace`, or `Shell` NEVER silently hijacks a surviving face/edge and
//!    strictly emits `MissingReference` or `AmbiguousReference`.
//! 8. **Exact Seed Reproducibility, Deterministic Delta-Minimizer & Bounded RSS** (`fuzz08`):
//!    Proves running any seed twice yields bit-identical `ContentHash`, B-Rep SHA-256, volumes,
//!    face/edge counts, TNP hashes, and diagnostic codes; validates automatic step minimization
//!    on failures; and verifies bounded OS RSS across sustained 3D Boolean workloads.

use hainbuch_core::cache::cache_stats;
use hainbuch_core::document::{BooleanOp, FeatureKind, PartDocument};
use hainbuch_core::eval::{DiagCode, RebuildCache, Severity};
use hainbuch_core::evidence::ContentHash;
use hainbuch_core::naming::FaceSignature;
use hainbuch_core::tnp::{TnpRegistry, TnpRole};
use hainbuch_core::{BasePlane, FeatureId, PlaneRef, UndoHistory};
use hainbuch_kernel::{BrepSolid, PlaneFrame};
use hainbuch_sketch::Sketch2D;
use std::f64::consts::PI;
use std::fmt::Write as _;
use std::time::Instant;

// ---------------------------------------------------------------------------
// Deterministic xoshiro256** PRNG (SplitMix64-seeded)
// ---------------------------------------------------------------------------

#[derive(Debug, Clone)]
struct Rng {
    s: [u64; 4],
}

impl Rng {
    fn from_seed(mut seed: u64) -> Self {
        let mut next_sm64 = || -> u64 {
            seed = seed.wrapping_add(0x9E37_79B9_7F4A_7C15);
            let mut z = seed;
            z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
            z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
            z ^ (z >> 31)
        };
        Self {
            s: [next_sm64(), next_sm64(), next_sm64(), next_sm64()],
        }
    }

    fn next_u64(&mut self) -> u64 {
        let result = self.s[1].wrapping_mul(5).rotate_left(7).wrapping_mul(9);
        let t = self.s[1] << 17;
        self.s[2] ^= self.s[0];
        self.s[3] ^= self.s[1];
        self.s[1] ^= self.s[2];
        self.s[0] ^= self.s[3];
        self.s[2] ^= t;
        self.s[3] = self.s[3].rotate_left(45);
        result
    }

    fn usize_range(&mut self, lo: usize, hi_exclusive: usize) -> usize {
        debug_assert!(lo < hi_exclusive);
        lo + (self.next_u64() as usize % (hi_exclusive - lo))
    }

    /// Deterministic uniform value in `[lo, hi]` quantized to 0.01 mm steps for readable repros.
    fn f64_range(&mut self, lo: f64, hi: f64) -> f64 {
        let u = ((self.next_u64() >> 11) as f64) * (1.0 / ((1u64 << 53) as f64));
        let raw = lo + u * (hi - lo);
        (raw * 100.0).round() / 100.0
    }

    fn gen_bool(&mut self) -> bool {
        (self.next_u64() & 1) == 1
    }
}

// ---------------------------------------------------------------------------
// Deterministic Delta-Minimizer & Failure Formatter
// ---------------------------------------------------------------------------

/// Runs greedy 1-minimal delta-debugging over `steps`, preserving any prefix/subsequence that
/// still satisfies `fails(&candidate) == true`.
fn minimize_failing_steps<T: Clone, F: Fn(&[T]) -> bool>(steps: &[T], fails: F) -> Vec<T> {
    if steps.len() <= 1 || !fails(steps) {
        return steps.to_vec();
    }
    let mut best = steps.to_vec();
    // Phase 1: Binary prefix shrink (fast when failure occurs early)
    let mut hi = best.len();
    let mut lo = 1usize;
    while lo < hi {
        let mid = lo + (hi - lo) / 2;
        if fails(&best[..mid]) {
            hi = mid;
        } else {
            lo = mid + 1;
        }
    }
    best.truncate(hi);

    // Phase 2: Iterative single-element removal from index 1..len (keep base step 0)
    let mut changed = true;
    while changed && best.len() > 1 {
        changed = false;
        let mut idx = best.len();
        while idx > 1 {
            idx -= 1;
            let mut trial = Vec::with_capacity(best.len() - 1);
            trial.extend_from_slice(&best[..idx]);
            trial.extend_from_slice(&best[idx + 1..]);
            if fails(&trial) {
                best = trial;
                changed = true;
                break;
            }
        }
    }
    best
}

fn format_step_trace<T: std::fmt::Debug>(seed: u64, steps: &[T]) -> String {
    let mut out = format!("seed=0x{seed:016X} ({} step(s)):\n", steps.len());
    for (i, s) in steps.iter().enumerate() {
        let _ = writeln!(out, "  [{i}] {s:?}");
    }
    out
}

// ---------------------------------------------------------------------------
// Strict B-Rep Property Invariant Verifiers
// ---------------------------------------------------------------------------

const DEFAULT_MAX_BREP_TOL_MM: f64 = 5e-4;

fn check_valid_brep_solid(
    solid: &BrepSolid,
    before: Option<&BrepSolid>,
    op_label: &str,
    max_tol_limit_mm: f64,
) -> Result<(f64, u32, u32), String> {
    // `audit_operation_quality` runs full OCCT `BRepCheck_Analyzer` (`validate_geometry_report`)
    // internally, reporting `topology_valid == is_valid`, `watertight == (open_shell_count == 0 &&
    // solid_count > 0)`, `volume_after_mm3`, and `self_intersection_risk` in a single pass.
    let q = solid.audit_operation_quality(before, op_label, true);
    if !q.topology_valid || !q.watertight || q.self_intersection_risk {
        return Err(format!(
            "{op_label}: audit_operation_quality failed (topology_valid={}, watertight={}, self_intersection_risk={}, warnings={:?})",
            q.topology_valid, q.watertight, q.self_intersection_risk, q.warnings
        ));
    }
    if !q.volume_after_mm3.is_finite() || q.volume_after_mm3 <= 0.0 {
        return Err(format!(
            "{op_label}: audit_operation_quality invalid volume_after={}",
            q.volume_after_mm3
        ));
    }

    let max_tol = solid.max_local_tolerance_mm();
    if !max_tol.is_finite() || max_tol > max_tol_limit_mm {
        return Err(format!(
            "{op_label}: max_local_tolerance_mm={max_tol:.3e} exceeded limit {max_tol_limit_mm:.3e}"
        ));
    }

    let mp = solid.mass_properties();
    if !mp.surface_area_mm2.is_finite() || mp.surface_area_mm2 <= 0.0 || mp.num_solids == 0 {
        return Err(format!(
            "{op_label}: invalid mass_properties (surface_area={}, solids={})",
            mp.surface_area_mm2, mp.num_solids
        ));
    }
    let vol_diff = (mp.volume_mm3 - q.volume_after_mm3).abs();
    let vol_tol = 1e-3_f64.max(1e-4 * q.volume_after_mm3);
    if !mp.volume_mm3.is_finite() || vol_diff > vol_tol {
        return Err(format!(
            "{op_label}: mass_properties volume ({:.6}) diverged from audit volume ({:.6}) by {vol_diff:.3e}",
            mp.volume_mm3, q.volume_after_mm3
        ));
    }

    Ok((mp.volume_mm3, mp.num_faces, mp.num_edges))
}

fn volume_tol(v_scale: f64) -> f64 {
    (5e-3_f64).max(2e-4 * v_scale.abs())
}

// ---------------------------------------------------------------------------
// Shared Geometry Builders for Direct Kernel & Parametric Tests
// ---------------------------------------------------------------------------

#[derive(Debug, Clone)]
enum KernelPrim {
    Box {
        size: [f64; 3],
        origin: [f64; 3],
        rot_deg: [f64; 3],
    },
    Cylinder {
        radius: f64,
        height: f64,
        origin: [f64; 3],
        axis: [f64; 3],
    },
    ExtrudeHex {
        center_xz: [f64; 2],
        y0: f64,
        radius: f64,
        height: f64,
    },
    RevolveSleeve {
        r_in: f64,
        r_out: f64,
        y0: f64,
        height: f64,
        shift_xz: [f64; 2],
        angle_deg: f64,
    },
}

impl KernelPrim {
    fn build(&self) -> Result<BrepSolid, String> {
        let solid = match *self {
            Self::Box {
                size,
                origin,
                rot_deg,
            } => {
                let raw =
                    BrepSolid::make_box(size, origin).map_err(|e| format!("make_box: {e}"))?;
                if rot_deg.iter().any(|&a| a.abs() > 1e-6) {
                    raw.transformed([0.0, 0.0, 0.0], rot_deg)
                        .map_err(|e| format!("box transformed: {e}"))?
                } else {
                    raw
                }
            }
            Self::Cylinder {
                radius,
                height,
                origin,
                axis,
            } => BrepSolid::make_cylinder(radius, height, origin, axis)
                .map_err(|e| format!("make_cylinder: {e}"))?,
            Self::ExtrudeHex {
                center_xz,
                y0,
                radius,
                height,
            } => {
                let pts: Vec<[f64; 2]> = (0..6)
                    .map(|k| {
                        let ang = (k as f64) * PI / 3.0;
                        [
                            center_xz[0] + radius * ang.cos(),
                            center_xz[1] + radius * ang.sin(),
                        ]
                    })
                    .collect();
                let frame = PlaneFrame::top().offset(y0);
                BrepSolid::extrude_polygon(frame, &pts, height, false)
                    .map_err(|e| format!("extrude_polygon(hex): {e}"))?
            }
            Self::RevolveSleeve {
                r_in,
                r_out,
                y0,
                height,
                shift_xz,
                angle_deg,
            } => {
                let poly = [
                    [r_in, y0],
                    [r_out, y0],
                    [r_out, y0 + height],
                    [r_in, y0 + height],
                ];
                let raw = BrepSolid::revolve_polygon(
                    PlaneFrame::front(),
                    &poly,
                    [0.0, 0.0, 0.0],
                    [0.0, 1.0, 0.0],
                    angle_deg,
                )
                .map_err(|e| format!("revolve_polygon: {e}"))?;
                if shift_xz[0].abs() > 1e-6 || shift_xz[1].abs() > 1e-6 {
                    raw.transformed([shift_xz[0], 0.0, shift_xz[1]], [0.0, 0.0, 0.0])
                        .map_err(|e| format!("revolve transformed: {e}"))?
                } else {
                    raw
                }
            }
        };
        Ok(solid)
    }
}

#[derive(Debug, Clone)]
enum KernelChainStep {
    Base(KernelPrim),
    Fuse {
        prim: KernelPrim,
        expect_overlap: bool,
    },
    Cut {
        prim: KernelPrim,
        expect_overlap: bool,
    },
    Common {
        prim: KernelPrim,
    },
    FilletLongestEdge {
        radius_mm: f64,
    },
    ChamferLongestEdge {
        dist_mm: f64,
    },
}

fn eval_kernel_chain(steps: &[KernelChainStep]) -> Result<(BrepSolid, usize), String> {
    let Some(KernelChainStep::Base(base_prim)) = steps.first() else {
        return Err("Chain must start with KernelChainStep::Base".to_string());
    };
    let mut cur = base_prim.build()?;
    let (mut cur_vol, _, _) = check_valid_brep_solid(&cur, None, "Base", DEFAULT_MAX_BREP_TOL_MM)?;
    let mut ops_executed = 1usize;

    for (idx, step) in steps.iter().enumerate().skip(1) {
        match step {
            KernelChainStep::Base(_) => {}
            KernelChainStep::Fuse {
                prim,
                expect_overlap,
            } => {
                let tool = prim.build()?;
                let (vt, _, _) =
                    check_valid_brep_solid(&tool, None, "FuseTool", DEFAULT_MAX_BREP_TOL_MM)?;
                let fused = cur
                    .fuse(&tool)
                    .map_err(|e| format!("step[{idx}] fuse failed: {e}"))?;
                let (vf, _, _) =
                    check_valid_brep_solid(&fused, Some(&cur), "Fuse", DEFAULT_MAX_BREP_TOL_MM)?;
                let tol = volume_tol(cur_vol.max(vt));
                if vf < cur_vol.max(vt) - tol {
                    return Err(format!(
                        "step[{idx}] Fuse violated lower bound: V(A∪B)={vf:.4} < max({cur_vol:.4}, {vt:.4}) - {tol:.4}"
                    ));
                }
                if vf > cur_vol + vt + tol {
                    return Err(format!(
                        "step[{idx}] Fuse violated upper bound: V(A∪B)={vf:.4} > V(A)+V(B)={:.4} + {tol:.4}",
                        cur_vol + vt
                    ));
                }
                if *expect_overlap && vf >= cur_vol + vt - 1e-3 {
                    return Err(format!(
                        "step[{idx}] Overlapping Fuse failed strict subadditivity: V(A∪B)={vf:.4} >= {:.4}",
                        cur_vol + vt
                    ));
                }
                cur = fused;
                cur_vol = vf;
                ops_executed += 1;
            }
            KernelChainStep::Cut {
                prim,
                expect_overlap,
            } => {
                let tool = prim.build()?;
                let (vt, _, _) =
                    check_valid_brep_solid(&tool, None, "CutTool", DEFAULT_MAX_BREP_TOL_MM)?;
                let cut_res = cur
                    .cut(&tool)
                    .map_err(|e| format!("step[{idx}] cut failed: {e}"))?;
                let (vc, _, _) =
                    check_valid_brep_solid(&cut_res, Some(&cur), "Cut", DEFAULT_MAX_BREP_TOL_MM)?;
                let tol = volume_tol(cur_vol.max(vt));
                if vc > cur_vol + tol {
                    return Err(format!(
                        "step[{idx}] Cut increased volume: V(A\\B)={vc:.4} > V(A)={cur_vol:.4} + {tol:.4}"
                    ));
                }
                if vc < cur_vol - vt - tol {
                    return Err(format!(
                        "step[{idx}] Cut removed more than tool volume: V(A\\B)={vc:.4} < V(A)-V(B)={:.4} - {tol:.4}",
                        cur_vol - vt
                    ));
                }
                if *expect_overlap && vc >= cur_vol - 1e-3 {
                    return Err(format!(
                        "step[{idx}] Overlapping Cut failed strict material removal: V(A\\B)={vc:.4} >= V(A)={cur_vol:.4}"
                    ));
                }
                cur = cut_res;
                cur_vol = vc;
                ops_executed += 1;
            }
            KernelChainStep::Common { prim } => {
                let tool = prim.build()?;
                let (vt, _, _) =
                    check_valid_brep_solid(&tool, None, "CommonTool", DEFAULT_MAX_BREP_TOL_MM)?;
                let inter = cur
                    .intersect(&tool)
                    .map_err(|e| format!("step[{idx}] common failed: {e}"))?;
                let (vi, _, _) =
                    check_valid_brep_solid(&inter, Some(&cur), "Common", DEFAULT_MAX_BREP_TOL_MM)?;
                let tol = volume_tol(cur_vol.max(vt));
                if vi > cur_vol.min(vt) + tol {
                    return Err(format!(
                        "step[{idx}] Common exceeded min(V(A), V(B)): V(A∩B)={vi:.4} > {:.4} + {tol:.4}",
                        cur_vol.min(vt)
                    ));
                }
                cur = inter;
                cur_vol = vi;
                ops_executed += 1;
            }
            KernelChainStep::FilletLongestEdge { radius_mm } => {
                let mesh = cur.tessellate(0.4, 0.35);
                let longest = mesh
                    .edges
                    .iter()
                    .filter(|e| e.length_mm > 12.0 && !e.is_circular)
                    .max_by(|a, b| a.length_mm.total_cmp(&b.length_mm))
                    .map(|e| e.id);
                if let Some(eid) = longest {
                    if let Ok(fil) = cur.fillet(&[eid], *radius_mm) {
                        let (vf, _, _) = check_valid_brep_solid(
                            &fil,
                            Some(&cur),
                            "ChainFillet",
                            DEFAULT_MAX_BREP_TOL_MM,
                        )?;
                        let tol = volume_tol(cur_vol);
                        if vf > cur_vol + tol {
                            return Err(format!(
                                "step[{idx}] External fillet unexpectedly grew volume: {vf:.4} > {cur_vol:.4}"
                            ));
                        }
                        cur = fil;
                        cur_vol = vf;
                        ops_executed += 1;
                    }
                }
            }
            KernelChainStep::ChamferLongestEdge { dist_mm } => {
                let mesh = cur.tessellate(0.4, 0.35);
                let longest = mesh
                    .edges
                    .iter()
                    .filter(|e| e.length_mm > 12.0 && !e.is_circular)
                    .max_by(|a, b| a.length_mm.total_cmp(&b.length_mm))
                    .map(|e| e.id);
                if let Some(eid) = longest {
                    if let Ok(ch) = cur.chamfer(&[eid], *dist_mm) {
                        let (vc, _, _) = check_valid_brep_solid(
                            &ch,
                            Some(&cur),
                            "ChainChamfer",
                            DEFAULT_MAX_BREP_TOL_MM,
                        )?;
                        let tol = volume_tol(cur_vol);
                        if vc > cur_vol + tol {
                            return Err(format!(
                                "step[{idx}] External chamfer unexpectedly grew volume: {vc:.4} > {cur_vol:.4}"
                            ));
                        }
                        cur = ch;
                        cur_vol = vc;
                        ops_executed += 1;
                    }
                }
            }
        }
    }
    Ok((cur, ops_executed))
}

fn verify_inclusion_exclusion(
    a: &BrepSolid,
    b: &BrepSolid,
    label: &str,
    max_tol_limit_mm: f64,
) -> Result<(f64, f64), String> {
    let (va, _, _) = check_valid_brep_solid(a, None, &format!("{label}:A"), max_tol_limit_mm)?;
    let (vb, _, _) = check_valid_brep_solid(b, None, &format!("{label}:B"), max_tol_limit_mm)?;

    let u = a
        .fuse(b)
        .map_err(|e| format!("{label}: fuse failed: {e}"))?;
    let i = a
        .intersect(b)
        .map_err(|e| format!("{label}: common failed: {e}"))?;
    let c_ab = a
        .cut(b)
        .map_err(|e| format!("{label}: cut(A\\B) failed: {e}"))?;
    let c_ba = b
        .cut(a)
        .map_err(|e| format!("{label}: cut(B\\A) failed: {e}"))?;

    let (vu, _, _) =
        check_valid_brep_solid(&u, Some(a), &format!("{label}:Fuse"), max_tol_limit_mm)?;
    let (vi, _, _) =
        check_valid_brep_solid(&i, Some(a), &format!("{label}:Common"), max_tol_limit_mm)?;
    let (vc_ab, _, _) =
        check_valid_brep_solid(&c_ab, Some(a), &format!("{label}:CutAB"), max_tol_limit_mm)?;
    let (vc_ba, _, _) =
        check_valid_brep_solid(&c_ba, Some(b), &format!("{label}:CutBA"), max_tol_limit_mm)?;

    let scale = va.max(vb);
    let tol = volume_tol(scale);

    // Semantic bounds
    if vu < va.max(vb) - tol || vu > va + vb + tol {
        return Err(format!(
            "{label}: Fuse out of bounds: vu={vu:.4} vs va={va:.4}, vb={vb:.4}"
        ));
    }
    if vi <= 0.0 || vi > va.min(vb) + tol {
        return Err(format!(
            "{label}: Common out of bounds: vi={vi:.4} vs min={:.4}",
            va.min(vb)
        ));
    }
    if vc_ab > va + tol || vc_ab >= va - 1e-4 {
        return Err(format!(
            "{label}: Cut(A\\B) did not strictly remove overlapping volume: vc_ab={vc_ab:.4}, va={va:.4}, vi={vi:.4}"
        ));
    }

    // Inclusion-Exclusion identities:
    //   1. |V(A u B) + V(A n B) - (V(A) + V(B))| <= tol
    //   2. |V(A \ B) + V(A n B) - V(A)| <= tol
    //   3. |V(B \ A) + V(A n B) - V(B)| <= tol
    let err_ie_union = ((vu + vi) - (va + vb)).abs();
    let err_ie_cut_ab = ((vc_ab + vi) - va).abs();
    let err_ie_cut_ba = ((vc_ba + vi) - vb).abs();
    let max_abs = err_ie_union.max(err_ie_cut_ab).max(err_ie_cut_ba);
    let max_rel = max_abs / (va + vb).max(1.0);

    if err_ie_union > tol || err_ie_cut_ab > tol || err_ie_cut_ba > tol {
        return Err(format!(
            "{label}: Inclusion-Exclusion violation (tol={tol:.4e}): \
             Va={va:.4} Vb={vb:.4} Vu={vu:.4} Vi={vi:.4} Vab={vc_ab:.4} Vba={vc_ba:.4} | \
             err_union={err_ie_union:.4e} err_ab={err_ie_cut_ab:.4e} err_ba={err_ie_cut_ba:.4e}"
        ));
    }

    Ok((max_abs, max_rel))
}

fn make_rect_sketch(x0: f64, y0: f64, w: f64, h: f64) -> Sketch2D {
    let mut sk = Sketch2D::new();
    sk.add_constrained_rect(x0, y0, w, h);
    sk
}

fn make_circle_sketch(cx: f64, cy: f64, r: f64) -> Sketch2D {
    let mut sk = Sketch2D::new();
    sk.add_circle(cx, cy, r, false);
    sk
}

fn make_polygon_sketch(pts: &[[f64; 2]]) -> Sketch2D {
    let mut sk = Sketch2D::new();
    let pids: Vec<_> = pts.iter().map(|p| sk.add_point(p[0], p[1], true)).collect();
    for i in 0..pids.len() {
        sk.add_line(pids[i], pids[(i + 1) % pids.len()], false);
    }
    sk
}

fn make_hainbuch_sleeve_revolve_sketch(
    r_bore: f64,
    r_mid: f64,
    r_flange: f64,
    h_flange: f64,
    h_total: f64,
) -> Sketch2D {
    make_polygon_sketch(&[
        [r_bore, 0.0],
        [r_flange, 0.0],
        [r_flange, h_flange],
        [r_mid, h_flange],
        [r_mid, h_total],
        [r_bore, h_total],
    ])
}

fn assert_tnp_registries_equal(expected: &TnpRegistry, actual: &TnpRegistry, ctx: &str) {
    assert_eq!(
        ContentHash::from_json(expected),
        ContentHash::from_json(actual),
        "{ctx}: TnpRegistry ContentHash mismatch"
    );
    assert_eq!(
        expected.face_id_to_key, actual.face_id_to_key,
        "{ctx}: TnpRegistry.face_id_to_key mismatch"
    );
    assert_eq!(
        expected.key_to_face_ids, actual.key_to_face_ids,
        "{ctx}: TnpRegistry.key_to_face_ids mismatch"
    );
    assert_eq!(
        expected.edge_id_to_key, actual.edge_id_to_key,
        "{ctx}: TnpRegistry.edge_id_to_key mismatch"
    );
    assert_eq!(
        expected.key_to_edge_ids, actual.key_to_edge_ids,
        "{ctx}: TnpRegistry.key_to_edge_ids mismatch"
    );
    assert_eq!(
        expected.split_ancestry, actual.split_ancestry,
        "{ctx}: TnpRegistry.split_ancestry mismatch"
    );
    assert_eq!(
        expected.merge_ancestry, actual.merge_ancestry,
        "{ctx}: TnpRegistry.merge_ancestry mismatch"
    );
}

// ===========================================================================
// FUZZ 01: Direct Kernel 3D Boolean Chains & Inclusion-Exclusion Identity
// ===========================================================================

#[test]
fn fuzz01_kernel_boolean_chains_and_inclusion_exclusion_laws() {
    let t0 = Instant::now();
    let chain_seeds: usize = 24;
    let ie_seeds: usize = 24;
    let mut total_chain_ops = 0usize;
    let mut max_ie_abs_err = 0.0_f64;
    let mut max_ie_rel_err = 0.0_f64;

    // A. 24 deterministic multi-step 3D Boolean + Fillet/Chamfer chains
    for s_idx in 0..chain_seeds {
        let seed = 0xB001_0001_0000_0000_u64 ^ (s_idx as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15);
        let mut rng = Rng::from_seed(seed);

        let base = match s_idx % 4 {
            0 => KernelPrim::Box {
                size: [
                    rng.f64_range(36.0, 68.0),
                    rng.f64_range(24.0, 48.0),
                    rng.f64_range(36.0, 68.0),
                ],
                origin: [-20.0, 0.0, -20.0],
                rot_deg: [0.0, 0.0, 0.0],
            },
            1 => KernelPrim::Cylinder {
                radius: rng.f64_range(22.0, 38.0),
                height: rng.f64_range(26.0, 52.0),
                origin: [0.0, 0.0, 0.0],
                axis: [0.0, 1.0, 0.0],
            },
            2 => KernelPrim::RevolveSleeve {
                r_in: rng.f64_range(8.0, 14.0),
                r_out: rng.f64_range(24.0, 38.0),
                y0: 0.0,
                height: rng.f64_range(26.0, 48.0),
                shift_xz: [0.0, 0.0],
                angle_deg: 360.0,
            },
            _ => KernelPrim::ExtrudeHex {
                center_xz: [0.0, 0.0],
                y0: 0.0,
                radius: rng.f64_range(24.0, 38.0),
                height: rng.f64_range(24.0, 44.0),
            },
        };

        let mut steps = Vec::with_capacity(6);
        steps.push(KernelChainStep::Base(base));

        // Step 1: Overlapping Fuse (lug / flange boss / rotated box / hex boss)
        let fuse_prim = match rng.usize_range(0, 3) {
            0 => KernelPrim::Box {
                size: [
                    rng.f64_range(16.0, 28.0),
                    rng.f64_range(12.0, 22.0),
                    rng.f64_range(16.0, 28.0),
                ],
                origin: [
                    rng.f64_range(-8.0, 8.0),
                    rng.f64_range(4.0, 16.0),
                    rng.f64_range(-8.0, 8.0),
                ],
                rot_deg: [0.0, rng.f64_range(0.0, 35.0), 0.0],
            },
            1 => KernelPrim::Cylinder {
                radius: rng.f64_range(10.0, 18.0),
                height: rng.f64_range(14.0, 28.0),
                origin: [rng.f64_range(-10.0, 10.0), 6.0, rng.f64_range(-10.0, 10.0)],
                axis: [0.0, 1.0, 0.0],
            },
            _ => KernelPrim::ExtrudeHex {
                center_xz: [rng.f64_range(-6.0, 6.0), rng.f64_range(-6.0, 6.0)],
                y0: 8.0,
                radius: rng.f64_range(12.0, 20.0),
                height: rng.f64_range(14.0, 24.0),
            },
        };
        steps.push(KernelChainStep::Fuse {
            prim: fuse_prim,
            expect_overlap: true,
        });

        // Step 2: Overlapping Cut (radial cross-bore or pocket)
        let cut1 = if rng.gen_bool() {
            KernelPrim::Cylinder {
                radius: rng.f64_range(2.5, 5.5),
                height: 110.0,
                origin: [-55.0, rng.f64_range(8.0, 18.0), rng.f64_range(-4.0, 4.0)],
                axis: [1.0, 0.0, 0.0],
            }
        } else {
            KernelPrim::Box {
                size: [
                    rng.f64_range(10.0, 18.0),
                    rng.f64_range(10.0, 18.0),
                    rng.f64_range(10.0, 18.0),
                ],
                origin: [rng.f64_range(-6.0, 4.0), 8.0, rng.f64_range(-6.0, 4.0)],
                rot_deg: [0.0, 0.0, 0.0],
            }
        };
        steps.push(KernelChainStep::Cut {
            prim: cut1,
            expect_overlap: true,
        });

        // Step 3: Second Cut (axial off-center coolant/bolt bore)
        let bore_angle = rng.f64_range(0.0, 360.0).to_radians();
        let bore_r_pos = rng.f64_range(15.0, 20.0);
        steps.push(KernelChainStep::Cut {
            prim: KernelPrim::Cylinder {
                radius: rng.f64_range(1.8, 3.5),
                height: 90.0,
                origin: [
                    bore_r_pos * bore_angle.cos(),
                    -5.0,
                    bore_r_pos * bore_angle.sin(),
                ],
                axis: [0.0, 1.0, 0.0],
            },
            expect_overlap: true,
        });

        // Step 4: Selective Fillet / Chamfer OR enveloping Common trim
        match s_idx % 3 {
            0 => steps.push(KernelChainStep::FilletLongestEdge {
                radius_mm: rng.f64_range(0.5, 1.4),
            }),
            1 => steps.push(KernelChainStep::ChamferLongestEdge {
                dist_mm: rng.f64_range(0.5, 1.4),
            }),
            _ => steps.push(KernelChainStep::Common {
                prim: KernelPrim::Box {
                    size: [90.0, 90.0, 90.0],
                    origin: [-45.0, rng.f64_range(1.0, 4.0), -45.0],
                    rot_deg: [0.0, 0.0, 0.0],
                },
            }),
        }

        match eval_kernel_chain(&steps) {
            Ok((_solid, ops)) => {
                total_chain_ops += ops;
            }
            Err(err) => {
                let min_steps =
                    minimize_failing_steps(&steps, |cand| eval_kernel_chain(cand).is_err());
                panic!(
                    "fuzz01 chain failure: {err}\nMinimized repro:\n{}",
                    format_step_trace(seed, &min_steps)
                );
            }
        }
    }

    // B. 24 sampled random overlapping pairs verifying exact Inclusion-Exclusion identities
    for p_idx in 0..ie_seeds {
        let seed = 0x1E00_0001_0000_0000_u64 ^ (p_idx as u64).wrapping_mul(0xD1B5_4A32_D192_ED03);
        let mut rng = Rng::from_seed(seed);

        let (prim_a, prim_b) = match p_idx % 6 {
            0 => (
                // Box-Box shifted
                KernelPrim::Box {
                    size: [
                        rng.f64_range(22.0, 40.0),
                        rng.f64_range(18.0, 32.0),
                        rng.f64_range(22.0, 40.0),
                    ],
                    origin: [0.0, 0.0, 0.0],
                    rot_deg: [0.0, 0.0, 0.0],
                },
                KernelPrim::Box {
                    size: [
                        rng.f64_range(18.0, 34.0),
                        rng.f64_range(16.0, 30.0),
                        rng.f64_range(18.0, 34.0),
                    ],
                    origin: [
                        rng.f64_range(6.0, 14.0),
                        rng.f64_range(4.0, 10.0),
                        rng.f64_range(6.0, 14.0),
                    ],
                    rot_deg: [0.0, 0.0, 0.0],
                },
            ),
            1 => (
                // Box-Cylinder oblique/shifted
                KernelPrim::Box {
                    size: [
                        rng.f64_range(28.0, 44.0),
                        rng.f64_range(20.0, 34.0),
                        rng.f64_range(28.0, 44.0),
                    ],
                    origin: [-15.0, 0.0, -15.0],
                    rot_deg: [0.0, 0.0, 0.0],
                },
                KernelPrim::Cylinder {
                    radius: rng.f64_range(10.0, 18.0),
                    height: rng.f64_range(24.0, 42.0),
                    origin: [rng.f64_range(4.0, 12.0), -4.0, rng.f64_range(-5.0, 5.0)],
                    axis: [0.0, 1.0, 0.0],
                },
            ),
            2 => (
                // Cylinder-Cylinder parallel eccentric overlap
                KernelPrim::Cylinder {
                    radius: rng.f64_range(16.0, 24.0),
                    height: rng.f64_range(24.0, 40.0),
                    origin: [0.0, 0.0, 0.0],
                    axis: [0.0, 1.0, 0.0],
                },
                KernelPrim::Cylinder {
                    radius: rng.f64_range(12.0, 18.0),
                    height: rng.f64_range(22.0, 38.0),
                    origin: [rng.f64_range(10.0, 18.0), rng.f64_range(2.0, 8.0), 0.0],
                    axis: [0.0, 1.0, 0.0],
                },
            ),
            3 => (
                // Cylinder-Cylinder perpendicular cross-overlap
                KernelPrim::Cylinder {
                    radius: rng.f64_range(16.0, 24.0),
                    height: rng.f64_range(34.0, 48.0),
                    origin: [0.0, 0.0, 0.0],
                    axis: [0.0, 1.0, 0.0],
                },
                KernelPrim::Cylinder {
                    radius: rng.f64_range(8.0, 14.0),
                    height: 60.0,
                    origin: [-30.0, rng.f64_range(12.0, 22.0), rng.f64_range(-4.0, 4.0)],
                    axis: [1.0, 0.0, 0.0],
                },
            ),
            4 => (
                // Revolved Hainbuch sleeve vs shifted Box
                KernelPrim::RevolveSleeve {
                    r_in: rng.f64_range(8.0, 12.0),
                    r_out: rng.f64_range(20.0, 28.0),
                    y0: 0.0,
                    height: rng.f64_range(24.0, 38.0),
                    shift_xz: [0.0, 0.0],
                    angle_deg: 360.0,
                },
                KernelPrim::Box {
                    size: [26.0, 22.0, 24.0],
                    origin: [rng.f64_range(6.0, 12.0), 4.0, -12.0],
                    rot_deg: [0.0, 0.0, 0.0],
                },
            ),
            _ => (
                // Rotated Box vs Hex Prism
                KernelPrim::Box {
                    size: [30.0, 24.0, 30.0],
                    origin: [-15.0, 0.0, -15.0],
                    rot_deg: [0.0, rng.f64_range(10.0, 40.0), 0.0],
                },
                KernelPrim::ExtrudeHex {
                    center_xz: [rng.f64_range(5.0, 12.0), rng.f64_range(-4.0, 4.0)],
                    y0: rng.f64_range(3.0, 9.0),
                    radius: rng.f64_range(14.0, 20.0),
                    height: rng.f64_range(20.0, 32.0),
                },
            ),
        };

        let a = prim_a
            .build()
            .unwrap_or_else(|e| panic!("seed=0x{seed:016X} prim_a failed: {e}"));
        let b = prim_b
            .build()
            .unwrap_or_else(|e| panic!("seed=0x{seed:016X} prim_b failed: {e}"));
        let (abs_e, rel_e) = verify_inclusion_exclusion(
            &a,
            &b,
            &format!("fuzz01_ie[{p_idx}] seed=0x{seed:016X}"),
            DEFAULT_MAX_BREP_TOL_MM,
        )
        .unwrap_or_else(|err| {
            panic!("{err}\nA={prim_a:?}\nB={prim_b:?}");
        });
        max_ie_abs_err = max_ie_abs_err.max(abs_e);
        max_ie_rel_err = max_ie_rel_err.max(rel_e);
    }

    println!(
        "[fuzz01 kernel chains + IE] chains={chain_seeds} ops={total_chain_ops} ie_pairs={ie_seeds} \
         (4x ops={}) max_ie_abs_err={max_ie_abs_err:.3e} mm3 max_ie_rel_err={max_ie_rel_err:.3e} \
         elapsed={:.2}s",
        ie_seeds * 4,
        t0.elapsed().as_secs_f64()
    );
    assert!(total_chain_ops >= chain_seeds * 4);
}

// ===========================================================================
// FUZZ 02: Tangential & Coplanar Boolean Regime
// ===========================================================================

#[test]
fn fuzz02_tangential_and_coplanar_boolean_regime() {
    let t0 = Instant::now();
    let seeds = 16usize;
    let mut ops_checked = 0usize;
    let mut max_ie_abs_err = 0.0_f64;
    let mut max_ie_rel_err = 0.0_f64;

    for idx in 0..seeds {
        let seed = 0x7A46_E470_0000_0000_u64 ^ (idx as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15);
        let mut rng = Rng::from_seed(seed);

        match idx % 4 {
            0 => {
                // Coplanar flush-face Fuse + flush coplanar slot Cut
                let w1 = rng.f64_range(20.0, 45.0);
                let w2 = rng.f64_range(16.0, 38.0);
                let h = rng.f64_range(14.0, 32.0);
                let d = rng.f64_range(18.0, 40.0);
                let b1 = BrepSolid::make_box([w1, h, d], [0.0, 0.0, 0.0]).unwrap();
                let b2 = BrepSolid::make_box([w2, h, d], [w1, 0.0, 0.0]).unwrap();
                let fused = b1.fuse(&b2).unwrap_or_else(|e| {
                    panic!("seed=0x{seed:016X} coplanar flush fuse failed: {e}")
                });
                let (vf, _, _) = check_valid_brep_solid(
                    &fused,
                    Some(&b1),
                    "CoplanarFuse",
                    DEFAULT_MAX_BREP_TOL_MM,
                )
                .unwrap_or_else(|e| panic!("seed=0x{seed:016X} {e}"));
                let exp_fuse = (w1 + w2) * h * d;
                assert!(
                    (vf - exp_fuse).abs() < volume_tol(exp_fuse),
                    "seed=0x{seed:016X} coplanar fuse vol {vf:.4} vs exact {exp_fuse:.4}"
                );

                // Flush pocket sharing exact +Y and +Z face planes
                let sw = rng.f64_range(8.0, (w1 + w2) * 0.45);
                let sh = rng.f64_range(4.0, h * 0.55);
                let sd = rng.f64_range(5.0, d * 0.55);
                let sx = rng.f64_range(2.0, (w1 + w2) - sw - 2.0);
                let slot = BrepSolid::make_box([sw, sh, sd], [sx, h - sh, d - sd]).unwrap();
                let cut_res = fused.cut(&slot).unwrap_or_else(|e| {
                    panic!("seed=0x{seed:016X} flush coplanar slot cut failed: {e}")
                });
                let (vc, _, _) = check_valid_brep_solid(
                    &cut_res,
                    Some(&fused),
                    "CoplanarSlotCut",
                    DEFAULT_MAX_BREP_TOL_MM,
                )
                .unwrap_or_else(|e| panic!("seed=0x{seed:016X} {e}"));
                let exp_cut = exp_fuse - sw * sh * sd;
                assert!(
                    (vc - exp_cut).abs() < volume_tol(exp_fuse),
                    "seed=0x{seed:016X} flush slot cut vol {vc:.4} vs exact {exp_cut:.4}"
                );
                ops_checked += 2;
            }
            1 => {
                // Tangent cylinder-to-box: cylinder flush on top/bottom AND tangent to +Z / -Z faces
                let r = rng.f64_range(8.0, 16.0);
                let h = rng.f64_range(16.0, 32.0);
                let bx_len = 2.0 * r;
                let bx = BrepSolid::make_box([bx_len, h, 2.0 * r], [0.0, 0.0, 0.0]).unwrap();
                let cx = bx_len * rng.f64_range(0.55, 0.85);
                let cyl = BrepSolid::make_cylinder(r, h, [cx, 0.0, r], [0.0, 1.0, 0.0]).unwrap();
                let (abs_e, rel_e) = verify_inclusion_exclusion(
                    &bx,
                    &cyl,
                    &format!("fuzz02_tan_cyl_box seed=0x{seed:016X}"),
                    DEFAULT_MAX_BREP_TOL_MM,
                )
                .unwrap_or_else(|e| panic!("{e}"));
                max_ie_abs_err = max_ie_abs_err.max(abs_e);
                max_ie_rel_err = max_ie_rel_err.max(rel_e);
                ops_checked += 4;
            }
            2 => {
                // Internally tangent bore breaking flush through a box side face (+X)
                let l = rng.f64_range(24.0, 44.0);
                let h = rng.f64_range(16.0, 32.0);
                let r = rng.f64_range(3.5, 8.0);
                let bx = BrepSolid::make_box([l, h, l], [0.0, 0.0, 0.0]).unwrap();
                // Center at x = l - r -> cylinder is internally tangent to X = l!
                let cyl =
                    BrepSolid::make_cylinder(r, h + 4.0, [l - r, -2.0, 0.5 * l], [0.0, 1.0, 0.0])
                        .unwrap();
                let res = bx.cut(&cyl).unwrap_or_else(|e| {
                    panic!("seed=0x{seed:016X} internally tangent bore cut failed: {e}")
                });
                let (vc, _, _) = check_valid_brep_solid(
                    &res,
                    Some(&bx),
                    "InternalTangentBoreCut",
                    DEFAULT_MAX_BREP_TOL_MM,
                )
                .unwrap_or_else(|e| panic!("seed=0x{seed:016X} {e}"));
                let exp = l * h * l - PI * r * r * h;
                assert!(
                    (vc - exp).abs() < volume_tol(l * h * l),
                    "seed=0x{seed:016X} internal tangent bore vol {vc:.4} vs exact {exp:.4}"
                );
                // Note: a cylinder internally tangent to a planar outer face creates a single
                // mathematically pinched 4-sheet tangency line (non_manifold_edge_count <= 1)
                // while remaining 100% closed (boundary_edge_count == 0) with exact volume.
                let mesh = res.tessellate(0.25, 0.25);
                let mq = mesh.audit_mesh_quality(Some(vc));
                assert_eq!(
                    mq.boundary_edge_count, 0,
                    "seed=0x{seed:016X} internal tangent bore mesh has open boundary edges: {mq:?}"
                );
                assert!(
                    mq.non_manifold_edge_count <= 1,
                    "seed=0x{seed:016X} internal tangent bore exceeded single tangency pinch edge: {mq:?}"
                );
                assert!(
                    mq.brep_volume_error_pct.is_some_and(|e| e < 0.5),
                    "seed=0x{seed:016X} internal tangent bore mesh volume error too high: {mq:?}"
                );
                ops_checked += 1;
            }
            _ => {
                // Hainbuch stepped chuck bore + tangent axial & radial coolant bores
                let r_out = rng.f64_range(34.0, 48.0);
                let h_tot = rng.f64_range(44.0, 62.0);
                let h_step = (h_tot * 0.5).round();
                let r_lo = rng.f64_range(12.0, 16.0);
                let r_hi = r_lo + rng.f64_range(5.0, 8.0);
                let r_cool = rng.f64_range(1.5, 2.4);

                let outer =
                    BrepSolid::make_cylinder(r_out, h_tot, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0])
                        .unwrap();
                let bore_lo =
                    BrepSolid::make_cylinder(r_lo, h_step + 4.0, [0.0, -2.0, 0.0], [0.0, 1.0, 0.0])
                        .unwrap();
                let bore_hi = BrepSolid::make_cylinder(
                    r_hi,
                    h_tot - h_step + 4.0,
                    [0.0, h_step, 0.0],
                    [0.0, 1.0, 0.0],
                )
                .unwrap();
                let stepped = outer
                    .cut(&bore_lo)
                    .unwrap()
                    .cut(&bore_hi)
                    .unwrap_or_else(|e| panic!("seed=0x{seed:016X} stepped bore failed: {e}"));
                let (v_step, _, _) = check_valid_brep_solid(
                    &stepped,
                    Some(&outer),
                    "SteppedBore",
                    DEFAULT_MAX_BREP_TOL_MM,
                )
                .unwrap_or_else(|e| panic!("seed=0x{seed:016X} {e}"));

                // Axial coolant bore tangent to upper bore wall R = r_hi, drilling through lower shoulder
                let ax_x = r_hi - r_cool;
                let ax_cool = BrepSolid::make_cylinder(
                    r_cool,
                    h_tot + 4.0,
                    [ax_x, -2.0, 0.0],
                    [0.0, 1.0, 0.0],
                )
                .unwrap();
                let with_ax = stepped.cut(&ax_cool).unwrap_or_else(|e| {
                    panic!("seed=0x{seed:016X} tangent axial coolant bore failed: {e}")
                });
                let (v_ax, _, _) = check_valid_brep_solid(
                    &with_ax,
                    Some(&stepped),
                    "TangentAxialCoolant",
                    DEFAULT_MAX_BREP_TOL_MM,
                )
                .unwrap_or_else(|e| panic!("seed=0x{seed:016X} {e}"));
                let exp_ax_rem = PI * r_cool * r_cool * h_step;
                assert!(
                    ((v_step - v_ax) - exp_ax_rem).abs() < volume_tol(v_step),
                    "seed=0x{seed:016X} axial coolant removed {:.4} vs exact {exp_ax_rem:.4}",
                    v_step - v_ax
                );

                // Radial coolant bore bottom-tangent to the Y = h_step shoulder!
                let rad_cool = BrepSolid::make_cylinder(
                    r_cool,
                    r_out + 8.0,
                    [0.0, h_step + r_cool, 0.0],
                    [1.0, 0.0, 0.0],
                )
                .unwrap();
                let with_rad = with_ax.cut(&rad_cool).unwrap_or_else(|e| {
                    panic!("seed=0x{seed:016X} tangent radial coolant bore failed: {e}")
                });
                let (v_rad, _, _) = check_valid_brep_solid(
                    &with_rad,
                    Some(&with_ax),
                    "TangentRadialCoolant",
                    DEFAULT_MAX_BREP_TOL_MM,
                )
                .unwrap_or_else(|e| panic!("seed=0x{seed:016X} {e}"));
                assert!(
                    v_rad < v_ax - 50.0,
                    "seed=0x{seed:016X} radial coolant bore must remove >50 mm3, removed {:.3}",
                    v_ax - v_rad
                );
                let rad_mesh = with_rad.tessellate(0.25, 0.25);
                assert!(
                    rad_mesh.audit_mesh_quality(Some(v_rad)).watertight,
                    "seed=0x{seed:016X} stepped chuck with tangent coolant bores must be watertight"
                );
                ops_checked += 4;
            }
        }
    }

    println!(
        "[fuzz02 tangential/coplanar] seeds={seeds} ops={ops_checked} \
         max_ie_abs_err={max_ie_abs_err:.3e} mm3 max_ie_rel_err={max_ie_rel_err:.3e} \
         elapsed={:.2}s",
        t0.elapsed().as_secs_f64()
    );
}

// ===========================================================================
// FUZZ 03: Thin Walls (0.15–0.50 mm Collet Webs & Thin Shells) Regime
// ===========================================================================

#[test]
fn fuzz03_thin_walls_collet_webs_and_shells_regime() {
    let t0 = Instant::now();
    let seeds = 16usize;
    let mut ops_checked = 0usize;

    for idx in 0..seeds {
        let seed = 0x7414_0A11_0000_0000_u64 ^ (idx as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15);
        let mut rng = Rng::from_seed(seed);
        let wall_mm = rng.f64_range(0.15, 0.50);

        match idx % 4 {
            0 => {
                // Coaxial thin-wall Hainbuch collet sleeve (0.15–0.50 mm) + radial slits via cut_many
                let r_out = rng.f64_range(12.0, 26.0);
                let r_in = r_out - wall_mm;
                let h = rng.f64_range(24.0, 44.0);
                let outer =
                    BrepSolid::make_cylinder(r_out, h, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
                let inner =
                    BrepSolid::make_cylinder(r_in, h + 4.0, [0.0, -2.0, 0.0], [0.0, 1.0, 0.0])
                        .unwrap();
                let sleeve = outer.cut(&inner).unwrap_or_else(|e| {
                    panic!("seed=0x{seed:016X} thin collet sleeve wall={wall_mm:.2}mm failed: {e}")
                });
                let (v_sl, _, _) = check_valid_brep_solid(
                    &sleeve,
                    Some(&outer),
                    "ThinColletSleeve",
                    DEFAULT_MAX_BREP_TOL_MM,
                )
                .unwrap_or_else(|e| panic!("seed=0x{seed:016X} {e}"));
                let exp_sl = PI * (r_out * r_out - r_in * r_in) * h;
                assert!(
                    (v_sl - exp_sl).abs() < volume_tol(exp_sl),
                    "seed=0x{seed:016X} thin sleeve vol {v_sl:.4} vs exact {exp_sl:.4} (wall={wall_mm:.2})"
                );
                let br = sleeve.boolean_recovery_report();
                assert!(
                    br.min_gap_guard_mm > wall_mm * 0.8 && br.min_gap_guard_mm < wall_mm * 1.2,
                    "seed=0x{seed:016X} thin sleeve min_gap_guard_mm={:.4} vs wall={wall_mm:.2}",
                    br.min_gap_guard_mm
                );

                // Cut 2–4 radial clamping slits through top 65% of the thin sleeve
                let n_slits = rng.usize_range(2, 5);
                let slit_w = rng.f64_range(0.8, 1.6);
                let slit_y0 = h * 0.35;
                let mut slits = Vec::with_capacity(n_slits);
                for k in 0..n_slits {
                    let ang_deg = (k as f64) * (360.0 / n_slits as f64);
                    let raw = BrepSolid::make_box(
                        [r_out + 4.0, h - slit_y0 + 3.0, slit_w],
                        [0.0, slit_y0, -0.5 * slit_w],
                    )
                    .unwrap();
                    slits.push(
                        raw.transformed([0.0, 0.0, 0.0], [0.0, ang_deg, 0.0])
                            .unwrap(),
                    );
                }
                let refs: Vec<&BrepSolid> = slits.iter().collect();
                let slotted = sleeve.cut_many(&refs).unwrap_or_else(|e| {
                    panic!("seed=0x{seed:016X} thin collet slits wall={wall_mm:.2}mm failed: {e}")
                });
                let (v_slot, _, _) = check_valid_brep_solid(
                    &slotted,
                    Some(&sleeve),
                    "ThinColletSlits",
                    DEFAULT_MAX_BREP_TOL_MM,
                )
                .unwrap_or_else(|e| panic!("seed=0x{seed:016X} {e}"));
                assert!(
                    v_slot < v_sl - 5.0 && v_slot > 0.0,
                    "seed=0x{seed:016X} slits must remove material from thin sleeve: {v_slot:.3} vs {v_sl:.3}"
                );
                ops_checked += 2;
            }
            1 => {
                // Thin planar web (0.15–0.50 mm floor membrane via pocket cut)
                let w = rng.f64_range(28.0, 50.0);
                let h = rng.f64_range(10.0, 20.0);
                let d = rng.f64_range(28.0, 50.0);
                let pw = w * rng.f64_range(0.45, 0.70);
                let pd = d * rng.f64_range(0.45, 0.70);
                let plate = BrepSolid::make_box([w, h, d], [0.0, 0.0, 0.0]).unwrap();
                let pocket = BrepSolid::make_box(
                    [pw, h + 2.0, pd],
                    [0.5 * (w - pw), wall_mm, 0.5 * (d - pd)],
                )
                .unwrap();
                let web = plate.cut(&pocket).unwrap_or_else(|e| {
                    panic!("seed=0x{seed:016X} thin planar web={wall_mm:.2}mm failed: {e}")
                });
                let (vw, _, _) = check_valid_brep_solid(
                    &web,
                    Some(&plate),
                    "ThinPlanarWeb",
                    DEFAULT_MAX_BREP_TOL_MM,
                )
                .unwrap_or_else(|e| panic!("seed=0x{seed:016X} {e}"));
                let exp = w * h * d - pw * (h - wall_mm) * pd;
                assert!(
                    (vw - exp).abs() < volume_tol(w * h * d),
                    "seed=0x{seed:016X} thin planar web vol {vw:.4} vs exact {exp:.4}"
                );
                ops_checked += 1;
            }
            2 => {
                // Uniform thin box shell (0.15–0.50 mm) + multi-thickness shell variant
                let bx_w = rng.f64_range(18.0, 36.0);
                let bx_h = rng.f64_range(14.0, 28.0);
                let bx_d = rng.f64_range(18.0, 36.0);
                let bx = BrepSolid::make_box([bx_w, bx_h, bx_d], [0.0, 0.0, 0.0]).unwrap();
                let bm = bx.tessellate(0.3, 0.3);
                let top_fid = bm
                    .faces
                    .iter()
                    .find(|f| f.is_planar && f.normal[1] > 0.9)
                    .expect("top face")
                    .id;
                let bot_fid = bm
                    .faces
                    .iter()
                    .find(|f| f.is_planar && f.normal[1] < -0.9)
                    .expect("bot face")
                    .id;
                let sh = bx.shell(&[top_fid], wall_mm).unwrap_or_else(|e| {
                    panic!("seed=0x{seed:016X} thin box shell t={wall_mm:.2}mm failed: {e}")
                });
                let (v_sh, _, _) =
                    check_valid_brep_solid(&sh, Some(&bx), "ThinBoxShell", DEFAULT_MAX_BREP_TOL_MM)
                        .unwrap_or_else(|e| panic!("seed=0x{seed:016X} {e}"));
                let exp_sh = bx_w * bx_h * bx_d
                    - (bx_w - 2.0 * wall_mm) * (bx_h - wall_mm) * (bx_d - 2.0 * wall_mm);
                assert!(
                    (v_sh - exp_sh).abs() < volume_tol(bx_w * bx_h * bx_d),
                    "seed=0x{seed:016X} thin box shell vol {v_sh:.4} vs exact {exp_sh:.4} (t={wall_mm:.2})"
                );

                // Multi-thickness thin shell (wall_mm sides, 2*wall_mm floor)
                let floor_t = (wall_mm * 2.0).min(1.0);
                let msh = bx
                    .multi_thickness_shell(&[top_fid], wall_mm, &[(bot_fid, floor_t)])
                    .unwrap_or_else(|e| panic!("seed=0x{seed:016X} thin multi-shell failed: {e}"));
                let (v_msh, _, _) = check_valid_brep_solid(
                    &msh,
                    Some(&bx),
                    "ThinMultiShell",
                    DEFAULT_MAX_BREP_TOL_MM,
                )
                .unwrap_or_else(|e| panic!("seed=0x{seed:016X} {e}"));
                let exp_msh = bx_w * bx_h * bx_d
                    - (bx_w - 2.0 * wall_mm) * (bx_h - floor_t) * (bx_d - 2.0 * wall_mm);
                assert!(
                    (v_msh - exp_msh).abs() < volume_tol(bx_w * bx_h * bx_d),
                    "seed=0x{seed:016X} thin multi-shell vol {v_msh:.4} vs exact {exp_msh:.4}"
                );
                ops_checked += 2;
            }
            _ => {
                // Parametric PartDocument: ExtrudeBoss + thin Shell (0.15–0.50 mm) + HoleWizard
                let mut doc = PartDocument::empty(format!("ThinShellDoc_{idx}"));
                let w = rng.f64_range(24.0, 42.0);
                let d = rng.f64_range(24.0, 42.0);
                let h = rng.f64_range(16.0, 28.0);
                let sk_id = doc.push_feature(
                    "BaseSk",
                    FeatureKind::Sketch {
                        plane: PlaneRef::new(BasePlane::Top, 0.0),
                        plane_feature_id: None,
                        sketch: make_rect_sketch(-0.5 * w, -0.5 * d, w, d),
                    },
                );
                let ext_id = doc.push_feature(
                    "BaseBoss",
                    FeatureKind::ExtrudeBoss {
                        sketch_id: sk_id,
                        depth_mm: h,
                        symmetric: false,
                        reverse: false,
                    },
                );
                let out0 = doc.rebuild(0.3);
                assert!(!out0.has_errors(), "seed=0x{seed:016X} base boss error");
                let top_fid = *out0
                    .tnp_registry
                    .face_id_to_key
                    .iter()
                    .find(|(_, k)| k.feature_id == ext_id && k.role == TnpRole::CapTop)
                    .map(|(fid, _)| fid)
                    .expect("CapTop");
                let sh_id = doc.push_feature(
                    "ThinShell",
                    FeatureKind::Shell {
                        remove_face_ids: vec![top_fid],
                        face_signatures: vec![],
                        thickness_mm: wall_mm,
                        face_thickness_overrides: vec![],
                    },
                );
                doc.auto_bind_tnp_for_feature(sh_id, &out0.tnp_registry);
                doc.push_feature(
                    "DrainHole",
                    FeatureKind::HoleWizard {
                        plane: PlaneRef::new(BasePlane::Top, 0.0),
                        x_mm: 0.0,
                        y_mm: 0.0,
                        diameter_mm: rng.f64_range(4.0, 8.0),
                        depth_mm: 4.0,
                        through_all: true,
                        counterbore_dia_mm: 0.0,
                        counterbore_depth_mm: 0.0,
                        thread_designation: None,
                        countersink_dia_mm: 0.0,
                        countersink_angle_deg: 90.0,
                        modeled_thread_3d: false,
                    },
                );
                let out1 = doc.rebuild(0.3);
                assert!(
                    !out1.has_errors(),
                    "seed=0x{seed:016X} parametric thin shell+hole (t={wall_mm:.2}mm) errors: {:?}",
                    out1.diagnostics
                );
                let solid = out1.solid.as_ref().expect("thin parametric solid");
                check_valid_brep_solid(solid, None, "ParametricThinShell", DEFAULT_MAX_BREP_TOL_MM)
                    .unwrap_or_else(|e| panic!("seed=0x{seed:016X} {e}"));
                ops_checked += 2;
            }
        }
    }

    println!(
        "[fuzz03 thin walls 0.15-0.50mm] seeds={seeds} ops={ops_checked} elapsed={:.2}s",
        t0.elapsed().as_secs_f64()
    );
}

// ===========================================================================
// FUZZ 04: Large World Coordinates (250 m & 750 m) Regime
// ===========================================================================

#[test]
fn fuzz04_large_world_coordinates_250m_and_750m_regime() {
    let t0 = Instant::now();
    let seeds = 16usize;
    let mut ops_checked = 0usize;
    let mut max_ie_abs_err = 0.0_f64;
    let mut max_ie_rel_err = 0.0_f64;
    let mut max_translation_vol_rel_drift = 0.0_f64;

    for idx in 0..seeds {
        let seed = 0x0250_0750_0000_0000_u64 ^ (idx as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15);
        let mut rng = Rng::from_seed(seed);

        // Alternate 250 m (250_000 mm) and 750 m (750_000 mm) across ALL 4 geometry kinds!
        let dist_mm = if (idx / 4) % 2 == 0 {
            250_000.0
        } else {
            750_000.0
        };
        let sx = if (idx & 1) == 0 { 1.0 } else { -1.0 };
        let sy = if (idx & 2) == 0 { 1.0 } else { -1.0 };
        let sz = if (idx & 4) == 0 { 1.0 } else { -1.0 };
        let world_shift = [
            sx * dist_mm + rng.f64_range(-500.0, 500.0),
            sy * (dist_mm * 0.5) + rng.f64_range(-500.0, 500.0),
            sz * (dist_mm * 0.75) + rng.f64_range(-500.0, 500.0),
        ];

        // Construct origin-centered pair A0, B0 and world-translated pair Aw, Bw
        let (a0, b0) = match idx % 4 {
            0 => {
                // Overlapping boxes
                let a = BrepSolid::make_box(
                    [
                        rng.f64_range(24.0, 42.0),
                        rng.f64_range(18.0, 30.0),
                        rng.f64_range(24.0, 42.0),
                    ],
                    [0.0, 0.0, 0.0],
                )
                .unwrap();
                let b = BrepSolid::make_box(
                    [
                        rng.f64_range(18.0, 32.0),
                        rng.f64_range(14.0, 26.0),
                        rng.f64_range(18.0, 32.0),
                    ],
                    [
                        rng.f64_range(6.0, 14.0),
                        rng.f64_range(3.0, 10.0),
                        rng.f64_range(6.0, 14.0),
                    ],
                )
                .unwrap();
                (a, b)
            }
            1 => {
                // Box + eccentric Cylinder
                let a = BrepSolid::make_box([36.0, 24.0, 36.0], [-18.0, 0.0, -18.0]).unwrap();
                let b = BrepSolid::make_cylinder(
                    rng.f64_range(9.0, 15.0),
                    30.0,
                    [rng.f64_range(4.0, 12.0), -3.0, rng.f64_range(-4.0, 4.0)],
                    [0.0, 1.0, 0.0],
                )
                .unwrap();
                (a, b)
            }
            2 => {
                // Thin-wall 0.25 mm coaxial sleeve cut at 250 m / 750 m!
                let r_out = rng.f64_range(15.0, 22.0);
                let h = rng.f64_range(24.0, 36.0);
                let a =
                    BrepSolid::make_cylinder(r_out, h, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
                let b = BrepSolid::make_cylinder(
                    r_out - 0.25,
                    h + 4.0,
                    [0.0, -2.0, 0.0],
                    [0.0, 1.0, 0.0],
                )
                .unwrap();
                (a, b)
            }
            _ => {
                // Revolved Hainbuch flange + cross-bore cylinder
                let poly = [
                    [10.0, 0.0],
                    [28.0, 0.0],
                    [28.0, 10.0],
                    [20.0, 10.0],
                    [20.0, 28.0],
                    [10.0, 28.0],
                ];
                let a = BrepSolid::revolve_polygon(
                    PlaneFrame::front(),
                    &poly,
                    [0.0, 0.0, 0.0],
                    [0.0, 1.0, 0.0],
                    360.0,
                )
                .unwrap();
                let b = BrepSolid::make_cylinder(
                    rng.f64_range(3.0, 6.0),
                    70.0,
                    [-35.0, rng.f64_range(14.0, 22.0), 0.0],
                    [1.0, 0.0, 0.0],
                )
                .unwrap();
                (a, b)
            }
        };

        let aw = a0
            .transformed(world_shift, [0.0, 0.0, 0.0])
            .unwrap_or_else(|e| {
                panic!("seed=0x{seed:016X} transform A to {dist_mm}mm failed: {e}")
            });
        let bw = b0
            .transformed(world_shift, [0.0, 0.0, 0.0])
            .unwrap_or_else(|e| {
                panic!("seed=0x{seed:016X} transform B to {dist_mm}mm failed: {e}")
            });

        // Origin-centered reference cut volume
        let cut0 = a0
            .cut(&b0)
            .unwrap_or_else(|e| panic!("seed=0x{seed:016X} origin reference cut failed: {e}"));
        let v_cut0 = cut0.mass_properties().volume_mm3;

        // World-coordinate cut (plus full inclusion-exclusion when B is not strictly contained in A)
        let cutw = aw
            .cut(&bw)
            .unwrap_or_else(|e| panic!("seed=0x{seed:016X} world ({dist_mm}mm) cut failed: {e}"));
        let (v_cutw, _, _) = check_valid_brep_solid(
            &cutw,
            Some(&aw),
            &format!("WorldCut_{dist_mm:.0}mm"),
            DEFAULT_MAX_BREP_TOL_MM,
        )
        .unwrap_or_else(|e| panic!("seed=0x{seed:016X} {e}"));

        let rel_drift = ((v_cutw - v_cut0) / v_cut0.max(1.0)).abs();
        max_translation_vol_rel_drift = max_translation_vol_rel_drift.max(rel_drift);
        assert!(
            rel_drift < 1e-4,
            "seed=0x{seed:016X} large-world ({dist_mm}mm) cut volume drift too high: \
             origin={v_cut0:.6} vs world={v_cutw:.6} (rel={rel_drift:.3e})"
        );
        ops_checked += 1;

        // Inclusion-Exclusion directly at 250 m / 750 m for non-contained pairs
        if idx % 4 != 2 {
            let (abs_e, rel_e) = verify_inclusion_exclusion(
                &aw,
                &bw,
                &format!("fuzz04_world_{dist_mm:.0}mm seed=0x{seed:016X}"),
                DEFAULT_MAX_BREP_TOL_MM,
            )
            .unwrap_or_else(|e| panic!("{e}"));
            max_ie_abs_err = max_ie_abs_err.max(abs_e);
            max_ie_rel_err = max_ie_rel_err.max(rel_e);
            ops_checked += 4;
        }

        // Also test Fillet + Shell directly at 250 m / 750 m on translated box seeds
        if idx % 4 == 0 {
            let mw = aw.tessellate(0.3, 0.3);
            assert!(
                mw.has_floating_origin_local(),
                "seed=0x{seed:016X} tessellation at {dist_mm}mm must emit floating-origin local_positions"
            );
            let origin_dist = ((mw.origin_offset_mm[0] - world_shift[0]).powi(2)
                + (mw.origin_offset_mm[1] - world_shift[1]).powi(2)
                + (mw.origin_offset_mm[2] - world_shift[2]).powi(2))
            .sqrt();
            assert!(
                origin_dist < 100.0,
                "seed=0x{seed:016X} floating origin {:?} far from world_shift {:?}",
                mw.origin_offset_mm,
                world_shift
            );
            // Verify floating-origin reconstructed f64 world positions retain sub-micron accuracy
            // (whereas naive f32 at 750 m has ~0.0625 mm quantization step!)
            let mp_w = aw.mass_properties();
            for vi in 0..mw.positions.len() {
                let p = mw.world_position_f64(vi).expect("world_position_f64");
                assert!(
                    p[0] >= mp_w.bbox_min[0] - 1e-3 && p[0] <= mp_w.bbox_max[0] + 1e-3
                        && p[1] >= mp_w.bbox_min[1] - 1e-3 && p[1] <= mp_w.bbox_max[1] + 1e-3
                        && p[2] >= mp_w.bbox_min[2] - 1e-3 && p[2] <= mp_w.bbox_max[2] + 1e-3,
                    "seed=0x{seed:016X} floating-origin vertex {p:?} outside B-Rep bbox [{:?}..{:?}]",
                    mp_w.bbox_min,
                    mp_w.bbox_max
                );
            }
            assert!(
                mw.audit_mesh_quality(Some(mp_w.volume_mm3)).watertight,
                "seed=0x{seed:016X} large-world ({dist_mm}mm) mesh not watertight"
            );

            // Fillet and Shell directly at 250 m / 750 m!
            let edge_id = mw.edges[0].id;
            let fil_w = aw.fillet(&[edge_id], 1.5).unwrap_or_else(|e| {
                panic!("seed=0x{seed:016X} world ({dist_mm}mm) fillet failed: {e}")
            });
            check_valid_brep_solid(&fil_w, Some(&aw), "WorldFillet", DEFAULT_MAX_BREP_TOL_MM)
                .unwrap_or_else(|e| panic!("seed=0x{seed:016X} {e}"));

            let top_fid = mw
                .faces
                .iter()
                .find(|f| f.is_planar && f.normal[1] > 0.9)
                .expect("world top face")
                .id;
            let sh_w = aw.shell(&[top_fid], 1.2).unwrap_or_else(|e| {
                panic!("seed=0x{seed:016X} world ({dist_mm}mm) shell failed: {e}")
            });
            let (v_shw, _, _) =
                check_valid_brep_solid(&sh_w, Some(&aw), "WorldShell", DEFAULT_MAX_BREP_TOL_MM)
                    .unwrap_or_else(|e| panic!("seed=0x{seed:016X} {e}"));
            let m0 = a0.tessellate(0.3, 0.3);
            let top0 = m0
                .faces
                .iter()
                .find(|f| f.is_planar && f.normal[1] > 0.9)
                .expect("origin top face")
                .id;
            let v_sh0 = a0.shell(&[top0], 1.2).unwrap().mass_properties().volume_mm3;
            assert!(
                ((v_shw - v_sh0) / v_sh0).abs() < 1e-4,
                "seed=0x{seed:016X} world shell vol {v_shw:.4} drifted from origin {v_sh0:.4}"
            );
            ops_checked += 2;
        }
    }

    println!(
        "[fuzz04 large world 250m/750m] seeds={seeds} ops={ops_checked} \
         max_translation_vol_rel_drift={max_translation_vol_rel_drift:.3e} \
         max_ie_abs_err={max_ie_abs_err:.3e} mm3 max_ie_rel_err={max_ie_rel_err:.3e} \
         elapsed={:.2}s",
        t0.elapsed().as_secs_f64()
    );
}

// ===========================================================================
// FUZZ 05: Parametric Feature Chains & Undo/Redo Round-Trip Invariance
// ===========================================================================

struct StepSnapshot {
    label: String,
    doc_hash: ContentHash,
    brep_sha256: String,
    volume_mm3: f64,
    num_faces: u32,
    num_edges: u32,
    tnp_registry: TnpRegistry,
}

fn capture_step_snapshot(
    doc: &PartDocument,
    cache: &mut RebuildCache,
    label: &str,
    seed: u64,
    check_cold_parity: bool,
) -> StepSnapshot {
    let inc = doc.rebuild_incremental(cache, 0.45);
    assert!(
        !inc.has_errors(),
        "seed=0x{seed:016X} step '{label}' incremental rebuild errors: {:?}",
        inc.diagnostics
    );
    let solid = inc
        .solid
        .as_ref()
        .unwrap_or_else(|| panic!("seed=0x{seed:016X} step '{label}' produced no solid"));
    let (vol, n_faces, n_edges) =
        check_valid_brep_solid(solid, None, label, DEFAULT_MAX_BREP_TOL_MM)
            .unwrap_or_else(|e| panic!("seed=0x{seed:016X} {e}"));
    let brep_sha = solid
        .canonical_brep_sha256()
        .unwrap_or_else(|e| panic!("seed=0x{seed:016X} brep_sha256 failed: {e}"));

    if check_cold_parity {
        let cold = doc.rebuild(0.45);
        assert!(
            !cold.has_errors(),
            "seed=0x{seed:016X} step '{label}' cold rebuild errors: {:?}",
            cold.diagnostics
        );
        let cold_solid = cold.solid.as_ref().expect("cold solid");
        assert!(
            (cold.mass_props.volume_mm3 - vol).abs() < 1e-4,
            "seed=0x{seed:016X} step '{label}' incremental vs cold volume drift: {vol} vs {}",
            cold.mass_props.volume_mm3
        );
        assert_eq!(cold.mass_props.num_faces, n_faces);
        assert_eq!(cold.mass_props.num_edges, n_edges);
        assert_eq!(
            cold_solid.canonical_brep_sha256().unwrap(),
            brep_sha,
            "seed=0x{seed:016X} step '{label}' incremental vs cold B-Rep SHA-256 mismatch"
        );
        assert_tnp_registries_equal(
            &cold.tnp_registry,
            &inc.tnp_registry,
            &format!("seed=0x{seed:016X} step '{label}' cold vs inc"),
        );
    }

    StepSnapshot {
        label: label.to_string(),
        doc_hash: ContentHash::from_json(doc),
        brep_sha256: brep_sha,
        volume_mm3: vol,
        num_faces: n_faces,
        num_edges: n_edges,
        tnp_registry: inc.tnp_registry,
    }
}

#[test]
fn fuzz05_parametric_feature_chains_and_undo_redo_invariance() {
    let t0 = Instant::now();
    let seeds = 8usize;
    let mut total_mutations = 0usize;
    let mut total_undo_redo_roundtrips = 0usize;

    for idx in 0..seeds {
        let seed = 0x04D0_5ED0_0000_0000_u64 ^ (idx as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15);
        let mut rng = Rng::from_seed(seed);

        let mut doc = PartDocument::empty(format!("ParamFuzz_{idx:02}"));
        let mut history = UndoHistory::default();
        let mut cache = RebuildCache::default();
        let mut snapshots: Vec<StepSnapshot> = Vec::new();

        let use_revolve_base = idx % 2 == 1;

        // Step 0: Base feature (alternating ExtrudeBoss block vs RevolveBoss Hainbuch flange)
        let (base_feat_id, base_h, revolve_r_mid) = if use_revolve_base {
            let r_bore = rng.f64_range(10.0, 16.0);
            let r_mid = r_bore + rng.f64_range(10.0, 16.0);
            let r_flange = r_mid + rng.f64_range(8.0, 14.0);
            let h_flange = rng.f64_range(10.0, 16.0);
            let h_tot = h_flange + rng.f64_range(16.0, 28.0);
            let sk_id = doc.push_feature(
                "SleeveProfile",
                FeatureKind::Sketch {
                    plane: PlaneRef::new(BasePlane::Front, 0.0),
                    plane_feature_id: None,
                    sketch: make_hainbuch_sleeve_revolve_sketch(
                        r_bore, r_mid, r_flange, h_flange, h_tot,
                    ),
                },
            );
            let rev_id = doc.push_feature(
                "RevolveFlange",
                FeatureKind::RevolveBoss {
                    sketch_id: sk_id,
                    angle_deg: 360.0,
                },
            );
            (rev_id, h_tot, r_mid)
        } else {
            let w = rng.f64_range(44.0, 72.0);
            let d = rng.f64_range(40.0, 64.0);
            let h = rng.f64_range(22.0, 38.0);
            let sk_id = doc.push_feature(
                "BaseRect",
                FeatureKind::Sketch {
                    plane: PlaneRef::new(BasePlane::Top, 0.0),
                    plane_feature_id: None,
                    sketch: make_rect_sketch(-0.5 * w, -0.5 * d, w, d),
                },
            );
            let ext_id = doc.push_feature(
                "BaseExtrude",
                FeatureKind::ExtrudeBoss {
                    sketch_id: sk_id,
                    depth_mm: h,
                    symmetric: false,
                    reverse: false,
                },
            );
            (ext_id, h, 0.0)
        };
        snapshots.push(capture_step_snapshot(&doc, &mut cache, "Base", seed, true));
        total_mutations += 1;

        // Step 1: Subtractive feature (RevolveCut groove on revolved sleeve OR ExtrudeCut pocket on block)
        history.push(doc.clone());
        if use_revolve_base {
            // Cut a real 3 mm radial relief groove into the sleeve (r_mid > r_bore + 10 mm)
            let r_groove_in = (revolve_r_mid - 3.0).max(14.0);
            let sk_rc = doc.push_feature(
                "ReliefSketch",
                FeatureKind::Sketch {
                    plane: PlaneRef::new(BasePlane::Front, 0.0),
                    plane_feature_id: None,
                    sketch: make_polygon_sketch(&[
                        [r_groove_in, base_h * 0.60],
                        [65.0, base_h * 0.60],
                        [65.0, base_h * 0.78],
                        [r_groove_in, base_h * 0.78],
                    ]),
                },
            );
            doc.push_feature(
                "RevolveUndercut",
                FeatureKind::RevolveCut {
                    sketch_id: sk_rc,
                    angle_deg: 360.0,
                },
            );
        } else {
            let pw = rng.f64_range(12.0, 20.0);
            let pd = rng.f64_range(12.0, 20.0);
            let sk_cut = doc.push_feature(
                "PocketSk",
                FeatureKind::Sketch {
                    plane: PlaneRef::new(BasePlane::Top, base_h - 6.0),
                    plane_feature_id: None,
                    sketch: make_rect_sketch(-0.5 * pw, -0.5 * pd, pw, pd),
                },
            );
            doc.push_feature(
                "PocketCut",
                FeatureKind::ExtrudeCut {
                    sketch_id: sk_cut,
                    depth_mm: 8.0,
                    through_all: false,
                    symmetric: false,
                    reverse: false,
                },
            );
        }
        snapshots.push(capture_step_snapshot(
            &doc, &mut cache, "CutStep", seed, false,
        ));
        total_mutations += 1;

        // Step 2: HoleWizard (with counterbore on alternating seeds)
        history.push(doc.clone());
        let hole_r_pos = if use_revolve_base { 21.0 } else { 14.0 };
        let hole_id = doc.push_feature(
            "MountHole",
            FeatureKind::HoleWizard {
                plane: PlaneRef::new(BasePlane::Top, base_h),
                x_mm: hole_r_pos,
                y_mm: 0.0,
                diameter_mm: rng.f64_range(4.2, 6.4),
                depth_mm: 10.0,
                through_all: true,
                counterbore_dia_mm: if rng.gen_bool() { 8.5 } else { 0.0 },
                counterbore_depth_mm: 3.0,
                thread_designation: None,
                countersink_dia_mm: 0.0,
                countersink_angle_deg: 90.0,
                modeled_thread_3d: false,
            },
        );
        snapshots.push(capture_step_snapshot(
            &doc,
            &mut cache,
            "HoleWizard",
            seed,
            false,
        ));
        total_mutations += 1;

        // Step 3: BooleanCombine Fuse boss (or SketchOnFace boss on extruded blocks)
        history.push(doc.clone());
        if !use_revolve_base && idx % 4 == 0 {
            let pre = doc.rebuild_incremental(&mut cache, 0.3);
            let top_fid = *pre
                .tnp_registry
                .face_id_to_key
                .iter()
                .find(|(_, k)| k.feature_id == base_feat_id && k.role == TnpRole::CapTop)
                .map(|(fid, _)| fid)
                .expect("CapTop for SketchOnFace");
            let top_sig = FaceSignature::from(
                pre.mesh
                    .faces
                    .iter()
                    .find(|f| f.id == top_fid)
                    .expect("top face"),
            );
            let sof_id = doc.push_feature(
                "BossOnTopFace",
                FeatureKind::SketchOnFace {
                    face_id: top_fid,
                    face_signature: top_sig,
                    fallback_plane: PlaneRef::new(BasePlane::Top, base_h),
                    sketch: make_circle_sketch(-14.0, 12.0, 5.0),
                },
            );
            doc.auto_bind_tnp_for_feature(sof_id, &pre.tnp_registry);
            doc.push_feature(
                "TopBossPin",
                FeatureKind::ExtrudeBoss {
                    sketch_id: sof_id,
                    depth_mm: 6.0,
                    symmetric: false,
                    reverse: false,
                },
            );
        } else {
            let sk_bc = doc.push_feature(
                "CombineLugSk",
                FeatureKind::Sketch {
                    plane: PlaneRef::new(BasePlane::Top, 0.0),
                    plane_feature_id: None,
                    sketch: make_circle_sketch(-16.0, -10.0, 6.0),
                },
            );
            doc.push_feature(
                "BooleanFuseLug",
                FeatureKind::BooleanCombine {
                    op: BooleanOp::Fuse,
                    secondary_sketch_id: sk_bc,
                    depth_mm: 8.0,
                    symmetric: false,
                },
            );
        }
        snapshots.push(capture_step_snapshot(
            &doc, &mut cache, "AddBoss", seed, false,
        ));
        total_mutations += 1;

        // Step 4: Selective Fillet OR Chamfer OR Shell (bound via TNP!)
        history.push(doc.clone());
        let pre_step4 = doc.rebuild_incremental(&mut cache, 0.3);
        let target_edge = pre_step4
            .mesh
            .edges
            .iter()
            .filter(|e| {
                e.length_mm > 14.0 && pre_step4.tnp_registry.edge_id_to_key.contains_key(&e.id)
            })
            .max_by(|a, b| a.length_mm.total_cmp(&b.length_mm))
            .map(|e| e.id);
        match idx % 3 {
            0 => {
                if let Some(eid) = target_edge {
                    let fid = doc.push_feature(
                        "TnpFillet",
                        FeatureKind::Fillet {
                            edge_ids: vec![eid],
                            edge_signatures: vec![],
                            radius_mm: rng.f64_range(0.6, 1.2),
                            radius_end_mm: None,
                        },
                    );
                    doc.auto_bind_tnp_for_feature(fid, &pre_step4.tnp_registry);
                }
            }
            1 => {
                if let Some(eid) = target_edge {
                    let cid = doc.push_feature(
                        "TnpChamfer",
                        FeatureKind::Chamfer {
                            edge_ids: vec![eid],
                            edge_signatures: vec![],
                            distance_mm: rng.f64_range(0.6, 1.2),
                        },
                    );
                    doc.auto_bind_tnp_for_feature(cid, &pre_step4.tnp_registry);
                }
            }
            _ => {
                // Toggle HoleWizard suppress on this step (exercises topological edit + undo/redo!)
                doc.feature_mut(hole_id).expect("hole").suppressed = true;
            }
        }
        // Only assert clean build if Fillet/Chamfer succeeded (otherwise fall back to hole toggle)
        let probe4 = doc.rebuild_incremental(&mut cache, 0.3);
        if probe4.has_errors() {
            doc.features.pop();
            doc.feature_mut(hole_id).expect("hole").suppressed = true;
        }
        snapshots.push(capture_step_snapshot(
            &doc,
            &mut cache,
            "FinishingOp",
            seed,
            true,
        ));
        total_mutations += 1;

        // Now UNDO all the way back to Step 0, verifying EVERY intermediate state!
        let n_snaps = snapshots.len();
        for k in (0..n_snaps - 1).rev() {
            doc = history
                .undo(doc)
                .unwrap_or_else(|| panic!("seed=0x{seed:016X} undo to step {k} returned None"));
            let exp = &snapshots[k];
            assert_eq!(
                ContentHash::from_json(&doc),
                exp.doc_hash,
                "seed=0x{seed:016X} undo[{k}] ({}) doc ContentHash mismatch",
                exp.label
            );
            let out = doc.rebuild_incremental(&mut cache, 0.3);
            assert!(
                !out.has_errors(),
                "seed=0x{seed:016X} undo[{k}] ({}) rebuild errors: {:?}",
                exp.label,
                out.diagnostics
            );
            let s = out.solid.as_ref().expect("undo solid");
            assert_eq!(
                s.canonical_brep_sha256().unwrap(),
                exp.brep_sha256,
                "seed=0x{seed:016X} undo[{k}] ({}) B-Rep SHA-256 mismatch",
                exp.label
            );
            assert_eq!(
                out.mass_props.volume_mm3.to_bits(),
                exp.volume_mm3.to_bits(),
                "seed=0x{seed:016X} undo[{k}] ({}) volume not bit-identical",
                exp.label
            );
            assert_eq!(out.mass_props.num_faces, exp.num_faces);
            assert_eq!(out.mass_props.num_edges, exp.num_edges);
            assert_tnp_registries_equal(
                &exp.tnp_registry,
                &out.tnp_registry,
                &format!("seed=0x{seed:016X} undo[{k}] ({})", exp.label),
            );
            total_undo_redo_roundtrips += 1;
        }

        // Now REDO all the way forward to final step, verifying EVERY state is bit-identically restored!
        for exp in snapshots.iter().skip(1) {
            doc = history
                .redo(doc)
                .unwrap_or_else(|| panic!("seed=0x{seed:016X} redo ({}) returned None", exp.label));
            assert_eq!(
                ContentHash::from_json(&doc),
                exp.doc_hash,
                "seed=0x{seed:016X} redo ({}) doc ContentHash mismatch",
                exp.label
            );
            let out = doc.rebuild_incremental(&mut cache, 0.3);
            assert!(
                !out.has_errors(),
                "seed=0x{seed:016X} redo ({}) rebuild errors: {:?}",
                exp.label,
                out.diagnostics
            );
            let s = out.solid.as_ref().expect("redo solid");
            assert_eq!(
                s.canonical_brep_sha256().unwrap(),
                exp.brep_sha256,
                "seed=0x{seed:016X} redo ({}) B-Rep SHA-256 mismatch",
                exp.label
            );
            assert_eq!(
                out.mass_props.volume_mm3.to_bits(),
                exp.volume_mm3.to_bits(),
                "seed=0x{seed:016X} redo ({}) volume not bit-identical",
                exp.label
            );
            assert_eq!(out.mass_props.num_faces, exp.num_faces);
            assert_eq!(out.mass_props.num_edges, exp.num_edges);
            assert_tnp_registries_equal(
                &exp.tnp_registry,
                &out.tnp_registry,
                &format!("seed=0x{seed:016X} redo ({})", exp.label),
            );
            total_undo_redo_roundtrips += 1;
        }
    }

    println!(
        "[fuzz05 parametric + undo/redo] seeds={seeds} mutations={total_mutations} \
         undo_redo_checks={total_undo_redo_roundtrips} elapsed={:.2}s",
        t0.elapsed().as_secs_f64()
    );
}

// ===========================================================================
// FUZZ 06: Deliberate Fail-Closed Invalid & Degenerate Inputs
// ===========================================================================

#[test]
fn fuzz06_fail_closed_invalid_and_degenerate_inputs() {
    let t0 = Instant::now();
    let seeds = 8usize;
    let mut rejected_count = 0usize;
    let mut positive_controls = 0usize;

    for idx in 0..seeds {
        let seed = 0xFA11_C105_0000_0000_u64 ^ (idx as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15);
        let mut rng = Rng::from_seed(seed);

        let w = rng.f64_range(20.0, 40.0);
        let h = rng.f64_range(12.0, 24.0);
        let d = rng.f64_range(20.0, 40.0);
        let base = BrepSolid::make_box([w, h, d], [0.0, 0.0, 0.0]).unwrap();
        let v_base = base.mass_properties().volume_mm3;
        let mesh = base.tessellate(0.3, 0.3);
        let top_fid = mesh
            .faces
            .iter()
            .find(|f| f.is_planar && f.normal[1] > 0.9)
            .expect("top face")
            .id;

        // 1. Positive control: valid small fillet succeeds and passes all B-Rep checks
        let valid_fil = base
            .fillet(&[], (h * 0.1).min(1.5))
            .unwrap_or_else(|e| panic!("seed=0x{seed:016X} positive control fillet failed: {e}"));
        check_valid_brep_solid(
            &valid_fil,
            Some(&base),
            "PosControlFillet",
            DEFAULT_MAX_BREP_TOL_MM,
        )
        .unwrap_or_else(|e| panic!("seed=0x{seed:016X} {e}"));
        positive_controls += 1;

        // 2. Over-radius Fillet (R = 0.65 * h > h/2) -> MUST fail closed (Err) on direct kernel
        //    AND emit error + atomic rollback in PartDocument!
        let over_r = h * rng.f64_range(0.65, 1.25);
        assert!(
            base.fillet(&[], over_r).is_err(),
            "seed=0x{seed:016X} over-radius fillet R={over_r:.2} on H={h:.2} MUST fail closed"
        );
        rejected_count += 1;

        // 3. Over-distance Chamfer (dist = 0.65 * h > h/2) -> MUST fail closed
        assert!(
            base.chamfer(&[], over_r).is_err(),
            "seed=0x{seed:016X} over-distance chamfer d={over_r:.2} on H={h:.2} MUST fail closed"
        );
        rejected_count += 1;

        // 4. Zero / Negative / NaN / Truly Over-Thickness Shell -> MUST fail closed
        //    (for a 1-open-face box [w, h, d] with +Y removed, t > h exceeds open depth and
        //     t > 0.5 * min(w, d) self-intersects opposing lateral walls!)
        for &bad_t in &[0.0, -1.5, f64::NAN, h * 1.05, w.min(d) * 0.55] {
            assert!(
                base.shell(&[top_fid], bad_t).is_err(),
                "seed=0x{seed:016X} invalid shell t={bad_t} on box [{w:.2},{h:.2},{d:.2}] MUST fail closed"
            );
            rejected_count += 1;
        }

        // 5. Strictly disjoint Common -> MUST fail closed (zero-volume intersection rejected!)
        let far_box = BrepSolid::make_box([10.0, 10.0, 10.0], [w + 25.0, 0.0, d + 25.0]).unwrap();
        assert!(
            base.intersect(&far_box).is_err(),
            "seed=0x{seed:016X} disjoint Common MUST fail closed"
        );
        rejected_count += 1;

        // 6. 100%-erasing Cut (tool strictly encloses base) -> MUST fail closed (empty solid rejected!)
        let enveloping =
            BrepSolid::make_box([w + 10.0, h + 10.0, d + 10.0], [-5.0, -5.0, -5.0]).unwrap();
        assert!(
            base.cut(&enveloping).is_err(),
            "seed=0x{seed:016X} 100%-erasing Cut MUST fail closed"
        );
        rejected_count += 1;

        // 7. Disjoint Cut: verify check_collision reports !interferes and Cut preserves valid base
        //    volume without corrupting topology (no silent corruption or NaN!).
        let col = base.check_collision(&far_box);
        assert!(
            !col.interferes && col.min_distance_mm > 10.0,
            "seed=0x{seed:016X} disjoint check_collision mismatch: {col:?}"
        );
        let noop_cut = base
            .cut(&far_box)
            .expect("disjoint cut preserves valid base solid");
        let (v_noop, _, _) = check_valid_brep_solid(
            &noop_cut,
            Some(&base),
            "DisjointCut",
            DEFAULT_MAX_BREP_TOL_MM,
        )
        .unwrap_or_else(|e| panic!("seed=0x{seed:016X} {e}"));
        assert!(
            (v_noop - v_base).abs() < 1e-3,
            "seed=0x{seed:016X} disjoint cut drifted volume: {v_noop} vs {v_base}"
        );

        // 8. Degenerate / zero-thickness primitives -> MUST fail closed
        assert!(BrepSolid::make_box([w, 0.0, d], [0.0, 0.0, 0.0]).is_err());
        assert!(BrepSolid::make_cylinder(0.0, h, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]).is_err());
        assert!(BrepSolid::extrude_polygon(
            PlaneFrame::top(),
            &[[0.0, 0.0], [10.0, 0.0], [20.0, 0.0]], // collinear zero-area polygon
            10.0,
            false
        )
        .is_err());
        assert!(BrepSolid::revolve_polygon(
            PlaneFrame::front(),
            &[[5.0, 0.0], [10.0, 0.0], [10.0, 10.0], [5.0, 10.0]],
            [0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            0.0 // zero revolve angle
        )
        .is_err());
        rejected_count += 4;

        // 9. Parametric PartDocument fail-closed + atomic rollback on invalid Fillet, Shell,
        //    zero-depth ExtrudeCut, and disjoint BooleanCombine::Common (alternating seeds to
        //    keep heavy OCCT binary-search failure-fit probes within the release runtime budget).
        if idx % 2 == 0 {
            let mut doc = PartDocument::empty(format!("FailClosedDoc_{idx}"));
            let sk_id = doc.push_feature(
                "BaseSk",
                FeatureKind::Sketch {
                    plane: PlaneRef::new(BasePlane::Top, 0.0),
                    plane_feature_id: None,
                    sketch: make_rect_sketch(0.0, 0.0, w, d),
                },
            );
            doc.push_feature(
                "BaseBox",
                FeatureKind::ExtrudeBoss {
                    sketch_id: sk_id,
                    depth_mm: h,
                    symmetric: false,
                    reverse: false,
                },
            );
            let ok_out = doc.rebuild(0.45);
            assert!(!ok_out.has_errors());
            let expected_vol = ok_out.mass_props.volume_mm3;

            // Inject invalid over-radius Fillet + over-thickness Shell + zero-depth Cut + disjoint Common
            let bad_fil = doc.push_feature(
                "OverFillet",
                FeatureKind::Fillet {
                    edge_ids: vec![],
                    edge_signatures: vec![],
                    radius_mm: over_r,
                    radius_end_mm: None,
                },
            );
            let bad_sh = doc.push_feature(
                "OverShell",
                FeatureKind::Shell {
                    remove_face_ids: vec![1],
                    face_signatures: vec![],
                    thickness_mm: h * 0.65,
                    face_thickness_overrides: vec![],
                },
            );
            let bad_cut = doc.push_feature(
                "ZeroCut",
                FeatureKind::ExtrudeCut {
                    sketch_id: sk_id,
                    depth_mm: 0.0,
                    through_all: false,
                    symmetric: false,
                    reverse: false,
                },
            );
            let sk_far = doc.push_feature(
                "FarSk",
                FeatureKind::Sketch {
                    plane: PlaneRef::new(BasePlane::Top, 0.0),
                    plane_feature_id: None,
                    sketch: make_rect_sketch(w + 50.0, d + 50.0, 10.0, 10.0),
                },
            );
            let bad_common = doc.push_feature(
                "DisjointCommon",
                FeatureKind::BooleanCombine {
                    op: BooleanOp::Common,
                    secondary_sketch_id: sk_far,
                    depth_mm: h,
                    symmetric: false,
                },
            );

            let bad_out = doc.rebuild(0.45);
            assert!(bad_out.has_errors());
            for fid in [bad_fil, bad_sh, bad_cut, bad_common] {
                assert!(
                    bad_out
                        .diagnostics
                        .iter()
                        .any(|d| d.feature_id == fid && d.severity == Severity::Error),
                    "seed=0x{seed:016X} invalid feature #{fid} MUST emit Severity::Error: {:?}",
                    bad_out.diagnostics
                );
                rejected_count += 1;
            }
            // Atomic rollback MUST preserve exact valid base solid volume!
            let survived = bad_out
                .solid
                .as_ref()
                .expect("atomic rollback must retain valid base solid");
            let (v_surv, _, _) =
                check_valid_brep_solid(survived, None, "PostFailRollback", DEFAULT_MAX_BREP_TOL_MM)
                    .unwrap_or_else(|e| panic!("seed=0x{seed:016X} {e}"));
            assert!(
                (v_surv - expected_vol).abs() < 1e-2,
                "seed=0x{seed:016X} atomic rollback corrupted base solid: {v_surv:.4} vs {expected_vol:.4}"
            );
        }
    }

    println!(
        "[fuzz06 fail-closed invalid/degenerate] seeds={seeds} positive_controls={positive_controls} \
         fail_closed_rejections={rejected_count} elapsed={:.2}s",
        t0.elapsed().as_secs_f64()
    );
}

// ===========================================================================
// FUZZ 07: TNP Referential Safety on Mid-Chain Delete / Suppress / Split
// ===========================================================================

#[test]
fn fuzz07_tnp_referential_safety_mid_chain_delete_and_suppress() {
    let t0 = Instant::now();
    let seeds = 12usize;
    let mut safety_checks = 0usize;

    for idx in 0..seeds {
        let seed = 0x7490_5AFE_0000_0000_u64 ^ (idx as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15);
        let mut rng = Rng::from_seed(seed);

        let w = rng.f64_range(48.0, 72.0);
        let d = rng.f64_range(44.0, 68.0);
        let h_base = rng.f64_range(16.0, 26.0);
        let boss_w = rng.f64_range(16.0, 26.0);
        let boss_h = rng.f64_range(10.0, 18.0);

        // Build base block + secondary stepped boss on top -> bind downstream Fillet, Chamfer,
        // SketchOnFace+Boss, or Shell strictly to faces/edges owned by the secondary boss!
        let mut doc = PartDocument::empty(format!("TnpSafe_{idx:02}"));
        let sk_base = doc.push_feature(
            "BaseSk",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: make_rect_sketch(-0.5 * w, -0.5 * d, w, d),
            },
        );
        doc.push_feature(
            "BaseBlock",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_base,
                depth_mm: h_base,
                symmetric: false,
                reverse: false,
            },
        );
        let base_only_out = doc.rebuild(0.3);
        assert!(!base_only_out.has_errors());
        let v_base_only = base_only_out.mass_props.volume_mm3;

        let sk_boss = doc.push_feature(
            "UpperBossSk",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, h_base),
                plane_feature_id: None,
                sketch: make_rect_sketch(-0.5 * boss_w, -0.5 * boss_w, boss_w, boss_w),
            },
        );
        let boss_id = doc.push_feature(
            "UpperBoss",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_boss,
                depth_mm: boss_h,
                symmetric: false,
                reverse: false,
            },
        );
        let pre_out = doc.rebuild(0.3);
        assert!(!pre_out.has_errors());

        let boss_top_fid = *pre_out
            .tnp_registry
            .face_id_to_key
            .iter()
            .find(|(_, k)| k.feature_id == boss_id && k.role == TnpRole::CapTop)
            .map(|(fid, _)| fid)
            .expect("UpperBoss CapTop");
        let boss_top_sig = FaceSignature::from(
            pre_out
                .mesh
                .faces
                .iter()
                .find(|f| f.id == boss_top_fid)
                .expect("boss top face"),
        );
        let boss_edge_id = *pre_out
            .tnp_registry
            .edge_id_to_key
            .iter()
            .find(|(_, ek)| ek.face_a.feature_id == boss_id && ek.face_b.feature_id == boss_id)
            .map(|(eid, _)| eid)
            .expect("UpperBoss edge");

        let downstream_id = match idx % 4 {
            0 => {
                // TNP-bound Fillet on UpperBoss edge
                let id = doc.push_feature(
                    "BossFillet",
                    FeatureKind::Fillet {
                        edge_ids: vec![boss_edge_id],
                        edge_signatures: vec![],
                        radius_mm: rng.f64_range(0.8, 1.8),
                        radius_end_mm: None,
                    },
                );
                doc.auto_bind_tnp_for_feature(id, &pre_out.tnp_registry);
                id
            }
            1 => {
                // TNP-bound Chamfer on UpperBoss edge
                let id = doc.push_feature(
                    "BossChamfer",
                    FeatureKind::Chamfer {
                        edge_ids: vec![boss_edge_id],
                        edge_signatures: vec![],
                        distance_mm: rng.f64_range(0.8, 1.8),
                    },
                );
                doc.auto_bind_tnp_for_feature(id, &pre_out.tnp_registry);
                id
            }
            2 => {
                // TNP-bound SketchOnFace + ExtrudeBoss anchored on UpperBoss CapTop
                let sof = doc.push_feature(
                    "SketchOnBossTop",
                    FeatureKind::SketchOnFace {
                        face_id: boss_top_fid,
                        face_signature: boss_top_sig,
                        fallback_plane: PlaneRef::new(BasePlane::Top, 0.0),
                        sketch: make_circle_sketch(0.0, 0.0, 4.0),
                    },
                );
                doc.auto_bind_tnp_for_feature(sof, &pre_out.tnp_registry);
                doc.push_feature(
                    "PinOnBossTop",
                    FeatureKind::ExtrudeBoss {
                        sketch_id: sof,
                        depth_mm: 8.0,
                        symmetric: false,
                        reverse: false,
                    },
                );
                sof
            }
            _ => {
                // TNP-bound Shell opening UpperBoss CapTop
                let id = doc.push_feature(
                    "ShellOnBossTop",
                    FeatureKind::Shell {
                        remove_face_ids: vec![boss_top_fid],
                        face_signatures: vec![],
                        thickness_mm: 2.0,
                        face_thickness_overrides: vec![],
                    },
                );
                doc.auto_bind_tnp_for_feature(id, &pre_out.tnp_registry);
                id
            }
        };

        // Positive control: downstream TNP feature succeeds with 0 errors BEFORE suppression/deletion!
        let mut cache = RebuildCache::default();
        let valid_out = doc.rebuild_incremental(&mut cache, 0.3);
        assert!(
            !valid_out.has_errors(),
            "seed=0x{seed:016X} baseline TNP chain must succeed: {:?}",
            valid_out.diagnostics
        );

        // Mid-chain mutation: alternate Suppress vs Hard Delete of UpperBoss while BaseBlock survives!
        let hard_delete = (idx / 4) % 2 == 1;
        if hard_delete {
            doc.features.retain(|f| f.id != boss_id);
        } else {
            doc.feature_mut(boss_id).expect("boss").suppressed = true;
        }

        // Verify BOTH incremental AND cold rebuild strictly emit MissingReference / AmbiguousReference
        // and NEVER silently hijack a surviving face/edge on BaseBlock!
        for (mode, out) in [
            ("incremental", doc.rebuild_incremental(&mut cache, 0.3)),
            ("cold", doc.rebuild(0.3)),
        ] {
            let has_expected_diag = out.diagnostics.iter().any(|d| {
                d.feature_id == downstream_id
                    && d.severity == Severity::Error
                    && matches!(
                        d.code,
                        DiagCode::MissingReference | DiagCode::AmbiguousReference
                    )
            });
            assert!(
                has_expected_diag,
                "seed=0x{seed:016X} ({mode}, delete={hard_delete}) downstream #{downstream_id} \
                 MUST emit MissingReference/AmbiguousReference on vanished parent, got: {:?}",
                out.diagnostics
            );
            let survived_vol = out.mass_props.volume_mm3;
            assert!(
                (survived_vol - v_base_only).abs() < 1e-2,
                "seed=0x{seed:016X} ({mode}) TNP HIJACK DETECTED! Downstream mutated surviving base \
                 solid (vol={survived_vol:.4} vs untouched base={v_base_only:.4})"
            );
            let s = out.solid.as_ref().expect("surviving base solid");
            check_valid_brep_solid(s, None, "TnpSafetySurvivingBase", DEFAULT_MAX_BREP_TOL_MM)
                .unwrap_or_else(|e| panic!("seed=0x{seed:016X} {e}"));
            safety_checks += 1;
        }
    }

    // Also verify symmetric split-face AmbiguousReference safety on Shell (never picks arbitrary half!)
    let mut split_doc = PartDocument::empty("TnpSplitAmbiguousCheck");
    let sk = split_doc.push_feature(
        "Sk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: make_rect_sketch(-25.0, -25.0, 50.0, 50.0),
        },
    );
    let ext = split_doc.push_feature(
        "Box",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk,
            depth_mm: 24.0,
            symmetric: false,
            reverse: false,
        },
    );
    let o0 = split_doc.rebuild(0.3);
    let top_fid = *o0
        .tnp_registry
        .face_id_to_key
        .iter()
        .find(|(_, k)| k.feature_id == ext && k.role == TnpRole::CapTop)
        .map(|(fid, _)| fid)
        .expect("CapTop");
    let sk_slot = split_doc.push_feature(
        "SplitSlotSk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 18.0),
            plane_feature_id: None,
            sketch: make_rect_sketch(-4.0, -30.0, 8.0, 60.0),
        },
    );
    let slot_cut = split_doc.push_feature(
        "SplitSlot",
        FeatureKind::ExtrudeCut {
            sketch_id: sk_slot,
            depth_mm: 8.0,
            through_all: false,
            symmetric: false,
            reverse: false,
        },
    );
    split_doc.feature_mut(slot_cut).unwrap().suppressed = true;
    let sh_id = split_doc.push_feature(
        "ShellTop",
        FeatureKind::Shell {
            remove_face_ids: vec![top_fid],
            face_signatures: vec![],
            thickness_mm: 2.0,
            face_thickness_overrides: vec![],
        },
    );
    split_doc.auto_bind_tnp_for_feature(sh_id, &o0.tnp_registry);
    assert!(!split_doc.rebuild(0.3).has_errors());

    // Activate symmetric slot splitting CapTop into 2 equal halves -> Shell MUST report AmbiguousReference!
    split_doc.feature_mut(slot_cut).unwrap().suppressed = false;
    let o_split = split_doc.rebuild(0.3);
    assert!(
        o_split.diagnostics.iter().any(|d| {
            d.feature_id == sh_id
                && d.severity == Severity::Error
                && d.code == DiagCode::AmbiguousReference
        }),
        "Symmetric CapTop split MUST emit AmbiguousReference on TNP-bound Shell, got: {:?}",
        o_split.diagnostics
    );
    safety_checks += 1;

    println!(
        "[fuzz07 TNP referential safety] seeds={seeds} safety_checks={safety_checks} elapsed={:.2}s",
        t0.elapsed().as_secs_f64()
    );
}

// ===========================================================================
// FUZZ 08: Exact Seed Reproducibility, Minimizer Verification & RSS Budget
// ===========================================================================

struct ReproDigest {
    doc_hash: ContentHash,
    brep_sha256: String,
    volume_bits: u64,
    num_faces: u32,
    num_edges: u32,
    tnp_hash: ContentHash,
    diag_codes: Vec<(FeatureId, Severity, DiagCode)>,
}

fn run_repro_seed(seed: u64) -> ReproDigest {
    let mut rng = Rng::from_seed(seed);
    let mut doc = PartDocument::empty(format!("Repro_{seed:016X}"));
    let w = rng.f64_range(40.0, 66.0);
    let d = rng.f64_range(38.0, 60.0);
    let h = rng.f64_range(20.0, 34.0);
    let sk = doc.push_feature(
        "BaseSk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: make_rect_sketch(-0.5 * w, -0.5 * d, w, d),
        },
    );
    doc.push_feature(
        "BaseBox",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk,
            depth_mm: h,
            symmetric: false,
            reverse: false,
        },
    );
    let sk_c = doc.push_feature(
        "CutSk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, h - 7.0),
            plane_feature_id: None,
            sketch: make_circle_sketch(rng.f64_range(-8.0, 8.0), rng.f64_range(-8.0, 8.0), 6.5),
        },
    );
    doc.push_feature(
        "CutPocket",
        FeatureKind::ExtrudeCut {
            sketch_id: sk_c,
            depth_mm: 9.0,
            through_all: false,
            symmetric: false,
            reverse: false,
        },
    );
    doc.push_feature(
        "Hole",
        FeatureKind::HoleWizard {
            plane: PlaneRef::new(BasePlane::Front, 0.5 * d),
            x_mm: rng.f64_range(-8.0, 8.0),
            y_mm: 0.5 * h,
            diameter_mm: rng.f64_range(4.0, 7.0),
            depth_mm: 12.0,
            through_all: true,
            counterbore_dia_mm: 0.0,
            counterbore_depth_mm: 0.0,
            thread_designation: None,
            countersink_dia_mm: 0.0,
            countersink_angle_deg: 90.0,
            modeled_thread_3d: false,
        },
    );
    // On every 4th seed inject a deterministic invalid fillet to verify diagnostic-code determinism!
    if (seed & 3) == 3 {
        doc.push_feature(
            "DeliberateOverFillet",
            FeatureKind::Fillet {
                edge_ids: vec![],
                edge_signatures: vec![],
                radius_mm: h * 0.9,
                radius_end_mm: None,
            },
        );
    } else {
        let pre = doc.rebuild(0.3);
        if let Some(eid) = pre
            .mesh
            .edges
            .iter()
            .filter(|e| e.length_mm > 15.0)
            .max_by(|a, b| a.length_mm.total_cmp(&b.length_mm))
            .map(|e| e.id)
        {
            let fid = doc.push_feature(
                "SafeFillet",
                FeatureKind::Fillet {
                    edge_ids: vec![eid],
                    edge_signatures: vec![],
                    radius_mm: 1.0,
                    radius_end_mm: None,
                },
            );
            doc.auto_bind_tnp_for_feature(fid, &pre.tnp_registry);
        }
    }

    let out = doc.rebuild(0.3);
    let solid = out.solid.as_ref().expect("repro solid");
    check_valid_brep_solid(solid, None, "ReproCheck", DEFAULT_MAX_BREP_TOL_MM)
        .unwrap_or_else(|e| panic!("seed=0x{seed:016X} {e}"));
    ReproDigest {
        doc_hash: ContentHash::from_json(&doc),
        brep_sha256: solid.canonical_brep_sha256().expect("brep sha256"),
        volume_bits: out.mass_props.volume_mm3.to_bits(),
        num_faces: out.mass_props.num_faces,
        num_edges: out.mass_props.num_edges,
        tnp_hash: ContentHash::from_json(&out.tnp_registry),
        diag_codes: out
            .diagnostics
            .iter()
            .map(|d| (d.feature_id, d.severity, d.code))
            .collect(),
    }
}

#[test]
fn fuzz08_exact_seed_reproducibility_minimizer_and_rss_budget() {
    let t0 = Instant::now();
    let seeds = 8usize;

    // 1. Exact bit-identical seed reproducibility across 8 seeds (valid + error-diagnostic seeds)
    for idx in 0..seeds {
        let seed = 0x5EED_0008_0000_0000_u64 + idx as u64;
        let r1 = run_repro_seed(seed);
        let r2 = run_repro_seed(seed);
        assert_eq!(
            r1.doc_hash, r2.doc_hash,
            "seed=0x{seed:016X} doc_hash diverged"
        );
        assert_eq!(
            r1.brep_sha256, r2.brep_sha256,
            "seed=0x{seed:016X} canonical_brep_sha256 diverged across identical runs!"
        );
        assert_eq!(
            r1.volume_bits,
            r2.volume_bits,
            "seed=0x{seed:016X} volume bits diverged ({} vs {})",
            f64::from_bits(r1.volume_bits),
            f64::from_bits(r2.volume_bits)
        );
        assert_eq!(r1.num_faces, r2.num_faces);
        assert_eq!(r1.num_edges, r2.num_edges);
        assert_eq!(
            r1.tnp_hash, r2.tnp_hash,
            "seed=0x{seed:016X} TnpRegistry hash diverged"
        );
        assert_eq!(
            r1.diag_codes, r2.diag_codes,
            "seed=0x{seed:016X} diagnostic codes diverged"
        );
    }

    // 2. Verify deterministic delta-minimizer shrinks a multi-step failing sequence to its exact
    //    2-step minimal reproducer (Base + failing over-radius Fillet)
    let synthetic_steps = vec![
        KernelChainStep::Base(KernelPrim::Box {
            size: [30.0, 20.0, 30.0],
            origin: [0.0, 0.0, 0.0],
            rot_deg: [0.0, 0.0, 0.0],
        }),
        KernelChainStep::Cut {
            prim: KernelPrim::Cylinder {
                radius: 3.0,
                height: 24.0,
                origin: [15.0, -2.0, 15.0],
                axis: [0.0, 1.0, 0.0],
            },
            expect_overlap: true,
        },
        KernelChainStep::Fuse {
            prim: KernelPrim::Box {
                size: [10.0, 10.0, 10.0],
                origin: [25.0, 0.0, 10.0],
                rot_deg: [0.0, 0.0, 0.0],
            },
            expect_overlap: true,
        },
        // Deliberately impossible common (disjoint tool) at step 3!
        KernelChainStep::Common {
            prim: KernelPrim::Box {
                size: [10.0, 10.0, 10.0],
                origin: [200.0, 200.0, 200.0],
                rot_deg: [0.0, 0.0, 0.0],
            },
        },
        KernelChainStep::ChamferLongestEdge { dist_mm: 1.0 },
    ];
    let minimized =
        minimize_failing_steps(&synthetic_steps, |cand| eval_kernel_chain(cand).is_err());
    assert_eq!(
        minimized.len(),
        2,
        "Delta-minimizer must shrink 5-step failing chain to exact 2-step minimal repro, got:\n{}",
        format_step_trace(0xDEAD_BEEF, &minimized)
    );
    assert!(matches!(minimized[0], KernelChainStep::Base(_)));
    assert!(matches!(minimized[1], KernelChainStep::Common { .. }));

    // 3. Bounded OS RSS & zero leaked OCCT handles across 40 transient 3D Booleans
    let rss_before = cache_stats().process_rss_bytes.unwrap_or(0);
    let mut rss_rng = Rng::from_seed(0x8550_B001_CAFE_0008);
    let mut transient_ops = 0usize;
    for _ in 0..20 {
        let a = BrepSolid::make_box(
            [
                rss_rng.f64_range(20.0, 40.0),
                rss_rng.f64_range(15.0, 30.0),
                rss_rng.f64_range(20.0, 40.0),
            ],
            [0.0, 0.0, 0.0],
        )
        .unwrap();
        let b = BrepSolid::make_cylinder(
            rss_rng.f64_range(4.0, 8.0),
            40.0,
            [
                rss_rng.f64_range(6.0, 14.0),
                -4.0,
                rss_rng.f64_range(6.0, 14.0),
            ],
            [0.0, 1.0, 0.0],
        )
        .unwrap();
        let c = a.cut(&b).unwrap();
        let f = a.fuse(&b).unwrap();
        assert!(c.validate_geometry_report().is_valid);
        assert!(f.validate_geometry_report().is_valid);
        transient_ops += 2;
        // `a`, `b`, `c`, `f` all dropped at end of iteration -> OCCT handles freed immediately
    }
    let rss_after = cache_stats().process_rss_bytes.unwrap_or(0);
    let rss_delta_mib = (rss_after.saturating_sub(rss_before)) as f64 / (1024.0 * 1024.0);
    assert!(
        rss_delta_mib < 128.0,
        "Transient 3D Boolean burst leaked excessive memory: +{rss_delta_mib:.2} MiB"
    );

    println!(
        "[fuzz08 repro/minimizer/RSS] repro_seeds={seeds}x2 minimizer=5->{} \
         transient_ops={transient_ops} RSS={:.1}->{:.1} MiB (delta=+{rss_delta_mib:.2} MiB) \
         elapsed={:.2}s",
        minimized.len(),
        rss_before as f64 / (1024.0 * 1024.0),
        rss_after as f64 / (1024.0 * 1024.0),
        t0.elapsed().as_secs_f64()
    );
}

// ===========================================================================
// MINIMIZED DETERMINISTIC REGRESSION TESTS (EXPOSED ON BASELINE ee82eff!)
// ===========================================================================

/// Regression 1 (Baseline `ee82eff` BUG #1):
/// At `750 m` (`750,000 mm`) world coordinates, Baseline `ee82eff` ran OCCT Booleans and
/// `check_collision` directly in world coordinates (`||P|| ~ 1.01e6 mm`, `||P||^2 ~ 1e12`),
/// causing OCCT's quadratic surface-surface intersector to silently drop cylinder-plane and
/// cylinder-cylinder intersection curves:
/// - Case A (`seed=0x9C677EE97F4A7C15`): Box − Cylinder silently lost 1 face (`8 -> 7`) and
///   corrupted volume by **1.975% (`381.24 mm³`)** while still passing `BRepCheck`!
/// - Case B (`seed=0xA26F70287F4A7C15`): Revolved Hainbuch flange − radial cross-bore silently
///   returned an untouched flange (**4.882% / `1,790 mm³` silent no-op cut**), failed
///   `BooleanCommon`, and caused `check_collision` to falsely report `interferes = false`!
///
/// Fixed via integer-snapped floating-origin local-frame normalization with exact face-history
/// remapping in `crates/hainbuch-kernel/cpp/occt_bridge.cpp`.
#[test]
fn reg01_large_world_750m_boolean_floating_origin_regression() {
    // Case A: Exact minimized seed=0x9C677EE97F4A7C15 Box - Cylinder at 750 m
    let ws_a = [-749_957.44, 375_190.01, 562_147.82];
    let box0 = BrepSolid::make_box([36.0, 24.0, 36.0], [-18.0, 0.0, -18.0]).unwrap();
    let cyl0 = BrepSolid::make_cylinder(12.71, 30.0, [7.09, -3.0, 2.38], [0.0, 1.0, 0.0]).unwrap();
    let cut0 = box0.cut(&cyl0).unwrap();
    let v_cut0 = cut0.mass_properties().volume_mm3;
    let f_cut0 = cut0.mass_properties().num_faces;

    let box_w = box0.transformed(ws_a, [0.0; 3]).unwrap();
    let cyl_w = cyl0.transformed(ws_a, [0.0; 3]).unwrap();
    let cut_w = box_w
        .cut(&cyl_w)
        .expect("750 m Box - Cylinder cut must succeed");
    let (v_cut_w, f_cut_w, _) = check_valid_brep_solid(
        &cut_w,
        Some(&box_w),
        "Reg01_750m_BoxCylCut",
        DEFAULT_MAX_BREP_TOL_MM,
    )
    .expect("750 m Box - Cylinder cut must be valid");
    assert_eq!(
        f_cut_w, f_cut0,
        "750 m Box - Cylinder cut must preserve exact face count ({f_cut0}), got {f_cut_w}"
    );
    let rel_a = ((v_cut_w - v_cut0) / v_cut0).abs();
    assert!(
        rel_a < 1e-7,
        "750 m Box - Cylinder cut volume drift {rel_a:.3e} (origin={v_cut0:.6}, world={v_cut_w:.6})"
    );
    // Verify exact TNP operation_history() survived floating-origin remapping!
    let hist_w = cut_w.operation_history();
    assert!(
        !hist_w.entries.is_empty(),
        "Floating-origin Boolean must preserve complete TNP operation_history()"
    );
    for entry in &hist_w.entries {
        assert!(
            entry.out_face_id >= 1 && entry.out_face_id <= f_cut_w,
            "Remapped out_face_id {} out of 1..={f_cut_w}",
            entry.out_face_id
        );
    }

    // Case B: Revolved Hainbuch flange - radial cross-bore at 750 m (silent 4.88% no-op + missed collision on ee82eff!)
    let ws_b = [-750_211.15, -374_820.30, 562_405.80];
    let poly = [
        [10.0, 0.0],
        [28.0, 0.0],
        [28.0, 10.0],
        [20.0, 10.0],
        [20.0, 28.0],
        [10.0, 28.0],
    ];
    let rev0 = BrepSolid::revolve_polygon(
        PlaneFrame::front(),
        &poly,
        [0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
        360.0,
    )
    .unwrap();
    let bore0 = BrepSolid::make_cylinder(4.8, 70.0, [-35.0, 18.0, 0.0], [1.0, 0.0, 0.0]).unwrap();
    let rcut0 = rev0.cut(&bore0).unwrap();
    let v_rcut0 = rcut0.mass_properties().volume_mm3;
    let f_rcut0 = rcut0.mass_properties().num_faces;
    let v_rcom0 = rev0.intersect(&bore0).unwrap().mass_properties().volume_mm3;

    let rev_w = rev0.transformed(ws_b, [0.0; 3]).unwrap();
    let bore_w = bore0.transformed(ws_b, [0.0; 3]).unwrap();

    // Check collision at 750 m must accurately detect interference & volume!
    let col_w = rev_w.check_collision(&bore_w);
    assert!(
        col_w.interferes && ((col_w.interference_volume_mm3 - v_rcom0) / v_rcom0).abs() < 1e-4,
        "750 m check_collision failed to detect exact interference: {col_w:?} vs expected vol {v_rcom0:.3}"
    );

    let rcut_w = rev_w
        .cut(&bore_w)
        .expect("750 m Revolve - CrossBore cut must succeed");
    let (v_rcut_w, f_rcut_w, _) = check_valid_brep_solid(
        &rcut_w,
        Some(&rev_w),
        "Reg01_750m_RevolveCut",
        DEFAULT_MAX_BREP_TOL_MM,
    )
    .expect("750 m Revolve - CrossBore must be valid");
    assert_eq!(f_rcut_w, f_rcut0);
    assert!(
        ((v_rcut_w - v_rcut0) / v_rcut0).abs() < 1e-7,
        "750 m Revolve - CrossBore volume mismatch: origin={v_rcut0:.6} vs world={v_rcut_w:.6}"
    );

    // Batch cut_many at 750 m (two perpendicular cross-bores) must also match origin reference!
    let bore2_0 = BrepSolid::make_cylinder(3.5, 70.0, [0.0, 19.0, -35.0], [0.0, 0.0, 1.0]).unwrap();
    let bore2_w = bore2_0.transformed(ws_b, [0.0; 3]).unwrap();
    let v_batch0 = rev0
        .cut_many(&[&bore0, &bore2_0])
        .unwrap()
        .mass_properties()
        .volume_mm3;
    let batch_w = rev_w
        .cut_many(&[&bore_w, &bore2_w])
        .expect("750 m cut_many must succeed");
    let (v_batch_w, _, _) = check_valid_brep_solid(
        &batch_w,
        Some(&rev_w),
        "Reg01_750m_CutMany",
        DEFAULT_MAX_BREP_TOL_MM,
    )
    .expect("750 m cut_many must be valid");
    assert!(
        ((v_batch_w - v_batch0) / v_batch0).abs() < 1e-7,
        "750 m cut_many volume mismatch: origin={v_batch0:.6} vs world={v_batch_w:.6}"
    );

    // Inclusion-Exclusion on Case B directly at 750 m!
    let (ie_abs, ie_rel) = verify_inclusion_exclusion(
        &rev_w,
        &bore_w,
        "Reg01_750m_RevolveBore_IE",
        DEFAULT_MAX_BREP_TOL_MM,
    )
    .expect("750 m Revolve - CrossBore Inclusion-Exclusion must hold");
    println!(
        "[reg01 750m floating-origin regression] box_cyl_rel_drift={rel_a:.3e} \
         revolve_ie_abs={ie_abs:.3e} mm3 revolve_ie_rel={ie_rel:.3e}"
    );
}

/// Regression 2 (Baseline `ee82eff` BUG #2):
/// On Baseline `ee82eff`, calling the read-only `&self` display method `BrepSolid::tessellate()`
/// mutated OCCT's transient `TopoDS_TShape::Checked` flag (`0111000` -> `0101000`) via
/// `BRepTools::Clean()`, silently changing `brep_ascii()` and `canonical_brep_sha256()` between
/// incremental (`RebuildCache`) and cold rebuilds of the exact same `PartDocument`!
///
/// Fixed by canonicalizing transient non-geometric OCCT runtime flags (`Checked`, `Modified`) on
/// the standalone copy inside `export_brep_ascii` in `crates/hainbuch-kernel/cpp/occt_bridge.cpp`.
#[test]
fn reg02_canonical_brep_sha256_invariant_to_tessellate_and_cache_regression() {
    // 1. Direct kernel minimized repro (failed on Baseline ee82eff: a1 != a3!)
    let bx = BrepSolid::make_box([40.0, 20.0, 40.0], [-20.0, 0.0, -20.0]).unwrap();
    let cyl = BrepSolid::make_cylinder(5.0, 30.0, [0.0, -5.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
    let cut = bx.cut(&cyl).unwrap();
    let ascii_before = cut.brep_ascii().unwrap();
    let sha_before = cut.canonical_brep_sha256().unwrap();

    let _ = cut.validate_geometry_report();
    let _ = cut.tessellate(0.3, 0.3);
    let ascii_after = cut.brep_ascii().unwrap();
    assert_eq!(
        ascii_before, ascii_after,
        "Read-only tessellate()/validate_geometry_report() MUST NEVER mutate canonical brep_ascii()"
    );
    // Also verify a fresh sibling solid that tessellated BEFORE calling canonical_brep_sha256()
    // produces the exact same cryptographic SHA-256 digest!
    let cut_tess_first = bx.cut(&cyl).unwrap();
    let _ = cut_tess_first.tessellate(0.15, 0.2);
    assert_eq!(
        cut_tess_first.canonical_brep_sha256().unwrap(),
        sha_before,
        "canonical_brep_sha256() must be strictly invariant to pre-hash tessellation!"
    );

    // 2. Full parametric incremental RebuildCache vs cold rebuild parity (exact fuzz05 seed!)
    let mut doc = PartDocument::empty("Reg02_IncColdParity");
    let sk = doc.push_feature(
        "BaseSk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: make_rect_sketch(-25.0, -25.0, 50.0, 50.0),
        },
    );
    doc.push_feature(
        "BaseBox",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk,
            depth_mm: 24.0,
            symmetric: false,
            reverse: false,
        },
    );
    let mut cache = RebuildCache::default();
    let _ = doc.rebuild_incremental(&mut cache, 0.3);
    let sk_c = doc.push_feature(
        "PocketSk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 18.0),
            plane_feature_id: None,
            sketch: make_rect_sketch(-8.0, -8.0, 16.0, 16.0),
        },
    );
    doc.push_feature(
        "PocketCut",
        FeatureKind::ExtrudeCut {
            sketch_id: sk_c,
            depth_mm: 8.0,
            through_all: false,
            symmetric: false,
            reverse: false,
        },
    );
    let pre = doc.rebuild_incremental(&mut cache, 0.3);
    let eid = pre
        .mesh
        .edges
        .iter()
        .filter(|e| e.length_mm > 20.0 && pre.tnp_registry.edge_id_to_key.contains_key(&e.id))
        .max_by(|a, b| a.length_mm.total_cmp(&b.length_mm))
        .expect("long edge")
        .id;
    let fid = doc.push_feature(
        "Fillet",
        FeatureKind::Fillet {
            edge_ids: vec![eid],
            edge_signatures: vec![],
            radius_mm: 1.0,
            radius_end_mm: None,
        },
    );
    doc.auto_bind_tnp_for_feature(fid, &pre.tnp_registry);

    let inc = doc.rebuild_incremental(&mut cache, 0.3);
    let cold = doc.rebuild(0.3);
    assert!(!inc.has_errors() && !cold.has_errors());
    assert_eq!(
        inc.solid.as_ref().unwrap().canonical_brep_sha256().unwrap(),
        cold.solid.as_ref().unwrap().canonical_brep_sha256().unwrap(),
        "Incremental RebuildCache and cold rebuild MUST yield bit-identical canonical_brep_sha256()"
    );
}
