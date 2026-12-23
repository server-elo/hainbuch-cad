//! Certified geometric arithmetic:
//! - Exact rounding-free `u128` IEEE-754 significand sign predicates ([`diff_products_sign`],
//!   [`orient2d_exact`]) that never flip sign under catastrophic cancellation.
//! - Outward-rounded IEEE-754 interval arithmetic ([`Ivl`]) using 1-ULP directed stepping
//!   (`f64::next_up` / `f64::next_down`) so every real result is strictly enclosed.
//! - [`ToleranceGrowthReport`] and [`SurfaceApproximationCertificate`] for certified B-Rep
//!   tolerance-growth tracking and approximation error proofs in the [`crate::evidence`] graph.

use serde::{Deserialize, Serialize};

/// Exact integer significand and base-2 exponent of a **finite** `f64`:
/// `|value| == significand * 2^exponent`.
///
/// Callers must verify `value.is_finite()` before invoking this helper.
#[inline]
pub fn significand_exponent(value: f64) -> (u64, i32) {
    let bits = value.to_bits();
    let frac = bits & ((1_u64 << 52) - 1);
    let exp = ((bits >> 52) & 0x7ff) as i32;
    if exp == 0 {
        (frac, -1074)
    } else {
        (frac | (1_u64 << 52), exp - 1075)
    }
}

/// Exact sign (`-1`, `0`, `+1`) of `sum_i sgn_i * u_i * v_i` computed via arbitrary-precision
/// scaled little-endian `u64` limbs over exact IEEE-754 significands (zero rounding, zero overflow
/// across the entire finite `f64` domain `[-f64::MAX, +f64::MAX]` including subnormals).
///
/// Returns `None` if any operand `u_i` or `v_i` is non-finite (`NaN` or `±Inf`).
fn exact_sum_of_products_sign(terms: &[(f64, f64, i32)]) -> Option<i32> {
    let mut nonzero: Vec<(i32, u128, i32)> = Vec::with_capacity(terms.len());
    let mut min_exp = i32::MAX;
    for &(u, v, sgn) in terms {
        if !u.is_finite() || !v.is_finite() {
            return None;
        }
        if sgn == 0 {
            continue;
        }
        let (su, eu) = significand_exponent(u);
        let (sv, ev) = significand_exponent(v);
        let prod = u128::from(su) * u128::from(sv);
        if prod == 0 {
            continue;
        }
        let psign = if u.is_sign_negative() == v.is_sign_negative() {
            sgn.signum()
        } else {
            -sgn.signum()
        };
        let exp = eu + ev;
        if exp < min_exp {
            min_exp = exp;
        }
        nonzero.push((psign, prod, exp));
    }
    if nonzero.is_empty() {
        return Some(0);
    }
    let max_exp = nonzero.iter().map(|&(_, _, e)| e).max().unwrap_or(min_exp);
    let max_shift = (max_exp - min_exp).max(0) as usize;
    let n_limbs = (max_shift + 192) / 64 + 3;
    let mut pos_limbs = vec![0_u64; n_limbs];
    let mut neg_limbs = vec![0_u64; n_limbs];
    for &(psign, prod, exp) in &nonzero {
        let bit_shift = (exp - min_exp) as usize;
        let word_idx = bit_shift / 64;
        let bit_rem = bit_shift % 64;
        let lo_word = prod as u64;
        let hi_word = (prod >> 64) as u64;
        let target = if psign > 0 {
            &mut pos_limbs
        } else {
            &mut neg_limbs
        };
        let add_shifted = |limbs: &mut [u64], idx: usize, val: u64| {
            let mut carry = u128::from(val);
            let mut k = idx;
            while carry > 0 && k < limbs.len() {
                let sum = u128::from(limbs[k]) + carry;
                limbs[k] = sum as u64;
                carry = sum >> 64;
                k += 1;
            }
        };
        if bit_rem == 0 {
            add_shifted(target, word_idx, lo_word);
            add_shifted(target, word_idx + 1, hi_word);
        } else {
            add_shifted(target, word_idx, lo_word << bit_rem);
            add_shifted(
                target,
                word_idx + 1,
                (lo_word >> (64 - bit_rem)) | (hi_word << bit_rem),
            );
            add_shifted(target, word_idx + 2, hi_word >> (64 - bit_rem));
        }
    }
    for k in (0..n_limbs).rev() {
        if pos_limbs[k] != neg_limbs[k] {
            return Some(if pos_limbs[k] > neg_limbs[k] { 1 } else { -1 });
        }
    }
    Some(0)
}

/// Exact rounding-free sign of `a1 * b1 - a2 * b2` (`-1`, `0`, or `+1`) computed in exact `u128`
/// significand arithmetic (zero floating-point rounding or underflow/overflow cancellation).
///
/// Returns `None` if any operand is non-finite (`NaN` or `±Inf`).
pub fn diff_products_sign(a1: f64, b1: f64, a2: f64, b2: f64) -> Option<i32> {
    fn product_key(a: f64, b: f64) -> (i32, (i32, u128)) {
        let (sa, ea) = significand_exponent(a);
        let (sb, eb) = significand_exponent(b);
        let prod = u128::from(sa) * u128::from(sb);
        if prod == 0 {
            return (0, (0, 0));
        }
        let sign = if a.is_sign_negative() == b.is_sign_negative() {
            1
        } else {
            -1
        };
        let shift = prod.leading_zeros();
        (sign, (ea + eb + 127 - shift as i32, prod << shift))
    }

    if ![a1, b1, a2, b2].into_iter().all(f64::is_finite) {
        return None;
    }
    let (s1, p1) = product_key(a1, b1);
    let (s2, p2) = product_key(a2, b2);
    Some(match s1.cmp(&s2) {
        std::cmp::Ordering::Less => -1,
        std::cmp::Ordering::Greater => 1,
        std::cmp::Ordering::Equal => match p1.cmp(&p2) {
            std::cmp::Ordering::Less => -s1,
            std::cmp::Ordering::Equal => 0,
            std::cmp::Ordering::Greater => s1,
        },
    })
}

/// Exact Two-Sum expansion (`a + b = s + e`, Knuth 1969) for error-free coordinate differences.
#[inline]
fn two_diff(a: f64, b: f64) -> (f64, f64) {
    let s = a - b;
    let bv = s - a;
    let err = (a - (s - bv)) - (b + bv);
    (s, err)
}

/// Exact 2D triangle orientation predicate (`sign((b - a) × (c - a))` in `{-1, 0, +1}`).
///
/// Uses an error-free Two-Diff + `u128` exact product comparison fast-path, falling back to
/// exact multi-term Shewchuk expansion when coordinate differences themselves suffer rounding.
pub fn orient2d_exact(a: [f64; 2], b: [f64; 2], c: [f64; 2]) -> Option<i32> {
    if ![a[0], a[1], b[0], b[1], c[0], c[1]]
        .into_iter()
        .all(f64::is_finite)
    {
        return None;
    }
    let (dx1, ex1) = two_diff(b[0], a[0]);
    let (dy1, ey1) = two_diff(b[1], a[1]);
    let (dx2, ex2) = two_diff(c[0], a[0]);
    let (dy2, ey2) = two_diff(c[1], a[1]);

    // Guard against intermediate `two_diff` overflow on extreme finite coordinates (e.g. ±1e308):
    // evaluate the algebraically identical 6-product expansion directly on the finite inputs
    // `bx*cy - bx*ay - ax*cy - by*cx + by*ax + ay*cx` (zero intermediate overflow possible).
    if ![dx1, ex1, dy1, ey1, dx2, ex2, dy2, ey2]
        .into_iter()
        .all(f64::is_finite)
    {
        let raw_terms = [
            (b[0], c[1], 1i32),
            (b[0], a[1], -1),
            (a[0], c[1], -1),
            (b[1], c[0], -1),
            (b[1], a[0], 1),
            (a[1], c[0], 1),
        ];
        return exact_sum_of_products_sign(&raw_terms);
    }

    // When differences are exact (the common case when coordinates are within a factor of 2 or
    // cleanly representable), `diff_products_sign` is 100% mathematically exact!
    if ex1 == 0.0 && ey1 == 0.0 && ex2 == 0.0 && ey2 == 0.0 {
        return diff_products_sign(dx1, dy2, dy1, dx2);
    }

    // General exact expansion: det = (dx1 + ex1)*(dy2 + ey2) - (dy1 + ey1)*(dx2 + ex2)
    let terms = [
        (dx1, dy2, 1i32),
        (dx1, ey2, 1),
        (ex1, dy2, 1),
        (ex1, ey2, 1),
        (dy1, dx2, -1),
        (dy1, ex2, -1),
        (ey1, dx2, -1),
        (ey1, ex2, -1),
    ];
    // Evaluate outward-rounded interval first for fast certified sign; if zero is enclosed, use exact integer sum.
    let mut ivl = Ivl::ZERO;
    for &(u, v, sgn) in &terms {
        let p = Ivl::point(u) * Ivl::point(v);
        ivl = if sgn > 0 { ivl + p } else { ivl - p };
    }
    if ivl.is_finite() {
        if ivl.lo > 0.0 {
            return Some(1);
        }
        if ivl.hi < 0.0 {
            return Some(-1);
        }
    }
    exact_sum_of_products_sign(&terms)
}

/// Outward-rounded closed real interval `[lo, hi]` with 1-ULP directed IEEE-754 rounding.
///
/// Every operation guarantees that for all real `x in self` and `y in other`, the true real
/// value `x op y` lies strictly inside the returned interval `[lo, hi]`.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Ivl {
    pub lo: f64,
    pub hi: f64,
}

impl Ivl {
    pub const ZERO: Self = Self { lo: 0.0, hi: 0.0 };
    pub const WHOLE: Self = Self {
        lo: f64::NEG_INFINITY,
        hi: f64::INFINITY,
    };

    #[inline]
    pub const fn point(v: f64) -> Self {
        Self { lo: v, hi: v }
    }

    #[inline]
    pub fn new(lo: f64, hi: f64) -> Self {
        if lo.is_finite() && hi.is_finite() && lo <= hi {
            Self { lo, hi }
        } else {
            Self::WHOLE
        }
    }

    /// Creates a strictly outward-rounded interval enclosing `[center - radius, center + radius]`.
    ///
    /// Unlike `Ivl::new(center - radius, center + radius)`, stepping outward by 1 ULP guarantees
    /// enclosure even when `radius < 0.5 * ULP(center)` or `center ± radius` rounds inward.
    #[inline]
    pub fn ball(center: f64, radius: f64) -> Self {
        if !center.is_finite() || !radius.is_finite() || radius < 0.0 {
            return Self::WHOLE;
        }
        if radius == 0.0 {
            return Self::point(center);
        }
        Self::outward(center - radius, center + radius)
    }

    /// Clamps the lower bound to `0.0` for expressions mathematically proven to be non-negative
    /// (e.g., sums of squares `x^2 + y^2 + z^2`), preventing tiny `-5e-324` outward rounding
    /// artifacts from turning subsequent [`Self::sqrt`] calls into [`Self::WHOLE`].
    #[inline]
    pub fn clamp_nonneg(self) -> Self {
        if !self.is_finite() || self.hi < 0.0 {
            Self::WHOLE
        } else {
            Self {
                lo: self.lo.max(0.0),
                hi: self.hi,
            }
        }
    }

    /// Encloses a computed `[lo, hi]` outward by 1 ULP on each side.
    #[inline]
    fn outward(lo: f64, hi: f64) -> Self {
        if lo.is_finite() && hi.is_finite() && lo <= hi {
            Self {
                lo: lo.next_down(),
                hi: hi.next_up(),
            }
        } else {
            Self::WHOLE
        }
    }

    #[inline]
    pub fn is_finite(self) -> bool {
        self.lo.is_finite() && self.hi.is_finite() && self.lo <= self.hi
    }

    #[inline]
    pub fn width(self) -> f64 {
        if self.is_finite() {
            (self.hi - self.lo).max(0.0)
        } else {
            f64::INFINITY
        }
    }

    #[inline]
    pub fn contains_zero(self) -> bool {
        !self.is_finite() || (self.lo <= 0.0 && self.hi >= 0.0)
    }

    #[inline]
    pub fn abs_upper(self) -> f64 {
        if self.is_finite() {
            self.lo.abs().max(self.hi.abs())
        } else {
            f64::INFINITY
        }
    }

    #[inline]
    pub fn square(self) -> Self {
        if !self.is_finite() {
            return Self::WHOLE;
        }
        let min_a = if self.contains_zero() {
            0.0
        } else {
            self.lo.abs().min(self.hi.abs())
        };
        let max_a = self.lo.abs().max(self.hi.abs());
        Self {
            lo: (min_a * min_a).next_down().max(0.0),
            hi: (max_a * max_a).next_up(),
        }
    }

    #[inline]
    pub fn sqrt(self) -> Self {
        if !self.is_finite() || self.lo < 0.0 {
            return Self::WHOLE;
        }
        Self {
            lo: self.lo.sqrt().next_down().max(0.0),
            hi: self.hi.sqrt().next_up(),
        }
    }

    /// Square root for quantities mathematically proven to be non-negative (such as sums of squares).
    /// Clamps tiny negative outward-rounding artifacts at `0.0` while still rejecting strictly negative intervals.
    #[inline]
    pub fn sqrt_nonneg(self) -> Self {
        self.clamp_nonneg().sqrt()
    }

    /// Certified upper bound on Euclidean norm `||[x, y, z]||_2` of an interval 3D vector.
    pub fn norm3_upper(v: [Self; 3]) -> f64 {
        (v[0].square() + v[1].square() + v[2].square())
            .sqrt_nonneg()
            .hi
    }

    /// Certified enclosure of `||p - q||_2` between two 3D points each carrying +/- `tol` uncertainty.
    ///
    /// Input uncertainty balls are outward-rounded via [`Self::ball`] and the non-negative sum of
    /// squares uses [`Self::sqrt_nonneg`], so identical points yield a tight finite interval enclosing `0.0`.
    pub fn distance3_certified(p: [f64; 3], p_tol: f64, q: [f64; 3], q_tol: f64) -> Self {
        if !p_tol.is_finite() || !q_tol.is_finite() {
            return Self::WHOLE;
        }
        let ep = p_tol.abs();
        let eq = q_tol.abs();
        let dx = Self::ball(p[0], ep) - Self::ball(q[0], eq);
        let dy = Self::ball(p[1], ep) - Self::ball(q[1], eq);
        let dz = Self::ball(p[2], ep) - Self::ball(q[2], eq);
        (dx.square() + dy.square() + dz.square()).sqrt_nonneg()
    }
}

impl std::ops::Add for Ivl {
    type Output = Self;

    #[inline]
    fn add(self, other: Self) -> Self {
        if !self.is_finite() || !other.is_finite() {
            Self::WHOLE
        } else {
            let mut out = Self::outward(self.lo + other.lo, self.hi + other.hi);
            if out.is_finite() {
                if self.lo >= 0.0 && other.lo >= 0.0 {
                    out.lo = out.lo.max(0.0);
                }
                if self.hi <= 0.0 && other.hi <= 0.0 {
                    out.hi = out.hi.min(0.0);
                }
            }
            out
        }
    }
}

impl std::ops::Neg for Ivl {
    type Output = Self;

    #[inline]
    fn neg(self) -> Self {
        Self {
            lo: -self.hi,
            hi: -self.lo,
        }
    }
}

impl std::ops::Sub for Ivl {
    type Output = Self;

    #[inline]
    fn sub(self, other: Self) -> Self {
        self + (-other)
    }
}

impl std::ops::Mul for Ivl {
    type Output = Self;

    #[inline]
    fn mul(self, other: Self) -> Self {
        if !self.is_finite() || !other.is_finite() {
            return Self::WHOLE;
        }
        let p = [
            self.lo * other.lo,
            self.lo * other.hi,
            self.hi * other.lo,
            self.hi * other.hi,
        ];
        let mut lo = f64::INFINITY;
        let mut hi = f64::NEG_INFINITY;
        for &v in &p {
            if !v.is_finite() {
                return Self::WHOLE;
            }
            if v < lo {
                lo = v;
            }
            if v > hi {
                hi = v;
            }
        }
        Self::outward(lo, hi)
    }
}

impl std::ops::Div for Ivl {
    type Output = Self;

    #[inline]
    fn div(self, other: Self) -> Self {
        if !self.is_finite() || !other.is_finite() || other.contains_zero() {
            return Self::WHOLE;
        }
        let q = [
            self.lo / other.lo,
            self.lo / other.hi,
            self.hi / other.lo,
            self.hi / other.hi,
        ];
        let mut lo = f64::INFINITY;
        let mut hi = f64::NEG_INFINITY;
        for &v in &q {
            if !v.is_finite() {
                return Self::WHOLE;
            }
            if v < lo {
                lo = v;
            }
            if v > hi {
                hi = v;
            }
        }
        Self::outward(lo, hi)
    }
}

/// Audit record of B-Rep local tolerance growth across a CAD operation (Boolean, Fillet, Heal, etc.).
///
/// Follows the SolidCore invariant: local B-Rep tolerance growth must be explicitly recorded and
/// audited against a certified bound rather than silently widened.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ToleranceGrowthReport {
    pub before_max_tol_mm: f64,
    pub after_max_tol_mm: f64,
    pub delta_max_tol_mm: f64,
    pub growth_ratio: f64,
    pub certified_limit_mm: f64,
    pub within_certified_bound: bool,
    pub summary_de: String,
}

impl ToleranceGrowthReport {
    pub fn evaluate(
        before_max_tol_mm: f64,
        after_max_tol_mm: f64,
        certified_limit_mm: f64,
    ) -> Self {
        let before = if before_max_tol_mm.is_finite() && before_max_tol_mm >= 0.0 {
            before_max_tol_mm
        } else {
            0.0
        };
        let after = if after_max_tol_mm.is_finite() && after_max_tol_mm >= 0.0 {
            after_max_tol_mm
        } else {
            f64::INFINITY
        };
        let limit_valid = certified_limit_mm.is_finite() && certified_limit_mm > 0.0;
        let limit = if limit_valid {
            certified_limit_mm
        } else {
            f64::NAN
        };
        let delta = (after - before).max(0.0);
        let ratio = if before > 1e-12 {
            after / before
        } else if after <= 1e-12 {
            1.0
        } else {
            f64::INFINITY
        };
        // Interval-certified check: fail closed if limit is non-finite/non-positive or after is non-finite
        let after_ivl = Ivl::point(after) + Ivl::point(0.0);
        let within = limit_valid && after_ivl.is_finite() && after_ivl.hi <= limit;
        let summary_de = if !limit_valid {
            "WARNUNG Toleranzwachstums-Zertifikat ungueltig: certified_limit_mm muss endlich und > 0 sein".into()
        } else if within {
            format!(
                "Toleranzwachstum zertifiziert: {before:.6} -> {after:.6} mm (Faktor {ratio:.2}x <= Grenze {limit:.6} mm)"
            )
        } else {
            format!(
                "WARNUNG Toleranzwachstum ueberschreitet Zertifikatsgrenze: {before:.6} -> {after:.6} mm (> {limit:.6} mm)"
            )
        };
        Self {
            before_max_tol_mm: before,
            after_max_tol_mm: after,
            delta_max_tol_mm: delta,
            growth_ratio: ratio,
            certified_limit_mm: limit,
            within_certified_bound: within,
            summary_de,
        }
    }
}

/// Certified upper bound on surface/tessellation approximation error `||S(u,v) - B(u,v)|| <= epsilon_max_mm`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SurfaceApproximationCertificate {
    /// Certified upper bound `epsilon_max` (mm) including local B-Rep tolerance + chordal sag + rounding.
    pub certified_max_error_mm: f64,
    /// Local B-Rep face/edge/vertex tolerance contribution (mm).
    pub brep_tolerance_bound_mm: f64,
    /// Measured/enclosed chordal or surface approximation sag (mm).
    pub approximation_sag_mm: f64,
    /// Requested engineering target tolerance (mm).
    pub target_tolerance_mm: f64,
    /// `true` iff `certified_max_error_mm <= target_tolerance_mm` (proved under outward interval rounding).
    pub certificate_proved: bool,
    pub tolerance_growth: Option<ToleranceGrowthReport>,
}

impl SurfaceApproximationCertificate {
    /// Constructs an outward-rounded interval certificate combining B-Rep tolerance and sag.
    /// Fails closed (`certificate_proved = false`, `certified_max_error_mm = +Inf`) on any
    /// non-finite or negative input tolerance/sag (never coalesces `NaN` to `0.0`).
    pub fn certify(
        brep_tolerance_bound_mm: f64,
        approximation_sag_mm: f64,
        target_tolerance_mm: f64,
        tolerance_growth: Option<ToleranceGrowthReport>,
    ) -> Self {
        let inputs_valid = brep_tolerance_bound_mm.is_finite()
            && brep_tolerance_bound_mm >= 0.0
            && approximation_sag_mm.is_finite()
            && approximation_sag_mm >= 0.0;
        let sum_ivl = if inputs_valid {
            Ivl::point(brep_tolerance_bound_mm) + Ivl::point(approximation_sag_mm)
        } else {
            Ivl::WHOLE
        };
        let certified_max_error_mm = sum_ivl.hi;
        let growth_ok = tolerance_growth
            .as_ref()
            .is_none_or(|g| g.within_certified_bound);
        let certificate_proved = inputs_valid
            && sum_ivl.is_finite()
            && target_tolerance_mm.is_finite()
            && target_tolerance_mm > 0.0
            && certified_max_error_mm <= target_tolerance_mm
            && growth_ok;
        Self {
            certified_max_error_mm,
            brep_tolerance_bound_mm: if brep_tolerance_bound_mm.is_finite()
                && brep_tolerance_bound_mm >= 0.0
            {
                brep_tolerance_bound_mm
            } else {
                f64::INFINITY
            },
            approximation_sag_mm: if approximation_sag_mm.is_finite() && approximation_sag_mm >= 0.0
            {
                approximation_sag_mm
            } else {
                f64::INFINITY
            },
            target_tolerance_mm,
            certificate_proved,
            tolerance_growth,
        }
    }
}

/// Audits local OCCT B-Rep tolerance growth between `before` and `after` solids against `certified_limit_mm`.
pub fn audit_brep_tolerance_growth(
    before: &hainbuch_kernel::BrepSolid,
    after: &hainbuch_kernel::BrepSolid,
    certified_limit_mm: f64,
) -> ToleranceGrowthReport {
    ToleranceGrowthReport::evaluate(
        before.max_local_tolerance_mm(),
        after.max_local_tolerance_mm(),
        certified_limit_mm,
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn exact_u128_diff_products_and_orient2d_resist_catastrophic_cancellation() {
        // Classic Shewchuk near-collinear cancellation: f64 naive `a1*b1 - a2*b2` rounds to 0,
        // while exact `u128` significand arithmetic proves the true nonzero sign!
        let a1 = 1.0 + f64::EPSILON;
        let b1 = 1.0 + 2.0 * f64::EPSILON;
        let a2 = 1.0 + 3.0 * f64::EPSILON;
        let b2 = 1.0;
        // True value = (1 + e)(1 + 2e) - (1 + 3e) = 2e^2 > 0!
        assert_eq!(a1 * b1 - a2 * b2, 0.0); // naive f64 loses the sign!
        assert_eq!(diff_products_sign(a1, b1, a2, b2), Some(1));
        assert_eq!(diff_products_sign(a2, b2, a1, b1), Some(-1));
        assert_eq!(diff_products_sign(a1, b1, a1, b1), Some(0));

        // Near-collinear 2D orientation at large world offset (1e6 mm):
        // Use 1 ULP at 1e6 (`u = 2^-33 ≈ 1.16e-10`) so p0, p1, p2 are distinct f64 points whose
        // naive cross product cancels completely to 0.0 (`2*u^2 ≈ 2.7e-20 < f64::EPSILON`),
        // while `orient2d_exact` proves the true +1 / -1 sign!
        let u = (1e6_f64 + 1.0).next_up() - (1e6_f64 + 1.0);
        let p0 = [1e6, 1e6];
        let p1 = [1e6 + 1.0 + u, 1e6 + 1.0];
        let p2 = [1e6 + 1.0 + 3.0 * u, 1e6 + 1.0 + 2.0 * u];
        let naive_det = (p1[0] - p0[0]) * (p2[1] - p0[1]) - (p1[1] - p0[1]) * (p2[0] - p0[0]);
        assert_eq!(naive_det, 0.0);
        assert_eq!(orient2d_exact(p0, p1, p2), Some(1));
        assert_eq!(orient2d_exact(p0, p2, p1), Some(-1));

        // Also exercise exact multi-limb Shewchuk fallback where `two_diff` has nonzero rounding error:
        let eps_small = 2.0_f64.powi(-60);
        assert_eq!(
            orient2d_exact([eps_small, 0.0], [1.0, 1.0], [2.0, 2.0]),
            Some(-1)
        );
        assert_eq!(
            orient2d_exact([-eps_small, 0.0], [1.0, 1.0], [2.0, 2.0]),
            Some(1)
        );
    }

    #[test]
    fn outward_rounded_interval_encloses_true_values() {
        let a = Ivl::point(1.0) / Ivl::point(3.0);
        assert!(a.lo < 1.0 / 3.0 || (a.lo - 1.0 / 3.0).abs() <= f64::EPSILON);
        assert!(a.lo < a.hi);
        let prod = a * Ivl::point(3.0);
        assert!(prod.lo <= 1.0 && prod.hi >= 1.0);
    }

    #[test]
    fn distance3_identical_points_and_sub_ulp_ball_stay_finite_and_sound() {
        // P0 audit regression: identical points with 0 tolerance must NOT yield Ivl::WHOLE!
        let d0 = Ivl::distance3_certified([1.0, 2.0, 3.0], 0.0, [1.0, 2.0, 3.0], 0.0);
        assert!(
            d0.is_finite(),
            "identical point distance must be finite, got {d0:?}"
        );
        assert_eq!(d0.lo, 0.0);
        assert!(d0.hi >= 0.0 && d0.hi < 1e-150);

        // Identical points with tiny tolerance
        let dt = Ivl::distance3_certified([10.0, -5.0, 2.5], 1e-6, [10.0, -5.0, 2.5], 1e-6);
        assert!(dt.is_finite() && dt.lo == 0.0 && dt.hi >= 2e-6 * 3.0_f64.sqrt());

        // Sub-ULP tolerance ball at large coordinate 1e6 (1 ULP at 1e6 is ~1.16e-10 > 1e-14):
        // outward rounding must strictly enclose [1e6 - 1e-14, 1e6 + 1e-14]!
        let b = Ivl::ball(1e6, 1e-14);
        assert!(b.is_finite());
        assert!(b.lo < 1e6 && b.hi > 1e6);

        // Non-negative clamping vs genuinely negative intervals
        assert!(!Ivl::new(-1.0, -0.5).sqrt().is_finite());
        assert!(!Ivl::new(-1.0, -0.5).sqrt_nonneg().is_finite());
        let s_nn = Ivl::new(-1e-320, 4.0).sqrt_nonneg();
        assert!(s_nn.is_finite() && s_nn.lo == 0.0 && s_nn.hi >= 2.0);
        assert!(!Ivl::distance3_certified([0.0; 3], f64::NAN, [1.0; 3], 0.0).is_finite());
    }

    /// Independent exact arbitrary-precision dyadic-rational reference evaluator for `orient2d`
    /// using base-2^32 schoolbook arithmetic (completely independent of `orient2d_exact`).
    fn independent_rational_orient2d_ref(a: [f64; 2], b: [f64; 2], c: [f64; 2]) -> i32 {
        fn add_scaled(limbs: &mut Vec<u32>, bit_shift: usize, val: u128) {
            let word = bit_shift / 32;
            let rem = bit_shift % 32;
            if limbs.len() < word + 6 {
                limbs.resize(word + 6, 0);
            }
            let parts = [
                (val & 0xffff_ffff) as u64,
                ((val >> 32) & 0xffff_ffff) as u64,
                ((val >> 64) & 0xffff_ffff) as u64,
                ((val >> 96) & 0xffff_ffff) as u64,
            ];
            for (i, &p) in parts.iter().enumerate() {
                if p == 0 {
                    continue;
                }
                let shifted_lo = (p << rem) & 0xffff_ffff;
                let shifted_hi = p >> (32 - rem);
                let mut carry = shifted_lo;
                let mut k = word + i;
                while carry > 0 {
                    if k >= limbs.len() {
                        limbs.push(0);
                    }
                    let sum = u64::from(limbs[k]) + carry;
                    limbs[k] = (sum & 0xffff_ffff) as u32;
                    carry = sum >> 32;
                    k += 1;
                }
                if rem > 0 && shifted_hi > 0 {
                    let mut carry2 = shifted_hi;
                    let mut k2 = word + i + 1;
                    while carry2 > 0 {
                        if k2 >= limbs.len() {
                            limbs.push(0);
                        }
                        let sum = u64::from(limbs[k2]) + carry2;
                        limbs[k2] = (sum & 0xffff_ffff) as u32;
                        carry2 = sum >> 32;
                        k2 += 1;
                    }
                }
            }
        }

        // Exact det = bx*cy - bx*ay - ax*cy - by*cx + by*ax + ay*cx
        let raw = [
            (b[0], c[1], 1i32),
            (b[0], a[1], -1),
            (a[0], c[1], -1),
            (b[1], c[0], -1),
            (b[1], a[0], 1),
            (a[1], c[0], 1),
        ];
        let mut items = Vec::new();
        let mut min_e = i32::MAX;
        for &(u, v, sgn) in &raw {
            let (su, eu) = significand_exponent(u);
            let (sv, ev) = significand_exponent(v);
            let prod = u128::from(su) * u128::from(sv);
            if prod == 0 {
                continue;
            }
            let ps = if u.is_sign_negative() == v.is_sign_negative() {
                sgn
            } else {
                -sgn
            };
            let e = eu + ev;
            min_e = min_e.min(e);
            items.push((ps, prod, e));
        }
        let mut pos = Vec::new();
        let mut neg = Vec::new();
        for (ps, prod, e) in items {
            let shift = (e - min_e) as usize;
            if ps > 0 {
                add_scaled(&mut pos, shift, prod);
            } else {
                add_scaled(&mut neg, shift, prod);
            }
        }
        let n = pos.len().max(neg.len());
        for k in (0..n).rev() {
            let pv = pos.get(k).copied().unwrap_or(0);
            let nv = neg.get(k).copied().unwrap_or(0);
            if pv != nv {
                return if pv > nv { 1 } else { -1 };
            }
        }
        0
    }

    #[test]
    fn orient2d_exact_handles_extreme_overflow_coordinates_and_matches_rational_ref() {
        type OrientCase = ([f64; 2], [f64; 2], [f64; 2], i32);
        let sub = f64::from_bits(1); // 5e-324 smallest positive subnormal
        let cases: &[OrientCase] = &[
            // Extreme finite coordinates where `two_diff(1e308, -1e308)` overflows to +Inf / NaN!
            ([-1e308, 0.0], [1e308, 0.0], [0.0, 1.0], 1),
            ([-1e308, 0.0], [1e308, 0.0], [0.0, -1.0], -1),
            ([-1e308, -1e308], [1e308, 1e308], [0.0, 0.0], 0),
            ([-f64::MAX, -f64::MAX], [f64::MAX, f64::MAX], [0.0, sub], 1),
            ([-f64::MAX, -f64::MAX], [f64::MAX, f64::MAX], [sub, 0.0], -1),
            // Subnormal triangle
            ([0.0, 0.0], [sub, 0.0], [0.0, sub], 1),
            ([0.0, 0.0], [0.0, sub], [sub, 0.0], -1),
            // Classic Shewchuk near-collinear stress points
            (
                [0.5, 0.5],
                [12.0, 12.0],
                [24.0, 24.0 + 2.0_f64.powi(-48)],
                1,
            ),
            (
                [0.5, 0.5],
                [12.0, 12.0],
                [24.0, 24.0 - 2.0_f64.powi(-48)],
                -1,
            ),
            ([2.0_f64.powi(-60), 0.0], [1.0, 1.0], [2.0, 2.0], -1),
        ];
        for &(a, b, c, expected) in cases {
            let ref_s = independent_rational_orient2d_ref(a, b, c);
            assert_eq!(ref_s, expected, "reference mismatch on {a:?} {b:?} {c:?}");
            assert_eq!(
                orient2d_exact(a, b, c),
                Some(expected),
                "orient2d_exact failed on {a:?} {b:?} {c:?}"
            );
            // Anti-symmetry check under swap(b, c)
            assert_eq!(orient2d_exact(a, c, b), Some(-expected));
        }
        // Non-finite inputs must cleanly return None
        assert_eq!(
            orient2d_exact([f64::NAN, 0.0], [1.0, 0.0], [0.0, 1.0]),
            None
        );
        assert_eq!(
            orient2d_exact([f64::INFINITY, 0.0], [1.0, 0.0], [0.0, 1.0]),
            None
        );
    }
}
