//! Exact rounding-free `u128` 2D geometric sign predicates for sketch branch preservation and
//! self-intersection / collinearity checks without floating-point cancellation flips.

/// Exact integer significand and base-2 exponent of a finite `f64` (`|v| = sig * 2^exp`).
#[inline]
fn significand_exponent(value: f64) -> (u64, i32) {
    let bits = value.to_bits();
    let frac = bits & ((1_u64 << 52) - 1);
    let exp = ((bits >> 52) & 0x7ff) as i32;
    if exp == 0 {
        (frac, -1074)
    } else {
        (frac | (1_u64 << 52), exp - 1075)
    }
}

/// Exact sign (`-1`, `0`, `+1`) of `a1 * b1 - a2 * b2` using rounding-free `u128` arithmetic.
#[must_use]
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

/// Exact Two-Diff expansion (`a - b = s + e`, Knuth 1969) for error-free coordinate differences.
#[inline]
fn two_diff(a: f64, b: f64) -> (f64, f64) {
    let s = a - b;
    let bv = s - a;
    let err = (a - (s - bv)) - (b + bv);
    (s, err)
}

/// Exact sign (`-1`, `0`, `+1`) of `sum_i sgn_i * u_i * v_i` in scaled little-endian `u64` limbs.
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

/// Exact 2D orientation sign of triangle `(a, b, c)`: `+1` CCW, `-1` CW, `0` strictly collinear.
///
/// Uses an error-free Two-Diff + `u128` fast path and falls back to exact multi-limb integer
/// arithmetic (directly on the 6 finite coordinate products if `two_diff` overflows), so it is
/// 100% exact across the entire finite `f64` domain `[-f64::MAX, +f64::MAX]`.
#[must_use]
pub fn orient2d_sign(a: [f64; 2], b: [f64; 2], c: [f64; 2]) -> Option<i32> {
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

    if ex1 == 0.0 && ey1 == 0.0 && ex2 == 0.0 && ey2 == 0.0 {
        return diff_products_sign(dx1, dy2, dy1, dx2);
    }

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
    exact_sum_of_products_sign(&terms)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sketch_orient2d_sign_handles_shewchuk_and_extreme_finite_overflow() {
        let sub = f64::from_bits(1);
        assert_eq!(
            orient2d_sign([-1e308, 0.0], [1e308, 0.0], [0.0, 1.0]),
            Some(1)
        );
        assert_eq!(
            orient2d_sign([-f64::MAX, -f64::MAX], [f64::MAX, f64::MAX], [0.0, sub]),
            Some(1)
        );
        assert_eq!(
            orient2d_sign([-f64::MAX, -f64::MAX], [f64::MAX, f64::MAX], [0.0, 0.0]),
            Some(0)
        );
        assert_eq!(
            orient2d_sign([2.0_f64.powi(-60), 0.0], [1.0, 1.0], [2.0, 2.0]),
            Some(-1)
        );
        assert_eq!(orient2d_sign([f64::NAN, 0.0], [1.0, 0.0], [0.0, 1.0]), None);
    }
}
