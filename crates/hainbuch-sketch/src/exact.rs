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

/// Exact 2D orientation sign of triangle `(a, b, c)`: `+1` CCW, `-1` CW, `0` strictly collinear.
#[must_use]
pub fn orient2d_sign(a: [f64; 2], b: [f64; 2], c: [f64; 2]) -> Option<i32> {
    diff_products_sign(b[0] - a[0], c[1] - a[1], b[1] - a[1], c[0] - a[0])
}
