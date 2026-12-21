//! Forward-mode automatic differentiation (dual numbers) for exact constraint Jacobians.

use std::ops::{Add, Div, Mul, Neg, Sub};

pub(crate) const NV: usize = 8;

#[derive(Clone, Copy, Debug)]
pub(crate) struct Dual {
    pub v: f64,
    pub d: [f64; NV],
}

impl Dual {
    pub(crate) fn var(v: f64, k: usize) -> Self {
        let mut d = [0.0; NV];
        if k < NV {
            d[k] = 1.0;
        }
        Self { v, d }
    }
}

pub(crate) trait Real:
    Copy
    + Add<Output = Self>
    + Sub<Output = Self>
    + Mul<Output = Self>
    + Div<Output = Self>
    + Neg<Output = Self>
{
    fn cst(v: f64) -> Self;
    #[allow(dead_code)]
    fn val(self) -> f64;
    fn sqrt(self) -> Self;
    #[allow(dead_code)]
    fn abs(self) -> Self;
    #[allow(dead_code)]
    fn max_c(self, c: f64) -> Self;
    fn atan2(self, other: Self) -> Self;
}

impl Real for f64 {
    fn cst(v: f64) -> Self {
        v
    }
    fn val(self) -> f64 {
        self
    }
    fn sqrt(self) -> Self {
        f64::sqrt(self)
    }
    fn abs(self) -> Self {
        f64::abs(self)
    }
    fn max_c(self, c: f64) -> Self {
        if self < c {
            c
        } else {
            self
        }
    }
    fn atan2(self, other: Self) -> Self {
        f64::atan2(self, other)
    }
}

impl Add for Dual {
    type Output = Self;
    fn add(self, rhs: Self) -> Self {
        let mut d = [0.0; NV];
        for i in 0..NV {
            d[i] = self.d[i] + rhs.d[i];
        }
        Self {
            v: self.v + rhs.v,
            d,
        }
    }
}

impl Sub for Dual {
    type Output = Self;
    fn sub(self, rhs: Self) -> Self {
        let mut d = [0.0; NV];
        for i in 0..NV {
            d[i] = self.d[i] - rhs.d[i];
        }
        Self {
            v: self.v - rhs.v,
            d,
        }
    }
}

impl Mul for Dual {
    type Output = Self;
    fn mul(self, rhs: Self) -> Self {
        let mut d = [0.0; NV];
        for i in 0..NV {
            d[i] = self.d[i] * rhs.v + rhs.d[i] * self.v;
        }
        Self {
            v: self.v * rhs.v,
            d,
        }
    }
}

impl Div for Dual {
    type Output = Self;
    fn div(self, rhs: Self) -> Self {
        if !self.v.is_finite() || !rhs.v.is_finite() {
            return Self::cst(f64::NAN);
        }
        if rhs.v.abs() < 1e-15 {
            return Self::cst(0.0);
        }
        let inv = 1.0 / rhs.v;
        let inv_sq = inv * inv;
        let mut d = [0.0; NV];
        for i in 0..NV {
            d[i] = (self.d[i] * rhs.v - self.v * rhs.d[i]) * inv_sq;
        }
        Self { v: self.v * inv, d }
    }
}

impl Neg for Dual {
    type Output = Self;
    fn neg(self) -> Self {
        let mut d = [0.0; NV];
        for i in 0..NV {
            d[i] = -self.d[i];
        }
        Self { v: -self.v, d }
    }
}

impl Real for Dual {
    fn cst(v: f64) -> Self {
        Self { v, d: [0.0; NV] }
    }
    fn val(self) -> f64 {
        self.v
    }
    fn sqrt(self) -> Self {
        if !self.v.is_finite() {
            return Self::cst(f64::NAN);
        }
        if self.v <= 0.0 {
            return Self::cst(0.0);
        }
        let r = self.v.sqrt();
        let mut d = [0.0; NV];
        let s = 0.5 / r.max(1e-12);
        for i in 0..NV {
            d[i] = self.d[i] * s;
        }
        Self { v: r, d }
    }
    fn abs(self) -> Self {
        if self.v < 0.0 {
            -self
        } else {
            self
        }
    }
    fn max_c(self, c: f64) -> Self {
        if self.v < c {
            Self::cst(c)
        } else {
            self
        }
    }
    fn atan2(self, other: Self) -> Self {
        let v = self.v.atan2(other.v);
        let r2 = other.v * other.v + self.v * self.v;
        let mut d = [0.0; NV];
        if r2.is_finite() && r2 >= 1e-30 {
            let inv = 1.0 / r2;
            for i in 0..NV {
                d[i] = (other.v * self.d[i] - self.v * other.d[i]) * inv;
            }
        }
        Self { v, d }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dual_sqrt_norm_derivatives() {
        let x = Dual::var(3.0, 0);
        let y = Dual::var(4.0, 1);
        let z = (x * x + y * y).sqrt();
        assert!((z.val() - 5.0).abs() < 1e-12);
        assert!((z.d[0] - 0.6).abs() < 1e-12);
        assert!((z.d[1] - 0.8).abs() < 1e-12);
        assert!(z.d[2].abs() < 1e-12);
        assert!((<f64 as Real>::cst(2.0).val() - 2.0).abs() < 1e-12);
    }

    #[test]
    fn dual_atan2_derivatives() {
        let x = Dual::var(3.0, 0);
        let y = Dual::var(4.0, 1);
        let a = y.atan2(x);
        assert!((a.val() - 4.0_f64.atan2(3.0)).abs() < 1e-12);
        // d(atan2(y,x))/dx = -y / (x^2 + y^2) = -4/25
        // d(atan2(y,x))/dy =  x / (x^2 + y^2) =  3/25
        assert!((a.d[0] - (-4.0 / 25.0)).abs() < 1e-12);
        assert!((a.d[1] - (3.0 / 25.0)).abs() < 1e-12);
        assert!(a.d[2].abs() < 1e-12);
    }

    #[test]
    fn dual_div_and_sqrt_guard_zero_and_negative_without_nan() {
        let x = Dual::var(5.0, 0);
        let zero = Dual::var(0.0, 1);
        let q = x / zero;
        assert!(q.val().is_finite() && q.d.iter().all(|v| v.is_finite()));

        let neg = Dual::var(-4.0, 0).sqrt();
        assert_eq!(neg.val(), 0.0);
        assert!(neg.d.iter().all(|&v| v == 0.0));

        let tiny = Dual::var(1e-30, 0).sqrt();
        assert!(tiny.val().is_finite());
        assert!(tiny.d.iter().all(|v| v.is_finite()));
    }
}
