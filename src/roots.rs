//! Roots solver module for cubic and quartic polynomials.
//! Ported from ruckig-cpp/include/ruckig/roots.hpp

use core::f64::consts::PI;
use libm::{acos, cbrt, cos, sin, sqrt};

/// A simple set for storing up to N elements on the stack.
#[derive(Debug, Clone, Copy)]
pub struct FixedSet<const N: usize> {
    data: [f64; N],
    size: usize,
}

impl<const N: usize> FixedSet<N> {
    pub fn new() -> Self {
        Self {
            data: [0.0; N],
            size: 0,
        }
    }

    pub fn insert(&mut self, value: f64) {
        if self.size < N {
            self.data[self.size] = value;
            self.size += 1;
        }
    }

    pub fn insert_positive(&mut self, value: f64, epsilon: f64) {
        if value >= -epsilon {
            self.insert(value);
        }
    }

    pub fn roots(&self) -> &[f64] {
        &self.data[..self.size]
    }
}

/// Calculate all roots of a*x^3 + b*x^2 + c*x + d = 0
pub fn solve_cubic(a: f64, b: f64, c: f64, d: f64) -> FixedSet<3> {
    let mut roots = FixedSet::new();
    let epsilon = 1e-12;

    if libm::fabs(d) < epsilon {
        roots.insert(0.0);
        return solve_quadratic(a, b, c, roots);
    }

    if libm::fabs(a) < epsilon {
        return solve_quadratic(b, c, d, roots);
    }

    let inv_a = 1.0 / a;
    let inv_aa = inv_a * inv_a;
    let bb = b * b;
    let bover3a = b * inv_a / 3.0;
    let p = (a * c - bb / 3.0) * inv_aa;
    let half_q = (2.0 * bb * b - 9.0 * a * b * c + 27.0 * a * a * d) / 54.0 * inv_aa * inv_a;
    let yy = p * p * p / 27.0 + half_q * half_q;

    if yy > epsilon {
        let y = sqrt(yy);
        let uuu = -half_q + y;
        let vvv = -half_q - y;
        let www = if libm::fabs(uuu) > libm::fabs(vvv) {
            uuu
        } else {
            vvv
        };
        let w = cbrt(www);
        roots.insert(w - p / (3.0 * w) - bover3a);
    } else if yy < -epsilon {
        let x = -half_q;
        let y = sqrt(-yy);
        let theta = if libm::fabs(x) > epsilon {
            if x > 0.0 {
                libm::atan(y / x)
            } else {
                libm::atan(y / x) + PI
            }
        } else {
            PI / 2.0
        };

        let r = 2.0 * cbrt(sqrt(x * x - yy));
        let theta3 = theta / 3.0;
        let ux = cos(theta3) * r;
        let uyi = sin(theta3) * r;
        let cos120 = -0.5;
        let sin120 = 0.8660254037844386;

        roots.insert(ux - bover3a);
        roots.insert(ux * cos120 - uyi * sin120 - bover3a);
        roots.insert(ux * cos120 + uyi * sin120 - bover3a);
    } else {
        let w = 2.0 * cbrt(-half_q);
        let cos120 = -0.5;
        roots.insert(w - bover3a);
        roots.insert(w * cos120 - bover3a);
    }
    roots
}

fn solve_quadratic(a: f64, b: f64, c: f64, mut roots: FixedSet<3>) -> FixedSet<3> {
    let epsilon = 1e-12;
    if libm::fabs(a) < epsilon {
        if libm::fabs(b) > epsilon {
            roots.insert(-c / b);
        }
    } else {
        let discriminant = b * b - 4.0 * a * c;
        if discriminant >= 0.0 {
            let y = sqrt(discriminant);
            roots.insert((-b + y) / (2.0 * a));
            roots.insert((-b - y) / (2.0 * a));
        }
    }
    roots
}

/// Calculate all roots of the monic quartic equation: x^4 + a*x^3 + b*x^2 + c*x + d = 0
pub fn solve_quart_monic(a: f64, b: f64, c: f64, d: f64) -> FixedSet<4> {
    let mut roots = FixedSet::new();
    let epsilon = 1e-12;

    if libm::fabs(d) < epsilon {
        if libm::fabs(c) < epsilon {
            roots.insert(0.0);
            let disc = a * a - 4.0 * b;
            if libm::fabs(disc) < epsilon {
                roots.insert(-a / 2.0);
            } else if disc > 0.0 {
                let sqrt_d = sqrt(disc);
                roots.insert((-a - sqrt_d) / 2.0);
                roots.insert((-a + sqrt_d) / 2.0);
            }
            return roots;
        }
        let cubic_roots = solve_cubic(1.0, a, b, c);
        for &r in cubic_roots.roots() {
            roots.insert(r);
        }
        roots.insert(0.0);
        return roots;
    }

    let a3 = -b;
    let b3 = a * c - 4.0 * d;
    let c3 = -a * a * d - c * c + 4.0 * b * d;

    let mut x3 = [0.0; 3];
    let number_zeros = solve_resolvent(&mut x3, a3, b3, c3);

    let mut y = x3[0];
    if number_zeros != 1 {
        if libm::fabs(x3[1]) > libm::fabs(y) {
            y = x3[1];
        }
        if libm::fabs(x3[2]) > libm::fabs(y) {
            y = x3[2];
        }
    }

    let disc_y = y * y - 4.0 * d;
    let (q1, q2, p1, p2) = if libm::fabs(disc_y) < epsilon {
        let q = y / 2.0;
        let disc_a = a * a - 4.0 * (b - y);
        let (p1, p2) = if libm::fabs(disc_a) < epsilon {
            (a / 2.0, a / 2.0)
        } else {
            let sqrt_da = sqrt(disc_a);
            ((a + sqrt_da) / 2.0, (a - sqrt_da) / 2.0)
        };
        (q, q, p1, p2)
    } else {
        let sqrt_dy = sqrt(disc_y);
        let q1 = (y + sqrt_dy) / 2.0;
        let q2 = (y - sqrt_dy) / 2.0;
        let p1 = (a * q1 - c) / (q1 - q2);
        let p2 = (c - a * q2) / (q1 - q2);
        (q1, q2, p1, p2)
    };

    let d1 = p1 * p1 - 4.0 * q1;
    if libm::fabs(d1) < epsilon {
        roots.insert(-p1 / 2.0);
    } else if d1 > 0.0 {
        let sqrt_d1 = sqrt(d1);
        roots.insert((-p1 - sqrt_d1) / 2.0);
        roots.insert((-p1 + sqrt_d1) / 2.0);
    }

    let d2 = p2 * p2 - 4.0 * q2;
    if libm::fabs(d2) < epsilon {
        roots.insert(-p2 / 2.0);
    } else if d2 > 0.0 {
        let sqrt_d2 = sqrt(d2);
        roots.insert((-p2 - sqrt_d2) / 2.0);
        roots.insert((-p2 + sqrt_d2) / 2.0);
    }

    roots
}

fn solve_resolvent(x: &mut [f64; 3], mut a: f64, b: f64, c: f64) -> i32 {
    let cos120 = -0.5;
    let sin120 = 0.8660254037844386;
    a /= 3.0;
    let a2 = a * a;
    let mut q = a2 - b / 3.0;
    let r = (a * (2.0 * a2 - b) + c) / 2.0;
    let r2 = r * r;
    let q3 = q * q * q;

    if r2 < q3 {
        let q_sqrt = sqrt(q);
        let t = libm::fmax(-1.0, libm::fmin(1.0, r / (q * q_sqrt)));
        q = -2.0 * q_sqrt;
        let theta = acos(t) / 3.0;
        let ux = cos(theta) * q;
        let uyi = sin(theta) * q;
        x[0] = ux - a;
        x[1] = ux * cos120 - uyi * sin120 - a;
        x[2] = ux * cos120 + uyi * sin120 - a;
        3
    } else {
        let mut aa = -cbrt(libm::fabs(r) + sqrt(r2 - q3));
        if r < 0.0 {
            aa = -aa;
        }
        let bb = if aa == 0.0 { 0.0 } else { q / aa };
        x[0] = (aa + bb) - a;
        x[1] = -(aa + bb) / 2.0 - a;
        x[2] = sqrt(3.0) * (aa - bb) / 2.0;
        if libm::fabs(x[2]) < 1e-12 {
            x[2] = x[1];
            return 2;
        }
        1
    }
}

/// Evaluate a polynomial of order N-1 at x using Horner's method.
pub fn poly_eval(p: &[f64], x: f64) -> f64 {
    let mut val = 0.0;
    for &coeff in p.iter() {
        val = val * x + coeff;
    }
    val
}

/// Safe Newton-Raphson Method with bisection fallback.
/// Ported from ruckig-cpp/include/roots.hpp
pub fn shrink_interval(
    p: &[f64],
    deriv_coeffs: &[f64],
    mut l: f64,
    mut h: f64,
    max_its: usize,
) -> f64 {
    let tolerance = 1e-14;
    let fl = poly_eval(p, l);
    let fh = poly_eval(p, h);

    if libm::fabs(fl) < tolerance {
        return l;
    }
    if libm::fabs(fh) < tolerance {
        return h;
    }
    if fl > 0.0 {
        core::mem::swap(&mut l, &mut h);
    }

    let mut rts = (l + h) / 2.0;
    let mut dxold = libm::fabs(h - l);
    let mut dx = dxold;

    for _ in 0..max_its {
        let f = poly_eval(p, rts);
        let df = poly_eval(deriv_coeffs, rts);

        if (((rts - h) * df - f) * ((rts - l) * df - f) > 0.0)
            || (libm::fabs(2.0 * f) > libm::fabs(dxold * df))
        {
            dxold = dx;
            dx = (h - l) / 2.0;
            rts = l + dx;
            if l == rts {
                break;
            }
        } else {
            dxold = dx;
            dx = f / df;
            let temp = rts;
            rts -= dx;
            if temp == rts {
                break;
            }
        }

        if libm::fabs(dx) < tolerance {
            break;
        }

        let f_new = poly_eval(p, rts);
        if f_new < 0.0 {
            l = rts;
        } else {
            h = rts;
        }
    }
    rts
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_solve_cubic() {
        let roots = solve_cubic(1.0, -6.0, 11.0, -6.0);
        let r = roots.roots();
        assert_eq!(r.len(), 3);
        for &val in &[1.0, 2.0, 3.0] {
            assert!(r.iter().any(|&v| libm::fabs(v - val) < 1e-7));
        }
    }

    #[test]
    fn test_solve_quartic() {
        let roots = solve_quart_monic(-10.0, 35.0, -50.0, 24.0);
        let r = roots.roots();
        assert_eq!(r.len(), 4);
        for &val in &[1.0, 2.0, 3.0, 4.0] {
            assert!(r.iter().any(|&v| libm::fabs(v - val) < 1e-7));
        }
    }

    #[test]
    fn test_shrink_interval() {
        // x^2 - 2 = 0, root is sqrt(2) ~ 1.414...
        let p = [1.0, 0.0, -2.0];
        let deriv = [2.0, 0.0];
        let root = shrink_interval(&p, &deriv, 1.0, 2.0, 100);
        assert!(libm::fabs(root - libm::sqrt(2.0)) < 1e-12);
    }
}
