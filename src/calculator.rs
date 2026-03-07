//! Analytical trajectory solvers for 1-DOF moves.
//! Ported from ruckig-cpp/src/ruckig/position_third_step1.cpp

use crate::profile::{KinematicLimits, KinematicState, Profile};
use crate::roots::solve_quart_monic;

/// The main trajectory calculator for 1-DOF.
pub struct Calculator {
    pub v0: f64,
    pub a0: f64,
    pub p0: f64,
    pub vf: f64,
    pub af: f64,
    pub pf: f64,
    pub limits: KinematicLimits,
}

impl Calculator {
    pub fn new(
        initial: &KinematicState,
        target: &KinematicState,
        limits: &KinematicLimits,
    ) -> Self {
        Self {
            v0: initial.v,
            a0: initial.a,
            p0: initial.p,
            vf: target.v,
            af: target.a,
            pf: target.p,
            limits: *limits,
        }
    }

    pub fn calculate(&self) -> Option<Profile> {
        let mut best_profile: Option<Profile> = None;
        let mut min_duration = f64::MAX;

        if libm::fabs(self.p0 - self.pf) < 1e-12
            && libm::fabs(self.v0 - self.vf) < 1e-12
            && libm::fabs(self.a0 - self.af) < 1e-12
        {
            let mut profile = Profile::default();
            profile.p0 = self.p0;
            profile.v0 = self.v0;
            profile.a0 = self.a0;
            profile.pf = self.pf;
            profile.vf = self.vf;
            profile.af = self.af;
            return Some(profile);
        }

        let templates: [fn(&Calculator, &mut Profile, f64, f64, f64, f64, f64); 5] = [
            Calculator::time_all_vel,
            Calculator::time_all_none,
            Calculator::time_acc0,
            Calculator::time_acc1,
            Calculator::time_acc0_acc1,
        ];

        let v_max = self.limits.v_max;
        let v_min = -self.limits.v_max;
        let a_max = self.limits.a_max;
        let a_min = -self.limits.a_max;
        let j_max = self.limits.j_max;

        // 1. Try templates with original state
        for template in templates.iter() {
            let mut p = Profile::default();
            p.p0 = self.p0;
            p.v0 = self.v0;
            p.a0 = self.a0;
            p.pf = self.pf;
            p.vf = self.vf;
            p.af = self.af;
            template(self, &mut p, v_max, v_min, a_max, a_min, j_max);
            if p.check(&self.limits) {
                let d = p.duration();
                if d < min_duration {
                    min_duration = d;
                    best_profile = Some(p);
                }
            }

            let mut p = Profile::default();
            p.p0 = self.p0;
            p.v0 = self.v0;
            p.a0 = self.a0;
            p.pf = self.pf;
            p.vf = self.vf;
            p.af = self.af;
            template(self, &mut p, v_min, v_max, a_min, a_max, -j_max);
            if p.check(&self.limits) {
                let d = p.duration();
                if d < min_duration {
                    min_duration = d;
                    best_profile = Some(p);
                }
            }
        }

        if best_profile.is_some() {
            return best_profile;
        }

        // 2. Handle limit violations with pre-braking
        let mut brake = crate::brake::BrakeProfile::new();
        brake.get_position_brake_trajectory(self.v0, self.a0, &self.limits);

        if brake.duration > 0.0 {
            let mut p_start = self.p0;
            let mut v_start = self.v0;
            let mut a_start = self.a0;
            for i in 0..2 {
                let dt = brake.t[i];
                let j = brake.j[i];
                p_start += v_start * dt + a_start * dt * dt / 2.0 + j * dt * dt * dt / 6.0;
                v_start += a_start * dt + j * dt * dt / 2.0;
                a_start += j * dt;
            }

            let sub_calc = Calculator {
                p0: p_start,
                v0: v_start,
                a0: a_start,
                ..*self
            };
            for template in templates.iter() {
                let mut p_sub = Profile::default();
                p_sub.p0 = sub_calc.p0;
                p_sub.v0 = sub_calc.v0;
                p_sub.a0 = sub_calc.a0;
                p_sub.pf = sub_calc.pf;
                p_sub.vf = sub_calc.vf;
                p_sub.af = sub_calc.af;

                template(&sub_calc, &mut p_sub, v_max, v_min, a_max, a_min, j_max);
                self.check_and_update(&mut best_profile, &mut min_duration, &p_sub, &brake);

                template(&sub_calc, &mut p_sub, v_min, v_max, a_min, a_max, -j_max);
                self.check_and_update(&mut best_profile, &mut min_duration, &p_sub, &brake);
            }
        }

        best_profile
    }

    fn check_and_update(
        &self,
        best_profile: &mut Option<Profile>,
        min_duration: &mut f64,
        p_sub: &Profile,
        brake: &crate::brake::BrakeProfile,
    ) {
        if p_sub.t.iter().take(7).sum::<f64>() > 0.0
            || (p_sub.p0 == p_sub.pf && p_sub.v0 == p_sub.vf && p_sub.a0 == p_sub.af)
        {
            let mut final_p = Profile::default();
            final_p.p0 = self.p0;
            final_p.v0 = self.v0;
            final_p.a0 = self.a0;
            final_p.pf = self.pf;
            final_p.vf = self.vf;
            final_p.af = self.af;
            final_p.t[0] = brake.t[0];
            final_p.j[0] = brake.j[0];
            final_p.t[1] = brake.t[1];
            final_p.j[1] = brake.j[1];
            for i in 0..7 {
                final_p.t[i + 2] = p_sub.t[i];
                final_p.j[i + 2] = p_sub.j[i];
            }
            if final_p.check(&self.limits) {
                let d = final_p.duration();
                if d < *min_duration {
                    *min_duration = d;
                    *best_profile = Some(final_p);
                }
            }
        }
    }

    fn time_all_vel(
        &self,
        profile: &mut Profile,
        v_max: f64,
        _v_min: f64,
        a_max: f64,
        a_min: f64,
        j_max: f64,
    ) {
        let pd = self.pf - self.p0;
        let j_max_sq = j_max * j_max;
        let a0_sq = self.a0 * self.a0;
        let af_sq = self.af * self.af;
        let a0_p3 = self.a0 * a0_sq;
        let af_p3 = self.af * af_sq;
        let a0_p4 = a0_sq * a0_sq;
        let af_p4 = af_sq * af_sq;

        profile.j = [j_max, 0.0, -j_max, 0.0, -j_max, 0.0, j_max, 0.0, 0.0];

        // Try ACC0_ACC1_VEL
        profile.t[0] = (-self.a0 + a_max) / j_max;
        profile.t[1] = (a0_sq / 2.0 - a_max * a_max - j_max * (self.v0 - v_max)) / (a_max * j_max);
        profile.t[2] = a_max / j_max;
        profile.t[4] = -a_min / j_max;
        profile.t[5] = -(af_sq / 2.0 - a_min * a_min - j_max * (self.vf - v_max)) / (a_min * j_max);
        profile.t[6] = profile.t[4] + self.af / j_max;
        profile.t[3] = (3.0 * (a0_p4 * a_min - af_p4 * a_max)
            + 8.0
                * a_max
                * a_min
                * (af_p3 - a0_p3 + 3.0 * j_max * (self.a0 * self.v0 - self.af * self.vf))
            + 6.0 * a0_sq * a_min * (a_max * a_max - 2.0 * j_max * self.v0)
            - 6.0 * af_sq * a_max * (a_min * a_min - 2.0 * j_max * self.vf)
            - 12.0
                * j_max
                * (a_max
                    * a_min
                    * (a_max * (self.v0 + v_max) - a_min * (self.vf + v_max) - 2.0 * j_max * pd)
                    + (a_min - a_max) * j_max * v_max * v_max
                    + j_max * (a_max * self.vf * self.vf - a_min * self.v0 * self.v0)))
            / (24.0 * a_max * a_min * j_max_sq * v_max);
        if profile.t.iter().take(7).all(|&t| t >= -1e-12) {
            return;
        }

        // Try ACC1_VEL
        let t_acc0_sq = a0_sq / (2.0 * j_max_sq) + (v_max - self.v0) / j_max;
        if t_acc0_sq >= 0.0 {
            let t_acc0 = libm::sqrt(t_acc0_sq);
            profile.t[0] = t_acc0 - self.a0 / j_max;
            profile.t[1] = 0.0;
            profile.t[2] = t_acc0;
            profile.t[3] = -(3.0 * af_p4
                - 8.0 * a_min * (af_p3 - a0_p3)
                - 24.0 * a_min * j_max * (self.a0 * self.v0 - self.af * self.vf)
                + 6.0 * af_sq * (a_min * a_min - 2.0 * j_max * self.vf)
                - 12.0
                    * j_max
                    * (2.0 * a_min * j_max * pd
                        + a_min * a_min * (self.vf + v_max)
                        + j_max * (v_max * v_max - self.vf * self.vf)
                        + a_min * t_acc0 * (a0_sq - 2.0 * j_max * (self.v0 + v_max))))
                / (24.0 * a_min * j_max_sq * v_max);
            if profile.t.iter().take(7).all(|&t| t >= -1e-12) {
                return;
            }
        }

        // Try ACC0_VEL
        let t_acc1_sq = af_sq / (2.0 * j_max_sq) + (v_max - self.vf) / j_max;
        if t_acc1_sq >= 0.0 {
            let t_acc1 = libm::sqrt(t_acc1_sq);
            profile.t[0] = (-self.a0 + a_max) / j_max;
            profile.t[1] =
                (a0_sq / 2.0 - a_max * a_max - j_max * (self.v0 - v_max)) / (a_max * j_max);
            profile.t[2] = a_max / j_max;
            profile.t[3] = (3.0 * a0_p4
                + 8.0 * a_max * (af_p3 - a0_p3)
                + 24.0 * a_max * j_max * (self.a0 * self.v0 - self.af * self.vf)
                + 6.0 * a0_sq * (a_max * a_max - 2.0 * j_max * self.v0)
                - 12.0
                    * j_max
                    * (-2.0 * a_max * j_max * pd
                        + a_max * a_max * (self.v0 + v_max)
                        + j_max * (v_max * v_max - self.v0 * self.v0)
                        + a_max * t_acc1 * (-af_sq + 2.0 * (self.vf + v_max) * j_max)))
                / (24.0 * a_max * j_max_sq * v_max);
            profile.t[4] = t_acc1;
            profile.t[5] = 0.0;
            profile.t[6] = t_acc1 + self.af / j_max;
            if profile.t.iter().take(7).all(|&t| t >= -1e-12) {
                return;
            }
        }

        // Try VEL
        if t_acc0_sq >= 0.0 && t_acc1_sq >= 0.0 {
            let t_acc0 = libm::sqrt(t_acc0_sq);
            let t_acc1 = libm::sqrt(t_acc1_sq);
            profile.t[0] = t_acc0 - self.a0 / j_max;
            profile.t[1] = 0.0;
            profile.t[2] = t_acc0;
            profile.t[4] = t_acc1;
            profile.t[5] = 0.0;
            profile.t[6] = t_acc1 + self.af / j_max;
            profile.t[3] = (af_p3 - a0_p3) / (3.0 * j_max_sq * v_max)
                + (self.a0 * self.v0 - self.af * self.vf + (af_sq * t_acc1 + a0_sq * t_acc0) / 2.0)
                    / (j_max * v_max)
                - (self.v0 / v_max + 1.0) * t_acc0
                - (self.vf / v_max + 1.0) * t_acc1
                + pd / v_max;
        }
    }

    fn time_all_none(
        &self,
        profile: &mut Profile,
        _v_max: f64,
        _v_min: f64,
        _a_max: f64,
        _a_min: f64,
        j_max: f64,
    ) {
        let pd = self.pf - self.p0;
        let j_max_sq = j_max * j_max;
        let j_max_cb = j_max_sq * j_max;
        let h2 = (self.a0 * self.a0 - self.af * self.af) / (2.0 * j_max) + (self.vf - self.v0);
        let a2 = -2.0 * (self.a0 * self.a0 + self.af * self.af - 2.0 * j_max * (self.v0 + self.vf))
            / j_max_sq;
        let a1 = 4.0
            * (self.a0 * self.a0 * self.a0 - self.af * self.af * self.af
                + 3.0 * j_max * (self.af * self.vf - self.a0 * self.v0))
            / (3.0 * j_max_cb)
            - 4.0 * pd / j_max;
        let a0_coeff = -(h2 * h2) / j_max_sq;
        let roots = solve_quart_monic(0.0, a2, a1, a0_coeff);
        for &t in roots.roots() {
            if t > 0.0 {
                let h0 = h2 / (2.0 * j_max * t);
                profile.t[0] = h0 + t / 2.0 - self.a0 / j_max;
                profile.t[1] = 0.0;
                profile.t[2] = t;
                profile.t[3] = 0.0;
                profile.t[4] = 0.0;
                profile.t[5] = 0.0;
                profile.t[6] = -h0 + t / 2.0 + self.af / j_max;
                profile.j = [j_max, 0.0, -j_max, 0.0, 0.0, 0.0, j_max, 0.0, 0.0];
                if profile.t.iter().take(7).all(|&t| t >= -1e-12) {
                    return;
                }
            }
        }
    }

    fn time_acc0(
        &self,
        profile: &mut Profile,
        _v_max: f64,
        _v_min: f64,
        a_max: f64,
        _a_min: f64,
        j_max: f64,
    ) {
        let pd = self.pf - self.p0;
        let a0_sq = self.a0 * self.a0;
        let af_sq = self.af * self.af;
        let a0_p3 = self.a0 * a0_sq;
        let af_p3 = self.af * af_sq;
        let a0_p4 = a0_sq * a0_sq;
        let af_p4 = af_sq * af_sq;
        let j_max_sq = j_max * j_max;
        let j_max_qd = j_max_sq * j_max_sq;
        let h0 = 3.0 * (af_p4 - a0_p4)
            + 8.0 * (a0_p3 - af_p3) * a_max
            + 24.0 * a_max * j_max * (self.af * self.vf - self.a0 * self.v0)
            - 6.0 * a0_sq * (a_max * a_max - 2.0 * j_max * self.v0)
            + 6.0 * af_sq * (a_max * a_max - 2.0 * j_max * self.vf)
            + 12.0
                * j_max
                * (j_max * (self.vf * self.vf - self.v0 * self.v0 - 2.0 * a_max * pd)
                    - a_max * a_max * (self.vf - self.v0));
        let h2 = -af_sq + a_max * a_max + 2.0 * j_max * self.vf;
        let roots = solve_quart_monic(
            -2.0 * a_max / j_max,
            h2 / j_max_sq,
            0.0,
            h0 / (12.0 * j_max_qd),
        );
        for &t in roots.roots() {
            if t > 0.0 {
                profile.t[0] = (-self.a0 + a_max) / j_max;
                profile.t[1] = (self.a0 * self.a0 - self.af * self.af) / (2.0 * a_max * j_max)
                    + (self.vf - self.v0) / a_max
                    - 2.0 * t
                    + j_max / a_max * t * t;
                profile.t[2] = t;
                profile.t[3] = 0.0;
                profile.t[4] = 0.0;
                profile.t[5] = 0.0;
                profile.t[6] = (self.af - a_max) / j_max + t;
                profile.j = [j_max, 0.0, -j_max, 0.0, 0.0, 0.0, j_max, 0.0, 0.0];
                if profile.t.iter().take(7).all(|&t| t >= -1e-12) {
                    return;
                }
            }
        }
    }

    fn time_acc1(
        &self,
        profile: &mut Profile,
        _v_max: f64,
        _v_min: f64,
        _a_max: f64,
        a_min: f64,
        j_max: f64,
    ) {
        let pd = self.pf - self.p0;
        let a0_sq = self.a0 * self.a0;
        let af_sq = self.af * self.af;
        let a0_p3 = self.a0 * a0_sq;
        let af_p3 = self.af * af_sq;
        let a0_p4 = a0_sq * a0_sq;
        let af_p4 = af_sq * af_sq;
        let j_max_sq = j_max * j_max;
        let j_max_cb = j_max_sq * j_max;
        let j_max_qd = j_max_sq * j_max_sq;
        let h0 = (a0_p4 - af_p4) / 4.0
            + 2.0 * (af_p3 - a0_p3) * a_min / 3.0
            + (a0_sq - af_sq) * a_min * a_min / 2.0
            + j_max
                * (af_sq * self.vf
                    + a0_sq * self.v0
                    + 2.0 * a_min * (j_max * pd - self.a0 * self.v0 - self.af * self.vf)
                    + a_min * a_min * (self.v0 + self.vf)
                    + j_max * (self.v0 * self.v0 - self.vf * self.vf));
        let h2 = a0_sq - self.a0 * a_min + 2.0 * j_max * self.v0;
        let roots = solve_quart_monic(
            2.0 * (2.0 * self.a0 - a_min) / j_max,
            (5.0 * a0_sq + a_min * (a_min - 6.0 * self.a0) + 2.0 * j_max * self.v0) / j_max_sq,
            2.0 * (self.a0 - a_min) * h2 / j_max_cb,
            h0 / j_max_qd,
        );
        for &t in roots.roots() {
            if t > 0.0 {
                profile.t[0] = t;
                profile.t[1] = 0.0;
                profile.t[2] = (self.a0 - a_min) / j_max + t;
                profile.t[3] = 0.0;
                profile.t[4] = 0.0;
                profile.t[5] = -(a0_sq + af_sq) / (2.0 * j_max * a_min)
                    + a_min / j_max
                    + (self.vf - self.v0) / a_min
                    - (2.0 * self.a0 + j_max * t) * t / a_min;
                profile.t[6] = (self.af - a_min) / j_max;
                profile.j = [j_max, 0.0, -j_max, 0.0, 0.0, -j_max, j_max, 0.0, 0.0];
                if profile.t.iter().take(7).all(|&t| t >= -1e-12) {
                    return;
                }
            }
        }
    }

    fn time_acc0_acc1(
        &self,
        profile: &mut Profile,
        _v_max: f64,
        _v_min: f64,
        a_max: f64,
        a_min: f64,
        j_max: f64,
    ) {
        let pd = self.pf - self.p0;
        let a0_sq = self.a0 * self.a0;
        let af_sq = self.af * self.af;
        let a0_p3 = self.a0 * a0_sq;
        let af_p3 = self.af * af_sq;
        let a0_p4 = a0_sq * a0_sq;
        let af_p4 = af_sq * af_sq;
        let j_max_sq = j_max * j_max;
        let h1_num = 3.0 * (af_p4 * a_max - a0_p4 * a_min)
            + a_max
                * a_min
                * (8.0 * (a0_p3 - af_p3)
                    + 3.0 * a_max * a_min * (a_max - a_min)
                    + 6.0 * a_min * af_sq
                    - 6.0 * a_max * a0_sq)
            + 12.0
                * j_max
                * (a_max
                    * a_min
                    * ((a_max - 2.0 * self.a0) * self.v0 - (a_min - 2.0 * self.af) * self.vf)
                    + a_min * a0_sq * self.v0
                    - a_max * af_sq * self.vf);
        let mut h1 = h1_num / (3.0 * (a_max - a_min) * j_max_sq)
            + 4.0
                * (a_max * self.vf * self.vf
                    - a_min * self.v0 * self.v0
                    - 2.0 * a_min * a_max * pd)
                / (a_max - a_min);
        if h1 >= 0.0 {
            h1 = libm::sqrt(h1) / 2.0;
            let h2 = a0_sq / (2.0 * a_max * j_max) + (a_min - 2.0 * a_max) / (2.0 * j_max)
                - self.v0 / a_max;
            let h3 = -af_sq / (2.0 * a_min * j_max) - (a_max - 2.0 * a_min) / (2.0 * j_max)
                + self.vf / a_min;
            let mut try_sol = |h1_val: f64| {
                if h2 > h1_val / a_max && h3 > -h1_val / a_min {
                    profile.t[0] = (-self.a0 + a_max) / j_max;
                    profile.t[1] = h2 - h1_val / a_max;
                    profile.t[2] = a_max / j_max;
                    profile.t[3] = 0.0;
                    profile.t[4] = -a_min / j_max;
                    profile.t[5] = h3 + h1_val / a_min;
                    profile.t[6] = profile.t[4] + self.af / j_max;
                    profile.j = [j_max, 0.0, -j_max, 0.0, -j_max, 0.0, j_max, 0.0, 0.0];
                    if profile.t.iter().take(7).all(|&t| t >= -1e-12) {
                        return true;
                    }
                }
                false
            };
            if try_sol(h1) || try_sol(-h1) {
                return;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::profile::{KinematicLimits, KinematicState};

    #[test]
    fn test_calculator_simple_move() {
        let initial = KinematicState {
            p: 0.0,
            v: 0.0,
            a: 0.0,
        };
        let target = KinematicState {
            p: 10.0,
            v: 0.0,
            a: 0.0,
        };
        let limits = KinematicLimits {
            v_max: 2.0,
            a_max: 2.0,
            j_max: 2.0,
        };
        let calc = Calculator::new(&initial, &target, &limits);
        let profile = calc.calculate().expect("Should find a profile");
        assert!(profile.duration() > 0.0);
        assert!(profile.check(&limits));
        let final_state = profile.integrate(profile.duration());
        assert!(libm::fabs(final_state.p - 10.0) < 1e-6);
    }

    #[test]
    fn test_calculator_short_move_none() {
        let initial = KinematicState {
            p: 0.0,
            v: 0.0,
            a: 0.0,
        };
        let target = KinematicState {
            p: 0.1,
            v: 0.0,
            a: 0.0,
        };
        let limits = KinematicLimits {
            v_max: 10.0,
            a_max: 10.0,
            j_max: 10.0,
        };
        let calc = Calculator::new(&initial, &target, &limits);
        let profile = calc.calculate().expect("Should find a profile");
        assert!(profile.check(&limits));
        let final_state = profile.integrate(profile.duration());
        assert!(libm::fabs(final_state.p - 0.1) < 1e-6);
    }

    #[test]
    fn test_calculator_accel_limited() {
        let initial = KinematicState {
            p: 0.0,
            v: 0.0,
            a: 0.0,
        };
        let target = KinematicState {
            p: 100.0,
            v: 0.0,
            a: 0.0,
        };
        let limits = KinematicLimits {
            v_max: 100.0,
            a_max: 2.0,
            j_max: 10.0,
        };
        let calc = Calculator::new(&initial, &target, &limits);
        let profile = calc.calculate().expect("Should find a profile");
        assert!(profile.check(&limits));
        let final_state = profile.integrate(profile.duration());
        assert!(libm::fabs(final_state.p - 100.0) < 1e-6);
    }
}
