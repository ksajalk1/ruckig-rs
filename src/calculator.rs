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

    /// Try to find the fastest valid 7-segment profile.
    pub fn calculate(&self) -> Option<Profile> {
        let mut best_profile: Option<Profile> = None;
        let mut min_duration = f64::MAX;

        let mut profile = Profile::default();
        profile.p0 = self.p0;
        profile.v0 = self.v0;
        profile.a0 = self.a0;
        profile.pf = self.pf;
        profile.vf = self.vf;
        profile.af = self.af;

        // Try UP direction
        self.time_all_vel(
            &mut profile,
            self.limits.v_max,
            -self.limits.v_max,
            self.limits.a_max,
            -self.limits.a_max,
            self.limits.j_max,
        );
        if profile.check(&self.limits) {
            let d = profile.duration();
            if d < min_duration {
                min_duration = d;
                best_profile = Some(profile);
            }
        }

        self.time_all_none(
            &mut profile,
            self.limits.v_max,
            -self.limits.v_max,
            self.limits.a_max,
            -self.limits.a_max,
            self.limits.j_max,
        );
        if profile.check(&self.limits) {
            let d = profile.duration();
            if d < min_duration {
                min_duration = d;
                best_profile = Some(profile);
            }
        }

        // Try DOWN direction
        let mut profile = Profile::default();
        profile.p0 = self.p0;
        profile.v0 = self.v0;
        profile.a0 = self.a0;
        profile.pf = self.pf;
        profile.vf = self.vf;
        profile.af = self.af;
        self.time_all_vel(
            &mut profile,
            -self.limits.v_max,
            self.limits.v_max,
            -self.limits.a_max,
            self.limits.a_max,
            -self.limits.j_max,
        );
        if profile.check(&self.limits) {
            let d = profile.duration();
            if d < min_duration {
                min_duration = d;
                best_profile = Some(profile);
            }
        }

        self.time_all_none(
            &mut profile,
            -self.limits.v_max,
            self.limits.v_max,
            -self.limits.a_max,
            self.limits.a_max,
            -self.limits.j_max,
        );
        if profile.check(&self.limits) {
            let d = profile.duration();
            if d < min_duration {
                best_profile = Some(profile);
            }
        }

        best_profile
    }

    fn time_all_vel(
        &self,
        profile: &mut Profile,
        v_max: f64,
        _v_min: f64,
        _a_max: f64,
        _a_min: f64,
        j_max: f64,
    ) {
        let pd = self.pf - self.p0;
        let v0_v0 = self.v0 * self.v0;
        let af_af = self.af * self.af;
        let j_max_sq = j_max * j_max;

        let t_acc0_sq = self.a0 * self.a0 / (2.0 * j_max_sq) + (v_max - self.v0) / j_max;
        if t_acc0_sq < 0.0 {
            return;
        }
        let t_acc0 = libm::sqrt(t_acc0_sq);

        let t_acc1_sq = self.af * self.af / (2.0 * j_max_sq) + (v_max - self.vf) / j_max;
        if t_acc1_sq < 0.0 {
            return;
        }
        let t_acc1 = libm::sqrt(t_acc1_sq);

        profile.t[0] = t_acc0 - self.a0 / j_max;
        profile.t[1] = 0.0;
        profile.t[2] = t_acc0;
        profile.t[4] = t_acc1;
        profile.t[5] = 0.0;
        profile.t[6] = t_acc1 + self.af / j_max;

        profile.j[0] = j_max;
        profile.j[1] = 0.0;
        profile.j[2] = -j_max;
        profile.j[3] = 0.0;
        profile.j[4] = -j_max;
        profile.j[5] = 0.0;
        profile.j[6] = j_max;

        let a0_p3 = self.a0 * self.a0 * self.a0;
        let af_p3 = self.af * self.af * self.af;
        profile.t[3] = (af_p3 - a0_p3) / (3.0 * j_max_sq * v_max)
            + (self.a0 * self.v0 - self.af * self.vf + (af_af * t_acc1 + v0_v0 * t_acc0) / 2.0)
                / (j_max * v_max)
            - (self.v0 / v_max + 1.0) * t_acc0
            - (self.vf / v_max + 1.0) * t_acc1
            + pd / v_max;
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

                profile.j[0] = j_max;
                profile.j[1] = 0.0;
                profile.j[2] = -j_max;
                profile.j[3] = 0.0;
                profile.j[4] = 0.0;
                profile.j[5] = 0.0;
                profile.j[6] = j_max;

                if profile.check(&self.limits) {
                    return;
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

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
        assert!(libm::fabs(final_state.p - 10.0) < 1e-7);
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
        assert!(libm::fabs(final_state.p - 0.1) < 1e-7);
    }
}
