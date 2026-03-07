//! Kinematic primitives and 7-segment profile definitions.

/// A kinematic state consisting of position, velocity, and acceleration.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct KinematicState {
    pub p: f64,
    pub v: f64,
    pub a: f64,
}

/// Kinematic limits for the trajectory generation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct KinematicLimits {
    pub v_max: f64,
    pub a_max: f64,
    pub j_max: f64,
}

impl Default for KinematicLimits {
    fn default() -> Self {
        Self {
            v_max: 1.0,
            a_max: 1.0,
            j_max: 1.0,
        }
    }
}

/// A trajectory profile for a single degree of freedom.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Profile {
    /// Durations of the segments (up to 2 brake + 7 move)
    pub t: [f64; 9],
    /// Constant jerk values for each segment
    pub j: [f64; 9],
    /// Initial acceleration
    pub a0: f64,
    /// Initial velocity
    pub v0: f64,
    /// Initial position
    pub p0: f64,
    /// Final acceleration
    pub af: f64,
    /// Final velocity
    pub vf: f64,
    /// Final position
    pub pf: f64,
}

impl Profile {
    /// Calculate the total duration of the profile.
    pub fn duration(&self) -> f64 {
        self.t.iter().sum()
    }

    /// Check if the computed times are valid and respect kinematic limits.
    pub fn check(&self, limits: &KinematicLimits) -> bool {
        let v_eps = 1e-12;
        let a_eps = 1e-12;
        let t_eps = 1e-12;

        for &t in &self.t {
            if t < -t_eps {
                return false;
            }
        }

        let mut p = self.p0;
        let mut v = self.v0;
        let mut a = self.a0;

        for i in 0..9 {
            let dt = self.t[i];
            let j = self.j[i];

            if dt > 0.0 {
                if libm::fabs(j) > 1e-12 && a * (a + j * dt) < -t_eps {
                    let _t_ext = -a / j;
                    let v_ext = v - (a * a) / (2.0 * j);
                    // Only check v_max if we are not in the braking phase (segments 0, 1)
                    // or if the violation is worse than the starting violation
                    if i >= 2 && libm::fabs(v_ext) > limits.v_max + v_eps {
                        return false;
                    }
                }

                p += v * dt + a * dt * dt / 2.0 + j * dt * dt * dt / 6.0;
                v += a * dt + j * dt * dt / 2.0;
                a += j * dt;

                if i >= 2 {
                    if libm::fabs(a) > limits.a_max + a_eps {
                        return false;
                    }
                    if libm::fabs(v) > limits.v_max + v_eps {
                        return false;
                    }
                }
            }
        }

        let p_eps = 1e-6;
        let v_eps_final = 1e-7;
        let a_eps_final = 1e-9;

        libm::fabs(p - self.pf) < p_eps
            && libm::fabs(v - self.vf) < v_eps_final
            && libm::fabs(a - self.af) < a_eps_final
    }

    /// Integrate the state at a given time.
    pub fn integrate(&self, time: f64) -> KinematicState {
        let mut t_sum = 0.0;
        let mut p = self.p0;
        let mut v = self.v0;
        let mut a = self.a0;

        for i in 0..7 {
            let dt = if time < t_sum + self.t[i] {
                time - t_sum
            } else {
                self.t[i]
            };

            if dt > 0.0 {
                let j = self.j[i];
                p += v * dt + a * dt * dt / 2.0 + j * dt * dt * dt / 6.0;
                v += a * dt + j * dt * dt / 2.0;
                a += j * dt;
            }

            t_sum += self.t[i];
            if time <= t_sum {
                break;
            }
        }

        KinematicState { p, v, a }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_integration_constant_acceleration() {
        let mut profile = Profile::default();
        profile.t[0] = 1.0;
        profile.j[0] = 0.0;
        profile.a0 = 1.0;
        profile.v0 = 0.0;
        profile.p0 = 0.0;

        let state = profile.integrate(1.0);
        assert_eq!(state.a, 1.0);
        assert_eq!(state.v, 1.0);
        assert_eq!(state.p, 0.5);
    }

    #[test]
    fn test_integration_constant_jerk() {
        let mut profile = Profile::default();
        profile.t[0] = 1.0;
        profile.j[0] = 1.0;
        profile.a0 = 0.0;
        profile.v0 = 0.0;
        profile.p0 = 0.0;

        let state = profile.integrate(1.0);
        assert_eq!(state.a, 1.0);
        assert_eq!(state.v, 0.5);
        assert!(libm::fabs(state.p - 1.0 / 6.0) < 1e-12);
    }

    #[test]
    fn test_profile_check_valid() {
        let mut profile = Profile::default();
        profile.t[0] = 1.0;
        profile.j[0] = 1.0;
        profile.a0 = 0.0;
        profile.v0 = 0.0;
        profile.p0 = 0.0;

        // Final state after 1s of jerk=1
        profile.af = 1.0;
        profile.vf = 0.5;
        profile.pf = 1.0 / 6.0;

        let limits = KinematicLimits {
            v_max: 10.0,
            a_max: 10.0,
            j_max: 10.0,
        };
        assert!(profile.check(&limits));
    }

    #[test]
    fn test_profile_check_invalid_limits() {
        let mut profile = Profile::default();
        profile.t[2] = 1.0;
        profile.j[2] = 1.0;
        profile.a0 = 0.0;
        profile.v0 = 0.0;
        profile.p0 = 0.0;

        profile.af = 1.0;
        profile.vf = 0.5;
        profile.pf = 1.0 / 6.0;

        // Tight velocity limit
        let limits = KinematicLimits {
            v_max: 0.1,
            a_max: 10.0,
            j_max: 10.0,
        };
        assert!(!profile.check(&limits));
    }
}
