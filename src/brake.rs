//! Braking pre-trajectory module.
//! Ported from ruckig-cpp/src/ruckig/brake.cpp

use crate::profile::KinematicLimits;

/// A profile for braking to safe limits.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct BrakeProfile {
    pub t: [f64; 2],
    pub j: [f64; 2],
    pub a: [f64; 2],
    pub duration: f64,
}

impl BrakeProfile {
    pub fn new() -> Self {
        Self::default()
    }

    fn v_at_t(v0: f64, a0: f64, j: f64, t: f64) -> f64 {
        v0 + t * (a0 + j * t / 2.0)
    }

    fn v_at_a_zero(v0: f64, a0: f64, j: f64) -> f64 {
        v0 + (a0 * a0) / (2.0 * j)
    }

    pub fn get_position_brake_trajectory(&mut self, v0: f64, a0: f64, limits: &KinematicLimits) {
        self.t = [0.0; 2];
        self.j = [0.0; 2];
        let _eps = 1e-12;
        let j_max = limits.j_max;
        let a_max = limits.a_max;
        let a_min = -limits.a_max; // Symmetric for now
        let v_max = limits.v_max;
        let v_min = -limits.v_max;

        if j_max == 0.0 || a_max == 0.0 {
            return;
        }

        if a0 > a_max {
            self.acceleration_brake(v0, a0, v_max, v_min, a_max, a_min, j_max);
        } else if a0 < a_min {
            self.acceleration_brake(v0, a0, v_min, v_max, a_min, a_max, -j_max);
        } else if (v0 > v_max && Self::v_at_a_zero(v0, a0, -j_max) > v_min)
            || (a0 > 0.0 && Self::v_at_a_zero(v0, a0, j_max) > v_max)
        {
            self.velocity_brake(v0, a0, v_max, v_min, a_max, a_min, j_max);
        } else if (v0 < v_min && Self::v_at_a_zero(v0, a0, j_max) < v_max)
            || (a0 < 0.0 && Self::v_at_a_zero(v0, a0, -j_max) < v_min)
        {
            self.velocity_brake(v0, a0, v_min, v_max, a_min, a_max, -j_max);
        }
        self.duration = self.t[0] + self.t[1];
    }

    fn acceleration_brake(
        &mut self,
        v0: f64,
        a0: f64,
        v_max: f64,
        v_min: f64,
        a_max: f64,
        a_min: f64,
        j_max: f64,
    ) {
        let _eps = 1e-12;
        self.j[0] = -j_max;

        let t_to_a_max = (a0 - a_max) / j_max;
        let t_to_a_zero = a0 / j_max;

        let v_at_a_max = Self::v_at_t(v0, a0, -j_max, t_to_a_max);
        let v_at_a_zero = Self::v_at_t(v0, a0, -j_max, t_to_a_zero);

        if (v_at_a_zero > v_max && j_max > 0.0) || (v_at_a_zero < v_max && j_max < 0.0) {
            self.velocity_brake(v0, a0, v_max, v_min, a_max, a_min, j_max);
        } else if (v_at_a_max < v_min && j_max > 0.0) || (v_at_a_max > v_min && j_max < 0.0) {
            let t_to_v_min = -(v_at_a_max - v_min) / a_max;
            let t_to_v_max = -a_max / (2.0 * j_max) - (v_at_a_max - v_max) / a_max;

            self.t[0] = t_to_a_max + eps;
            self.t[1] = libm::fmax(libm::fmin(t_to_v_min, t_to_v_max - eps), 0.0);
        } else {
            self.t[0] = t_to_a_max + eps;
        }
    }

    fn velocity_brake(
        &mut self,
        v0: f64,
        a0: f64,
        v_max: f64,
        v_min: f64,
        _a_max: f64,
        a_min: f64,
        j_max: f64,
    ) {
        let _eps = 1e-12;
        self.j[0] = -j_max;
        let t_to_a_min = (a0 - a_min) / j_max;
        let t_to_v_max =
            a0 / j_max + libm::sqrt(a0 * a0 + 2.0 * j_max * (v0 - v_max)) / libm::fabs(j_max);
        let t_to_v_min =
            a0 / j_max + libm::sqrt(a0 * a0 / 2.0 + j_max * (v0 - v_min)) / libm::fabs(j_max);
        let t_min_to_v_max = libm::fmin(t_to_v_max, t_to_v_min);

        if t_to_a_min < t_min_to_v_max {
            let v_at_a_min = Self::v_at_t(v0, a0, -j_max, t_to_a_min);
            let t_to_v_max_with_constant = -(v_at_a_min - v_max) / a_min;
            let t_to_v_min_with_constant = a_min / (2.0 * j_max) - (v_at_a_min - v_min) / a_min;

            self.t[0] = libm::fmax(t_to_a_min - eps, 0.0);
            self.t[1] = libm::fmax(
                libm::fmin(t_to_v_max_with_constant, t_to_v_min_with_constant),
                0.0,
            );
        } else {
            self.t[0] = libm::fmax(t_min_to_v_max - eps, 0.0);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::profile::KinematicLimits;

    #[test]
    fn test_acceleration_brake() {
        let mut brake = BrakeProfile::new();
        let limits = KinematicLimits {
            v_max: 1.0,
            a_max: 1.0,
            j_max: 1.0,
        };
        // Initial acceleration 2.0 exceeds a_max 1.0
        brake.get_position_brake_trajectory(0.0, 2.0, &limits);
        assert!(brake.duration > 0.0);
        assert!(brake.t[0] > 0.0);
    }
}
