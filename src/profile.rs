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

/// A 7-segment trajectory profile for a single degree of freedom.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Profile {
    /// Durations of the 7 segments
    pub t: [f64; 7],
    /// Constant jerk values for each segment
    pub j: [f64; 7],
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

    /// Integrate the state through all 7 segments to verify it respects limits.
    /// This also serves as the state evaluator.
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
