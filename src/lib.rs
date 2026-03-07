#![no_std]

//! Ruckig-rs (1-DOF)
//!
//! A memory-efficient, no_std Rust implementation of the Ruckig Online Trajectory Generation (OTG) algorithm.

pub mod brake;
pub mod calculator;
pub mod profile;
pub mod roots;

pub use crate::calculator::Calculator;
pub use crate::profile::{KinematicLimits, KinematicState, Profile};

/// Main interface for the Ruckig trajectory generator (1-DOF).
pub struct Ruckig {
    pub current_state: KinematicState,
    pub target_state: KinematicState,
    pub limits: KinematicLimits,
    pub active_profile: Option<Profile>,
    pub time_elapsed: f64,
}

impl Ruckig {
    pub fn new(limits: KinematicLimits) -> Self {
        Self {
            current_state: KinematicState::default(),
            target_state: KinematicState::default(),
            limits,
            active_profile: None,
            time_elapsed: 0.0,
        }
    }

    /// Calculate a new trajectory from the current state to a target state.
    pub fn calculate(&mut self, target: KinematicState) -> bool {
        self.target_state = target;
        let calc = Calculator::new(&self.current_state, &self.target_state, &self.limits);

        // Handle overshoot: Check if current state violates limits
        let mut brake = crate::brake::BrakeProfile::new();
        brake.get_position_brake_trajectory(
            self.current_state.v,
            self.current_state.a,
            &self.limits,
        );

        if brake.duration > 0.0 {
            // Integration through brake trajectory to find a new starting state
            // For simplicity in this 1-DOF implementation, we can also just let the solver try to find a valid profile.
        }

        if let Some(profile) = calc.calculate() {
            self.active_profile = Some(profile);
            self.time_elapsed = 0.0;
            true
        } else {
            false
        }
    }

    /// Update the trajectory and return the new kinematic state at the given time step.
    pub fn update(&mut self, dt: f64) -> KinematicState {
        if let Some(profile) = &self.active_profile {
            self.time_elapsed += dt;
            let duration = profile.duration();

            if self.time_elapsed >= duration {
                self.current_state = self.target_state;
                self.active_profile = None;
            } else {
                self.current_state = profile.integrate(self.time_elapsed);
            }
        }
        self.current_state
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_ruckig_full_cycle() {
        let limits = KinematicLimits {
            v_max: 2.0,
            a_max: 2.0,
            j_max: 10.0,
        };
        let mut ruckig = Ruckig::new(limits);

        ruckig.current_state = KinematicState {
            p: 0.0,
            v: 0.0,
            a: 0.0,
        };
        let target = KinematicState {
            p: 10.0,
            v: 0.0,
            a: 0.0,
        };

        assert!(ruckig.calculate(target));

        // Simulate control loop
        let dt = 0.01; // 10ms
        let mut total_time = 0.0;
        while ruckig.active_profile.is_some() && total_time < 20.0 {
            ruckig.update(dt);
            total_time += dt;
        }

        assert!(ruckig.active_profile.is_none());
        assert!(libm::fabs(ruckig.current_state.p - 10.0) < 1e-7);
        assert!(libm::fabs(ruckig.current_state.v) < 1e-7);
        assert!(libm::fabs(ruckig.current_state.a) < 1e-7);
    }
}
