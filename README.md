# Ruckig-rs (1-DOF)

A memory-efficient, `no_std` Rust implementation of the Ruckig Online Trajectory Generation (OTG) algorithm for single Degree-of-Freedom (1-DOF) systems.

## Objective
The goal of this project is to provide a high-performance, deterministic trajectory generator suitable for bare-metal hardware like STM32 microcontrollers. 

## Key Features
- **1st, 2nd, and 3rd Order Constraints:** Respects position, velocity, acceleration, and jerk limits.
- **Arbitrary Target States:** Supports target position, velocity, and acceleration.
- **Zero Heap Allocation:** Strictly `#![no_std]` and stack-based for real-time safety.
- **Deterministic:** Guaranteed execution time for real-time control loops.

## Current State
- [x] Initial Research & Planning
- [x] Phase 1: Foundation & Math Core
- [x] Phase 2: Braking Trajectory
- [x] Phase 3: The Solver (Analytical Profiles)
- [x] Phase 4: The Solver (Polynomial Profiles)
- [x] Phase 5: Integration, Evaluation & Testing
- [x] Online Target Interruption Testing

## Usage
```rust
use ruckig_rs::{Ruckig, KinematicState, KinematicLimits};

fn main() {
    let limits = KinematicLimits { v_max: 2.0, a_max: 2.0, j_max: 10.0 };
    let mut ruckig = Ruckig::new(limits);
    
    // Set initial state
    ruckig.current_state = KinematicState { p: 0.0, v: 0.0, a: 0.0 };
    
    // Set target state
    let target = KinematicState { p: 10.0, v: 0.0, a: 0.0 };
    
    // Calculate trajectory
    if ruckig.calculate(target) {
        // In your control loop (e.g. 1ms)
        let dt = 0.001;
        let new_state = ruckig.update(dt);
        println!("New position: {}", new_state.p);
    }
}
```
