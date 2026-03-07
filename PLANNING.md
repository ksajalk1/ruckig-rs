# Project Plan: Ruckig-rs (1-DOF)

This document outlines the high-level roadmap and detailed phase plans for implementing the Ruckig algorithm in `no_std` Rust.

## High-Level Roadmap

### Phase 1: Foundation & Math Core
Establish the `no_std` project structure and implement the analytical polynomial solvers (Cubic, Quartic) required for calculating profile durations.

### Phase 2: Braking Trajectory
Implement the "Brake Pre-trajectory" logic to safely recover from kinematic limit violations before starting a new trajectory.

### Phase 3: The Solver (Analytical Profiles)
Implement the 7-segment trajectory calculation for the most common profiles (VEL, NONE) using analytical methods.

### Phase 4: The Solver (Polynomial Profiles)
Implement the complex profiles (ACC0, ACC1, ACC0_ACC1) that require solving higher-order polynomials and numerical refinement (Newton-Raphson).

### Phase 5: Integration, Evaluation & Testing
Provide the final API for real-time state evaluation and conduct rigorous testing on simulated hardware targets.

---

## Current Phase: Phase 1 (Foundation & Math Core)

### Detailed Phase Plan
1. **[PENDING] Project Setup:**
    - Update `Cargo.toml` for `no_std` and add dependencies (`libm`, `core`).
    - Create a basic `src/lib.rs` with `#![no_std]`.
2. **[PENDING] Kinematic Primitives:**
    - Implement `KinematicState`, `KinematicLimits`, and `Profile` structs.
    - Add basic state integration logic.
3. **[PENDING] Roots Solvers:**
    - Implement `solve_cubic` for finding time roots.
    - Implement `solve_quart_monic` for solving 4th-order polynomials.
    - Verify with unit tests against known polynomial roots.
4. **[PENDING] Profile Validation:**
    - Implement the `Profile::check` logic to ensure computed times are valid and respect constraints.
