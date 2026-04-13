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

## Phase 6: Physical Hardware Integration (In Progress)
Deploy the algorithm to a physical STM32F4 microcontroller to drive a stepper motor and empirically validate vibration reduction.

---

## Current Phase: Phase 6
Implementation of the hardware interface and validation testbed.

### Implementation Summary
1. **Foundation:** Established `no_std` environment with `libm`.
2. **Kinematic Core:** Implemented 7-segment integration and limit checking.
3. **Roots Solver:** Implemented analytical cubic and quartic solvers with Newton-Raphson refinement.
4. **Solver Suite:** Implemented `VEL`, `NONE`, `ACC0`, `ACC1`, and `ACC0_ACC1` profile templates.
5. **API:** Provided a unified `Ruckig` interface for real-time trajectory generation.
6. **Hardware Integration:** (In Progress) Defined BOM and control loop architecture.
