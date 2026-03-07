# Task List: Ruckig-rs (1-DOF)

This file tracks the status of all tasks across the implementation phases.

## Phase 1: Foundation & Math Core
- [x] T1.0: Agent & Context Setup
    - [x] Create `agents.md` for persistent instructions.
    - [x] Create `CONTEXT.md` for session persistence.
- [x] T1.1: Project Setup
    - [x] Update `Cargo.toml` with `no_std`, `libm`.
    - [x] Configure `#![no_std]` and add base traits in `src/lib.rs`.
- [x] T1.2: Kinematic Primitives
    - [x] Define `KinematicState` (P, V, A).
    - [x] Define `KinematicLimits` (V_max, A_max, J_max).
    - [x] Define `Profile` struct (7 segments).
    - [x] Implement state integration.
- [x] T1.3: Math Core (Roots Solvers)
    - [x] Port `solve_cubic` to Rust.
    - [x] Port `solve_quart_monic` to Rust.
    - [x] Add unit tests for polynomial solvers.
- [x] T1.4: Validation & Integration logic
    - [x] Implement state integration for a single segment.
    - [x] Implement `Profile::check` to verify trajectory validity.

## Phase 2: Braking Trajectory
- [x] T2.1: Braking logic
    - [x] Implement `acceleration_brake`.
    - [x] Implement `velocity_brake`.
    - [x] Unit tests for braking scenarios.

## Phase 3: The Solver (Analytical)
- [x] T3.1: Profile implementation
    - [x] Implement `VEL` profile (velocity limited).
    - [x] Implement `NONE` profile (unconstrained).

## Phase 4: The Solver (Polynomial)
- [x] T4.1: Higher-order profiles
    - [x] Implement `ACC0`, `ACC1`.
    - [x] Implement `ACC0_ACC1` profiles.
    - [x] Implement Newton-Raphson refinement.

## Phase 5: Integration & API
- [x] T5.1: Top-level API
    - [x] Implement `Ruckig` struct.
    - [x] Implement `calculate`.
    - [x] Implement `update` (state evaluation).
- [x] T5.2: Hardware Simulation / Testing
    - [x] Add rigorous 1-DOF test suite.
    - [x] Verify compatibility with official C++ implementation tests.
    - [x] Implement and verify online target interruption (test/online.rs).

