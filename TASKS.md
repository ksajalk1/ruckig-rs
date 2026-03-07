# Task List: Ruckig-rs (1-DOF)

This file tracks the status of all tasks across the implementation phases.

## Phase 1: Foundation & Math Core
- [x] T1.0: Agent & Context Setup
    - [x] Create `agents.md` for persistent instructions.
    - [x] Create `CONTEXT.md` for session persistence.
- [ ] T1.1: Project Setup
    - [x] Update `Cargo.toml` with `no_std`, `libm`.
    - [x] Configure `#![no_std]` and add base traits in `src/lib.rs`.
- [x] T1.2: Kinematic Primitives
    - [x] Define `KinematicState` (P, V, A).
    - [x] Define `KinematicLimits` (V_max, A_max, J_max).
    - [x] Define `Profile` struct (7 segments).
    - [x] Implement state integration.
- [in_progress] T1.3: Math Core (Roots Solvers)
    - [ ] Port `solve_cubic` to Rust.
    - [ ] Port `solve_quart_monic` to Rust.
    - [ ] Add unit tests for polynomial solvers.
- [ ] T1.4: Validation & Integration logic
    - [ ] Implement state integration for a single segment.
    - [ ] Implement `Profile::check` to verify trajectory validity.

## Phase 2: Braking Trajectory
- [ ] T2.1: Braking logic
    - [ ] Implement `acceleration_brake`.
    - [ ] Implement `velocity_brake`.
    - [ ] Unit tests for braking scenarios.

## Phase 3: The Solver (Analytical)
- [ ] T3.1: Profile implementation
    - [ ] Implement `VEL` profile (velocity limited).
    - [ ] Implement `NONE` profile (unconstrained).

## Phase 4: The Solver (Polynomial)
- [ ] T4.1: Higher-order profiles
    - [ ] Implement `ACC0`, `ACC1`, `ACC0_ACC1` profiles.
    - [ ] Implement Newton-Raphson refinement.

## Phase 5: Integration & API
- [ ] T5.1: Top-level API
    - [ ] Implement `calculate`.
    - [ ] Implement `update` (state evaluation).
- [ ] T5.2: Hardware Simulation / Testing
    - [ ] Add rigorous 1-DOF test suite.
