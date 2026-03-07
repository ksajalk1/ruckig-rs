# Project Context: Ruckig-rs (1-DOF)

## Project Overview
Implementing a 1-DOF Ruckig trajectory generator in Rust for `no_std` environments (STM32).

## Current Status
- Project initialized with `no_std` support.
- Dependencies: `libm`.
- Documentation: `README.md`, `PLANNING.md`, `ARCHITECTURE.md`, `TASKS.md`, `agents.md`.
- Reference Implementation: C++ version in `ruckig-cpp/`.
- Reference Material: Ruckig paper and STMicro application notes in `references/`.

## Active Phase
**Phase 4: The Solver (Polynomial)**
- Current Task: Newton-Raphson refinement (T4.1 partial).
- Completed Tasks: Phase 1 (Foundation), Phase 2 (Braking), Phase 3 (Analytical Solver), Higher-order profiles (T4.1 partial: ACC0, ACC1, ACC0_ACC1).

## Architecture Highlights
- `f64` for precision.
- No heap allocation.
- Bang-bang jerk control with 7 segments.

## Open Decisions
- Root finding algorithm: Analytical with Newton-Raphson refinement (as per C++ reference).
- Numeric tolerances: To be defined in Phase 1 (likely matching C++: 1e-12/1e-8).
