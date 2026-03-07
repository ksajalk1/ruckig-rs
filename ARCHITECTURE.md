# Architecture Decision Records (ADR)

This document records the architectural decisions for Ruckig-rs (1-DOF).

## Core Architecture

### ADR 1: `no_std` Compliance
**Decision:** The library must be strictly `#! [no_std]`.
**Reason:** The target hardware is bare-metal microcontrollers (e.g., STM32) where the full Rust standard library is not available.

### ADR 2: Zero Dynamic Memory Allocation
**Decision:** Use stack allocation only. No `alloc` crate, `Vec`, `Box`, or `String`.
**Reason:** Real-time safety. Heap allocation can be non-deterministic and is often unavailable or undesirable in small embedded systems.

### ADR 3: Precision & Math Core
**Decision:** Use `f64` for all internal kinematic calculations and use the `libm` crate for math functions.
**Reason:** 32-bit floats (`f32`) lack the precision required for stable cubic polynomial integration over longer durations. `libm` provides `no_std` floating point support.

### ADR 4: 1-DOF Only
**Decision:** The scope is limited to 1-DOF for initial implementation.
**Reason:** Multi-DOF requires complex time-synchronization and blocked interval handling, which can be added later if needed. 1-DOF is sufficient for many embedded motion control tasks.

### ADR 5: Determinism & Real-time Evaluation
**Decision:** Trajectory generation (heavy math) is separated from state evaluation (O(1) integration). Evaluation must have a deterministic Worst-Case Execution Time (WCET).
**Reason:** The evaluation loop will typically run in a high-priority timer interrupt (e.g., 1kHz or 10kHz). It must never block.

### ADR 6: Hybrid Root Solving
**Decision:** Use analytical solvers (Cubic/Quartic) for initial root finding, followed by a single step of Newton-Raphson refinement when applicable. Use a safe Newton-Raphson with bisection fallback for numerical robustness.
**Reason:** Pure analytical solvers can suffer from precision issues on edge cases. Numerical refinement ensures the final durations are accurate while the bisection fallback guarantees termination within a fixed number of iterations (deterministic WCET).

### ADR 7: Unified Profile for Braking and Move
**Decision:** The internal `Profile` structure uses a 9-segment representation (2 for braking/recovery + 7 for the optimal move).
**Reason:** To handle cases where the initial kinematic state is outside the allowed limits (overshoot), a pre-braking trajectory is necessary. By prepending these segments directly into the main profile, the real-time evaluation loop (`update`) remains a simple $O(N)$ integration without needing complex state machine transitions between "braking" and "moving" modes.
