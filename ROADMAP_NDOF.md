# Roadmap: N-DOF & Time Synchronization Implementation

This document outlines the requirements and architectural changes needed to extend the current 1-DOF implementation to a synchronized N-DOF (Multi-Degree-of-Freedom) trajectory generator.

---

## 1. Overview of Synchronization
In a multi-axis system (e.g., an X-Y plotter or a 6-axis robot arm), it is often required that all joints start and finish their motion at the exact same time to follow a coordinated path. 

The Ruckig algorithm achieves this in two major steps:
1.  **Step 1:** Calculate the absolute minimum time ($T_{i,min}$) required for each DOF independently.
2.  **Step 2:** Find a common time $T_{sync} \ge \max(T_{i,min})$ that is physically reachable by *all* DOFs and recalculate ("stretch") their profiles to fit that duration.

---

## 2. Architectural Changes

### 2.1 Data Structures
*   **Vectorized State:** `KinematicState` and `KinematicLimits` must be updated to handle $N$ values.
    ```rust
    pub struct KinematicState<const N: usize> {
        pub p: [f64; N],
        pub v: [f64; N],
        pub a: [f64; N],
    }
    ```
*   **Profile Array:** The `Ruckig` controller will store a collection of profiles: `profiles: [Profile; N]`.

### 2.2 The "Blocked Interval" Concept
A significant complexity in synchronization is that for a given joint, not every duration $T > T_{min}$ is reachable. Due to the third-order constraints (jerk), there may be "Blocked Intervals"—specific time ranges where no valid jerk-limited trajectory exists.
*   **Implementation Requirement:** The solver must be updated to not just return a profile, but a list of reachable and blocked time intervals.

---

## 3. Implementation Roadmap

### Phase A: Interval Logic & Merging
*   Modify the `Calculator` to return a `Block` structure (as seen in `ruckig-cpp/include/ruckig/block.hpp`).
*   Implement an interval merging algorithm that takes the minimum times and blocked intervals from all $N$ joints and finds the smallest common $T_{sync}$.

### Phase B: The Step 2 Solver (The "Stretching" Engine)
This is the most mathematically intensive phase. It requires porting the logic from `ruckig-cpp/src/ruckig/position_third_step2.cpp`.
*   **Input:** Initial state, Target state, and a **Fixed Duration** $T_{sync}$.
*   **Output:** A 7-segment profile that executes in exactly $T_{sync}$.
*   **Mathematical Complexity:** This involves a new set of polynomial equations. Instead of solving for "Time" (Step 1), we are solving for "Profile Parameters" (like peak acceleration or velocity plateaus) that satisfy the boundary conditions over a fixed time.
*   **Root Finding:** Will require extending `roots.rs` to handle higher-order derivatives and potentially 5th or 6th-order polynomials in extreme cases.

### Phase C: Synchronization Logic
*   Implement the "Synchronization Strategy" (e.g., `Time`, `Phase`, or `None`).
*   **Phase Synchronization:** Ensures that all joints follow the same geometric path by scaling their accelerations and velocities proportionally.
*   **Time Synchronization:** The standard mode where axes only arrive at the same time but don't necessarily follow a proportional path.

---

## 4. Complexity & Resource Assessment

| Feature | Effort | Code Impact | Complexity |
| :--- | :--- | :--- | :--- |
| **N-DOF API** | Low | Minor refactor | Low |
| **Interval Calculation** | High | New logic in `Calculator` | Medium |
| **Sync Logic** | Medium | New `Synchronization` module | Medium |
| **Step 2 Solvers** | **Very High** | ~1500+ lines of math code | **Critical** |

### Resource Recommendations
*   **Math Library:** Continue using `libm`.
*   **Linear Algebra:** While `nalgebra` could be used for the API, it remains unnecessary for the solver math itself, as the joints are mathematically decoupled during the generation phase.
*   **Testing:** Requires a randomized fuzzer to test millions of edge cases, as numerical stability becomes significantly more difficult in Step 2.

---

## 5. Summary
Transitioning to 2-DOF synchronized motion is not simply a matter of looping the 1-DOF code. It requires an **inverse trajectory engine** (Step 2) that can calculate profiles for a fixed time. This roughly triples the complexity of the mathematical core.
