Here is a comprehensive, highly technical summary specifically formatted as a prompt for an AI coding agent (like Cursor or OpenCode). You can copy and paste this directly into your agent to begin the implementation.

---

### Context and Objective

**Role:** You are an expert embedded systems software engineer specializing in Rust and motion control.
**Objective:** Implement a 1-Degree of Freedom (1-DOF) "Online Trajectory Generator" (OTG) in Rust.
**Reference Algorithm:** The implementation is based on the "Ruckig" algorithm (Jerk-limited Real-time Trajectory Generation with Arbitrary Target States).
**Hardware Target:** STM32 microcontroller (Bare-metal).
**Constraint Checklist & Confidence Score:** 1. `no_std` compliant? Yes.
2. Zero dynamic memory allocation (no heap)? Yes.
3. 1-DOF only (No time synchronization)? Yes.

### 1. Software Architecture Constraints

* **Environment:** The library MUST be strictly `#![no_std]`. The `alloc` crate cannot be used.
* **Memory:** You must use stack-only architecture. No `Vec`, `Box`, or `String`. Use fixed-size arrays (e.g., `[f64; 7]`) for storing segment data.
* **Math Library:** Since `std::f64` is not available, you must use the `libm` crate for any required floating-point math (e.g., `libm::sqrt`, `libm::pow`).
* **Precision:** Use `f64` for all kinematic variables to prevent overflow during cubic polynomial integration ($t^3$), as recommended by STMicroelectronics S-Curve guidelines.
* **Error Handling:** Use a custom `Result<T, Error>` enum. The code must be deterministic and never `panic!`.

### 2. Mathematical Framework

The generator calculates a time-optimal, 3rd-order trajectory between an arbitrary initial state and an arbitrary target state.

* **State Definition:** A kinematic state consists of Position ($P$), Velocity ($V$), and Acceleration ($A$).
* **Limits:** The system is constrained by Maximum Velocity ($V_{max}$), Maximum Acceleration ($A_{max}$), and Maximum Jerk ($J_{max}$). Assume symmetric limits for this implementation (e.g., $A_{min} = -A_{max}$) to simplify the branching logic.
* **The 7-Segment Profile:** The motion is divided into a maximum of 7 time segments ($t_1$ through $t_7$).
* **Jerk Values:** During any segment $k$, the jerk $j_k$ is strictly constant and must be one of three values: $\{-J_{max}, 0, J_{max}\}$.
* **Equations of Motion:** For each segment $k$, the state at the end of the segment is integrated as:
* $A_{k+1} = A_k + j_k \cdot t_k$
* $V_{k+1} = V_k + A_k \cdot t_k + \frac{1}{2} j_k \cdot t_k^2$
* $P_{k+1} = P_k + V_k \cdot t_k + \frac{1}{2} A_k \cdot t_k^2 + \frac{1}{6} j_k \cdot t_k^3$



### 3. Algorithm Scope (What to Build)

The full Ruckig algorithm has two steps. **You are only implementing Step 1.**

* **INCLUDE - Step 1 (Extremal Times):** Calculate the absolute fastest profile that utilizes the full dynamic resources of the single motor.
* **EXCLUDE - Step 2 (Time Synchronization):** Do not implement multi-DOF synchronization, blocked intervals, or artificial trajectory slowing.

### 4. Required Logic Flow

Your implementation must handle the following sequence:

1. **Brake Pre-trajectory Check:** If the initial state exceeds $V_{max}$ or $A_{max}$, calculate a 1- or 2-segment braking profile to bring the system back within limits before calculating the main trajectory.
2. **Profile Generation (The 16 Types):** The solver must iterate through the possible time-optimal profile types (e.g., UP-DOWN-UP sequence hitting the `ACC0`, `VEL`, and `ACC1` limits).
3. **Root Finding:** Some profiles require finding the roots of polynomials. Implement a safe Newton-Raphson root-finding function with a fixed maximum number of iterations (for hard real-time guarantees).
4. **Validation:** For a calculated set of times $(t_1 \dots t_7)$, ensure $t_k \ge 0$ for all $k$. Integrate the state through all 7 segments to verify it does not violate $V_{max}$ or $A_{max}$ at any point.

### 5. Expected API Structure

Generate the following core structures:

* `struct KinematicState { p: f64, v: f64, a: f64 }`
* `struct KinematicLimits { v_max: f64, a_max: f64, j_max: f64 }`
* `struct Trajectory { durations: [f64; 7], jerk_signs: [i8; 7], /* internal states */ }`
* `struct Ruckig1D`

**Key Methods:**

1. `fn calculate(initial: &KinematicState, target: &KinematicState, limits: &KinematicLimits) -> Result<Trajectory, Error>`
2. `fn get_state_at_time(trajectory: &Trajectory, time: f64) -> KinematicState` (This will be called every 1ms inside the microcontroller's timer interrupt).

---

Strict Embedded Constraints (CRITICAL)

Zero Dynamic Allocation (no_std): No malloc, no std::vector, no heap memory. All memory must be pre-allocated on the call stack using fixed-size arrays.

Deterministic Execution (WCET < 100µs): The real-time update loop must be incredibly fast. Any iterative numerical solvers (like Newton-Raphson) used in the pre-calculation phase must have hard-coded iteration caps and fallback methods (like Bisection) to guarantee termination.

Floating-Point Safety: 32-bit floats will drift. You must use EPSILON thresholds for comparisons (e.g., checking if time $t \ge -\epsilon$ instead of $t \ge 0.0$).

Core Mathematical Concepts

The algorithm relies on "Bang-Bang" jerk control. Jerk is only ever at three states: $+j_{max}$, $0$, or $-j_{max}$. This creates a kinematic profile consisting of up to 7 distinct phases:

Ramp up acceleration ($+j_{max}$)

Constant maximum acceleration ($0$ jerk)

Ramp down acceleration ($-j_{max}$)

Constant maximum velocity ($0$ jerk, $0$ accel)

Ramp up deceleration ($-j_{max}$)

Constant deceleration ($0$ jerk)

Ramp down deceleration ($+j_{max}$)

Because a movement might be too short to reach max velocity or max acceleration, there are exactly 16 distinct Profile Templates (combinations of hitting/missing these limits).

Software Architecture

The code must be strictly divided into two operational modes to ensure real-time performance.

1. Data Structures

KinematicState: { p: f32, v: f32, a: f32 }

KinematicLimits: { v_max: f32, a_max: f32, j_max: f32 }

Profile: Stores the 7 time durations t[7], the constant jerk values for each phase j[7], and the total duration.

OTG_State: Holds the current_state, target_state, limits, active_profile, and time_elapsed.

2. Mode A: The "Calculation" Phase (Heavy Math)

Trigger: This runs ONLY when a new target_state is received (or if the target is updated mid-motion).

Action:

Initialize a fixed-size stack array: valid_profiles: [Profile; 16] and a valid_count integer.

Simultaneously evaluate the inputs against all 16 profile polynomial templates.

Filter the results. A profile is invalid and discarded if:

Any calculated phase time $t_k < -\epsilon$ (time cannot flow backward).

The peak velocity or acceleration exceeds the limits (with $\epsilon$ tolerance).

If a profile is valid, append it to valid_profiles and increment valid_count.

Iterate through valid_profiles to find the one with the smallest total duration. Save this as the active_profile.

3. Mode B: The "Evaluation" Phase (10ms Real-Time Loop)

Trigger: This runs continuously inside a hardware timer interrupt (e.g., exactly every 10ms / dt = 0.01).

Action:

Increment the internal clock: time_elapsed += 0.01.

Iterate through the active_profile.t[7] array to figure out which of the 7 phases the current time_elapsed falls into.

Fetch the kinematic state from the end of the previous phase ($p_0, v_0, a_0$).

Calculate the exact new state for the current millisecond using 3rd-order integration.
Note: Use Horner's method for numerical stability on 32-bit FPU:
$p_{new} = p_0 + t \cdot (v_0 + t \cdot (0.5 \cdot a_0 + t \cdot \frac{1}{6} \cdot j))$
$v_{new} = v_0 + t \cdot (a_0 + t \cdot 0.5 \cdot j)$
$a_{new} = a_0 + t \cdot j$

Output $p_{new}, v_{new}, a_{new}$ to the motor driver.

The "Online" Requirement (Target Interruption)

If Mode B is running, and the user issues a new target command mid-motion:

The system must immediately freeze Mode B.

It takes the exact output of the last calculated millisecond as the new initial_state.

It triggers Mode A to calculate a new 7-step trajectory from that exact physical state to the new target (this natively acts as a safe braking/rerouting mechanism).

time_elapsed resets to $0$, and Mode B resumes.
