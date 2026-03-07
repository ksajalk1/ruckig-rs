# Understanding the Ruckig Algorithm (1-DOF)

This document provides an in-depth explanation of the 1-Degree of Freedom (1-DOF) Ruckig Online Trajectory Generation (OTG) algorithm, how it is implemented in this repository, and an end-to-end mathematical example.

---

## 1. Core Concept

The Ruckig algorithm solves the problem of moving a mechanism from an arbitrary initial state to an arbitrary target state in the shortest possible time, while strictly adhering to kinematic limits:
- Maximum Velocity ($V_{max}$)
- Maximum Acceleration ($A_{max}$)
- Maximum Jerk ($J_{max}$)

The output is a "Trajectory Profile", which describes exactly how the motor should behave over time to execute this move optimally.

### 1.1 Bang-Bang Jerk Control
Ruckig is built on the principle of "Bang-Bang" control for the highest constrained derivative, which is Jerk ($J$). To minimize time, the motor must always be utilizing its full dynamic resources. Therefore, at any given moment, the jerk is strictly limited to one of three values:
1. $+J_{max}$ (Increasing acceleration)
2. $0$ (Constant acceleration, constant velocity, or rest)
3. $-J_{max}$ (Decreasing acceleration)

### 1.2 The 7-Segment Profile
Because jerk can only take three states, a time-optimal point-to-point move will inherently consist of up to **7 distinct time segments**. 

1. **$t_1$:** Ramp up acceleration to $+A_{max}$ (Jerk = $+J_{max}$)
2. **$t_2$:** Coast at $+A_{max}$ (Jerk = $0$)
3. **$t_3$:** Ramp down acceleration to reach $+V_{max}$ (Jerk = $-J_{max}$)
4. **$t_4$:** Coast at $+V_{max}$ (Jerk = $0$, Accel = $0$)
5. **$t_5$:** Ramp up deceleration to $-A_{max}$ (Jerk = $-J_{max}$)
6. **$t_6$:** Coast at $-A_{max}$ (Jerk = $0$)
7. **$t_7$:** Ramp down deceleration to reach the target state (Jerk = $+J_{max}$)

*Note: Depending on the distance, velocity, and starting conditions, some of these time segments might be `0.0`. For example, a short move might never reach constant maximum velocity, so $t_4 = 0$.*

---

## 2. Data Representation

### 2.1 Inputs
The algorithm takes three structures as inputs (see `src/profile.rs`):

1.  **Initial State (`KinematicState`):** Current Position ($p_0$), Velocity ($v_0$), Acceleration ($a_0$).
2.  **Target State (`KinematicState`):** Desired Position ($p_f$), Velocity ($v_f$), Acceleration ($a_f$).
3.  **Kinematic Limits (`KinematicLimits`):** $V_{max}, A_{max}, J_{max}$. (We assume symmetric limits, e.g., $A_{min} = -A_{max}$).

### 2.2 Internal Representation (The Profile)
The algorithm calculates the times ($t_1 \dots t_7$) and the signs of the jerk for those segments ($j_1 \dots j_7$). This is stored in the `Profile` struct.

### 2.3 Output & Integration
Once the 7 times are known, the physical state of the motor at any arbitrary time `t` inside the trajectory is calculated using standard 3rd-order integration (see `Profile::integrate`):

$$ \Delta t = \text{time elapsed in current segment} $$
$$ p_{new} = p_0 + v_0 \Delta t + \frac{1}{2} a_0 \Delta t^2 + \frac{1}{6} j \Delta t^3 $$
$$ v_{new} = v_0 + a_0 \Delta t + \frac{1}{2} j \Delta t^2 $$
$$ a_{new} = a_0 + j \Delta t $$

---

## 3. The Solver Engine

Because we don't know beforehand which limits the trajectory will hit (e.g., will it reach $V_{max}$? Will it reach $A_{max}$?), the Ruckig algorithm uses **Profile Templates**.

There are a finite number of ways the 7 segments can combine based on which limits are hit. The algorithm tests these templates simultaneously, checks if they result in physically valid times (all $t_i \ge 0$), and selects the one with the shortest total duration.

### 3.1 The Profile Templates

The C++ reference and our `calculator.rs` classify profiles by the limits they hit:

1.  **`VEL` (Velocity Limited):**
    *   The trajectory is long enough to hit $V_{max}$.
    *   It hits $A_{max}$ while accelerating, coasts at $V_{max}$, and hits $A_{min}$ while decelerating.
    *   Segments: $t_1, t_2, t_3 > 0$, $t_4 > 0$, $t_5, t_6, t_7 > 0$.
    *   **Math:** Because $t_4$ (constant velocity) breaks the dependency between the acceleration and deceleration phases, the math simplifies drastically. We can solve for $t_1, t_2, t_3$ independently of $t_5, t_6, t_7$, usually requiring only square roots.

2.  **`NONE` (Unconstrained):**
    *   A very short move. It reaches neither $V_{max}$ nor $A_{max}$.
    *   Segments: $t_1 > 0$, $t_2 = 0$, $t_3 > 0$, $t_4 = 0$, $t_5 = 0$, $t_6 = 0$, $t_7 > 0$.
    *   **Math:** This results in a complex relationship where the peak velocity depends on the total position change. This formulates a **4th-order (quartic) polynomial**.

3.  **`ACC0` (Acceleration 0 Limited):**
    *   Hits $A_{max}$ during acceleration, but never reaches $V_{max}$ before it must start decelerating. It doesn't hit $-A_{max}$ during deceleration.
    *   Segments: $t_1, t_2, t_3 > 0$, $t_4 = 0$, $t_5 > 0$, $t_6 = 0$, $t_7 > 0$.
    *   **Math:** Requires solving a quartic polynomial.

4.  **`ACC1` (Acceleration 1 Limited):**
    *   Does not hit $A_{max}$, does not hit $V_{max}$, but *does* hit $-A_{max}$ during the heavy braking phase.
    *   Requires solving a quartic polynomial.

5.  **`ACC0_ACC1` (Acceleration 0 & 1 Limited):**
    *   Hits both $A_{max}$ during acceleration and $-A_{max}$ during deceleration, but never coasts at $V_{max}$.
    *   Segments: $t_1, t_2, t_3 > 0$, $t_4 = 0$, $t_5, t_6, t_7 > 0$.
    *   **Math:** Often reducible to simple algebraic equations, avoiding complex root-finding.

*(Note: The algorithm tests these templates in both the "UP" direction (starting with positive jerk) and the "DOWN" direction (starting with negative jerk) to handle moves in negative directions).*

---

## 4. Polynomials & Root Finding (`roots.rs`)

For templates like `NONE`, `ACC0`, and `ACC1`, substituting the integration equations into the boundary conditions ($p_{target}, v_{target}$) yields a 4th-order polynomial of the form:

$$ x^4 + ax^3 + bx^2 + cx + d = 0 $$

Where $x$ represents one of the unknown time segments (e.g., $t_3$).

### How we solve it:
1.  **Analytical Fallback:** We use Descartes' or Ferrari's method (implemented in `solve_quart_monic`). This involves solving a "resolvent cubic" equation first (using `solve_cubic`, which relies on trigonometry and cube roots), and then using those roots to solve two quadratic equations to find the 4 roots of the quartic.
2.  **Newton-Raphson Refinement:** Due to floating-point inaccuracies, the analytical roots can drift slightly. The Ruckig C++ reference (and our `shrink_interval` function) uses the analytical root as a starting guess for a highly optimized Newton-Raphson solver to polish the root to `1e-14` precision.

---

## 5. Walkthrough Example: A Short "NONE" Move

Let's manually trace the algorithm for a short move.
**Initial:** $p_0 = 0, v_0 = 0, a_0 = 0$
**Target:** $p_f = 0.1, v_f = 0, a_f = 0$
**Limits:** $V_{max} = 10, A_{max} = 10, J_{max} = 10$

Because the distance ($0.1$) is so small, the motor won't have time to reach $V_{max}=10$ or $A_{max}=10$. The correct profile will be the `NONE` profile in the UP direction.

### Step 1: The `NONE` Template Structure
For `NONE` (UP), the jerk sequence is:
$j = [+10, \quad 0, \quad -10, \quad 0, \quad 0, \quad 0, \quad +10]$
The time segments active are $t_1, t_3, t_7$. We assume $t_3 = t_5$ in this symmetric case, so the profile shape is effectively a triangle of acceleration, immediately followed by a triangle of deceleration. Let the center time segment be $t$.

### Step 2: Formulating the Equation
(Referencing `time_all_none` in `calculator.rs`)
Since $v_0 = 0, v_f = 0, a_0 = 0, a_f = 0$, many terms cancel out.
The relationship between position change $P_{diff}$ and time $t$ for a pure triangular jerk profile is:
$$ P_{diff} = 2 \cdot J_{max} \cdot t^3 $$
Wait, the actual derivation in Ruckig is more complex to account for non-zero initial states. The code calculates coefficients for a quartic equation:
$a_4 t^4 + a_3 t^3 + a_2 t^2 + a_1 t + a_0 = 0$

With our zeroed starting state, the coefficients calculated in `time_all_none` simplify to:
$pd = 0.1$
$a_3 = 0, \quad a_2 = 0$
$a_1 = -4.0 \cdot \frac{pd}{j_{max}} = -4.0 \cdot \frac{0.1}{10} = -0.04$
$a_0 = 0$

So the polynomial for the time segment $t$ is:
$$ t^4 - 0.04 t = 0 $$
$$ t \cdot (t^3 - 0.04) = 0 $$

### Step 3: Solving the Roots
The roots are $t = 0$ and $t = \sqrt[3]{0.04}$.
$t = \sqrt[3]{0.04} \approx 0.34199$ seconds.

### Step 4: Reconstructing the Profile Times
From the code:
$t_1 = t / 2.0 = 0.17099$
$t_2 = 0$
$t_3 = t = 0.34199$
$t_4, t_5, t_6 = 0$
$t_7 = t / 2.0 = 0.17099$

Total duration = $t_1 + t_3 + t_7 = 0.17099 + 0.34199 + 0.17099 \approx 0.6839$ seconds.

### Step 5: Verification (Integration)
Let's check the peak acceleration at the end of $t_1$:
$a_{peak} = a_0 + J_{max} \cdot t_1 = 0 + 10 \cdot 0.17099 = 1.7099$
This is $< A_{max} (10)$, so the `NONE` profile assumption holds valid.

Let's check peak velocity at the end of $t_3$ (midpoint of trajectory):
$v_{peak} = \text{area under accel triangle} = 0.5 \cdot a_{peak} \cdot (t_1 + t_3/2) = 0.5 \cdot 1.7099 \cdot (0.17099 + 0.17099) = 0.292$
This is $< V_{max} (10)$, so the `NONE` profile assumption holds valid.

### Step 6: Selection
The `Calculator` evaluates `Profile::check(&limits)`. Since no limits were exceeded and the final state mathematically evaluates to $p_f = 0.1, v_f = 0, a_f = 0$, this profile is marked as valid. Its duration (0.683s) is compared against other templates (like `VEL`), and since it is the shortest, it is returned as the active profile.

---

## 6. Braking Trajectories

What happens if the user suddenly commands a new target, but the motor is already traveling at $v_0 = 15$ when $V_{max}$ is set to $10$?

The `calculate` function first detects this overspeed condition. It pauses the normal solver and delegates to `brake.rs` (`get_position_brake_trajectory`).
The braking logic calculates a rapid, 1- or 2-segment profile using $-J_{max}$ to bleed off acceleration and velocity as fast as physically possible until the state returns to a valid boundary ($v \le V_{max}$ and $a \le A_{max}$). 
Only from that new, safe "initial" state does the standard Ruckig profile generation begin.