# Ruckig-rs (1-DOF)

A memory-efficient, `no_std` Rust implementation of the Ruckig Online Trajectory Generation (OTG) algorithm for single Degree-of-Freedom (1-DOF) systems.

## Objective

The goal of this project is to provide a high-performance, deterministic trajectory generator suitable for bare-metal hardware like STM32 microcontrollers.

## Key Features

- **1st, 2nd, and 3rd Order Constraints:** Respects position, velocity, acceleration, and jerk limits.
- **Arbitrary Target States:** Supports target position, velocity, and acceleration.
- **Zero Heap Allocation:** Strictly `#![no_std]` and stack-based for real-time safety.
- **Deterministic:** Guaranteed execution time for real-time control loops.

## Project Structure

```
ruckig-rs/
├── src/
│   ├── lib.rs          # Main entry point, Ruckig API struct
│   ├── profile.rs      # KinematicState, KinematicLimits, Profile (9-segment representation)
│   ├── calculator.rs   # Core trajectory solver (5 analytical profile templates)
│   ├── brake.rs        # Pre-braking when initial state violates limits
│   └── roots.rs        # Cubic/quartic polynomial solvers, Newton-Raphson refinement
├── tests/
│   ├── compatibility.rs  # Verification against C++ Ruckig reference values
│   └── online.rs         # Online target interruption (mid-motion re-planning)
└── hardware-integration/   # STM32F446RE validation testbed (Dual-loop architecture)
```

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

    ruckig.current_state = KinematicState { p: 0.0, v: 0.0, a: 0.0 };
    let target = KinematicState { p: 10.0, v: 0.0, a: 0.0 };

    if ruckig.calculate(target) {
        // In your control loop (e.g. 1ms)
        let dt = 0.001;
        let new_state = ruckig.update(dt);
        println!("New position: {}", new_state.p);
    }
}
```

## Running Tests

```bash
cargo test
```

## Hardware Validation: Running on STM32F446RE (Nucleo Board)

The `hardware-integration/` directory contains the dissertation validation firmware. It demonstrates a dual-loop DDA architecture using hardware timers and the ARM DWT cycle counter for Worst-Case Execution Time (WCET) evaluation.

### Prerequisites

```bash
# Install the ARM Cortex-M4 compilation target
rustup target add thumbv7em-none-eabihf

# Install the flash/debug tool
cargo install probe-rs-tools
```

### Build and Flash

```bash
cd hardware-integration
cargo run --release
```

This builds the firmware, flashes it to the board, and uses defmt/semihosting to output real-time RAM-buffered telemetry including WCET cycles.
