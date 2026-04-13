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
└── firmware/             # STM32F446RE demo application (see below)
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

## Firmware: Running on STM32F446RE (Nucleo Board)

The `firmware/` directory contains a ready-to-flash demo application for the **NUCLEO-F446RE** development board. It computes a trajectory and streams the position, velocity, and acceleration values as CSV over the ST-Link virtual COM port (UART).

### Prerequisites

```bash
# Install the ARM Cortex-M4 compilation target
rustup target add thumbv7em-none-eabihf

# Install the flash/debug tool
cargo install probe-rs-tools
```

### Build and Flash

```bash
cd firmware
cargo run --release
```

This builds the firmware, flashes it to the board via the built-in ST-Link, and starts execution.

### Viewing Output

Open a serial terminal at **115200 baud** on the ST-Link virtual COM port:

```bash
# macOS
screen /dev/tty.usbmodem* 115200

# Linux
screen /dev/ttyACM0 115200
```

You will see CSV output like:

```
=== Ruckig-rs Trajectory Demo (STM32F446RE) ===
Move: p=0 -> p=10, rest to rest
Limits: v_max=2, a_max=2, j_max=10
Duration: 6.2000 s

t,p,v,a
0.0100,0.000017,0.000500,0.100000
0.0200,0.000133,0.002000,0.200000
...
6.2000,10.000000,0.000000,0.000000

=== Done ===
```

### Hardware Details

| Item | Value |
|------|-------|
| Board | NUCLEO-F446RE |
| MCU | STM32F446RET6 (Cortex-M4F, 180 MHz) |
| Flash / RAM | 512 KB / 128 KB |
| Firmware size | ~52 KB flash, 4 bytes RAM |
| UART | USART2 on PA2 (TX), routed to ST-Link virtual COM port |
| Clock source | 8 MHz HSE from ST-Link MCO |

### Notes

- The library uses `f64` for precision. The Cortex-M4F FPU only supports `f32` natively, so `f64` operations are emulated in software. At 180 MHz this is more than fast enough for real-time trajectory generation at typical control loop rates (1-10 kHz).
- The demo uses a simple polling loop with `delay_ms(10)`. For production use, move the `ruckig.update(dt)` call into a hardware timer interrupt for deterministic timing.
