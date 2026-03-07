# Ruckig-rs (1-DOF)

A memory-efficient, `no_std` Rust implementation of the Ruckig Online Trajectory Generation (OTG) algorithm for single Degree-of-Freedom (1-DOF) systems.

## Objective
The goal of this project is to provide a high-performance, deterministic trajectory generator suitable for bare-metal hardware like STM32 microcontrollers. 

## Key Features
- **1st, 2nd, and 3rd Order Constraints:** Respects position, velocity, acceleration, and jerk limits.
- **Arbitrary Target States:** Supports target position, velocity, and acceleration.
- **Zero Heap Allocation:** Strictly `#![no_std]` and stack-based for real-time safety.
- **Deterministic:** Guaranteed execution time for real-time control loops.

## Current State
- [x] Initial Research & Planning
- [ ] Phase 1: Foundation & Math Core (Pending)

## Usage
*Usage instructions will be added as the API stabilizes.*
