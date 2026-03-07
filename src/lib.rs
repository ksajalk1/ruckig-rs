#![no_std]

//! Ruckig-rs (1-DOF)
//!
//! A memory-efficient, no_std Rust implementation of the Ruckig Online Trajectory Generation (OTG) algorithm.

pub mod brake;
pub mod calculator;
pub mod profile;
pub mod roots;

pub use crate::calculator::Calculator;
pub use crate::profile::{KinematicLimits, KinematicState, Profile};
