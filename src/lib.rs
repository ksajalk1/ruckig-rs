#![no_std]

//! Ruckig-rs (1-DOF)
//! 
//! A memory-efficient, no_std Rust implementation of the Ruckig Online Trajectory Generation (OTG) algorithm.

pub mod roots;
pub mod brake;
pub mod profile;

pub use crate::profile::{KinematicState, KinematicLimits, Profile};
