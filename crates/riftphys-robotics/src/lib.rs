// SPDX-License-Identifier: Apache-2.0
//! Robots in RiftPhys. The results and their limits are in docs/ROVER.md.
//!
//! - `rover`: a four-wheel rover that reaches a goal past posts, using only its own sensors.
//! - `rover_hills`: the same rover on slopes and rough ground.
//! - `rng`: SplitMix64, so every course and every bit of sensor noise replays from its seed.

pub mod rng;
pub mod rover;
pub mod rover_hills;
