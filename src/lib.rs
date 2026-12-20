//! warebot: an autonomous mobile robot stack in pure Rust.
//!
//! Pipeline, run every control tick:
//!
//! ```text
//!  World (ground truth) ──► Lidar ──► OccupancyGrid (log-odds mapping)
//!                                          │
//!                                          ▼
//!  Robot (diff drive) ◄── PurePursuit ◄── A* Planner (inflated, replans on new obstacles)
//! ```

pub mod controller;
pub mod geometry;
pub mod lidar;
pub mod mapping;
pub mod planner;
pub mod render;
pub mod rng;
pub mod robot;
pub mod sim;
pub mod world;
