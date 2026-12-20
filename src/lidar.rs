//! 2D spinning lidar simulated by ray marching against the ground-truth world.

use crate::geometry::{Pose, Vec2};
use crate::rng::Rng;
use crate::world::World;
use std::f64::consts::TAU;

pub struct Lidar {
    pub beams: usize,
    pub max_range: f64,
    /// Std-dev of range noise (metres).
    pub noise: f64,
}

#[derive(Clone, Copy, Debug)]
pub struct Beam {
    pub angle: f64,
    pub range: f64,
    /// true if the beam returned from a surface, false if it hit max range.
    pub hit: bool,
}

impl Beam {
    pub fn end(&self, origin: Vec2) -> Vec2 {
        origin + Vec2::from_angle(self.angle) * self.range
    }
}

pub struct Scan {
    pub origin: Vec2,
    pub beams: Vec<Beam>,
}

impl Default for Lidar {
    fn default() -> Self {
        Self { beams: 120, max_range: 8.0, noise: 0.02 }
    }
}

impl Lidar {
    pub fn scan(&self, world: &World, pose: &Pose, rng: &mut Rng) -> Scan {
        const STEP: f64 = 0.04;
        let beams = (0..self.beams)
            .map(|i| {
                let angle = pose.theta + TAU * i as f64 / self.beams as f64;
                let dir = Vec2::from_angle(angle);
                let mut r = 0.0;
                let mut hit = false;
                while r < self.max_range {
                    r += STEP;
                    if world.occupied_at(pose.p + dir * r) {
                        hit = true;
                        break;
                    }
                }
                let range = if hit {
                    (r + rng.gauss() * self.noise).clamp(0.0, self.max_range)
                } else {
                    self.max_range
                };
                Beam { angle, range, hit }
            })
            .collect();
        Scan { origin: pose.p, beams }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn beam_hits_west_wall() {
        let world = World::warehouse();
        let lidar = Lidar { beams: 4, max_range: 8.0, noise: 0.0 };
        // Beam 2 of 4 points at angle PI (west). Wall face is at x = 1.0.
        let scan = lidar.scan(&world, &Pose::new(3.5, 2.5, 0.0), &mut Rng::new(1));
        let west = scan.beams[2];
        assert!(west.hit);
        assert!((west.range - 2.5).abs() < 0.06, "range {}", west.range);
    }
}
