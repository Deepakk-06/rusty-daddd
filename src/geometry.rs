//! Minimal 2D geometry: vectors, poses, angle helpers.

use std::f64::consts::{PI, TAU};
use std::ops::{Add, Mul, Sub};

#[derive(Clone, Copy, Debug, PartialEq, Default)]
pub struct Vec2 {
    pub x: f64,
    pub y: f64,
}

impl Vec2 {
    pub const fn new(x: f64, y: f64) -> Self {
        Self { x, y }
    }
    pub fn from_angle(a: f64) -> Self {
        Self::new(a.cos(), a.sin())
    }
    pub fn norm(self) -> f64 {
        self.x.hypot(self.y)
    }
    pub fn dot(self, o: Vec2) -> f64 {
        self.x * o.x + self.y * o.y
    }
    pub fn dist(self, o: Vec2) -> f64 {
        (self - o).norm()
    }
    pub fn angle(self) -> f64 {
        self.y.atan2(self.x)
    }
    /// Integer grid cell containing this point (1 cell = 1 metre).
    pub fn cell(self) -> (i64, i64) {
        (self.x.floor() as i64, self.y.floor() as i64)
    }
}

impl Add for Vec2 {
    type Output = Vec2;
    fn add(self, o: Vec2) -> Vec2 {
        Vec2::new(self.x + o.x, self.y + o.y)
    }
}
impl Sub for Vec2 {
    type Output = Vec2;
    fn sub(self, o: Vec2) -> Vec2 {
        Vec2::new(self.x - o.x, self.y - o.y)
    }
}
impl Mul<f64> for Vec2 {
    type Output = Vec2;
    fn mul(self, k: f64) -> Vec2 {
        Vec2::new(self.x * k, self.y * k)
    }
}

/// Wrap an angle into [-PI, PI).
pub fn wrap_angle(a: f64) -> f64 {
    (a + PI).rem_euclid(TAU) - PI
}

pub fn cell_center((x, y): (i64, i64)) -> Vec2 {
    Vec2::new(x as f64 + 0.5, y as f64 + 0.5)
}

/// Robot pose in the world frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pose {
    pub p: Vec2,
    pub theta: f64,
}

impl Pose {
    pub fn new(x: f64, y: f64, theta: f64) -> Self {
        Self { p: Vec2::new(x, y), theta }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn wrap_angle_stays_in_range() {
        for k in -20..20 {
            let a = wrap_angle(k as f64 * 0.77);
            assert!((-PI..PI).contains(&a));
        }
        assert!((wrap_angle(3.0 * PI) + PI).abs() < 1e-9);
    }

    #[test]
    fn cell_floors_negative() {
        assert_eq!(Vec2::new(-0.2, 1.9).cell(), (-1, 1));
    }
}
