//! Differential-drive robot kinematics with wheel-speed saturation and collision checks.

use crate::controller::Command;
use crate::geometry::{wrap_angle, Pose, Vec2};
use crate::world::World;

pub struct DiffDrive {
    pub wheel_base: f64,
    pub max_wheel_speed: f64,
    /// Footprint radius (m).
    pub radius: f64,
}

impl Default for DiffDrive {
    fn default() -> Self {
        Self { wheel_base: 0.45, max_wheel_speed: 1.5, radius: 0.3 }
    }
}

pub struct Robot {
    pub pose: Pose,
    pub drive: DiffDrive,
    /// Actual velocities after wheel saturation.
    pub v: f64,
    pub w: f64,
    pub odometer: f64,
    pub collisions: u32,
}

impl Robot {
    pub fn new(pose: Pose) -> Self {
        Self { pose, drive: DiffDrive::default(), v: 0.0, w: 0.0, odometer: 0.0, collisions: 0 }
    }

    /// Advance by `dt` seconds. Returns false if the motion was blocked by a collision.
    pub fn step(&mut self, cmd: Command, dt: f64, world: &World) -> bool {
        let half = self.drive.wheel_base / 2.0;
        let (mut vl, mut vr) = (cmd.v - cmd.w * half, cmd.v + cmd.w * half);
        let scale = (vl.abs().max(vr.abs()) / self.drive.max_wheel_speed).max(1.0);
        vl /= scale;
        vr /= scale;
        let v = (vl + vr) / 2.0;
        let w = (vr - vl) / self.drive.wheel_base;

        // Exact integration along a circular arc.
        let Pose { p, theta } = self.pose;
        let nt = theta + w * dt;
        let np = if w.abs() < 1e-9 {
            p + Vec2::from_angle(theta) * (v * dt)
        } else {
            let r = v / w;
            Vec2::new(p.x + r * (nt.sin() - theta.sin()), p.y - r * (nt.cos() - theta.cos()))
        };

        if world.collides(np, self.drive.radius) {
            self.collisions += 1;
            self.v = 0.0;
            self.w = w;
            self.pose.theta = wrap_angle(nt);
            return false;
        }
        self.odometer += p.dist(np);
        self.pose = Pose { p: np, theta: wrap_angle(nt) };
        self.v = v;
        self.w = w;
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn wheel_saturation_limits_speed() {
        let world = World::new(50, 50);
        let mut r = Robot::new(Pose::new(25.0, 25.0, 0.0));
        r.step(Command { v: 5.0, w: 0.0 }, 0.1, &world);
        assert!((r.v - 1.5).abs() < 1e-9);
    }

    #[test]
    fn full_circle_returns_home() {
        let world = World::new(50, 50);
        let mut r = Robot::new(Pose::new(25.0, 25.0, 0.0));
        let w = 1.0;
        let steps = (std::f64::consts::TAU / w / 0.01).round() as usize;
        for _ in 0..steps {
            r.step(Command { v: 0.5, w }, 0.01, &world);
        }
        assert!(r.pose.p.dist(Vec2::new(25.0, 25.0)) < 0.01);
    }

    #[test]
    fn blocked_by_wall() {
        let world = World::warehouse();
        let mut r = Robot::new(Pose::new(1.35, 2.5, std::f64::consts::PI));
        assert!(!r.step(Command { v: 1.0, w: 0.0 }, 0.1, &world));
        assert_eq!(r.collisions, 1);
    }
}
