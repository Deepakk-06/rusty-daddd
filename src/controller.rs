//! Pure-pursuit path tracking controller.

use crate::geometry::{wrap_angle, Pose, Vec2};

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Command {
    /// Linear velocity, m/s.
    pub v: f64,
    /// Angular velocity, rad/s.
    pub w: f64,
}

pub struct PurePursuit {
    pub lookahead: f64,
    pub max_v: f64,
    pub max_w: f64,
    /// Heading error beyond which the robot turns on the spot.
    pub rotate_in_place: f64,
}

impl Default for PurePursuit {
    fn default() -> Self {
        Self { lookahead: 0.9, max_v: 1.2, max_w: 2.0, rotate_in_place: 0.9 }
    }
}

/// Parameter t of the forward intersection of segment a→b with a circle.
fn circle_t(a: Vec2, b: Vec2, c: Vec2, r: f64) -> Option<f64> {
    let d = b - a;
    let f = a - c;
    let qa = d.dot(d);
    if qa < 1e-12 {
        return None;
    }
    let qb = 2.0 * f.dot(d);
    let qc = f.dot(f) - r * r;
    let disc = qb * qb - 4.0 * qa * qc;
    if disc < 0.0 {
        return None;
    }
    let t = (-qb + disc.sqrt()) / (2.0 * qa);
    (0.0..=1.0).contains(&t).then_some(t)
}

impl PurePursuit {
    /// The lookahead point on the path; advances `progress` (segment index).
    pub fn target(&self, pose: &Pose, path: &[Vec2], progress: &mut usize) -> Vec2 {
        for i in *progress..path.len().saturating_sub(1) {
            let (a, b) = (path[i], path[i + 1]);
            if pose.p.dist(b) >= self.lookahead {
                *progress = i;
                return circle_t(a, b, pose.p, self.lookahead).map_or(b, |t| a + (b - a) * t);
            }
        }
        *progress = path.len().saturating_sub(2);
        *path.last().expect("non-empty path")
    }

    pub fn command(&self, pose: &Pose, path: &[Vec2], progress: &mut usize) -> Command {
        let goal = *path.last().expect("non-empty path");
        let to_goal = pose.p.dist(goal);
        let target = self.target(pose, path, progress);
        let alpha = wrap_angle((target - pose.p).angle() - pose.theta);

        if alpha.abs() > self.rotate_in_place {
            return Command { v: 0.0, w: alpha.signum() * self.max_w };
        }
        let ld = pose.p.dist(target).max(0.05);
        let curvature = 2.0 * alpha.sin() / ld;
        // Slow down for sharp turns and when approaching the goal.
        let mut v = self.max_v * (1.0 - 0.7 * alpha.abs() / self.rotate_in_place);
        v = v.min(0.25 + 0.6 * to_goal);
        let mut w = v * curvature;
        if w.abs() > self.max_w {
            v *= self.max_w / w.abs(); // keep curvature, reduce speed
            w = w.signum() * self.max_w;
        }
        Command { v, w }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn straight_ahead_drives_straight() {
        let pp = PurePursuit::default();
        let path = [Vec2::new(0.0, 0.0), Vec2::new(10.0, 0.0)];
        let mut prog = 0;
        let c = pp.command(&Pose::new(0.0, 0.0, 0.0), &path, &mut prog);
        assert!(c.v > 1.0 && c.w.abs() < 1e-9);
    }

    #[test]
    fn target_behind_rotates_in_place() {
        let pp = PurePursuit::default();
        let path = [Vec2::new(0.0, 0.0), Vec2::new(-10.0, 0.0)];
        let mut prog = 0;
        let c = pp.command(&Pose::new(0.0, 0.0, 0.0), &path, &mut prog);
        assert_eq!(c.v, 0.0);
        assert!(c.w.abs() > 1.0);
    }
}
