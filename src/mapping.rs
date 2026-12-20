//! Probabilistic occupancy-grid mapping with log-odds updates.

use crate::lidar::Scan;
use crate::world::World;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CellState {
    Unknown,
    Free,
    Occupied,
}

const L_FREE: f32 = -0.4;
const L_OCC: f32 = 0.9;
const L_MIN: f32 = -4.0;
const L_MAX: f32 = 4.0;
const OCC_THRESHOLD: f32 = 0.7;
const FREE_THRESHOLD: f32 = -0.7;

pub struct OccupancyGrid {
    pub width: usize,
    pub height: usize,
    logodds: Vec<f32>,
}

impl OccupancyGrid {
    pub fn new(width: usize, height: usize) -> Self {
        Self { width, height, logodds: vec![0.0; width * height] }
    }

    /// A perfectly known map (handy for tests and benchmarking the planner).
    pub fn from_world(world: &World) -> Self {
        let mut g = Self::new(world.width, world.height);
        for y in 0..world.height as i64 {
            for x in 0..world.width as i64 {
                let i = g.idx(x, y).unwrap();
                g.logodds[i] = if world.occupied(x, y) { L_MAX } else { L_MIN };
            }
        }
        g
    }

    fn idx(&self, x: i64, y: i64) -> Option<usize> {
        self.in_bounds(x, y).then(|| y as usize * self.width + x as usize)
    }

    pub fn in_bounds(&self, x: i64, y: i64) -> bool {
        x >= 0 && y >= 0 && (x as usize) < self.width && (y as usize) < self.height
    }

    fn add(&mut self, x: i64, y: i64, l: f32) {
        if let Some(i) = self.idx(x, y) {
            self.logodds[i] = (self.logodds[i] + l).clamp(L_MIN, L_MAX);
        }
    }

    /// P(occupied) for a cell; 0.5 means unknown.
    pub fn probability(&self, x: i64, y: i64) -> f64 {
        match self.idx(x, y) {
            Some(i) => 1.0 - 1.0 / (1.0 + (self.logodds[i] as f64).exp()),
            None => 1.0,
        }
    }

    pub fn state(&self, x: i64, y: i64) -> CellState {
        match self.idx(x, y) {
            None => CellState::Occupied,
            Some(i) => {
                let l = self.logodds[i];
                if l > OCC_THRESHOLD {
                    CellState::Occupied
                } else if l < FREE_THRESHOLD {
                    CellState::Free
                } else {
                    CellState::Unknown
                }
            }
        }
    }

    /// Fuse one lidar scan: cells a beam passes through become more likely free,
    /// the cell where it returned becomes more likely occupied.
    pub fn integrate(&mut self, scan: &Scan) {
        let origin = scan.origin.cell();
        for beam in &scan.beams {
            let end = beam.end(scan.origin).cell();
            let ray = bresenham(origin, end);
            let last = ray.len() - 1;
            for (i, &(x, y)) in ray.iter().enumerate() {
                if i == last && beam.hit {
                    self.add(x, y, L_OCC);
                } else {
                    self.add(x, y, L_FREE);
                }
            }
        }
    }

    /// Would a disc of `radius` at `p` overlap a cell the robot believes is occupied?
    pub fn disc_hits_obstacle(&self, p: crate::geometry::Vec2, radius: f64) -> bool {
        use crate::geometry::Vec2;
        let (x0, y0) = Vec2::new(p.x - radius, p.y - radius).cell();
        let (x1, y1) = Vec2::new(p.x + radius, p.y + radius).cell();
        (y0..=y1).any(|y| {
            (x0..=x1).any(|x| {
                self.state(x, y) == CellState::Occupied && {
                    let c = Vec2::new(p.x.clamp(x as f64, x as f64 + 1.0), p.y.clamp(y as f64, y as f64 + 1.0));
                    c.dist(p) < radius
                }
            })
        })
    }

    /// Fraction of cells that are no longer unknown.
    pub fn explored_fraction(&self) -> f64 {
        let known = self.logodds.iter().filter(|&&l| !(FREE_THRESHOLD..=OCC_THRESHOLD).contains(&l)).count();
        known as f64 / self.logodds.len() as f64
    }

    /// Export as a binary PGM image (ROS map_server style: white free, black occupied, grey unknown).
    pub fn to_pgm(&self) -> Vec<u8> {
        let mut out = format!("P5\n{} {}\n255\n", self.width, self.height).into_bytes();
        for y in (0..self.height as i64).rev() {
            for x in 0..self.width as i64 {
                out.push(match self.state(x, y) {
                    CellState::Free => 254,
                    CellState::Occupied => 0,
                    CellState::Unknown => 205,
                });
            }
        }
        out
    }
}

/// Integer line rasterisation from `a` to `b`, inclusive of both ends.
pub fn bresenham(a: (i64, i64), b: (i64, i64)) -> Vec<(i64, i64)> {
    let (mut x, mut y) = a;
    let dx = (b.0 - x).abs();
    let dy = -(b.1 - y).abs();
    let sx = if x < b.0 { 1 } else { -1 };
    let sy = if y < b.1 { 1 } else { -1 };
    let mut err = dx + dy;
    let mut out = Vec::with_capacity((dx - dy) as usize + 1);
    loop {
        out.push((x, y));
        if (x, y) == b {
            break;
        }
        let e2 = 2 * err;
        if e2 >= dy {
            err += dy;
            x += sx;
        }
        if e2 <= dx {
            err += dx;
            y += sy;
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geometry::Pose;
    use crate::lidar::Lidar;
    use crate::rng::Rng;

    #[test]
    fn bresenham_endpoints() {
        let l = bresenham((0, 0), (5, 2));
        assert_eq!(l.first(), Some(&(0, 0)));
        assert_eq!(l.last(), Some(&(5, 2)));
        assert_eq!(l.len(), 6);
    }

    #[test]
    fn repeated_scans_converge() {
        let world = World::warehouse();
        let mut map = OccupancyGrid::new(world.width, world.height);
        let lidar = Lidar::default();
        let mut rng = Rng::new(7);
        let pose = Pose::new(4.5, 2.5, 0.0);
        for _ in 0..5 {
            map.integrate(&lidar.scan(&world, &pose, &mut rng));
        }
        assert_eq!(map.state(4, 0), CellState::Occupied); // floor-edge wall
        assert_eq!(map.state(6, 2), CellState::Free);
        assert_eq!(map.state(40, 20), CellState::Unknown); // never seen
    }
}
