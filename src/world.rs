//! Ground-truth environment. The robot never reads this directly except through its lidar.

use crate::geometry::Vec2;

pub struct World {
    pub width: usize,
    pub height: usize,
    cells: Vec<bool>,
}

impl World {
    pub fn new(width: usize, height: usize) -> Self {
        Self { width, height, cells: vec![false; width * height] }
    }

    pub fn set(&mut self, x: i64, y: i64) {
        if self.in_bounds(x, y) {
            let i = y as usize * self.width + x as usize;
            self.cells[i] = true;
        }
    }

    /// Fill [x0, x1) × [y0, y1).
    pub fn fill_rect(&mut self, x0: i64, y0: i64, x1: i64, y1: i64) {
        for y in y0..y1 {
            for x in x0..x1 {
                self.set(x, y);
            }
        }
    }

    /// A 60 m × 24 m warehouse: outer walls, two banks of shelving racks with a
    /// cross-aisle, and a few pallets dropped in the aisles that the robot has
    /// to discover and route around.
    pub fn warehouse() -> Self {
        let mut w = World::new(60, 24);
        w.fill_rect(0, 0, 60, 1);
        w.fill_rect(0, 23, 60, 24);
        w.fill_rect(0, 0, 1, 24);
        w.fill_rect(59, 0, 60, 24);
        for x in (8..=50).step_by(6) {
            w.fill_rect(x, 4, x + 2, 10); // south rack bank
            w.fill_rect(x, 14, x + 2, 20); // north rack bank
        }
        // Stray pallets (not on any floor plan).
        for (x, y) in [(17, 12), (23, 2), (41, 17)] {
            w.set(x, y);
        }
        w
    }

    pub fn in_bounds(&self, x: i64, y: i64) -> bool {
        x >= 0 && y >= 0 && (x as usize) < self.width && (y as usize) < self.height
    }

    /// Out-of-bounds counts as occupied.
    pub fn occupied(&self, x: i64, y: i64) -> bool {
        !self.in_bounds(x, y) || self.cells[y as usize * self.width + x as usize]
    }

    pub fn occupied_at(&self, p: Vec2) -> bool {
        let (x, y) = p.cell();
        self.occupied(x, y)
    }

    /// Does a disc of `radius` centred at `p` overlap any occupied cell?
    pub fn collides(&self, p: Vec2, radius: f64) -> bool {
        let (x0, y0) = Vec2::new(p.x - radius, p.y - radius).cell();
        let (x1, y1) = Vec2::new(p.x + radius, p.y + radius).cell();
        for y in y0..=y1 {
            for x in x0..=x1 {
                if self.occupied(x, y) {
                    let cx = p.x.clamp(x as f64, x as f64 + 1.0);
                    let cy = p.y.clamp(y as f64, y as f64 + 1.0);
                    if Vec2::new(cx, cy).dist(p) < radius {
                        return true;
                    }
                }
            }
        }
        false
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn walls_and_free_space() {
        let w = World::warehouse();
        assert!(w.occupied(0, 5));
        assert!(w.occupied(-1, 5));
        assert!(!w.occupied(2, 2));
        assert!(w.occupied(8, 5)); // a rack
    }

    #[test]
    fn disc_collision() {
        let w = World::warehouse();
        assert!(!w.collides(Vec2::new(2.5, 2.5), 0.3));
        assert!(w.collides(Vec2::new(1.2, 2.5), 0.3));
    }
}
