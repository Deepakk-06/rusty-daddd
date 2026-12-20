//! A* global planner on the occupancy grid with obstacle inflation and
//! line-of-sight path smoothing. Unknown space is treated optimistically
//! (traversable, slightly more expensive) so the robot explores as it goes.

use crate::geometry::{cell_center, Vec2};
use crate::mapping::{CellState, OccupancyGrid};
use std::cmp::Ordering;
use std::collections::BinaryHeap;
use std::f64::consts::SQRT_2;

pub struct Planner {
    /// Robot footprint radius used for clearance checks (m).
    pub robot_radius: f64,
    /// Extra cost for cells touching an obstacle: keeps paths mid-aisle but
    /// still allows squeezing through when that is the only way (soft costmap).
    pub proximity_penalty: f64,
    /// Extra cost per step through unknown cells (prefers mapped space).
    pub unknown_penalty: f64,
}

impl Default for Planner {
    fn default() -> Self {
        Self { robot_radius: 0.35, proximity_penalty: 4.0, unknown_penalty: 0.3 }
    }
}

#[derive(PartialEq)]
struct Node {
    f: f64,
    cell: usize,
}
impl Eq for Node {}
impl Ord for Node {
    fn cmp(&self, o: &Self) -> Ordering {
        o.f.total_cmp(&self.f) // min-heap
    }
}
impl PartialOrd for Node {
    fn partial_cmp(&self, o: &Self) -> Option<Ordering> {
        Some(self.cmp(o))
    }
}

impl Planner {
    fn passable(grid: &OccupancyGrid, (x, y): (i64, i64)) -> bool {
        grid.in_bounds(x, y) && grid.state(x, y) != CellState::Occupied
    }

    fn near_obstacle(grid: &OccupancyGrid, (x, y): (i64, i64)) -> bool {
        (-1..=1).any(|dy| (-1..=1).any(|dx| grid.state(x + dx, y + dy) == CellState::Occupied))
    }

    /// Plan from `start` to `goal` over the robot's current belief map.
    pub fn plan(&self, grid: &OccupancyGrid, start: Vec2, goal: Vec2) -> Option<Vec<Vec2>> {
        let w = grid.width as i64;
        let s = start.cell();
        let g = goal.cell();
        if !grid.in_bounds(s.0, s.1) || !Self::passable(grid, g) || grid.disc_hits_obstacle(goal, self.robot_radius) {
            return None;
        }
        let idx = |(x, y): (i64, i64)| (y * w + x) as usize;
        let pos = |i: usize| ((i as i64) % w, (i as i64) / w);
        let heur = |(x, y): (i64, i64)| {
            let (dx, dy) = ((x - g.0).abs() as f64, (y - g.1).abs() as f64);
            dx.max(dy) + (SQRT_2 - 1.0) * dx.min(dy) // octile distance (admissible)
        };

        let n = grid.width * grid.height;
        let mut cost = vec![f64::INFINITY; n];
        let mut parent = vec![usize::MAX; n];
        let mut closed = vec![false; n];
        let mut open = BinaryHeap::new();
        cost[idx(s)] = 0.0;
        open.push(Node { f: heur(s), cell: idx(s) });

        while let Some(Node { cell, .. }) = open.pop() {
            if closed[cell] {
                continue;
            }
            closed[cell] = true;
            let c = pos(cell);
            if c == g {
                let mut cells = vec![cell];
                while parent[*cells.last().unwrap()] != usize::MAX {
                    cells.push(parent[*cells.last().unwrap()]);
                }
                cells.reverse();
                let mut path: Vec<Vec2> = cells.into_iter().map(|i| cell_center(pos(i))).collect();
                path[0] = start;
                *path.last_mut().unwrap() = goal;
                return Some(self.smooth(grid, path));
            }
            for (dx, dy) in [(1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)] {
                let nb = (c.0 + dx, c.1 + dy);
                if !Self::passable(grid, nb) {
                    continue;
                }
                let diagonal = dx != 0 && dy != 0;
                if diagonal && !(Self::passable(grid, (c.0 + dx, c.1)) && Self::passable(grid, (c.0, c.1 + dy))) {
                    continue; // never cut an obstacle corner
                }
                let mut step = if diagonal { SQRT_2 } else { 1.0 };
                if Self::near_obstacle(grid, nb) {
                    step += self.proximity_penalty;
                }
                if grid.state(nb.0, nb.1) == CellState::Unknown {
                    step += self.unknown_penalty;
                }
                let ni = idx(nb);
                let nc = cost[cell] + step;
                if nc < cost[ni] {
                    cost[ni] = nc;
                    parent[ni] = cell;
                    open.push(Node { f: nc + heur(nb), cell: ni });
                }
            }
        }
        None
    }

    /// Can the robot's footprint (inflated to `clearance`) sweep the segment a→b?
    /// Samples within `ignore_near` metres of `a` are skipped (the robot's own spot).
    pub fn segment_clear(&self, grid: &OccupancyGrid, a: Vec2, b: Vec2, clearance: f64, ignore_near: f64) -> bool {
        let steps = (a.dist(b) / 0.1).ceil().max(1.0) as usize;
        (0..=steps).all(|i| {
            let p = a + (b - a) * (i as f64 / steps as f64);
            p.dist(a) < ignore_near || !grid.disc_hits_obstacle(p, clearance)
        })
    }

    /// String-pulling: replace staircase grid paths with straight segments,
    /// but only where the shortcut keeps a comfortable margin.
    fn smooth(&self, grid: &OccupancyGrid, path: Vec<Vec2>) -> Vec<Vec2> {
        if path.len() <= 2 {
            return path;
        }
        let margin = self.robot_radius + 0.3;
        let mut out = vec![path[0]];
        let mut i = 0;
        while i < path.len() - 1 {
            let mut j = path.len() - 1;
            while j > i + 1 && !self.segment_clear(grid, path[i], path[j], margin, 0.5) {
                j -= 1;
            }
            out.push(path[j]);
            i = j;
        }
        out
    }

    /// Has newly mapped space made the remaining path unsafe?
    pub fn path_blocked(&self, grid: &OccupancyGrid, path: &[Vec2], from: usize, robot: Vec2) -> bool {
        let rest = &path[from.min(path.len() - 1)..];
        let mut a = robot;
        for (k, &b) in rest.iter().skip(1).enumerate() {
            let ignore = if k == 0 { 0.5 } else { 0.0 };
            if !self.segment_clear(grid, a, b, self.robot_radius, ignore) {
                return true;
            }
            a = b;
        }
        false
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::world::World;

    #[test]
    fn finds_path_around_racks_on_known_map() {
        let grid = OccupancyGrid::from_world(&World::warehouse());
        let p = Planner::default();
        let path = p.plan(&grid, Vec2::new(2.5, 2.5), Vec2::new(47.5, 21.5)).expect("path");
        for w in path.windows(2) {
            assert!(p.segment_clear(&grid, w[0], w[1], p.robot_radius, 0.0));
        }
    }

    #[test]
    fn every_mission_leg_is_reachable() {
        let grid = OccupancyGrid::from_world(&World::warehouse());
        let p = Planner::default();
        let mut at = Vec2::new(2.5, 2.5);
        for m in crate::sim::default_missions() {
            assert!(p.plan(&grid, at, m.goal).is_some(), "unreachable: {}", m.name);
            at = m.goal;
        }
    }

    #[test]
    fn rejects_goal_inside_rack() {
        let grid = OccupancyGrid::from_world(&World::warehouse());
        assert!(Planner::default().plan(&grid, Vec2::new(2.5, 2.5), Vec2::new(8.5, 6.5)).is_none());
    }
}
