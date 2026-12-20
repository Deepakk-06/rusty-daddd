//! ANSI terminal dashboard: shows the robot's *belief* (its map), not the ground truth.

use crate::geometry::Vec2;
use crate::mapping::CellState;
use crate::sim::{Simulation, Status};
use std::collections::HashSet;
use std::fmt::Write;

const RESET: &str = "\x1b[0m";

fn heading_arrow(theta: f64) -> char {
    const ARROWS: [char; 8] = ['→', '↗', '↑', '↖', '←', '↙', '↓', '↘'];
    let k = ((theta.rem_euclid(std::f64::consts::TAU) / (std::f64::consts::TAU / 8.0)).round() as usize) % 8;
    ARROWS[k]
}

fn rasterize_path(path: &[Vec2]) -> HashSet<(i64, i64)> {
    let mut cells = HashSet::new();
    for w in path.windows(2) {
        let n = (w[0].dist(w[1]) / 0.25).ceil().max(1.0) as usize;
        for i in 0..=n {
            cells.insert((w[0] + (w[1] - w[0]) * (i as f64 / n as f64)).cell());
        }
    }
    cells
}

pub fn frame(sim: &Simulation) -> String {
    let mut s = String::with_capacity(32 * 1024);
    s.push_str("\x1b[H"); // cursor home (no full clear → no flicker)

    let p = sim.robot.pose;
    let status = match &sim.status {
        Status::Running => "\x1b[92mRUNNING\x1b[0m".to_string(),
        Status::Done => "\x1b[96mALL MISSIONS COMPLETE\x1b[0m".to_string(),
        Status::Failed(e) => format!("\x1b[91mFAILED: {e}\x1b[0m"),
    };
    let _ = writeln!(
        s,
        "\x1b[1mwarebot\x1b[0m  ·  autonomous warehouse robot  ·  {status}\x1b[K"
    );
    let _ = writeln!(
        s,
        "t={:6.1}s  pose=({:5.2},{:5.2},{:+5.0}°)  v={:4.2} m/s  ω={:+5.2} rad/s  odo={:6.1} m  plans={:3}  mapped={:4.1}%  collisions={}\x1b[K",
        sim.time(),
        p.p.x,
        p.p.y,
        p.theta.to_degrees(),
        sim.robot.v,
        sim.robot.w,
        sim.robot.odometer,
        sim.plans,
        sim.map.explored_fraction() * 100.0,
        sim.robot.collisions
    );

    let path = rasterize_path(&sim.path);
    let hits: HashSet<(i64, i64)> = sim
        .last_scan
        .as_ref()
        .map(|sc| sc.beams.iter().filter(|b| b.hit).map(|b| b.end(sc.origin).cell()).collect())
        .unwrap_or_default();
    let robot_cell = p.p.cell();
    let done: HashSet<usize> = sim.completed.iter().map(|&(i, _)| i).collect();

    for y in (0..sim.map.height as i64).rev() {
        for x in 0..sim.map.width as i64 {
            let c = (x, y);
            let goal_idx = sim.missions.iter().position(|m| m.goal.cell() == c);
            let cell: String = if c == robot_cell {
                format!("\x1b[1;30;102m{} {RESET}", heading_arrow(p.theta))
            } else if let Some(i) = goal_idx {
                if done.contains(&i) {
                    format!("\x1b[1;92m✓{}{RESET}", i + 1)
                } else if i == sim.current {
                    format!("\x1b[1;30;105m★{}{RESET}", i + 1)
                } else {
                    format!("\x1b[95m◇{}{RESET}", i + 1)
                }
            } else if hits.contains(&c) {
                format!("\x1b[91m▓▓{RESET}")
            } else if path.contains(&c) && sim.status == Status::Running {
                format!("\x1b[93m··{RESET}")
            } else {
                match sim.map.state(x, y) {
                    CellState::Occupied => format!("\x1b[97m██{RESET}"),
                    CellState::Free => "  ".to_string(),
                    CellState::Unknown => format!("\x1b[90m░░{RESET}"),
                }
            };
            s.push_str(&cell);
        }
        s.push_str("\x1b[K\n");
    }

    let _ = writeln!(s, "\x1b[90m░░ unknown  \x1b[97m██\x1b[0m mapped obstacle  \x1b[91m▓▓\x1b[0m lidar returns  \x1b[93m··\x1b[0m planned path  \x1b[105m ★\x1b[0m active goal\x1b[K");
    for (i, m) in sim.missions.iter().enumerate() {
        let mark = if let Some(&(_, t)) = sim.completed.iter().find(|(j, _)| *j == i) {
            format!("\x1b[92m✓ done @ {t:5.1}s\x1b[0m")
        } else if i == sim.current && sim.status == Status::Running {
            format!("\x1b[95m▶ in progress ({:4.1} m away)\x1b[0m", p.p.dist(m.goal))
        } else {
            "\x1b[90m· queued\x1b[0m".to_string()
        };
        let _ = writeln!(s, "  {}. {:28} {}\x1b[K", i + 1, m.name, mark);
    }
    s
}

pub fn summary(sim: &Simulation) -> String {
    let t = sim.time().max(1e-9);
    format!(
        "status: {:?}\nmissions completed: {}/{}\nsimulated time: {:.1} s\ndistance driven: {:.1} m (avg {:.2} m/s)\nplans computed: {}\nmap explored: {:.1}%\ncollisions: {}\n",
        sim.status,
        sim.completed.len(),
        sim.missions.len(),
        sim.time(),
        sim.robot.odometer,
        sim.robot.odometer / t,
        sim.plans,
        sim.map.explored_fraction() * 100.0,
        sim.robot.collisions
    )
}
