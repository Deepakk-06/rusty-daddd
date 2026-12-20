//! Mission executive: sense → map → plan → control → act, one tick at a time.

use crate::controller::{Command, PurePursuit};
use crate::geometry::{Pose, Vec2};
use crate::lidar::{Lidar, Scan};
use crate::mapping::OccupancyGrid;
use crate::planner::Planner;
use crate::rng::Rng;
use crate::robot::Robot;
use crate::world::World;

#[derive(Clone, Debug)]
pub struct Mission {
    pub name: &'static str,
    pub goal: Vec2,
}

pub fn default_missions() -> Vec<Mission> {
    vec![
        Mission { name: "Pick  · aisle 2 cross-dock", goal: Vec2::new(12.5, 11.5) },
        Mission { name: "Pick  · rack bay B7", goal: Vec2::new(35.5, 6.5) },
        Mission { name: "Pick  · north bay N9", goal: Vec2::new(47.5, 21.5) },
        Mission { name: "Charge · east charger", goal: Vec2::new(57.5, 12.5) },
        Mission { name: "Drop  · packing station", goal: Vec2::new(3.5, 21.5) },
        Mission { name: "Home  · dock", goal: Vec2::new(2.5, 2.5) },
    ]
}

#[derive(Clone, Debug, PartialEq)]
pub enum Status {
    Running,
    Done,
    Failed(String),
}

pub struct Simulation {
    pub world: World,
    pub map: OccupancyGrid,
    pub robot: Robot,
    pub lidar: Lidar,
    pub planner: Planner,
    pub controller: PurePursuit,
    pub rng: Rng,
    pub missions: Vec<Mission>,
    pub current: usize,
    /// (mission index, completion time in seconds)
    pub completed: Vec<(usize, f64)>,
    pub path: Vec<Vec2>,
    pub progress: usize,
    pub last_scan: Option<Scan>,
    pub last_cmd: Command,
    pub tick: u64,
    pub dt: f64,
    pub plans: u32,
    pub status: Status,
    pub goal_tolerance: f64,
    pub max_ticks: u64,
    /// How often the safety layer overrode the controller.
    pub guard_trips: u32,
    plan_failures: u32,
    consecutive_trips: u32,
}

impl Simulation {
    pub fn new(seed: u64) -> Self {
        let world = World::warehouse();
        let map = OccupancyGrid::new(world.width, world.height);
        Self {
            world,
            map,
            robot: Robot::new(Pose::new(2.5, 2.5, 0.0)),
            lidar: Lidar::default(),
            planner: Planner::default(),
            controller: PurePursuit::default(),
            rng: Rng::new(seed),
            missions: default_missions(),
            current: 0,
            completed: Vec::new(),
            path: Vec::new(),
            progress: 0,
            last_scan: None,
            last_cmd: Command::default(),
            tick: 0,
            dt: 0.1,
            plans: 0,
            status: Status::Running,
            goal_tolerance: 0.3,
            max_ticks: 20_000,
            guard_trips: 0,
            plan_failures: 0,
            consecutive_trips: 0,
        }
    }

    pub fn time(&self) -> f64 {
        self.tick as f64 * self.dt
    }

    /// Safety layer: forward-simulate the command for a short horizon against the
    /// robot's *own map*. If it would clip an obstacle, stop translating and turn
    /// on the spot toward the path (a disc-shaped robot can always rotate safely).
    pub fn safety_guard(&mut self, cmd: Command) -> Command {
        const HORIZON: f64 = 0.5;
        const MARGIN: f64 = 0.02;
        let r = self.robot.drive.radius + MARGIN;
        let mut pose = self.robot.pose;
        let steps = (HORIZON / self.dt).ceil() as usize;
        for _ in 0..steps {
            pose.theta += cmd.w * self.dt;
            pose.p = pose.p + Vec2::from_angle(pose.theta) * (cmd.v * self.dt);
            if self.map.disc_hits_obstacle(pose.p, r) {
                let mut prog = self.progress;
                let target = self.controller.target(&self.robot.pose, &self.path, &mut prog);
                let err = crate::geometry::wrap_angle((target - self.robot.pose.p).angle() - self.robot.pose.theta);
                self.guard_trips += 1;
                self.consecutive_trips += 1;
                // Already facing the path but still blocked, or stuck for a while:
                // the path itself is the problem, so force a fresh plan from here.
                if err.abs() < 0.15 || self.consecutive_trips > 10 {
                    self.path.clear();
                    self.consecutive_trips = 0;
                }
                return Command { v: 0.0, w: err.signum() * self.controller.max_w * 0.75 };
            }
        }
        self.consecutive_trips = 0;
        cmd
    }

    pub fn step(&mut self) {
        if self.status != Status::Running {
            return;
        }
        // 1. Sense + map.
        let scan = self.lidar.scan(&self.world, &self.robot.pose, &mut self.rng);
        self.map.integrate(&scan);
        self.last_scan = Some(scan);

        // 2. Mission bookkeeping.
        let goal = self.missions[self.current].goal;
        if self.robot.pose.p.dist(goal) < self.goal_tolerance {
            self.completed.push((self.current, self.time()));
            self.current += 1;
            self.path.clear();
            if self.current == self.missions.len() {
                self.status = Status::Done;
                self.last_cmd = Command::default();
                return;
            }
        }
        let goal = self.missions[self.current].goal;

        // 3. (Re)plan when there is no path or new obstacles block it.
        let blocked = !self.path.is_empty()
            && self.planner.path_blocked(&self.map, &self.path, self.progress, self.robot.pose.p);
        if self.path.is_empty() || blocked {
            match self.planner.plan(&self.map, self.robot.pose.p, goal) {
                Some(p) => {
                    self.path = p;
                    self.progress = 0;
                    self.plans += 1;
                    self.plan_failures = 0;
                }
                None => {
                    self.path.clear();
                    self.plan_failures += 1;
                    if self.plan_failures > 100 {
                        self.status = Status::Failed(format!("no path to '{}'", self.missions[self.current].name));
                        return;
                    }
                    // Spin to gather more lidar data, then try again.
                    self.last_cmd = Command { v: 0.0, w: 1.0 };
                    self.robot.step(self.last_cmd, self.dt, &self.world);
                    self.tick += 1;
                    return;
                }
            }
        }

        // 4. Control, safety guard, act.
        let cmd = self.controller.command(&self.robot.pose, &self.path, &mut self.progress);
        self.last_cmd = self.safety_guard(cmd);
        self.robot.step(self.last_cmd, self.dt, &self.world);
        self.tick += 1;
        if self.tick >= self.max_ticks {
            self.status = Status::Failed("timed out".into());
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn completes_all_missions_without_collisions() {
        for seed in 1..=10 {
            let mut sim = Simulation::new(seed);
            while sim.status == Status::Running {
                sim.step();
            }
            assert_eq!(sim.status, Status::Done, "seed {seed}");
            assert_eq!(sim.robot.collisions, 0, "seed {seed}");
            println!("seed {seed}: {:.1}s, {:.1} m, {} plans, {} guard trips", sim.time(), sim.robot.odometer, sim.plans, sim.guard_trips);
            assert_eq!(sim.completed.len(), sim.missions.len());
        }
    }
}
