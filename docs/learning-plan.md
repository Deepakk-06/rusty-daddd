# Learning Rust day by day

Each day covers one Rust topic. For each one: read the chapter, look at where this project uses it, then do the small exercise. Tick it off when done.

Chapters are from The Rust Book: https://doc.rust-lang.org/book/

---

## Day 1: Setup, Cargo, variables

- [ ] Read: chapters 1 and 3.1 (Getting Started, Variables and Mutability)

Cargo is Rust's build tool. `cargo new` makes a project, `cargo run` builds and runs it, `cargo test` runs tests. `--release` turns on optimisations, so the code runs a lot faster.

Variables can't be changed unless you mark them `mut`:

```rust
let x = 5;        // can't change
let mut y = 5;    // can change
y += 1;
```

**In this project:** `main.rs`. In `main()`, `let mut sim = Simulation::new(args.seed);` is `mut` because the simulation changes every tick.

**Try:** Run `cargo run --release -- --headless`, then `cargo run --release -- --help`. Read `Cargo.toml` and work out what `[profile.release]` does.

---

## Day 2: Types and functions

- [ ] Read: chapters 3.2 and 3.3 (Data Types, Functions)

Rust has `i64`, `usize`, `f64`, `bool`, `char`, tuples like `(i64, i64)`, and more. A function's last expression, without a semicolon, is its return value.

```rust
pub fn wrap_angle(a: f64) -> f64 {
    (a + PI).rem_euclid(TAU) - PI   // no semicolon, so this is returned
}
```

**In this project:** `geometry.rs`, in `wrap_angle` and `cell_center`. `Vec2::cell()` returns a tuple `(i64, i64)`.

**Try:** Write a function `deg_to_rad(d: f64) -> f64` in `geometry.rs` and use it somewhere.

---

## Day 3: Control flow and loops

- [ ] Read: chapter 3.5 (Control Flow)

`if`, `loop`, `while` and `for`. `if` is an expression, so it can return a value.

**In this project:** `lidar.rs`. Each lidar beam uses a `while` loop that steps forward 4 cm at a time until it hits something. `let range = if hit { ... } else { ... };` uses `if` as a value.

**Try:** Change the lidar to 60 beams in `Lidar::default()` and watch how the map builds differently. Then try 240.

---

## Day 4: Ownership and borrowing

- [ ] Read: chapter 4 (Understanding Ownership)

This is the big one in Rust. Every value has one owner. You can lend it out as `&T` (read-only, many at once) or `&mut T` (can change it, only one at a time).

**In this project:**
- `map.integrate(&scan)` borrows the scan read-only. The map doesn't need to own it.
- `fn step(&mut self, ...)` in `robot.rs` needs `&mut self` because it changes the robot's pose.
- `fn frame(sim: &Simulation)` in `render.rs` only reads, so it takes `&`.

**Try:** In `sim.rs`, change `self.map.integrate(&scan);` to `self.map.integrate(scan);` and read the compiler error. Then put it back. Rust's error messages are worth reading carefully.

---

## Day 5: Structs and methods

- [ ] Read: chapter 5 (Structs)

Structs group data. `impl` blocks add methods. `Self::new(...)` is the usual constructor pattern.

**In this project:** `Vec2`, `Pose`, `Robot`, `Lidar`, `OccupancyGrid`. `Robot::new(pose)` is an associated function (no `self`), and `robot.step(...)` is a method.

**Try:** Add a method `fn speed_kmh(&self) -> f64` to `Robot` that returns `self.v * 3.6`, and show it in the status line in `render.rs`.

---

## Day 6: Enums and match

- [ ] Read: chapter 6 (Enums and Pattern Matching)

Enums list the possible states of something, and `match` has to handle every case. `Option<T>` is either `Some(value)` or `None`, which is how Rust avoids null.

**In this project:**
- `mapping.rs`: `enum CellState { Unknown, Free, Occupied }`
- `sim.rs`: `enum Status { Running, Done, Failed(String) }`. `Failed` carries a message.
- `planner.rs`: `plan()` returns `Option<Vec<Vec2>>`, which is `None` if there's no route.
- `sim.rs`: `match self.planner.plan(...) { Some(p) => ..., None => ... }`

**Try:** Add a new variant `Status::Paused` and see where the compiler makes you handle it.

---

## Day 7: Collections

- [ ] Read: chapter 8 (Common Collections)

`Vec<T>` is a growable list, and `HashMap`/`HashSet` are for fast lookups. There's also `BinaryHeap` (a priority queue) in `std::collections`.

**In this project:**
- `Vec<Mission>` for the list of jobs
- `HashSet<(i64, i64)>` in `render.rs` to check quickly which cells are on the path
- `BinaryHeap` in `planner.rs`, which A* uses to always expand the cheapest cell next

**Try:** Add a seventh mission to `default_missions()` in `sim.rs`. Pick a spot in an aisle, for example `Vec2::new(30.5, 2.5)`.

---

## Day 8: Traits and derive

- [ ] Read: chapter 10.2 (Traits)

Traits are shared behaviour. `#[derive(...)]` writes common ones for you. Implementing `Add`, `Sub` and `Mul` lets you use `+`, `-` and `*` on your own types.

**In this project:** `geometry.rs`. `Vec2` derives `Clone, Copy, Debug, PartialEq, Default` and implements `Add`, `Sub` and `Mul<f64>`, so you can write `pose.p + dir * r`. In `planner.rs`, `Node` implements `Ord` so the `BinaryHeap` knows how to sort it.

**Try:** Implement `std::ops::Neg` for `Vec2` so `-v` works.

---

## Day 9: Iterators and closures

- [ ] Read: chapter 13 (Iterators and Closures)

Closures are small inline functions: `|x| x * 2`. Iterators chain steps like `.map()`, `.filter()` and `.collect()`.

**In this project:**
- `lidar.rs`: `(0..self.beams).map(|i| { ... }).collect()` builds all the beams.
- `planner.rs`: `idx`, `pos` and `heur` are closures inside `plan()`.
- `render.rs`: `.filter(|b| b.hit).map(...).collect()` keeps only the beams that hit something.

**Try:** Count how many beams hit something in a scan using `.filter().count()`, and print it in the status line.

---

## Day 10: Modules and project structure

- [ ] Read: chapter 7 (Packages, Crates, and Modules)

`lib.rs` declares the modules with `pub mod ...`. `main.rs` is a separate binary that uses the library through `use warebot::...`. Anything not marked `pub` is private to its module.

**Try:** Move `default_missions()` into its own file `src/missions.rs` and fix the imports until it builds.

---

## Day 11: Tests

- [ ] Read: chapter 11 (Writing Automated Tests)

Tests live in a `#[cfg(test)] mod tests` block at the bottom of a file. Mark each test with `#[test]` and check things with `assert!` and `assert_eq!`.

**In this project:** Every file has tests. The biggest is in `sim.rs`: it runs the full mission with 10 different noise seeds and checks for zero collisions.

**Try:** Add a test in `mapping.rs` that checks `bresenham((0, 0), (0, 4))` gives 5 cells in a straight vertical line.

---

## Day 12: Reading arguments and files

- [ ] Read: chapters 9 (Error Handling) and 12 (an I/O project)

`Result<T, E>` is either `Ok(value)` or `Err(error)`, and you handle it with `match` or `?`.

**In this project:** `main.rs` reads arguments with `std::env::args()` and saves the map with `std::fs::write`, matching on `Ok`/`Err`.

**Try:** Add a `--max-time` argument that stops the simulation after that many seconds.

---

## After the basics

Ideas to keep building:
- Make the warehouse layout load from a text file instead of being hard-coded in `world.rs`
- Add a moving obstacle, like a person walking down an aisle
- Add a second robot
- Make the robot not know its exact position (look up "particle filter localisation")
