# warebot

I'm learning Rust, and this is the project I'm using to practise it. It's a small warehouse robot simulation: a robot with a lidar sensor maps a warehouse, plans a route with A*, and drives to a list of stops without hitting anything.

I'm going through the Rust basics day by day and connecting each topic to a part of this code. My notes are in [`docs/`](docs/).

## Running it

You need Rust installed (https://rustup.rs).

```
cargo run --release
```

Make the terminal window wide (around 125 columns) so the map fits.

Other options:

```
cargo run --release -- --speed 6       # faster
cargo run --release -- --headless      # no animation, just results
cargo test                             # run the tests
```

## Files

- `src/geometry.rs` - vectors and angles
- `src/world.rs` - the warehouse layout
- `src/lidar.rs` - fake lidar sensor
- `src/mapping.rs` - builds the map from lidar scans
- `src/planner.rs` - A* path planning
- `src/controller.rs` - steering (pure pursuit)
- `src/robot.rs` - how the robot moves
- `src/sim.rs` - runs everything each tick
- `src/render.rs` - draws it in the terminal
- `src/main.rs` - command-line arguments

## Learning resources I'm using

- The Rust Book: https://doc.rust-lang.org/book/
- Rust by Example: https://doc.rust-lang.org/rust-by-example/
- Rustlings exercises: https://github.com/rust-lang/rustlings
- Standard library docs: https://doc.rust-lang.org/std/
