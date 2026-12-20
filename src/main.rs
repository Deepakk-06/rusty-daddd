use warebot::render;
use warebot::sim::{Simulation, Status};
use std::io::Write;
use std::time::Duration;

struct Args {
    headless: bool,
    speed: u32,
    seed: u64,
    save_map: Option<String>,
}

fn parse_args() -> Args {
    let mut a = Args { headless: false, speed: 2, seed: 42, save_map: None };
    let mut it = std::env::args().skip(1);
    while let Some(arg) = it.next() {
        match arg.as_str() {
            "--headless" => a.headless = true,
            "--speed" => a.speed = it.next().and_then(|v| v.parse().ok()).unwrap_or(2).max(1),
            "--seed" => a.seed = it.next().and_then(|v| v.parse().ok()).unwrap_or(42),
            "--save-map" => a.save_map = it.next(),
            "-h" | "--help" => {
                println!(
                    "warebot — autonomous warehouse robot\n\n\
                     USAGE: warebot [--headless] [--speed N] [--seed N] [--save-map FILE.pgm]\n\n\
                     --headless       run without the live view, print a summary\n\
                     --speed N        simulation ticks per rendered frame (default 2)\n\
                     --seed N         lidar noise seed (default 42)\n\
                     --save-map FILE  write the learned occupancy map as a PGM image"
                );
                std::process::exit(0);
            }
            other => eprintln!("ignoring unknown argument: {other}"),
        }
    }
    a
}

fn main() {
    let args = parse_args();
    let mut sim = Simulation::new(args.seed);
    let mut out = std::io::stdout().lock();

    if !args.headless {
        let _ = write!(out, "\x1b[2J\x1b[?25l"); // clear, hide cursor
    }
    while sim.status == Status::Running {
        for _ in 0..args.speed {
            sim.step();
        }
        if !args.headless {
            let _ = write!(out, "{}", render::frame(&sim));
            let _ = out.flush();
            std::thread::sleep(Duration::from_millis(33));
        }
    }
    if !args.headless {
        let _ = writeln!(out, "{}\x1b[?25h", render::frame(&sim)); // final frame, show cursor
    }
    let _ = write!(out, "{}", render::summary(&sim));

    if let Some(path) = args.save_map {
        match std::fs::write(&path, sim.map.to_pgm()) {
            Ok(()) => println!("map saved to {path}"),
            Err(e) => eprintln!("could not save map: {e}"),
        }
    }
    if sim.status != Status::Done {
        std::process::exit(1);
    }
}
