# Rust cheat sheet

Quick reference for things I keep looking up.

## Cargo

```
cargo new myproject      # new project
cargo build              # build (debug)
cargo run                # build and run
cargo run --release      # optimised, much faster
cargo test               # run tests
cargo test -- --nocapture   # show println! output in tests
cargo check              # just check it compiles (fast)
cargo fmt                # format code
cargo clippy             # lint, suggests better ways to write things
```

## Variables

```rust
let x = 5;               // immutable
let mut y = 5;           // mutable
let z: f64 = 2.5;        // with type
const MAX: f64 = 8.0;    // constant
let (a, b) = (1, 2);     // destructure a tuple
```

## Functions

```rust
fn add(a: i64, b: i64) -> i64 {
    a + b                // last expression is returned
}
```

## Structs

```rust
struct Vec2 { x: f64, y: f64 }

impl Vec2 {
    fn new(x: f64, y: f64) -> Self { Self { x, y } }   // constructor
    fn norm(&self) -> f64 { self.x.hypot(self.y) }     // method
}
```

## Enums and match

```rust
enum CellState { Unknown, Free, Occupied }

match state {
    CellState::Free => "  ",
    CellState::Occupied => "##",
    CellState::Unknown => "..",
}
```

## Option and Result

```rust
let found: Option<i64> = Some(3);   // or None
if let Some(v) = found { println!("{v}"); }
let v = found.unwrap_or(0);

let r: Result<(), std::io::Error> = std::fs::write("a.txt", "hi");
match r {
    Ok(()) => println!("saved"),
    Err(e) => eprintln!("failed: {e}"),
}
```

## Borrowing

```rust
fn read(v: &Vec<i64>) {}       // borrow, read only
fn change(v: &mut Vec<i64>) {} // borrow, can modify
fn take(v: Vec<i64>) {}        // takes ownership

read(&list);
change(&mut list);
take(list);        // list can't be used after this
```

## Collections

```rust
let mut v = Vec::new();
v.push(1);
let first = v[0];
let len = v.len();

use std::collections::HashSet;
let mut seen = HashSet::new();
seen.insert((1, 2));
if seen.contains(&(1, 2)) {}
```

## Iterators and closures

```rust
let doubled: Vec<i64> = v.iter().map(|x| x * 2).collect();
let big = v.iter().filter(|&&x| x > 3).count();
let total: i64 = v.iter().sum();
for (i, x) in v.iter().enumerate() {}
for i in 0..10 {}          // 0 to 9
for i in (0..10).rev() {}  // 9 down to 0
```

## Traits

```rust
#[derive(Clone, Copy, Debug, PartialEq)]
struct P { x: f64 }

impl std::ops::Add for P {
    type Output = P;
    fn add(self, o: P) -> P { P { x: self.x + o.x } }
}
```

## Tests

```rust
#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn it_works() {
        assert_eq!(2 + 2, 4);
        assert!(1 < 2);
    }
}
```

## Printing

```rust
println!("{}", x);          // normal
println!("{x}");            // same, shorter
println!("{:?}", thing);    // debug (needs #[derive(Debug)])
println!("{:.2}", 3.14159); // 2 decimal places -> 3.14
println!("{:>6}", 42);      // right-align in 6 chars
```
