<h1 align="center">pidstack-rs</h1>

<p align="center">
  Composable, allocation-free PID control for embedded Rust and robotics.
</p>

<p align="center">
  <a href="https://github.com/teruyamato0731/pidstack-rs/actions/workflows/ci.yml"><img src="https://github.com/teruyamato0731/pidstack-rs/actions/workflows/ci.yml/badge.svg" alt="CI"></a>
  <a href="LICENSE"><img src="https://img.shields.io/badge/license-MIT-67ac09.svg" alt="MIT"></a>
</p>

This Rust implementation follows the numerical contracts of [pidstack-cpp](https://github.com/teruyamato0731/pidstack-cpp/tree/v0.1.0), with Rust-native APIs. It is under initial development and not yet published to crates.io.

- `no_std`, no allocation or unsafe code in the crate
- `f32` and `f64`
- Validated configuration and independent, composable control components
- Two-degree-of-freedom PID, analytic trapezoidal motion profiles, and a composable Controller

## Quick start

```rust
use pidstack::{Controller, ControllerConfig, PidConfig};

let mut controller = Controller::new(ControllerConfig {
    pid: PidConfig {
        kp: 2.0_f64,
        ki: 0.5,
        ..Default::default()
    },
    ..Default::default()
}).unwrap();
controller.reset(0.0, 0.0, 0.0);
controller.set_target(1.0);
let command = controller.update(0.2, 0.01);
```

See the [documentation](docs/) and [examples](examples/).

## Development

```sh
cargo fmt --all -- --check
cargo clippy --all-targets --locked -- -D warnings
cargo test --locked
cargo run --example pid --locked
```

## License

MIT — see [LICENSE](LICENSE).
