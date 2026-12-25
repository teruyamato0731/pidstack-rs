<h1 align="center">pidstack-rs</h1>

<p align="center">
  Composable, allocation-free PID control for embedded Rust and robotics.
</p>

<p align="center">
  <a href="https://github.com/teruyamato0731/pidstack-rs/actions/workflows/ci.yml"><img src="https://github.com/teruyamato0731/pidstack-rs/actions/workflows/ci.yml/badge.svg" alt="CI"></a>
  <a href="https://crates.io/crates/pidstack"><img src="https://img.shields.io/crates/v/pidstack.svg" alt="crates.io"></a>
  <a href="https://docs.rs/pidstack"><img src="https://docs.rs/pidstack/badge.svg" alt="docs.rs"></a>
  <a href="https://github.com/teruyamato0731/pidstack-rs/releases"><img src="https://img.shields.io/github/v/release/teruyamato0731/pidstack-rs" alt="Release"></a>
  <a href="LICENSE"><img src="https://img.shields.io/badge/license-MIT-67ac09.svg" alt="MIT"></a>
</p>

This Rust implementation follows the numerical contracts of [pidstack-cpp](https://github.com/teruyamato0731/pidstack-cpp/tree/v0.1.0), with Rust-native APIs.

- `no_std`, no allocation or unsafe code in the crate
- `f32` and `f64`
- Validated configuration and independent, composable control components
- Two-degree-of-freedom PID, analytic trapezoidal motion profiles, and a composable Controller

## Quick start

```sh
cargo add pidstack@0.1.0
```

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

See the [installation guide](docs/installation.md), [usage](docs/usage.md),
[API reference](docs/api.md), and [runnable examples](examples/).

## Development

```sh
cargo fmt --all -- --check
cargo clippy --all-targets --locked -- -D warnings
cargo test --locked --all-targets
cargo test --locked --doc
```

## License

MIT — see [LICENSE](LICENSE).
