<h1 align="center">pidstack-rs</h1>

<p align="center">
  Composable, allocation-free PID control for embedded Rust and robotics.
</p>

<p align="center">
  <a href="https://github.com/teruyamato0731/pidstack-rs/actions/workflows/ci.yml?query=branch%3Amain"><img src="https://github.com/teruyamato0731/pidstack-rs/actions/workflows/ci.yml/badge.svg?branch=main" alt="CI"></a>
  <a href="https://crates.io/crates/pidstack"><img src="https://img.shields.io/crates/v/pidstack.svg" alt="crates.io"></a>
  <a href="https://docs.rs/pidstack"><img src="https://docs.rs/pidstack/badge.svg" alt="docs.rs"></a>
  <a href="https://github.com/teruyamato0731/pidstack-rs/releases/latest"><img src="https://img.shields.io/github/v/release/teruyamato0731/pidstack-rs" alt="Release"></a>
  <a href="LICENSE"><img src="https://img.shields.io/github/license/teruyamato0731/pidstack-rs" alt="MIT"></a>
  <a href="#requirements"><img src="https://img.shields.io/badge/Rust-1.95-orange?logo=rust&amp;logoColor=white" alt="Rust 1.95"></a>
</p>

<p align="center">
  <a href="docs/README.md">Documentation</a> |
  <a href="https://docs.rs/pidstack">API (docs.rs)</a> |
  <a href="examples/">Examples</a> |
  <a href="https://github.com/teruyamato0731/pidstack-rs/releases">Releases</a>
</p>

Part of the pidstack family, with Rust-native APIs and a documented [numerical contract](docs/numerical-contract.md).

## Features

- `no_std`, no allocation or unsafe code in the crate.
- Two-degree-of-freedom PID with partial-integration anti-windup.
- Analytic trapezoidal profiles, independent filters and rate limits.
- One composable Controller with optional typed feedforward, profiling and output slew.
- Optional P/I/D/FF contributions and effective output bounds for tuning and plotting.
- Validated configuration and explicit state initialization; `f32` and `f64`.

## Requirements

- Rust 1.95 or newer (edition 2024).
- Pure-Rust `libm` dependency; no C toolchain or allocator required.

See [Installation](docs/installation.md) for supported target checks and integration methods.

## Installation

```sh
cargo add pidstack@0.2.0
```

## Quick Start

```rust
use pidstack::{Controller, ControllerConfig, PidConfig};

let config = ControllerConfig {
    pid: PidConfig {
        kp: 2.0_f64,
        ki: 0.5,
        ..Default::default()
    },
    ..Default::default()
};
let mut controller = Controller::new(config).unwrap();
controller.reset(0.0, 0.0, 0.0);
controller.set_target(1.0);
let command = controller.update(0.2, 0.01);
```

## Documentation

- [Installation](docs/installation.md) — Cargo, Git and embedded / Wasm targets.
- [Usage](docs/usage.md) — choose and compose control components.
- [API reference on docs.rs](https://docs.rs/pidstack) — user guides, signatures, types, method contracts and examples.
- [Numerical contract](docs/numerical-contract.md) — arithmetic, limits and state behavior.
- [Examples](examples/README.md) — complete runnable programs.
- [All documentation](docs/README.md) — component and development guides.

## License

This project is licensed under the [MIT License](LICENSE).
