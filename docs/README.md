# Documentation

[Project README](../README.md)

## User guides

- [Installation](installation.md) — requirements, Cargo integration, embedded and Wasm targets.
- [Usage](usage.md) — choose components and compose controllers.
- [PID](pid.md) — two-degree-of-freedom feedback and anti-windup.
- [Controller](controller.md) — held goals, optional feedforward, profiling and slew limits.
- [Standalone components](components.md) — ranges, rate limits, filters and differentiators.
- [Trapezoidal profiler](trapezoidal_profiler.md) — position, velocity and acceleration references.
- [Examples](../examples/README.md) — complete runnable programs.

## Reference

- [API reference on docs.rs](https://docs.rs/pidstack) — complete generated Rust API.
- [API overview](api.md) — common operation signatures and type relationships.
- [Numerical contract](numerical-contract.md) — arithmetic, limits, initialization and retuning.

## Developing pidstack-rs

- [Development guide](development.md) — local tools, tests and target checks.
- [Design](design.md) — implementation choices and cross-language compatibility.
- [Release guide](release.md) — package verification and publication.
