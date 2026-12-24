# Design

## Scope and sequence

The released [C++ numerical contract](https://github.com/teruyamato0731/pidstack-cpp/blob/v0.1.0/docs/numerical-contract.md) is the behavioral reference, not a requirement to reproduce C++ syntax. Rust and C++ may differ in floating-point evaluation order; test using explicit absolute/relative tolerances except exact invariants such as saturation and terminal states.

1. Basic components: validated ranges, slew limiter, low-pass filter and filtered differentiator.
2. Position-form two-degree-of-freedom PID, backward-Euler derivative and integral, partial integration and retuning semantics.
3. Analytic trapezoidal profile, including reversal and multi-phase steps.
4. A single Controller API composing optional profiling, feedforward and output slew, with `update(measurement, dt)` as the per-cycle entry point.
5. Cross-language reference vectors, independent numerical tests and embedded target checks, documentation and package release.

## Rust-native API

Use configuration value types where settings have multiple fields, `Result` for configuration/retuning, and direct methods for real-time update under a documented finite-input and representability contract. No error is raised merely for valid output saturation. No implicit first-update reseeding; explicit reset seeds history. All sampling periods are in seconds.

The public numerical scalar trait is sealed to `f32` and `f64`. No general-purpose numeric trait dependency is needed. Rust 1.95 `no_std` does not expose float `mul_add` or `sqrt`; `libm` is a pure-Rust math library providing portable FMA (and later square root) without a standard library or allocation. The filtered-difference kernel uses FMA to match the C++ reference's `std::fma` (one rounding instead of separate multiply/add); the formula does not fundamentally require FMA. On targets without hardware FMA its software cost may be significant; measure code size and execution time before choosing a different arithmetic path. No unsafe code is introduced in pidstack itself. New dependencies need justification.

The controller will own concrete optional components and use trait bounds and type inference, not require heap allocation or trait objects. A builder is useful for changing component types while keeping the same final controller operation. Feedforward should receive a typed reference from the owned profiler and be callable through a mutable trait or closure; exact extension API and reset signatures are to be reviewed in its implementation PR. Python/Wasm bindings will be separate from the embedded core.

## Numeric conditions

Finite samples and states, valid settings, finite positive `dt`, and representable required arithmetic are caller preconditions. Valid retuning preserves state, unless a specific algorithm explicitly documents otherwise. A range is a validated closed interval; amplitude-priority constraint is not set intersection.

The low-pass filter computes the smaller interpolation coefficient directly, and the filtered difference scales its denominator rather than forming an overflowing `tau+dt`. The C++ contract and independently calculated tests are the reference for these edge cases. This library does not guarantee physical safety or handle rejected actuator commands.
