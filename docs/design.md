# Design

## Scope

The [numerical contract](numerical-contract.md) and component guides specify behavior. Cross-language reference tests were originally generated from pidstack-cpp v0.1.0; they verify numerical compatibility, not language-specific API design. Rust and C++ may differ in floating-point evaluation order; test using explicit absolute/relative tolerances except exact invariants such as saturation and terminal states.

1. Basic components: validated ranges, slew limiter, low-pass filter and filtered differentiator.
2. Position-form two-degree-of-freedom PID, backward-Euler derivative and integral, partial integration and retuning semantics.
3. Analytic trapezoidal profile, including reversal and multi-phase steps.
4. A single Controller API composing optional profiling, feedforward and output slew, with `update(measurement, dt)` as the per-cycle entry point.
5. Cross-language reference vectors, independent numerical tests and embedded target checks. Package release is separate from development.

## Rust-native API

Use configuration value types where settings have multiple fields, `Result` for configuration/retuning, and direct methods for real-time update under a documented finite-input and representability contract. No error is raised merely for valid output saturation. No implicit first-update reseeding; explicit reset seeds history. All sampling periods are in seconds.

The public numerical scalar trait is sealed to `f32` and `f64`. No general-purpose numeric trait dependency is needed. Rust 1.95 `no_std` does not expose float `mul_add` or `sqrt`; `libm` is a pure-Rust math library providing portable FMA and square root without a standard library or allocation. The filtered-difference kernel uses FMA to match the C++ reference's `std::fma` (one rounding instead of separate multiply/add); the formula does not fundamentally require FMA. On targets without hardware FMA its software cost may be significant; measure code size and execution time before choosing a different arithmetic path. No unsafe code is introduced in pidstack itself. New dependencies need justification.

The [Controller](controller.md) owns concrete optional components, using trait bounds and type inference instead of heap allocation or trait objects. The builder changes component types while preserving the same control-loop API. Feedforward receives the typed reference directly, through a mutable closure or trait implementation. Stateful feedforward can implement a reset hook. Python/Wasm bindings are separate from the embedded core.

## Numeric conditions

Finite samples and states, valid settings, finite positive `dt`, and representable required arithmetic are caller preconditions. Valid retuning preserves state, unless a specific algorithm explicitly documents otherwise. A range is a validated closed interval; amplitude-priority constraint is not set intersection.

The low-pass filter computes the smaller interpolation coefficient directly, and the filtered difference scales its denominator rather than forming an overflowing `tau+dt`. The documented numerical contract and independently calculated tests cover these edge cases. This library does not guarantee physical safety or handle rejected actuator commands.
