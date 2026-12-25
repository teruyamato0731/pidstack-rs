# Examples

[Project README](../README.md) | [Documentation](../docs/README.md)

Run any example with `cargo run --locked --example NAME` from the repository
root. The programs use simulated or illustrative inputs, not live hardware.

| Example | Demonstrates |
| --- | --- |
| [components](components.rs) | Low-pass filter, differentiator, independent rate limiter. |
| [pid](pid.rs) | Bounded PID, partial integration, derivative on measurement. |
| [direct_feedforward](direct_feedforward.rs) | Scalar feedforward and output slew without profiling. |
| [trapezoidal_profile](trapezoidal_profile.rs) | Analytic position/velocity/acceleration reference. |
| [controller](controller.rs) | Owned profiler, typed FF, output bounds and slew. |
| [cascade](cascade.rs) | Position and velocity loops with different update periods. |

For example:

```sh
cargo run --locked --example controller
```

Several examples print CSV samples for plotting or inspecting control
responses. See [Usage](../docs/usage.md) for how to select the components.
