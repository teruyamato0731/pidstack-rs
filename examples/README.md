# Examples

[Project README][crate-root] | [Documentation][guide-index]

Run any example with `cargo run --locked --example NAME` from the repository
root. The programs use simulated or illustrative inputs, not live hardware.

| Example | Demonstrates |
| --- | --- |
| [components][example-components] | Low-pass filter, differentiator, independent rate limiter. |
| [pid][example-pid] | Bounded PID, partial integration, derivative on measurement. |
| [direct_feedforward][example-direct-feedforward] | Scalar feedforward and output slew without profiling. |
| [trapezoidal_profile][example-trapezoidal-profile] | Analytic position/velocity/acceleration reference. |
| [controller][example-controller] | Owned profiler, typed FF, output bounds and slew. |
| [cascade][example-cascade] | Position and velocity loops with different update periods. |

For example:

```sh
cargo run --locked --example controller
```

Several examples print CSV samples for plotting or inspecting control
responses. See [Usage][guide-usage] for how to select the components.

[crate-root]: ../README.md
[guide-index]: ../docs/README.md
[example-components]: components.rs
[example-pid]: pid.rs
[example-direct-feedforward]: direct_feedforward.rs
[example-trapezoidal-profile]: trapezoidal_profile.rs
[example-controller]: controller.rs
[example-cascade]: cascade.rs
[guide-usage]: ../docs/usage.md
