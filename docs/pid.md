# PID

`Pid<T>` is a position-form, two-degree-of-freedom PID for `f32` or `f64`. It does not allocate. Construction and settings updates validate the configuration; the real-time update assumes finite samples, a finite positive time step in seconds, and representable arithmetic.

```rust
use pidstack::{AntiWindup, Pid, PidConfig, Range};

let mut pid = Pid::with_anti_windup(
    PidConfig {
        kp: 2.0_f32,
        ki: 0.5,
        kd: 0.1,
        gamma: 0.0,
        tau_d: 0.05,
        ..Default::default()
    },
    AntiWindup::PartialIntegration,
).unwrap();

pid.reset(0.0, 0.0);
let bounds = Range::new(-1.0, 1.0).unwrap();
let command = pid.update_bounded(1.0, 0.2, 0.01, bounds);
```

For unbounded PID use `Pid::new(config)` and `update(target, measurement, dt)`. The default anti-windup mode is `None`. Specify `PartialIntegration` when bounded output should limit the integral's growth. The mode is selected once at construction using an enum, not a separate controller type.

## Inspect the individual terms

Use `update_with_terms(target, measurement, dt)` or
`update_bounded_with_terms(target, measurement, dt, bounds)` in place of the
corresponding scalar update to obtain a `ControlTerms<T>` value. For example:

```rust
use pidstack::{Pid, PidConfig, Range};

let mut pid = Pid::new(PidConfig {
    kp: 2.0_f64, ki: 1.0, ..Default::default()
}).unwrap();
pid.reset(0.0, 0.0);
let step = pid.update_bounded_with_terms(
    2.0, 0.0, 0.5, Range::new(-1.0, 1.0).unwrap()
);
assert_eq!(step.proportional, 4.0);
assert_eq!(step.integral, 1.0);
assert_eq!(step.derivative, 0.0);
assert_eq!(step.unclamped_output, 5.0);
assert_eq!(step.output, 1.0);
assert_eq!(step.feedforward, None);
```

The contributions are in output units. The integral is the actual adopted
integral after partial integration (if enabled), not an unconstrained
hypothetical integral. Choose either update method for each time step;
calling both advances state twice.

## Numerical behavior

For reference `r`, measurement `y`, and sampling period `h`:

```text
Pₖ = Kₚ(βrₖ − yₖ)
dₖ = (τ_d · dₖ₋₁ + γ(rₖ − rₖ₋₁) − (yₖ − yₖ₋₁)) / (τ_d + h)
ΔIₖ = Kᵢ(rₖ − yₖ)h
uₖ = Pₖ + Iₖ + K_d · dₖ
```

The derivative uses a numerically scaled backward-Euler implementation shared with the differentiator. The integral contribution is stored in output units. At `tau_d = 0`, the derivative becomes the unfiltered backward difference. Setting `gamma = 0` gives derivative on measurement. Setting `beta = 0` similarly removes the reference from the proportional term.

For partial integration, the increment is limited to the remaining output headroom in its direction; increments driving an already saturated command farther beyond the bound are zero. The final output is clamped in either mode. An increment driving the command back towards its admissible range is allowed. This follows the C++ reference contract and is not a physical safety guarantee.

## State and retuning

- `reset(target, measurement)` clears integral and derivative history and seeds both previous samples.
- `configure(config)` validates before changing settings; invalid settings leave configuration and state unchanged. A zero integral gain clears the accumulated integral, and derivative history remains current even while the derivative gain is zero.
- `config()` returns the current settings; `anti_windup()` returns the selected mode.
- User-defined feedforward and profiler composition are available in the [Controller][guide-controller]. No scalar feedforward argument is exposed on `Pid::update`.

See the [runnable PID example][example-pid] and [C++ numerical contract](https://github.com/teruyamato0731/pidstack-cpp/blob/v0.1.0/docs/numerical-contract.md).

[guide-controller]: controller.md
[example-pid]: ../examples/pid.rs
