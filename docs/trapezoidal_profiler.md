# Trapezoidal profiler

The standalone profiler generates an analytic one-dimensional motion reference
under symmetric velocity and acceleration limits. It does not perform control
or assume that the plant can follow the resulting motion.

```rust
use pidstack::{TrapezoidalProfiler, TrapezoidalProfilerConfig};

let mut profiler = TrapezoidalProfiler::new(TrapezoidalProfilerConfig {
    max_velocity: 1.0_f64,
    max_acceleration: 2.0,
}).unwrap();
profiler.reset(0.0, 0.0);
let reference = profiler.update(3.0, 0.01);
// reference.position, reference.velocity, reference.acceleration
```

Both limits must be finite and strictly positive. They default to 1; the
initial reference is zero. Velocity is in position units/s and acceleration
in position units/s². `reset(position, velocity)` requires finite values and an
initial speed within the limit. It discards the active plan and returns zero
acceleration until the next update.

## Numerical behavior

- The terminal velocity is zero. A sufficiently long move reaches the
  configured speed (trapezoid), whereas a shorter move has a lower peak
  (triangle).
- The planner chooses the direction relative to the point where braking
  would end. If a moving reference cannot stop before the new goal, it can
  pass the goal and reverse instead of discontinuously clipping velocity.
- For a constant goal, the profiler caches the analytic phase times and
  samples constant-acceleration kinematics. A step can cross several phases,
  and a step reaching the end returns exactly `{goal, 0, 0}`.
  Compensated time addition reduces the error of long, small-step profiles.
- Acceleration is the instantaneous right-continuous sample, not an average
  over the step. This is not a jerk-limited profile.
- A goal change or successful `configure(config)` replans from the current
  position and velocity. Retuning to a maximum speed below the current speed,
  or invalid limits, returns `ConfigError::InvalidProfile` without changing
  the active plan or configuration.
- `reference()` reads the latest sample without advancing it.

As with the other components, the caller provides finite inputs, finite
positive sampling periods in seconds, and representable intermediate
arithmetic. Very small steps may repeat a representable sample; normal
floating-point rounding applies. See the
[C++ v0.1.0 profiler](https://github.com/teruyamato0731/pidstack-cpp/blob/v0.1.0/docs/trapezoidal_profiler.md)
for the shared behavioral contract.

The profiler can be used alone or with a PID; the [Controller][guide-controller] can own optional profiling and feedforward
and advances the profiler automatically.
The [runnable example][example-trapezoidal-profile] prints a profile
as CSV.

[guide-controller]: controller.md
[example-trapezoidal-profile]: ../examples/trapezoidal_profile.rs
