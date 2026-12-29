# Controller

`Controller` combines the position-form PID, optional feedforward, optional
reference generation, and optional output slew limits. There is one controller
type; the builder infers concrete generic component types, and disabled
components are zero-sized. There is no allocation or dynamic dispatch.

## Direct PID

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

controller.reset(0.0, 0.0, 0.0); // target, measurement, previous output
controller.set_target(1.0);
let command = controller.update(0.2, 0.01);
```

The caller sets a goal as needed; each control cycle calls only
`update(measurement, dt)`. The time step is in seconds and the returned value
is the total adopted command.

## Inspect a control update

For tuning or plotting, use `update_with_terms(measurement, dt)` instead of
`update`. The returned `ControlTerms<T>` contains the actual proportional,
integral, derivative, optional raw feedforward, unclamped total, effective
bounds and adopted output:

```rust
use pidstack::{Controller, ControllerConfig, PidConfig, Range};

let config = ControllerConfig {
    pid: PidConfig {
        kp: 1.0_f64,
        ..Default::default()
    },
    output_bounds: Range::new(-1.0, 1.0).unwrap(),
};

let mut controller = Controller::builder(config)
    .feedforward(|_reference: f64, _dt| 0.5)
    .build()
    .unwrap();
controller.reset(0.0, 0.0, 0.0);
controller.set_target(1.0);
let step = controller.update_with_terms(0.0, 0.1);
assert_eq!(step.proportional, 1.0);
assert_eq!(step.feedforward, Some(0.5));
assert_eq!(step.unclamped_output, 1.5);
assert_eq!(step.output, 1.0);
```

The effective bounds include the amplitude-priority slew constraint. The
unclamped total is calculated **after** the actual anti-windup update but
before final clipping. No additional controller state is stored; the
ordinary update still returns only the command. Both methods advance the
profiler, feedforward, PID and slew state exactly once, so call only one per
control interval.

## Compose optional components

```rust
use pidstack::{
    AntiWindup, Controller, ControllerConfig, PidConfig, ProfileReference, Range,
    RateLimiterConfig, TrapezoidalProfiler, TrapezoidalProfilerConfig,
};

let config = ControllerConfig {
    pid: PidConfig {
        kp: 2.0_f64,
        ..Default::default()
    },
    output_bounds: Range::new(-3.0, 3.0).unwrap(),
};

let mut controller = Controller::builder(config)
    .anti_windup(AntiWindup::PartialIntegration)
    .profiler(
        TrapezoidalProfiler::new(TrapezoidalProfilerConfig {
            max_velocity: 1.0,
            max_acceleration: 2.0,
        })
        .unwrap(),
    )
    .feedforward(|r: ProfileReference<f64>, _dt| 0.5 * r.velocity + 0.1 * r.acceleration)
    .output_slew(RateLimiterConfig::symmetric(10.0))
    .unwrap()
    .build()
    .unwrap();

controller.reset(0.0, 0.0, 0.0);
controller.set_target(3.0);
let command = controller.update(0.1, 0.01);
```

`new` constructs a direct controller with no feedforward, no slew limit
and no anti-windup. Use `builder` when selecting optional components or
partial integration. Build validates PID settings; adding the slew limit
validates its config immediately. The `Range` and profiler are already
validated when constructed.

The body of the loop does not change. The Controller advances its profiler
once, passes the full reference to feedforward, and uses its position as
PID target. Do not advance the owned profiler manually. See
[the runnable example][example-controller].

## Feedforward and reference types

The direct reference is the scalar `T`. The trapezoidal reference is
`ProfileReference<T>`, containing position, velocity and acceleration.
Feedforward takes the actual reference type as its first argument and
`dt` as its second. Closures implementing `FnMut(reference, dt) -> T`
can be used directly; a stateful component can implement the trait:

```rust
use pidstack::{Feedforward, ProfileReference};

struct VelocityFeedforward {
    kv: f64,
}

impl Feedforward<f64, ProfileReference<f64>> for VelocityFeedforward {
    fn update(&mut self, r: ProfileReference<f64>, _dt: f64) -> f64 {
        self.kv * r.velocity
    }
}
```

The optional `reset(&mut self, reference)` hook receives the seeded
reference when the Controller resets. Closures use the default no-op reset;
implement the trait for a component requiring custom reset behavior.
No separate `set_reference` call is needed. A feedforward expecting a scalar
cannot accidentally be combined with a profiler returning a structured
reference.

The following example is deliberately rejected by the compiler. The negative
rustdoc test checks that an incompatible reference cannot be combined with FF.

```rust,compile_fail
use pidstack::{Controller, ControllerConfig, TrapezoidalProfiler, TrapezoidalProfilerConfig};
let _controller = Controller::builder(ControllerConfig::<f64>::default())
    .profiler(TrapezoidalProfiler::new(TrapezoidalProfilerConfig::default()).unwrap())
    .feedforward(|target: f64, _dt| target)
    .build(); // scalar FF does not accept ProfileReference<f64>
```

Custom `Copy` reference types can implement `Reference<T>` and custom reference
generators can implement `ReferenceGenerator<T>`. The Controller uses
`position()` for PID and passes the original reference value to feedforward.
Use `profiler()` / `profiler_mut()` and `feedforward()` /
`feedforward_mut()` to inspect or retune owned components.

## Output limits and state

Amplitude bounds have priority over the reachable interval from the slew
limiter, including after tightening the amplitude bounds. Anti-windup limits
the integral increment using the total PID + feedforward command and the
effective bounds, not bounds shifted by feedforward. The limiter records
the **actual adopted output**, including when amplitude priority overrides
the reachable interval. There is no second clamp.

`reset(target, measurement, previous_output)` initializes PID history and
optional components. With a profiler, the reference starts at the measured
position with zero velocity; use `reset_with_reference_velocity` when a
nonzero reference velocity is known and admissible. The direct reference
ignores the initial reference velocity. The constructor does not implicitly
seed measurement or target history on the first update.

`configure(config)` retains history subject to PID's documented zero-integral
gain behavior. Invalid PID settings leave both PID and output bounds unchanged.
The anti-windup mode is fixed at construction; change slew configuration with
`configure_output_slew` on a slew-enabled Controller, or configure the
owned profiler separately. This is a command generator; actuator rejection
and actual motion safety are outside its scope.

Provide finite samples and target, positive finite `dt`, admissible reset
velocity and representable intermediate arithmetic. Feedforward must also
produce a finite, representable command.

[example-controller]: ../examples/controller.rs
