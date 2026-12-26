# Usage

[Documentation][guide-index]

| Component | Choose it when |
| --- | --- |
| [Pid][guide-pid] | You already have a reference at each update. |
| [Controller][guide-controller] | You need a held goal, optional output slew, profiling or feedforward. |
| [Range and RateLimiter][guide-components] | You need an independent amplitude or rate bound. |
| [LowPassFilter and Differentiator][guide-components] | You need to smooth or differentiate a measurement. |
| [TrapezoidalProfiler][guide-trapezoidal-profiler] | You need an independent position/velocity/acceleration reference. |

## Start with feedback

```rust
use pidstack::{AntiWindup, Pid, PidConfig, Range};

let mut pid = Pid::with_anti_windup(
    PidConfig { kp: 2.0_f64, ki: 0.5, ..Default::default() },
    AntiWindup::PartialIntegration,
).unwrap();

pid.reset(0.0, 0.0);
let u = pid.update_bounded(1.0, 0.2, 0.01, Range::new(-1.0, 1.0).unwrap());
```

## Add feedforward and output slew

```rust
use pidstack::{AntiWindup, Controller, ControllerConfig, PidConfig, Range, RateLimiterConfig};

let mut controller = Controller::builder(ControllerConfig {
    pid: PidConfig { kp: 2.0_f32, ki: 0.5, ..Default::default() },
    output_bounds: Range::new(-1.0, 1.0).unwrap(),
})
.anti_windup(AntiWindup::PartialIntegration)
.feedforward(|target: f32, _dt| 0.1 * target)
.output_slew(RateLimiterConfig::symmetric(2.0)).unwrap()
.build().unwrap();

controller.reset(0.0, 0.0, 0.0);
controller.set_target(1.0);
let u = controller.update(0.2, 0.01);
```

With an owned profiler the same loop remains, but the FF argument becomes
the full typed reference instead of the scalar target. See the
[Controller guide][guide-controller-compose-optional-components].

## Combine control loops

Use separate controllers when two loops have different measurements or
update rates, such as a position–velocity cascade. The outer position
loop provides a velocity target; the inner loop receives the measured
velocity. Use each loop's actual period. See the
[cascade example][example-cascade].

See the [numerical contract][guide-numerical-contract] for input validity and
state behavior, and [examples][guide-examples] for complete applications.

[guide-index]: README.md
[guide-pid]: pid.md
[guide-controller]: controller.md
[guide-components]: components.md
[guide-trapezoidal-profiler]: trapezoidal_profiler.md
[guide-controller-compose-optional-components]: controller.md#compose-optional-components
[example-cascade]: ../examples/cascade.rs
[guide-numerical-contract]: numerical-contract.md
[guide-examples]: ../examples/
