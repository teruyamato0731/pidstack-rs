# API reference

[Documentation](README.md)

All items are re-exported from `pidstack`. Generate complete signatures,
trait bounds and method documentation with `cargo doc --locked --no-deps`.

## Update operations

The primary operations are:

```rust,ignore
// Range<T>
fn clamp(self, value: T) -> T;
fn constrain(self, other: Self) -> Self;

// LowPassFilter<T>, Differentiator<T>
fn update(&mut self, input: T, dt: T) -> T;

// RateLimiter<T>
fn reachable(&self, dt: T) -> Range<T>;
fn update(&mut self, target: T, dt: T) -> T;

// Pid<T>
fn update(&mut self, target: T, measurement: T, dt: T) -> T;
fn update_bounded(&mut self, target: T, measurement: T, dt: T, bounds: Range<T>) -> T;

// TrapezoidalProfiler<T>
fn update(&mut self, goal: T, dt: T) -> ProfileReference<T>;
fn reference(&self) -> ProfileReference<T>;

// Controller<T, P, F, S>
fn set_target(&mut self, target: T);
fn update(&mut self, measurement: T, dt: T) -> T;
```

## Construction and configuration

| Type | Configuration | Detailed guide |
| --- | --- | --- |
| `Range<T>` | lower and upper endpoints | [Range](components.md#range) |
| `LowPassFilter<T>` | time constant | [Filter](components.md#low-pass-filter) |
| `Differentiator<T>` | time constant | [Differentiator](components.md#differentiator) |
| `RateLimiter<T>` | `RateLimiterConfig<T>` | [Rate limiter](components.md#rate-limiter) |
| `Pid<T>` | `PidConfig<T>`, `AntiWindup` | [PID](pid.md) |
| `TrapezoidalProfiler<T>` | `TrapezoidalProfilerConfig<T>` | [Profiler](trapezoidal_profiler.md) |
| `Controller<T, P, F, S>` | `ControllerConfig<T>`, optional components via builder | [Controller](controller.md) |

Configuration changes use `configure` and return a `Result`; stateful
components provide `reset`. Controller also has a typed builder:

```rust,ignore
fn builder(config: ControllerConfig<T>) -> ControllerBuilder<T>;
// ControllerBuilder<T, P, F, S>
fn anti_windup(self, mode: AntiWindup) -> Self;
fn profiler<Q>(self, profiler: Q) -> ControllerBuilder<T, Q, F, S>;
fn feedforward<G>(self, feedforward: G) -> ControllerBuilder<T, P, G, S>;
fn output_slew(self, config: RateLimiterConfig<T>)
    -> Result<ControllerBuilder<T, P, F, RateLimiter<T>>, ConfigError>;
fn build(self) -> Result<Controller<T, P, F, S>, ConfigError>;
```

`build` requires a compatible `ReferenceGenerator<T>`,
`Feedforward<T, P::Reference>` and built-in `OutputSlew<T>`. Reference
types implement `Reference<T>` and are `Copy`. `Real` and `OutputSlew` are
sealed; reference generators and feedforward components are user-extensible.
