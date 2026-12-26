# Standalone components

[Documentation][guide-index]

Use standalone components when you supply your own control-loop structure.
Each is independent of the Controller.

## Range

```rust
use pidstack::Range;

let amplitude = Range::new(-2.0_f64, 2.0).unwrap();
let reachable = Range::new(3.0, 4.0).unwrap();
assert_eq!(amplitude.clamp(3.0), 2.0);
assert_eq!(amplitude.constrain(reachable), Range::new(2.0, 2.0).unwrap());
```

A range is an inclusive interval. A lower bound of negative infinity or
an upper bound of positive infinity is permitted; NaN, reversed bounds
and intervals consisting only of infinity are rejected. `unbounded()`
permits every finite input. `constrain(other)` clamps both endpoints of
`other` to this interval, including unbounded endpoints. It is not
intersection: when disjoint, the nearest endpoint of this interval wins.

## Low-pass filter

```rust
use pidstack::LowPassFilter;

let mut filter = LowPassFilter::new(0.1_f32).unwrap(); // tau in seconds
filter.reset(0.0);
let smoothed = filter.update(1.0, 0.01);
```

For time constant `τ` and step `h`, backward Euler gives

```text
yₖ = (τ / (τ + h)) yₖ₋₁ + (h / (τ + h)) xₖ
```

The implementation computes the smaller coefficient directly; it avoids
an overflowing sum of the time constant and step. A zero time constant
returns the input unchanged. `configure(tau)` validates and preserves
the previous filtered value; `value()` reads it.

## Differentiator

```rust
use pidstack::Differentiator;

let mut derivative = Differentiator::new(0.05_f64).unwrap();
derivative.reset(0.0, 0.0); // previous input, previous derivative
let slope = derivative.update(0.1, 0.01);
```

The first-order filtered backward difference is

```text
dₖ = (τ · dₖ₋₁ + xₖ − xₖ₋₁) / (τ + h)
```

Zero time constant selects the unfiltered backward difference. Both
filter time constants must be finite and nonnegative. Retuning preserves
sample and derivative history. The differentiator scales the denominator
to avoid overflow and uses a fused multiply-add.

## Rate limiter

```rust
use pidstack::{RateLimiter, RateLimiterConfig};

let mut limiter = RateLimiter::new(RateLimiterConfig {
    rise_rate: 2.0_f32,
    fall_rate: 1.0,
}).unwrap();
limiter.reset(0.0);
assert_eq!(limiter.update(10.0, 0.5), 1.0);
assert_eq!(limiter.update(-10.0, 0.5), 0.5);
```

Rates are units/s, independently finite and nonnegative. Zero forbids
change in that direction; `symmetric(rate)` gives equal limits. With
previous output `uₖ₋₁`, the reachable interval is

```text
[uₖ₋₁ − fall_rate · h, uₖ₋₁ + rise_rate · h]
```

`reachable(dt)` does not change the state. `update(target, dt)` clamps
the target and records the returned value. `reset(value)` seeds the
history; valid reconfiguration changes limits, not the adopted value.

See [the numerical contract][guide-numerical-contract] and
[the runnable components example][example-components].

[guide-index]: README.md
[guide-numerical-contract]: numerical-contract.md
[example-components]: ../examples/components.rs
