# Numerical contract

[Documentation][guide-index]

The numerical scalar is `f32` or `f64`. Behavior is specified by this
contract and the component guides. Cross-language reference vectors were
originally generated from [pidstack-cpp v0.1.0](https://github.com/teruyamato0731/pidstack-cpp/tree/v0.1.0).
Different arithmetic evaluation orders can yield small rounding differences;
tests use tolerances except for exact invariants such as adopted bounds
and terminal profiles.

## Preconditions and errors

- Every sample, target, initial state and feedforward output is finite.
- Every sampling period is finite and strictly positive, in seconds.
- Required arithmetic intermediates and outputs must be representable.
  This includes sample differences, gains multiplied by errors, slew
  endpoints and profiler phase calculations.
- Ranges are validated and may have open-ended infinite bounds. Inputs
  to public clamp and update operations must still be finite.
- Profiler velocity and acceleration limits are strictly positive; a
  reset velocity must not exceed the configured speed in magnitude.

Construction and configuration changes validate settings and return
`Result<_, ConfigError>`. Invalid settings leave previous state and
configuration unchanged. Update returns the command or reference
directly, not a `Result`. Violating the numerical preconditions can
produce invalid results or panic; output saturation is not an error.
Do not rely on implicit initialization: reset from known initial values.

## State and calculation order

The [PID guide][guide-pid] specifies the position-form two-degree-of-freedom
PID, backward-Euler difference and partial-integration rule. The
[components guide][guide-components] defines the filters, ranges and slew
limiter. The [profiler guide][guide-trapezoidal-profiler] describes the cached
analytic phase plan, terminal state, and replanning.

For each Controller update:

1. Advance the selected reference generator once, or use the held target.
2. Evaluate FF once with the complete reference if enabled.
3. Use the reference position for PID and determine output bounds with
   amplitude priority over optional slew. Limit the integral increment
   against the total PID+FF command for partial integration.
4. Return the clipped total command and adopt it as the next slew origin.

The optional term-returning update uses this same kernel and state transition.
Its unclamped output is the calculated total immediately before final clipping:
`(proportional + derivative) + integral`, followed by feedforward addition
only when enabled. The integral is the actual post-anti-windup value, and
the reported effective bounds are those used for anti-windup and clipping.
The reported total preserves the implementation's floating-point order.
The ordinary scalar update and the term-returning update select their result
type at compile time; no additional state or dynamic dispatch is introduced.

A target change alone does not reset history. Valid retuning preserves
history, except that a zero integral gain clears the integral, and profiler
retuning invalidates the cached plan. Reset seeds histories explicitly.

## Verification and limitations

The tests include standalone and integrated comparisons, reference vectors
from C++ v0.1.0, independent profile checks, compile-time trait constraints,
and representative embedded/Wasm compilation. They do not establish
hardware latency, binary size, real-time guarantees, actuator tracking or
physical safety. The library is a command/reference generator, not a
watchdog or safety layer. Use the actual loop period and provide any
hardware safety mechanisms separately.

[guide-index]: README.md
[guide-pid]: pid.md
[guide-components]: components.md
[guide-trapezoidal-profiler]: trapezoidal_profiler.md
