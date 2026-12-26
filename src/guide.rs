//! User guides for choosing and composing PID control components.
//!
//! These pages are documentation only, not additional runtime API. The same
//! Markdown files are read on GitHub and here. Start with [Install the crate](self::installation),
//! then choose [Choose components](self::usage) or the component guide you need.
//!
//! | Guide | Subject |
//! | --- | --- |
//! | [Install the crate](self::installation) | Cargo, embedded, WebAssembly |
//! | [Choose components](self::usage) | Choosing components and control-loop composition |
//! | [PID feedback](self::pid) | Two-degree-of-freedom PID, anti-windup, retuning |
//! | [Controller composition](self::controller) | Held goals, typed feedforward, profiling and slew |
//! | [Standalone components](self::components) | Ranges, filters, differentiation and rate limiting |
//! | [Trapezoidal profiler](self::trapezoidal_profiler) | Analytic motion references |
//! | [Numerical contract](self::numerical_contract) | Input preconditions and calculation order |
//! | [Runnable examples](self::examples) | Runnable applications |
//!
//! The crate-level structs and traits are the complete API reference.

#[doc = r#"API: [`crate`]

[guide-index]: crate::guide
[repository-development]: https://github.com/teruyamato0731/pidstack-rs/blob/main/docs/development.md

"#]
#[doc = include_str!("../docs/installation.md")]
pub mod installation {}

#[doc = r#"API: [`crate::Pid`] · [`crate::Controller`]

[guide-index]: crate::guide
[guide-pid]: crate::guide::pid
[guide-controller]: crate::guide::controller
[guide-components]: crate::guide::components
[guide-trapezoidal-profiler]: crate::guide::trapezoidal_profiler
[guide-controller-compose-optional-components]: crate::guide::controller#compose-optional-components
[example-cascade]: https://github.com/teruyamato0731/pidstack-rs/blob/main/examples/cascade.rs
[guide-numerical-contract]: crate::guide::numerical_contract
[guide-examples]: crate::guide::examples

"#]
#[doc = include_str!("../docs/usage.md")]
pub mod usage {}

#[doc = r#"API: [`crate::Pid`] · [`crate::PidConfig`] · [`crate::AntiWindup`]

[guide-controller]: crate::guide::controller
[example-pid]: https://github.com/teruyamato0731/pidstack-rs/blob/main/examples/pid.rs

"#]
#[doc = include_str!("../docs/pid.md")]
pub mod pid {}

#[doc = r#"API: [`crate::Controller`] · [`crate::ControllerBuilder`] · [`crate::Feedforward`] · [`crate::ReferenceGenerator`]

[example-controller]: https://github.com/teruyamato0731/pidstack-rs/blob/main/examples/controller.rs

"#]
#[doc = include_str!("../docs/controller.md")]
pub mod controller {}

#[doc = r#"API: [`crate::Range`] · [`crate::LowPassFilter`] · [`crate::Differentiator`] · [`crate::RateLimiter`]

[guide-index]: crate::guide
[guide-numerical-contract]: crate::guide::numerical_contract
[example-components]: https://github.com/teruyamato0731/pidstack-rs/blob/main/examples/components.rs

"#]
#[doc = include_str!("../docs/components.md")]
pub mod components {}

#[doc = r#"API: [`crate::TrapezoidalProfiler`] · [`crate::TrapezoidalProfilerConfig`] · [`crate::ProfileReference`]

[guide-controller]: crate::guide::controller
[example-trapezoidal-profile]: https://github.com/teruyamato0731/pidstack-rs/blob/main/examples/trapezoidal_profile.rs

"#]
#[doc = include_str!("../docs/trapezoidal_profiler.md")]
pub mod trapezoidal_profiler {}

#[doc = r#"API: [`crate::ConfigError`] · [`crate::Real`]

[guide-index]: crate::guide
[guide-pid]: crate::guide::pid
[guide-components]: crate::guide::components
[guide-trapezoidal-profiler]: crate::guide::trapezoidal_profiler

"#]
#[doc = include_str!("../docs/numerical-contract.md")]
pub mod numerical_contract {}

#[doc = r#"API: [`crate::guide::usage`]

[crate-root]: crate
[guide-index]: crate::guide
[example-components]: https://github.com/teruyamato0731/pidstack-rs/blob/main/examples/components.rs
[example-pid]: https://github.com/teruyamato0731/pidstack-rs/blob/main/examples/pid.rs
[example-direct-feedforward]: https://github.com/teruyamato0731/pidstack-rs/blob/main/examples/direct_feedforward.rs
[example-trapezoidal-profile]: https://github.com/teruyamato0731/pidstack-rs/blob/main/examples/trapezoidal_profile.rs
[example-controller]: https://github.com/teruyamato0731/pidstack-rs/blob/main/examples/controller.rs
[example-cascade]: https://github.com/teruyamato0731/pidstack-rs/blob/main/examples/cascade.rs
[guide-usage]: crate::guide::usage

"#]
#[doc = include_str!("../examples/README.md")]
pub mod examples {}
