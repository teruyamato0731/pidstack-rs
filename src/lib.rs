//! Composable, allocation-free PID control for embedded Rust and robotics.
//!
//! This crate supports `f32` and `f64`, works in `no_std`, and requires no
//! allocator. Configuration is validated when constructing or retuning
//! components; initialize state explicitly with the appropriate reset method.
//!
//! # Choose a component
//!
//! | Component | Use case |
//! | --- | --- |
//! | [`Pid`] | Feedback with a reference supplied each cycle. |
//! | [`Controller`] | A held target, optional profiling, feedforward and output slew. |
//! | [`TrapezoidalProfiler`] | Independent position, velocity and acceleration references. |
//! | [`LowPassFilter`], [`Differentiator`] | Measurement filtering and differentiation. |
//! | [`Range`], [`RateLimiter`] | Amplitude and rate limiting. |
//!
//! # Numerical contract
//!
//! Time values are in seconds; updates assume finite samples, positive
//! finite sampling periods and representable intermediate arithmetic.
//!
//! # Quick start
//!
//! ```
//! use pidstack::{Controller, ControllerConfig, PidConfig};
//!
//! let mut controller = Controller::new(ControllerConfig {
//!     pid: PidConfig { kp: 2.0_f64, ..Default::default() },
//!     ..Default::default()
//! }).unwrap();
//! controller.reset(0.0, 0.0, 0.0);
//! controller.set_target(1.0);
//! assert_eq!(controller.update(0.5, 0.01), 1.0);
//! ```
//!
//! # Profiled control and feedforward
//!
//! The controller advances the owned profiler before the feedback calculation.
//! The PID receives the reference position; feedforward receives the complete
//! reference and the elapsed time. No separate profiler update is needed.
//!
//! ```
//! use pidstack::{Controller, ControllerConfig, PidConfig, ProfileReference,
//!     TrapezoidalProfiler, TrapezoidalProfilerConfig};
//!
//! let mut controller = Controller::builder(ControllerConfig {
//!     pid: PidConfig { kp: 2.0_f64, ..Default::default() },
//!     ..Default::default()
//! })
//! .profiler(TrapezoidalProfiler::new(TrapezoidalProfilerConfig {
//!     max_velocity: 1.0, max_acceleration: 2.0,
//! }).unwrap())
//! .feedforward(|r: ProfileReference<f64>, _dt| 0.5 * r.velocity + 0.1 * r.acceleration)
//! .build().unwrap();
//!
//! controller.reset(0.0, 0.0, 0.0);
//! controller.set_target(1.0);
//! let command = controller.update(0.0, 0.01);
//! assert!(command.is_finite());
//! ```
//!
//! Select optional rate limits, profiling and feedforward through
//! [`Controller::builder`]. A profiled feedforward callable receives the
//! profiler's complete reference type, not just a scalar position.
//!
//! ```compile_fail
//! use pidstack::{Controller, ControllerConfig, TrapezoidalProfiler,
//!     TrapezoidalProfilerConfig};
//! let _controller = Controller::builder(ControllerConfig::<f64>::default())
//!     .profiler(TrapezoidalProfiler::new(TrapezoidalProfilerConfig::default()).unwrap())
//!     .feedforward(|target: f64, _dt| target)
//!     .build(); // scalar FF does not accept ProfileReference<f64>
//! ```
//!
//! See the [user guides and runnable examples](https://github.com/teruyamato0731/pidstack-rs/blob/v0.1.0/docs/README.md)
//! for installation, numerical contracts and control-loop composition.
#![no_std]
#![forbid(unsafe_code)]

mod scalar;
pub use scalar::Real;

/// Invalid configuration. An invalid retune leaves state and settings unchanged.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ConfigError {
    /// Invalid closed interval endpoints.
    InvalidRange,
    /// A time constant is negative or nonfinite.
    InvalidTimeConstant,
    /// A slew rate is negative or nonfinite.
    InvalidRate,
    /// A PID gain or setpoint weight is nonfinite.
    InvalidPid,
    /// Invalid profile limits, or a new velocity limit below the current speed.
    InvalidProfile,
}

mod range;
pub use range::Range;
mod filters;
pub use filters::{Differentiator, LowPassFilter};
mod rate_limiter;
pub use rate_limiter::{RateLimiter, RateLimiterConfig};

mod pid;
pub use pid::{AntiWindup, Pid, PidConfig};

mod trapezoidal_profiler;
pub use trapezoidal_profiler::{ProfileReference, TrapezoidalProfiler, TrapezoidalProfilerConfig};

mod controller;
pub use controller::{
    Controller, ControllerBuilder, ControllerConfig, DirectReference, Feedforward, NoFeedforward,
    NoOutputSlew, OutputSlew, Reference, ReferenceGenerator,
};
