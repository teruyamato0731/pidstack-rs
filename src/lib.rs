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
//! # User guides
//!
//! Browse the [complete guides](crate::guide) without leaving Rustdoc:
//!
//! - [Installation](crate::guide::installation) and [usage](crate::guide::usage).
//! - [PID](crate::guide::pid), [Controller](crate::guide::controller), and
//!   [standalone components](crate::guide::components).
//! - [Trapezoidal profiler](crate::guide::trapezoidal_profiler).
//! - [Numerical contract](crate::guide::numerical_contract) and
//!   [runnable examples](crate::guide::examples).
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
//! For held goals, typed feedforward, motion profiling and total-command
//! limits, see the [Controller guide](crate::guide::controller).
#![no_std]
#![forbid(unsafe_code)]

#[cfg(any(doc, doctest))]
pub mod guide;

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
pub use pid::{AntiWindup, ControlTerms, Pid, PidConfig};

mod trapezoidal_profiler;
pub use trapezoidal_profiler::{ProfileReference, TrapezoidalProfiler, TrapezoidalProfilerConfig};

mod controller;
pub use controller::{
    Controller, ControllerBuilder, ControllerConfig, DirectReference, Feedforward, NoFeedforward,
    NoOutputSlew, OutputSlew, Reference, ReferenceGenerator,
};
