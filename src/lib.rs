//! Allocation-free control components for `f32` and `f64`.
//! Time values are in seconds; updates assume finite samples, positive
//! finite sampling periods and representable intermediate arithmetic.
//!
//! Basic use:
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
#![no_std]
#![forbid(unsafe_code)]

mod scalar;
pub use scalar::Real;

/// Invalid configuration. An invalid retune leaves state and settings unchanged.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ConfigError {
    InvalidRange,
    InvalidTimeConstant,
    InvalidRate,
    InvalidPid,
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
