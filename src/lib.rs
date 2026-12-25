//! Allocation-free control components. Time values are in seconds.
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
