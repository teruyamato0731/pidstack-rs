use crate::{ConfigError, Range, Real};

/// Independent finite, nonnegative rate magnitudes in units per second.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RateLimiterConfig<T: Real = f64> {
    /// Maximum rate of increase.
    pub rise_rate: T,
    /// Maximum magnitude of the rate of decrease.
    pub fall_rate: T,
}

impl<T: Real> RateLimiterConfig<T> {
    /// Use the same rate magnitude in both directions.
    pub fn symmetric(rate: T) -> Self {
        Self {
            rise_rate: rate,
            fall_rate: rate,
        }
    }
    fn validate(self) -> Result<(), ConfigError> {
        if self.rise_rate.is_finite()
            && self.fall_rate.is_finite()
            && self.rise_rate >= T::ZERO
            && self.fall_rate >= T::ZERO
        {
            Ok(())
        } else {
            Err(ConfigError::InvalidRate)
        }
    }
}

/// Limits numeric rise and fall rates independently.
#[derive(Clone, Copy, Debug)]
#[cfg_attr(
    doc,
    doc = "\nSee the [user guide](crate::guide::components) for examples and numerical behavior."
)]
pub struct RateLimiter<T: Real = f64> {
    config: RateLimiterConfig<T>,
    value: T,
}

impl<T: Real> RateLimiter<T> {
    /// Construct a validated limiter with zero initial output.
    pub fn new(config: RateLimiterConfig<T>) -> Result<Self, ConfigError> {
        config.validate()?;
        Ok(Self {
            config,
            value: T::ZERO,
        })
    }
    /// Return the current rate limits.
    pub fn config(&self) -> RateLimiterConfig<T> {
        self.config
    }
    /// Retune rates without changing the last adopted output.
    pub fn configure(&mut self, config: RateLimiterConfig<T>) -> Result<(), ConfigError> {
        config.validate()?;
        self.config = config;
        Ok(())
    }
    /// Set the initial finite output.
    pub fn reset(&mut self, value: T) {
        self.value = value;
    }
    /// Return the last adopted output.
    pub fn value(&self) -> T {
        self.value
    }
    /// Calculates the reachable interval without adopting a new output.
    /// Requires finite, positive dt and representable interval endpoints.
    pub fn reachable(&self, dt: T) -> Range<T> {
        Range::new(
            self.value - self.config.fall_rate * dt,
            self.value + self.config.rise_rate * dt,
        )
        .expect("rate interval must be valid")
    }
    /// Clamp the finite target to the reachable interval and adopt the result.
    pub fn update(&mut self, target: T, dt: T) -> T {
        self.value = self.reachable(dt).clamp(target);
        self.value
    }
}
