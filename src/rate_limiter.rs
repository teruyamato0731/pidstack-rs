use crate::{ConfigError, Range, Real};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RateLimiterConfig<T: Real = f64> {
    pub rise_rate: T,
    pub fall_rate: T,
}

impl<T: Real> RateLimiterConfig<T> {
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
pub struct RateLimiter<T: Real = f64> {
    config: RateLimiterConfig<T>,
    value: T,
}

impl<T: Real> RateLimiter<T> {
    pub fn new(config: RateLimiterConfig<T>) -> Result<Self, ConfigError> {
        config.validate()?;
        Ok(Self {
            config,
            value: T::ZERO,
        })
    }
    pub fn config(&self) -> RateLimiterConfig<T> {
        self.config
    }
    pub fn configure(&mut self, config: RateLimiterConfig<T>) -> Result<(), ConfigError> {
        config.validate()?;
        self.config = config;
        Ok(())
    }
    pub fn reset(&mut self, value: T) {
        self.value = value;
    }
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
    pub fn update(&mut self, target: T, dt: T) -> T {
        self.value = self.reachable(dt).clamp(target);
        self.value
    }
}
