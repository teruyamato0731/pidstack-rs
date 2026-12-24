use crate::{ConfigError, Real};

fn validate_tau<T: Real>(tau: T) -> Result<(), ConfigError> {
    if tau.is_finite() && tau >= T::ZERO {
        Ok(())
    } else {
        Err(ConfigError::InvalidTimeConstant)
    }
}

/// Backward-Euler first-order low-pass filter.
#[derive(Clone, Copy, Debug)]
pub struct LowPassFilter<T: Real = f64> {
    tau: T,
    value: T,
}

impl<T: Real> LowPassFilter<T> {
    pub fn new(tau: T) -> Result<Self, ConfigError> {
        validate_tau(tau)?;
        Ok(Self {
            tau,
            value: T::ZERO,
        })
    }
    pub fn tau(&self) -> T {
        self.tau
    }
    pub fn configure(&mut self, tau: T) -> Result<(), ConfigError> {
        validate_tau(tau)?;
        self.tau = tau;
        Ok(())
    }
    pub fn reset(&mut self, value: T) {
        self.value = value;
    }
    pub fn value(&self) -> T {
        self.value
    }
    /// Requires finite samples and positive finite dt in seconds.
    pub fn update(&mut self, input: T, dt: T) -> T {
        self.value = if self.tau == T::ZERO {
            input
        } else if dt >= self.tau {
            let ratio = self.tau / dt;
            interpolate(input, self.value, ratio / (T::ONE + ratio))
        } else {
            let ratio = dt / self.tau;
            interpolate(self.value, input, ratio / (T::ONE + ratio))
        };
        self.value
    }
}

// The smaller coefficient is supplied directly. Opposite-sign endpoints
// use a weighted sum, where taking their difference could overflow.
fn interpolate<T: Real>(a: T, b: T, t: T) -> T {
    if (a <= T::ZERO && b >= T::ZERO) || (a >= T::ZERO && b <= T::ZERO) {
        (T::ONE - t) * a + t * b
    } else {
        a + t * (b - a)
    }
}

pub(crate) fn backward_euler<T: Real>(delta: T, previous: T, tau: T, dt: T) -> T {
    if tau == T::ZERO {
        return delta / dt;
    }
    let scale = if tau > dt { tau } else { dt };
    let denominator = tau / scale + dt / scale;
    ((tau / scale) / denominator).mul_add(previous, (delta / denominator) / scale)
}

/// Backward-Euler filtered differentiator.
#[derive(Clone, Copy, Debug)]
pub struct Differentiator<T: Real = f64> {
    tau: T,
    previous: T,
    derivative: T,
}

impl<T: Real> Differentiator<T> {
    pub fn new(tau: T) -> Result<Self, ConfigError> {
        validate_tau(tau)?;
        Ok(Self {
            tau,
            previous: T::ZERO,
            derivative: T::ZERO,
        })
    }
    pub fn tau(&self) -> T {
        self.tau
    }
    pub fn configure(&mut self, tau: T) -> Result<(), ConfigError> {
        validate_tau(tau)?;
        self.tau = tau;
        Ok(())
    }
    pub fn reset(&mut self, previous: T, derivative: T) {
        self.previous = previous;
        self.derivative = derivative;
    }
    pub fn value(&self) -> T {
        self.derivative
    }
    /// Requires finite samples and positive finite dt in seconds.
    pub fn update(&mut self, input: T, dt: T) -> T {
        self.derivative = backward_euler(input - self.previous, self.derivative, self.tau, dt);
        self.previous = input;
        self.derivative
    }
}
