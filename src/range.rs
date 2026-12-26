use crate::{ConfigError, Real};

/// Valid closed interval, including appropriately signed infinite bounds.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(
    doc,
    doc = "\nSee the [user guide](crate::guide::components) for examples and numerical behavior."
)]
pub struct Range<T: Real = f64> {
    lower: T,
    upper: T,
}

impl<T: Real> Range<T> {
    /// Construct an ordered closed interval; reject NaN and inappropriate infinity endpoints.
    pub fn new(lower: T, upper: T) -> Result<Self, ConfigError> {
        if lower <= upper && lower < T::INFINITY && upper > -T::INFINITY {
            Ok(Self { lower, upper })
        } else {
            Err(ConfigError::InvalidRange)
        }
    }

    /// The interval from negative to positive infinity.
    pub fn unbounded() -> Self {
        Self {
            lower: -T::INFINITY,
            upper: T::INFINITY,
        }
    }

    /// Return the inclusive lower endpoint.
    pub fn lower(self) -> T {
        self.lower
    }
    /// Return the inclusive upper endpoint.
    pub fn upper(self) -> T {
        self.upper
    }

    /// Clamp a finite input to this interval.
    pub fn clamp(self, value: T) -> T {
        if value < self.lower {
            self.lower
        } else if value > self.upper {
            self.upper
        } else {
            value
        }
    }

    /// Amplitude-priority constraint, not set intersection.
    /// If disjoint, the nearer endpoint of this interval wins.
    pub fn constrain(self, other: Self) -> Self {
        Self {
            lower: self.clamp(other.lower),
            upper: self.clamp(other.upper),
        }
    }
}

impl<T: Real> Default for Range<T> {
    fn default() -> Self {
        Self::unbounded()
    }
}
