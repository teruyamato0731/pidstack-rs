use crate::{ConfigError, Real};

/// Valid closed interval, including appropriately signed infinite bounds.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Range<T: Real = f64> {
    lower: T,
    upper: T,
}

impl<T: Real> Range<T> {
    pub fn new(lower: T, upper: T) -> Result<Self, ConfigError> {
        if lower <= upper && lower < T::INFINITY && upper > -T::INFINITY {
            Ok(Self { lower, upper })
        } else {
            Err(ConfigError::InvalidRange)
        }
    }

    pub fn unbounded() -> Self {
        Self {
            lower: -T::INFINITY,
            upper: T::INFINITY,
        }
    }

    pub fn lower(self) -> T {
        self.lower
    }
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
