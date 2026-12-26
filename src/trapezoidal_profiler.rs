use crate::{ConfigError, Real};

/// Symmetric velocity (units/s) and acceleration (units/s²) limits.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TrapezoidalProfilerConfig<T: Real = f64> {
    /// Positive finite maximum speed in units per second.
    pub max_velocity: T,
    /// Positive finite maximum acceleration magnitude in units per second squared.
    pub max_acceleration: T,
}

impl<T: Real> Default for TrapezoidalProfilerConfig<T> {
    fn default() -> Self {
        Self {
            max_velocity: T::ONE,
            max_acceleration: T::ONE,
        }
    }
}

impl<T: Real> TrapezoidalProfilerConfig<T> {
    /// Check that both limits are finite and strictly positive.
    pub fn validate(self) -> Result<(), ConfigError> {
        if !self.max_velocity.is_finite()
            || !self.max_acceleration.is_finite()
            || self.max_velocity <= T::ZERO
            || self.max_acceleration <= T::ZERO
        {
            Err(ConfigError::InvalidProfile)
        } else {
            Ok(())
        }
    }
}

/// Position, velocity and instantaneous right-continuous acceleration.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ProfileReference<T: Real = f64> {
    /// Reference position.
    pub position: T,
    /// Reference velocity.
    pub velocity: T,
    /// Instantaneous right-continuous reference acceleration.
    pub acceleration: T,
}

impl<T: Real> Default for ProfileReference<T> {
    fn default() -> Self {
        Self {
            position: T::ZERO,
            velocity: T::ZERO,
            acceleration: T::ZERO,
        }
    }
}

#[derive(Clone, Copy, Debug)]
struct Plan<T: Real> {
    start: T,
    goal: T,
    initial_velocity: T,
    signed_peak_velocity: T,
    end_acceleration: T,
    end_cruise: T,
    end_time: T,
}

impl<T: Real> Plan<T> {
    fn empty() -> Self {
        Self {
            start: T::ZERO,
            goal: T::ZERO,
            initial_velocity: T::ZERO,
            signed_peak_velocity: T::ZERO,
            end_acceleration: T::ZERO,
            end_cruise: T::ZERO,
            end_time: T::ZERO,
        }
    }
}

/// Analytic one-dimensional trapezoidal or triangular motion profile.
/// Terminal velocity is zero. Reversal may require overshooting the goal;
/// velocity is never discontinuously clamped to avoid overshoot.
#[derive(Clone, Copy, Debug)]
#[cfg_attr(
    doc,
    doc = "\nSee the [user guide](crate::guide::trapezoidal_profiler) for examples and numerical behavior."
)]
pub struct TrapezoidalProfiler<T: Real = f64> {
    config: TrapezoidalProfilerConfig<T>,
    reference: ProfileReference<T>,
    plan: Plan<T>,
    // Negative elapsed time marks an invalidated plan.
    elapsed: T,
    elapsed_error: T,
}

fn min<T: Real>(x: T, y: T) -> T {
    if x < y { x } else { y }
}

fn max<T: Real>(x: T, y: T) -> T {
    if x > y { x } else { y }
}

impl<T: Real> TrapezoidalProfiler<T> {
    /// Construct a validated profiler with zero initial reference.
    pub fn new(config: TrapezoidalProfilerConfig<T>) -> Result<Self, ConfigError> {
        config.validate()?;
        Ok(Self {
            config,
            reference: ProfileReference::default(),
            plan: Plan::empty(),
            elapsed: -T::ONE,
            elapsed_error: T::ZERO,
        })
    }

    /// Return the active profile limits.
    pub fn config(&self) -> TrapezoidalProfilerConfig<T> {
        self.config
    }

    /// Preserve the current reference and replan on the next update.
    /// Reject invalid limits or a velocity limit below the current speed.
    pub fn configure(&mut self, config: TrapezoidalProfilerConfig<T>) -> Result<(), ConfigError> {
        config.validate()?;
        if self.reference.velocity.abs() > config.max_velocity {
            return Err(ConfigError::InvalidProfile);
        }
        self.config = config;
        self.elapsed = -T::ONE;
        Ok(())
    }

    /// Seed finite position and velocity, with speed within the current limit.
    /// Acceleration is zero until the next update.
    pub fn reset(&mut self, position: T, velocity: T) {
        self.reference = ProfileReference {
            position,
            velocity,
            acceleration: T::ZERO,
        };
        self.elapsed = -T::ONE;
    }

    /// Return the most recent reference without advancing the profile.
    pub fn reference(&self) -> ProfileReference<T> {
        self.reference
    }

    /// Advance the cached analytic plan, replanning from the last reference
    /// if the goal or configuration changed. Finite goal, finite positive
    /// dt (seconds), and representable intermediate arithmetic are caller
    /// preconditions. A completed step returns exactly (goal, 0, 0).
    pub fn update(&mut self, goal: T, dt: T) -> ProfileReference<T> {
        if self.elapsed < T::ZERO || goal != self.plan.goal {
            self.plan = self.make_plan(goal);
            self.elapsed = T::ZERO;
            self.elapsed_error = T::ZERO;
        }
        let remaining = (self.plan.end_time - self.elapsed) + self.elapsed_error;
        if dt >= remaining {
            self.elapsed = self.plan.end_time;
            self.elapsed_error = T::ZERO;
            self.reference = ProfileReference {
                position: goal,
                velocity: T::ZERO,
                acceleration: T::ZERO,
            };
            return self.reference;
        }
        // Compensated addition retains small increments in long profiles.
        let increment = dt - self.elapsed_error;
        let next = self.elapsed + increment;
        self.elapsed_error = (next - self.elapsed) - increment;
        self.elapsed = next;
        self.reference = self.sample(self.elapsed);
        self.reference
    }

    fn make_plan(&self, goal: T) -> Plan<T> {
        let a = self.config.max_acceleration;
        let v = self.config.max_velocity;
        let two = T::ONE + T::ONE;
        let delta = goal - self.reference.position;
        let initial = self.reference.velocity;
        let stopping_distance = (initial / a) * (initial.abs() / two);
        // Choose the direction relative to the braking point, not just the
        // goal displacement. A moving reference can need to pass the goal.
        let direction =
            if delta < stopping_distance || (delta == stopping_distance && initial < T::ZERO) {
                -T::ONE
            } else {
                T::ONE
            };
        let u = direction * initial;
        let distance = direction * delta;
        let full_distance = max(T::ZERO, distance + (u / a) * (u / two));
        let full_speed_distance = v * (v / a);

        let (peak, cruise_time) = if full_distance < full_speed_distance {
            // Rounding at the braking boundary must not lower the peak
            // below the admissible initial forward speed.
            (
                min(v, max(max(u, T::ZERO), (a * full_distance).sqrt())),
                T::ZERO,
            )
        } else {
            (v, (full_distance - full_speed_distance) / v)
        };
        let acceleration_time = (peak - u) / a;
        let end_cruise = acceleration_time + cruise_time;
        Plan {
            start: self.reference.position,
            goal,
            initial_velocity: u,
            signed_peak_velocity: direction * peak,
            end_acceleration: acceleration_time,
            end_cruise,
            end_time: end_cruise + peak / a,
        }
    }

    fn sample(&self, t: T) -> ProfileReference<T> {
        let p = &self.plan;
        let a = self.config.max_acceleration;
        let two = T::ONE + T::ONE;
        // Encode direction with the signed peak, without another scalar.
        let s = T::ONE.copysign(p.signed_peak_velocity);
        let peak = p.signed_peak_velocity.abs();
        if t < p.end_acceleration {
            let velocity = min(peak, p.initial_velocity + a * t);
            ProfileReference {
                position: p.start + s * (p.initial_velocity + a * t / two) * t,
                velocity: s * velocity,
                acceleration: s * a,
            }
        } else if t < p.end_cruise {
            let acceleration_distance =
                (p.initial_velocity / two + peak / two) * p.end_acceleration;
            ProfileReference {
                position: p.start + s * (acceleration_distance + peak * (t - p.end_acceleration)),
                velocity: s * peak,
                acceleration: T::ZERO,
            }
        } else if t < p.end_time {
            // Evaluate backwards from the exact endpoint.
            let remaining = p.end_time - t;
            let velocity = min(peak, a * remaining);
            ProfileReference {
                position: p.goal - s * (velocity / two) * remaining,
                velocity: s * velocity,
                acceleration: -s * a,
            }
        } else {
            ProfileReference {
                position: p.goal,
                velocity: T::ZERO,
                acceleration: T::ZERO,
            }
        }
    }
}
