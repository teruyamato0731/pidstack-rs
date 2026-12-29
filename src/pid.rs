use crate::{ConfigError, Range, Real, filters::backward_euler};

/// Anti-windup mode selected when the PID is constructed.
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub enum AntiWindup {
    /// Always integrate the error; clamp only the returned command.
    #[default]
    None,
    /// Limit the integral increment in the direction of command saturation.
    PartialIntegration,
}

/// Two-degree-of-freedom parallel PID settings.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PidConfig<T: Real = f64> {
    /// Proportional gain.
    pub kp: T,
    /// Integral gain.
    pub ki: T,
    /// Derivative gain.
    pub kd: T,
    /// Setpoint weight in the proportional term.
    pub beta: T,
    /// Setpoint weight in the derivative term (zero for derivative on measurement).
    pub gamma: T,
    /// Derivative filter time constant in seconds.
    pub tau_d: T,
}

impl<T: Real> Default for PidConfig<T> {
    fn default() -> Self {
        Self {
            kp: T::ZERO,
            ki: T::ZERO,
            kd: T::ZERO,
            beta: T::ONE,
            gamma: T::ONE,
            tau_d: T::ZERO,
        }
    }
}

impl<T: Real> PidConfig<T> {
    /// Check finite gains and weights and a nonnegative finite time constant.
    pub fn validate(self) -> Result<(), ConfigError> {
        if ![self.kp, self.ki, self.kd, self.beta, self.gamma]
            .into_iter()
            .all(Real::is_finite)
        {
            return Err(ConfigError::InvalidPid);
        }
        if !self.tau_d.is_finite() || self.tau_d < T::ZERO {
            return Err(ConfigError::InvalidTimeConstant);
        }
        Ok(())
    }
}

/// Actual contributions and command from one PID or Controller update.
///
/// The integral is the adopted contribution *after* anti-windup. The
/// unclamped output is the same total used for the final bound clamp, not
/// a hypothetical command before anti-windup or a recomputed sum.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ControlTerms<T: Real = f64> {
    /// Weighted proportional contribution in output units.
    pub proportional: T,
    /// Integral contribution in output units, after anti-windup.
    pub integral: T,
    /// Filtered and weighted derivative contribution in output units.
    pub derivative: T,
    /// Raw feedforward contribution, or `None` if feedforward is disabled.
    pub feedforward: Option<T>,
    /// Total command after anti-windup and before the final clamp.
    pub unclamped_output: T,
    /// Actual returned command after the final clamp.
    pub output: T,
    /// Bounds used for anti-windup and the final clamp, including slew if enabled.
    pub effective_bounds: Range<T>,
}

// Compile-time selection of the result. The scalar specialization can return
// directly without materializing ControlTerms even if the kernel is not inlined.
pub(crate) trait UpdateResult<T: Real> {
    fn from_terms(terms: ControlTerms<T>) -> Self;
    fn output(&self) -> T;
}

impl<T: Real> UpdateResult<T> for T {
    #[inline]
    fn from_terms(terms: ControlTerms<T>) -> Self {
        terms.output
    }

    #[inline]
    fn output(&self) -> T {
        *self
    }
}

impl<T: Real> UpdateResult<T> for ControlTerms<T> {
    #[inline]
    fn from_terms(terms: ControlTerms<T>) -> Self {
        terms
    }

    #[inline]
    fn output(&self) -> T {
        self.output
    }
}

/// Position-form PID with backward-Euler integration and differentiation.
///
/// Finite samples, positive finite sampling periods in seconds, and
/// representable intermediate calculations are caller preconditions.
#[derive(Clone, Copy, Debug)]
#[cfg_attr(
    doc,
    doc = "\nSee the [user guide](crate::guide::pid) for examples and numerical behavior."
)]
pub struct Pid<T: Real = f64> {
    config: PidConfig<T>,
    anti_windup: AntiWindup,
    integral: T,
    derivative: T,
    target: T,
    measurement: T,
}

impl<T: Real> Pid<T> {
    /// Construct a validated PID with no anti-windup and zero initial history.
    pub fn new(config: PidConfig<T>) -> Result<Self, ConfigError> {
        Self::with_anti_windup(config, AntiWindup::None)
    }

    /// Construct a validated PID with the selected anti-windup mode.
    pub fn with_anti_windup(
        config: PidConfig<T>,
        anti_windup: AntiWindup,
    ) -> Result<Self, ConfigError> {
        config.validate()?;
        Ok(Self {
            config,
            anti_windup,
            integral: T::ZERO,
            derivative: T::ZERO,
            target: T::ZERO,
            measurement: T::ZERO,
        })
    }

    /// Return the active numeric configuration.
    pub fn config(&self) -> PidConfig<T> {
        self.config
    }
    /// Return the anti-windup mode selected at construction.
    pub fn anti_windup(&self) -> AntiWindup {
        self.anti_windup
    }

    /// Preserves history except that zero integral gain clears the integral.
    pub fn configure(&mut self, config: PidConfig<T>) -> Result<(), ConfigError> {
        config.validate()?;
        if config.ki == T::ZERO {
            self.integral = T::ZERO;
        }
        self.config = config;
        Ok(())
    }

    /// Seed previous reference and measurement; clear integral and derivative.
    pub fn reset(&mut self, target: T, measurement: T) {
        self.target = target;
        self.measurement = measurement;
        self.integral = T::ZERO;
        self.derivative = T::ZERO;
    }

    /// Advance the feedback calculation without command bounds.
    #[inline]
    pub fn update(&mut self, target: T, measurement: T, dt: T) -> T {
        self.update_bounded(target, measurement, dt, Range::unbounded())
    }

    /// Advance exactly as [`Self::update`], returning the actual contributions.
    /// Feedforward is always `None` for standalone PID.
    #[inline]
    pub fn update_with_terms(&mut self, target: T, measurement: T, dt: T) -> ControlTerms<T> {
        self.update_bounded_with_terms(target, measurement, dt, Range::unbounded())
    }

    /// Advance the feedback calculation, saturating to the supplied bounds.
    /// Partial integration, when enabled, uses these same bounds.
    #[inline]
    pub fn update_bounded(&mut self, target: T, measurement: T, dt: T, bounds: Range<T>) -> T {
        self.update_kernel(target, measurement, dt, bounds, None)
    }

    /// Advance exactly as [`Self::update_bounded`], returning the actual
    /// contributions, unclamped total, effective bounds, and adopted command.
    #[inline]
    pub fn update_bounded_with_terms(
        &mut self,
        target: T,
        measurement: T,
        dt: T,
        bounds: Range<T>,
    ) -> ControlTerms<T> {
        self.update_kernel(target, measurement, dt, bounds, None)
    }

    // Internal entry point to be shared by Controller, with total-command
    // saturation and anti-windup rather than shifted, possibly rounded bounds.
    #[inline]
    pub(crate) fn update_kernel<R: UpdateResult<T>>(
        &mut self,
        target: T,
        measurement: T,
        dt: T,
        bounds: Range<T>,
        ff: Option<T>,
    ) -> R {
        let total = |feedback| match ff {
            Some(value) => feedback + value,
            None => feedback,
        };
        let PidConfig {
            kp,
            ki,
            kd,
            beta,
            gamma,
            tau_d,
        } = self.config;
        let p = if kp == T::ZERO {
            T::ZERO
        } else {
            kp * (beta * target - measurement)
        };
        let delta = if gamma == T::ZERO {
            T::ZERO
        } else {
            gamma * (target - self.target)
        };
        self.derivative = backward_euler(
            delta - (measurement - self.measurement),
            self.derivative,
            tau_d,
            dt,
        );
        self.target = target;
        self.measurement = measurement;
        let d = if kd == T::ZERO {
            T::ZERO
        } else {
            kd * self.derivative
        };
        let pd = p + d;

        if ki != T::ZERO {
            let mut increment = ki * (target - measurement) * dt;
            if self.anti_windup == AntiWindup::PartialIntegration {
                let before = total(pd + self.integral);
                if increment > T::ZERO && bounds.upper().is_finite() {
                    if before >= bounds.upper() {
                        increment = T::ZERO;
                    } else {
                        let headroom = bounds.upper() - before;
                        if increment > headroom {
                            increment = headroom;
                        }
                    }
                } else if increment < T::ZERO && bounds.lower().is_finite() {
                    if before <= bounds.lower() {
                        increment = T::ZERO;
                    } else {
                        let headroom = bounds.lower() - before;
                        if increment < headroom {
                            increment = headroom;
                        }
                    }
                }
            }
            self.integral = self.integral + increment;
        }
        let unclamped_output = total(pd + self.integral);
        R::from_terms(ControlTerms {
            proportional: p,
            integral: self.integral,
            derivative: d,
            feedforward: ff,
            unclamped_output,
            output: bounds.clamp(unclamped_output),
            effective_bounds: bounds,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn feedforward_uses_total_bounds_and_partial_integration() {
        let mut p = Pid::with_anti_windup(
            PidConfig {
                ki: 1.0_f64,
                ..Default::default()
            },
            AntiWindup::PartialIntegration,
        )
        .unwrap();
        let bound = Range::new(-1.0, 1.0).unwrap();
        assert_eq!(
            p.update_kernel::<f64>(1.0, 0.0, 1.0, bound, Some(0.75)),
            1.0
        );
        assert_eq!(
            p.update_kernel::<f64>(0.0, 0.0, 1.0, bound, Some(0.0)),
            0.25
        );
        assert_eq!(
            p.update_kernel::<f64>(-1.0, 0.0, 1.0, bound, Some(0.0)),
            -0.75
        );
    }

    // Generated with pidstack-cpp v0.1.0 (4ccda47a96f038e15b9ce42cd67f5deb858a2f02).
    // Includes bounded/unbounded output, negative error, retuning and ki=0.
    fn cpp_reference<T: Real + Into<f64>>(
        scalar: impl Fn(f64) -> T,
        expected: [[f64; 10]; 3],
        tolerance: f64,
    ) {
        let target = [0.3, 1.4, 1.4, -1.0, -0.7, 0.8, 0.0, 0.1, 0.0, 0.0];
        let measurement = [0.18, 0.2, 0.7, 0.6, -0.1, -0.3, 0.4, 0.1, 0.0, 0.0];
        let dt = [0.01, 0.05, 0.1, 0.017, 0.4, 0.2, 0.03, 0.12, 0.2, 0.1];
        let ff = [0.3, 0.1, -0.1, -0.3, 0.3, 0.4, -0.2, 0.0, 0.1, 0.0];
        for (mode, expected) in expected.into_iter().enumerate() {
            let mut config = PidConfig {
                kp: scalar(1.7),
                ki: scalar(0.8),
                kd: scalar(0.13),
                beta: scalar(0.65),
                gamma: scalar(0.25),
                tau_d: scalar(0.08),
            };
            let mut pid = Pid::with_anti_windup(
                config,
                if mode == 0 {
                    AntiWindup::None
                } else {
                    AntiWindup::PartialIntegration
                },
            )
            .unwrap();
            pid.reset(scalar(-0.2), scalar(0.15));
            for (i, expected) in expected.into_iter().enumerate() {
                if i == 5 {
                    config.kp = scalar(0.9);
                    config.ki = scalar(0.2);
                    config.gamma = scalar(0.0);
                    config.tau_d = scalar(0.2);
                    pid.configure(config).unwrap();
                } else if i == 8 {
                    config.ki = scalar(0.0);
                    pid.configure(config).unwrap();
                }
                let bounds = if i == 6 {
                    Range::unbounded()
                } else {
                    Range::new(scalar(-0.65), scalar(0.7)).unwrap()
                };
                let actual: f64 = pid
                    .update_kernel::<T>(
                        scalar(target[i]),
                        scalar(measurement[i]),
                        scalar(dt[i]),
                        bounds,
                        (mode == 2).then(|| scalar(ff[i])),
                    )
                    .into();
                assert!(
                    (actual - expected).abs() <= tolerance * expected.abs().max(1.0),
                    "mode {mode} step {i}: {actual} != {expected}"
                );
            }
        }
    }
    #[test]
    fn cpp_reference_f64() {
        cpp_reference(
            |v| v,
            [
                [
                    0.16368222222222223,
                    0.7,
                    0.251713086419753,
                    -0.65,
                    -0.6429879348563913,
                    0.7,
                    -0.7361947542853876,
                    -0.16994672142836725,
                    -0.0031233607141836145,
                    -0.0020822404761224097,
                ],
                [
                    0.16368222222222223,
                    0.7,
                    0.203713086419753,
                    -0.65,
                    -0.65,
                    0.7,
                    -0.7872068194289963,
                    -0.220958786571976,
                    -0.0031233607141836145,
                    -0.0020822404761224097,
                ],
                [
                    0.4636822222222222,
                    0.7,
                    0.10371308641975299,
                    -0.65,
                    -0.3692279348563912,
                    0.7,
                    -1.0064347542853875,
                    -0.24018672142836725,
                    0.09687663928581638,
                    -0.0020822404761224097,
                ],
            ],
            3e-14,
        );
    }
    #[test]
    fn cpp_reference_f32() {
        cpp_reference(
            |v| v as f32,
            [
                [
                    0.163682222366333,
                    0.699999988079071,
                    0.2517130374908447,
                    -0.6499999761581421,
                    -0.6429879665374756,
                    0.699999988079071,
                    -0.7361947894096375,
                    -0.16994675993919373,
                    -0.003123376751318574,
                    -0.0020822512451559305,
                ],
                [
                    0.163682222366333,
                    0.699999988079071,
                    0.20371302962303162,
                    -0.6499999761581421,
                    -0.6499999761581421,
                    0.699999988079071,
                    -0.787206768989563,
                    -0.22095873951911926,
                    -0.003123376751318574,
                    -0.0020822512451559305,
                ],
                [
                    0.46368223428726196,
                    0.699999988079071,
                    0.1037130281329155,
                    -0.6499999761581421,
                    -0.36922794580459595,
                    0.699999988079071,
                    -1.0064347982406616,
                    -0.24018675088882446,
                    0.09687662124633789,
                    -0.0020822512451559305,
                ],
            ],
            2e-6,
        );
    }
}
