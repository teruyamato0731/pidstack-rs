use crate::pid::UpdateResult;
use crate::{
    AntiWindup, ConfigError, ControlTerms, Pid, PidConfig, ProfileReference, Range, RateLimiter,
    RateLimiterConfig, Real, TrapezoidalProfiler,
};

/// A reference from which the PID can obtain its position target.
pub trait Reference<T: Real>: Copy {
    /// Extract the position used as the PID target.
    fn position(self) -> T;
}

impl<T: Real> Reference<T> for T {
    fn position(self) -> T {
        self
    }
}

impl<T: Real> Reference<T> for ProfileReference<T> {
    fn position(self) -> T {
        self.position
    }
}

/// Owned scalar-goal reference generator. The associated reference type
/// determines the feedforward input type.
pub trait ReferenceGenerator<T: Real> {
    /// Reference produced by this generator and passed to feedforward.
    type Reference: Reference<T>;

    /// Advance exactly one control interval (seconds).
    fn update(&mut self, goal: T, dt: T) -> Self::Reference;

    /// Initialize the reference generator and return the seeded reference.
    /// A motion profiler starts at measurement and reference_velocity;
    /// a direct reference uses the goal.
    fn reset(&mut self, goal: T, measurement: T, reference_velocity: T) -> Self::Reference;
}

/// No motion profiling: the reference is the scalar target itself.
#[derive(Clone, Copy, Debug, Default)]
pub struct DirectReference;

impl<T: Real> ReferenceGenerator<T> for DirectReference {
    type Reference = T;

    fn update(&mut self, goal: T, _dt: T) -> T {
        goal
    }

    fn reset(&mut self, goal: T, _measurement: T, _reference_velocity: T) -> T {
        goal
    }
}

impl<T: Real> ReferenceGenerator<T> for TrapezoidalProfiler<T> {
    type Reference = ProfileReference<T>;

    fn update(&mut self, goal: T, dt: T) -> Self::Reference {
        TrapezoidalProfiler::update(self, goal, dt)
    }

    fn reset(&mut self, _goal: T, measurement: T, reference_velocity: T) -> Self::Reference {
        TrapezoidalProfiler::reset(self, measurement, reference_velocity);
        self.reference()
    }
}

/// A typed, possibly stateful feedforward component. The reference contains
/// a scalar target for direct control or the full owned profiler sample.
/// Outputs and intermediate calculations must satisfy the Controller's
/// finite and representability preconditions.
pub trait Feedforward<T: Real, R: Reference<T>> {
    /// False is reserved for the built-in zero-sized disabled component.
    const ENABLED: bool = true;

    /// Calculate the feedforward command from the reference and elapsed seconds.
    fn update(&mut self, reference: R, dt: T) -> T;

    /// Optional state reset, with the newly seeded reference.
    fn reset(&mut self, _reference: R) {}
}

impl<T: Real, R: Reference<T>, F: FnMut(R, T) -> T> Feedforward<T, R> for F {
    fn update(&mut self, reference: R, dt: T) -> T {
        self(reference, dt)
    }
}

/// No feedforward; the disabled branch does not add a floating-point zero.
#[derive(Clone, Copy, Debug, Default)]
pub struct NoFeedforward;

impl<T: Real, R: Reference<T>> Feedforward<T, R> for NoFeedforward {
    const ENABLED: bool = false;

    fn update(&mut self, _reference: R, _dt: T) -> T {
        T::ZERO
    }
}

mod sealed {
    pub trait Sealed {}
    impl Sealed for super::NoOutputSlew {}
    impl<T: super::Real> Sealed for super::RateLimiter<T> {}
}

/// Output rate component, sealed to the built-in disabled and slew states.
pub trait OutputSlew<T: Real>: sealed::Sealed {
    #[doc(hidden)]
    fn effective_bounds(&self, amplitude: Range<T>, dt: T) -> Range<T>;
    #[doc(hidden)]
    fn adopt(&mut self, output: T);
}

/// No output slew limit; stores no state.
#[derive(Clone, Copy, Debug, Default)]
pub struct NoOutputSlew;

impl<T: Real> OutputSlew<T> for NoOutputSlew {
    fn effective_bounds(&self, amplitude: Range<T>, _dt: T) -> Range<T> {
        amplitude
    }

    fn adopt(&mut self, _output: T) {}
}

impl<T: Real> OutputSlew<T> for RateLimiter<T> {
    fn effective_bounds(&self, amplitude: Range<T>, dt: T) -> Range<T> {
        amplitude.constrain(self.reachable(dt))
    }

    fn adopt(&mut self, output: T) {
        // Store the actual overall output. Amplitude may override a
        // disjoint reachable interval, so do not apply a second clamp.
        self.reset(output);
    }
}

/// Common Controller settings; optional profiler and slew settings belong
/// to their respective components.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ControllerConfig<T: Real = f64> {
    /// Feedback gains, setpoint weights and derivative filter settings.
    pub pid: PidConfig<T>,
    /// Amplitude bounds on the total PID plus feedforward command.
    pub output_bounds: Range<T>,
}

impl<T: Real> Default for ControllerConfig<T> {
    fn default() -> Self {
        Self {
            pid: PidConfig::default(),
            output_bounds: Range::unbounded(),
        }
    }
}

/// Type-changing builder. The final concrete types are inferred, without
/// dynamic allocation or trait objects. Incompatible references and
/// feedforward inputs fail to compile at build().
pub struct ControllerBuilder<T: Real, P = DirectReference, F = NoFeedforward, S = NoOutputSlew> {
    config: ControllerConfig<T>,
    anti_windup: AntiWindup,
    profiler: P,
    feedforward: F,
    output_slew: S,
}

impl<T: Real, P, F, S> ControllerBuilder<T, P, F, S> {
    /// Select the anti-windup mode, fixed at construction.
    pub fn anti_windup(mut self, mode: AntiWindup) -> Self {
        self.anti_windup = mode;
        self
    }

    /// Store the reference generator by value, replacing any existing generator.
    pub fn profiler<Q>(self, profiler: Q) -> ControllerBuilder<T, Q, F, S> {
        ControllerBuilder {
            config: self.config,
            anti_windup: self.anti_windup,
            profiler,
            feedforward: self.feedforward,
            output_slew: self.output_slew,
        }
    }

    /// Store a feedforward closure or component by value.
    /// Its reference input must match the selected generator at build time.
    pub fn feedforward<G>(self, feedforward: G) -> ControllerBuilder<T, P, G, S> {
        ControllerBuilder {
            config: self.config,
            anti_windup: self.anti_windup,
            profiler: self.profiler,
            feedforward,
            output_slew: self.output_slew,
        }
    }

    /// Enable and validate the total-command slew limit.
    pub fn output_slew(
        self,
        config: RateLimiterConfig<T>,
    ) -> Result<ControllerBuilder<T, P, F, RateLimiter<T>>, ConfigError> {
        Ok(ControllerBuilder {
            config: self.config,
            anti_windup: self.anti_windup,
            profiler: self.profiler,
            feedforward: self.feedforward,
            output_slew: RateLimiter::new(config)?,
        })
    }

    /// Validate the PID configuration and construct the typed Controller.
    pub fn build(self) -> Result<Controller<T, P, F, S>, ConfigError>
    where
        P: ReferenceGenerator<T>,
        F: Feedforward<T, P::Reference>,
        S: OutputSlew<T>,
    {
        Ok(Controller {
            pid: Pid::with_anti_windup(self.config.pid, self.anti_windup)?,
            output_bounds: self.config.output_bounds,
            target: T::ZERO,
            profiler: self.profiler,
            feedforward: self.feedforward,
            output_slew: self.output_slew,
        })
    }
}

/// Single allocation-free Controller that owns optional profiling,
/// feedforward and output slew components. Time values are seconds.
#[derive(Clone, Copy, Debug)]
#[cfg_attr(
    doc,
    doc = "\nSee the [user guide](crate::guide::controller) for examples and numerical behavior."
)]
pub struct Controller<T: Real = f64, P = DirectReference, F = NoFeedforward, S = NoOutputSlew> {
    pid: Pid<T>,
    output_bounds: Range<T>,
    target: T,
    profiler: P,
    feedforward: F,
    output_slew: S,
}

impl<T: Real> Controller<T> {
    /// Construct direct feedback without optional components or anti-windup.
    pub fn new(config: ControllerConfig<T>) -> Result<Self, ConfigError> {
        Self::builder(config).build()
    }

    /// Start a builder for selecting optional control components.
    pub fn builder(config: ControllerConfig<T>) -> ControllerBuilder<T> {
        ControllerBuilder {
            config,
            anti_windup: AntiWindup::None,
            profiler: DirectReference,
            feedforward: NoFeedforward,
            output_slew: NoOutputSlew,
        }
    }
}

impl<T: Real, P, F, S> Controller<T, P, F, S>
where
    P: ReferenceGenerator<T>,
    F: Feedforward<T, P::Reference>,
    S: OutputSlew<T>,
{
    /// Return the common numeric configuration.
    pub fn config(&self) -> ControllerConfig<T> {
        ControllerConfig {
            pid: self.pid.config(),
            output_bounds: self.output_bounds,
        }
    }

    /// Retune the common settings without resetting history.
    pub fn configure(&mut self, config: ControllerConfig<T>) -> Result<(), ConfigError> {
        self.pid.configure(config.pid)?;
        self.output_bounds = config.output_bounds;
        Ok(())
    }

    /// Return the mode selected at construction.
    pub fn anti_windup(&self) -> AntiWindup {
        self.pid.anti_windup()
    }

    /// Set the finite terminal goal (or direct target).
    pub fn set_target(&mut self, target: T) {
        self.target = target;
    }

    /// Return the held terminal goal (or direct reference).
    pub fn target(&self) -> T {
        self.target
    }

    /// Borrow the owned reference generator.
    pub fn profiler(&self) -> &P {
        &self.profiler
    }

    /// Allows retuning the owned profiler. Do not advance it independently.
    pub fn profiler_mut(&mut self) -> &mut P {
        &mut self.profiler
    }

    /// Borrow the owned feedforward component.
    pub fn feedforward(&self) -> &F {
        &self.feedforward
    }

    /// Mutably borrow the component to inspect or retune its state.
    pub fn feedforward_mut(&mut self) -> &mut F {
        &mut self.feedforward
    }

    /// Seed target, measured position and previous adopted output.
    /// A profiler starts with zero reference velocity.
    pub fn reset(&mut self, target: T, measurement: T, previous_output: T) {
        self.reset_with_reference_velocity(target, measurement, previous_output, T::ZERO);
    }

    /// A nonzero initial reference velocity must satisfy the profiler's
    /// reset preconditions. With DirectReference, velocity is ignored.
    pub fn reset_with_reference_velocity(
        &mut self,
        target: T,
        measurement: T,
        previous_output: T,
        reference_velocity: T,
    ) {
        self.target = target;
        let reference = self.profiler.reset(target, measurement, reference_velocity);
        self.pid.reset(reference.position(), measurement);
        self.output_slew.adopt(previous_output);
        if F::ENABLED {
            self.feedforward.reset(reference);
        }
    }

    /// Advance the profiler once, evaluate feedforward once, and compute the
    /// PID+FF command under the effective amplitude/slew bounds. Finite
    /// measurements, positive finite dt, and representable arithmetic are
    /// caller preconditions.
    #[inline]
    pub fn update(&mut self, measurement: T, dt: T) -> T {
        self.update_projected(measurement, dt)
    }

    /// Advance exactly as [`Self::update`], returning the actual P/I/D/FF
    /// contributions, total command before the final clamp, effective bounds
    /// and adopted output. The profiler and feedforward each advance only once.
    #[inline]
    pub fn update_with_terms(&mut self, measurement: T, dt: T) -> ControlTerms<T> {
        self.update_projected(measurement, dt)
    }

    #[inline]
    fn update_projected<R: UpdateResult<T>>(&mut self, measurement: T, dt: T) -> R {
        let reference = self.profiler.update(self.target, dt);
        let ff = if F::ENABLED {
            Some(self.feedforward.update(reference, dt))
        } else {
            None
        };
        let bounds = self.output_slew.effective_bounds(self.output_bounds, dt);
        let result: R = self
            .pid
            .update_kernel(reference.position(), measurement, dt, bounds, ff);
        self.output_slew.adopt(result.output());
        result
    }
}

impl<T: Real, P, F> Controller<T, P, F, RateLimiter<T>> {
    /// Return the active slew limits for a slew-enabled controller.
    pub fn output_slew_config(&self) -> RateLimiterConfig<T> {
        self.output_slew.config()
    }

    /// Retune slew limits without losing the last adopted output.
    pub fn configure_output_slew(
        &mut self,
        config: RateLimiterConfig<T>,
    ) -> Result<(), ConfigError> {
        self.output_slew.configure(config)
    }
}
