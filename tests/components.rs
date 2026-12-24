use pidstack::{ConfigError, Differentiator, LowPassFilter, Range, RateLimiter, RateLimiterConfig};

#[test]
fn range_edges_and_amplitude_priority() {
    assert_eq!(Range::new(1.0_f64, -1.0), Err(ConfigError::InvalidRange));
    assert!(Range::new(f64::NAN, 1.0).is_err());
    assert!(Range::new(f64::INFINITY, f64::INFINITY).is_err());
    assert!(Range::new(f64::NEG_INFINITY, f64::NEG_INFINITY).is_err());
    let bounded = Range::new(-1.0, 1.0).unwrap();
    assert_eq!(bounded.constrain(Range::unbounded()), bounded);
    assert_eq!(
        bounded.constrain(Range::new(2.0, 3.0).unwrap()),
        Range::new(1.0, 1.0).unwrap()
    );
    assert_eq!(
        bounded.constrain(Range::new(-3.0, -2.0).unwrap()),
        Range::new(-1.0, -1.0).unwrap()
    );
    assert_eq!(
        bounded.constrain(Range::new(0.0, 2.0).unwrap()),
        Range::new(0.0, 1.0).unwrap()
    );
    assert_eq!(bounded.clamp(3.0), 1.0);
    assert_eq!(bounded.clamp(-3.0), -1.0);
    assert_eq!(bounded.clamp(0.25), 0.25);
}

#[test]
fn filter_extreme_ratios_and_retuning() {
    let mut f = LowPassFilter::new(1e-8_f32).unwrap();
    f.reset(1e8);
    assert!((f.update(0.0, 1.0) - 1.0).abs() < 2e-7);
    assert_eq!(f.configure(f32::NAN), Err(ConfigError::InvalidTimeConstant));
    assert_eq!(f.tau(), 1e-8);
    assert_eq!(f.configure(0.0), Ok(()));
    assert_eq!(f.update(2.0, 0.1), 2.0);
    f.configure(1.0).unwrap();
    assert_eq!(f.update(0.0, 1.0), 1.0);

    let mut f = LowPassFilter::new(f64::MAX).unwrap();
    f.reset(-f64::MAX);
    assert_eq!(f.update(f64::MAX, f64::MAX), 0.0);
}

#[test]
fn derivative_history_and_scaled_denominator() {
    let mut d = Differentiator::new(0.0_f64).unwrap();
    d.reset(2.0, 0.0);
    assert_eq!(d.update(3.0, 0.5), 2.0);
    d.configure(0.5).unwrap();
    assert_eq!(d.update(3.0, 0.5), 1.0);
    assert_eq!(d.configure(-0.1), Err(ConfigError::InvalidTimeConstant));
    assert_eq!(d.value(), 1.0);
    assert_eq!(d.tau(), 0.5);

    let mut d = Differentiator::new(f32::MAX).unwrap();
    d.reset(0.0, 2.0);
    assert_eq!(d.update(0.0, f32::MAX), 1.0);
}
#[test]
fn asymmetric_rates_and_retuning() {
    let mut l = RateLimiter::new(RateLimiterConfig {
        rise_rate: 2.0_f32,
        fall_rate: 3.0,
    })
    .unwrap();
    l.reset(5.0);
    let bounds = l.reachable(0.5);
    assert_eq!((bounds.lower(), bounds.upper()), (3.5, 6.0));
    assert_eq!(l.value(), 5.0);
    assert_eq!(l.update(10.0, 0.5), 6.0);
    assert_eq!(l.update(-10.0, 0.5), 4.5);
    assert!(
        l.configure(RateLimiterConfig::symmetric(f32::INFINITY))
            .is_err()
    );
    assert_eq!(l.value(), 4.5);
    l.configure(RateLimiterConfig::symmetric(0.0)).unwrap();
    assert_eq!(l.update(100.0, 20.0), 4.5);
}
