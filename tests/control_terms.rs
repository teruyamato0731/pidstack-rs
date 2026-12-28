use pidstack::{
    AntiWindup, Controller, ControllerConfig, Feedforward, Pid, PidConfig, ProfileReference, Range,
    RateLimiterConfig, TrapezoidalProfiler, TrapezoidalProfilerConfig,
};

#[test]
fn actual_pid_contributions_after_anti_windup() {
    let config = PidConfig {
        kp: 2.0_f64,
        ki: 1.0,
        kd: 1.0,
        beta: 0.5,
        gamma: 0.0,
        ..Default::default()
    };
    let bounds = Range::new(-0.5, 0.5).unwrap();
    for (mode, expected_i) in [
        (AntiWindup::None, 0.75),
        (AntiWindup::PartialIntegration, 0.5),
    ] {
        let mut pid = Pid::with_anti_windup(config, mode).unwrap();
        pid.reset(0.0, 0.0);
        let terms = pid.update_bounded_with_terms(2.0, 0.5, 0.5, bounds);
        assert_eq!(terms.proportional, 1.0);
        assert_eq!(terms.derivative, -1.0);
        assert_eq!(terms.integral, expected_i);
        assert_eq!(terms.feedforward, None);
        assert_eq!(terms.unclamped_output, expected_i);
        assert_eq!(terms.effective_bounds, bounds);
        assert_eq!(terms.output, 0.5);
        let next = pid.update_with_terms(0.5, 0.5, 0.5);
        assert_eq!(next.integral, expected_i);
        assert_eq!(next.effective_bounds, Range::unbounded());
    }
}

#[test]
fn feedforward_and_slew_use_the_same_effective_bounds_and_state() {
    #[derive(Clone, Copy, Default)]
    struct Ff(usize);
    impl Feedforward<f64, f64> for Ff {
        fn update(&mut self, _reference: f64, _dt: f64) -> f64 {
            self.0 += 1;
            0.25
        }
    }
    let mut c = Controller::builder(ControllerConfig {
        pid: PidConfig {
            kp: 2.0_f64,
            ki: 1.0,
            ..Default::default()
        },
        output_bounds: Range::new(-1.0, 1.0).unwrap(),
    })
    .anti_windup(AntiWindup::PartialIntegration)
    .feedforward(Ff::default())
    .output_slew(RateLimiterConfig {
        rise_rate: 1.0,
        fall_rate: 2.0,
    })
    .unwrap()
    .build()
    .unwrap();
    c.reset(0.0, 0.0, 0.0);
    c.set_target(2.0);
    let terms = c.update_with_terms(0.0, 0.5);
    assert_eq!(terms.proportional, 4.0);
    assert_eq!(terms.integral, 0.0);
    assert_eq!(terms.derivative, 0.0);
    assert_eq!(terms.feedforward, Some(0.25));
    assert_eq!(terms.unclamped_output, 4.25);
    assert_eq!(terms.output, 0.5);
    assert_eq!(terms.effective_bounds, Range::new(-1.0, 0.5).unwrap());
    c.set_target(0.0);
    let next = c.update_with_terms(0.0, 0.5);
    assert_eq!(next.effective_bounds, Range::new(-0.5, 1.0).unwrap());
    assert_eq!(next.output, 0.25);
    assert_eq!(c.feedforward().0, 2);
    let mut tightened = c.config();
    tightened.output_bounds = Range::new(2.5, 3.0).unwrap();
    c.configure(tightened).unwrap();
    let overridden = c.update_with_terms(0.0, 0.1);
    assert_eq!(overridden.effective_bounds, Range::new(2.5, 2.5).unwrap());
    assert_eq!(overridden.unclamped_output, 0.25);
    assert_eq!(overridden.output, 2.5);
}

macro_rules! equivalent_trajectory {
    ($name:ident, $scalar:ty) => {
        #[test]
        fn $name() {
            for mode in [AntiWindup::None, AntiWindup::PartialIntegration] {
                let c = Controller::builder(ControllerConfig {
                    pid: PidConfig {
                        kp: 1.7 as $scalar,
                        ki: 0.8,
                        kd: 0.13,
                        beta: 0.65,
                        gamma: 0.25,
                        tau_d: 0.08,
                    },
                    output_bounds: Range::new(-0.65, 0.7).unwrap(),
                })
                .anti_windup(mode)
                .profiler(TrapezoidalProfiler::new(TrapezoidalProfilerConfig::default()).unwrap())
                .feedforward(|r: ProfileReference<$scalar>, dt: $scalar| {
                    r.position * 0.2 + r.velocity * dt + r.acceleration * 0.01
                })
                .output_slew(RateLimiterConfig {
                    rise_rate: 1.0,
                    fall_rate: 2.0,
                })
                .unwrap()
                .build()
                .unwrap();
                let mut plain = c;
                let mut traced = c;
                plain.reset(0.4, 0.1, 0.0);
                traced.reset(0.4, 0.1, 0.0);
                for i in 0..2000 {
                    let t = i as $scalar;
                    let target = (0.013 * t).sin();
                    let measurement = (0.023 * t).cos();
                    let dt = 0.01 + 0.001 * (i % 7) as $scalar;
                    if i == 800 || i == 1200 {
                        let mut rc = plain.config();
                        rc.pid.ki = if i == 800 { 0.0 } else { 0.5 };
                        plain.configure(rc).unwrap();
                        traced.configure(rc).unwrap();
                    }
                    plain.set_target(target);
                    traced.set_target(target);
                    let expected = plain.update(measurement, dt);
                    let terms = traced.update_with_terms(measurement, dt);
                    assert_eq!(terms.output.to_bits(), expected.to_bits(), "step {i}");
                    assert_eq!(
                        terms.unclamped_output.to_bits(),
                        (((terms.proportional + terms.derivative) + terms.integral)
                            + terms.feedforward.unwrap())
                        .to_bits()
                    );
                    assert_eq!(
                        terms.output.to_bits(),
                        terms
                            .effective_bounds
                            .clamp(terms.unclamped_output)
                            .to_bits()
                    );
                    assert_eq!(traced.profiler().reference(), plain.profiler().reference());
                }
            }
        }
    };
}

equivalent_trajectory!(equivalent_f32, f32);
equivalent_trajectory!(equivalent_f64, f64);
