use pidstack::{
    AntiWindup, ConfigError, Controller, ControllerConfig, Feedforward, Pid, PidConfig,
    ProfileReference, Range, RateLimiterConfig, TrapezoidalProfiler, TrapezoidalProfilerConfig,
};

fn config() -> ControllerConfig<f64> {
    ControllerConfig {
        pid: PidConfig {
            kp: 1.3,
            ki: 0.4,
            kd: 0.2,
            beta: 0.7,
            gamma: 0.3,
            tau_d: 0.05,
        },
        output_bounds: Range::new(-0.8, 1.2).unwrap(),
    }
}

#[test]
fn direct_matches_standalone_pid() {
    let cfg = config();
    let mut controller = Controller::builder(cfg)
        .anti_windup(AntiWindup::PartialIntegration)
        .build()
        .unwrap();
    let mut pid = Pid::with_anti_windup(cfg.pid, AntiWindup::PartialIntegration).unwrap();
    controller.reset(0.4, 0.1, 0.0);
    pid.reset(0.4, 0.1);
    for i in 0..1000 {
        let t = f64::from(i);
        let target = (0.013 * t).sin();
        let measurement = (0.023 * t).cos();
        let dt = 0.01 + 0.001 * f64::from(i % 7);
        controller.set_target(target);
        let actual = controller.update(measurement, dt);
        let expected = pid.update_bounded(target, measurement, dt, cfg.output_bounds);
        assert_eq!(actual.to_bits(), expected.to_bits());
    }
}

#[test]
fn total_command_antiwindup_and_stateful_ff() {
    #[derive(Default)]
    struct Ff {
        bias: f64,
        count: usize,
        reset_reference: f64,
    }
    impl Feedforward<f64, f64> for Ff {
        fn update(&mut self, _: f64, _: f64) -> f64 {
            self.count += 1;
            self.bias
        }
        fn reset(&mut self, reference: f64) {
            self.count = 0;
            self.reset_reference = reference;
        }
    }
    let mut c = Controller::builder(ControllerConfig {
        pid: PidConfig {
            ki: 1.0,
            ..Default::default()
        },
        output_bounds: Range::new(-1.0, 1.0).unwrap(),
    })
    .anti_windup(AntiWindup::PartialIntegration)
    .feedforward(Ff {
        bias: 0.75,
        ..Default::default()
    })
    .build()
    .unwrap();
    c.reset(1.0, 0.0, 0.0);
    assert_eq!(c.feedforward().reset_reference, 1.0);
    assert_eq!(c.update(0.0, 1.0), 1.0);
    c.feedforward_mut().bias = 0.0;
    c.set_target(0.0);
    assert_eq!(c.update(0.0, 1.0), 0.25);
    c.set_target(-1.0);
    assert_eq!(c.update(0.0, 1.0), -0.75);
    assert_eq!(c.feedforward().count, 3);
}

#[test]
fn amplitude_priority_over_slew_and_history() {
    let mut c = Controller::builder(ControllerConfig {
        pid: PidConfig {
            kp: 1.0_f64,
            ..Default::default()
        },
        output_bounds: Range::new(-10.0, 10.0).unwrap(),
    })
    .output_slew(RateLimiterConfig {
        rise_rate: 1.0,
        fall_rate: 2.0,
    })
    .unwrap()
    .build()
    .unwrap();
    c.reset(3.0, 0.0, 0.0);
    assert_eq!(c.update(0.0, 1.0), 1.0);
    let mut tightened = c.config();
    tightened.output_bounds = Range::new(2.5, 3.0).unwrap();
    c.configure(tightened).unwrap();
    assert_eq!(c.update(0.0, 0.1), 2.5);
    let mut widened = c.config();
    widened.output_bounds = Range::new(-10.0, 10.0).unwrap();
    c.configure(widened).unwrap();
    assert!((c.update(0.0, 0.1) - 2.6).abs() < 1e-12);
    c.set_target(-3.0);
    assert!((c.update(0.0, 0.1) - 2.4).abs() < 1e-12);
    assert_eq!(
        c.configure_output_slew(RateLimiterConfig {
            rise_rate: -1.0,
            fall_rate: 1.0
        }),
        Err(ConfigError::InvalidRate)
    );
    assert_eq!(
        c.output_slew_config(),
        RateLimiterConfig {
            rise_rate: 1.0,
            fall_rate: 2.0
        }
    );
    let before = c.config();
    let mut bad = before;
    bad.pid.kp = f64::NAN;
    bad.output_bounds = Range::new(0.0, 0.0).unwrap();
    assert_eq!(c.configure(bad), Err(ConfigError::InvalidPid));
    assert_eq!(c.config(), before);
}

#[test]
fn typed_profiled_feedforward_and_reset() {
    #[derive(Default)]
    struct Ff {
        previous: ProfileReference<f64>,
        samples: usize,
    }
    impl Feedforward<f64, ProfileReference<f64>> for Ff {
        fn update(&mut self, r: ProfileReference<f64>, _: f64) -> f64 {
            self.previous = r;
            self.samples += 1;
            3.0 * r.velocity + 4.0 * r.acceleration
        }
        fn reset(&mut self, r: ProfileReference<f64>) {
            self.previous = r;
            self.samples = 0;
        }
    }
    let profiler = TrapezoidalProfiler::new(TrapezoidalProfilerConfig::default()).unwrap();
    let mut c = Controller::builder(ControllerConfig {
        pid: PidConfig {
            kp: 2.0,
            ..Default::default()
        },
        ..Default::default()
    })
    .profiler(profiler)
    .feedforward(Ff::default())
    .build()
    .unwrap();
    c.reset(2.0, 0.0, 0.0);
    assert_eq!(c.update(0.0, 0.5), 5.75);
    assert_eq!(c.profiler().reference(), c.feedforward().previous);
    assert_eq!(c.update(0.0, 0.5), 4.0);
    assert_eq!(c.feedforward().samples, 2);
    c.reset_with_reference_velocity(1.0, 0.2, 0.0, 0.3);
    let seeded = ProfileReference {
        position: 0.2,
        velocity: 0.3,
        acceleration: 0.0,
    };
    assert_eq!(c.profiler().reference(), seeded);
    assert_eq!(c.feedforward().previous, seeded);
    assert_eq!(c.feedforward().samples, 0);
}

#[test]
fn closure_feedforward_and_disabled_components() {
    let mut c = Controller::builder(ControllerConfig::<f32>::default())
        .feedforward(|target: f32, dt: f32| target * dt)
        .build()
        .unwrap();
    c.reset(2.0, 0.0, 0.0);
    assert_eq!(c.update(0.0, 0.25), 0.5);
    // Disabled components occupy no memory in the concrete controller.
    assert_eq!(
        core::mem::size_of::<Controller<f32>>(),
        core::mem::size_of::<Pid<f32>>()
            + core::mem::size_of::<Range<f32>>()
            + core::mem::size_of::<f32>()
    );
}

#[test]
fn invalid_builder_configuration() {
    let mut invalid = ControllerConfig::<f64>::default();
    invalid.pid.kp = f64::INFINITY;
    assert!(matches!(
        Controller::new(invalid),
        Err(ConfigError::InvalidPid)
    ));
    assert!(matches!(
        Controller::builder(ControllerConfig::<f64>::default())
            .output_slew(RateLimiterConfig::symmetric(-1.0)),
        Err(ConfigError::InvalidRate)
    ));
}

macro_rules! cpp_reference {
    ($name:ident, $t:ty, $bits:expr, $tol:expr) => {
        #[test]
        fn $name() {
            let mut cfg = ControllerConfig {
                pid: PidConfig {
                    kp: 1.3 as $t,
                    ki: 0.4 as $t,
                    kd: 0.2 as $t,
                    beta: 0.7 as $t,
                    gamma: 0.3 as $t,
                    tau_d: 0.05 as $t,
                },
                output_bounds: Range::new(-0.8 as $t, 1.2 as $t).unwrap(),
            };
            let mut c = Controller::builder(cfg)
                .anti_windup(AntiWindup::PartialIntegration)
                .profiler(
                    TrapezoidalProfiler::new(TrapezoidalProfilerConfig {
                        max_velocity: 1.8 as $t,
                        max_acceleration: 0.9 as $t,
                    })
                    .unwrap(),
                )
                .feedforward(|r: ProfileReference<$t>, _| {
                    0.4 as $t * r.velocity + 0.1 as $t * r.acceleration
                })
                .output_slew(RateLimiterConfig {
                    rise_rate: 1.1 as $t,
                    fall_rate: 1.7 as $t,
                })
                .unwrap()
                .build()
                .unwrap();
            c.reset_with_reference_velocity(2.5 as $t, -0.4 as $t, 0.0, 0.7 as $t);
            let goals = [
                2.5, 2.5, 2.5, -0.3, -0.3, -0.3, 0.1, 0.1, 2.0, 2.0, 2.0, 2.0,
            ];
            let dt = [
                0.03, 0.17, 0.2, 0.55, 0.1, 1.5, 0.03, 0.7, 0.2, 0.66, 1.4, 10.0,
            ];
            let measurement = [
                -0.3, -0.1, 0.0, 0.2, 0.25, 0.1, -0.1, -0.2, -0.15, 0.0, 0.8, 1.7,
            ];
            let rows: Vec<_> = include_str!("reference/controller.csv")
                .lines()
                .filter(|row| row.starts_with(concat!($bits, ",")))
                .collect();
            assert_eq!(rows.len(), 12);
            for (i, row) in rows.into_iter().enumerate() {
                if i == 8 {
                    cfg.output_bounds = Range::new(-0.5 as $t, 0.7 as $t).unwrap();
                    cfg.pid.ki = 0.2 as $t;
                    c.configure(cfg).unwrap();
                    c.configure_output_slew(RateLimiterConfig {
                        rise_rate: 1.4 as $t,
                        fall_rate: 2.2 as $t,
                    })
                    .unwrap();
                    c.profiler_mut()
                        .configure(TrapezoidalProfilerConfig {
                            max_velocity: 2.4 as $t,
                            max_acceleration: 1.3 as $t,
                        })
                        .unwrap();
                }
                c.set_target(goals[i] as $t);
                let u = c.update(measurement[i] as $t, dt[i] as $t);
                let r = c.profiler().reference();
                let fields: Vec<_> = row.split(',').collect();
                assert_eq!(fields[1].parse::<usize>().unwrap(), i);
                for (actual, expected) in [u, r.position, r.velocity, r.acceleration]
                    .into_iter()
                    .map(f64::from)
                    .zip(&fields[2..])
                {
                    let expected = expected.parse::<f64>().unwrap();
                    assert!(
                        (actual - expected).abs() <= $tol * expected.abs().max(1.0),
                        "step {i}: {actual} != {expected}"
                    );
                }
            }
        }
    };
}
cpp_reference!(cpp_controller_f32, f32, "32", 3e-6);
cpp_reference!(cpp_controller_f64, f64, "64", 1e-13);

#[test]
fn all_component_combinations() {
    let config = ControllerConfig {
        pid: PidConfig {
            kp: 1.0_f64,
            ..Default::default()
        },
        ..Default::default()
    };
    let profiler = TrapezoidalProfiler::new(TrapezoidalProfilerConfig::default()).unwrap();
    let rate = RateLimiterConfig::symmetric(0.1);
    let direct_ff = |r: f64, _: f64| r;
    let profile_ff = |r: ProfileReference<f64>, _: f64| r.velocity;
    macro_rules! run {
        ($builder:expr, $expected:expr) => {{
            let mut c = $builder.build().unwrap();
            c.reset(2.0, 0.0, 0.0);
            assert!((c.update(0.0, 0.5) - $expected).abs() < 1e-12);
        }};
    }
    run!(Controller::builder(config), 2.0);
    run!(Controller::builder(config).feedforward(direct_ff), 4.0);
    run!(Controller::builder(config).output_slew(rate).unwrap(), 0.05);
    run!(
        Controller::builder(config)
            .feedforward(direct_ff)
            .output_slew(rate)
            .unwrap(),
        0.05
    );
    run!(Controller::builder(config).profiler(profiler), 0.125);
    run!(
        Controller::builder(config)
            .profiler(profiler)
            .feedforward(profile_ff),
        0.625
    );
    run!(
        Controller::builder(config)
            .profiler(profiler)
            .output_slew(rate)
            .unwrap(),
        0.05
    );
    // Setting the feedforward type first is valid when the final reference matches.
    run!(
        Controller::builder(config)
            .feedforward(profile_ff)
            .profiler(profiler)
            .output_slew(rate)
            .unwrap(),
        0.05
    );
}
