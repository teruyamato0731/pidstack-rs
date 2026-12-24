use pidstack::{AntiWindup, ConfigError, Pid, PidConfig, Range};

#[test]
fn ordinary_and_weighted_pid() {
    let mut p = Pid::new(PidConfig {
        kp: 2.0_f64,
        ki: 0.5,
        kd: 0.25,
        ..Default::default()
    })
    .unwrap();
    p.reset(0.0, 0.0);
    assert_eq!(p.update(1.0, 0.0, 0.5), 2.75);
    let mut p = Pid::new(PidConfig {
        kp: 2.0_f64,
        ki: 0.5,
        kd: 0.25,
        beta: 0.0,
        gamma: 0.0,
        ..Default::default()
    })
    .unwrap();
    p.reset(0.0, 0.0);
    assert_eq!(p.update(1.0, 0.0, 0.5), 0.25);
}

#[test]
fn antiwindup_partial_and_unbounded() {
    let cfg = PidConfig {
        ki: 1.0_f32,
        ..Default::default()
    };
    let mut p = Pid::with_anti_windup(cfg, AntiWindup::PartialIntegration).unwrap();
    let bounds = Range::new(-1.0, 1.0).unwrap();
    assert_eq!(p.update_bounded(2.0, 0.0, 1.0, bounds), 1.0);
    assert_eq!(p.update(0.0, 0.0, 1.0), 1.0);
    assert_eq!(p.update_bounded(-0.5, 0.0, 1.0, bounds), 0.5);
    let mut p = Pid::new(cfg).unwrap();
    assert_eq!(p.update_bounded(2.0, 0.0, 1.0, bounds), 1.0);
    assert_eq!(p.update(0.0, 0.0, 1.0), 2.0);
}

#[test]
fn retuning_is_transactional_and_ki_zero_clears() {
    let cfg = PidConfig {
        ki: 1.0_f64,
        ..Default::default()
    };
    let mut p = Pid::new(cfg).unwrap();
    assert_eq!(p.update(2.0, 0.0, 0.5), 1.0);
    assert_eq!(
        p.configure(PidConfig {
            kp: f64::NAN,
            ..cfg
        }),
        Err(ConfigError::InvalidPid)
    );
    assert_eq!(p.config(), cfg);
    p.configure(PidConfig { ki: 5.0, ..cfg }).unwrap();
    assert_eq!(p.update(0.0, 0.0, 0.5), 1.0);
    p.configure(PidConfig { ki: 0.0, ..cfg }).unwrap();
    p.configure(cfg).unwrap();
    assert_eq!(p.update(0.0, 0.0, 1.0), 0.0);
}

#[test]
fn derivative_state_remains_when_gain_is_zero() {
    let cfg = PidConfig {
        gamma: 0.0_f64,
        tau_d: 1.0,
        ..Default::default()
    };
    let mut p = Pid::new(cfg).unwrap();
    p.reset(0.0, 0.0);
    assert_eq!(p.update(0.0, 2.0, 1.0), 0.0);
    p.configure(PidConfig { kd: 1.0, ..cfg }).unwrap();
    assert_eq!(p.update(0.0, 2.0, 1.0), -0.5);
}
