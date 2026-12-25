use pidstack::{ConfigError, ProfileReference, TrapezoidalProfiler, TrapezoidalProfilerConfig};

macro_rules! check_profile {
    ($name:ident, $t:ty, $tol:expr) => {
        #[test]
        fn $name() {
            let mut p =
                TrapezoidalProfiler::<$t>::new(TrapezoidalProfilerConfig::default()).unwrap();
            let check = |r: ProfileReference<$t>, expected: [$t; 3]| {
                for (actual, reference) in [r.position, r.velocity, r.acceleration]
                    .into_iter()
                    .zip(expected)
                {
                    assert!(
                        (actual - reference).abs() <= $tol,
                        "{actual} != {reference}"
                    );
                }
            };
            for expected in [
                [0.125, 0.5, 1.0],
                [0.5, 1.0, 0.0],
                [1.0, 1.0, 0.0],
                [1.5, 1.0, -1.0],
                [1.875, 0.5, -1.0],
                [2.0, 0.0, 0.0],
            ] {
                check(p.update(2.0, 0.5), expected);
            }
            assert_eq!(
                p.update(2.0, 100.0),
                ProfileReference {
                    position: 2.0,
                    velocity: 0.0,
                    acceleration: 0.0
                }
            );
            p.configure(TrapezoidalProfilerConfig {
                max_velocity: 2.0,
                max_acceleration: 1.0,
            })
            .unwrap();
            p.reset(0.0, 0.0);
            check(p.update(-1.0, 0.5), [-0.125, -0.5, -1.0]);
            check(p.update(-1.0, 0.5), [-0.5, -1.0, 1.0]);
            check(p.update(-1.0, 10.0), [-1.0, 0.0, 0.0]);
            p.reset(0.0, 1.0);
            check(p.update(0.5, 0.25), [0.21875, 0.75, -1.0]);
            check(p.update(0.5, 0.75), [0.5, 0.0, 0.0]);
            p.reset(0.0, 1.0);
            check(p.update(0.125, 1.0), [0.5, 0.0, -1.0]);
            check(p.update(0.125, 0.25), [0.46875, -0.25, -1.0]);
            check(p.update(0.125, 4.0), [0.125, 0.0, 0.0]);
            p.reset(0.0, -1.0);
            check(p.update(1.0, 0.5), [-0.375, -0.5, 1.0]);
            check(p.update(1.0, 5.0), [1.0, 0.0, 0.0]);
            p.reset(0.0, 0.0);
            p.configure(TrapezoidalProfilerConfig::default()).unwrap();
            check(p.update(3.0, 1.0), [0.5, 1.0, 0.0]);
            let before = p.reference();
            assert_eq!(
                p.configure(TrapezoidalProfilerConfig {
                    max_velocity: 0.5,
                    max_acceleration: 1.0
                }),
                Err(ConfigError::InvalidProfile)
            );
            assert_eq!(p.reference(), before);
            assert_eq!(p.config(), TrapezoidalProfilerConfig::default());
            check(p.update(-1.0, 0.25), [0.71875, 0.75, -1.0]);
            p.configure(TrapezoidalProfilerConfig {
                max_velocity: 2.0,
                max_acceleration: 2.0,
            })
            .unwrap();
            check(p.update(-1.0, 0.125), [0.796875, 0.5, -2.0]);
            check(p.update(-1.0, 5.0), [-1.0, 0.0, 0.0]);
            p.reset(2.0, 0.0);
            check(p.update(2.0, 1.0), [2.0, 0.0, 0.0]);
            for invalid in [0.0, -1.0, <$t>::NAN, <$t>::INFINITY] {
                assert!(
                    TrapezoidalProfiler::new(TrapezoidalProfilerConfig {
                        max_velocity: invalid,
                        max_acceleration: 1.0
                    })
                    .is_err()
                );
                assert!(
                    TrapezoidalProfiler::new(TrapezoidalProfilerConfig {
                        max_velocity: 1.0,
                        max_acceleration: invalid
                    })
                    .is_err()
                );
            }
        }
    };
}
check_profile!(exact_cases_f32, f32, 1e-6);
check_profile!(exact_cases_f64, f64, 1e-13);

// Independent reference: solve the displacement equation for peak speed by
// bisection, then integrate the constant-acceleration phases forward.
fn oracle(x: f64, v: f64, goal: f64, limit: f64, a: f64, t: f64) -> [f64; 3] {
    let d = goal - x;
    let brake = (v * v / (2.0 * a)).copysign(v);
    let s = if d < brake || (d == brake && v < 0.0) {
        -1.0
    } else {
        1.0
    };
    let u = s * v;
    let distance = s * d;
    let required = |p: f64| ((p - u) * (p + u) + p * p) / (2.0 * a);
    let mut low = u.max(0.0);
    let mut high = limit;
    if required(limit) > distance {
        for _ in 0..64 {
            let mid = (low + high) * 0.5;
            if required(mid) < distance {
                low = mid;
            } else {
                high = mid;
            }
        }
    }
    let peak = high;
    let cruise = if peak > 0.0 {
        ((distance - required(peak)) / peak).max(0.0)
    } else {
        0.0
    };
    let t1 = (peak - u) / a;
    let t3 = peak / a;
    if t >= t1 + cruise + t3 {
        return [goal, 0.0, 0.0];
    }
    let first = t.min(t1);
    let mut pos = u * first + 0.5 * a * first * first;
    if t < t1 {
        return [x + s * pos, s * (u + a * first), s * a];
    }
    let second = (t - first).min(cruise);
    pos += peak * second;
    if t < t1 + cruise {
        return [x + s * pos, s * peak, 0.0];
    }
    let third = t - first - second;
    pos += peak * third - 0.5 * a * third * third;
    [x + s * pos, s * (peak - a * third), -s * a]
}

fn rng(state: &mut u64) -> f64 {
    *state = state.wrapping_mul(6364136223846793005).wrapping_add(1);
    (*state >> 32) as f64 / u32::MAX as f64
}

macro_rules! random_cases {
    ($name:ident, $t:ty, $tol:expr) => {
        #[test]
        fn $name() {
            let mut seed = 20261225;
            for _ in 0..1000 {
                let x = (10.0 * rng(&mut seed) - 5.0) as $t;
                let goal = (10.0 * rng(&mut seed) - 5.0) as $t;
                let limit = (0.25 + 2.75 * rng(&mut seed)) as $t;
                let a = (0.25 + 2.75 * rng(&mut seed)) as $t;
                let v = ((2.0 * rng(&mut seed) - 1.0) as $t) * limit;
                let mut p = TrapezoidalProfiler::new(TrapezoidalProfilerConfig {
                    max_velocity: limit,
                    max_acceleration: a,
                })
                .unwrap();
                p.reset(x, v);
                let mut elapsed = 0.0_f64;
                let mut prev = v;
                for _ in 0..12 {
                    let dt = (0.01 + 0.39 * rng(&mut seed)) as $t;
                    elapsed += f64::from(dt);
                    let r = p.update(goal, dt);
                    let expected = oracle(
                        f64::from(x),
                        f64::from(v),
                        f64::from(goal),
                        f64::from(limit),
                        f64::from(a),
                        elapsed,
                    );
                    for (actual, reference) in [r.position, r.velocity, r.acceleration]
                        .into_iter()
                        .map(f64::from)
                        .zip(expected)
                    {
                        assert!(
                            (actual - reference).abs() <= $tol * reference.abs().max(1.0),
                            "{actual} != {reference}, elapsed {elapsed}"
                        );
                    }
                    assert!(r.velocity.abs() <= limit);
                    assert!(
                        f64::from((r.velocity - prev).abs())
                            <= f64::from(a) * f64::from(dt) + $tol * 10.0
                    );
                    prev = r.velocity;
                }
                assert_eq!(
                    p.update(goal, 100.0),
                    ProfileReference {
                        position: goal,
                        velocity: 0.0,
                        acceleration: 0.0
                    }
                );
            }
        }
    };
}
random_cases!(random_f32, f32, 8e-5);
random_cases!(random_f64, f64, 1e-12);

#[test]
fn compensated_time_f32() {
    let mut p = TrapezoidalProfiler::new(TrapezoidalProfilerConfig {
        max_velocity: 3.0_f32,
        max_acceleration: 2.0,
    })
    .unwrap();
    let dt = 0.001_f32;
    for _ in 0..100_000 {
        p.update(1000.0, dt);
    }
    let r = p.reference();
    let elapsed = 100_000.0 * f64::from(dt);
    assert!((f64::from(r.position) - 3.0 * (elapsed - 0.75)).abs() < 1e-4);
    let expected = ((1000.0 / 3.0 + 1.5) / f64::from(dt)).ceil() as usize;
    let mut count = 100_000;
    while count < expected + 2 {
        count += 1;
        let r = p.update(1000.0, dt);
        if r.position == 1000.0 && r.velocity == 0.0 {
            break;
        }
    }
    assert!(count.abs_diff(expected) <= 1);
    assert_eq!(
        p.reference(),
        ProfileReference {
            position: 1000.0,
            velocity: 0.0,
            acceleration: 0.0
        }
    );
    p.reset(0.0, 0.0);
    assert_eq!(
        p.update(1.0, 0.5),
        ProfileReference {
            position: 0.25,
            velocity: 1.0,
            acceleration: 2.0
        }
    );
}

#[test]
fn cpp_reference() {
    let mut p32 = TrapezoidalProfiler::new(TrapezoidalProfilerConfig {
        max_velocity: 1.8_f32,
        max_acceleration: 0.9,
    })
    .unwrap();
    let mut p64 = TrapezoidalProfiler::new(TrapezoidalProfilerConfig {
        max_velocity: 1.8_f64,
        max_acceleration: 0.9,
    })
    .unwrap();
    p32.reset(-0.4, 0.7);
    p64.reset(-0.4, 0.7);
    let goals = [
        2.5, 2.5, 2.5, -0.3, -0.3, -0.3, 0.1, 0.1, 2.0, 2.0, 2.0, 2.0,
    ];
    let dt = [
        0.03, 0.17, 0.2, 0.55, 0.1, 1.5, 0.03, 0.7, 0.2, 0.66, 1.4, 10.0,
    ];
    let rows: Vec<_> = include_str!("reference/trapezoidal_profiler.csv")
        .lines()
        .collect();
    assert_eq!(rows.len(), 24);
    for (index, line) in rows.into_iter().enumerate() {
        let fields: Vec<_> = line.split(',').collect();
        assert_eq!(fields.len(), 5);
        let i = index % 12;
        assert_eq!(fields[1].parse::<usize>().unwrap(), i);
        let (actual, tol) = if index < 12 {
            assert_eq!(fields[0], "32");
            if i == 8 {
                p32.configure(TrapezoidalProfilerConfig {
                    max_velocity: 2.4,
                    max_acceleration: 1.3,
                })
                .unwrap();
            }
            let r = p32.update(goals[i] as f32, dt[i] as f32);
            (
                [
                    f64::from(r.position),
                    f64::from(r.velocity),
                    f64::from(r.acceleration),
                ],
                2e-6,
            )
        } else {
            assert_eq!(fields[0], "64");
            if i == 8 {
                p64.configure(TrapezoidalProfilerConfig {
                    max_velocity: 2.4,
                    max_acceleration: 1.3,
                })
                .unwrap();
            }
            let r = p64.update(goals[i], dt[i]);
            ([r.position, r.velocity, r.acceleration], 1e-13)
        };
        for (actual, reference) in actual.into_iter().zip(&fields[2..]) {
            let reference = reference.parse::<f64>().unwrap();
            assert!((actual - reference).abs() <= tol * reference.abs().max(1.0));
        }
    }
}

#[test]
fn rejected_retune_keeps_cached_plan() {
    let mut p = TrapezoidalProfiler::new(TrapezoidalProfilerConfig {
        max_velocity: 1.0_f64,
        max_acceleration: 1.0,
    })
    .unwrap();
    p.update(3.0, 1.25);
    let mut untouched = p;
    for config in [
        TrapezoidalProfilerConfig {
            max_velocity: 0.5,
            max_acceleration: 1.0,
        },
        TrapezoidalProfilerConfig {
            max_velocity: 2.0,
            max_acceleration: f64::NAN,
        },
    ] {
        assert_eq!(p.configure(config), Err(ConfigError::InvalidProfile));
        assert_eq!(p.config(), untouched.config());
        assert_eq!(p.reference(), untouched.reference());
        assert_eq!(p.update(3.0, 0.37), untouched.update(3.0, 0.37));
    }
}
