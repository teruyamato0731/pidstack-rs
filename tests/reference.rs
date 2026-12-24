//! Reference outputs generated using pidstack-cpp v0.1.0
//! (4ccda47a96f038e15b9ce42cd67f5deb858a2f02), C++20 host build.
//! Each row is (low-pass, differentiator, rate limiter) after one update.
use pidstack::{Differentiator, LowPassFilter, RateLimiter, RateLimiterConfig};

const INPUT: [f64; 6] = [0.2, 1.2, -0.5, 2.0, -1.0, 0.0];
const DT: [f64; 6] = [0.01, 0.1, 0.02, 0.5, 0.07, 0.001];
const EXPECTED_F64: [[f64; 3]; 6] = [
    [-0.345_454_545_454_545_46, 0.083_333_333_333_333_34, 0.27],
    [0.427_272_727_272_727_25, 6.694_444_444_444_444, 0.47],
    [0.272_727_272_727_272_76, -19.503_968_253_968_257, 0.41],
    [1.712_121_212_121_212_2, 2.772_366_522_366_521_5, 1.41],
    [0.595_365_418_894_830_6, -23.844_847_282_347_274, 1.2],
    [0.589_470_711_777_06, -3.769_458_119_948_309_3, 1.197],
];
const EXPECTED_F32: [[f64; 3]; 6] = [
    [
        -0.345_454_543_828_964_23,
        0.083_333_335_816_860_2,
        0.270_000_010_728_836_06,
    ],
    [
        0.427_272_737_026_214_6,
        6.694_444_656_372_07,
        0.470_000_028_610_229_5,
    ],
    [
        0.272_727_310_657_501_2,
        -19.503_969_192_504_883,
        0.410_000_026_226_043_7,
    ],
    [
        1.712_121_248_245_239_3,
        2.772_366_285_324_096_7,
        1.410_000_085_830_688_5,
    ],
    [
        0.595_365_464_687_347_4,
        -23.844_846_725_463_867,
        1.200_000_047_683_715_8,
    ],
    [
        0.589_470_744_132_995_6,
        -3.769_457_340_240_478_5,
        1.197_000_026_702_880_9,
    ],
];

fn check(actual: [f64; 3], expected: [f64; 3], tolerance: f64) {
    for (a, e) in actual.into_iter().zip(expected) {
        assert!((a - e).abs() <= tolerance * e.abs().max(1.0), "{a} != {e}");
    }
}

#[test]
fn cpp_reference_f64() {
    let mut f = LowPassFilter::new(0.1_f64).unwrap();
    let mut d = Differentiator::new(0.05).unwrap();
    let mut l = RateLimiter::new(RateLimiterConfig {
        rise_rate: 2.0,
        fall_rate: 3.0,
    })
    .unwrap();
    f.reset(-0.4);
    d.reset(0.2, 0.1);
    l.reset(0.3);
    for i in 0..INPUT.len() {
        check(
            [
                f.update(INPUT[i], DT[i]),
                d.update(INPUT[i], DT[i]),
                l.update(INPUT[i], DT[i]),
            ],
            EXPECTED_F64[i],
            3e-14,
        );
    }
}

#[test]
fn cpp_reference_f32() {
    let mut f = LowPassFilter::new(0.1_f32).unwrap();
    let mut d = Differentiator::new(0.05).unwrap();
    let mut l = RateLimiter::new(RateLimiterConfig {
        rise_rate: 2.0,
        fall_rate: 3.0,
    })
    .unwrap();
    f.reset(-0.4);
    d.reset(0.2, 0.1);
    l.reset(0.3);
    for i in 0..INPUT.len() {
        let x = INPUT[i] as f32;
        let dt = DT[i] as f32;
        check(
            [
                f.update(x, dt) as f64,
                d.update(x, dt) as f64,
                l.update(x, dt) as f64,
            ],
            EXPECTED_F32[i],
            2e-6,
        );
    }
}
