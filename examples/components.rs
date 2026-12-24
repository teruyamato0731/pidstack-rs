use pidstack::{Differentiator, LowPassFilter, RateLimiter, RateLimiterConfig};

fn main() {
    let mut filter = LowPassFilter::new(0.1_f64).unwrap();
    let mut derivative = Differentiator::new(0.05).unwrap();
    let mut limiter = RateLimiter::new(RateLimiterConfig::symmetric(2.0)).unwrap();

    let dt = 0.01;
    let smoothed = filter.update(1.5, dt);
    let slope = derivative.update(smoothed, dt);
    let limited = limiter.update(smoothed, dt);
    println!("smoothed={smoothed}, derivative={slope}, limited={limited}");
}
