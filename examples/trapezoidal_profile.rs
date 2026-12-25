use pidstack::{TrapezoidalProfiler, TrapezoidalProfilerConfig};

fn main() {
    let mut profiler = TrapezoidalProfiler::new(TrapezoidalProfilerConfig {
        max_velocity: 1.0_f64,
        max_acceleration: 2.0,
    })
    .unwrap();
    profiler.reset(0.0, 0.0);
    let dt = 0.1;
    println!("time,position,velocity,acceleration");
    for i in 1..=50 {
        let r = profiler.update(3.0, dt);
        println!(
            "{:.2},{:.6},{:.6},{:.6}",
            f64::from(i) * dt,
            r.position,
            r.velocity,
            r.acceleration
        );
    }
}
