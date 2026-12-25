use pidstack::{
    AntiWindup, Controller, ControllerConfig, PidConfig, ProfileReference, Range,
    RateLimiterConfig, TrapezoidalProfiler, TrapezoidalProfilerConfig,
};

fn main() -> Result<(), pidstack::ConfigError> {
    let mut controller = Controller::builder(ControllerConfig {
        pid: PidConfig {
            kp: 2.0_f64,
            ki: 0.5,
            ..Default::default()
        },
        output_bounds: Range::new(-3.0, 3.0)?,
    })
    .anti_windup(AntiWindup::PartialIntegration)
    .profiler(TrapezoidalProfiler::new(TrapezoidalProfilerConfig {
        max_velocity: 1.0,
        max_acceleration: 2.0,
    })?)
    .feedforward(|r: ProfileReference<f64>, _dt| 0.5 * r.velocity + 0.1 * r.acceleration)
    .output_slew(RateLimiterConfig::symmetric(10.0))?
    .build()?;

    let mut position = 0.0;
    let dt = 0.01;
    controller.reset(0.0, position, 0.0);
    controller.set_target(2.0);
    println!("time,reference,position,command");
    for step in 1..=400 {
        let command = controller.update(position, dt);
        // Example first-order position plant; not a hardware driver.
        position += (command - position) * dt;
        println!(
            "{:.2},{:.6},{:.6},{:.6}",
            f64::from(step) * dt,
            controller.profiler().reference().position,
            position,
            command
        );
    }
    Ok(())
}
