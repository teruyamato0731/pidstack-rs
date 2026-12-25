use pidstack::{AntiWindup, Controller, ControllerConfig, PidConfig, Range, RateLimiterConfig};

fn main() -> Result<(), pidstack::ConfigError> {
    let mut controller = Controller::builder(ControllerConfig {
        pid: PidConfig {
            kp: 2.0_f64,
            ki: 0.5,
            ..Default::default()
        },
        output_bounds: Range::new(-1.0, 1.0)?,
    })
    .anti_windup(AntiWindup::PartialIntegration)
    .feedforward(|target: f64, _dt| 0.1 * target)
    .output_slew(RateLimiterConfig::symmetric(2.0))?
    .build()?;
    controller.reset(0.0, 0.0, 0.0);
    controller.set_target(1.0);
    let dt = 0.1;
    let mut measurement = 0.0;
    let mut previous_command = 0.0;
    for _ in 0..20 {
        let command = controller.update(measurement, dt);
        assert!((-1.0..=1.0).contains(&command));
        assert!((command - previous_command).abs() <= 2.0 * dt + 1e-12);
        previous_command = command;
        println!("{measurement:.4},{command:.4}");
        measurement += dt * (command - measurement);
    }
    Ok(())
}
