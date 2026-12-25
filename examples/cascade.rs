use pidstack::{AntiWindup, Controller, ControllerConfig, Pid, PidConfig, Range};

fn main() -> Result<(), pidstack::ConfigError> {
    let mut position_loop = Controller::new(ControllerConfig {
        pid: PidConfig {
            kp: 2.0_f64,
            ..Default::default()
        },
        output_bounds: Range::new(-1.0, 1.0)?,
    })?;
    let mut velocity_loop = Pid::with_anti_windup(
        PidConfig {
            kp: 3.0_f64,
            ki: 5.0,
            ..Default::default()
        },
        AntiWindup::PartialIntegration,
    )?;
    let bounds = Range::new(-2.0, 2.0)?;
    let (mut position, mut velocity) = (0.0, 0.0);
    let dt = 0.01;
    position_loop.reset(0.0, position, 0.0);
    velocity_loop.reset(0.0, velocity);
    position_loop.set_target(1.0);
    println!("time,position,velocity,velocity_target,command");
    let mut velocity_target = 0.0;
    for step in 0..500 {
        // Outer loop runs at 20 Hz; inner loop runs at 100 Hz.
        // Keep the last outer command between updates.
        if step % 5 == 0 {
            velocity_target = position_loop.update(position, 5.0 * dt);
        }
        let command = velocity_loop.update_bounded(velocity_target, velocity, dt, bounds);
        velocity += dt * (command - velocity);
        position += dt * velocity;
        assert!(bounds.lower() <= command && command <= bounds.upper());
        println!(
            "{:.2},{position:.4},{velocity:.4},{velocity_target:.4},{command:.4}",
            f64::from(step) * dt
        );
    }
    assert!((position - 1.0).abs() < 0.01);
    assert!(velocity.abs() < 0.01);
    Ok(())
}
