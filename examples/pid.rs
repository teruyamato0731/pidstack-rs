use pidstack::{AntiWindup, Pid, PidConfig, Range};

fn main() {
    let config = PidConfig {
        kp: 2.5_f64,
        ki: 1.2,
        kd: 0.05,
        gamma: 0.0, // Derivative on measurement, not on the reference.
        tau_d: 0.04,
        ..Default::default()
    };
    let mut pid = Pid::with_anti_windup(config, AntiWindup::PartialIntegration).unwrap();
    let bounds = Range::new(-2.0, 2.0).unwrap();
    let dt = 0.01;
    let time_constant = 0.2;
    let mut velocity = 0.0;
    pid.reset(0.0, velocity);

    // Illustrative first-order plant, not a hardware driver.
    println!("time,target,measurement,command");
    for step in 0..200 {
        let target = if step < 100 { 1.0 } else { -0.5 };
        let command = pid.update_bounded(target, velocity, dt, bounds);
        println!(
            "{:.3},{target:.3},{velocity:.5},{command:.5}",
            step as f64 * dt
        );
        velocity += dt * (command - velocity) / time_constant;
    }
}
