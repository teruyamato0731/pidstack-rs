# Examples

Run the [basic components](components.rs) example with:

```sh
cargo run --locked --example components
```

It demonstrates the low-pass filter, filtered differentiator and rate limiter.

Run the [PID controller](pid.rs) example with:

```sh
cargo run --locked --example pid
```

It demonstrates a bounded PID with partial integration and a first-order plant.

Run the [analytic trapezoidal profile](trapezoidal_profile.rs) with:

```sh
cargo run --locked --example trapezoidal_profile
```

It prints position, velocity and acceleration samples as CSV.

Run the [composed Controller](controller.rs) with:

```sh
cargo run --locked --example controller
```

It combines typed feedforward, analytic profiling, amplitude and slew limits,
and partial integration in a single control loop and prints CSV samples.
