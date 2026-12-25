# Cross-language reference data

The PID vectors in `src/pid.rs` use the published C++ v0.1.0 implementation.
Generate the 60 outputs (three modes, two floating-point types, ten updates) with
a checkout of that version:

```sh
git clone --branch v0.1.0 https://github.com/teruyamato0731/pidstack-cpp.git
g++ -std=c++20 -O2 -I pidstack-cpp/include tests/reference/pid.cpp -o /tmp/pid-reference
/tmp/pid-reference
```

These are behavioral reference vectors, compared with tolerances, not a claim
of bitwise-identical arithmetic on every platform. Normal Cargo tests do not
require a C++ compiler.

## Trapezoidal profiler

Generate the 24 reference samples (72 scalar values) using the released C++
implementation and the included generator:

```sh
g++ -std=c++20 -O2 -I/path/to/pidstack-cpp/include \
    tests/reference/trapezoidal_profiler.cpp -o /tmp/profile-reference
/tmp/profile-reference > tests/reference/trapezoidal_profiler.csv
```

The generator uses C++ v0.1.0 (4ccda47a96f038e15b9ce42cd67f5deb858a2f02).
Rows are scalar width, step index, position, velocity and acceleration. The
Rust test uses explicit tolerances and exercises retargeting and retuning.
Independent bisection-based checks also cover 24,000 sampled states across
1,000 randomly generated profiles per scalar type.

## Composed Controller

```sh
g++ -std=c++20 -O2 -I/path/to/pidstack-cpp/include \
    tests/reference/controller.cpp -o /tmp/controller-reference
/tmp/controller-reference > tests/reference/controller.csv
```

The generator uses C++ v0.1.0, the same commit as above. Rows contain scalar
width, step index, command and the three profile reference components. The
24 samples (96 scalar values) exercise coordinated profiling, typed
feedforward, asymmetric slew, amplitude bounds, partial integration,
retargeting, and retuning. The Rust comparison uses explicit tolerances.
