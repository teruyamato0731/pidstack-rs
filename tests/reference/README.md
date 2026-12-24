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
