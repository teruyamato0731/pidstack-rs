# Installation

[Documentation](README.md)

pidstack is a library, not an executable. It uses Rust 2024 and supports
`f32` / `f64` without the standard library or a heap allocator. The tested
toolchain is Rust 1.95.0; earlier versions are not supported at present.

## Add to a project

Install the published crate with Cargo:

```sh
cargo add pidstack@0.1.0
```

Or add the dependency manually to `Cargo.toml`:

```toml
[dependencies]
pidstack = "0.1.0"
```

See [crates.io](https://crates.io/crates/pidstack) and the [generated API documentation](https://docs.rs/pidstack). Alternatively, select a Git release tag directly:

```toml
[dependencies]
pidstack = { git = "https://github.com/teruyamato0731/pidstack-rs", tag = "v0.1.0" }
```

For reproducibility, specify a commit with `rev = "..."` and commit your
application's `Cargo.lock`. For a local checkout, replace the Git dependency
with `pidstack = { path = "../pidstack-rs" }`.

The crate uses the pure-Rust `libm` dependency for square root and fused
multiply-add. It does not require a C compiler, a C math library, or a
standard-library feature.

## Embedded and WebAssembly

Add the target of your application, for example:

```sh
rustup target add thumbv6m-none-eabi thumbv7em-none-eabihf wasm32-unknown-unknown
cargo check --locked --lib --target thumbv6m-none-eabi
cargo check --locked --lib --target thumbv7em-none-eabihf
cargo check --locked --lib --target wasm32-unknown-unknown
```

The checks above compile the library for the targets, not a firmware or
browser application. A firmware application provides its own runtime,
panic handler, hardware interface and control-loop timing. WebAssembly
bindings are outside this crate.

## Develop and verify

```sh
git clone https://github.com/teruyamato0731/pidstack-rs.git
cd pidstack-rs
cargo fmt --all -- --check
cargo clippy --locked --all-targets -- -D warnings
cargo test --locked --all-targets
cargo test --locked --doc
cargo doc --locked --no-deps --open
cargo run --locked --example controller
```

The repository pins the toolchain in [rust-toolchain.toml](../rust-toolchain.toml).
See [examples](../examples/) for runnable programs.
