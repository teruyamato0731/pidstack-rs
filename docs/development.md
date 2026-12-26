# Development

[Documentation](README.md)

## Local environment

```sh
git clone https://github.com/teruyamato0731/pidstack-rs.git
cd pidstack-rs
```

The repository pins Rust 1.95.0 in [rust-toolchain.toml](../rust-toolchain.toml).
If using [mise](https://mise.jdx.dev/), the project configuration enables
Rust toolchain discovery from that file:

```sh
mise trust
mise install
```

Alternatively, install Rust through [rustup](https://rustup.rs/).

## Tests and documentation

```sh
cargo fmt --all -- --check
cargo clippy --locked --all-targets -- -D warnings
cargo test --locked --all-targets
cargo test --locked --doc
RUSTDOCFLAGS="-D warnings -D missing_docs" cargo doc --locked --no-deps --open
```

The user guides are shared Markdown files in `docs/` (and
`examples/README.md`), included by `src/guide.rs` for Rustdoc. Keep the
Markdown reference definitions valid on GitHub; the preceding Rustdoc
definitions resolve those links to the appropriate generated pages.
Use plain-text equations readable in both renderers. Runnable Rust snippets
are tested by `cargo test --doc`; no separate copies or math scripts are needed.

Run the [examples](../examples/README.md) individually to inspect control
responses; `cargo test --all-targets` compiles the example programs but does
not execute their main functions.

## Embedded and Wasm checks

```sh
rustup target add thumbv6m-none-eabi thumbv7em-none-eabihf wasm32-unknown-unknown
cargo check --locked --lib --target thumbv6m-none-eabi
cargo check --locked --lib --target thumbv7em-none-eabihf
cargo check --locked --lib --target wasm32-unknown-unknown
```

These are compile checks, not hardware benchmarks. See the
[numerical contract](numerical-contract.md) for supported arithmetic and
the [design guide](design.md) for cross-language reference tests.

The [CI workflow](../.github/workflows/ci.yml) also verifies the publishable
package without uploading it.
