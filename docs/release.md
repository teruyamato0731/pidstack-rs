# Release

[Documentation](README.md)

Use a clean, reviewed main checkout with successful CI. The version in
`Cargo.toml` must match the release tag (for example, `0.1.0` and `v0.1.0`).
Update the installation examples when changing the version.

## Prepare and verify

```sh
cargo publish --locked --dry-run
```

Review the packaged files and release notes. Dry-run builds the crate package
but does not publish it.

## Publish

The maintainer must be authenticated to crates.io with an authorized API
token. Follow the [Cargo publishing guide](https://doc.rust-lang.org/cargo/reference/publishing.html);
do not commit or share tokens.

```sh
cargo publish --locked
```

Confirm the exact published version on [crates.io](https://crates.io/crates/pidstack)
and build a fresh consumer using that version. Check the generated API
documentation on [docs.rs](https://docs.rs/pidstack); its build may be queued.

Create the annotated Git tag at the commit from which the crate was published
and publish the corresponding [GitHub release](https://github.com/teruyamato0731/pidstack-rs/releases).
No publication is performed by CI.
