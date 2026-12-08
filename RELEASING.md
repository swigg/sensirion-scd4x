# Releasing

## Order matters

The crates are one family and must go out in dependency order:

1. `sensirion-core`
2. `sensirion-sht3x`, `sensirion-sgp4x` and `sensirion-scd4x`
   (independent of each other)

`Cargo.toml` here depends on the published `sensirion-core`, so this repo
builds against exactly what a downstream gets. A core release therefore has
to reach crates.io before the driver release that needs it: bump the
requirement here, confirm the drivers still build, then tag.

While a core version is unreleased, depend on it as
`{ version = "0.3.0", git = "...", rev = "..." }`. Local builds use the git
revision, but `cargo publish` emits only the `version`, so cargo refuses the
driver release until core's matching version is published — the ordering is
enforced rather than remembered. Drop the `git` and `rev` keys once it is.

## Steps

1. Make sure `develop` is green and `CHANGELOG.md` describes the release.
2. Confirm the version in `Cargo.toml` matches what the changelog claims. The
   release workflow checks this against the tag and refuses a mismatch, since
   a crates.io release cannot be replaced.
3. Run the checks locally — `nix develop` gives you the toolchain:

   ```
   cargo fmt --all -- --check
   cargo clippy --locked --workspace --all-targets --all-features -- -D warnings
   cargo clippy --locked --workspace --all-targets --no-default-features -- -D warnings
   cargo test --locked --workspace --all-features
   cargo deny --all-features check
   cargo publish --dry-run --locked
   ```

4. Tag and push. The tag must be `v` plus the manifest version:

   ```
   git tag -a v0.1.0 -m 'sensirion-scd4x 0.1.0'
   git push origin v0.1.0
   ```

5. `.github/workflows/release.yaml` runs the tests and publishes. It only
   fires on GitHub, deliberately: the Gitea mirror's Actions runner picks up
   the same workflow file, and both publishing would race for an upload that
   can only happen once. Pushing the tag to Gitea as well is harmless.

## Notes

- `cargo-semver-checks` has no baseline until the first release is on
  crates.io; the CI job skips itself until then.
- The MSRV in `rust-version` is checked by CI. Raising it is a minor-version
  change for a 0.x crate, so it belongs in the changelog.
- Both typestate dimensions are part of the public API. Moving a method
  between mode or variant impl blocks is a breaking change even though the
  method's own signature does not change, and `cargo-semver-checks` will not
  always say so — check the capability table in `README.md` still matches.
