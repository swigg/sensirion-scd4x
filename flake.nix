{
  description = "sensirion-scd4x dev shell (no_std SCD40/SCD41/SCD43 CO2 driver)";

  inputs.nixpkgs.url = "github:NixOS/nixpkgs/nixos-unstable";

  outputs =
    { self, nixpkgs }:
    let
      systems = [
        "x86_64-linux"
        "aarch64-linux"
      ];
      forEachSystem = f: nixpkgs.lib.genAttrs systems (system: f nixpkgs.legacyPackages.${system});
    in
    {
      devShells = forEachSystem (pkgs: {
        default = pkgs.mkShell {
          # The Rust toolchain itself comes from rustup, not nixpkgs, so the
          # stable pin in rust-toolchain.toml is what selects the compiler and
          # pulls in the clippy/rustfmt components and the
          # thumbv7em-none-eabihf target that CI's no_std build needs.
          #
          # Unlike the other crates in this family, the default feature set
          # here pulls in `measurements`, whose `libm` has a build script, so
          # a host C compiler does have to be on PATH. The plain stdenv that
          # mkShell brings supplies it; nothing else native is needed, since
          # the bare-metal target only ever gets `cargo build` on a lib crate
          # and so never reaches the link step.
          packages = with pkgs; [
            rustup

            # Runs .github/workflows/rust_ci.yaml locally, which is what the
            # devcontainer this shell replaces kept `act` around for. It drives
            # a Docker daemon, so it only works where one is reachable;
            # otherwise it is an unused binary on PATH.
            act

            # The supply-chain check CI runs; see deny.toml. Keeping it here
            # means `cargo deny check` is reproducible outside CI too.
            cargo-deny
          ];
        };
      });
    };
}
