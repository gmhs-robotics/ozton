{
  inputs = {
    nixpkgs.url = "github:NixOS/nixpkgs/nixos-unstable";
    flake-utils.url = "github:numtide/flake-utils";
    rust-overlay.url = "github:oxalica/rust-overlay";
  };

  outputs =
    {
      self,
      nixpkgs,
      flake-utils,
      rust-overlay,
      ...
    }:
    flake-utils.lib.eachSystem [ "x86_64-linux" "aarch64-linux" ] (
      system:
      let
        pkgs = import nixpkgs {
          inherit system;
          overlays = [ (import rust-overlay) ];
        };
        env = import ./nix/build-env.nix { inherit pkgs; };
      in
      {
        devShells.default = pkgs.mkShell {
          nativeBuildInputs = with pkgs; [
            pkg-config
            ripgrep
            cargo-release
            flatbuffers
            git
            env.rustToolchain
          ];
          buildInputs = env.replayLibraries ++ env.replayDevLibraries;
          shellHook = env.replayShellHook;
        };

        # User profile for the portable Linux Hub, including SteamOS desktop launches.
        packages.simulation-tools = pkgs.buildEnv {
          name = "ozton-simulation-tools";
          paths = [ env.rustToolchain pkgs.git pkgs.stdenv.cc pkgs.pkg-config ];
          pathsToLink = [ "/bin" ];
        };
        packages.default = import ./nix/ozton-hub.nix {
          inherit pkgs;
          inherit (env) rustToolchain replayLibraries replayDevLibraries replayPkgConfigPath;
        };
      }
    )
    // {
      nixosModules.default = import ./nix/nixos-module.nix self;
    };
}
