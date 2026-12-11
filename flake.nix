{
  inputs = {
    nixpkgs.url = "github:NixOS/nixpkgs/nixos-unstable";

    flake-utils.url = "github:numtide/flake-utils";
    cargo-v5 = {
      url = "github:gmhs-robotics/cargo-v5/main";
      flake = false;
    };
    vex-v5-serial = {
      url = "github:vexide/vex-v5-serial";
      flake = false;
    };
    rust-overlay.url = "github:oxalica/rust-overlay";
  };

  outputs =
    {
      nixpkgs,
      flake-utils,
      cargo-v5,
      vex-v5-serial,
      rust-overlay,
      ...
    }:
    (flake-utils.lib.eachDefaultSystem (
      system:
      let
        pkgs = import nixpkgs {
          inherit system;
          overlays = [ (import rust-overlay) ];
        };
        # cargo-v5 expects vex-v5-serial in a sibling checkout.
        cargoV5 = pkgs.rustPlatform.buildRustPackage {
          pname = "cargo-v5";
          inherit ((builtins.fromTOML (builtins.readFile "${cargo-v5}/Cargo.toml")).package) version;
          src = pkgs.runCommand "cargo-v5-source" { } ''
            mkdir -p "$out"
            cp -R ${cargo-v5} "$out/cargo-v5"
            cp -R ${vex-v5-serial} "$out/vex-v5-serial"
          '';
          cargoRoot = "cargo-v5";
          buildAndTestSubdir = "cargo-v5";
          cargoLock.lockFile = "${cargo-v5}/Cargo.lock";
          buildFeatures = [ "field-control" ];
          nativeBuildInputs = [ pkgs.pkg-config ];
          buildInputs = [ pkgs.udev ];
        };
        rustToolchain = pkgs.rust-bin.fromRustupToolchainFile ./rust-toolchain.toml;
        devRust = rustToolchain;
        hubLauncher = pkgs.writeShellApplication {
          name = "ozton-hub";
          runtimeInputs = [ pkgs.nix pkgs.git ];
          text = ''
            root="$(git rev-parse --show-toplevel 2>/dev/null || pwd)"
            if [ ! -f "$root/tools/log-replay/Cargo.toml" ]; then
              echo "Run nix run .#hub from the Ozton checkout." >&2
              exit 1
            fi
            cd "$root"
            exec nix develop .#hub -c cargo run --release --manifest-path tools/log-replay/Cargo.toml --features gui --bin ozton-replay -- "$@"
          '' ;
        };

        # Miniquad loads these at runtime via dlopen, not via Cargo's linker.
        replayLibraries = pkgs.lib.optionals pkgs.stdenv.isLinux (with pkgs; [
          (pkgs.libx11 or pkgs.xorg.libX11)
          (pkgs.libxi or pkgs.xorg.libXi)
          (pkgs.libxcursor or pkgs.xorg.libXcursor)
          (pkgs.libxrandr or pkgs.xorg.libXrandr)
          (pkgs.libxext or pkgs.xorg.libXext)
          (pkgs.libxinerama or pkgs.xorg.libXinerama)
          (pkgs.libxfixes or pkgs.xorg.libXfixes)
          libglvnd
          wayland
          dbus
          libxkbcommon
          libdecor
          alsa-lib
        ]);
        # rfd's XDG portal backend links to wayland-client at build time.
        # Keep development outputs on the host library side of the shell.
        replayDevLibraries = pkgs.lib.optionals pkgs.stdenv.isLinux (map pkgs.lib.getDev [
          pkgs.wayland
          pkgs.libxkbcommon
          pkgs.dbus
          pkgs.libglvnd
          pkgs.udev
        ]);
        replayPkgConfigPath = pkgs.lib.makeSearchPath "lib/pkgconfig" replayDevLibraries;
        replayShellHook = pkgs.lib.optionalString pkgs.stdenv.isLinux ''
          # Explicitly expose .pc files, including when entering from a nested shell.
          export PKG_CONFIG_PATH="${replayPkgConfigPath}''${PKG_CONFIG_PATH:+:$PKG_CONFIG_PATH}"
          # Prefer the host GPU driver (including AMD/NVIDIA on NixOS).
          export LD_LIBRARY_PATH="${pkgs.lib.makeLibraryPath replayLibraries}''${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
          if [ -d /run/opengl-driver/lib ]; then
            export LD_LIBRARY_PATH="/run/opengl-driver/lib:$LD_LIBRARY_PATH"
          fi
        '';
      in
      {
        apps.hub = {
          type = "app";
          program = "${hubLauncher}/bin/ozton-hub";
        };
        apps.default = { type = "app"; program = "${hubLauncher}/bin/ozton-hub"; };
        devShells.default = pkgs.mkShell {
          nativeBuildInputs = [ pkgs.pkg-config ];
          buildInputs = [
            pkgs.ripgrep
            pkgs.cargo-release
            cargoV5
            devRust
          ] ++ replayLibraries ++ replayDevLibraries;
          shellHook = replayShellHook;
        };

        # Desktop IDE also builds and deploys firmware.
        devShells.hub = pkgs.mkShell {
          nativeBuildInputs = [ devRust pkgs.pkg-config ];
          buildInputs = [ cargoV5 pkgs.git ] ++ replayLibraries ++ replayDevLibraries;
          shellHook = replayShellHook;
        };
        devShells.replay = pkgs.mkShell {
          nativeBuildInputs = [ devRust pkgs.pkg-config ];
          buildInputs = replayLibraries ++ replayDevLibraries;
          shellHook = replayShellHook;
        };
      }
    ));
}
