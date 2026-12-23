{
  inputs = {
    nixpkgs.url = "github:NixOS/nixpkgs/nixos-unstable";
    flake-utils.url = "github:numtide/flake-utils";
    rust-overlay.url = "github:oxalica/rust-overlay";
  };

  outputs =
    {
      nixpkgs,
      flake-utils,
      rust-overlay,
      ...
    }:
    {
      nixosModules.iphoneCompanion = import ./nix/iphone-companion.nix;
    }
    // flake-utils.lib.eachDefaultSystem (
      system:
      let
        pkgs = import nixpkgs {
          inherit system;
          overlays = [ (import rust-overlay) ];
        };
        rustToolchain = pkgs.rust-bin.fromRustupToolchainFile ./rust-toolchain.toml;
        devRust = rustToolchain;
        isLinux = pkgs.stdenv.hostPlatform.isLinux;

        hubLauncher = pkgs.writeShellApplication {
          name = "ozton-hub";
          runtimeInputs = [ pkgs.nix pkgs.git ];
          text = ''
            root="$(git rev-parse --show-toplevel 2>/dev/null || pwd)"
            if [ ! -f "$root/hub/Cargo.toml" ]; then
              echo "Run nix run .#hub from the Ozton checkout." >&2
              exit 1
            fi
            cd "$root"
            exec nix develop .#hub -c cargo run --release --manifest-path hub/Cargo.toml -p ozton-hub -- "$@"
          '';
        };

        simCliLauncher = pkgs.writeShellApplication {
          name = "ozton-cli";
          runtimeInputs = [ pkgs.nix pkgs.git ];
          text = ''
            root="$(git rev-parse --show-toplevel 2>/dev/null || pwd)"
            if [ ! -f "$root/hub/Cargo.toml" ]; then
              echo "Run nix run .#sim-cli from the Ozton checkout." >&2
              exit 1
            fi
            cd "$root"
            exec nix develop .#sim -c cargo run --release --manifest-path hub/Cargo.toml -p ozton-cli -- "$@"
          '';
        };

        # Miniquad loads these at runtime via dlopen, not via Cargo's linker.
        replayLibraries = pkgs.lib.optionals isLinux (with pkgs; [
          (pkgs.libx11 or pkgs.xorg.libX11)
          (pkgs.libxi or pkgs.xorg.libXi)
          (pkgs.libxcursor or pkgs.xorg.libXcursor)
          (pkgs.libxrandr or pkgs.xorg.libXrandr)
          (pkgs.libxext or pkgs.xorg.libXext)
          (pkgs.libxinerama or pkgs.xorg.libXinerama)
          (pkgs.libxfixes or pkgs.xorg.libXfixes)
          libglvnd
          vulkan-loader
          wayland
          dbus
          libxkbcommon
          fontconfig
          freetype
          libxcb
          libdecor
          alsa-lib
        ]);
        # rfd's XDG portal backend links to wayland-client at build time.
        # Keep development outputs on the host library side of the shell.
        replayDevLibraries = pkgs.lib.optionals isLinux (map pkgs.lib.getDev [
          pkgs.wayland
          pkgs.libxkbcommon
          pkgs.fontconfig
          pkgs.freetype
          pkgs.libxcb
          pkgs.dbus
          pkgs.libglvnd
          pkgs.udev
        ]);
        replayPkgConfigPath = pkgs.lib.makeSearchPath "lib/pkgconfig" replayDevLibraries;
        replayShellHook = pkgs.lib.optionalString isLinux ''
          # Explicitly expose .pc files, including when entering from a nested shell.
          export PKG_CONFIG_PATH="${replayPkgConfigPath}''${PKG_CONFIG_PATH:+:$PKG_CONFIG_PATH}"
          # Prefer the host GPU driver (including AMD/NVIDIA on NixOS).
          export LD_LIBRARY_PATH="${pkgs.lib.makeLibraryPath replayLibraries}''${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
          if [ -d /run/opengl-driver/lib ]; then
            export LD_LIBRARY_PATH="/run/opengl-driver/lib:$LD_LIBRARY_PATH"
          fi
        '';
        hubPackage = import ./nix/ozton-hub.nix {
          inherit pkgs rustToolchain replayLibraries replayDevLibraries replayPkgConfigPath;
        };
        hubApp = {
          type = "app";
          program = "${if isLinux then hubPackage else hubLauncher}/bin/ozton-hub";
        };
      in
      {
        packages = pkgs.lib.optionalAttrs isLinux { hub = hubPackage; };

        apps.hub = hubApp;
        apps.sim-cli = {
          type = "app";
          program = "${simCliLauncher}/bin/ozton-cli";
        };
        apps.default = hubApp;

        devShells.default = pkgs.mkShell {
          nativeBuildInputs = [ pkgs.pkg-config ];
          buildInputs = [
            pkgs.ripgrep
            pkgs.cargo-release
            pkgs.git
            devRust
          ] ++ replayLibraries ++ replayDevLibraries;
          shellHook = replayShellHook;
        };

        # Headless simulator, Onshape importer, and parallel optimization shell.
        devShells.sim = pkgs.mkShell {
          nativeBuildInputs = [ devRust pkgs.pkg-config ];
          buildInputs = [ pkgs.git pkgs.ripgrep ]
            ++ pkgs.lib.optionals isLinux [ pkgs.udev (pkgs.lib.getDev pkgs.udev) ];
          shellHook = ''
            ${pkgs.lib.optionalString isLinux ''
              export LD_LIBRARY_PATH="${pkgs.lib.makeLibraryPath [ pkgs.vulkan-loader ]}''${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
              export PKG_CONFIG_PATH="${pkgs.lib.makeSearchPath "lib/pkgconfig" [ (pkgs.lib.getDev pkgs.udev) ]}''${PKG_CONFIG_PATH:+:$PKG_CONFIG_PATH}"
            ''}
            export OZTON_SIM_SDK_PATH="$PWD/hub/ozton-sim"
          '';
        };

        # Desktop IDE also builds, simulates, and deploys firmware.
        devShells.hub = pkgs.mkShell {
          nativeBuildInputs = [ devRust pkgs.pkg-config ];
          buildInputs = [ pkgs.git ] ++ replayLibraries ++ replayDevLibraries;
          shellHook = ''
            ${replayShellHook}
            export OZTON_SIM_SDK_PATH="$PWD/hub/ozton-sim"
          '';
        };

        devShells.replay = pkgs.mkShell {
          nativeBuildInputs = [ devRust pkgs.pkg-config ];
          buildInputs = replayLibraries ++ replayDevLibraries;
          shellHook = replayShellHook;
        };
      }
    );
}
