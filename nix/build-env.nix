{ pkgs }:
let
  rustToolchain = pkgs.rust-bin.fromRustupToolchainFile ../rust-toolchain.toml;
  isLinux = pkgs.stdenv.hostPlatform.isLinux;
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
in
{
  inherit rustToolchain replayLibraries replayDevLibraries replayPkgConfigPath replayShellHook;
}
