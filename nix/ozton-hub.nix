{
  pkgs,
  rustToolchain,
  replayLibraries,
  replayDevLibraries,
  replayPkgConfigPath,
}:
let
  inherit (pkgs) lib;
  rustPlatform = pkgs.makeRustPlatform {
    cargo = rustToolchain;
    rustc = rustToolchain;
  };
  icon = ../ios/OztonHub/Assets.xcassets/AppIcon.appiconset/AppIcon.png;
  source = lib.fileset.toSource {
    root = ../.;
    fileset = lib.fileset.unions [ ../Cargo.toml ../Cargo.lock ../rust-toolchain.toml ../hub ../simulation ../common ../robot ../examples/drivetrain-28002a ../examples/first_robot.rs ../examples/field_swift.rs ../docs/public/assets/lockup.svg ../docs/public/assets/lockup-light.svg icon ];
  };
  # The installed host tools also compile project firmware and simulation binaries.
  tools = with pkgs; [ git pkg-config stdenv.cc rustToolchain ];
in
rustPlatform.buildRustPackage {
  pname = "ozton-hub";
  version = (builtins.fromTOML (builtins.readFile ../Cargo.toml)).workspace.package.version;
  src = source;

  cargoLock.lockFile = ../Cargo.lock;
  cargoBuildFlags = [ "-p" "ozton-hub" "-p" "ozton-cli" ];
  # The workspace checks run independently of the installation build.
  doCheck = false;

  nativeBuildInputs = with pkgs; [ makeWrapper pkg-config ];
  buildInputs = replayLibraries ++ replayDevLibraries ++ [ pkgs.aws-lc pkgs.udev ];

  postInstall = ''
    install -d "$out/share/ozton-hub/themes"
    cp ${source}/hub/ozton-hub/themes/*.toml "$out/share/ozton-hub/themes/"

    for executable in ozton-hub ozton-cli; do
      wrapProgram "$out/bin/$executable" \
        --prefix PATH : ${lib.makeBinPath tools} \
        --prefix LD_LIBRARY_PATH : /run/opengl-driver/lib:${lib.makeLibraryPath replayLibraries} \
        --prefix PKG_CONFIG_PATH : ${replayPkgConfigPath} \
        --set-default OZTON_SIM_SDK_PATH ${source}/simulation/ozton-sim \
        --set-default OZTON_THEMES_DIR "$out/share/ozton-hub/themes"
    done

    install -Dm644 ${icon} "$out/share/pixmaps/ozton-hub.png"
    mkdir -p "$out/share/applications"
    cat > "$out/share/applications/ozton-hub.desktop" <<EOF
    [Desktop Entry]
    Type=Application
    Name=Ozton Hub
    Exec=$out/bin/ozton-hub %F
    Icon=$out/share/pixmaps/ozton-hub.png
    Terminal=false
    Categories=Development;
    EOF
  '';

  meta = {
    description = "Robot setup, field sessions, and recording analysis for Ozton";
    mainProgram = "ozton-hub";
    platforms = lib.platforms.linux;
  };
}
