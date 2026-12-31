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
    fileset = lib.fileset.unions [ ../Cargo.toml ../Cargo.lock ../README.md ../LICENSE-APACHE.md ../LICENSE-MIT.md ../rust-toolchain.toml ../tools/xtask ../crates ../hub ../simulation ../robot ../examples/drivetrain-28002a ../examples/first_robot.rs ../examples/field_swift.rs ../docs/public/assets/lockup.svg ../docs/public/assets/lockup-light.svg icon ];
  };
  sdk = rustPlatform.buildRustPackage {
    pname = "ozton-project-sdk";
    version = (builtins.fromTOML (builtins.readFile ../Cargo.toml)).workspace.package.version;
    src = source;
    cargoLock.lockFile = ../Cargo.lock;
    cargoBuildFlags = [ "-p" "xtask" ];
    nativeBuildInputs = [ pkgs.pkg-config ];
    buildInputs = [ pkgs.udev pkgs.zstd ];
    buildType = "debug";
    doCheck = false;
    installPhase = ''
      target/${pkgs.stdenv.hostPlatform.rust.rustcTarget}/debug/xtask stage-sdk --filtered-source ${source} "$out"
    '';
  };
  # The installed host tools also compile project firmware and simulation binaries.
  tools = with pkgs; [ git pkg-config stdenv.cc rustToolchain ];
in
rustPlatform.buildRustPackage {
  pname = "ozton-hub";
  version = (builtins.fromTOML (builtins.readFile ../Cargo.toml)).workspace.package.version;
  src = source;
  passthru.sdk = sdk;

  cargoLock.lockFile = ../Cargo.lock;
  cargoBuildFlags = [ "-p" "ozton-hub" ];
  # The workspace checks run independently of the installation build.
  doCheck = false;

  nativeBuildInputs = with pkgs; [ makeWrapper pkg-config ];
  buildInputs = replayLibraries ++ replayDevLibraries ++ [ pkgs.aws-lc pkgs.udev pkgs.zstd ];

  postInstall = ''
    install -Dm644 ${../.github/scripts/packaging/70-ozton-v5.rules} "$out/lib/udev/rules.d/70-ozton-v5.rules"
    install -Dm644 hub/ozton-v5/LICENSE-cargo-v5 "$out/share/licenses/ozton-hub/LICENSE-cargo-v5"
    install -Dm644 hub/ozton-v5/LICENSE-vex-v5-serial "$out/share/licenses/ozton-hub/LICENSE-vex-v5-serial"
    install -d "$out/share/ozton-hub/themes"
    ln -s ${sdk} "$out/share/ozton-hub/sdk"
    cp ${source}/hub/ozton-hub/themes/*.toml "$out/share/ozton-hub/themes/"

    wrapProgram "$out/bin/ozton" \
        --prefix PATH : ${lib.makeBinPath tools} \
        --prefix LD_LIBRARY_PATH : /run/opengl-driver/lib:${lib.makeLibraryPath replayLibraries} \
        --prefix PKG_CONFIG_PATH : ${replayPkgConfigPath} \
        --set-default OZTON_THEMES_DIR "$out/share/ozton-hub/themes"

    install -Dm644 ${icon} "$out/share/pixmaps/ozton-hub.png"
    mkdir -p "$out/share/applications"
    cat > "$out/share/applications/ozton-hub.desktop" <<EOF
    [Desktop Entry]
    Type=Application
    Name=Ozton Hub
    Exec=$out/bin/ozton %F
    Icon=$out/share/pixmaps/ozton-hub.png
    Terminal=false
    Categories=Development;
    EOF
  '';

  meta = {
    description = "Robot setup, field sessions, and recording analysis for Ozton";
    mainProgram = "ozton";
    platforms = lib.platforms.linux;
  };
}
