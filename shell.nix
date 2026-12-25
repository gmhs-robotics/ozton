let
  flake = builtins.getFlake "git+file://${toString ./.}";
  inherit (flake.inputs) nixpkgs rust-overlay;
  pkgs = import nixpkgs {
    overlays = [ (import rust-overlay) ];
  };
  env = import ./nix/build-env.nix { inherit pkgs; };
in
pkgs.mkShell {
  nativeBuildInputs = [ pkgs.pkg-config ];
  buildInputs = [
    pkgs.ripgrep
    pkgs.cargo-release
    pkgs.git
    env.rustToolchain
  ] ++ env.replayLibraries ++ env.replayDevLibraries;
  shellHook = env.replayShellHook;
}
