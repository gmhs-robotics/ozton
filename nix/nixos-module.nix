flake:
{
  config,
  lib,
  pkgs,
  ...
}:

let
  hub = flake.packages.${pkgs.stdenv.hostPlatform.system}.default;
  usbInterface = "oztoniphone";
in
{
  options.programs.ozton.enable = lib.mkEnableOption "Ozton Hub with V5 USB and iPhone USB tether support";

  config = lib.mkIf config.programs.ozton.enable {
    environment.systemPackages = [ hub pkgs.libimobiledevice ];
    services.udev.packages = [ hub ];
    services.usbmuxd.enable = true;

    systemd.network.links."50-ozton-iphone" = {
      matchConfig.Driver = "ipheth";
      linkConfig.Name = usbInterface;
    };
    networking.firewall.interfaces.${usbInterface}.allowedTCPPorts = [ 8710 ];
  };
}
