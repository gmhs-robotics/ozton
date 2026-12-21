{ config, lib, pkgs, ... }:

let
  cfg = config.services.ozton-iphone-companion;
in
{
  options.services.ozton-iphone-companion = {
    enable = lib.mkEnableOption "iPhone USB pairing and interface-scoped access to Ozton Hub";

    port = lib.mkOption {
      type = lib.types.port;
      default = 8710;
      description = "TCP port selected for the Hub companion listener.";
    };

    interfaces = lib.mkOption {
      type = lib.types.listOf lib.types.nonEmptyStr;
      default = [ ];
      example = [ "wlo1" "enp0s20f0u2c4i2" ];
      description = "Private Wi-Fi and iPhone tether interfaces that may reach the Hub listener.";
    };
  };

  config = lib.mkIf cfg.enable {
    assertions = [
      {
        assertion = cfg.port > 0;
        message = "The Ozton iPhone companion requires a nonzero TCP port.";
      }
      {
        assertion = lib.all (name: builtins.match "[a-zA-Z0-9_.-]{1,15}" name != null) cfg.interfaces;
        message = "Ozton companion firewall rules require exact Linux interface names.";
      }
    ];

    services.usbmuxd.enable = true;
    environment.systemPackages = [ pkgs.libimobiledevice ];
    networking.firewall.interfaces = lib.genAttrs cfg.interfaces (_: {
      allowedTCPPorts = [ cfg.port ];
    });
  };
}
