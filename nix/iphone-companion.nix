{
  config,
  lib,
  pkgs,
  ...
}:

let
  cfg = config.services.ozton-iphone-companion;
  usbInterface = "oztoniphone";
in
{
  options.services.ozton-iphone-companion = {
    enable = lib.mkEnableOption "iPhone USB pairing and interface-scoped access to Ozton Hub";

    port = lib.mkOption {
      type = lib.types.port;
      default = 8710;
      description = "TCP port selected for the Hub companion listener.";
    };

    manageUsbTether = lib.mkOption {
      type = lib.types.bool;
      default = true;
      description = "Give a single iPhone USB tether the fixed interface name ${usbInterface} and allow the companion port on it.";
    };

    interfaces = lib.mkOption {
      type = lib.types.listOf lib.types.nonEmptyStr;
      default = [ ];
      example = [ "wlan0" ];
      description = "Additional private network interfaces that may reach the Hub listener.";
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
    systemd.network.links."50-ozton-iphone" = lib.mkIf cfg.manageUsbTether {
      matchConfig.Driver = "ipheth";
      linkConfig.Name = usbInterface;
    };
    networking.firewall.interfaces =
      lib.genAttrs (cfg.interfaces ++ lib.optional cfg.manageUsbTether usbInterface)
        (_: {
          allowedTCPPorts = [ cfg.port ];
        });
  };
}
