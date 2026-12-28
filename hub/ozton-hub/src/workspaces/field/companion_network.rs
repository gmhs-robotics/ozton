use std::net::{Ipv4Addr, SocketAddr};

pub(in crate::workspaces) fn interface_target(ip: Ipv4Addr, address: &str) -> SocketAddr {
    const DEFAULT_PORT: u16 = 8710;
    let port = address
        .trim()
        .parse::<SocketAddr>()
        .map_or(DEFAULT_PORT, |addr| addr.port());
    SocketAddr::from((ip, port))
}

pub(in crate::workspaces) fn available_interfaces() -> Vec<(String, Ipv4Addr)> {
    let mut out = Vec::new();
    #[cfg(unix)]
    if let Ok(ifaces) = private_interfaces() {
        for (name, ip) in ifaces {
            let label = match name.as_str() {
                "oztoniphone" => "iPhone USB tether".to_owned(),
                _ if crate::companion::tailscale_range(ip) => "Tailscale".to_owned(),
                _ => name,
            };
            out.push((label, ip));
        }
    }
    out.push(("This computer only".to_owned(), Ipv4Addr::LOCALHOST));
    out
}

#[cfg(unix)]
fn private_interfaces() -> nix::Result<Vec<(String, Ipv4Addr)>> {
    use nix::{ifaddrs::getifaddrs, net::if_::InterfaceFlags};

    let mut interfaces: Vec<_> = getifaddrs()?
        .filter_map(|interface| {
            if !interface.flags.contains(InterfaceFlags::IFF_UP)
                || interface.flags.contains(InterfaceFlags::IFF_LOOPBACK)
            {
                return None;
            }
            let ip = interface.address?.as_sockaddr_in()?.ip();
            (ip.is_private() || crate::companion::tailscale_range(ip))
                .then_some((interface.interface_name, ip))
        })
        .collect();
    interfaces.sort_unstable_by(|a, b| (a.0 != "oztoniphone", a).cmp(&(b.0 != "oztoniphone", b)));
    interfaces.dedup();
    Ok(interfaces)
}
