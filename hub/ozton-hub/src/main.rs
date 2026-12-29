use std::{
    io::{self, Write},
    path::PathBuf,
};

use clap::Parser;
mod jobs;

// Terminal rendering of docs/public/assets/mark.svg.
const MARK: &str = "      ##############
    ##################
  ######         ######
 #####         ######
 #####       ######    ##
 #####     ######    ####
 ####    ######     #####
 ##    ######       #####
     ######         #####
   ######         ######
    ##################
      ##############";

#[derive(Parser)]
#[command(
    name = "ozton",
    version,
    about = "Open Ozton Hub or serve local MCP clients"
)]
struct Launch {
    #[command(subcommand)]
    command: Option<jobs::Command>,
    /// Mirror this process's diagnostic journal to stderr as JSON lines.
    #[arg(long, visible_alias = "log", short = 'v')]
    logging: bool,
    /// Serve MCP over loopback HTTP without initializing the desktop.
    #[arg(long, conflicts_with = "recordings")]
    mcp: bool,
    /// Loopback address for headless hosting (127.0.0.1 or ::1).
    #[arg(long)]
    mcp_host: Option<std::net::IpAddr>,
    /// TCP port for headless hosting. Use 0 for an automatically assigned port.
    #[arg(long)]
    mcp_port: Option<u16>,
    /// Use explicit paths instead of Hub defaults (headless only).
    #[arg(long, action = clap::ArgAction::Set)]
    mcp_standalone: Option<bool>,
    /// Expose only read-only tools (MCP only).
    #[arg(long, action = clap::ArgAction::Set)]
    mcp_read_only: Option<bool>,
    /// Recordings to open in Hub.
    recordings: Vec<PathBuf>,
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let launch = Launch::parse();
    if launch.logging {
        ozton_workspace::journal::enable_stderr();
    }
    if let Some(command) = launch.command {
        jobs::execute(command)?;
    } else if launch.mcp {
        let mut settings = ozton_hub::mcp_settings()?;
        if let Some(host) = launch.mcp_host {
            settings.host = host;
        }
        if let Some(port) = launch.mcp_port {
            settings.port = port;
        }
        if let Some(value) = launch.mcp_standalone {
            settings.standalone = value;
        }
        if let Some(value) = launch.mcp_read_only {
            settings.read_only = value;
        }
        print_mark();
        ozton_mcp::diagnostics::initialize();
        ozton_mcp::mcp::serve(settings)?;
    } else {
        let paths = launch
            .recordings
            .iter()
            .map(std::path::absolute)
            .collect::<Result<Vec<_>, _>>()?;
        if let Some(ipc) = ozton_workspace::instance::HubServer::start(&paths)? {
            print_mark();
            ozton_hub::run(ipc, paths);
        }
    }
    Ok(())
}

fn print_mark() {
    let _ = writeln!(
        io::stdout().lock(),
        "{MARK}\n\n  Ozton Hub {}\n",
        env!("CARGO_PKG_VERSION")
    );
}
