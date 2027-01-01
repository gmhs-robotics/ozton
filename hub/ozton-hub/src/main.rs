use std::{
    io::{self, Write},
    path::PathBuf,
};

use clap::{builder::TypedValueParser, Parser};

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

#[derive(clap::Subcommand)]
enum Command {
    /// Build a trusted robot project without uploading it.
    Build {
        #[arg(default_value = ".")]
        directory: PathBuf,
        #[arg(long)]
        logging: Option<bool>,
        /// Stage the trusted commit with its own Cargo defaults and robot.
        #[arg(long, conflicts_with = "logging")]
        commit: Option<String>,
    },
    Robot {
        #[command(subcommand)]
        action: RobotAction,
    },
}

#[derive(clap::Subcommand)]
enum RobotAction {
    /// Print the physical model for Git textconv, excluding binary meshes.
    Describe { file: PathBuf },
}

#[derive(Parser)]
#[command(
    name = "ozton",
    version,
    about = "Open Ozton Hub, build firmware or inspect robot documents"
)]
struct Launch {
    #[command(subcommand)]
    command: Option<Command>,
    /// Mirror this process's diagnostic journal to stderr as JSON lines.
    #[arg(long, visible_alias = "log", short = 'v')]
    logging: bool,
    /// Recordings to open in Hub.
    #[arg(value_parser = clap::builder::OsStringValueParser::new().try_map(recording_path))]
    recordings: Vec<PathBuf>,
}

fn recording_path(path: std::ffi::OsString) -> Result<PathBuf, String> {
    let path = PathBuf::from(path);
    if path.is_file() {
        return Ok(path);
    }
    Err(
        "Expected an existing recording. Run simulations from an open Hub or its HTTP MCP server."
            .into(),
    )
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let launch = Launch::parse();
    if launch.logging {
        ozton_workspace::journal::enable_stderr();
    }
    if let Some(command) = launch.command {
        match command {
            Command::Robot {
                action: RobotAction::Describe { file },
            } => {
                let mut stdout = io::stdout().lock();
                serde_json::to_writer_pretty(
                    &mut stdout,
                    &ozton_robot::document::description(&file)?,
                )?;
                writeln!(stdout)?;
            }
            Command::Build {
                directory,
                commit: Some(commit),
                ..
            } => {
                let build =
                    ozton_analysis::deploy::build_commit(&directory, &commit, None, |line| {
                        eprintln!("{line}")
                    })?;
                println!("{}", serde_json::to_string(&build)?);
            }
            Command::Build {
                directory,
                logging,
                commit: None,
            } => {
                let mut project = ozton_analysis::project::load(&directory)?;
                if logging == Some(false) {
                    project.firmware.features.retain(|f| !f.contains("/log-"));
                }
                let build = ozton_analysis::deploy::build_with_features(
                    &directory,
                    logging.or(project.firmware.logging).unwrap_or(false),
                    &project.firmware.features,
                    None,
                    |line| eprintln!("{line}"),
                )?;
                println!("{}", serde_json::to_string(&build)?);
            }
        }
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

#[test]
fn agent_operations_require_an_open_hub() {
    for flag in [
        "sim-run",
        "sim-job-submit",
        "sim-job-status",
        "sim-job-cancel",
        "sim-routes",
        "sim-batch",
        "--mcp",
        "--mcp-standalone",
        "--mcp-host",
        "--mcp-read-only",
        "--mcp-port",
    ] {
        assert!(Launch::try_parse_from(["ozton", flag]).is_err());
    }
    assert!(matches!(
        Launch::try_parse_from(["ozton", "build"]).unwrap().command,
        Some(Command::Build { .. })
    ));
    assert!(matches!(
        Launch::try_parse_from(["ozton", "robot", "describe", "robot.ozton"])
            .unwrap()
            .command,
        Some(Command::Robot { .. })
    ));
}
