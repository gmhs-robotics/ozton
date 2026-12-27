//! Parse command-line syntax before passing commands to the agent dispatcher.
use clap::{builder::PossibleValuesParser, value_parser, Arg, ArgAction, ArgMatches, Command};

use crate::commands::commands;

pub fn parser() -> Command {
    Command::new("ozton-cli")
        .about("Build Ozton projects and inspect robot recordings")
        .version(env!("CARGO_PKG_VERSION"))
        .subcommands(commands().map(|entry| {
            let name = entry.name;
            let command = Command::new(name).allow_negative_numbers(true);
            let command = if let Some(tool) = &entry.tool {
                command.about(tool.description)
            } else {
                command
            };
            match name {
                "upload" => command
                    .args(required(&["DIRECTORY", "ID"]))
                    .arg(
                        Arg::new("SLOT")
                            .required(true)
                            .value_parser(value_parser!(u8)),
                    )
                    .arg(
                        Arg::new("confirm")
                            .long("confirm")
                            .required(true)
                            .action(ArgAction::SetTrue),
                    )
                    .arg(Arg::new("cold").value_parser(PossibleValuesParser::new(["cold"]))),
                "export" => command.arg(Arg::new("LOG").required(true)).arg(
                    Arg::new("FORMAT")
                        .required(true)
                        .value_parser(PossibleValuesParser::new(["jsonl", "text"])),
                ),
                "compare" => command.arg(Arg::new("LOG").required(true).num_args(2..)),
                "compare-poses" | "fuse-poses" => poses(command, name == "fuse-poses"),
                "compact" | "unpack" => command.args(required(&["INPUT", "OUTPUT"])),
                "inspect" => command.args(required(&["LOG"])),
                "channels" => command.args(required(&["LOG", "SESSION"])),
                "events" => command
                    .args(required(&["LOG", "SESSION"]))
                    .args(optional(&["OFFSET", "LIMIT"])),
                "decode" => command.args(required(&["LOG", "SESSION", "OFFSET", "LIMIT"])),
                "query" | "series" => {
                    let stream = if name == "query" { "KIND" } else { "CHANNEL" };
                    command.args(required(&[
                        "LOG", "SESSION", stream, "START_S", "END_S", "OFFSET", "LIMIT",
                    ]))
                }
                "tracking-error" => command.args(required(&[
                    "LOG",
                    "SESSION",
                    "TARGET",
                    "MEASURED",
                    "START_S",
                    "END_S",
                    "MAX_AGE_S",
                ])),
                "step" => command.args(required(&[
                    "LOG",
                    "SESSION",
                    "OUTPUT",
                    "START_S",
                    "END_S",
                    "INITIAL",
                    "TARGET",
                    "BAND_FRACTION",
                ])),
                "session" => command.args(required(&["MANIFEST", "START_US", "END_US"])),
                "session-compare" | "session-fuse" => {
                    let command = command.args(required(&[
                        "MANIFEST",
                        "LEFT_INPUT",
                        "LEFT_SOURCE",
                        "RIGHT_INPUT",
                        "RIGHT_SOURCE",
                        "GAP_S",
                    ]));
                    if name == "session-fuse" {
                        command.args(required(&["OPTIONS_JSON", "NEW_LOG"]))
                    } else {
                        command
                    }
                }
                "description-read" | "project-info" | "builds" | "behaviors-read" | "validate"
                | "runs" => command.args(required(&["DIRECTORY"])),
                "build" => command.args(required(&["DIRECTORY"])).arg(
                    Arg::new("PROFILE")
                        .required(true)
                        .value_parser(PossibleValuesParser::new(["competition", "logging"])),
                ),
                "verify-build" => command.args(required(&["DIRECTORY", "ID"])),
                "behaviors-save" => command.args(required(&["DIRECTORY", "DOCUMENT_JSON"])),
                "behaviors-assign" => command.args(required(&["DIRECTORY", "ROUTE", "NAMES_JSON"])),
                "sim-run" => command.args(required(&["DIRECTORY"])).args(optional(&[
                    "ROUTE",
                    "FIELD",
                    "DURATION_S",
                    "SEED",
                    "MODE",
                    "INVENTORY",
                ])),
                "sim-batch" => command.args(required(&["DIRECTORY"])).args(optional(&[
                    "ROUTE",
                    "FIELD",
                    "COUNT",
                    "DURATION_S",
                    "JITTER_MM",
                    "WORKERS",
                    "HEADING_JITTER_DEG",
                    "MODE",
                    "INVENTORY",
                ])),
                "sim-import-onshape" => command.args(required(&["ONSHAPE_URL", "PROJECT_DIR"])),
                "init" => command.args(required(&["DIRECTORY", "NAME"])).arg(
                    Arg::new("TEMPLATE").value_parser(PossibleValuesParser::new(["drivetrain"])),
                ),
                "import" => command.args(required(&["DIRECTORY", "LOG"])),
                _ => command,
            }
        }))
}

fn required<'a>(names: &'a [&'static str]) -> impl Iterator<Item = Arg> + 'a {
    optional(names).map(|arg| arg.required(true))
}

fn optional<'a>(names: &'a [&'static str]) -> impl Iterator<Item = Arg> + 'a {
    names.iter().copied().map(Arg::new)
}

fn poses(command: Command, fuse: bool) -> Command {
    let command = command.args(required(&[
        "LEFT_LOG",
        "LEFT_SESSION",
        "LEFT_SOURCE",
        "RIGHT_LOG",
        "RIGHT_SESSION",
        "RIGHT_SOURCE",
        "MAX_GAP_S",
    ]));
    let command = if fuse {
        command
            .arg(Arg::new("OPTIONS_JSON").required(true))
            .arg(Arg::new("out-log").long("out-log").value_name("PATH"))
    } else {
        command
    };
    command.args(optional(&[
        "LEFT_ORIGIN_S",
        "RIGHT_ORIGIN_S",
        "LEFT_SECOND_S",
        "RIGHT_SECOND_S",
    ]))
}

pub fn agent_args(name: &str, matches: &ArgMatches, parser: &Command) -> Vec<String> {
    let mut args = vec![name.to_owned()];
    if let Some(command) = parser.find_subcommand(name) {
        for positional in command.get_positionals() {
            if let Some(values) = matches.get_many::<String>(positional.get_id().as_str()) {
                args.extend(values.cloned());
            }
        }
    }
    if name == "fuse-poses" {
        if let Some(path) = matches.get_one::<String>("out-log") {
            args.extend(["--out-log".into(), path.clone()]);
        }
    }
    args
}

pub(crate) fn usage() -> Vec<String> {
    let mut parser = parser();
    parser.build();
    commands()
        .filter_map(|entry| {
            let usage = parser
                .find_subcommand_mut(entry.name)?
                .render_usage()
                .to_string();
            Some(
                usage
                    .strip_prefix("Usage: ozton-cli ")
                    .unwrap_or(&usage)
                    .to_owned(),
            )
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn upload_requires_explicit_confirmation() {
        assert!(parser()
            .try_get_matches_from(["ozton-cli", "upload", "robot", "build-id", "1"])
            .is_err());
        assert!(parser()
            .try_get_matches_from([
                "ozton-cli",
                "upload",
                "robot",
                "build-id",
                "1",
                "--confirm",
                "cold"
            ])
            .is_ok());
    }
}
