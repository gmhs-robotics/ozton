use std::io::{self, BufRead, Write};

use ozton_cli::{agent, diagnostics, mcp};

fn main() -> std::process::ExitCode {
    let parser = ozton_cli::cli::parser();
    let matches = match parser.clone().try_get_matches() {
        Ok(matches) => matches,
        Err(error) => {
            let code = if error.use_stderr() { 1 } else { 0 };
            let _ = error.print();
            return std::process::ExitCode::from(code);
        }
    };
    let (name, args) = matches.subcommand().unwrap_or(("capabilities", &matches));
    let mode = match name {
        "serve" => "serve",
        "mcp" => "mcp",
        _ => "cli",
    };
    diagnostics::initialize(mode);
    let result = if mode == "mcp" {
        mcp::serve()
    } else {
        let mut out = io::BufWriter::new(io::stdout().lock());
        if mode == "serve" {
            serve(&mut out).map_err(ozton_cli::CommandError::from)
        } else {
            diagnostics::operation(name, || {
                let result = run(name, args, &parser, &mut out);
                let flushed = out.flush().map_err(ozton_cli::CommandError::from);
                result.and(flushed)
            })
        }
    };
    if mode != "cli" {
        diagnostics::event(
            if result.is_ok() { "INFO" } else { "ERROR" },
            if result.is_ok() {
                "closed"
            } else {
                "stdio terminated with an error"
            },
        );
    }
    match result {
        Ok(()) => std::process::ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("ozton-cli: {e}");
            std::process::ExitCode::FAILURE
        }
    }
}

fn serve(out: &mut impl Write) -> io::Result<()> {
    for line in io::stdin().lock().lines() {
        serde_json::to_writer(&mut *out, &agent::request(&line?))?;
        writeln!(out)?;
        out.flush()?;
    }
    Ok(())
}

fn run(
    name: &str,
    args: &clap::ArgMatches,
    parser: &clap::Command,
    out: &mut impl Write,
) -> Result<(), ozton_cli::CommandError> {
    let value = |name| {
        args.get_one::<String>(name)
            .map(String::as_str)
            .ok_or("Missing argument")
    };
    if name == "upload" {
        let slot = args.get_one::<u8>("SLOT").copied().ok_or("Missing slot")?;
        let a = ozton_cli::deploy::upload(
            std::path::Path::new(value("DIRECTORY")?),
            value("ID")?,
            slot,
            args.contains_id("cold"),
            |s| eprintln!("{s}"),
        )?;
        serde_json::to_writer_pretty(
            &mut *out,
            &serde_json::json!({"schema_version":1,"uploaded":a,"slot":slot}),
        )?;
        writeln!(out).map_err(ozton_cli::CommandError::from)
    } else if name == "export" {
        ozton_cli::log::export(std::path::Path::new(value("LOG")?), value("FORMAT")?, out)
            .map_err(Into::into)
    } else {
        match agent::dispatch(&ozton_cli::cli::agent_args(name, args, parser)) {
            Ok(value) => serde_json::to_writer_pretty(&mut *out, &value)
                .map_err(ozton_cli::CommandError::from)
                .and_then(|_| writeln!(out).map_err(ozton_cli::CommandError::from)),
            Err(error) => {
                let _ = writeln!(
                    out,
                    "{}",
                    serde_json::json!({"schema_version":1,"error":error.to_string()})
                );
                Err(error)
            }
        }
    }
}
