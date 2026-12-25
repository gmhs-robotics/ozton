use std::io::{self, BufRead, Write};

use ozton_cli::{agent, diagnostics, mcp};

fn main() -> std::process::ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    if matches!(args.as_slice(), [arg] if arg == "--version" || arg == "-V") {
        println!("ozton-cli {}", env!("CARGO_PKG_VERSION"));
        return std::process::ExitCode::SUCCESS;
    }
    let mode = match args.as_slice() {
        [cmd] if cmd == "serve" => "serve",
        [cmd] if cmd == "mcp" => "mcp",
        _ => "cli",
    };
    diagnostics::initialize(mode);
    let mut out = io::BufWriter::new(io::stdout().lock());
    let result = if mode == "cli" {
        diagnostics::operation(agent::command_name(&args), || {
            let result = run(&args, &mut out);
            let flushed = out.flush().map_err(|error| error.to_string());
            result.and(flushed)
        })
    } else {
        let result = serve(&mut out, mode == "mcp");
        diagnostics::event(
            if result.is_ok() { "INFO" } else { "ERROR" },
            if result.is_ok() {
                "closed"
            } else {
                "stdio terminated with an error"
            },
        );
        result.map_err(|error| error.to_string())
    };
    match result {
        Ok(()) => std::process::ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("ozton-cli: {e}");
            std::process::ExitCode::FAILURE
        }
    }
}

fn serve(out: &mut impl Write, use_mcp: bool) -> io::Result<()> {
    for line in io::stdin().lock().lines() {
        let line = line?;
        let result = if use_mcp {
            mcp::message(&line)
        } else {
            Some(agent::request(&line))
        };
        if let Some(result) = result {
            serde_json::to_writer(&mut *out, &result)?;
            writeln!(out)?;
            out.flush()?;
        }
    }
    Ok(())
}

fn run(args: &[String], out: &mut impl Write) -> Result<(), String> {
    if args.first().is_some_and(|v| v == "upload") {
        if !(args.len() == 5 || args.len() == 6 && args[5] == "cold") || args[4] != "--confirm" {
            return Err("Usage: ozton-cli upload DIRECTORY ID SLOT --confirm [cold]".into());
        }
        let slot = args[3].parse::<u8>().map_err(|e| e.to_string())?;
        let a = ozton_cli::deploy::upload(
            std::path::Path::new(&args[1]),
            &args[2],
            slot,
            args.len() == 6,
            |s| eprintln!("{s}"),
        )?;
        serde_json::to_writer_pretty(
            &mut *out,
            &serde_json::json!({"schema_version":1,"uploaded":a,"slot":slot}),
        )
        .map_err(|e| e.to_string())?;
        writeln!(out).map_err(|e| e.to_string())
    } else if matches!(args.first().map(String::as_str), Some("export")) {
        match args {
            [_, path, format] => ozton_cli::log::export(std::path::Path::new(path), format, out),
            _ => Err("Usage: ozton-cli export LOG jsonl|text".into()),
        }
    } else {
        match agent::dispatch(args) {
            Ok(value) => serde_json::to_writer_pretty(&mut *out, &value)
                .map_err(|e| e.to_string())
                .and_then(|_| writeln!(out).map_err(|e| e.to_string())),
            Err(error) => {
                let _ = writeln!(
                    out,
                    "{}",
                    serde_json::json!({"schema_version":1,"error":error})
                );
                Err(error)
            }
        }
    }
}
