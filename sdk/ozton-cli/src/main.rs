use std::io::{self, BufRead, Write};
fn main() -> std::process::ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let mut out = io::BufWriter::new(io::stdout().lock());
    let result = if matches!(args.as_slice(),[cmd] if cmd=="serve"||cmd=="mcp") {
        let stdin = io::stdin();
        for line in stdin.lock().lines() {
            let line = match line {
                Ok(v) => v,
                Err(e) => {
                    eprintln!("{e}");
                    return std::process::ExitCode::FAILURE;
                }
            };
            let result = if args[0] == "mcp" {
                ozton_cli::mcp::message(&line)
            } else {
                Some(ozton_cli::agent::request(&line))
            };
            let Some(result) = result else {
                continue;
            };
            if serde_json::to_writer(&mut out, &result).is_err()
                || writeln!(out).is_err()
                || out.flush().is_err()
            {
                return std::process::ExitCode::FAILURE;
            }
        }
        Ok(())
    } else if args.first().is_some_and(|v| v == "upload") {
        let result = (|| {
            if !(args.len() == 5 || args.len() == 6 && args[5] == "cold") || args[4] != "--confirm"
            {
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
                &mut out,
                &serde_json::json!({"schema_version":1,"uploaded":a,"slot":slot}),
            )
            .map_err(|e| e.to_string())?;
            writeln!(out).map_err(|e| e.to_string())
        })();
        result
    } else if matches!(args.first().map(String::as_str), Some("export")) {
        match args.as_slice() {
            [_, path, format] => {
                ozton_cli::log::export(std::path::Path::new(path), format, &mut out)
            }
            _ => Err("Usage: ozton-cli export LOG jsonl|text".into()),
        }
    } else {
        match ozton_cli::agent::dispatch(&args) {
            Ok(value) => serde_json::to_writer_pretty(&mut out, &value)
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
    };
    match result {
        Ok(()) => std::process::ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("ozton-cli: {e}");
            std::process::ExitCode::FAILURE
        }
    }
}
