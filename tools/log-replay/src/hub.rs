use std::io::{self,BufRead,Write};
fn main()->std::process::ExitCode {
    let args:Vec<String>=std::env::args().skip(1).collect();
    let mut out=io::BufWriter::new(io::stdout().lock());
    let result=if args.as_slice()==["serve"] {
        let stdin=io::stdin();
        for line in stdin.lock().lines(){
            let line=match line{Ok(v)=>v,Err(e)=>{eprintln!("{e}");return std::process::ExitCode::FAILURE;}};
            let result=ozton_hub::agent::request(&line);
            if serde_json::to_writer(&mut out,&result).is_err()||writeln!(out).is_err()||out.flush().is_err(){return std::process::ExitCode::FAILURE;}
        }
        Ok(())
    } else {
        match ozton_hub::agent::dispatch(&args) {
            Ok(value)=>serde_json::to_writer_pretty(&mut out,&value).map_err(|e|e.to_string()).and_then(|_|writeln!(out).map_err(|e|e.to_string())),
            Err(error)=>{let _=writeln!(out,"{}",serde_json::json!({"schema_version":1,"error":error}));Err(error)}
        }
    };
    match result {Ok(())=>std::process::ExitCode::SUCCESS,Err(e)=>{eprintln!("ozton-hub: {e}");std::process::ExitCode::FAILURE}}
}
