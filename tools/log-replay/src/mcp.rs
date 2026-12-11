//! Minimal local stdio MCP adapter. Uses the same dispatch as the CLI.
use serde_json::{json,Value};
const TOOLS:&[(&str,&str,&[(&str,&str)])]=&[
    ("inspect","Reconstruct a recorded run: phases, route outcomes, faults, registration, profiling and metrics.",&[("log","string")]),
    ("channels","Discover available numeric telemetry channels and stream names.",&[("log","string"),("session","integer")]),
    ("events","Page chronological recorded events with source line numbers.",&[("log","string"),("session","integer"),("offset","integer"),("limit","integer")]),
    ("query","Page decoded records matching a kind or stream and time interval.",&[("log","string"),("session","integer"),("kind","string"),("start_s","number"),("end_s","number"),("offset","integer"),("limit","integer")]),
    ("series","Read an exact numeric telemetry series within an interval.",&[("log","string"),("session","integer"),("channel","string"),("start_s","number"),("end_s","number"),("offset","integer"),("limit","integer")]),
    ("calibrate","Fit reference calibration CSV; optionally select one experiment.",&[("csv","string"),("experiment","optional_string")]),
    ("tracking_error","Compare same-unit target and measured channels; previous-sample alignment.",&[("log","string"),("session","integer"),("target","string"),("measured","string"),("start_s","number"),("end_s","number"),("max_age_s","number")]),
    ("fit_response","Fit first-order delayed physical response with chronological holdout; optional PI candidate.",&[("log","string"),("session","integer"),("input","string"),("output","string"),("start_s","number"),("end_s","number"),("dt_s","number"),("max_delay_s","number"),("lambda_s","number")]),
    ("fit_feedforward","Fit Ks, Kv, Ka from measured SI speed, acceleration and applied volts.",&[("log","string"),("session","integer"),("speed","string"),("accel","string"),("volts","string"),("start_s","number"),("end_s","number"),("max_age_s","number")]),
    ("fit_drive_load","Estimate differential drive load from clean straight motor telemetry and measured RON gearing.",&[("log","string"),("session","integer"),("project","string"),("start_s","number"),("end_s","number")]),
    ("fit_pulses","Fit integrated voltage response and separate coast/brake stopping distances from calibration pulses.",&[("log","string"),("session","integer")]),
    ("step","Compute observed rise time, overshoot and settling over a declared step.",&[("log","string"),("session","integer"),("output","string"),("start_s","number"),("end_s","number"),("initial","number"),("target","number"),("band_fraction","number")]),
    ("plan_inspect","Inspect authored path geometry and sample count, optionally using project field dimensions.",&[("plan_json","string"),("robot_json","optional_string")]),
    ("plan_rust","Generate Ozton host-build Rust from an authored route plan.",&[("plan_json","string")]),
    ("description_read","Read validated RON hardware description, dimensions and controller settings.",&[("directory","string")]),
    ("description_generate","Regenerate the owned Rust configuration module from robot.ron.",&[("directory","string")]),
    ("scaffold_build","Create a missing build.rs using shared Ozton build support; never overwrite an existing script.",&[("directory","string")]),
    ("project_info","Inspect a Rust application and optional Ozton project metadata.",&[("directory","string")]),
    ("builds","List locally staged immutable firmware builds.",&[("directory","string")]),
    ("verify_build","Verify the checksum of a staged firmware build.",&[("directory","string"),("id","string")]),
    ("validate","Validate a robot project manifest.",&[("robot_json","string")]),
    ("runs","List imported robot run logs.",&[("directory","string")]),
    ("init","Create a new robot project; never overwrite a manifest.",&[("directory","string"),("name","string")]),
    ("import","Import a log into a robot project; never overwrite a log.",&[("directory","string"),("log","string")]),
];
fn definitions()->Vec<Value>{
    TOOLS.iter().map(|(name,description,args)|{
        let properties:serde_json::Map<String,Value>=args.iter().map(|(key,kind)|((*key).into(),json!({"type":if *kind=="optional_string"{"string"}else{*kind}}))).collect();
        let required:Vec<_>=args.iter().filter(|(_,kind)|*kind!="optional_string").map(|(k,_)|*k).collect();
        json!({"name":name,"description":description,"inputSchema":{"type":"object","properties":properties,"required":required,"additionalProperties":false},
            "annotations":{"readOnlyHint":!matches!(*name,"init"|"import"|"description_generate"|"scaffold_build"),"destructiveHint":false}})
    }).collect()
}
fn call(params:&Value)->Result<Value,String>{
    let name=params["name"].as_str().ok_or("Missing tool name")?;
    let (_,_,spec)=TOOLS.iter().find(|(n,_,_)|*n==name).ok_or("Unknown tool")?;
    let mut args=vec![name.replace('_',"-")];
    let input=params["arguments"].as_object().ok_or("Expected arguments object")?;
    if input.keys().any(|k|!spec.iter().any(|(key,_)|k.as_str()==*key)){return Err("Unknown argument".into());}
    for &(key,kind) in *spec {
        let Some(v)=input.get(key) else{if kind=="optional_string"{continue;}return Err(format!("Missing {key}"));};
        let value=match kind{
            "string"|"optional_string"=>v.as_str().ok_or_else(||format!("{key} must be a string"))?.to_owned(),
            "integer"=>v.as_u64().ok_or_else(||format!("{key} must be a nonnegative integer"))?.to_string(),
            _=>v.as_f64().filter(|v|v.is_finite()).ok_or_else(||format!("{key} must be a finite number"))?.to_string(),
        };
        args.push(value);
    }
    crate::agent::dispatch(&args)
}
pub fn message(line:&str)->Option<Value>{
    let v:Value=match serde_json::from_str(line){Ok(v)=>v,Err(_)=>return Some(json!({"jsonrpc":"2.0","id":null,"error":{"code":-32700,"message":"Parse error"}}))};
    let id=v.get("id")?.clone(); // Notifications have no response.
    let result=match v["method"].as_str(){
        Some("initialize")=>{
            let requested=v["params"]["protocolVersion"].as_str().unwrap_or("2025-03-26");
            let version=if matches!(requested,"2024-11-05"|"2025-03-26"|"2025-06-18"){requested}else{"2025-06-18"};
            json!({"protocolVersion":version,"capabilities":{"tools":{}},"serverInfo":{"name":"ozton-hub","version":env!("CARGO_PKG_VERSION")},"instructions":"Inspect channels and run summaries before fitting. Read-only analysis never changes robot firmware."})
        },
        Some("ping")=>json!({}),
        Some("tools/list")=>json!({"tools":definitions()}),
        Some("tools/call")=>match call(&v["params"]){
            Ok(r)=>json!({"content":[{"type":"text","text":r.to_string()}],"isError":false}),
            Err(e)=>json!({"content":[{"type":"text","text":e}],"isError":true})
        },
        _=>return Some(json!({"jsonrpc":"2.0","id":id,"error":{"code":-32601,"message":"Method not found"}})),
    };
    Some(json!({"jsonrpc":"2.0","id":id,"result":result}))
}
