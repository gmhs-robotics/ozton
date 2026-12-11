use crate::log::{Row,Session};
use macroquad::prelude::*;

fn text(s:&str,x:f32,y:f32,c:Color){draw_text(s,x,y,16.0,c);}
fn clipped(s:&str,w:f32)->String {
    let mut out=String::new();
    for c in s.chars(){
        out.push(c);
        if measure_text(&out,None,16,1.0).width>w {out.pop();break;}
    }
    out
}
fn val(r:Option<&Row>,k:&str)->String {
    r.map(|r|r.text(k)).filter(|v|!v.is_empty()&&*v!="NaN").unwrap_or("—").to_owned()
}
fn number(r:Option<&Row>,k:&str,scale:f64)->String {
    r.and_then(|r|r.num(k)).map_or("—".into(),|v|format!("{:.2}",v*scale))
}
pub fn recent<'a>(s:&'a Session,t:f64,kind:&str)->Option<&'a Row>{
    s.latest(kind,t).or_else(||s.streams.keys().filter(|k|k.starts_with(&format!("{kind} [")))
        .filter_map(|k|s.latest(k,t)).max_by(|a,b|a.time.unwrap_or(0.0).total_cmp(&b.time.unwrap_or(0.0))))
}
pub fn event(r:&Row)->bool {
    matches!(r.kind.as_str(),"EVENT"|"TEXT"|"SD_GAP"|"LOCALIZATION_REGISTER"|"BUILD"|"SESSION") ||
        matches!(r.text("level"),"WARN"|"ERROR")
}
pub fn event_title(r:&Row)->String {
    if !r.text("message").is_empty(){format!("{}: {}",r.text("source"),r.text("message"))}
    else if r.kind=="LOCALIZATION_REGISTER" {format!("Field registration ({}, {}, {} rad)",r.text("start_x_m"),r.text("start_y_m"),r.text("start_heading_rad"))}
    else {format!("{} {}",r.kind,r.text("status"))}
}
pub fn preset(s:&Session,group:usize)->Vec<String>{
    let keys=match group {
        0=>vec!["LOCALIZATION_POSE [source=estimate].x_m","LOCALIZATION_POSE [source=estimate].y_m","LOCALIZATION_POSE [source=estimate].heading_rad","LOCALIZATION.forward_mps"],
        1=>vec!["LOCALIZATION.forward_mps","LOCALIZATION.lateral_mps","LOCALIZATION.yaw_radps","DRIVER_OUTPUT.forward"],
        2=>vec!["BATTERY.volts","BATTERY.current_a","BATTERY.capacity","BATTERY.temp_c"],
        3=>vec!["PROFILE [stage=LocalizationTick].max_us","PROFILE [stage=LocalizationInterval].max_us","PROFILE [stage=SdFlush].max_us","SD_QUEUE.queued_bytes"],
        _=>vec![],
    };
    keys.into_iter().filter(|k|s.series.contains_key(*k)).map(str::to_owned).collect()
}
fn at_port<'a>(s:&'a Session,t:f64,port:u32)->Option<&'a Row>{
    // Match actual numeric port metadata, not a guessed wiring map.
    s.streams.keys().filter_map(|key|s.latest(key,t))
        .filter(|r|matches!(r.kind.as_str(),"MOTOR"|"DISTANCE_PACKET"|"IMU"|"ROTATION")&&r.num("port")==Some(port as f64))
        .max_by(|a,b|a.time.unwrap_or(0.0).total_cmp(&b.time.unwrap_or(0.0)))
}
pub fn brain(s:&Session,t:f64,x:f32,y:f32,w:f32,h:f32,scroll:usize)->usize{
    let mode=recent(s,t,"MODE");
    let battery=recent(s,t,"BATTERY");
    let loc=recent(s,t,"LOCALIZATION");
    let track=recent(s,t,"TRACKING_UPDATE");
    let reg=s.latest("LOCALIZATION_REGISTER",t);
    let mut rows:Vec<(String,Color)>=Vec::new();
    rows.push(("BRAIN TELEMETRY / reconstructed".into(),SKYBLUE));
    rows.push((format!("Mode: {} | Field: {}",val(mode,"mode"),if reg.is_some(){"registered"}else{"unregistered"}),if reg.is_some(){LIME}else{ORANGE}));
    rows.push((format!("Battery: {} V  {} A  {}%",number(battery,"volts",1.0),number(battery,"current_a",1.0),number(battery,"capacity",100.0)),WHITE));
    rows.push((format!("Tracking: {} | {}",val(track,"status"),val(loc,"trust")),WHITE));
    rows.push((format!("Estimator: {} | {}",val(loc,"estimator"),val(loc,"correction")),WHITE));
    rows.push((format!("Forward {} m/s | lateral {}",number(loc,"forward_mps",1.0),number(loc,"lateral_mps",1.0)),WHITE));
    if let Some(p)=recent(s,t,"LOCALIZATION_POSE [source=estimate]"){
        rows.push((format!("X {} m  Y {} m  H {} deg",number(Some(p),"x_m",1.0),number(Some(p),"y_m",1.0),number(Some(p),"heading_rad",180.0/std::f64::consts::PI)),if reg.is_some(){WHITE}else{ORANGE}));
    }
    let mcl=recent(s,t,"MCL");
    rows.push((format!("MCL: {} | beams {}",val(mcl,"status"),val(mcl,"beams")),LIGHTGRAY));
    rows.push(("SMART PORTS / latest recorded sample".into(),SKYBLUE));
    for port in 1..=21 {
        let Some(r)=at_port(s,t,port) else {rows.push((format!("{port:02}  — no telemetry"),GRAY));continue;};
        let age=t-r.time.unwrap_or(t);
        let stale=age>1.0;
        let (description,color)=match r.kind.as_str(){
            "MOTOR"=>(format!("Motor {} rpm  {} C  {} A",number(Some(r),"rpm",1.0),number(Some(r),"temp_c",1.0),number(Some(r),"current_a",1.0)),WHITE),
            "DISTANCE_PACKET"=>(format!("Distance: read={} object={} blocked={}",r.text("read_ok"),r.text("object"),r.text("occluded")),if r.text("read_ok")=="true"{LIME}else{RED}),
            "IMU"=>(format!("IMU yaw {} deg",number(Some(r),"yaw_rad",180.0/std::f64::consts::PI)),WHITE),
            _=>(r.kind.clone(),WHITE)
        };
        rows.push((format!("{port:02}  {description}{}",if stale{" [stale]"}else{""}),if stale{GRAY}else{color}));
    }
    rows.push(("PROFILING / 10 ms reference".into(),SKYBLUE));
    for key in s.streams.keys().filter(|k|k.starts_with("PROFILE [")){
        if let Some(r)=s.latest(key,t){
            rows.push((format!("{}: {} us max / {} over",r.text("stage"),r.text("max_us"),r.text("over_budget")),if r.num("max_us").unwrap_or(0.0)>10000.0{ORANGE}else{LIGHTGRAY}));
        }
    }
    let capacity=(h/20.0).max(1.0) as usize;
    let scroll=scroll.min(rows.len().saturating_sub(capacity));
    for (i,(line,color)) in rows.iter().skip(scroll).take(capacity).enumerate(){
        let yy=y+i as f32*20.0;
        if i%2==0 {draw_rectangle(x,yy-15.0,w,20.0,Color::new(0.12,0.14,0.18,1.0));}
        text(&clipped(line,w-8.0),x+4.0,yy,*color);
    }
    scroll
}
