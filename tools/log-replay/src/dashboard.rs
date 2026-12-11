use crate::log::{Row,Session};
use macroquad::prelude::*;

fn text(s:&str,x:f32,y:f32,c:Color){crate::label(s,x,y,16.0,c);}
fn clipped(s:&str,w:f32)->String {
    let mut out=String::new();
    for c in s.chars(){
        out.push(c);
        if crate::label_width(&out,16)>w {out.pop();break;}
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
pub use ozton_hub::analysis::{event,event_title};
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
    // Compact brain-style status display, distinct from the actual unrecorded LCD framebuffer.
    let panel_top=y-10.0;
    let panel_h=142.0;
    draw_rectangle(x,panel_top,w,panel_h,Color::new(0.035,0.045,0.06,1.0));
    draw_rectangle_lines(x,panel_top,w,panel_h,1.0,DARKGRAY);
    text("V5 BRAIN / TELEMETRY",x+8.0,panel_top+18.0,SKYBLUE);
    let registered=reg.is_some();
    let status=format!("{}  |  {}",val(mode,"mode"),if registered{"REGISTERED"}else{"UNREGISTERED"});
    text(&clipped(&status,w-16.0),x+8.0,panel_top+38.0,if registered{LIME}else{ORANGE});
    let battery_fraction=battery.and_then(|r|r.num("capacity")).map(|v|v.clamp(0.0,1.0) as f32);
    let bar_w=(w-120.0).max(10.0);
    draw_rectangle(x+8.0,panel_top+45.0,bar_w,6.0,DARKGRAY);
    if let Some(v)=battery_fraction {draw_rectangle(x+8.0,panel_top+45.0,bar_w*v,6.0,if v<0.2{ORANGE}else{LIME});}
    text(&format!("{} V",number(battery,"volts",1.0)),x+bar_w+15.0,panel_top+53.0,LIGHTGRAY);
    let cell_w=(w-20.0)/7.0;
    for port in 1..=21 {
        let r=at_port(s,t,port);
        let col=((port-1)%7) as f32;
        let row=((port-1)/7) as f32;
        let px=x+10.0+col*cell_w; let py=panel_top+63.0+row*24.0;
        let c=match r {
            Some(r) if t-r.time.unwrap_or(t)>1.0=>GRAY,
            Some(r) if r.kind=="DISTANCE_PACKET" && r.text("read_ok")!="true"=>RED,
            Some(r) if r.kind=="MOTOR"=>SKYBLUE,
            Some(_)=>LIME,
            None=>DARKGRAY
        };
        draw_rectangle(px,py,cell_w-3.0,21.0,Color::new(c.r*0.22,c.g*0.22,c.b*0.22,1.0));
        draw_rectangle_lines(px,py,cell_w-3.0,21.0,1.0,c);
        text(&format!("{port:02}"),px+4.0,py+16.0,c);
    }
    let y=panel_top+panel_h+19.0;
    let h=(h-panel_h-9.0).max(0.0);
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
    rows.push(("RANGES / raw measured distance".into(),SKYBLUE));
    for (i,name) in ["X / right","Y / left","Z / front","W / rear"].iter().enumerate(){
        let row=s.latest(&format!("LOCALIZATION_RANGE [index={i}]"),t);
        rows.push((format!("{name}: {} m | {}",number(row,"distance_m",1.0),val(row,"status")),crate::scene::range_color(&i.to_string())));
    }
    if let Some(offset)=s.tracking_offset_ms {rows.push((format!("Tracking clock offset: {offset:.0} ms"),LIGHTGRAY));}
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

pub fn run_report(report:&serde_json::Value,cfg:&crate::scene::Config,setup:bool,x:f32,y:f32,w:f32,h:f32,scroll:usize)->usize{
    let mut rows=Vec::<(String,Color)>::new();
    rows.push(("ROBOT GEOMETRY".into(),SKYBLUE));
    rows.push((format!("Width {:.2} mm | length {:.2} mm",cfg.robot_width_m*1000.0,cfg.robot_length_m*1000.0),WHITE));
    rows.push((format!("Center offset {:.2}, {:.2} mm",cfg.robot_center_right_m*1000.0,cfg.robot_center_forward_m*1000.0),WHITE));
    rows.push((format!("{} range mounts | height {:.0} mm",cfg.sensors.len(),cfg.robot_height_m*1000.0),LIGHTGRAY));
    if setup{
        rows.push(("Preview only; edit and validate robot.json".into(),ORANGE));
        for(k,m)in &cfg.sensors{rows.push((format!("Sensor {k}: {:.0}, {:.0}, {:.0} mm / {:.0} deg",m.right_m*1000.0,m.forward_m*1000.0,m.height_m*1000.0,m.bearing_deg),crate::scene::range_color(k)));}
    }else{
        rows.push(("RUN SUMMARY".into(),SKYBLUE));
        rows.push((format!("Duration {:.3} s | {} rows",report["duration_s"].as_f64().unwrap_or(0.0),report["decoded_rows"]),WHITE));
        rows.push((format!("Warnings {} / errors {} / invalid {}",report["warnings"],report["errors"],report["invalid_or_truncated"]),ORANGE));
        rows.push(("Competition mode intervals".into(),SKYBLUE));
        if let Some(modes)=report["mode_intervals"].as_array(){for m in modes{
            rows.push((format!("{}: {:.3} s - {:.3} s",m["mode"].as_str().unwrap_or("?"),m["start_s"].as_f64().unwrap_or(0.0),m["end_s"].as_f64().unwrap_or(0.0)),WHITE));
        }}
        rows.push(("Route outcomes (recorded)".into(),SKYBLUE));
        if let Some(routes)=report["routes"].as_array(){for r in routes{
            rows.push((r["outcome"].as_str().unwrap_or("unknown").to_owned(),LIGHTGRAY));
            if let Some(d)=r["duration_s"].as_f64(){rows.push((format!("Duration: {d:.3} s"),WHITE));}
        }}
        rows.push(("Range packet read counts".into(),SKYBLUE));
        if let Some(ports)=report["distance_port_counts"].as_object(){for(port,count)in ports{
            rows.push((format!("Port {port}: {count}"),WHITE));
        }}
        rows.push(("Profile maxima / 10 ms".into(),SKYBLUE));
        if let Some(stages)=report["profile_peak_by_stage"].as_object(){for(stage,v)in stages{
            let max=v["max_us"].as_f64().unwrap_or(0.0);
            rows.push((format!("{stage}: {max:.0} us"),if max>10000.0{ORANGE}else{WHITE}));
        }}
        rows.push(("Score and actual collisions: not inferred".into(),ORANGE));
    }
    let capacity=(h/20.0).max(1.0) as usize;
    let scroll=scroll.min(rows.len().saturating_sub(capacity));
    for(i,(line,color))in rows.iter().skip(scroll).take(capacity).enumerate(){text(&clipped(line,w-8.0),x+4.0,y+i as f32*20.0,*color);}
    scroll
}
